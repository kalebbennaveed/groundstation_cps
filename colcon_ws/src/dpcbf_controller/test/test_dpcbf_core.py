"""Phase 1 parity: DPCBF on the lab's quadrotor model.

* model: f(x) + g(x) s equals the lab plant derivative without motor lag/rotor terms
* barrier: the rotation-matrix port equals the original CasADi Quad3D_DPCBF h and dh/dx
* QP: the NNLS least-distance solver equals cvxpy/Clarabel
* integration: one RK4 period equals the lab Quadrotor.step with a held equilibrium command
"""
from dataclasses import replace
import json
from pathlib import Path

import jax
import jax.numpy as jnp
import numpy as np
import pytest

from dpcbf_controller.core.controller import allocation_matrix
from dpcbf_controller.core.dpcbf import (DPCBFConfig, DPCBFController, _flow_factory, dpcbf_barrier,
                                  dpcbf_config_from_mapping, rotation_zyx, solve_least_distance)
from dpcbf_controller.core.dynamics import Quadrotor, rigid_body_derivative
from dpcbf_controller.core.types import State
from dpcbf_controller.core.config import ExperimentConfig
from dpcbf_controller.lab import original_lab_control

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = json.loads((ROOT / 'test/fixtures/dpcbf_parity.json').read_text())


@pytest.fixture(scope='module')
def lab():
    model = ExperimentConfig()
    model.trajectory.yaw = model.trajectory.yaw_rate = 0.0
    return original_lab_control(), model, {}


def random_state(rng):
    rotation = np.asarray(rotation_zyx(*rng.uniform(-0.5, 0.5, 3), xp=np))
    return np.r_[rng.uniform(-2, 2, 3), rng.normal(0, 1, 3), rotation.ravel(), rng.normal(0, 2, 3)]


def test_flow_matches_lab_plant_without_rotor_inertia(lab):
    _, experiment, _ = lab
    vehicle = replace(experiment.vehicle, rotor_inertia=0.0)
    flow = _flow_factory(vehicle, np.zeros(3), np.zeros(3), xp=np)
    allocation = allocation_matrix(vehicle)
    rng = np.random.default_rng(1)
    for _ in range(50):
        x = random_state(rng)
        squared = rng.uniform(0.2, 2.0, 4) * vehicle.mass * vehicle.gravity / (4 * vehicle.thrust_coefficient)
        speeds = np.sqrt(squared)
        # Command == current speed: zero motor lag derivative, so the plants coincide.
        lab_derivative = rigid_body_derivative(np.r_[x, speeds], speeds, vehicle, allocation,
                                               np.zeros(3), np.zeros(3))
        np.testing.assert_allclose(flow(x, squared), lab_derivative[:18], rtol=1e-12, atol=1e-9)


def test_flow_is_control_affine(lab):
    _, experiment, _ = lab
    flow = _flow_factory(experiment.vehicle, np.zeros(3), np.zeros(3))
    rng = np.random.default_rng(2)
    x = jnp.asarray(random_state(rng))
    a, b = jnp.asarray(rng.uniform(0, 1e6, 4)), jnp.asarray(rng.uniform(0, 1e6, 4))
    zero = flow(x, jnp.zeros(4))
    np.testing.assert_allclose(flow(x, a + b) - zero, (flow(x, a) - zero) + (flow(x, b) - zero), rtol=1e-10, atol=1e-8)


def test_omitted_rotor_terms_are_small(lab):
    """Report the size of what the CBF model drops (rotor momentum at hover-scale spin)."""
    _, experiment, _ = lab
    vehicle = experiment.vehicle
    flow = _flow_factory(vehicle, np.zeros(3), np.zeros(3), xp=np)
    allocation = allocation_matrix(vehicle)
    rng = np.random.default_rng(3)
    worst = 0.0
    for _ in range(50):
        x = random_state(rng)
        speeds = np.sqrt(rng.uniform(0.5, 1.5, 4) * vehicle.mass * vehicle.gravity / (4 * vehicle.thrust_coefficient))
        lab_derivative = rigid_body_derivative(np.r_[x, speeds], speeds, vehicle, allocation, np.zeros(3), np.zeros(3))
        worst = max(worst, float(np.max(np.abs(flow(x, speeds**2)[15:18] - lab_derivative[15:18]))))
    # Rotor gyroscopic coupling: J_r * (sum of signed rotor speeds) * omega / J, rad/s^2.
    assert worst < 5.0


@pytest.mark.parametrize('index', range(0, 200, 7))
def test_barrier_matches_casadi_original(index):
    params, case = FIXTURE['barrier_params'], FIXTURE['barrier_cases'][index]
    state, obstacle = np.asarray(case['state']), np.asarray(case['obstacle'])

    def euler_barrier(z):
        rotation = rotation_zyx(z[6], z[7], z[8])
        x = jnp.concatenate((z[0:3], z[3:6], rotation.ravel(), z[9:12]))
        return dpcbf_barrier(x, jnp.asarray(obstacle), case['robot_radius'], params['rho_z'], params['k_lambda'],
                             params['k_mu'], params['safety_scale'], params['eps_d'], params['eps_v'])

    z = jnp.asarray(state)
    assert float(euler_barrier(z)) == pytest.approx(case['h'], rel=1e-10, abs=1e-10)
    np.testing.assert_allclose(jax.grad(euler_barrier)(z), case['grad'], rtol=1e-8, atol=1e-9)


def test_least_distance_matches_cvxpy():
    worst = 0.0
    for case in FIXTURE['qp_cases']:
        rows = np.vstack((case['rows'], np.eye(4), -np.eye(4)))
        rhs = np.r_[case['rhs'], np.full(4, case['lower']), np.full(4, -case['upper'])]
        solution, violation = solve_least_distance(case['reference'], rows, rhs)
        assert solution is not None and violation <= 1e-7
        worst = max(worst, float(np.max(np.abs(solution - case['solution']))))
    assert worst < 1e-6


def test_least_distance_detects_infeasibility():
    for case in FIXTURE['infeasible_qp_cases']:
        rows = np.vstack((case['rows'], np.eye(4), -np.eye(4)))
        rhs = np.r_[case['rhs'], np.full(4, case['lower']), np.full(4, -case['upper'])]
        solution, _ = solve_least_distance(case['reference'], rows, rhs)
        assert solution is None


def test_rk4_period_matches_lab_plant(lab):
    cfg, experiment, _ = lab
    controller = DPCBFController(cfg, replace(experiment, vehicle=replace(experiment.vehicle, rotor_inertia=0.0)))
    plant = Quadrotor(controller.experiment.vehicle, np.zeros(3), np.zeros(3))
    rng = np.random.default_rng(4)
    for _ in range(5):
        x = random_state(rng)
        x[15:18] *= 0.2
        squared = controller.hover * rng.uniform(0.8, 1.2, 4)
        x_next, _ = controller.kernels['integrate'](jnp.asarray(x), jnp.asarray(squared), 0.01, 5)
        state = State(x[:3], x[3:6], x[6:15].reshape(3, 3), x[15:18], np.sqrt(squared))
        for _ in range(5):
            state = plant.step(state, np.sqrt(squared), 0.01)
        np.testing.assert_allclose(np.asarray(x_next), state.pack()[:18], rtol=1e-9, atol=1e-9)


def test_free_space_reference_is_consistent_with_one_period(lab):
    cfg, experiment, _ = lab
    controller = DPCBFController(cfg, experiment)
    x = np.r_[[-1.0, -1.0, 6.5], [0.3, 0.0, 0.0], np.eye(3).ravel(), np.zeros(3)]
    decision = controller.compute(x, [1.0, -1.0, 6.5], np.zeros((0, 7)))
    assert decision.status == 'free' and decision.certificate_valid
    np.testing.assert_allclose(decision.input, decision.nominal_input)
    np.testing.assert_allclose(decision.reference[:6], decision.next_state[:6])
    np.testing.assert_allclose(decision.target, decision.reference[6:9])
    # Equilibrium-ish start: the 50 ms prediction moves by about v*dt.
    assert np.linalg.norm(decision.reference[:3] - x[:3] - 0.05 * x[3:6]) < 0.01


def test_filter_enforces_cbf_row_and_bounds(lab):
    cfg, experiment, _ = lab
    controller = DPCBFController(cfg, experiment)
    x = np.r_[[-1.0, -1.0, 6.5], [0.8, 0.0, 0.0], np.eye(3).ravel(), np.zeros(3)]
    obstacle = np.array([[0.2, -1.0, 6.5, 0.3, -0.5, 0.0, 0.0]])
    decision = controller.compute(x, [1.0, -1.0, 6.5], obstacle)
    assert decision.status == 'filtered' and decision.certificate_valid
    assert decision.constraint_margin >= -1e-6
    assert np.all(decision.input >= controller.lower - 1e-6) and np.all(decision.input <= controller.upper + 1e-6)
    # Head-on obstacle: the filtered reference decelerates along +x.
    assert decision.reference[6] < decision.nominal_acceleration[0] - 0.05


def test_rotor_wall_rows_brake_before_a_wall_the_goal_lies_behind(lab):
    cfg, experiment, _ = lab
    controller = DPCBFController(cfg, experiment)
    assert controller.dcfg.walls and controller.wall_count == 7   # 6 box faces + the lab polygon
    upper_x = float(cfg.flight_upper[0])
    # 0.35 m from the +x face at 1 m/s: h_w = 0.10, and the nominal braking is not enough.
    x = np.r_[[upper_x - 0.35, -1.0, 6.5], [1.0, 0.0, 0.0], np.eye(3).ravel(), np.zeros(3)]
    decision = controller.compute(x, x[:3] + [3.0, 0.0, 0.0], np.zeros((0, 7)))
    assert decision.status == 'filtered' and decision.certificate_valid
    assert decision.wall_margin >= -1e-6 and not decision.wall_relaxed
    assert np.linalg.norm(decision.input - decision.nominal_input) > 1e-3 * controller.hover
    # Same state without walls: nothing to filter.
    free = DPCBFController(cfg, experiment, DPCBFConfig(walls=False)).compute(x, x[:3] + [3.0, 0.0, 0.0], np.zeros((0, 7)))
    assert free.status == 'free' and np.isnan(free.wall_margin)


def test_rotor_slack_result_is_published_as_uncertified_recovery(lab):
    # The live runtime publishes only certified or recovery_active results; slack must be the latter.
    cfg, experiment, _ = lab
    controller = DPCBFController(cfg, experiment)
    x = np.r_[[-1.0, -1.0, 6.5], [0.8, 0.0, 0.0], np.eye(3).ravel(), np.zeros(3)]
    # 0.7 m apart, closing at 2.8 m/s: no rotor speeds within [0.7, 1.3] x hover satisfy the row.
    close = np.array([[-0.3, -1.0, 6.5, 0.3, -2.0, 0.0, 0.0]])
    decision = controller.compute(x, [1.0, -1.0, 6.5], close)
    assert decision.status == 'slack' and decision.accepted
    assert not decision.certificate_valid and decision.recovery_active
    free = controller.compute(x, [1.0, -1.0, 6.5], np.zeros((0, 7)))
    assert free.certificate_valid and not free.recovery_active


def test_rotor_softens_spheres_before_walls(lab):
    cfg, experiment, _ = lab
    controller = DPCBFController(cfg, experiment)
    # Rows on sigma = s / hover: a sphere demanding sigma_0 >= 3 (outside the box anyway) and a wall
    # demanding sigma_0 <= 1.2. Softening the sphere alone is feasible, so the wall row must hold.
    hover = controller.hover
    lg = np.array([[1.0, 0, 0, 0], [-1.0, 0, 0, 0]]) / hover
    h, lf = np.zeros(2), np.array([-3.0, 1.2])
    squared, slack, status, walls_relaxed = controller._qp(np.full(4, hover), h, lg, lf, spheres=1)
    assert status == 'slack' and not walls_relaxed
    assert -squared[0] / hover + 1.2 >= -1e-6                  # wall row held exactly


def test_model_mode_resyncs_on_large_gap(lab):
    cfg, experiment, _ = lab
    controller = DPCBFController(cfg, experiment, DPCBFConfig(integrate_from='model'))
    measured = np.r_[[0.0, 0.0, 6.5], np.zeros(3), np.eye(3).ravel(), np.zeros(3)]
    close, far = measured.copy(), measured.copy()
    close[0] += 0.1
    far[0] += 1.0
    assert controller.select_initial_state(measured, close)[1] == 'model'
    assert controller.select_initial_state(measured, far)[1] == 'measured_resync'
    assert controller.select_initial_state(measured, None)[1] == 'measured'


def test_config_rejects_unknown_and_invalid_values():
    with pytest.raises(ValueError):
        dpcbf_config_from_mapping(dict(rho=0.1))
    with pytest.raises(ValueError):
        DPCBFConfig(safety_scale=1.0)
    with pytest.raises(ValueError):
        DPCBFConfig(thrust_ratio_bounds=(0.0, 0.9))
    assert dpcbf_config_from_mapping(dict(thrust_ratio_bounds=[0.1, 3.0])).thrust_ratio_bounds == (0.1, 3.0)


def test_vicon_mode_takes_p_v_r_from_measurement_and_rates_from_model(lab):
    cfg, experiment, _ = lab
    controller = DPCBFController(cfg, experiment)  # defaults: integrate_from=measured, body_rate_source=model
    assert controller.dcfg.integrate_from == 'measured' and controller.dcfg.body_rate_source == 'model'
    measured = np.r_[[0.0, 0.0, 6.5], [0.1, 0.0, 0.0], np.eye(3).ravel(), [0.3, 0.0, 0.0]]
    model = np.r_[[0.2, 0.1, 6.4], [0.5, 0.0, 0.0], np.asarray(rotation_zyx(0.1, 0.0, 0.0, xp=np)).ravel(), [0.0, 1.0, 0.0]]
    x, source = controller.select_initial_state(measured, model)
    assert source == 'measured_model_rates'
    np.testing.assert_array_equal(x[:15], measured[:15])
    np.testing.assert_array_equal(x[15:18], model[15:18])
    literal = DPCBFController(cfg, experiment, DPCBFConfig(body_rate_source='measured'))
    np.testing.assert_array_equal(literal.select_initial_state(measured, model)[0], measured)
    np.testing.assert_array_equal(controller.select_initial_state(measured, None)[0], measured)


@pytest.mark.parametrize('dt, count', [(0.05, 5), (1/30, 4), (0.02, 2)])
def test_integration_substeps_cover_any_planner_rate(lab, dt, count):
    cfg, experiment, _ = lab
    controller = DPCBFController(replace(cfg, dt=dt), experiment)
    assert controller.substep_count == count
    x = np.r_[[-1.0, -1.0, 6.5], [0.3, 0.0, 0.0], np.eye(3).ravel(), np.zeros(3)]
    decision = controller.compute(x, [1.0, -1.0, 6.5], np.zeros((0, 7)))
    assert np.linalg.norm(decision.reference[:3] - x[:3] - dt * x[3:6]) < 0.01
