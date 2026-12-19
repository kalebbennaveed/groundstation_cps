import numpy as np
import pytest

from dpcbf_controller.core.plcbf import advance_obstacles
from dpcbf_controller.core.reference import ReferenceSegment
from dpcbf_controller.lab import original_lab_control
from dpcbf_controller.persistent_reference import (acceleration_target, path_clearance, select_reference_target,
                                                   sphere_centers)
from dpcbf_controller.publication import proposed_segment
from dpcbf_controller.setpoint_guard import check_segment


def test_same_rotor_prediction_cancels_tilt_and_uses_reference_space_feedback():
    cfg = original_lab_control()
    ref = np.r_[[0., 0., 6.5], np.zeros(6)]
    x = np.r_[[.4, -.7, 6.1], [-.5, .8, .1], np.eye(3).ravel(), [3., -4., .7]]
    target, tracking, correction = acceleration_target(cfg, .15, ref, ref[:3], x, x.copy())
    np.testing.assert_array_equal(correction, np.zeros(3))
    np.testing.assert_array_equal(tracking, np.zeros(3))
    np.testing.assert_array_equal(target, np.zeros(3))


def test_horizon_selects_clear_alternative_before_collision():
    cfg = original_lab_control()
    ref = np.r_[[0., 0., 6.5], np.zeros(6)]
    obstacle = np.array([[.8, 0., 6.5, .2, 0., 0., 0.]])
    target, proposed_margin, selected_margin = select_reference_target(
        ref, np.array([2., 0., 0.]), obstacle, .05, 0., cfg, .25)
    assert proposed_margin < 0. <= selected_margin
    assert target[0] < 2.


def test_reflected_spheres_match_scenario_through_multiple_bounces():
    cfg = original_lab_control()
    obs = np.array([[1., -3., 6.7, .14, .8, -.9, .65], [0., 1., 5.9, .25, -.4, .5, -.8]])
    t = np.array([0., .2, 6., 21.])
    expected = [advance_obstacles(obs, dt, cfg.bounce_lower, cfg.bounce_upper)[:, :3] for dt in t]
    np.testing.assert_allclose(sphere_centers(obs, t, cfg), expected, atol=1e-12)


def test_segment_rejects_closing_obstacle_and_retains_floor_guard():
    cfg = original_lab_control()
    old = ReferenceSegment(np.r_[[0., 0., 6.5], np.zeros(6)], np.zeros(3), 0.)
    packet = dict(target=np.zeros(3), obstacles=[[.49, 0., 6.5, .2, -.8, 0., 0.]], obstacle_epoch=0.)
    with pytest.raises(ValueError, match='virtual obstacle'):
        proposed_segment('persistent', old, packet, .01, cfg)
    old = ReferenceSegment(np.r_[[0., 0., cfg.flight_lower[2]+.03], [0., 0., -1.], np.zeros(3)], np.zeros(3), 0.)
    candidate = proposed_segment('persistent', old, dict(packet, obstacles=[]), .01, cfg)
    with pytest.raises(ValueError, match='boundary'):
        check_segment(candidate, cfg.dt, cfg)


def test_screen_step_default_is_controller_dt_and_must_be_positive():
    cfg = original_lab_control()
    ref = np.r_[[0., 0., 6.5], np.zeros(6)]
    obstacle = np.array([[.8, 0., 6.5, .2, 0., 0., 0.]])
    proposal = np.array([2., 0., 0.])
    default = select_reference_target(ref, proposal, obstacle, .05, 0., cfg, .25)
    explicit = select_reference_target(ref, proposal, obstacle, .05, 0., cfg, .25, cfg.dt)
    np.testing.assert_array_equal(default[0], explicit[0])
    assert default[1:] == explicit[1:]
    with pytest.raises(ValueError, match='step'):
        select_reference_target(ref, proposal, obstacle, .05, 0., cfg, .25, -.01)


@pytest.mark.parametrize('axis,side', [(0, -1), (0, 1), (1, -1), (1, 1), (2, -1), (2, 1)])
def test_fine_screen_step_frees_a_reference_parked_at_a_wall(axis, side):
    """Wall trap (default noisy seed 77, 2026-12-14: 124 s): a reference at rest 0.02 m inside the
    wall box. At 50 ms the screen's pad fails every moving target at t = 0, even one leading away
    from the wall, and only the stop target passes; at 10 ms the away proposal passes."""
    from dpcbf_controller.core.bounds import flight_clearances
    cfg = original_lab_control()
    none = np.empty((0, 7))
    lower, upper = np.asarray(cfg.flight_lower), np.asarray(cfg.flight_upper)
    position = .5*(lower+upper)
    inner, outer = position[axis], (upper if side > 0 else lower)[axis]
    for _ in range(60):  # place the reference 0.02 m inside the wall box (the -x wall is slanted)
        position[axis] = .5*(inner+outer)
        if np.min(flight_clearances(position, cfg)) > .02:
            inner = position[axis]
        else:
            outer = position[axis]
    assert np.min(flight_clearances(position, cfg)) == pytest.approx(.02, abs=1e-6)
    rest = np.r_[position, np.zeros(6)]
    away = np.zeros(3)
    away[axis] = -side*cfg.acceleration_limits[axis]
    np.testing.assert_array_equal(select_reference_target(rest, away, none, 0., 0., cfg, .25)[0], np.zeros(3))
    target, raw, selected = select_reference_target(rest, away, none, 0., 0., cfg, .25, .01)
    np.testing.assert_array_equal(target, away)
    assert raw == selected >= 0.


def test_fine_screen_step_keeps_the_reference_inside_the_walls():
    """Closed loop, 1.5 s horizon at 10 ms: full acceleration proposed toward a wall on every 50 ms
    cycle (switching walls at random) never takes the reference out of the wall box."""
    from dpcbf_controller.core.bounds import flight_clearances
    from dpcbf_controller.core.reference import reference_step
    cfg = original_lab_control()
    none = np.empty((0, 7))
    lower, upper = np.asarray(cfg.flight_lower), np.asarray(cfg.flight_upper)
    limits = np.asarray(cfg.acceleration_limits)
    rng = np.random.default_rng(3)
    worst, braked = np.inf, 0
    for _ in range(20):
        reference = np.zeros(9)
        reference[:3] = lower+(upper-lower)*rng.uniform(.05, .95, 3)
        if np.min(flight_clearances(reference[:3], cfg)) < 0.:
            continue
        reference[3:6] = rng.uniform(-.8, .8, 3)
        push = np.zeros(3)
        for k in range(40):
            if k % 10 == 0:
                axis = rng.integers(3)
                push = np.zeros(3)
                push[axis] = limits[axis]*rng.choice((-1., 1.))
            target, raw, _ = select_reference_target(reference, push, none, 0., 0., cfg, .25, .01)
            braked += raw < 0.
            for j in range(1, 6):
                sample = reference_step(reference, target, j*cfg.dt/5, .25)
                worst = min(worst, float(np.min(flight_clearances(sample[:3], cfg))))
            reference = reference_step(reference, target, cfg.dt, .25)
    assert braked > 50 and worst >= 0.


def test_fine_screen_step_keeps_the_sphere_screen_at_least_as_strict_as_the_default():
    """The 10 ms screen keeps the 50 ms sphere pad, so it never rates a sphere-limited path clearer
    than the default 50 ms screen does (its samples include the default's, with the same pad). A
    10 ms sphere pad would (2026-12-16 sim batch: median closest sphere gap -0.035 m)."""
    cfg = original_lab_control()
    lower, upper = np.asarray(cfg.flight_lower), np.asarray(cfg.flight_upper)
    none = np.empty((0, 7))
    rng = np.random.default_rng(5)
    compared = looser = 0
    for _ in range(400):
        reference = np.r_[.5*(lower+upper), rng.uniform(-.8, .8, 3), rng.uniform(-1., 1., 3)]
        obstacles = np.c_[reference[:3]+rng.uniform(-1.2, 1.2, (4, 3)), rng.uniform(.1, .3, 4),
                          rng.uniform(-.8, .8, (4, 3))]
        proposal = rng.uniform(-1., 1., 3)*cfg.acceleration_limits
        default = select_reference_target(reference, proposal, obstacles, .05, 0., cfg, .25)[1]
        kept = select_reference_target(reference, proposal, obstacles, .05, 0., cfg, .25, .01)[1]
        times = np.linspace(0., cfg.horizon, 151)
        fine = float(path_clearance(reference, proposal[None, :], times, .25,
                                    sphere_centers(obstacles, times+.05, cfg), obstacles, cfg).min())
        walls = min(select_reference_target(reference, proposal, none, 0., 0., cfg, .25, step)[1]
                    for step in (0., .01))
        if walls < max(default, kept, fine) + .01:
            continue  # wall-limited: there the finer wall pad is meant to be looser
        compared += 1
        assert kept <= default + 1e-12
        assert fine >= kept - 1e-12
        looser += fine > default + 1e-3
    assert compared > 100 and looser > compared//4


@pytest.mark.parametrize('step', [.05, .01])
def test_wall_pad_covers_the_exact_path_between_samples(step):
    """Every wall-row clearance the screen reports is a lower bound on the exact reference path's
    wall clearance at 1 ms over the horizon, near every wall."""
    from dpcbf_controller.core.bounds import flight_clearances
    from dpcbf_controller.core.reference import reference_step
    cfg = original_lab_control()
    none = np.empty((0, 7))
    lower, upper = np.asarray(cfg.flight_lower), np.asarray(cfg.flight_upper)
    limits = np.asarray(cfg.acceleration_limits)
    times = np.linspace(0., cfg.horizon, 1+int(round(cfg.horizon/step)))
    dense = np.linspace(0., cfg.horizon, 1501)
    rng = np.random.default_rng(11)
    checked = near = 0
    for _ in range(300):
        reference = np.r_[lower+(upper-lower)*rng.uniform(.02, .98, 3), rng.uniform(-1., 1., 3),
                          rng.uniform(-1., 1., 3)*limits]
        targets = rng.uniform(-1., 1., (4, 3))*limits
        screen = path_clearance(reference, targets, times, .25, None, none, cfg)
        for target, row in zip(targets, screen):
            exact = np.min(flight_clearances(np.array([reference_step(reference, target, t, .25)[:3]
                                                       for t in dense]), cfg))
            assert row.min() <= exact + 1e-9
            checked += 1
            near += exact < .05
    assert checked == 1200 and near > 100
