"""Flat-output adapter contracts, including delayed physical-state anchors."""
import math

import numpy as np
import pytest

from dpcbf_controller.core.config import VehicleConfig
from dpcbf_controller.core.controller import allocation_matrix
from dpcbf_controller.core.types import State
from dpcbf_controller.flat_observer import FlatStateObserver
from dpcbf_controller.reconstruction import reconstruct_quadrotor


@pytest.mark.parametrize('yaw', [0., .7, -math.pi/2, math.pi])
@pytest.mark.parametrize('acceleration', [[0., 0., 0.], [1.2, -.8, .4], [-2., 1., -1.]])
def test_flatness_reconstruction_force_heading_and_allocation(yaw, acceleration):
    vehicle = VehicleConfig()
    pv = np.array([1., -2., 6.5, .2, -.1, .4])
    q = reconstruct_quadrotor(pv, acceleration, yaw, vehicle)
    state = State.unpack(q)
    np.testing.assert_array_equal(q[:6], pv)
    np.testing.assert_allclose(state.rotation.T @ state.rotation, np.eye(3), atol=1e-14)
    assert np.linalg.det(state.rotation) == pytest.approx(1.)
    force = np.array(acceleration)+[0., 0., vehicle.gravity]
    thrust, *moment = allocation_matrix(vehicle) @ state.motor_speed**2
    np.testing.assert_allclose(state.rotation[:, 2]*thrust, vehicle.mass*force, atol=1e-12)
    np.testing.assert_allclose(moment, 0., atol=1e-14)
    np.testing.assert_array_equal(state.angular_velocity, np.zeros(3))
    # Source heading convention: b2 perpendicular to requested horizontal heading.
    assert state.rotation[:, 1] @ [math.cos(yaw), math.sin(yaw), 0.] == pytest.approx(0., abs=1e-14)


@pytest.mark.parametrize('acceleration,yaw', [
    ([0., 0., -9.81], 0.),  # free fall, no thrust direction
    ([1., 0., -9.81], 0.),  # heading parallel to thrust
    ([0., 0., 1e6], 0.),    # motor allocation exceeds model limit
    ([float('nan'), 0., 0.], 0.),
    ([0., 0., 0.], float('nan')),
])
def test_impossible_flat_measurements_rejected_without_clipping(acceleration, yaw):
    with pytest.raises(ValueError):
        reconstruct_quadrotor(np.zeros(6), acceleration, yaw, VehicleConfig())


def test_delayed_flat_sample_replays_motor_events_and_preserves_reference():
    vehicle = VehicleConfig()
    observer = FlatStateObserver(vehicle)
    pv = np.array([0., 0., 6.5, .2, 0., 0.])
    q = reconstruct_quadrotor(pv, [0., 0., 0.], .3, vehicle)
    observer.update_reconstruction(q, np.zeros(3), 10., arrival_time=10.02)
    held = np.r_[pv, [.3, .1, 0.]]
    observer.set_held_reference(held, 10.02, yaw=.3)
    first = q[18:22]*1.01
    second = q[18:22]*.99
    observer.update_motor_command(first, 10.02, source='shadow_controller')
    observer.update_motor_command(second, 10.04, source='shadow_controller')
    references = observer.snapshot(10.04).reference_history

    acc = np.array([.4, -.2, .1])
    q2 = reconstruct_quadrotor(pv, acc, .3, vehicle)
    # Received after the command at .04 but acquired before it.
    observer.update_reconstruction(q2, acc, 10.03, arrival_time=10.045)
    snapshot = observer.snapshot(10.05)
    motors_at_tick = first+(q2[18:22]-first)*np.exp(-.01/vehicle.motor_time_constant)
    expected_motors = second+(motors_at_tick-second)*np.exp(-.01/vehicle.motor_time_constant)
    np.testing.assert_allclose(snapshot.state[18:22], expected_motors, atol=1e-10)
    np.testing.assert_array_equal(snapshot.held_motor_command, second)
    np.testing.assert_array_equal(snapshot.held_reference, held)
    assert snapshot.reference_history == references
    assert snapshot.quality.valid and snapshot.quality.motor_estimated
    sources = dict(snapshot.quality.sources)
    assert sources['pose'] == 'flatness_acceleration_heading'
    assert sources['rates'] == 'flatness_zero_jerk_constant_yaw'
    assert all(value != 'telemetry' for value in sources.values())
    assert snapshot.prediction_epoch == 10.05
    # Full prediction evolves the rotation/rates; the reconstruction does not
    # freeze attitude or replace the subsequent nonlinear plant with a DI.
    assert not np.array_equal(snapshot.state[6:18], q2[6:18])
    # Prediction is read-only and its snapshot remains immutable.
    revision = observer.revision
    observer.snapshot(10.06)
    assert observer.revision == revision
    with pytest.raises(ValueError):
        snapshot.state[0] = 0.
    with pytest.raises(ValueError, match='Duplicate'):
        observer.update_reconstruction(q2, acc, 10.03, arrival_time=10.05)
    assert 'stale_pv' in observer.snapshot(10.3).quality.reasons


def test_reconstruction_at_acquisition_retains_all_22_coordinates():
    vehicle = VehicleConfig()
    observer = FlatStateObserver(vehicle)
    q = reconstruct_quadrotor([1., 2., 6., .1, .2, .3], [1., .5, .2], -.8, vehicle)
    observer.update_reconstruction(q, [1., .5, .2], 1.)
    observer.update_motor_command(q[18:22], 1., source='shadow_controller')
    result = observer.snapshot(1.)
    assert result.quality.valid
    np.testing.assert_array_equal(result.state, q)
