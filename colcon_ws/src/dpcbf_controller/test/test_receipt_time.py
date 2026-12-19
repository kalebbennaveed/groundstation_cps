"""Exercise the real input callbacks without starting ROS or the solver."""
from types import SimpleNamespace, MethodType

import numpy as np
import pytest
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition

import dpcbf_controller.node as runtime
from dpcbf_controller.flat_observer import FlatStateObserver


@pytest.fixture
def receiver():
    rows = []
    logger = SimpleNamespace(info=lambda *args: None, warning=lambda *args: None)
    model = runtime.ModelConfig()
    node = SimpleNamespace(state=None, state_valid=False, state_error='No state received',
        samples={}, resets={}, attitude_source='flatness', control_config=runtime.PLCBFConfig(),
        attitude=None, attitude_error='Waiting for PX4 VehicleAttitude', ready_reported=False, position_stamp=0,
        enabled=False, observer_needs_reset=False, logging_error='', options={'state_timeout': .15}, model=model,
        get_logger=lambda: logger, ros_seconds=lambda: 0.,
        recorder=SimpleNamespace(row=lambda name, row: rows.append((name, row))))
    for name in ('record', 'receive', 'on_state', 'on_attitude', 'report_input_ready', 'solver_state', 'state_readiness_error'):
        setattr(node, name, MethodType(getattr(runtime.DPCBFNode, name), node))
    return node, rows


def local_position(publication, sample):
    msg = VehicleLocalPosition()
    msg.timestamp, msg.timestamp_sample = publication, sample
    msg.x, msg.y, msg.z = -1.5, -2.53, -6.5
    msg.xy_valid = msg.z_valid = msg.v_xy_valid = msg.v_z_valid = True
    msg.heading_good_for_control = True
    msg.heading = np.pi/2
    return msg


@pytest.mark.parametrize('enabled', [False, True])
def test_recorded_epoch_jump_backward_zero_and_repeated_stamps_use_local_time(receiver, monkeypatch, enabled):
    node, rows = receiver
    node.enabled = enabled
    node.resets['vehicle_state'] = (0, 0, 0, 0, 0)
    node.observer = FlatStateObserver(node.model.vehicle, node.model.controller)
    def fail(reason):
        pytest.fail('Unexpected input fault: '+reason)
    node.request_hold = fail
    stamps = [(252125842, 252125483), (1792289737358380, 1792289737357901),
              (1_000_000, 990_000), (1_000_000, 990_000), (0, 0)]
    for i, (publication, sample) in enumerate(stamps):
        now = 100.+i*.01
        monkeypatch.setattr(runtime.time, 'monotonic', lambda: now)
        msg = local_position(publication, sample)
        # A repeated source stamp still carries the latest received payload.
        msg.x += i*.01
        node.on_state(msg)
        assert node.state_valid and not node.state_readiness_error(now)
        assert node.samples['flat'][-1] == now
        np.testing.assert_allclose(node.state[:3], [-2.53, msg.x, 6.5])
        assert rows[-1][1]['state_epoch_monotonic'] == now
        assert rows[-1][1]['received_monotonic'] == now
        assert rows[-2][1]['timestamp'] == publication
        assert rows[-2][1]['timestamp_sample'] == sample
        if enabled:
            assert node.observer._times['pv'] == node.observer._arrivals['pv'] == now
    assert 'since receipt' in node.state_readiness_error(now+.151)


def test_first_valid_message_is_ready_without_calibration(receiver, monkeypatch):
    node, rows = receiver
    monkeypatch.setattr(runtime.time, 'monotonic', lambda: 100.)
    node.on_state(local_position(0, 0))
    assert not node.state_readiness_error(100.)
    assert not node.state_readiness_error(100.149)
    assert 'since receipt' in node.state_readiness_error(100.151)
    assert len(rows) == 2

def test_onboard_attitude_is_required_aligned_and_independent_of_acceleration(receiver, monkeypatch):
    node, rows = receiver
    node.attitude_source = 'px4'
    now = [100.]
    monkeypatch.setattr(runtime.time, 'monotonic', lambda: now[0])
    position = local_position(1_000_000, 1_000_000)
    position.ax = -6.83  # north, from the first recorded pre-landing decision
    node.on_state(position)
    assert 'VehicleAttitude' in node.state_readiness_error(now[0])
    att = VehicleAttitude()
    att.q = [float(np.sqrt(.5)), 0., 0., float(np.sqrt(.5))]  # facing east, level
    att.timestamp_sample = 1_000_000
    node.on_attitude(att)
    assert not node.state_readiness_error(now[0])
    np.testing.assert_allclose(node.solver_state()[6:15].reshape(3, 3), np.eye(3), atol=1e-6)
    before = node.solver_state()
    now[0] += .05
    position.ax = 6.99
    position.timestamp_sample += 50_000
    node.on_state(position)
    np.testing.assert_array_equal(node.solver_state(), before)
    # Check both body and world bases with a non-level known FRD->NED attitude.
    att.q = [.5, .5, .5, .5]
    att.timestamp_sample = position.timestamp_sample
    node.on_attitude(att)
    np.testing.assert_allclose(node.solver_state()[6:15].reshape(3, 3),
                               [[1, 0, 0], [0, 0, -1], [0, 1, 0]], atol=1e-6)
    # New host receipts of a frozen attitude cannot keep the controller ready.
    now[0] += .151
    node.on_state(position)
    node.on_attitude(att)
    assert 'Stale VehicleAttitude' in node.state_readiness_error(now[0])
    att.timestamp_sample += 60_000
    node.on_attitude(att)
    assert 'sample times' in node.state_readiness_error(now[0])
    position.timestamp_sample = att.timestamp_sample
    node.on_state(position)
    assert not node.state_readiness_error(now[0])
    reasons = []
    node.enabled = True
    node.request_hold = reasons.append
    att.q = [0., 0., 0., 0.]
    node.on_attitude(att)
    assert 'Invalid VehicleAttitude' in reasons[-1]
    assert node.state_readiness_error(now[0]) == reasons[-1]
    assert any(name == 'vehicle_attitude' for name, _ in rows)


@pytest.mark.parametrize('source,mode', [('flatness', 'propagated'), ('px4', 'measured')])
def test_solver_request_uses_one_consistent_state_at_a_time(receiver, monkeypatch, source, mode):
    node, rows = receiver
    monkeypatch.setattr(runtime.time, 'monotonic', lambda: 10.)
    node.attitude_source, node.dpcbf_state = source, mode
    position = local_position(1_000_000, 1_000_000)
    position.vy = .4
    position.ax = .6
    node.on_state(position)
    if source == 'px4':
        attitude = VehicleAttitude()
        attitude.q = [float(np.sqrt(.5)), 0., 0., float(np.sqrt(.5))]
        attitude.timestamp_sample = position.timestamp_sample
        node.on_attitude(attitude)
    measured, acceleration, received = node.samples['flat']
    node.observer = FlatStateObserver(node.model.vehicle, node.model.controller)
    node.observer.update_reconstruction(measured, acceleration, received)
    reference = np.r_[measured[:3], np.zeros(6)]
    node.observer.set_held_reference(reference, received)
    node.observer.update_motor_command(measured[18:22]*[1.01, .99, 1., 1.], received, source='shadow_controller')
    snapshot = node.observer.snapshot(10.02)
    assert not np.allclose(snapshot.state[15:18], measured[15:18])
    node.experiment_config = runtime.ExperimentConfig(obstacle_count=0)
    node.experiment = runtime.Experiment(runtime.original_lab_control(), node.experiment_config)
    node.experiment.start(measured[:6], received)
    node.profile = runtime.AffineProfile()
    node.segment = runtime.ReferenceSegment(reference, np.zeros(3), received)
    node.sequence = node.generation = 0
    node.next_publication = 10.05
    node.reference_screen_step = .01
    node.dpcbf_model_state = measured[:18].copy()
    node.dpcbf_model_state[15:18] = [1., 2., 3.]
    submitted = []
    node.worker = SimpleNamespace(submit=submitted.append)
    node.publish_obstacles = lambda obstacles: None
    runtime.DPCBFNode.submit(node, 10.02, snapshot)
    request, = submitted
    if source == 'flatness':
        np.testing.assert_array_equal(request['state'], snapshot.state[:18])
        assert request['model_state'] is None
    else:
        np.testing.assert_array_equal(request['state'][:6], measured[:6])
        np.testing.assert_allclose(request['state'][6:15].reshape(3, 3), np.eye(3), atol=1e-6)
        np.testing.assert_array_equal(request['model_state'], node.dpcbf_model_state)
    assert request['tracking_error'] == pytest.approx(np.linalg.norm(request['state'][:3]-reference[:3]))
    assert request['reference_screen_step'] == .01
    assert next(row for name, row in rows if name == 'requests')['dpcbf_state'] == mode
