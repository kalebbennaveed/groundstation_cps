"""DPCBF in the flight package without ROS: config, worker process, wire result, onset replay."""
import json
import multiprocessing as mp
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from dpcbf_controller.core.config import ExperimentConfig as ModelConfig
from dpcbf_controller.core.dpcbf import DPCBFController, dpcbf_config_from_mapping
from dpcbf_controller.core.reference import ReferenceSegment, reference_at
from dpcbf_controller.lab import original_lab_control
from dpcbf_controller.publication import PublicationState
from dpcbf_controller.worker import ControlWorker, dpcbf_wire_result

PACKAGE = Path(__file__).resolve().parents[1]
STATE = np.r_[[-1.0, -1.0, 6.5], [0.8, 0.0, 0.0], np.eye(3).ravel(), np.zeros(3)]
HEAD_ON = np.array([[0.2, -1.0, 6.5, 0.3, -0.5, 0.0, 0.0]])
GOAL = np.array([1.0, -1.0, 6.5])


@pytest.fixture(scope='module')
def flight():
    """The node's configuration: lab bounds, default model, YAML DPCBF options."""
    from dataclasses import replace
    params = yaml.safe_load((PACKAGE/'config/experiment.yaml').read_text())['dpcbf_controller']['ros__parameters']
    dcfg = dpcbf_config_from_mapping(json.loads(params['dpcbf_config_json']))
    return replace(original_lab_control(), max_obstacles=15), ModelConfig(), dcfg


def test_yaml_dpcbf_options_parse_and_dpcbf_is_default(flight):
    params = yaml.safe_load((PACKAGE/'config/experiment.yaml').read_text())['dpcbf_controller']['ros__parameters']
    assert params['algorithm'] == 'dpcbf'
    assert params['reference_screen_step'] == 0.
    assert params['attitude_source'] == 'flatness'
    assert 'reference_mode' not in params and 'dpcbf_state' not in params
    _, _, dcfg = flight
    assert dcfg.wall_braking == (1.0, 1.0, 0.5)
    assert dcfg.integrate_from == 'measured' and dcfg.body_rate_source == 'model'
    with pytest.raises(ValueError):
        dpcbf_config_from_mapping({'not_an_option': 1})


def test_wire_result_is_json_and_carries_x_next(flight):
    cfg, model, dcfg = flight
    decision = DPCBFController(cfg, model, dcfg).compute(STATE, GOAL, HEAD_ON)
    assert decision.status == 'filtered' and decision.certificate_valid
    wire = dpcbf_wire_result(decision)
    json.dumps(wire, default=lambda v: v.tolist(), allow_nan=False)   # the publisher IPC encoding
    np.testing.assert_array_equal(wire['reference'][:6], decision.next_state[:6])
    np.testing.assert_array_equal(wire['target'], wire['reference'][6:9])
    assert wire['accepted'] and not wire['recovery_active']


def test_worker_returns_a_bounded_reference_target_and_carries_omega(flight):
    """The DPCBF worker answers with a bounded target for the persistent reference. With a
    model_state (attitude_source=px4), omega comes from the previous result's x_next."""
    cfg, model, dcfg = flight
    recording = mp.get_context('spawn').Queue()
    worker = ControlWorker(cfg, model, dcfg, recording)
    try:
        deadline = time.monotonic()+180.
        ready = None
        while ready is None and time.monotonic() < deadline:
            ready = worker.poll()
            time.sleep(.02)
        assert ready and ready['kind'] == 'ready', ready
        x_prev = STATE.copy()
        x_prev[15:18] = [0.1, -0.2, 0.0]
        reference = np.r_[STATE[:6], np.zeros(3)]
        worker.submit(dict(sequence=1, generation=1, source_time=0., application_time=.05, state=STATE,
                           model_state=x_prev, obstacles=HEAD_ON, goal=GOAL, continuation_target=None,
                           persistent_reference=reference, reference_tau=.25, tracking_error=0.))
        reply = None
        while reply is None and time.monotonic() < deadline:
            reply = worker.poll()
            time.sleep(.005)
        assert reply['kind'] == 'result', reply
        assert reply['processing_seconds'] < cfg.dt
        result = reply['result']
        # The rotor certificate is reported separately; it does not cover the transmitted reference.
        assert result['accepted'] and result['rotor_certificate_valid'] and not result['certificate_valid']
        target = np.asarray(result['target'])
        assert target.shape == (3,) and np.all(np.abs(target) <= np.asarray(cfg.acceleration_limits)+1e-12)
        assert 'reference_recovery' in result
        row = recording.get(timeout=5.)[2]
        assert row['initial_source'] == 'measured_model_rates'
        np.testing.assert_array_equal(row['initial_state'][15:18], x_prev[15:18])   # omega carried
        np.testing.assert_array_equal(row['reference_acceleration_target'], target)
    finally:
        worker.close()


@pytest.fixture
def publication():
    state = PublicationState(original_lab_control(), .05, .25, .005)
    state.gui(True)
    assert state.start(state.epoch, [-2.53, -1.5, 6.5], 1.)
    segment, _, _ = state.prepare(1.)
    state.commit(segment, 1.)
    return state


def test_flight_rejects_direct_prediction_mode():
    with pytest.raises(ValueError, match='persistent'):
        PublicationState(original_lab_control(), .05, .25, .005, 'prediction')


def test_target_only_changes_future_reference(publication):
    now = publication.next_publication
    packet = dict(epoch=publication.epoch, base_publication=publication.publication_id,
                  application_time=now, target=[.4, 0., -.1], obstacles=[], obstacle_epoch=now-.02,
                  reference=[99.]*9)  # A prediction in a legacy packet must never replace p/v/a.
    assert publication.offer(packet, now-.02)
    segment, accepted, reason = publication.prepare(now)
    assert accepted and not reason
    np.testing.assert_array_equal(segment.reference, reference_at(publication.segment, now))
    np.testing.assert_array_equal(segment.target, packet['target'])


def test_dpcbf_reference_leaving_the_lab_holds(publication):
    now = publication.next_publication
    near_wall = np.r_[2.12, -1.5, 6.5, 2., 0., 0., 0., 0., 0.]
    publication.segment = ReferenceSegment(near_wall, np.zeros(3), now-.001)
    publication.position = near_wall[:3].copy()
    assert publication.offer(dict(epoch=publication.epoch, base_publication=publication.publication_id,
                                  application_time=now, target=[0., 0., 0.], obstacles=[],
                                  obstacle_epoch=now-.02), now-.02)
    segment, packet, reason = publication.prepare(now)
    assert packet is None and 'boundary' in reason
    np.testing.assert_array_equal(segment.reference, np.r_[publication.position, np.zeros(6)])


def test_missing_obstacle_snapshot_holds(publication):
    now = publication.next_publication
    assert publication.offer(dict(epoch=publication.epoch, base_publication=publication.publication_id,
                                  application_time=now, target=[0.5, 0., 0.]), now-.02)
    segment, packet, reason = publication.prepare(now)
    assert packet is None and 'obstacle snapshot' in reason
    np.testing.assert_array_equal(segment.reference, np.r_[publication.position, np.zeros(6)])


def test_first_two_flight_decisions_with_controlled_attitude(flight):
    """One-step sensitivity replay of the 2026-12-05 onset. The flight log has no onboard quaternion."""
    from dpcbf_controller.node import DPCBFNode
    from dpcbf_controller.px4_state import attitude_enu_flu

    cfg, model, dcfg = flight
    solver = DPCBFController(cfg, model, dcfg)
    requests = json.loads((PACKAGE/'test/fixtures/dpcbf_attitude_onset.json').read_text())['requests']
    north = {'flatness': [], 'px4': []}
    for req in requests:
        estimate = np.asarray(req['state'])
        old_rotation = estimate[6:15].reshape(3, 3)
        yaw_enu = np.arctan2(-old_rotation[0, 1], old_rotation[1, 1])
        half_heading = (np.pi/2-yaw_enu)/2
        level = attitude_enu_flu([np.cos(half_heading), 0., 0., np.sin(half_heading)])
        for source in north:
            receiver = SimpleNamespace(samples={'flat': (estimate,)}, attitude_source=source,
                                       attitude=(level, 1, 0.))
            answer = solver.compute(DPCBFNode.solver_state(receiver), req['goal'], req['obstacles'],
                                    model_state=req['model_state'])
            if source == 'flatness':
                np.testing.assert_allclose(answer.reference, req['recorded_reference'], atol=1e-6, rtol=0)
            north[source].append(answer.reference[7])
    print('First two published north acceleration predictions, recorded flatness %s, '
          'level-attitude test %s m/s²' % (np.round(north['flatness'], 3), np.round(north['px4'], 3)))
    assert abs(np.diff(north['flatness']).item()) > 11.
    assert abs(np.diff(north['px4']).item()) < 2.
