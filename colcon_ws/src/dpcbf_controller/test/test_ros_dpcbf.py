"""Exercise the shipped and fine wall screens against the noisy nonlinear PX4 peer."""
import csv
csv.field_size_limit(10_000_000)
import json
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
import yaml
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

from dpcbf_controller.core.bounds import flight_clearances
from dpcbf_controller.core.plcbf import advance_obstacles
from dpcbf_controller.core.reference import reference_step
from dpcbf_controller.experiment import ned_enu
from dpcbf_controller.node import DPCBFNode
from dds_peer import Peer, enable, spin_for, spin_until


@pytest.fixture(scope='module', params=[
    'lab', 'fine_screen', 'mission_5', 'mission_8', 'mission_14',
])
def dpcbf_pair(tmp_path_factory, request):
    rclpy.init()
    config = Path(__file__).resolve().parents[1] / 'config/experiment.yaml'
    options = yaml.safe_load(config.read_text())['dpcbf_controller']['ros__parameters']
    if request.param == 'fine_screen':
        options['reference_screen_step'] = .01
    elif request.param.startswith('mission_'):
        options['obstacle_count'] = int(request.param.split('_')[1])
    options.update(vehicle_namespace='/test_px4', log_directory=str(tmp_path_factory.mktemp('dds_dpcbf')))
    node = DPCBFNode(parameter_overrides=[Parameter(k, value=v) for k, v in options.items()])
    peer = Peer(node.model, node.experiment.start_state[:3])
    peer.disturb_acceleration = True
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    spin_until(executor, lambda: not node.state_readiness_error(time.monotonic()) and peer.mission_pub.get_subscription_count() > 0)
    yield node, peer, executor
    executor.shutdown()
    peer.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


def test_dds_dpcbf_mission_reaches_hover(dpcbf_pair):
    node, peer, executor = dpcbf_pair
    assert node.algorithm == 'dpcbf' and node.recorder.metadata['algorithm'] == 'dpcbf'
    enable(node, peer, executor)
    spin_until(executor, lambda: node.fault or any(s['phase'] == 'hover' for s in peer.statuses), 180.)
    assert not node.fault
    assert len(node.experiment.initial_obstacles) == node.experiment_config.obstacle_count
    assert node.experiment.reached == node.experiment.goal_index >= 6
    spin_for(executor, 2.)
    assert not peer.watchdog[3], 'PX4 emulator entered LAND: gap %.3f s' % peer.watchdog[2]
    assert peer.watchdog[2] < .2
    assert all(np.min(flight_clearances(ned_enu(c.position), node.control_config)) >= 0. for c in peer.commands)
    assert all(np.isfinite(np.r_[c.position, c.velocity, c.acceleration]).all() for c in peer.commands)
    enable(node, peer, executor, False)
    spin_until(executor, lambda: not node.worker.busy)
    node.recorder.flush()
    with (node.recorder.path/'cycles.csv').open() as stream:
        cycles = list(csv.DictReader(stream))
    flying = [row for row in cycles if row['output_mode'] == 'dpcbf']
    assert len(flying) > 0.8*len(cycles), 'mostly DPCBF output, few holds'
    for row in flying:
        reference = np.array(json.loads(row['reference_enu']))
        target = np.array(json.loads(row['acceleration_target_enu']))
        jerk = ned_enu(json.loads(row['jerk_ned']))
        np.testing.assert_allclose(jerk, (target-reference[6:9])/node.profile.reference_tau, atol=2e-6)
        assert row['certificate_valid'] == 'False'  # a rotor certificate is not a wire certificate
        assert np.all(np.abs(target) <= node.control_config.acceleration_limits)
    with (node.recorder.path/'decisions.csv').open() as stream:
        decisions = list(csv.DictReader(stream))
    sources = {row['initial_source'] for row in decisions}
    assert node.dpcbf_state == 'propagated' and sources == {'measured'}, 'observer snapshot incl. omega'
    with (node.recorder.path/'requests.csv').open() as stream:
        requests = list(csv.DictReader(stream))
    assert all(len(json.loads(row['state'])) == 18 for row in requests)

    assert node.recorder.metadata['dpcbf_state'] == 'propagated'
    assert all(row['dpcbf_state'] == 'propagated' and not row['model_state'] for row in requests)
    assert all(float(row['reference_screen_step']) == node.reference_screen_step for row in requests)
    if peer.disturb_acceleration:
        assert node.attitude_source == 'flatness' and node.reference_mode == 'persistent'
        for previous, current in zip(cycles, cycles[1:]):
            if current['output_mode'] == 'hold' or int(current['publication_id']) != int(previous['publication_id'])+1:
                continue
            dt = float(current['monotonic'])-float(previous['monotonic'])
            expected = reference_step(json.loads(previous['reference_enu']),
                                      json.loads(previous['acceleration_target_enu']), dt, node.profile.reference_tau)
            np.testing.assert_allclose(json.loads(current['reference_enu']), expected, atol=1e-9, rtol=0)
        assert all(row['attitude_source'] == 'flatness' for row in requests)
        assert any(np.linalg.norm(json.loads(row['jerk_ned'])) > 0.1 for row in flying)

        # Check the emulated vehicle's measured path as well as the wire references.
        start = node.recorder.metadata['mission_start_monotonic']
        with (node.recorder.path/'vehicle_state.csv').open() as stream:
            samples = [(float(row['received_monotonic'])-start,
                        ned_enu([float(row[k]) for k in ('x', 'y', 'z')])) for row in csv.DictReader(stream)
                       if float(row['received_monotonic']) >= start]
        cfg = node.control_config
        minimum_clearance = float(np.min(flight_clearances(np.array([p for _, p in samples]), cfg)))
        with (node.recorder.path/'events.csv').open() as stream:
            clear_time = next(float(row['monotonic'])-start for row in csv.DictReader(stream)
                              if row['event'] in ('settling', 'hover'))
        minimum_separation = np.inf
        for elapsed, position in samples:
            if elapsed > clear_time:
                break
            spheres = advance_obstacles(node.experiment.initial_obstacles, elapsed, cfg.bounce_lower, cfg.bounce_upper)
            distances = np.linalg.norm(spheres[:, :3]-position, axis=1)-spheres[:, 3]-cfg.vehicle_radius
            minimum_separation = min(minimum_separation, distances.min())
        tilts = [tilt for timestamp, tilt in peer.tilt_samples if timestamp >= start]
        onset = [json.loads(row['acceleration_ned']) for row in cycles
                 if float(row['published_monotonic'])-start < 1.]
        assert len(onset) >= 15
        steps = np.linalg.norm(np.diff(onset, axis=0), axis=1)
        # The old flight reversed north acceleration by 11.08 m/s² in a single slot.
        print('Noisy DDS mission: %d obstacles, %.0f ms screen, %d goals, minimum measured wall clearance %.3f m, '
              'minimum sphere surface gap %.3f m, peak tilt %.1f deg, maximum first-second acceleration step %.3f m/s²' %
              (len(node.experiment.initial_obstacles), (node.reference_screen_step or cfg.dt)*1000,
               node.experiment.reached, minimum_clearance, minimum_separation, max(tilts), steps.max()))
        assert minimum_clearance >= 0., 'Measured path crossed an inset lab boundary'
        assert minimum_separation >= cfg.safety_margin, 'Emulated aircraft entered the virtual sphere safety margin'
        assert steps.max() < 5., 'Large acceleration jump during noisy-input mission onset'
