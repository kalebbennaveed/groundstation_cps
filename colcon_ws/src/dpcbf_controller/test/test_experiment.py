"""Regression tests against the original script, plus finite-goal completion."""
from dataclasses import replace
import csv
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from dpcbf_controller.core.plcbf import PLCBFConfig, advance_obstacles
from dpcbf_controller.experiment import Experiment, ExperimentConfig, ned_enu
from dpcbf_controller.recorder import Recorder

FIXTURE = Path(__file__).parent/'fixtures/scenario_reference.json'


def test_frames():
    np.testing.assert_array_equal(ned_enu([1, 2, 3]), [2, 1, -3])
    np.testing.assert_array_equal(ned_enu(ned_enu([1, 2, 3])), [1, 2, 3])


def test_shipped_scenario_matches_original_polygon_configuration():
    options = yaml.safe_load((Path(__file__).parents[1]/'config/experiment.yaml').read_text())['dpcbf_controller']['ros__parameters']
    original = json.loads(FIXTURE.read_text())['scenes'][6]
    for key, value in original['controller'].items():
        if key == 'flight_polygon':
            assert json.loads(options['controller.flight_polygon_json']) == value
        elif key != 'max_obstacles' and 'controller.'+key in options:
            assert options['controller.'+key] == value
    assert options['obstacle_count'] == 12
    assert options['controller.max_obstacles'] == 15
    assert options['seed'] == original['seed'] == 7
    assert options['obstacle_speed_range'] == [.45, .90]
    assert options['goal_count'] == 6
    assert options['minimum_mission_duration'] == 75.
    assert options['first_goal_enu'] == [0., 0., 6.5]
    assert options['final_goal_enu'] == [0., 0., 6.5]


def test_scenario_matches_original_script_fixtures():
    for scene in json.loads(FIXTURE.read_text())['scenes']:
        cfg = PLCBFConfig(**scene['controller'])
        exp = Experiment(cfg, ExperimentConfig(seed=scene['seed'], obstacle_count=scene['obstacle_count'], goal_count=6))
        np.testing.assert_allclose(exp.start_state, scene['start'], atol=1e-14)
        np.testing.assert_allclose(exp.goal, scene['goals'][0], atol=1e-14)
        exp.start(np.array(scene['start']), 10.)
        np.testing.assert_allclose(exp.obstacles, np.array(scene['initial_obstacles']).reshape(-1, 7), atol=1e-14)
        for i in range(5):
            state = np.r_[scene['goals'][i], np.zeros(3)]
            exp.update(state, 10.+scene['arrival_times'][i])
            np.testing.assert_allclose(exp.obstacles, np.array(scene['obstacles_at_arrival'][i]).reshape(-1, 7), atol=1e-13)
            np.testing.assert_allclose(exp.goal, scene['goals'][i+1], atol=1e-14)
            assert exp.reached == i+1
            assert exp.phase == 'running'


@pytest.mark.parametrize('count', [0, 1, 3, 10])
@pytest.mark.parametrize('goals', [1, 3, 6])
def test_exact_goal_count_and_latched_final_goal(count, goals):
    exp = Experiment(PLCBFConfig(), ExperimentConfig(obstacle_count=count, goal_count=goals, seed=7))
    exp.start(exp.start_state.copy(), 0.)
    assert len(exp.obstacles) == count
    assert exp.obstacle_ids == list(range(1, count+1))
    for i in range(goals):
        goal = exp.goal.copy()
        # Meet the original arrival criterion but not terminal hover criterion.
        state = np.r_[goal+[.2, 0., 0.], [.1, 0., 0.]]
        exp.update(state, (i+1)*10.)
        assert exp.reached == i+1
    assert exp.phase == 'settling'
    assert exp.goal_index == goals
    np.testing.assert_array_equal(exp.goal, goal)  # Do not capture measured offset.
    assert not len(exp.obstacles)
    assert exp.obstacle_ids == []
    exp.update(np.r_[goal, np.zeros(3)], 100.)
    assert exp.phase == 'hover'
    exp.update(np.r_[goal+[.3, 0., 0.], np.zeros(3)], 1000.)
    np.testing.assert_array_equal(exp.goal, goal)
    assert exp.reached == goals and exp.goal_index == goals


def test_all_obstacles_persist_and_reflect_until_final_goal():
    exp = Experiment(PLCBFConfig(), ExperimentConfig(obstacle_count=10, seed=7))
    state = exp.start_state.copy()
    exp.start(state, 0.)
    initial = exp.obstacles.copy()
    for now in [0., .05, 3., 10., 100., 1000.]:
        exp.update(state, now)
        assert exp.phase == 'running' and exp.reached == 0
        assert len(exp.obstacles) == 10
        np.testing.assert_allclose(exp.obstacles, advance_obstacles(initial, now,
            exp.control.bounce_lower, exp.control.bounce_upper), atol=1e-12)
        np.testing.assert_array_equal(exp.obstacles[:, 3], initial[:, 3])
        np.testing.assert_allclose(np.linalg.norm(exp.obstacles[:, 4:], axis=1),
                                   np.linalg.norm(initial[:, 4:], axis=1))
    with pytest.raises(ValueError, match='monotonic'):
        exp.update(state, 0.)


def test_arrival_requires_position_and_speed_and_crowded_retry_counts_once():
    exp = Experiment(PLCBFConfig(), ExperimentConfig(obstacle_count=0, seed=7, goal_count=2))
    exp.start(exp.start_state.copy(), 0.)
    goal = exp.goal.copy()
    exp.update(np.r_[goal, [1., 0., 0.]], 1.)
    assert exp.reached == 0
    exp.update(np.r_[goal+[.5, 0., 0.], np.zeros(3)], 2.)
    assert exp.reached == 0
    rng = exp.waypoints.rng
    class Crowded:
        def uniform(self, low, high):
            return goal.copy()  # All candidates too close to current robot.
    exp.waypoints.rng = Crowded()
    for now in [3., 4., 5.]:
        exp.update(np.r_[goal, np.zeros(3)], now)
        assert exp.reached == 1 and exp.goal_index == 1
    exp.waypoints.rng = rng
    exp.update(np.r_[goal, np.zeros(3)], 6.)
    assert exp.reached == 1 and exp.goal_index == 2


def test_seed_replay_restart_and_measured_position_does_not_redefine_goal():
    exp = Experiment(PLCBFConfig(), ExperimentConfig(seed=7))
    goal = exp.goal.copy()
    exp.start(exp.start_state.copy(), 0.)
    initial = exp.obstacles.copy()
    exp.update(np.r_[goal, np.zeros(3)], 3.)
    exp.start(exp.start_state.copy(), 10.)
    np.testing.assert_array_equal(exp.goal, goal)
    np.testing.assert_array_equal(exp.obstacles, initial)
    assert exp.reached == 0 and exp.goal_index == 1
    with pytest.raises(ValueError, match='overlaps'):
        exp.start(np.r_[initial[1, :3], np.zeros(3)], 20.)


@pytest.mark.parametrize('kwargs', [dict(obstacle_count=-1), dict(obstacle_count=True),
    dict(goal_count=0), dict(goal_count=True), dict(seed=-2), dict(obstacle_speed_range=(.9, .45)),
    dict(waypoint_margin=100.), dict(waypoint_tolerance=0.), dict(settle_speed=0.)])
def test_invalid_configuration(kwargs):
    with pytest.raises(ValueError):
        Experiment(PLCBFConfig(), ExperimentConfig(**kwargs))


def test_obstacle_count_must_fit_simultaneous_capacity():
    with pytest.raises(ValueError, match='obstacle_count'):
        Experiment(PLCBFConfig(max_obstacles=3), ExperimentConfig(obstacle_count=4))


def test_csv_saved_and_timing_summary(tmp_path):
    recorder = Recorder(tmp_path, {'seed': 7})
    recorder.row('goals', {'goal_index': 1, 'goal_enu': [1., 2., 3.]})
    recorder.row('obstacles', {'sequence': 1, 'obstacles_enu': np.zeros((10, 7))})
    recorder.timing(1, 4., 12., 50., worker_ms=7., available_ms=50.,
                    compute_budget_ms=40., worker_late=False, generation=1)
    # Under the nominal 50 ms period, but late for this request's actual deadline.
    recorder.timing(2, 8., 47., 50., worker_ms=45., available_ms=40.,
                    compute_budget_ms=40., worker_late=True, generation=1)
    summary = recorder.timing_summary()
    assert summary['worker_deadline_misses'] == summary['compute_budget_exceeded'] == 1
    assert summary['mean_worker_ms'] == 26.
    assert summary['max_request_to_result_ms'] == 47.
    recorder.close()
    metadata = json.loads((recorder.path / 'metadata.json').read_text())
    assert metadata['timing_summary']['callback_deadline_misses'] == 1
    assert metadata['timing_summary']['mean_compute_ms'] == 6.
    assert metadata['timing_summary'] == summary
    with (recorder.path/'timing.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert rows[1]['deadline_miss'] == rows[1]['worker_deadline_miss'] == 'True'
    assert float(rows[1]['available_ms']) < float(rows[1]['request_to_result_ms']) < float(rows[1]['period_ms'])
    assert rows[1]['callback_ms'] == rows[1]['request_to_result_ms']
    assert 'obstacles_enu' in (recorder.path / 'obstacles.csv').read_text()
    assert 'goal_index' in (recorder.path / 'goals.csv').read_text()


def test_requested_first_goal_preserves_start_obstacles_and_waypoint_rng():
    from dpcbf_controller.lab import original_lab_control
    cfg = original_lab_control()
    original = Experiment(cfg, ExperimentConfig())
    changed = Experiment(cfg, ExperimentConfig(first_goal_enu=(0., 0., 6.5)))
    np.testing.assert_array_equal(changed.goal, [0., 0., 6.5])
    np.testing.assert_array_equal(changed.start_state, original.start_state)
    original.start(original.start_state, 0.)
    for now in (0., 10.):
        changed.start(changed.start_state, now)
        np.testing.assert_array_equal(changed.goal, [0., 0., 6.5])
        np.testing.assert_array_equal(changed.obstacles, original.obstacles)
        assert changed.goals == [[0., 0., 6.5]]
        assert changed.waypoints.rng.bit_generator.state == original.waypoints.rng.bit_generator.state
        changed.update(np.r_[changed.goal, np.zeros(3)], now+1.)
        assert changed.reached == 1 and changed.goal_index == 2


@pytest.mark.parametrize('name', ['first_goal_enu', 'final_goal_enu'])
@pytest.mark.parametrize('goal', [(0.,0.,4.), (0.,0.,8.1), (20.,0.,6.5), (0.,float('nan'),6.5), (0.,0.)])
def test_configured_goal_obeys_lab_bounds(name, goal):
    from dpcbf_controller.lab import original_lab_control
    with pytest.raises(ValueError):
        Experiment(original_lab_control(), ExperimentConfig(**{name: goal}))


@pytest.mark.parametrize('goals', [1, 2, 6])
def test_configured_final_goal_preserves_middle_goals_and_hovers(goals):
    from dpcbf_controller.lab import original_lab_control
    cfg = original_lab_control()
    options = ExperimentConfig(first_goal_enu=(0., 0., 6.5), goal_count=goals)
    original = Experiment(cfg, options)
    changed = Experiment(cfg, replace(options, final_goal_enu=(0., 0., 6.5)))
    for start_time in (0., 100.):
        original.start(original.start_state, start_time)
        changed.start(changed.start_state, start_time)
        np.testing.assert_array_equal(changed.obstacles, original.obstacles)
        for i in range(goals):
            if i < goals-1:
                np.testing.assert_array_equal(changed.goal, original.goal)
                assert changed.waypoints.rng.bit_generator.state == original.waypoints.rng.bit_generator.state
            else:
                np.testing.assert_array_equal(changed.goal, [0., 0., 6.5])
            now = start_time+(i+1)*10.
            original.update(np.r_[original.goal, np.zeros(3)], now)
            changed.update(np.r_[changed.goal, np.zeros(3)], now)
            assert changed.reached == i+1
            if i < goals-1:
                assert changed.phase == 'running' and len(changed.obstacles) == 10
                np.testing.assert_array_equal(changed.obstacles, original.obstacles)
        assert changed.phase == 'hover' and changed.goal_index == goals
        assert len(changed.obstacles) == 0
        assert changed.goals[-1] == [0., 0., 6.5]
        changed.update(np.r_[changed.goal, np.zeros(3)], start_time+99.)
        assert changed.phase == 'hover' and changed.reached == goals
        np.testing.assert_array_equal(ned_enu(changed.goal), [0., 0., -6.5])


@pytest.mark.parametrize('duration', [-1., float('nan'), float('inf')])
def test_invalid_minimum_duration(duration):
    with pytest.raises(ValueError, match='minimum_mission_duration'):
        ExperimentConfig(minimum_mission_duration=duration)


def test_random_goals_continue_for_one_minute_then_return_on_arrival():
    from dpcbf_controller.lab import original_lab_control
    exp = Experiment(original_lab_control(), ExperimentConfig(obstacle_count=0,
        first_goal_enu=(0., 0., 6.5), final_goal_enu=(0., 0., 6.5), minimum_mission_duration=60.))
    for start in (100., 300.):
        exp.start(exp.start_state, start)
        for elapsed in range(0, 60, 5):
            exp.update(np.r_[exp.goal, np.zeros(3)], start+elapsed)
            assert exp.phase == 'running' and not exp.final_goal_active
        assert exp.reached > exp.config.goal_count
        active = exp.goal.copy()
        exp.update(np.r_[active+[.5, 0, 0], np.zeros(3)], start+60.)
        np.testing.assert_array_equal(exp.goal, active)  # Finish the current leg.
        exp.update(np.r_[active, np.zeros(3)], start+62.)
        assert exp.final_goal_active and exp.phase == 'running'
        np.testing.assert_array_equal(exp.goal, [0., 0., 6.5])
        count = exp.goal_index
        exp.update(np.r_[exp.goal, np.zeros(3)], start+67.)
        assert exp.phase == 'hover' and exp.reached == count
        exp.update(np.r_[exp.goal, np.zeros(3)], start+100.)
        assert exp.phase == 'hover' and exp.goal_index == count
