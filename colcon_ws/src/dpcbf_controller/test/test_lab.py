from dataclasses import replace

import numpy as np
import pytest

from dpcbf_controller.core.bounds import flight_clearances
from dpcbf_controller.experiment import Experiment, ExperimentConfig
from dpcbf_controller.lab import original_lab_control, validate_lab_bounds


@pytest.mark.parametrize('changes', [
    {'flight_lower': (-3.33, -4.53, 4.99)},
    {'flight_upper': (2.13, 1.53, 8.01)},
    {'flight_lower': (-3.33, -4.53, 5.)},
    {'flight_upper': (2.13, 1.53, 8.)},
    {'flight_lower': (-4., -4.53, 5.27)},
    {'flight_polygon': ()},
    {'flight_polygon': ((-3.6,-4.8),(2.4,-4.8),(2.4,1.8),(-3.6,1.8))},
    {'bounce_lower': (-3.6, -4.8, 0.)},
])
def test_invalid_override_cannot_bypass_original_boundary(changes):
    with pytest.raises(ValueError, match='lab|bounds'):
        validate_lab_bounds(replace(original_lab_control(), **changes))


@pytest.mark.parametrize('seed', [0, 7, 29, 439])
def test_every_goal_including_terminal_goal_stays_in_polygon_and_height(seed):
    cfg = original_lab_control()
    validate_lab_bounds(cfg)
    exp = Experiment(cfg, ExperimentConfig(seed=seed, obstacle_count=0, goal_count=100))
    exp.start(exp.start_state.copy(), 0.)
    for index in range(100):
        goal = exp.goal.copy()
        assert 5.27 <= goal[2] <= 7.73
        assert np.min(flight_clearances(goal, cfg)) >= 0.
        if index:
            assert 5.92-1e-12 <= goal[2] <= 7.08+1e-12
            assert np.min(flight_clearances(goal, cfg)) >= .65-1e-12
        exp.update(np.r_[goal, np.zeros(3)], float(index))
    assert exp.phase == 'hover' and exp.reached == 100
    np.testing.assert_array_equal(exp.goal, goal)
