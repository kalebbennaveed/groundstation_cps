import numpy as np
import pytest

from dpcbf_controller.core.plcbf import advance_obstacles
from dpcbf_controller.core.reference import ReferenceSegment
from dpcbf_controller.lab import original_lab_control
from dpcbf_controller.persistent_reference import acceleration_target, select_reference_target, sphere_centers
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
