from __future__ import annotations
import numpy as np
import pytest
from scipy.integrate import solve_ivp

from dpcbf_controller.core.reference import ReferenceSegment, activate_target, reference_at, reference_step


def test_exact_reference_matches_independent_ode_integration():
    r = np.array([1., -2., 6., .2, -.3, .4, -.1, .7, -.2])
    u, tau, dt = np.array([1.3, -.9, .6]), .25, .73
    def ode(_, x):
        return np.r_[x[3:6], x[6:9], (u-x[6:9])/tau]
    numerical = solve_ivp(ode, (0., dt), r, rtol=2e-12, atol=2e-13).y[:, -1]
    np.testing.assert_allclose(reference_step(r, u, dt, tau), numerical, atol=3e-12)


def test_small_time_step_has_correct_derivative_and_no_cancellation():
    r = np.array([0., 0., 0., .2, -.3, .4, -.1, .7, -.2])
    u, tau, dt = np.array([1., -.5, .3]), .25, 1e-8
    np.testing.assert_allclose((reference_step(r, u, dt, tau)-r)/dt,
                               np.r_[r[3:6], r[6:9], (u-r[6:9])/tau], rtol=3e-7, atol=3e-8)
    np.testing.assert_array_equal(reference_step(r, u, 0., tau), r)


def test_candidate_activation_is_continuous_and_does_not_mutate_committed_history():
    original = np.array([1., 2., 6., .1, 0., 0., 0., 0., 0.])
    old = ReferenceSegment(original, [1., 0., 0.], 10., .25)
    original[:] = 999
    endpoint = reference_at(old, 10.05)
    accepted = activate_target(old, [-1., 0., 0.], 10.05)
    rejected = activate_target(old, [2., 2., 1.], 10.05)
    np.testing.assert_array_equal(accepted.reference, endpoint)
    np.testing.assert_array_equal(rejected.reference, endpoint)
    np.testing.assert_array_equal(reference_at(old, 10.05), endpoint)
    np.testing.assert_array_equal(reference_at(accepted, 10.05), endpoint)
    assert not np.array_equal(reference_at(accepted, 10.1), reference_at(old, 10.1))
    with pytest.raises(ValueError):
        old.reference[0] = 0
    with pytest.raises(ValueError, match="before"):
        reference_at(accepted, 10.04)
