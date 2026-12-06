from __future__ import annotations
"""Convert a double-integrator reference into quadrotor tracking targets.

The conversion assumes zero jerk and snap and computes the desired heading,
body angular velocity, and angular acceleration from acceleration and yaw.
"""

import numpy as np

from .controller import desired_rotation
from .types import Reference


def flat_state_to_reference(position, velocity, acceleration, gravity=9.81, yaw=0.0, yaw_rate=3.0/8.0, yaw_acceleration=0.0) -> Reference:
    x, v, a = (np.asarray(value, dtype=float) for value in (position, velocity, acceleration))
    if any(value.shape != (3,) for value in (x, v, a)) or not np.isfinite(np.r_[x, v, a, gravity, yaw, yaw_rate, yaw_acceleration]).all():
        raise ValueError("Flat-state conversion needs finite three-vectors and yaw derivatives")
    force = a + np.array([0.0, 0.0, gravity])
    tau = np.linalg.norm(force)
    if tau < 1e-9:
        raise ValueError("Desired force is zero; flat-state attitude is undefined")
    b = force / tau
    heading = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    c = float(b @ heading)
    denominator = float(np.sum(np.cross(b, heading)**2))
    if denominator < 1e-12:
        raise ValueError("Flat-state conversion is singular when force and heading are parallel")
    # For zero jerk/snap b is constant. Differentiate the actual projected
    # heading construction, rather than treating yaw as a body-axis angle.
    c_dot = float(b @ np.array([-np.sin(yaw), np.cos(yaw), 0.0])) * yaw_rate
    omega = np.array([0.0, 0.0, b[2] * yaw_rate / denominator])
    alpha = np.array([0.0, 0.0, b[2] * (yaw_acceleration / denominator
                     + 2.0 * c * c_dot * yaw_rate / denominator**2)])
    rotation = desired_rotation(force, yaw)
    return Reference(x, v, a, yaw, omega, alpha, rotation[:, 0])
