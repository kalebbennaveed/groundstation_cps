from __future__ import annotations
"""Flat-output measurements -> an estimated 22-state rollout initial condition.

Reuse Kaleb's zero-jerk/zero-snap flatness conversion. Heading is held constant
locally (zero yaw rate and acceleration). Motor speeds are equilibrium
estimates from the ideal thrust/moment allocation, not rotor telemetry.
This reconstruction omits drag and rotor transients; the unchanged nonlinear
rollout plant includes them. Nothing in this module publishes a command.
"""

import numpy as np

from .core.controller import allocation_matrix, desired_rotation
from .core.flatness import flat_state_to_reference
from .core.types import State


def reconstruct_quadrotor(state, acceleration, yaw, vehicle):
    """Use measured [p,v], net world acceleration and world yaw, in SI units."""
    x, a = np.asarray(state, dtype=float), np.asarray(acceleration, dtype=float)
    if x.shape != (6,) or a.shape != (3,) or not np.isfinite(np.r_[x, a, yaw]).all():
        raise ValueError('Flatness reconstruction needs finite [p,v], acceleration and heading')
    specific_force = a + np.array([0., 0., vehicle.gravity])
    rotation = desired_rotation(specific_force, yaw)
    reference = flat_state_to_reference(x[:3], x[3:6], a, gravity=vehicle.gravity,
                                       yaw=yaw, yaw_rate=0.0, yaw_acceleration=0.0)
    omega, alpha = reference.angular_velocity, reference.angular_acceleration
    inertia = np.asarray(vehicle.inertia)
    thrust = vehicle.mass*np.linalg.norm(specific_force)
    moment = inertia*alpha + np.cross(omega, inertia*omega)
    squared = np.linalg.solve(allocation_matrix(vehicle), np.r_[thrust, moment])
    # Reject inconsistent reconstructions instead of clipping the initial state.
    if (not np.isfinite(squared).all() or np.any(squared < 0.)
            or np.any(squared > vehicle.max_motor_speed**2)):
        raise ValueError('Reconstructed rotor speeds exceed the vehicle model limits')
    packed = State(x[:3], x[3:6], rotation, omega, np.sqrt(squared)).pack()
    if not np.isfinite(packed).all():
        raise ValueError('Nonfinite flatness reconstruction')
    return packed
