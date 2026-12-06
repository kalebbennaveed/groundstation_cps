"""Map the rotor QP's intervention to a bounded target for the persistent reference."""
from itertools import product

import numpy as np
from .core.bounds import flight_clearances

TARGET_DIRECTIONS = np.asarray(list(product((-1., 0., 1.), repeat=3)))


def shifted_velocity(state, rho_z):
    rotation = state[6:15].reshape(3, 3)
    return state[3:6] + rotation @ np.cross(state[15:18], [0., 0., rho_z])


def acceleration_target(config, rho_z, reference, goal, rotor_state, nominal_rotor_state):
    """PLCBF reference tracking plus the average acceleration correction of the DPCBF safety point.

    Both rotor predictions start at the same measured state. Subtracting the
    bounded nominal prediction cancels acceleration already present at that state.
    """
    desired = config.position_gain * (goal-reference[:3])
    desired *= min(1., config.target_speed / np.sqrt(desired @ desired + 1e-12))
    limits = np.asarray(config.acceleration_limits)
    tracking = np.clip(config.velocity_gain*(desired-reference[3:6]) - .5*reference[6:9], -limits, limits)
    correction = (shifted_velocity(rotor_state, rho_z)-shifted_velocity(nominal_rotor_state, rho_z))/config.dt
    return np.clip(tracking+correction, -limits, limits), tracking, correction


def sphere_centers(obstacles, elapsed, config):
    """Vectorized exact reflections for the same box and radii as advance_obstacles."""
    lo = np.asarray(config.bounce_lower)+obstacles[:, 3:4]
    span = np.asarray(config.bounce_upper)-obstacles[:, 3:4]-lo
    phase = (obstacles[None, :, :3] - lo + elapsed[:, None, None]*obstacles[None, :, 4:7]) % (2*span)
    return lo + np.minimum(phase, 2*span-phase)


def path_clearance(reference, targets, times, tau, centers, obstacles, config, tracking_error=0.):
    """Conservative centre clearance between samples of a held-target reference."""
    # Exact position from reference_step, broadcast over targets and times.
    t = times[:, None]
    accel_weight = tau * (t + tau*np.expm1(-t/tau))
    offset = reference[:3] + t*reference[3:6] + accel_weight*reference[6:9]
    positions = offset + (.5*t*t-accel_weight)*targets[:, None, :]
    peak_a = np.maximum(np.linalg.norm(reference[6:9]), np.linalg.norm(targets, axis=1))
    speed = np.linalg.norm(reference[3:6]) + peak_a[:, None]*times[-1]
    half_step = .5*(times[1]-times[0])
    wall = flight_clearances(positions, config).min(axis=-1) - half_step*speed
    if not len(obstacles):
        return wall-tracking_error
    gaps = np.linalg.norm(positions[:, :, None, :]-centers, axis=-1) - obstacles[:, 3]
    gaps -= (config.vehicle_radius+config.safety_margin
             + half_step*(speed[:, :, None] + np.linalg.norm(obstacles[:, 4:7], axis=1)))
    return np.minimum(wall, gaps.min(axis=-1))-tracking_error


def select_reference_target(reference, proposal, obstacles, delay, tracking_error, config, tau):
    """Prefer the rotor-derived target. Screen its exact reference over the configured horizon."""
    times = np.linspace(0., config.horizon, 1+int(np.ceil(config.horizon/config.dt)))
    centers = sphere_centers(obstacles, times+delay, config)
    def clearance(targets):
        return path_clearance(reference, targets, times, tau, centers, obstacles, config, tracking_error)
    raw_min = float(clearance(proposal[None, :]).min())
    if raw_min >= 0.:
        return proposal, raw_min, raw_min
    limits = np.asarray(config.acceleration_limits)
    choices = np.vstack((proposal, np.clip(-config.stop_gain*reference[3:6]-.75*reference[6:9], -limits, limits),
                         TARGET_DIRECTIONS*limits))
    margins = clearance(choices)
    worst = margins.min(axis=1)
    feasible = np.flatnonzero(worst >= 0.)
    if len(feasible):
        index = feasible[np.argmin(np.linalg.norm(choices[feasible]-proposal, axis=1))]
    else:
        # Pick a recovery with the least integrated penetration. The publisher
        # separately requires that the actual next segment passes its checks.
        index = np.argmin(np.sum(np.minimum(margins, 0.)**2, axis=1))
    return choices[index], raw_min, float(worst[index])
