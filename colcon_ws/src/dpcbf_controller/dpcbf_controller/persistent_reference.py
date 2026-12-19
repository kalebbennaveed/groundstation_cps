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


def path_clearance(reference, targets, times, tau, centers, obstacles, config, tracking_error=0.,
                   sphere_half_step=None):
    """Conservative centre clearance between samples of a held-target reference.

    Every sample is padded by half the sample step times a speed bound, so the clearance also covers
    the path between samples. sphere_half_step (default: half the sample step) can keep a larger pad
    on the sphere rows than on the wall rows."""
    # Exact position from reference_step, broadcast over targets and times.
    t = times[:, None]
    accel_weight = tau * (t + tau*np.expm1(-t/tau))
    offset = reference[:3] + t*reference[3:6] + accel_weight*reference[6:9]
    positions = offset + (.5*t*t-accel_weight)*targets[:, None, :]
    peak_a = np.maximum(np.linalg.norm(reference[6:9]), np.linalg.norm(targets, axis=1))
    speed = np.linalg.norm(reference[3:6]) + peak_a[:, None]*times[-1]
    half_step = .5*(times[1]-times[0])
    sphere_half_step = half_step if sphere_half_step is None else sphere_half_step
    wall = flight_clearances(positions, config).min(axis=-1) - half_step*speed
    if not len(obstacles):
        return wall-tracking_error
    gaps = np.linalg.norm(positions[:, :, None, :]-centers, axis=-1) - obstacles[:, 3]
    gaps -= (config.vehicle_radius+config.safety_margin
             + sphere_half_step*(speed[:, :, None] + np.linalg.norm(obstacles[:, 4:7], axis=1)))
    return np.minimum(wall, gaps.min(axis=-1))-tracking_error


def select_reference_target(reference, proposal, obstacles, delay, tracking_error, config, tau, step=0.):
    """Prefer the rotor-derived target. Screen its exact reference over the configured horizon.

    step [s]: sample spacing of the screen; 0 = config.dt. path_clearance pads every sample by half a
    step times the path's speed bound, which for a reference at rest is the candidate's peak
    acceleration times the horizon. At 50 ms that pad (>= 0.0375 m at 1 m/s^2, 0.075 m at 2 m/s^2)
    also applies at t = 0, so a reference parked closer than the pad to the wall box fails every
    moving candidate, including those leading away from the wall; only the stop target passes and
    the reference stays parked (wall trap). A finer step shrinks the wall pad in proportion.

    The sphere rows keep the pad of a config.dt step whatever the sample step. That pad also keeps
    the reference a few centimetres further from the spheres than the 0.12 m margin: in the
    2026-12-16 sim batches a 10 ms pad on the sphere rows cut the median closest sphere gap by
    0.035 m, while 10 ms samples with the 50 ms sphere pad fixed the wall trap and kept the sphere
    rows at least as strict as the default screen (when step divides config.dt, its samples include
    the default's). See outputs/dpcbf/walltrap_1216/REPORT.md.
    """
    step = float(step) if step else float(config.dt)
    if not np.isfinite(step) or step <= 0.:
        raise ValueError('reference screen step must be positive')
    times = np.linspace(0., config.horizon, 1+int(np.ceil(config.horizon/step - 1e-9)))
    centers = sphere_centers(obstacles, times+delay, config)
    def clearance(targets):
        return path_clearance(reference, targets, times, tau, centers, obstacles, config, tracking_error,
                              .5*float(config.dt))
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
