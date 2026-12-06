from __future__ import annotations
"""Input-affine PLCBF with persistent reference and event-timed nonlinear plant.

Layout of z (46 doubles): physical q22, generator r9, receiver-held r9,
held motor command4, seconds until publication, seconds until tracker tick.
Countdown clocks decrease at unit rate. At an event, reference sampling runs
before a coincident tracker update; both resets depend only on the state.
The controller acts on the held reference and the plant on the held command.

The input u is an acceleration TARGET: only generator a_dot contains u.
Rollout values use unnormalized conservative smooth minima, with one sample
at t=0 and one at the stated horizon. Four directional derivatives include
physical/reference flow, event phases, and obstacle motion. No input anchor,
finite-step input Taylor expansion, SQP, or candidate backtracking is used.

A fixed batch (QP, committed continuation, selected policy, stop) receives
nonlinear sampled admission, including a separate >=2s stopping check. This
is finite sampled model checking, not a hybrid or hardware invariance proof.
An explicit virtual-obstacle mode may keep supplying a checked candidate when
obstacle admission fails but its physical/reference wall and stopping checks
pass, preferring stop. That recovery has no obstacle-safety certificate.
"""

from dataclasses import asdict, dataclass
from functools import lru_cache
import json
import math
import time

import jax
import jax.numpy as jnp
import numpy as np

from .bounds import flight_clearances
from .config import ControllerConfig, VehicleConfig
from .controller import allocation_matrix, desired_rotation, geometric_wrench
from .dynamics import rigid_body_derivative
from .plcbf import PLCBFConfig, _advance_obstacles_jax, halfspace_box_fraction, solve_box_halfspace
from .reference import reference_step
from .types import Reference

jax.config.update("jax_enable_x64", True)

Q = slice(0, 22)
R = slice(22, 31)
HELD_R = slice(31, 40)
HELD_MOTOR = slice(40, 44)
PUBLICATION_CLOCK = 44
CONTROLLER_CLOCK = 45
AUGMENTED_SIZE = 46


@dataclass(frozen=True)
class AffineProfile:
    reference_tau: float = 0.25
    publication_dt: float = 0.05
    controller_dt: float = 0.01
    integration_dt: float = 0.01
    admission_dt: float = 0.005
    stop_horizon: float = 2.0
    stop_speed: float = 0.05
    stop_acceleration: float = 0.10
    rotation_tolerance: float = 0.02
    virtual_stop_horizon: float = 6.0

    def __post_init__(self):
        for key, value in asdict(self).items():
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"{key} must be finite and positive")
        if self.reference_tau < 5*self.integration_dt:
            raise ValueError("reference_tau must be at least five predictor integration steps")
        if self.stop_horizon < 2.0:
            raise ValueError("The independent stopping horizon must be at least 2 seconds")
        if self.virtual_stop_horizon < self.stop_horizon:
            raise ValueError("Virtual recovery cannot shorten the independent stopping horizon")
        if self.admission_dt > self.integration_dt:
            raise ValueError("admission_dt must not be coarser than integration_dt")


@dataclass
class AffineDecision:
    accepted: bool
    target: np.ndarray
    nominal: np.ndarray
    barrier: float
    qp_residual_unrelaxed: float
    slack: float
    certificate_valid: bool
    selected_index: int
    selected_policy: str
    policy_positions: np.ndarray
    values: np.ndarray
    admission_result: dict
    status: str
    timings: dict
    candidate_targets: np.ndarray
    candidate_checks: np.ndarray
    policy_names: tuple
    recovery_active: bool = False
    formulation: str = "continuous_affine_flow_with_sampled_hybrid_admission"

    @property
    def acceleration(self):
        """Compatibility alias: this is u, NOT the supplied acceleration a_r."""
        return self.target

    @property
    def compute_seconds(self):
        return self.timings["total_seconds"]

    @property
    def qp_residual(self):
        return self.qp_residual_unrelaxed

    @property
    def filter_active(self):
        return bool(np.linalg.norm(self.target-self.nominal) > 1e-7)

    @property
    def wall_feasible(self):
        return bool(self.admission_result["minimum_stopping_clearance"] >= -1e-9)


def project_rotation(matrix, *, xp=jnp):
    """Two differentiated Newton–Schulz steps on a validated SO(3) neighborhood."""
    q = matrix
    eye = xp.eye(3, dtype=q.dtype)
    for _ in range(2):
        q = 0.5*q @ (3.0*eye-q.T@q)
    return q


def _time_steps(duration, resolution):
    count = max(1, int(math.ceil(duration/resolution-1e-10)))
    return np.array([min(resolution, duration-i*resolution) for i in range(count)], dtype=float)


@lru_cache(maxsize=8)
def _kernels(cfg, profile, parameters):
    raw = json.loads(parameters)
    vehicle, gains = VehicleConfig(**raw["vehicle"]), ControllerConfig(**raw["gains"])
    allocation = jnp.asarray(allocation_matrix(vehicle))
    inverse_allocation = jnp.asarray(np.linalg.inv(allocation_matrix(vehicle)))
    wind, force = jnp.asarray(raw["wind"]), jnp.asarray(raw["external_force"])
    limits = jnp.asarray(cfg.acceleration_limits)
    bounce_lower, bounce_upper = jnp.asarray(cfg.bounce_lower), jnp.asarray(cfg.bounce_upper)
    horizon_steps = jnp.asarray(_time_steps(cfg.horizon, profile.integration_dt))
    admission_steps = jnp.asarray(_time_steps(cfg.dt, profile.admission_dt))
    stop_steps = jnp.asarray(_time_steps(profile.stop_horizon, profile.admission_dt))
    virtual_stop_steps = jnp.asarray(_time_steps(profile.virtual_stop_horizon, profile.admission_dt))
    # At most this many publication/tracker events can fall in one interval.
    max_splits = int(math.ceil(profile.integration_dt/profile.publication_dt)
                     + math.ceil(profile.integration_dt/profile.controller_dt) + 1)
    yaw = raw["yaw"]

    def motor_command(z):
        q, r = z[Q], z[HELD_R]
        heading = desired_rotation(r[6:9]+jnp.array([0., 0., vehicle.gravity]), yaw, xp=jnp)[:, 0]
        reference = Reference(r[:3], r[3:6], r[6:9], yaw, jnp.zeros(3), jnp.zeros(3), heading)
        wrench = geometric_wrench(q[:3], q[3:6], q[6:15].reshape(3, 3), q[15:18],
                                   reference, vehicle, gains, xp=jnp)
        squared = jnp.clip(inverse_allocation@wrench, 0., vehicle.max_motor_speed**2)
        return jnp.where(squared > 0, jnp.sqrt(jnp.maximum(squared, 1e-24)), 0.)

    def canonical(z):
        publish = z[PUBLICATION_CLOCK] <= 1e-12
        control = z[CONTROLLER_CLOCK] <= 1e-12
        z = z.at[HELD_R].set(jnp.where(publish, z[R], z[HELD_R]))
        z = z.at[PUBLICATION_CLOCK].set(jnp.where(publish, profile.publication_dt, z[PUBLICATION_CLOCK]))
        z = z.at[HELD_MOTOR].set(jnp.where(control, motor_command(z), z[HELD_MOTOR]))
        z = z.at[CONTROLLER_CLOCK].set(jnp.where(control, profile.controller_dt, z[CONTROLLER_CLOCK]))
        return z

    def physical_flow(q, command):
        return rigid_body_derivative(q, command, vehicle, allocation, wind, force, xp=jnp)

    def flow(z, target):
        r = z[R]
        return jnp.concatenate((physical_flow(z[Q], z[HELD_MOTOR]),
                                r[3:6], r[6:9], (target-r[6:9])/profile.reference_tau,
                                jnp.zeros(13), jnp.array([-1., -1.])))

    def policy(z, kind, direction, goal):
        r = z[R]
        desired = cfg.position_gain*(goal-r[:3])
        desired *= jnp.minimum(1., cfg.target_speed/jnp.sqrt(jnp.sum(desired*desired)+1e-12))
        nominal = cfg.velocity_gain*(desired-r[3:6]) - 0.5*r[6:9]
        radial = cfg.radial_gain*(cfg.target_speed*direction-r[3:6]) - 0.5*r[6:9]
        stop = -cfg.stop_gain*r[3:6] - 0.75*r[6:9]
        return jnp.clip(jnp.where(kind == 0, nominal, jnp.where(kind == 1, stop, radial)), -limits, limits)

    def smooth_step(z, target, h):
        q, command = z[Q], z[HELD_MOTOR]
        k1 = physical_flow(q, command)
        k2 = physical_flow(q+0.5*h*k1, command)
        k3 = physical_flow(q+0.5*h*k2, command)
        k4 = physical_flow(q+h*k3, command)
        q = q+h*(k1+2*k2+2*k3+k4)/6
        rotation = q[6:15].reshape(3, 3)
        orthogonality_error = rotation.T@rotation-jnp.eye(3)
        # The infinity norm bounds the spectral error of this symmetric
        # matrix. Reject a numerical step outside the validated projection
        # neighborhood instead of silently using Newton–Schulz globally.
        projectable = ((jnp.max(jnp.sum(jnp.abs(orthogonality_error), axis=1)) <= profile.rotation_tolerance)
                       & (jnp.linalg.det(rotation) > 0))
        rotation = jnp.where(projectable, project_rotation(rotation), jnp.full((3, 3), jnp.nan))
        q = q.at[6:15].set(rotation.ravel())
        z = z.at[Q].set(q)
        z = z.at[R].set(reference_step(z[R], target, h, profile.reference_tau, xp=jnp))
        return z.at[44:46].add(-h)

    @jax.custom_jvp
    def step_or_identity(z, target, h):
        return jax.lax.cond(h > 1e-14, lambda _: smooth_step(z, target, h), lambda _: z, None)

    @step_or_identity.defjvp
    def zero_interval_jvp(primals, tangents):
        z, target, h = primals
        dz, du, dh = tangents
        # At an event/grid tie, a zero-length post-reset interval acquires a
        # positive duration under the right-flow perturbation. Its exact
        # limiting derivative is the post-reset vector field, NOT zero. This
        # is the derivative of the actual RK4/exact-reference map at h=0.
        return jax.lax.cond(h > 1e-14,
                            lambda _: jax.jvp(smooth_step, primals, tangents),
                            lambda _: (z, dz+flow(z, target)*dh), None)

    def interval(z, target, elapsed, kind, direction, goal, feedback):
        z = canonical(z)
        def split(carry, _):
            x, u, remaining = carry
            h = jnp.maximum(0., jnp.minimum(remaining, jnp.minimum(x[44], x[45])))
            x = jax.lax.cond(h > 1e-14, lambda value: smooth_step(value, u, h), lambda value: value, x)
            publication = (x[44] <= 1e-12) & (h > 1e-14)
            x = canonical(x)
            u = jnp.where(publication & feedback, policy(x, kind, direction, goal), u)
            return (x, u, jnp.maximum(0., remaining-h)), None
        (z, target, _), _ = jax.lax.scan(split, (z, target, elapsed), None, length=max_splits)
        return z, target

    def schedule(clocks, steps):
        """Compute shared event durations before mapping physical policies.

        Event times have real derivatives with respect to both phase clocks.
        Sharing their primal schedule keeps zero-duration branches unbatched:
        vmap must not turn those branches into needless RK4 evaluations.
        """
        periods = jnp.array([profile.publication_dt, profile.controller_dt])
        def time_step(phases, elapsed):
            def split(carry, _):
                phase, remaining = carry
                event = jnp.where(phase[0] <= phase[1], phase[0], phase[1])
                h = jnp.where(event <= remaining, event, remaining)
                h = jnp.where(h >= 0, h, 0.)
                after = phase-h
                events = (after <= 1e-12) & (h > 1e-14)
                after = jnp.where(events, periods, after)
                rest = remaining-h
                return (after, jnp.where(rest >= 0, rest, 0.)), (h, events, after)
            (phases, _), pieces = jax.lax.scan(split, (phases, elapsed), None, length=max_splits)
            return phases, pieces
        return jax.lax.scan(time_step, clocks, steps)

    def scheduled_interval(z, target, pieces, kind, direction, goal, feedback):
        def split(carry, piece):
            x, u = carry
            h, events, clocks = piece
            x = step_or_identity(x, u, h)
            x = x.at[44:46].set(clocks)
            x = jax.lax.cond(events[0], lambda value: value.at[HELD_R].set(value[R]), lambda value: value, x)
            x = jax.lax.cond(events[1], lambda value: value.at[HELD_MOTOR].set(motor_command(value)), lambda value: value, x)
            u = jax.lax.cond(events[0] & feedback, lambda _: policy(x, kind, direction, goal), lambda _: u, None)
            return (x, u), None
        (z, target), _ = jax.lax.scan(split, (z, target), pieces)
        return z, target

    def clearance(z, obstacles, mask):
        distance = jnp.sqrt(jnp.sum((z[:3]-obstacles[:, :3])**2, axis=1)+1e-24)-1e-12
        spheres = distance-cfg.safety_scale*(obstacles[:, 3]+cfg.vehicle_radius+cfg.safety_margin)
        spheres = jnp.where(mask, spheres, jnp.inf)
        walls = flight_clearances(z[:3], cfg, jnp)
        return jnp.concatenate((spheres, walls))

    def rollout(z, obstacles, mask, kind, direction, goal, timing):
        u = policy(z, kind, direction, goal)
        initial = clearance(z, obstacles, mask)
        def step(carry, item):
            x, target, elapsed = carry
            h, pieces = item
            x, target = scheduled_interval(x, target, pieces, kind, direction, goal, True)
            elapsed += h
            obs = _advance_obstacles_jax(obstacles, elapsed, bounce_lower, bounce_upper)
            return (x, target, elapsed), (clearance(x, obs, mask), x[:3])
        _, (clearances, positions) = jax.lax.scan(step, (z, u, jnp.float64(0.)), (horizon_steps, timing))
        samples = jnp.concatenate((initial[None], clearances))
        if cfg.obstacle_temperature == cfg.time_temperature:
            # Exact algebraic fusion preserves every sample and the unnormalized soft minimum.
            value = -jax.scipy.special.logsumexp(-cfg.time_temperature*samples)/cfg.time_temperature
        else:
            per_time = -jax.scipy.special.logsumexp(-cfg.obstacle_temperature*samples, axis=1)/cfg.obstacle_temperature
            value = -jax.scipy.special.logsumexp(-cfg.time_temperature*per_time)/cfg.time_temperature
        return value, jnp.concatenate((z[None, :3], positions)), u

    def all_values(combined, mask, kinds, directions, goal):
        z = combined[:AUGMENTED_SIZE]
        obstacles = combined[AUGMENTED_SIZE:].reshape(cfg.max_obstacles, 7)
        _, timing = schedule(z[44:46], horizon_steps)
        return jax.vmap(lambda kind, direction: rollout(z, obstacles, mask, kind, direction, goal, timing))(kinds, directions)

    @jax.jit
    def evaluate(z, obstacles, mask, kinds, directions, goal):
        # Public wrappers supply one validated, canonical prepared state.
        obstacles = _advance_obstacles_jax(obstacles, 0., bounce_lower, bounce_upper)
        combined = jnp.concatenate((z, obstacles.ravel()))
        def with_aux(w):
            values, positions, targets = all_values(w, mask, kinds, directions, goal)
            return values, (positions, targets)
        obstacle_drift = jnp.concatenate((obstacles[:, 4:7], jnp.zeros((cfg.max_obstacles, 4))), axis=1)
        drift = jnp.concatenate((flow(z, jnp.zeros(3)), obstacle_drift.ravel()))
        input_directions = jnp.zeros((3, combined.shape[0])).at[:, 28:31].set(jnp.eye(3)/profile.reference_tau)
        def directional_jvp(tangent):
            return jax.jvp(with_aux, (combined,), (tangent,), has_aux=True)
        # Primal carry is shared and streamed alongside all four tangent
        # carries, avoiding materializing a complete linearization history.
        values, derivatives, (positions, targets) = jax.vmap(directional_jvp, out_axes=(None, 0, None))(
            jnp.concatenate((drift[None], input_directions)))
        lf, normals = derivatives[0], derivatives[1:].T
        rhs = -lf-cfg.cbf_alpha*(values-cfg.value_buffer)
        return values, positions, normals, rhs, lf, targets

    @jax.jit
    def values_only(z, obstacles, mask, kinds, directions, goal):
        return all_values(jnp.concatenate((canonical(z), obstacles.ravel())), mask, kinds, directions, goal)[:2]

    @jax.jit
    def directional(z, obstacles, mask, kinds, directions, goal, tangent):
        combined = jnp.concatenate((z, obstacles.ravel()))
        return jax.jvp(lambda w: all_values(w, mask, kinds, directions, goal)[0],
                       (combined,), (tangent,))

    def check_state(z, obstacles, mask):
        return jnp.array([jnp.min(clearance(z, obstacles, mask)),
                          jnp.min(flight_clearances(z[R][:3], cfg, jnp)),
                          jnp.min(flight_clearances(z[HELD_R][:3], cfg, jnp)),
                          jnp.min(flight_clearances(z[:3], cfg, jnp))])

    def stopping_check(nxt, goal, stopping_timing):
        """Identical sampled containment and settling checks for either horizon."""
        stop_target = policy(nxt, jnp.int32(1), jnp.zeros(3), goal)
        stop_initial = jnp.minimum(jnp.min(flight_clearances(nxt[:3], cfg, jnp)),
                                   jnp.min(flight_clearances(nxt[R][:3], cfg, jnp)))
        def stop_step(carry, pieces):
            x, target, low, finite = carry
            x, target = scheduled_interval(x, target, pieces, jnp.int32(1), jnp.zeros(3), goal, True)
            low = jnp.minimum(low, jnp.minimum(jnp.min(flight_clearances(x[:3], cfg, jnp)),
                                              jnp.min(flight_clearances(x[R][:3], cfg, jnp))))
            low = jnp.minimum(low, jnp.min(flight_clearances(x[HELD_R][:3], cfg, jnp)))
            return (x, target, low, finite & jnp.all(jnp.isfinite(x))), None
        (stopped, _, stopping, finite), _ = jax.lax.scan(stop_step,
            (nxt, stop_target, stop_initial, jnp.all(jnp.isfinite(nxt))), stopping_timing)
        # A final-step invalid rotation can leave position/velocity metrics
        # finite. Preserve validity of the entire augmented state, including
        # the initial state and every final sample, rather than only margins.
        stopping = jnp.where(finite, stopping, -jnp.inf)
        settling = jnp.minimum(profile.stop_speed-jnp.linalg.norm(stopped[3:6]),
                               profile.stop_speed-jnp.linalg.norm(stopped[R][3:6]))
        settling = jnp.minimum(settling, profile.stop_acceleration-jnp.linalg.norm(stopped[R][6:9]))
        return stopping, settling

    def one_admission(z, obstacles, mask, goal, candidate, kind, direction, current,
                      initial_timing, next_timing, stopping_timing):
        initial = check_state(z, obstacles, mask)
        def execute(carry, item):
            x, elapsed, minimum = carry
            h, pieces = item
            x, _ = scheduled_interval(x, candidate, pieces, kind, direction, goal, False)
            elapsed += h
            obs = _advance_obstacles_jax(obstacles, elapsed, bounce_lower, bounce_upper)
            minimum = jnp.minimum(minimum, check_state(x, obs, mask))
            return (x, elapsed, minimum), None
        (nxt, elapsed, minimum), _ = jax.lax.scan(execute, (z, jnp.float64(0.), initial), (admission_steps, initial_timing))
        obs_next = _advance_obstacles_jax(obstacles, elapsed, bounce_lower, bounce_upper)
        next_value, _, _ = rollout(nxt, obs_next, mask, kind, direction, goal, next_timing)
        decay = jnp.exp(-cfg.cbf_alpha*cfg.dt)
        residual = next_value-decay*current-(1-decay)*cfg.value_buffer
        # Independent stopping admission guards the physical and generated
        # reference positions. Obstacle avoidance remains in selected H above;
        # stopping in front of a moving obstacle is never presumed safe.
        stopping, settling = stopping_check(nxt, goal, stopping_timing)
        # Preserve the original six diagnostics, then append the separate
        # physical-wall minimum. Virtual collisions may invalidate minimum[0]
        # without invalidating the independent physical lab boundary check.
        return jnp.array([residual, minimum[0], jnp.minimum(minimum[1], minimum[2]),
                          stopping, settling, next_value, minimum[3]])

    def admit_impl(z, obstacles, mask, goal, candidates, kind, direction, current):
        # Prepared state; the checked public boundary performs canonicalization.
        next_clocks, initial_timing = schedule(z[44:46], admission_steps)
        _, next_timing = schedule(next_clocks, horizon_steps)
        _, stopping_timing = schedule(next_clocks, stop_steps)
        return jax.vmap(lambda u: one_admission(z, obstacles, mask, goal, u, kind, direction, current,
                                               initial_timing, next_timing, stopping_timing))(candidates)

    admit = jax.jit(admit_impl)

    @jax.jit
    def admit_qp(z, obstacles, mask, goal, target, kind, direction, current):
        return admit_impl(z, obstacles, mask, goal, target[None], kind, direction, current)[0]

    @jax.jit
    def admit_fallback(z, obstacles, mask, goal, targets, kind, direction, current):
        return admit_impl(z, obstacles, mask, goal, targets, kind, direction, current)

    @jax.jit
    def extended_stop(z):
        """Bounded virtual-only stop: execute one period, then allow more settling.

        There is no obstacle certificate here. Physical and both reference
        walls are checked at the same admission resolution for the full path.
        """
        # Prepared state; the checked public boundary performs canonicalization.
        goal = jnp.zeros(3)
        target = policy(z, jnp.int32(1), goal, goal)
        next_clocks, initial_timing = schedule(z[44:46], admission_steps)
        _, stopping_timing = schedule(next_clocks, virtual_stop_steps)
        def walls(x):
            return jnp.array([jnp.min(flight_clearances(x[:3], cfg, jnp)),
                jnp.minimum(jnp.min(flight_clearances(x[R][:3], cfg, jnp)),
                            jnp.min(flight_clearances(x[HELD_R][:3], cfg, jnp)))])
        def execute(carry, pieces):
            x, minimum, finite = carry
            x, _ = scheduled_interval(x, target, pieces, jnp.int32(1), goal, goal, False)
            return (x, jnp.minimum(minimum, walls(x)), finite & jnp.all(jnp.isfinite(x))), None
        (nxt, minimum, finite), _ = jax.lax.scan(execute,
            (z, walls(z), jnp.all(jnp.isfinite(z))), initial_timing)
        minimum = jnp.where(finite, minimum, -jnp.inf)
        stopping, settling = stopping_check(nxt, goal, stopping_timing)
        return jnp.array([minimum[0], minimum[1], stopping, settling])

    @jax.jit
    def advance(z, target, elapsed):
        z = canonical(z)
        def body(carry):
            x, remaining = carry
            h = jnp.minimum(profile.integration_dt, remaining)
            x, _ = interval(x, target, h, jnp.int32(0), jnp.zeros(3), jnp.zeros(3), False)
            return x, jnp.maximum(0., remaining-h)
        z, _ = jax.lax.while_loop(lambda c: c[1] > 1e-12, body, (z, elapsed))
        return z

    return dict(evaluate=evaluate, values=values_only, directional=directional, admit=admit,
                admit_qp=admit_qp, admit_fallback=admit_fallback, advance=advance,
                extended_stop=extended_stop,
                canonicalize=jax.jit(canonical), flow=jax.jit(flow),
                policy=jax.jit(policy), motor_command=jax.jit(motor_command))


class AffinePLCBFController:
    """Pure numerical authority used by ROS and the package-local live runtime."""

    def __init__(self, config: PLCBFConfig, experiment, profile: AffineProfile | None = None):
        self.config, self.experiment = config, experiment
        self.profile = profile or AffineProfile(publication_dt=config.dt,
                                               integration_dt=experiment.simulation.dt)
        if self.profile.integration_dt > min(.01, experiment.vehicle.motor_time_constant/2):
            raise ValueError("RK4 integration_dt must be <= .01 and <= motor_time_constant/2")
        if experiment.trajectory.yaw_rate != 0:
            raise ValueError("The unchanged tracker uses fixed yaw and zero angular feedforward")
        n = config.num_radial_policies
        index = np.arange(n)
        z = 1-2*(index+.5)/n
        angle = np.pi*(3-np.sqrt(5))*index
        radial = np.column_stack((np.sqrt(1-z*z)*np.cos(angle), np.sqrt(1-z*z)*np.sin(angle), z))
        self.directions = np.vstack((np.zeros((2, 3)), radial)).astype(np.float64)
        self.kinds = np.array([0, 1]+[2]*n, dtype=np.int32)
        self.names = ("nominal", "stop")+tuple(f"radial_{i}" for i in range(n))
        parameters = json.dumps(dict(vehicle=asdict(experiment.vehicle), gains=asdict(experiment.controller),
                                     wind=experiment.simulation.wind, external_force=experiment.simulation.external_force,
                                     yaw=experiment.trajectory.yaw), sort_keys=True)
        self.kernels = _kernels(config, self.profile, parameters)
        self.ready = False

    def _state(self, state):
        z = np.asarray(state, dtype=np.float64)
        if z.shape != (AUGMENTED_SIZE,) or not np.isfinite(z).all():
            raise ValueError("Expected a finite augmented state with 46 coordinates")
        rotation = z[6:15].reshape(3, 3)
        if (np.linalg.det(rotation) <= 0 or
                np.linalg.norm(rotation.T@rotation-np.eye(3), ord=2) > self.profile.rotation_tolerance):
            raise ValueError("Rotation is outside the validated Newton–Schulz neighborhood")
        if np.any(z[44:46] < -1e-10):
            raise ValueError("Negative event countdown; align/canonicalize the state at its true epoch")
        return z

    def initialize(self, physical_state, reference=None, held_reference=None, held_motor=None, phases=None):
        q = np.asarray(physical_state, dtype=float)
        if q.shape != (22,) or not np.isfinite(q).all():
            raise ValueError("initialize requires a finite physical 22-state")
        r = np.r_[q[:6], np.zeros(3)] if reference is None else np.asarray(reference, dtype=float)
        held = r if held_reference is None else np.asarray(held_reference, dtype=float)
        motor = q[18:22] if held_motor is None else np.asarray(held_motor, dtype=float)
        clocks = np.array([0., 0.]) if phases is None else np.asarray(phases, dtype=float)
        if r.shape != (9,) or held.shape != (9,) or motor.shape != (4,) or clocks.shape != (2,):
            raise ValueError("Expected reference9, held_reference9, held_motor4, and countdown phases2")
        return self.canonicalize(np.r_[q, r, held, motor, clocks])

    def canonicalize(self, state):
        return np.asarray(self.kernels["canonicalize"](self._state(state)))

    def flow(self, state, target):
        return np.asarray(self.kernels["flow"](self._state(state), self._target(target)))

    def _target(self, target):
        u = np.asarray(target, dtype=np.float64)
        if u.shape != (3,) or not np.isfinite(u).all():
            raise ValueError("Expected a finite three-axis acceleration target")
        return u

    def advance(self, state, target, elapsed):
        if not np.isfinite(elapsed) or elapsed < 0:
            raise ValueError("Prediction elapsed time must be finite and nonnegative")
        result = np.asarray(self.kernels["advance"](self._state(state), self._target(target), np.float64(elapsed)))
        if not np.isfinite(result).all():
            raise FloatingPointError("Prediction left the validated rotation/integration neighborhood")
        return result

    def _inputs(self, state, goal, obstacles, mask=None):
        z = self.canonicalize(state)
        goal = np.asarray(goal, dtype=np.float64)
        obs = np.asarray(obstacles, dtype=np.float64)
        if goal.shape != (3,) or not np.isfinite(goal).all() or obs.ndim != 2 or obs.shape[1] != 7 or not np.isfinite(obs).all():
            raise ValueError("Expected finite goal3 and obstacle rows [x,y,z,r,vx,vy,vz]")
        if len(obs) > self.config.max_obstacles:
            raise ValueError("Obstacle capacity exceeded; active shapes never recompile")
        active = np.ones(len(obs), dtype=bool) if mask is None else np.asarray(mask, dtype=bool)
        if active.shape != (len(obs),):
            raise ValueError("Obstacle presence mask must match the rows")
        if (np.any(obs[active, 3] < 0) or
                np.any(obs[active, :3]-obs[active, 3:4] < np.asarray(self.config.bounce_lower)-1e-8) or
                np.any(obs[active, :3]+obs[active, 3:4] > np.asarray(self.config.bounce_upper)+1e-8)):
            raise ValueError("Active reflecting spheres must already lie inside the bounce enclosure")
        padded = np.zeros((self.config.max_obstacles, 7), dtype=np.float64)
        padded[:, :3] = (np.asarray(self.config.bounce_lower)+self.config.bounce_upper)/2
        # Inactive caller slots may not contain unsafe arithmetic (e.g. a
        # radius larger than the room), even though their clearance is masked.
        padded[:len(obs)] = np.where(active[:, None], obs, padded[:len(obs)])
        present = np.zeros(self.config.max_obstacles, dtype=bool)
        present[:len(obs)] = active
        return z, goal, padded, present

    def evaluate(self, state, goal, obstacles, mask=None):
        z, goal, obs, present = self._inputs(state, goal, obstacles, mask)
        return self._evaluate_prepared(z, goal, obs, present)

    def _evaluate_prepared(self, z, goal, obs, present):
        """Internal boundary: inputs are already validated, padded and canonical."""
        values, positions, normals, rhs, lf, targets = map(np.asarray, self.kernels["evaluate"](
            z, obs, present, self.kinds, self.directions, goal))
        if not all(np.isfinite(item).all() for item in (values, positions, normals, rhs, lf, targets)):
            raise FloatingPointError("Nonfinite affine rollout or sensitivity; no candidate may be committed")
        limits = np.asarray(self.config.acceleration_limits)
        volumes = np.array([halfspace_box_fraction(a, b, -limits, limits) for a, b in zip(normals, rhs)])
        feasible = np.flatnonzero((values >= self.config.value_buffer) & (volumes > 0))
        positive = np.flatnonzero(values > 0)
        candidates = feasible if len(feasible) else positive if len(positive) else np.arange(len(values))
        if self.config.max_operator == "input_space" and len(positive):
            selected = max(candidates, key=lambda i: (round(volumes[i], 8), values[i], -i))
        else:
            selected = max(candidates, key=lambda i: (values[i], -i))
        return dict(values=values, policy_positions=positions, control_directions=normals,
                    constraint_rhs=rhs, drift_derivatives=lf, scores=volumes, selected_index=int(selected),
                    initial_policy_targets=targets)

    def rollout_values(self, state, goal, obstacles, mask=None):
        z, goal, obs, present = self._inputs(state, goal, obstacles, mask)
        return tuple(map(np.asarray, self.kernels["values"](z, obs, present, self.kinds, self.directions, goal)))

    def directional_values(self, state, goal, obstacles, state_tangent, obstacle_tangent=None, mask=None):
        """Diagnostic directional AD, including event timing; not a QP anchor."""
        z, goal, obs, present = self._inputs(state, goal, obstacles, mask)
        dz = np.asarray(state_tangent, dtype=np.float64)
        if dz.shape != (46,) or not np.isfinite(dz).all():
            raise ValueError("State tangent must have 46 finite coordinates")
        do = np.zeros_like(obs)
        if obstacle_tangent is not None:
            supplied = np.asarray(obstacle_tangent, dtype=np.float64)
            if supplied.shape != np.asarray(obstacles).shape or not np.isfinite(supplied).all():
                raise ValueError("Obstacle tangent must match the supplied obstacle rows")
            do[:len(supplied)] = supplied
        return tuple(map(np.asarray, self.kernels["directional"](
            z, obs, present, self.kinds, self.directions, goal, np.r_[dz, do.ravel()])))

    def nominal(self, state, goal):
        z = self._state(state)
        return np.asarray(self.kernels["policy"](z, np.int32(0), self.directions[0], np.asarray(goal, dtype=np.float64)))

    def admit_candidates(self, state, goal, obstacles, candidates, selected_index, current_value, mask=None):
        z, goal, obs, present = self._inputs(state, goal, obstacles, mask)
        targets = np.asarray(candidates, dtype=np.float64)
        if targets.shape != (4, 3) or not np.isfinite(targets).all():
            raise ValueError("Admission has exactly four finite candidate targets")
        index = int(selected_index)
        if not 0 <= index < len(self.names):
            raise ValueError("Unknown policy")
        return self._admit_prepared(z, goal, obs, present, targets, index, current_value)

    def _admit_prepared(self, z, goal, obs, present, targets, index, current_value):
        return np.asarray(self.kernels["admit"](z, obs, present, goal, targets,
                                                self.kinds[index], self.directions[index], np.float64(current_value)))

    def extended_stop_check(self, state):
        """Return physical/reference interval walls, extended-stop wall, settling."""
        return self._extended_stop_prepared(self.canonicalize(state))

    def _extended_stop_prepared(self, state):
        return np.asarray(self.kernels["extended_stop"](state))

    def compute(self, state, goal, obstacles, mask=None, continuation_target=None, *, virtual_obstacles=False, require_terminal_settling=True):
        """Return obstacle-certified admission or explicitly labeled virtual recovery.

        Recovery uses only the already checked candidate batch, retains every
        physical/reference-wall and stopping check, and never changes
        ``accepted`` or ``certificate_valid`` to true. Callers must opt in only
        for a scene known to contain exclusively synthetic obstacles. Priority
        is stop, selected policy, QP, then committed continuation.

        The ROS adapter disables only the terminal settling threshold. Rollout
        geometry, dynamics, policies, QP and all clearance checks are unchanged;
        the terminal settling margin remains available as a diagnostic.
        """
        if not isinstance(virtual_obstacles, (bool, np.bool_)):
            raise ValueError("virtual_obstacles must be an explicit boolean")
        if not isinstance(require_terminal_settling, (bool, np.bool_)):
            raise ValueError("require_terminal_settling must be an explicit boolean")
        clearance_columns = [1, 2, 3, 4] if require_terminal_settling else [1, 2, 3]
        recovery_columns = [2, 3, 4, 6] if require_terminal_settling else [2, 3, 6]
        started = time.perf_counter()
        z, goal, obs, present = self._inputs(state, goal, obstacles, mask)
        evaluation = self._evaluate_prepared(z, goal, obs, present)
        evaluated = time.perf_counter()
        index = evaluation["selected_index"]
        normal, rhs = evaluation["control_directions"][index], float(evaluation["constraint_rhs"][index])
        value = float(evaluation["values"][index])
        nominal = evaluation["initial_policy_targets"][0]
        limits = np.asarray(self.config.acceleration_limits)
        qp, slack, qp_status = solve_box_halfspace(nominal, -limits, limits, normal, rhs)
        if qp_status == "infeasible" and self.config.use_slack:
            qp, slack, qp_status = solve_box_halfspace(nominal, -limits, limits, normal, rhs, self.config.slack_penalty)
        selected_target = evaluation["initial_policy_targets"][index]
        stop = evaluation["initial_policy_targets"][1]
        continuation = stop if continuation_target is None else self._target(continuation_target)
        candidates = np.stack((qp, continuation, selected_target, stop))
        solved = time.perf_counter()
        affine_residuals = candidates@normal-rhs
        # The scalar host branch is outside the candidate vmap. QP success
        # skips all fallback computation, but only after every original check.
        checks = np.full((4, 7), np.nan, dtype=np.float64)
        candidate_evaluated = np.array([True, False, False, False])
        checks[0] = np.asarray(self.kernels["admit_qp"](z, obs, present, goal, candidates[0],
            self.kinds[index], self.directions[index], np.float64(value)))
        qp_passes = bool(np.isfinite(checks[0]).all() and checks[0, 0] >= -1e-7
            and np.min(checks[0, clearance_columns]) >= -1e-9 and affine_residuals[0] >= -1e-7
            and value >= 0 and np.all(np.abs(candidates[0]) <= limits+1e-10)
            and slack <= 1e-7 and qp_status != "infeasible")
        if not qp_passes:
            checks[1:] = np.asarray(self.kernels["admit_fallback"](z, obs, present, goal, candidates[1:],
                self.kinds[index], self.directions[index], np.float64(value)))
            candidate_evaluated[1:] = True
        admissible = (np.isfinite(checks).all(axis=1) & (checks[:, 0] >= -1e-7)
                      & (np.min(checks[:, clearance_columns], axis=1) >= -1e-9)
                      & (affine_residuals >= -1e-7) & (value >= 0)
                      & np.all(np.abs(candidates) <= limits+1e-10, axis=1))
        # A softened QP is a diagnostic candidate, never an accepted command.
        if slack > 1e-7 or qp_status == "infeasible":
            admissible[0] = False
        indices = np.flatnonzero(admissible)
        accepted = bool(len(indices))
        chosen = int(indices[0]) if accepted else 1
        # Virtual spheres are experimental scoring objects. If their barrier
        # cannot be maintained, a sampled wall-checked candidate can be sent;
        # neither the obstacle residual nor its certificate is relabeled.
        # Each row already checks its target over the execution interval and
        # a subsequent feedback stop. Preserve those same checks for every
        # alternative; do not use a failing stop as permission to skip them.
        recovery_valid = (np.isfinite(checks).all(axis=1)
                          & (np.min(checks[:, recovery_columns], axis=1) >= -1e-9)
                          & np.isfinite(candidates).all(axis=1)
                          & np.all(np.abs(candidates) <= limits+1e-10, axis=1)
                          & (not accepted and bool(virtual_obstacles) and bool(np.any(present))))
        recovery_priority = np.array([3, 2, 0, 1])
        recovery_indices = recovery_priority[recovery_valid[recovery_priority]]
        recovery = bool(len(recovery_indices))
        if recovery:
            chosen = int(recovery_indices[0])
        extended_checks = None
        extended_valid = False
        # A terminal timeout is distinct from failed containment. Only a stop
        # that remained inside every short-horizon wall but had not settled
        # may request the longer, prewarmed virtual recovery check.
        if (require_terminal_settling and not accepted and not recovery and virtual_obstacles and np.any(present)
                and np.isfinite(checks[3]).all()
                and np.min(checks[3, [2, 3, 6]]) >= -1e-9
                and checks[3, 4] < -1e-9
                and np.isfinite(stop).all() and np.all(np.abs(stop) <= limits+1e-10)):
            extended_checks = self._extended_stop_prepared(z)
            extended_valid = bool(np.isfinite(extended_checks).all() and np.min(extended_checks) >= -1e-9)
            if extended_valid:
                recovery, chosen = True, 3
                recovery_valid[3] = True
        labels = ("qp", "committed_continuation", "selected_policy", "stop")
        reason = "admitted_"+labels[chosen] if accepted else "virtual_obstacle_recovery" if recovery else "admission_rejected"
        detail = dict(accepted=accepted, terminal_settling_required=bool(require_terminal_settling),
                      candidate=labels[chosen] if accepted or recovery else None,
                      reason=reason, nonlinear_residual=float(checks[chosen, 0]),
                      minimum_physical_clearance=float(checks[chosen, 1]),
                      minimum_physical_wall_clearance=float(extended_checks[0] if extended_valid else checks[chosen, 6]),
                      minimum_reference_clearance=float(extended_checks[1] if extended_valid else checks[chosen, 2]),
                      minimum_stopping_clearance=float(extended_checks[2] if extended_valid else checks[chosen, 3]),
                      stopping_settling_margin=float(extended_checks[3] if extended_valid else checks[chosen, 4]),
                      recovery_active=recovery,
                      recovery_stopping_horizon_seconds=(self.profile.virtual_stop_horizon if extended_valid else self.profile.stop_horizon) if recovery else None,
                      extended_stop_checked=extended_checks is not None,
                      extended_stop_valid=extended_valid,
                      extended_stop_wall_clearance=None if extended_checks is None else float(extended_checks[2]),
                      extended_stop_settling_margin=None if extended_checks is None else float(extended_checks[3]),
                      candidate_labels=list(labels),
                      candidate_evaluated=candidate_evaluated.tolist(),
                      candidate_check_status=["evaluated" if done else "not_evaluated" for done in candidate_evaluated],
                      candidate_valid=[bool(valid) if done else None for valid, done in zip(admissible, candidate_evaluated)],
                      candidate_recovery_valid=[bool(valid) if done else None for valid, done in zip(recovery_valid, candidate_evaluated)],
                      qp_status=qp_status, qp_slack=float(slack))
        ended = time.perf_counter()
        return AffineDecision(accepted, candidates[chosen].copy(), nominal, value,
                              float(affine_residuals[chosen]), float(slack) if chosen == 0 else 0.,
                              accepted, index, self.names[index], evaluation["policy_positions"],
                              evaluation["values"], detail, reason,
                              dict(evaluation_seconds=evaluated-started, qp_seconds=solved-evaluated,
                                   admission_seconds=ended-solved, total_seconds=ended-started),
                              candidates, checks, self.names, recovery_active=recovery)

    def warmup(self, physical_state=None, goal=None):
        if physical_state is None:
            center = (np.asarray(self.config.flight_lower)+self.config.flight_upper)/2
            speed = np.sqrt(self.experiment.vehicle.mass*self.experiment.vehicle.gravity /
                            (4*self.experiment.vehicle.thrust_coefficient))
            physical_state = np.r_[center, np.zeros(3), np.eye(3).ravel(), np.zeros(3), np.full(4, speed)]
        state = self.initialize(physical_state)
        goal = state[:3].copy() if goal is None else np.asarray(goal, dtype=float)
        empty = np.empty((0, 7))
        self.flow(state, np.zeros(3))
        self.advance(state, np.zeros(3), self.config.dt)
        self.rollout_values(state, goal, empty)
        self.directional_values(state, goal, empty, np.zeros(46))
        extended = self.extended_stop_check(state)
        if not np.isfinite(extended).all() or np.min(extended) < -1e-9:
            raise RuntimeError("Harmless private extended-stop warmup failed containment or settling")
        self.nominal(state, goal)
        np.asarray(self.kernels["motor_command"](state))
        result = self.compute(state, goal, empty, continuation_target=np.zeros(3))
        if not result.accepted:
            raise RuntimeError("Harmless private warmup did not pass physical/reference/stopping admission")
        # Compile both staged sizes and the checked four-row diagnostic API
        # before readiness, independent of which path harmless hover takes.
        prepared, prepared_goal, obs, present = self._inputs(state, goal, empty)
        index, value = result.selected_index, result.barrier
        self._admit_prepared(prepared, prepared_goal, obs, present, result.candidate_targets, index, value)
        np.asarray(self.kernels["admit_qp"](prepared, obs, present, prepared_goal, result.candidate_targets[0],
            self.kinds[index], self.directions[index], np.float64(value)))
        np.asarray(self.kernels["admit_fallback"](prepared, obs, present, prepared_goal, result.candidate_targets[1:],
            self.kinds[index], self.directions[index], np.float64(value)))
        self.ready = True
        return result

    def compilation_counts(self):
        """Diagnostic cache counters; supported inputs reuse these signatures."""
        return {name: function._cache_size() for name, function in self.kernels.items()}
