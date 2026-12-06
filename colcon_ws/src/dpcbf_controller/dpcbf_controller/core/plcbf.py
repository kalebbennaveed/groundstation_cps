from __future__ import annotations
"""JAX policy-library CBF for a world-frame 3D double integrator.

Port of the rollout/AD/input-space selection in the author's
``plcbf/examples/nl_quad3d/{controller,policies}.py``. No sibling checkout is
required. State is [p, v], input is net acceleration (no gravity), obstacles
are rows [x, y, z, radius, vx, vy, vz]. Six wall clearances join the sphere
clearances in the rollout value. A separate sampled-data braking guard keeps
the commanded DI in the flight box, without slack or state clamping.
"""

from dataclasses import dataclass
from functools import lru_cache
import math
import time

import jax
import jax.numpy as jnp
import numpy as np

from .bounds import BoundarySafetyError, flight_clearances, guard_boundary_command

# Float64 matters near active QP constraints and in differentiated minima.
jax.config.update("jax_enable_x64", True)


@dataclass(frozen=True)
class PLCBFConfig:
    dt: float = 0.05
    horizon: float = 1.5
    acceleration_limits: tuple = (2.0, 2.0, 1.0)
    flight_lower: tuple = (-4.0, -2.3, 0.0)
    flight_upper: tuple = (1.0, 1.8, 5.0)
    flight_polygon: tuple = () # Physical XY perimeter; empty retains legacy centre-box mode.
    bounce_lower: tuple = (-4.5, -2.8, -0.5)
    bounce_upper: tuple = (1.5, 2.3, 5.5)
    vehicle_radius: float = 0.15
    safety_margin: float = 0.12
    safety_scale: float = 1.0
    cbf_alpha: float = 2.2
    value_buffer: float = 0.08
    obstacle_temperature: float = 45.0
    time_temperature: float = 45.0
    num_radial_policies: int = 18
    target_speed: float = 0.8
    position_gain: float = 1.2
    velocity_gain: float = 2.5
    radial_gain: float = 2.0
    stop_gain: float = 3.0
    slack_penalty: float = 1e4
    max_operator: str = "input_space"
    use_slack: bool = True
    max_obstacles: int = 12

    def __post_init__(self):
        if len(self.flight_polygon):
            polygon = np.asarray(self.flight_polygon, dtype=float)
            if polygon.ndim != 2 or polygon.shape[1] != 2 or len(polygon) < 3 or not np.isfinite(polygon).all():
                raise ValueError("flight_polygon needs at least three finite XY vertices")
            edge = np.roll(polygon, -1, axis=0) - polygon
            area = np.sum(polygon[:, 0]*np.roll(polygon[:, 1], -1) - polygon[:, 1]*np.roll(polygon[:, 0], -1))
            if np.any(np.linalg.norm(edge, axis=1) < 1e-9) or abs(area) < 1e-9:
                raise ValueError("flight_polygon must have nonzero edges and area")
            object.__setattr__(self, 'flight_polygon', tuple(map(tuple, polygon.tolist())))
        for name in ("acceleration_limits", "flight_lower", "flight_upper", "bounce_lower", "bounce_upper"):
            arr = np.asarray(getattr(self, name), dtype=float)
            if arr.shape != (3,) or not np.isfinite(arr).all():
                raise ValueError(f"{name} must contain three finite values")
            object.__setattr__(self, name, tuple(arr.tolist()))
        if np.any(np.asarray(self.acceleration_limits) <= 0):
            raise ValueError("acceleration_limits must be positive")
        for prefix in ("flight", "bounce"):
            if np.any(np.asarray(getattr(self, prefix + "_upper")) <= getattr(self, prefix + "_lower")):
                raise ValueError(f"{prefix}_upper must exceed {prefix}_lower")
        for name in ("dt", "horizon", "cbf_alpha", "obstacle_temperature", "time_temperature", "target_speed", "position_gain", "velocity_gain", "radial_gain", "stop_gain", "slack_penalty"):
            if not np.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"{name} must be finite and positive")
        for name in ("vehicle_radius", "safety_margin", "value_buffer"):
            if not np.isfinite(getattr(self, name)) or getattr(self, name) < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if not np.isfinite(self.safety_scale) or self.safety_scale < 1:
            raise ValueError("safety_scale must be finite and >= 1")
        for name in ("num_radial_policies", "max_obstacles"):
            if isinstance(getattr(self, name), bool) or not isinstance(getattr(self, name), int) or getattr(self, name) < 1:
                raise ValueError(f"{name} must be a positive integer")
        if self.horizon < self.dt or self.horizon / self.dt > 1000:
            raise ValueError("horizon must contain between 1 and 1000 steps")
        if self.max_operator not in ("input_space", "value"):
            raise ValueError("max_operator must be 'input_space' or 'value'")

    @property
    def horizon_steps(self):
        return int(math.floor(self.horizon / self.dt + 1e-9))


@dataclass
class ControlResult:
    acceleration: np.ndarray
    nominal: np.ndarray
    barrier: float
    slack: float
    status: str
    selected_policy: str
    filter_active: bool
    wall_feasible: bool
    qp_residual: float
    compute_seconds: float
    certificate_valid: bool = True
    policy_positions: np.ndarray | None = None
    policy_values: np.ndarray | None = None
    selected_index: int | None = None
    policy_names: tuple[str, ...] = ()
    nonlinear_residual: float | None = None
    linearized_volume: float | None = None


def _advance_obstacles_jax(obstacles, dt, lower, upper):
    low, high = lower + obstacles[:, 3:4], upper - obstacles[:, 3:4]
    span = high - low
    phase = jnp.mod(obstacles[:, :3] + dt * obstacles[:, 4:7] - low, 2 * span)
    forward = phase < span
    position = low + jnp.where(forward, phase, 2 * span - phase)
    velocity = jnp.where(forward, obstacles[:, 4:7], -obstacles[:, 4:7])
    # At a wall choose the right-hand (inward) velocity, including dt=0.
    velocity = jnp.where(phase == 0, jnp.abs(velocity), velocity)
    velocity = jnp.where(phase == span, -jnp.abs(velocity), velocity)
    return jnp.concatenate((position, obstacles[:, 3:4], velocity), axis=1)


def advance_obstacles(obstacles, dt, lower, upper):
    """Exact sphere-center reflection, including multiple bounces in one step."""
    obs = np.asarray(obstacles, dtype=float).reshape(-1, 7)
    lo, hi = np.asarray(lower) + obs[:, 3:4], np.asarray(upper) - obs[:, 3:4]
    if not np.isfinite(obs).all() or not np.isfinite(dt) or dt < 0 or np.any(hi <= lo) or np.any(obs[:, 3] < 0):
        raise ValueError("Invalid obstacle geometry or time step")
    span = hi - lo
    phase = np.mod(obs[:, :3] + dt * obs[:, 4:7] - lo, 2 * span)
    forward = phase < span
    position = lo + np.where(forward, phase, 2 * span - phase)
    velocity = np.where(forward, obs[:, 4:7], -obs[:, 4:7])
    velocity = np.where(phase == 0, np.abs(velocity), velocity)
    velocity = np.where(phase == span, -np.abs(velocity), velocity)
    return np.concatenate((position, obs[:, 3:4], velocity), axis=1)


def _nominal_jax(state, goal, cfg):
    desired = cfg.position_gain * (goal - state[:3])
    desired *= jnp.minimum(1.0, cfg.target_speed / jnp.sqrt(jnp.sum(desired**2) + 1e-12))
    return jnp.clip(cfg.velocity_gain * (desired - state[3:]), -jnp.array(cfg.acceleration_limits), jnp.array(cfg.acceleration_limits))


@lru_cache(maxsize=16)
def _compiled_evaluator(cfg):
    """Share the JIT executable across repeated case studies with identical config."""
    lower, upper = jnp.array(cfg.flight_lower), jnp.array(cfg.flight_upper)
    bounce_lo, bounce_hi = jnp.array(cfg.bounce_lower), jnp.array(cfg.bounce_upper)
    limits = jnp.array(cfg.acceleration_limits)

    def policy(state, kind, direction, goal):
        radial = cfg.radial_gain * (cfg.target_speed * direction - state[3:])
        stop = -cfg.stop_gain * state[3:]
        return jnp.clip(jnp.where(kind == 0, _nominal_jax(state, goal, cfg), jnp.where(kind == 1, stop, radial)), -limits, limits)

    def value(state, obstacles, mask, kind, direction, goal):
        def scan_step(carry, _):
            x, obs = carry
            u = policy(x, kind, direction, goal)
            nxt = jnp.concatenate((x[:3] + cfg.dt*x[3:] + 0.5*cfg.dt**2*u, x[3:] + cfg.dt*u))
            obs_next = _advance_obstacles_jax(obs, cfg.dt, bounce_lo, bounce_hi)
            return (nxt, obs_next), (nxt, obs_next)

        _, (states, obs_states) = jax.lax.scan(scan_step, (state, obstacles), None, length=cfg.horizon_steps)
        states = jnp.concatenate((state[None], states))
        obs_states = jnp.concatenate((obstacles[None], obs_states))
        distance = jnp.sqrt(jnp.sum((states[:, None, :3] - obs_states[:, :, :3])**2, axis=-1) + 1e-12)
        radius = (obs_states[:, :, 3] + cfg.vehicle_radius + cfg.safety_margin) * cfg.safety_scale
        spheres = jnp.where(mask[None], distance - radius, jnp.inf)
        # User bounds already specify safe center positions; do not subtract
        # the vehicle radius from them a second time.
        walls = flight_clearances(states[:, :3], cfg, jnp)
        clearance = jnp.concatenate((spheres, walls), axis=1)
        per_time = -jax.scipy.special.logsumexp(-cfg.obstacle_temperature * clearance, axis=1) / cfg.obstacle_temperature
        barrier = -jax.scipy.special.logsumexp(-cfg.time_temperature * per_time) / cfg.time_temperature
        # Return the exact states used by this value as auxiliary diagnostics.
        # has_aux keeps the differentiated scalar and its gradients unchanged.
        return barrier, states

    value_grad = jax.value_and_grad(value, argnums=(0, 1), has_aux=True)

    @jax.jit
    def evaluate(state, obstacles, mask, kinds, directions, goal):
        return jax.vmap(lambda kind, direction: value_grad(state, obstacles, mask, kind, direction, goal))(kinds, directions)

    return evaluate


def wall_acceleration_box(state, cfg):
    """Hard ZOH interval + endpoint full-braking viability, independently per axis.

    A feasible state can hold any command in this box for cfg.dt, remain in
    bounds throughout the interval, and still brake before a wall afterwards.
    Returns feasible=False if the input state is already unrecoverable. That
    condition cannot be repaired by any slack variable.
    """
    state = np.asarray(state, dtype=float)
    p, v = state[:3], state[3:]
    limits, lower, upper = map(np.asarray, (cfg.acceleration_limits, cfg.flight_lower, cfg.flight_upper))
    dt = cfg.dt

    def envelope(u):
        pn, vn = p + dt*v + .5*dt*dt*u, v + dt*u
        turning = np.clip(np.divide(-v, u, out=np.zeros(3), where=np.abs(u) > 1e-15), 0, dt)
        pt = p + turning*v + .5*turning**2*u
        hi = np.maximum.reduce((p, pn, pt, pn + np.maximum(vn, 0)**2/(2*limits)))
        lo = np.minimum.reduce((p, pn, pt, pn - np.minimum(vn, 0)**2/(2*limits)))
        return lo, hi

    # Monotonic in u, so 48 bisections provide sub-picometer precision here.
    left, right = -limits.copy(), limits.copy()
    for _ in range(48):
        mid = (left + right) / 2
        _, maximum = envelope(mid)
        good = maximum <= upper + 1e-12
        left, right = np.where(good, mid, left), np.where(good, right, mid)
    command_upper = left
    left, right = -limits.copy(), limits.copy()
    for _ in range(48):
        mid = (left + right) / 2
        minimum, _ = envelope(mid)
        good = minimum >= lower - 1e-12
        left, right = np.where(good, left, mid), np.where(good, mid, right)
    command_lower = right
    lo_at_max, _ = envelope(limits)
    _, hi_at_min = envelope(-limits)
    feasible_axes = (lo_at_max >= lower - 1e-10) & (hi_at_min <= upper + 1e-10) & (command_lower <= command_upper + 1e-10)
    # Recover deterministically from nonviable input while keeping the other
    # axes guarded. No state clipping or claim of hard-wall feasibility.
    recovery = np.clip(-v / dt, -limits, limits)
    recovery = np.where(p < lower, limits, np.where(p > upper, -limits, recovery))
    command_lower = np.where(feasible_axes, command_lower, recovery)
    command_upper = np.where(feasible_axes, np.maximum(command_upper, command_lower), recovery)
    return command_lower, command_upper, bool(np.all(feasible_axes))


def halfspace_box_fraction(normal, rhs, lower, upper):
    """Exact uniform box fraction satisfying normal @ u >= rhs (up to 3D)."""
    a, lo, hi = map(np.asarray, (normal, lower, upper))
    weighted = np.abs(a) * (hi - lo)
    minimum = float(a @ np.where(a >= 0, lo, hi))
    threshold = float(rhs - minimum)
    active = weighted > 0
    w = weighted[active]
    if threshold <= 0:
        return 1.0
    if threshold >= np.sum(w):
        return 0.0
    # Inclusion-exclusion loses precision when a wall gradient has one large
    # component and two almost-zero components. Integrate the piecewise
    # quadratic 2-D CDF instead; Gaussian quadrature is exact on each piece.
    reflected = threshold > np.sum(w) / 2
    t = np.sum(w) - threshold if reflected else threshold
    w = np.sort(w)

    def cdf2(point, a, b):
        if point <= 0:
            return 0.0
        if point >= a + b:
            return 1.0
        if point <= a:
            return .5 * (point/a) * (point/b)
        if point <= b:
            return (point - .5*a)/b
        remaining = a + b - point
        return 1 - .5*(remaining/a)*(remaining/b)

    if len(w) == 1:
        cdf = t / w[0]
    elif len(w) == 2:
        cdf = cdf2(t, *w)
    else:
        a, b, c = w
        knots = sorted(set([0., 1.] + [float(np.clip((t-k)/c, 0, 1)) for k in (0, a, b, a+b)]))
        cdf = 0.0
        for left, right in zip(knots[:-1], knots[1:]):
            mid, half = .5*(left+right), .5*(right-left)
            offset = half/np.sqrt(3)
            cdf += half*(cdf2(t-c*(mid-offset), a, b) + cdf2(t-c*(mid+offset), a, b))
    cdf = np.clip(cdf, 0, 1)
    return float(cdf if reflected else 1 - cdf)


def solve_box_halfspace(reference, lower, upper, normal, rhs, slack_penalty=None):
    """Small convex QP solved by its scalar KKT multiplier; no external solver.

    Hard: min .5||u-reference||², box bounds, normal@u >= rhs.
    If infeasible and slack_penalty is supplied, add .5*rho*delta² and
    normal@u+delta >= rhs, delta>=0. The input box is never relaxed.
    """
    ref, lo, hi, a = map(lambda x: np.asarray(x, dtype=float), (reference, lower, upper, normal))
    if any(x.shape != (3,) or not np.isfinite(x).all() for x in (ref, lo, hi, a)) or not np.isfinite(rhs) or np.any(lo > hi):
        raise ValueError("QP requires finite 3-vectors, ordered bounds and finite rhs")
    if slack_penalty is not None and (not np.isfinite(slack_penalty) or slack_penalty <= 0):
        raise ValueError("slack_penalty must be finite and positive")
    clipped = np.clip(ref, lo, hi)
    if float(a @ clipped) >= rhs - 1e-10:
        return clipped, 0.0, "nominal" if np.allclose(clipped, ref, atol=1e-9, rtol=0) else "wall_guard"
    corner = np.where(a > 0, hi, np.where(a < 0, lo, clipped))
    infeasible = float(a @ corner) < rhs - 1e-10
    if infeasible and slack_penalty is None:
        return corner, float(max(0, rhs - a @ corner)), "infeasible"
    rho = slack_penalty if infeasible else None
    if not infeasible and float(a @ corner) <= rhs + 1e-10:
        return corner, 0.0, "filtered"

    def residual(multiplier):
        u = np.clip(ref + multiplier * a, lo, hi)
        return float(a @ u + (multiplier / rho if rho is not None else 0) - rhs)

    left, right = 0.0, 1.0
    for _ in range(100):
        if residual(right) >= 0:
            break
        right *= 2
    else:
        raise ArithmeticError("QP multiplier bracket failed")
    for _ in range(64):
        mid = (left + right) / 2
        if residual(mid) >= 0:
            right = mid
        else:
            left = mid
    u = np.clip(ref + right*a, lo, hi)
    return u, float(max(0, rhs - a @ u)) if rho is not None else 0.0, "relaxed" if rho is not None else "filtered"


@lru_cache(maxsize=16)
def _di_boundary_checker(cfg):
    limits = jnp.asarray(cfg.acceleration_limits)
    @jax.jit
    def check(state, command):
        def interval(x, u):
            times = jnp.linspace(0., cfg.dt, max(2, int(np.ceil(cfg.dt/.01))+1))
            p = x[:3] + times[:, None]*x[3:] + .5*times[:, None]**2*u
            return jnp.concatenate((p[-1], x[3:]+cfg.dt*u)), p
        nxt, initial = interval(state, command)
        def stop_scan(x, _):
            return interval(x, jnp.clip(-cfg.stop_gain*x[3:], -limits, limits))
        end, stopping = jax.lax.scan(stop_scan, nxt, None,
            length=max(cfg.horizon_steps, int(np.ceil(2.0/cfg.dt))))
        positions = jnp.concatenate((initial, stopping.reshape(-1, 3)))
        return jnp.array([jnp.min(flight_clearances(positions, cfg, jnp)), .05-jnp.linalg.norm(end[3:])])
    return check


class PLCBFController:
    """Measured DI state -> bounded acceleration and explicit safety diagnostics."""

    def __init__(self, config=None):
        self.config = config or PLCBFConfig()
        cfg = self.config
        n = cfg.num_radial_policies
        index = np.arange(n)
        z = 1 - 2 * (index + .5) / n
        theta = np.pi * (3 - np.sqrt(5)) * index
        directions = np.column_stack((np.sqrt(1-z*z)*np.cos(theta), np.sqrt(1-z*z)*np.sin(theta), z))
        self.directions = np.vstack((np.zeros((2, 3)), directions))
        self.kinds = np.array([0, 1] + [2]*n)
        self.names = ("nominal", "stop") + tuple(f"radial_{i}" for i in range(n))
        self._evaluator = _compiled_evaluator(cfg)

    def nominal(self, state, goal):
        state, goal = np.asarray(state), np.asarray(goal)
        desired = self.config.position_gain * (goal - state[:3])
        desired *= min(1., self.config.target_speed / max(np.linalg.norm(desired), 1e-12))
        return np.clip(self.config.velocity_gain * (desired - state[3:]), -np.array(self.config.acceleration_limits), self.config.acceleration_limits)

    def _inputs(self, state, goal, obstacles):
        state, goal, obs = map(lambda x: np.asarray(x, dtype=float), (state, goal, obstacles))
        if state.shape != (6,) or goal.shape != (3,) or obs.ndim != 2 or obs.shape[1] != 7:
            raise ValueError("Expected state (6,), goal (3,), obstacles (N,7)")
        if not all(np.isfinite(x).all() for x in (state, goal, obs)):
            raise ValueError("State, goal and obstacles must be finite")
        if self.config.flight_polygon:
            if np.min(flight_clearances(goal, self.config)) < -1e-9:
                raise ValueError("Goal is outside the lab's inset flight boundary")
            if np.min(flight_clearances(state[:3], self.config)) < -1e-9:
                raise BoundarySafetyError("Measured position is outside the lab's inset flight boundary")
        if len(obs) > self.config.max_obstacles:
            raise ValueError("Obstacle capacity exceeded; increase max_obstacles (no silent truncation)")
        if np.any(obs[:, 3] < 0) or np.any(2*obs[:, 3:4] >= np.array(self.config.bounce_upper) - self.config.bounce_lower):
            raise ValueError("Obstacle radii must fit the bounce volume")
        return state, goal, obs

    def evaluate(self, state, goal, obstacles):
        state, goal, obs = self._inputs(state, goal, obstacles)
        cfg = self.config
        padded = np.zeros((cfg.max_obstacles, 7))
        padded[:, :3] = (np.array(cfg.bounce_lower) + cfg.bounce_upper) / 2
        padded[:len(obs)] = obs
        mask = np.arange(cfg.max_obstacles) < len(obs)
        (values, trajectories), (gx, go) = self._evaluator(state, padded, mask, self.kinds, self.directions, goal)
        values, trajectories, gx, go = map(np.asarray, (values, trajectories, gx, go))
        time_derivatives = np.einsum("kij,ij->k", go[:, :, :3], padded[:, 4:7])
        normals = gx[:, 3:]
        rhs = -gx[:, :3] @ state[3:] - time_derivatives - cfg.cbf_alpha*(values - cfg.value_buffer)
        lower, upper, _ = wall_acceleration_box(state, cfg)
        scores = np.array([halfspace_box_fraction(a, b, lower, upper) for a, b in zip(normals, rhs)])
        safe = np.flatnonzero(values > 0)
        candidates = safe if len(safe) else np.arange(len(values))
        if len(safe) and cfg.max_operator == "input_space":
            selected = max(candidates, key=lambda i: (round(scores[i], 8), values[i], -i))
        else:
            selected = max(candidates, key=lambda i: (values[i], -i))
        return dict(values=values, trajectories=trajectories, state_gradients=gx, obstacle_gradients=go[:, :len(obs)], time_derivatives=time_derivatives, control_directions=normals, constraint_rhs=rhs, scores=scores, selected_index=int(selected))

    def compute(self, state, goal, obstacles):
        self.last_evaluation = None # Per-call recording snapshot, including failed attempts.
        started = time.perf_counter()
        state, goal, obs = self._inputs(state, goal, obstacles)
        cfg = self.config
        nominal = self.nominal(state, goal)
        lower, upper, wall_feasible = wall_acceleration_box(state, cfg)
        backup = np.clip(-cfg.stop_gain*state[3:], lower, upper)
        barrier, slack, residual, name = 0.0, 0.0, 0.0, "stop"
        policy_positions, policy_values, selected = None, None, None
        certificate_valid = True
        try:
            evaluation = self.evaluate(state, goal, obs)
            self.last_evaluation = dict(evaluation, acceleration_lower=lower,
                                        acceleration_upper=upper, nominal=nominal)
            if not all(np.isfinite(evaluation[k]).all() for k in ("values", "trajectories", "state_gradients", "obstacle_gradients", "constraint_rhs")):
                raise FloatingPointError("Nonfinite rollout certificate")
            selected = evaluation["selected_index"]
            barrier, name = float(evaluation["values"][selected]), self.names[selected]
            policy_positions = evaluation["trajectories"][:, :, :3]
            policy_values = evaluation["values"]
            if selected == 0:
                backup = np.clip(nominal, lower, upper)
            elif selected > 1:
                backup = np.clip(cfg.radial_gain*(cfg.target_speed*self.directions[selected] - state[3:]), lower, upper)
            normal, rhs = evaluation["control_directions"][selected], float(evaluation["constraint_rhs"][selected])
            u, slack, status = solve_box_halfspace(nominal, lower, upper, normal, rhs)
            if status == "infeasible":
                if cfg.use_slack:
                    # Preserve the reference implementation's selected-policy
                    # fallback as the recovery target, then relax only its CBF.
                    u, slack, status = solve_box_halfspace(backup, lower, upper, normal, rhs, cfg.slack_penalty)
                else:
                    u, status = backup, "backup_fallback"
                    slack = float(max(0, rhs - normal @ u))
            residual = float(normal @ u + slack - rhs)
            if not np.isfinite(u).all() or residual < -1e-7:
                raise ArithmeticError("QP residual check failed")
        except (ArithmeticError, RuntimeError, ValueError) as error:
            # A numerical failure must not kill a control loop. Invalid caller
            # inputs above still fail explicitly before this recovery boundary.
            u, status, certificate_valid = backup, "numerical_fallback", False
            # The next snapshot explicitly reports no usable rollout rather
            # than retaining a previous control cycle's policy visualization.
            policy_positions, policy_values, selected = None, None, None
            self.last_error = f"{type(error).__name__}: {error}"
        if not wall_feasible:
            status = "wall_infeasible/" + status
        if cfg.flight_polygon:
            stop = np.clip(-cfg.stop_gain*state[3:], lower, upper)
            alternatives = [stop, *np.clip(cfg.radial_gain*(cfg.target_speed*self.directions[2:]-state[3:]), lower, upper)]
            alternatives += [(1-f)*u+f*stop for f in (.25, .5, .75)]
            u, changed = guard_boundary_command(u, alternatives, lambda a: _di_boundary_checker(cfg)(state, a))
            wall_feasible = True
            if changed:
                status, certificate_valid = 'boundary_recovery', False
                if selected is not None:
                    residual = float(normal @ u + slack - rhs)
        certificate_valid = bool(certificate_valid and wall_feasible and barrier >= 0 and slack <= 1e-7 and "fallback" not in status)
        return ControlResult(np.asarray(u), nominal, barrier, slack, status, name,
                             bool(np.linalg.norm(u-nominal) > 1e-7), wall_feasible,
                             residual, time.perf_counter()-started, certificate_valid,
                             policy_positions, policy_values, selected, self.names)
