from __future__ import annotations
"""DPCBF-QP on the lab's full nonlinear quadrotor (no augmentation, no motor lag).

CBF model: x = (p, v, R, omega) in R^18, the lab's 22-state rigid body without
the four motor-speed states. The input is the per-rotor SQUARED speed
s_i = omega_i^2 >= 0, so thrust and body moments are ``allocation_matrix @ s``
and the model is control-affine. Dropped relative to the lab plant: motor lag
(it would make the shifted-point barrier relative degree 2) and the rotor
angular-momentum / rotor-acceleration reaction terms (they need sqrt(s), so
they are not affine; rotor_inertia is ~6.6e-6). Gravity, quadratic linear drag,
angular drag and the rigid-body gyroscopic term are kept.

Barrier: the DPCBF paraboloid of ``robots/quad3D_dpcbf.py`` (dpcbf repo), on the
shifted safety point y = p + R rho, rho = [0, 0, rho_z], written on the rotation
matrix instead of ZYX Euler angles (no gimbal singularity). Parity with the
CasADi original is tested in tests/test_dpcbf_core.py.

Per publication period dt (TK's command path):
    u_ref  = Kaleb's geometric controller toward the PLCBF nominal acceleration
    u_safe = argmin ||u - u_ref||^2  s.t. DPCBF rows (spheres), wall rows (walls=True), rotor bounds
    x_next = RK4(x, u_safe) over dt (integration_dt substeps, SO(3) projection)
    send p, v, a of x_next as the full-state reference.

The QP is solved exactly as a least-distance program through Lawson-Hanson
NNLS (scipy.optimize.nnls), which needs no new dependency.
"""

from dataclasses import asdict, dataclass, field
import json
import time

import jax
import jax.numpy as jnp
import numpy as np
from scipy.optimize import nnls

from .bounds import flight_clearances
from .controller import allocation_matrix, desired_rotation, geometric_wrench, hat
from .plcbf import advance_obstacles
from .types import Reference

jax.config.update("jax_enable_x64", True)

STATE_SIZE = 18
INPUT_SIZE = 4


@dataclass(frozen=True)
class DPCBFConfig:
    """DPCBF-specific settings. Lab geometry and nominal gains come from PLCBFConfig."""
    integration_dt: float = 0.01        # RK4 substep inside one publication period
    qp_substeps: int = 1                # QP solves per period; 1 = hold u_safe for the whole dt
    rho_z: float = 0.15                 # shifted safety point along body z [m]
    k_lambda: float = 0.5
    k_mu: float = 1.4
    safety_scale: float = 1.15
    alpha: float = 2.0                  # tuned on seeds 1-40 in Vicon mode; see DPCBF.md
    eps_d: float = 0.1
    eps_v: float = 0.05
    # Per-rotor thrust bounds as multiples of hover thrust; the upper bound is
    # additionally capped by vehicle.max_motor_speed. [0.7, 1.3] was the only
    # setting with zero collisions over 40 closed-loop seeds (see ros2/plcbf_ros/DPCBF.md).
    thrust_ratio_bounds: tuple = (0.7, 1.3)
    slack: str = "fallback"             # "off": infeasible -> no result; "fallback": softened QP, uncertified
    slack_weight: float = 1.0e3
    # "measured": every period starts from the Vicon/estimator state (TK, 2026-11-18: required for flight);
    # "model": persistent virtual quad (x_k = last sent x_next, resync on large gaps);
    # "hybrid": measured p, v with the model's R, omega. See ros2/plcbf_ros/DPCBF.md.
    integrate_from: str = "measured"
    # measured mode only: "model" keeps p, v, R from the measurement but takes omega from
    # the previous period's prediction (Vicon does not measure body rates).
    body_rate_source: str = "model"
    resync_position: float = 0.30       # model mode: resync to measured above these gaps
    resync_velocity: float = 0.50
    # Braking-distance wall rows in the QP, one per face of the lab box + polygon
    # (the same flight_clearances PLCBF uses). See wall_barrier().
    walls: bool = True
    wall_braking: tuple | None = None   # braking deceleration per axis [m/s^2]; None = PLCBF limits

    def __post_init__(self):
        for name in ("integration_dt", "rho_z", "k_lambda", "k_mu", "alpha", "eps_d", "eps_v",
                     "slack_weight", "resync_position", "resync_velocity"):
            value = getattr(self, name)
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"dpcbf.{name} must be finite and positive")
        if not np.isfinite(self.safety_scale) or self.safety_scale <= 1.0:
            raise ValueError("dpcbf.safety_scale must exceed 1 (the parabola gains use sqrt(s^2-1))")
        if isinstance(self.qp_substeps, bool) or int(self.qp_substeps) != self.qp_substeps or self.qp_substeps < 1:
            raise ValueError("dpcbf.qp_substeps must be a positive integer")
        low, high = (float(v) for v in self.thrust_ratio_bounds)
        if not (np.isfinite([low, high]).all() and 0.0 <= low < 1.0 < high):
            raise ValueError("dpcbf.thrust_ratio_bounds must satisfy 0 <= low < 1 < high")
        object.__setattr__(self, "thrust_ratio_bounds", (low, high))
        if self.slack not in ("off", "fallback"):
            raise ValueError("dpcbf.slack must be 'off' or 'fallback'")
        if self.integrate_from not in ("measured", "model", "hybrid"):
            raise ValueError("dpcbf.integrate_from must be 'measured', 'model' or 'hybrid'")
        if self.body_rate_source not in ("measured", "model"):
            raise ValueError("dpcbf.body_rate_source must be 'measured' or 'model'")
        if self.wall_braking is not None:
            braking = tuple(float(v) for v in self.wall_braking)
            if len(braking) != 3 or not (np.isfinite(braking).all() and min(braking) > 0):
                raise ValueError("dpcbf.wall_braking must be three positive values")
            object.__setattr__(self, "wall_braking", braking)
        if not isinstance(self.walls, (bool, np.bool_)):
            raise ValueError("dpcbf.walls must be a boolean")


@dataclass
class DPCBFDecision:
    reference: np.ndarray           # p, v, a (net, gravity excluded) of x_next, ENU
    target: np.ndarray              # = reference acceleration: constant-acceleration hold between samples
    next_state: np.ndarray          # x_next (18)
    initial_state: np.ndarray       # x_k actually used (18)
    initial_source: str             # "measured", "model" or "measured_resync"
    input: np.ndarray               # last solved squared rotor speeds (4)
    nominal_input: np.ndarray       # last nominal squared rotor speeds (4)
    nominal_acceleration: np.ndarray
    barrier: np.ndarray             # h per present obstacle at x_k
    constraint_margin: float        # min over rows of (Lg h u + Lf h + dh/do v_o + alpha h), unrelaxed
    slack: float                    # max slack used (0 when hard QP solved)
    status: str                     # "free", "filtered", "slack", "infeasible"
    accepted: bool
    certificate_valid: bool
    filter_active: bool
    recovery_active: bool = False
    predicted_path: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    timings: dict = field(default_factory=dict)
    wall_margin: float = float("nan")   # min over wall rows of the CBF condition
    wall_relaxed: bool = False          # wall rows had to be softened (softening the spheres alone was infeasible)

    @property
    def barrier_min(self):
        return float(np.min(self.barrier)) if len(self.barrier) else float("inf")


# ─── numerics shared by JAX kernels and tests ────────────────────────────────

def rotation_zyx(phi, theta, psi, xp=jnp):
    """World-from-body R = Rz(psi) Ry(theta) Rx(phi), as in the dpcbf repo."""
    cphi, sphi, cth, sth, cpsi, spsi = (xp.cos(phi), xp.sin(phi), xp.cos(theta),
                                        xp.sin(theta), xp.cos(psi), xp.sin(psi))
    return xp.array([
        [cpsi*cth, cpsi*sth*sphi - spsi*cphi, cpsi*sth*cphi + spsi*sphi],
        [spsi*cth, spsi*sth*sphi + cpsi*cphi, spsi*sth*cphi - cpsi*sphi],
        [-sth,     cth*sphi,                  cth*cphi],
    ])


def dpcbf_barrier(x, obstacle, body_radius, rho_z, k_lambda, k_mu, safety_scale, eps_d, eps_v, xp=jnp):
    """DPCBF paraboloid h on the 18-state; obstacle = [p(3), r, v(3)].

    Same expression and smoothing constants as Quad3D_DPCBF._h_expr.
    """
    p, v, rotation, omega = x[0:3], x[3:6], x[6:15].reshape(3, 3), x[15:18]
    rho = xp.array([0.0, 0.0, rho_z])
    y = p + rotation @ rho
    y_dot = v + rotation @ xp.cross(omega, rho)
    p_r = obstacle[0:3] - y
    v_r = obstacle[4:7] - y_dot
    p_r_mag = xp.sqrt(xp.sum(p_r**2) + 1e-12)
    e = p_r / p_r_mag
    v_par = e @ v_r
    v_perp = v_r - v_par * e
    v_perp_sq = v_perp @ v_perp
    r_s = (obstacle[3] + xp.sqrt(body_radius**2 + rho_z**2)) * safety_scale
    d_safe = xp.sqrt(xp.maximum(p_r_mag**2 - r_s**2 + eps_d**2, 1e-6)) - eps_d
    v_eps = xp.sqrt(xp.sum(v_r**2) + eps_v**2)
    adapt = xp.sqrt(safety_scale**2 - 1.0) / r_s
    return v_par + k_lambda * d_safe / v_eps * adapt * v_perp_sq + k_mu * d_safe * adapt


def project_rotation(rotation, xp=jnp):
    u, _, vt = xp.linalg.svd(rotation)
    correction = xp.diag(xp.array([1.0, 1.0, xp.linalg.det(u @ vt)]))
    return u @ correction @ vt


def _flow_factory(vehicle, wind, external_force, xp=jnp):
    allocation = xp.asarray(allocation_matrix(vehicle))
    inertia = xp.asarray(vehicle.inertia, dtype=float)
    e3 = xp.array([0.0, 0.0, 1.0])
    wind, external_force = xp.asarray(wind, dtype=float), xp.asarray(external_force, dtype=float)

    def flow(x, squared):
        """Lab rigid_body_derivative[:18] with s = omega_i^2 as input, rotor terms dropped."""
        v, rotation, omega = x[3:6], x[6:15].reshape(3, 3), x[15:18]
        wrench = allocation @ squared
        air = v - wind
        speed = xp.sqrt(xp.maximum(xp.sum(air**2), 1e-24))
        spin = xp.sqrt(xp.maximum(xp.sum(omega**2), 1e-24))
        force = (rotation[:, 2] * wrench[0] - vehicle.linear_drag * speed * air
                 + external_force - vehicle.mass * vehicle.gravity * e3)
        moment = wrench[1:] - vehicle.angular_drag * spin * omega
        omega_dot = (moment - xp.cross(omega, inertia * omega)) / inertia
        return xp.concatenate((v, force / vehicle.mass, (rotation @ hat(omega, xp)).ravel(), omega_dot))

    return flow


def wall_face_braking(cfg, braking):
    """Braking deceleration per flight_clearances face: x, y, z lower; x, y, z upper; polygon (horizontal)."""
    bx, by, bz = (float(v) for v in braking)
    return np.array([bx, by, bz, bx, by, bz] + ([min(bx, by)] if cfg.flight_polygon else []))


def wall_barrier(cfg, rho_z, braking):
    """Braking-distance barrier per wall face [m], one row per flight_clearances face:

        h_w = c(p) - max(0, -grad c(p) . y_dot)^2 / (2 b),   y_dot = v + R (omega x rho)

    c is flight_clearances (box + concave lab polygon, already inset by vehicle radius + safety
    margin), b is the braking deceleration along the face normal. The approach speed is that of
    DPCBF's shifted point y = p + R rho: the centre's velocity answers a horizontal acceleration
    change only after the body has tilted, while y_dot moves as soon as the body rotates, like the
    sphere barrier. The clearance itself is taken at p, exactly: taking it at y with a rho_z inset
    put the ceiling 2 rho_z = 0.30 m low (y sits rho_z above p) and pinned the vehicle under it
    while a sphere came from below (seed 95).
    """
    face_braking = jnp.asarray(wall_face_braking(cfg, braking))
    rho = jnp.array([0.0, 0.0, rho_z])

    def walls(x):
        rotation = x[6:15].reshape(3, 3)
        y_dot = x[3:6] + rotation @ jnp.cross(x[15:18], rho)
        clearance = lambda q: flight_clearances(q, cfg, jnp)
        approach = jnp.maximum(0.0, -(jax.jacfwd(clearance)(x[:3]) @ y_dot))
        return clearance(x[:3]) - approach**2 / (2.0 * face_braking)

    return walls


# ─── least-distance QP ───────────────────────────────────────────────────────

def solve_least_distance(reference, rows, rhs, tolerance=1e-9):
    """min ||z - reference||^2 s.t. rows @ z >= rhs, via Lawson-Hanson LDP/NNLS.

    Returns (solution or None if infeasible, max violation).
    """
    reference = np.asarray(reference, dtype=float)
    rows, rhs = np.asarray(rows, dtype=float), np.asarray(rhs, dtype=float)
    shifted = rhs - rows @ reference
    norms = np.linalg.norm(rows, axis=1)
    keep = norms > 1e-12
    if np.any(~keep & (shifted > tolerance)):
        return None, float(np.max(shifted[~keep]))
    g, h = rows[keep] / norms[keep, None], shifted[keep] / norms[keep]
    if not len(g) or np.all(h <= 0):
        return reference.copy(), 0.0
    n = g.shape[1]
    e = np.vstack((g.T, h[None, :]))
    f = np.zeros(n + 1)
    f[-1] = 1.0
    u, _ = nnls(e, f, maxiter=50 * e.shape[1])
    r = e @ u - f
    if np.linalg.norm(r) < 1e-10 or abs(r[-1]) < 1e-12:
        return None, float(np.max(h))
    z = -r[:n] / r[-1]
    violation = float(np.max(h - g @ z, initial=0.0))
    if violation > 1e-7:
        return None, violation
    return reference + z, violation


# ─── controller ──────────────────────────────────────────────────────────────

def _kernels(cfg, experiment, dcfg, braking):
    vehicle, gains = experiment.vehicle, experiment.controller
    flow = _flow_factory(vehicle, experiment.simulation.wind, experiment.simulation.external_force)
    inverse_allocation = jnp.asarray(np.linalg.inv(allocation_matrix(vehicle)))
    limits = jnp.asarray(cfg.acceleration_limits, dtype=float)
    body_radius = cfg.vehicle_radius + cfg.safety_margin
    yaw = float(experiment.trajectory.yaw)
    zero_input = jnp.zeros(INPUT_SIZE)
    walls = wall_barrier(cfg, dcfg.rho_z, braking)

    def barrier(x, obstacle):
        return dpcbf_barrier(x, obstacle, body_radius, dcfg.rho_z, dcfg.k_lambda, dcfg.k_mu,
                             dcfg.safety_scale, dcfg.eps_d, dcfg.eps_v)

    def nominal_acceleration(x, goal):
        desired = cfg.position_gain * (goal - x[:3])
        desired = desired * jnp.minimum(1.0, cfg.target_speed / jnp.sqrt(jnp.sum(desired**2) + 1e-12))
        return jnp.clip(cfg.velocity_gain * (desired - x[3:6]), -limits, limits)

    def nominal_input(x, acceleration):
        heading = desired_rotation(acceleration + jnp.array([0.0, 0.0, vehicle.gravity]), yaw, xp=jnp)[:, 0]
        reference = Reference(x[:3], x[3:6], acceleration, yaw, jnp.zeros(3), jnp.zeros(3), heading)
        wrench = geometric_wrench(x[:3], x[3:6], x[6:15].reshape(3, 3), x[15:18], reference,
                                  vehicle, gains, xp=jnp)
        return jnp.clip(inverse_allocation @ wrench, 0.0, vehicle.max_motor_speed**2)

    def rows(x, obstacles, goal):
        drift = flow(x, zero_input)
        input_matrix = jax.jacfwd(flow, argnums=1)(x, zero_input)

        def one(obstacle):
            h, (grad_x, grad_o) = jax.value_and_grad(barrier, argnums=(0, 1))(x, obstacle)
            return h, grad_x @ input_matrix, grad_x @ drift + grad_o[0:3] @ obstacle[4:7]

        h, lg, lf = jax.vmap(one)(obstacles)
        # Wall rows: same continuous-time condition, static faces (no obstacle term).
        w, grad_w = walls(x), jax.jacfwd(walls)(x)
        acceleration = nominal_acceleration(x, goal)
        return (h, lg, lf, w, grad_w @ input_matrix, grad_w @ drift,
                acceleration, nominal_input(x, acceleration))

    def rk4(x, squared, step):
        k1 = flow(x, squared)
        k2 = flow(x + 0.5 * step * k1, squared)
        k3 = flow(x + 0.5 * step * k2, squared)
        k4 = flow(x + step * k3, squared)
        x = x + step * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        return x.at[6:15].set(project_rotation(x[6:15].reshape(3, 3)).ravel())

    def integrate(x, squared, step, count):
        def body(x, _):
            x = rk4(x, squared, step)
            return x, x[:3]
        return jax.lax.scan(body, x, None, length=count)

    return dict(rows=jax.jit(rows), integrate=jax.jit(integrate, static_argnums=(3,)),
                flow=jax.jit(flow), barrier=jax.jit(barrier), walls=jax.jit(walls))


class DPCBFController:
    """Host wrapper: JAX rows/nominal/RK4 plus the exact NNLS least-distance QP."""

    def __init__(self, config, experiment, dpcbf_config=None):
        self.config, self.experiment = config, experiment
        self.dcfg = DPCBFConfig() if dpcbf_config is None else dpcbf_config
        vehicle = experiment.vehicle
        self.hover = vehicle.mass * vehicle.gravity / (4 * vehicle.thrust_coefficient)
        low, high = self.dcfg.thrust_ratio_bounds
        self.lower = low * self.hover
        self.upper = min(high * self.hover, vehicle.max_motor_speed**2)
        # integration_dt is an upper bound: 50 ms -> 5 x 10 ms, 1/30 s -> 4 x 8.33 ms.
        period = config.dt / self.dcfg.qp_substeps
        self.substep_count = max(1, int(np.ceil(period / self.dcfg.integration_dt - 1e-9)))
        self.capacity = int(config.max_obstacles)
        self.braking = np.asarray(self.dcfg.wall_braking or tuple(config.acceleration_limits), dtype=float)
        self.wall_count = len(wall_face_braking(config, self.braking)) if self.dcfg.walls else 0
        self.kernels = _kernels(config, experiment, self.dcfg, self.braking)

    # The rows are evaluated on a fixed obstacle capacity so JAX compiles once.
    def _padded(self, obstacles):
        obs = np.asarray(obstacles, dtype=float).reshape(-1, 7)
        if len(obs) > self.capacity:
            raise ValueError("Obstacle count exceeds dpcbf capacity (controller.max_obstacles)")
        padded = np.zeros((self.capacity, 7))
        padded[:, 0:3] = 1.0e3  # far away, finite gradients; masked out below
        padded[:, 3] = 0.1
        padded[:len(obs)] = obs
        return padded, len(obs)

    def select_initial_state(self, measured, model_state=None):
        """measured mode always returns the measured state; model mode resyncs on large gaps."""
        measured = np.asarray(measured, dtype=float)[:STATE_SIZE]
        if model_state is None:
            return measured, "measured"
        if self.dcfg.integrate_from == "measured":
            if self.dcfg.body_rate_source == "model":
                return np.r_[measured[:15], np.asarray(model_state, dtype=float)[15:18]], "measured_model_rates"
            return measured, "measured"
        model_state = np.asarray(model_state, dtype=float)
        if (np.linalg.norm(model_state[:3] - measured[:3]) > self.dcfg.resync_position
                or np.linalg.norm(model_state[3:6] - measured[3:6]) > self.dcfg.resync_velocity):
            return measured, "measured_resync"
        if self.dcfg.integrate_from == "hybrid":
            # Trust the measurement (Vicon) for p, v; continue R, omega from the model,
            # which the p/v/a reference cannot transmit to the vehicle.
            return np.r_[measured[:6], model_state[6:]], "hybrid"
        return model_state.copy(), "model"

    def _qp(self, nominal, h, lg, lf, spheres):
        """Rows in scaled input sigma = s / hover: lg*hover sigma >= -(lf + alpha h).

        Rows [:spheres] are spheres, the rest walls. Returns (s, slack, status, walls_relaxed).
        Infeasible: soften the sphere rows only (they are virtual), then every row; quadratic
        slack delta = d / sqrt(w): rows a sigma + d/sqrt(w) >= b, d >= 0.
        """
        hover, alpha = self.hover, self.dcfg.alpha
        reference = nominal / hover
        a_obs, b_obs = lg * hover, -(lf + alpha * h)
        eye = np.eye(INPUT_SIZE)
        box_rows = np.vstack((eye, -eye))
        box_rhs = np.r_[np.full(INPUT_SIZE, self.lower / hover), np.full(INPUT_SIZE, -self.upper / hover)]
        sigma, _ = solve_least_distance(reference, np.vstack((a_obs, box_rows)), np.r_[b_obs, box_rhs])
        if sigma is not None:
            active = np.any(a_obs @ reference < b_obs - 1e-12) if len(a_obs) else False
            return sigma * hover, 0.0, "filtered" if active else "free", False
        if self.dcfg.slack == "off" or not len(a_obs):
            return None, float("nan"), "infeasible", False
        m, root = len(a_obs), np.sqrt(self.dcfg.slack_weight)
        passes = [np.arange(spheres)] + ([np.arange(m)] if m > spheres else [])
        for soft in passes:
            if not len(soft):
                continue
            k = len(soft)
            select = np.zeros((m, k))
            select[soft, np.arange(k)] = 1.0 / root
            rows = np.block([[a_obs, select],
                             [box_rows, np.zeros((2 * INPUT_SIZE, k))],
                             [np.zeros((k, INPUT_SIZE)), np.eye(k)]])
            rhs = np.r_[b_obs, box_rhs, np.zeros(k)]
            solution, _ = solve_least_distance(np.r_[reference, np.zeros(k)], rows, rhs)
            if solution is not None:
                return (solution[:INPUT_SIZE] * hover, float(np.max(solution[INPUT_SIZE:] / root)),
                        "slack", k > spheres)
        return None, float("nan"), "infeasible", True

    def compute(self, state, goal, obstacles, model_state=None):
        started = time.perf_counter()

        # Get the initial 18-state vector from measurements/model predictions
        x0, source = self.select_initial_state(state, model_state)
        x, goal = jnp.asarray(x0), jnp.asarray(goal, dtype=float)
        obs = np.asarray(obstacles, dtype=float).reshape(-1, 7)
        period = self.config.dt / self.dcfg.qp_substeps
        path, slack_max, margin, wall_margin, statuses = [], 0.0, float("inf"), float("inf"), []
        walls_relaxed, nw = False, self.wall_count
        first_h = np.zeros(0)
        timing = dict(rows_seconds=0.0, qp_seconds=0.0, integrate_seconds=0.0)
        for index in range(self.dcfg.qp_substeps):
            # Prepare obstacle data
            padded, count = self._padded(obs)
            t0 = time.perf_counter()

            # Compute barrier values h, Lie derivatives and nominal rotor inputs
            h, lg, lf, w, lgw, lfw, acceleration, nominal = (
                np.asarray(v) for v in self.kernels["rows"](x, jnp.asarray(padded), goal))
            h, lg, lf = h[:count], lg[:count], lf[:count]
            t1 = time.perf_counter()

            # Solve the DPCBF-QP for squared rotor speed
            squared, slack, status, relaxed_walls = self._qp(
                nominal, np.r_[h, w[:nw]], np.vstack((lg, lgw[:nw])), np.r_[lf, lfw[:nw]], count)
            walls_relaxed |= relaxed_walls
            t2 = time.perf_counter()
            timing["rows_seconds"] += t1 - t0
            timing["qp_seconds"] += t2 - t1
            if index == 0:
                first_h, first_nominal, first_acceleration = h, nominal, acceleration
            statuses.append(status)
            if squared is None:
                timing["total_seconds"] = time.perf_counter() - started
                return DPCBFDecision(np.full(9, np.nan), np.full(3, np.nan), np.full(STATE_SIZE, np.nan),
                    x0, source, np.full(4, np.nan), first_nominal, first_acceleration, first_h, float("nan"),
                    float("nan"), "infeasible", False, False, False, timings=timing, wall_relaxed=walls_relaxed)
            if count:
                margin = min(margin, float(np.min(lg @ squared + lf + self.dcfg.alpha * h)))
            if nw:
                wall_margin = min(wall_margin, float(np.min(lgw[:nw] @ squared + lfw[:nw] + self.dcfg.alpha * w[:nw])))
            slack_max = max(slack_max, slack)

            # Propagate the rigid-body dynamics using the optimized rotor inputs
            x, positions = self.kernels["integrate"](x, jnp.asarray(squared), period / self.substep_count,
                                                     self.substep_count)
            path.append(np.asarray(positions))
            timing["integrate_seconds"] += time.perf_counter() - t2
            if index + 1 < self.dcfg.qp_substeps and len(obs):
                obs = advance_obstacles(obs, period, self.config.bounce_lower, self.config.bounce_upper)
        x_next = np.asarray(x)

        # Extract the predicted acceleration
        acceleration = np.asarray(self.kernels["flow"](x, jnp.asarray(squared)))[3:6]

        # Construct reference = [p, v, a] from the predicted state
        reference = np.r_[x_next[:6], acceleration]
        status = "slack" if "slack" in statuses else ("filtered" if "filtered" in statuses else "free")
        certified = status != "slack" and np.isfinite(reference).all()
        timing["total_seconds"] = time.perf_counter() - started

        return DPCBFDecision(reference, acceleration.copy(), x_next, x0, source, np.asarray(squared),
                             first_nominal, first_acceleration, first_h,
                             margin if np.isfinite(margin) else float("nan"), slack_max, status,
                             bool(np.isfinite(reference).all()), bool(certified), status != "free",
                             # Softened QP: sent as uncertified recovery (the live runtime publishes it only if set).
                             recovery_active=bool(np.isfinite(reference).all() and status == "slack"),
                             predicted_path=np.vstack([x0[None, :3]] + path), timings=timing,
                             wall_margin=wall_margin if np.isfinite(wall_margin) else float("nan"),
                             wall_relaxed=walls_relaxed)

    def warmup(self, state=None, goal=None):
        if state is None:
            centre = (np.asarray(self.config.flight_lower) + self.config.flight_upper) / 2
            state = np.r_[centre, np.zeros(3), np.eye(3).ravel(), np.zeros(3)]
        goal = np.asarray(state[:3]) + np.array([0.5, 0.0, 0.0]) if goal is None else goal
        obstacle = np.r_[np.asarray(state[:3]) + np.array([1.5, 0.0, 0.0]), 0.3, -0.5, 0.0, 0.0]
        for obs in (np.zeros((0, 7)), obstacle[None, :]):
            self.compute(state, goal, obs)

    def metadata(self):
        return dict(formulation="DPCBF-QP on 18-state lab rigid body; input = squared rotor speeds",
                    dpcbf=asdict(self.dcfg), hover_squared_speed=self.hover,
                    input_bounds=[self.lower, self.upper], substep_count=self.substep_count,
                    walls=bool(self.wall_count), wall_braking=self.braking.tolist())



def dpcbf_config_from_mapping(values):
    """Build DPCBFConfig from a TOML/JSON mapping, rejecting unknown keys."""
    values = dict(values or {})
    known = set(DPCBFConfig.__dataclass_fields__)
    unknown = set(values) - known
    if unknown:
        raise ValueError("Unknown dpcbf options: " + ", ".join(sorted(unknown)))
    if "thrust_ratio_bounds" in values:
        values["thrust_ratio_bounds"] = tuple(values["thrust_ratio_bounds"])
    return DPCBFConfig(**values)


def dpcbf_config_json(config):
    return json.dumps(asdict(config), sort_keys=True)
