from __future__ import annotations
"""Polygon distances shared by lab diagnostics and the PLCBF boundary checks."""

import numpy as np



class BoundarySafetyError(RuntimeError):
    """No boundary-checked command is available; do not execute a guess."""


def polygon_clearance(points, polygon, xp=np):
    """Signed Euclidean distance, including concave edges, for (..., 2) points.

    The NumPy and JAX paths use identical geometry. Ray parity determines the
    sign; the closest point on every finite segment determines the distance.
    """
    points, vertices = xp.asarray(points), xp.asarray(polygon)
    a, b = vertices, xp.roll(vertices, -1, axis=0)
    edge = b - a
    delta = points[..., None, :] - a
    fraction = xp.clip(xp.sum(delta*edge, axis=-1) / xp.sum(edge*edge, axis=-1), 0., 1.)
    squared = xp.sum((delta - fraction[..., None]*edge)**2, axis=-1)
    # Avoid an undefined AD derivative at zero without overstating clearance.
    distance = xp.sqrt(xp.min(squared, axis=-1) + 1e-24) - 1e-12
    px, py = points[..., 0, None], points[..., 1, None]
    dy = b[:, 1] - a[:, 1]
    crossing = a[:, 0] + (py-a[:, 1])*edge[:, 0]/xp.where(dy != 0, dy, 1.)
    crossings = ((a[:, 1] > py) != (b[:, 1] > py)) & (px < crossing)
    inside = xp.sum(crossings, axis=-1) % 2 == 1
    return xp.where(inside, distance, -distance)


def flight_clearances(positions, cfg, xp=np):
    """Clearances of vehicle centres to the inset flight region.

    flight_lower/upper are already inset. The optional polygon is the actual
    physical XY wall, so subtract the body radius and wall safety margin here.
    """
    p = xp.asarray(positions)
    walls = xp.concatenate((p-xp.asarray(cfg.flight_lower), xp.asarray(cfg.flight_upper)-p), axis=-1)
    if cfg.flight_polygon:
        horizontal = polygon_clearance(p[..., :2], cfg.flight_polygon, xp) - cfg.vehicle_radius - cfg.safety_margin
        walls = xp.concatenate((walls, horizontal[..., None]), axis=-1)
    return walls


def guard_boundary_command(command, alternatives, check):
    """Require a finite, nonnegative boundary check, including on fallback.

    Failure aborts command generation. This model-based admission check does
    not command a real aircraft to freeze and is not a hardware failsafe.
    """
    def passes(candidate):
        margins = np.asarray(check(candidate))
        return np.isfinite(margins).all() and np.min(margins) >= -1e-9
    if passes(command):
        return command, False
    # Smallest change among the available recovery commands that pass.
    for candidate in sorted(alternatives, key=lambda u: np.linalg.norm(u-command)):
        if passes(candidate):
            return candidate, True
    raise BoundarySafetyError("No command passes the lab boundary and stopping-rollout checks; setpoint generation aborted")
