from __future__ import annotations
"""Persistent, exact acceleration-target reference segments (no ROS imports).

The target changes the derivative of the generated acceleration. It never
changes the current p/v/a. A future wire endpoint must be sampled from the
already committed segment before a new target is activated at that endpoint.
"""

from dataclasses import dataclass

import numpy as np


def reference_step(reference, target, elapsed, tau, *, xp=np):
    """Exact p_dot=v, v_dot=a, a_dot=(target-a)/tau for a held target.

    The polynomial branch avoids subtracting two almost equal numbers in
    x + expm1(-x). Both branches are finite, including at elapsed=0, for AD.
    This backend-neutral numerical primitive does not mutate its arguments.
    """
    r, u = xp.asarray(reference), xp.asarray(target)
    x = elapsed / tau
    one_minus_exp = -xp.expm1(-x)
    second = xp.where(xp.abs(x) < 1e-3,
                      x*x*(0.5 + x*(-1/6 + x*(1/24 + x*(-1/120 + x/720)))),
                      x - one_minus_exp)
    difference = r[6:9] - u
    position = r[:3] + r[3:6]*elapsed + 0.5*u*elapsed*elapsed + tau*tau*difference*second
    velocity = r[3:6] + u*elapsed + tau*difference*one_minus_exp
    acceleration = r[6:9] + (u-r[6:9])*one_minus_exp
    return xp.concatenate((position, velocity, acceleration))


@dataclass(frozen=True)
class ReferenceSegment:
    reference: np.ndarray
    target: np.ndarray
    start_time: float
    tau: float = 0.25

    def __post_init__(self):
        r, u = np.array(self.reference, dtype=float, copy=True), np.array(self.target, dtype=float, copy=True)
        if r.shape != (9,) or u.shape != (3,) or not np.isfinite(np.r_[r, u, self.start_time, self.tau]).all() or self.tau <= 0:
            raise ValueError("A reference segment needs finite p/v/a (9), target (3), time and positive tau")
        r.flags.writeable = u.flags.writeable = False
        object.__setattr__(self, "reference", r)
        object.__setattr__(self, "target", u)


def reference_at(segment: ReferenceSegment, timestamp: float) -> np.ndarray:
    elapsed = timestamp - segment.start_time
    if not np.isfinite(timestamp) or elapsed < -1e-12:
        raise ValueError("Cannot evaluate a committed reference before its activation time")
    return reference_step(segment.reference, segment.target, max(0.0, elapsed), segment.tau)


def activate_target(segment: ReferenceSegment, target, activation_time: float) -> ReferenceSegment:
    """Return a candidate successor without changing committed history.

    The caller stores this successor only after its publication/deadline
    transaction succeeds. Its initial reference is independent of ``target``.
    """
    return ReferenceSegment(reference_at(segment, activation_time), target, activation_time, segment.tau)
