"""Contain the transmitted position and the next exact reference segment."""
import numpy as np

from .core.bounds import flight_clearances
from .core.reference import reference_at


def wire_position(position, config):
    """Validate after float32 quantization (ENU/NED is just a signed swap)."""
    position = np.asarray(position, dtype=np.float32).astype(float)
    if position.shape != (3,) or not np.isfinite(position).all():
        raise ValueError('Setpoint position must be finite')
    if np.min(flight_clearances(position, config)) < 0.:
        raise ValueError('Setpoint position is outside the inset lab boundary')
    return position


def check_segment(segment, duration, config):
    """Bound clearance between samples using distance's 1-Lipschitz property.

    Acceleration is a convex combination of initial acceleration and target.
    Thus ||v0|| + T max(||a0||, ||u||) bounds speed throughout the interval.
    Every point is within half a sample interval of a checked position. This
    also handles a concave wall and a curve that exits then re-enters the lab.
    """
    count = max(1, int(np.ceil(duration/.005)))
    positions = np.array([reference_at(segment, segment.start_time+t)[:3]
                          for t in np.linspace(0., duration, count+1)])
    speed_bound = np.linalg.norm(segment.reference[3:6])+duration*max(
        np.linalg.norm(segment.reference[6:9]), np.linalg.norm(segment.target))
    margin = speed_bound*duration/(2*count)
    if not np.isfinite(positions).all() or np.min(flight_clearances(positions, config)) < margin:
        raise ValueError('Reference would approach or cross the inset lab boundary')
    wire_position(positions[0], config)
