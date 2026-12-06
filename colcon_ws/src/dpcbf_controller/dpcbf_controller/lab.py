"""Fixed physical lab from the original config/plcbf.toml (ENU metres)."""
import numpy as np

from .core.plcbf import PLCBFConfig


POLYGON = ((-3.6, -4.8), (0., -4.8), (2.4, -4.8), (2.4, 0.),
           (2.4, 1.8), (0., 1.8), (-3.6, 1.8), (-3.4, -1.4))
PHYSICAL_LOWER = np.array([-3.6, -4.8, 5.])
PHYSICAL_UPPER = np.array([2.4, 1.8, 8.])


def original_lab_control():
    return PLCBFConfig(flight_polygon=POLYGON,
        flight_lower=(-3.33, -4.53, 5.27), flight_upper=(2.13, 1.53, 7.73),
        bounce_lower=tuple(PHYSICAL_LOWER), bounce_upper=tuple(PHYSICAL_UPPER))


def validate_lab_bounds(cfg):
    """Reject unsafe overrides; never clip goals or expand the physical lab."""
    if cfg.flight_polygon != POLYGON:
        raise ValueError('The original lab polygon is required; it cannot be removed or expanded')
    padding = cfg.vehicle_radius+cfg.safety_margin
    if (np.any(np.asarray(cfg.flight_lower) < PHYSICAL_LOWER+padding-1e-12)
            or np.any(np.asarray(cfg.flight_upper) > PHYSICAL_UPPER-padding+1e-12)):
        raise ValueError('Flight bounds must stay inside the original lab and strict 5–8 m height, inset by vehicle radius and safety margin')
    if (not np.array_equal(cfg.bounce_lower, PHYSICAL_LOWER)
            or not np.array_equal(cfg.bounce_upper, PHYSICAL_UPPER)):
        raise ValueError('Obstacle reflection bounds must match the original lab enclosure')
