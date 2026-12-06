from __future__ import annotations
"""Unmodified scenario definitions extracted from src/lab_sim/plcbf_scenario.py.

Only imports are adapted. No upstream ROS node or historical controller is used.
See scenario_source.json; finite mission completion lives in experiment.py.
"""
from dataclasses import dataclass
import numpy as np
from .core.bounds import flight_clearances, polygon_clearance
from .core.plcbf import PLCBFConfig, advance_obstacles


@dataclass(frozen=True)
class PLCBFScenarioConfig:
    controller: PLCBFConfig = PLCBFConfig()
    model: str = "di"
    seed: int = 7
    obstacle_count: int = 10
    obstacle_speed_range: tuple[float, float] = (0.45, 0.90)
    z_offset: float = 0.0
    waypoint_tolerance: float = 0.35
    waypoint_speed_tolerance: float = 0.5
    waypoint_margin: float = 0.65

    def validate(self) -> None:
        if self.model not in ("di", "quadrotor"):
            raise ValueError("plcbf.model must be 'di' or 'quadrotor'")
        if isinstance(self.seed, bool) or not isinstance(self.seed, int) or self.seed < 0:
            raise ValueError("plcbf.seed must be a nonnegative integer")
        if isinstance(self.obstacle_count, bool) or not isinstance(self.obstacle_count, int) or not 0 <= self.obstacle_count <= self.controller.max_obstacles:
            raise ValueError("plcbf.obstacle_count must be between zero and max_obstacles")
        speed_range = np.asarray(self.obstacle_speed_range, dtype=float)
        if (speed_range.shape != (2,) or not np.isfinite(speed_range).all()
                or speed_range[0] < 0 or speed_range[1] < speed_range[0]):
            raise ValueError("plcbf.obstacle_speed_range must be finite [minimum, maximum] speeds with 0 <= minimum <= maximum")
        if not np.isfinite(self.z_offset):
            raise ValueError("plcbf.z_offset must be finite")
        for name in ("waypoint_tolerance", "waypoint_speed_tolerance", "waypoint_margin"):
            if not np.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"plcbf.{name} must be finite and positive")
        width = np.asarray(self.controller.flight_upper) - np.asarray(self.controller.flight_lower)
        if np.any(width <= 2 * self.waypoint_margin):
            raise ValueError("plcbf.waypoint_margin leaves no waypoint sampling region")
        if (np.any(np.asarray(self.controller.bounce_lower) > self.controller.flight_lower)
                or np.any(np.asarray(self.controller.bounce_upper) < self.controller.flight_upper)):
            raise ValueError("The obstacle bounce enclosure must contain the flight box")


def initial_case(case: PLCBFScenarioConfig) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return initial state, first goal, and dynamic spheres [p, radius, v].

    The first sphere crosses the initial straight route, so the default case
    exercises the filter. Remaining spheres have reproducible 3-D motion.
    """
    case.validate()
    cfg = case.controller
    lo, hi = np.asarray(cfg.flight_lower), np.asarray(cfg.flight_upper)
    center = (lo + hi) / 2
    position = center.copy()
    position[0] = lo[0] + 0.8
    goal = center.copy()
    goal[0] = hi[0] - 0.8
    if min(_flight_clearance(position, cfg), _flight_clearance(goal, cfg)) < 0:
        raise ValueError("Initial position/goal do not fit the inset lab boundary")
    rng = np.random.default_rng(case.seed)
    obstacles = []
    if case.obstacle_count:
        # Meet the unfiltered robot near its arrival at the path midpoint.
        # Reverse the exact bounce dynamics from that encounter, so changing
        # the speed never places the initial sphere outside the enclosure.
        speed = float(np.mean(case.obstacle_speed_range))
        encounter_time = (center[0] - position[0]) / cfg.target_speed + 1.0 / cfg.velocity_gain
        crossing = advance_obstacles(np.array([[*center, 0.38, 0.0, -speed, 0.0]]),
                                     encounter_time, cfg.bounce_lower, cfg.bounce_upper)[0]
        crossing[4:] *= -1
        obstacles.append(crossing.tolist())
    for _ in range(case.obstacle_count - len(obstacles)):
        radius = float(rng.uniform(0.23, 0.36))
        for _attempt in range(1000):
            point = rng.uniform(lo + radius, hi - radius)
            if cfg.flight_polygon and polygon_clearance(point[:2], cfg.flight_polygon) < radius:
                continue
            if min(np.linalg.norm(point - position), np.linalg.norm(point - goal)) < radius + cfg.vehicle_radius + 0.65:
                continue
            if any(np.linalg.norm(point - np.asarray(other[:3])) < radius + other[3] + 0.35 for other in obstacles):
                continue
            break
        else:
            raise ValueError("Cannot place the requested obstacles with safe initial separation")
        direction = rng.normal(size=3)
        velocity = direction / np.linalg.norm(direction) * rng.uniform(*case.obstacle_speed_range)
        obstacles.append([*point, radius, *velocity])
    return np.r_[position, np.zeros(3)], goal, np.asarray(obstacles, dtype=float).reshape(-1, 7)


class Waypoints:
    """Seeded interior goals, rejected near the robot or a current obstacle."""

    def __init__(self, case: PLCBFScenarioConfig, initial_goal: np.ndarray):
        self.case = case
        # Separate streams keep waypoint sequences independent of sphere count.
        self.rng = np.random.default_rng(case.seed + 100_003)
        self.goal = initial_goal.copy()
        if _flight_clearance(self.goal, case.controller) < 0:
            raise ValueError("Initial goal is outside the lab boundary")
        self.reaches = 0
        self.goals = [initial_goal.tolist()]

    def update(self, state: np.ndarray, obstacles: np.ndarray) -> None:
        if (np.linalg.norm(state[:3] - self.goal) > self.case.waypoint_tolerance
                or np.linalg.norm(state[3:]) > self.case.waypoint_speed_tolerance):
            return
        cfg = self.case.controller
        lower = np.asarray(cfg.flight_lower) + self.case.waypoint_margin
        upper = np.asarray(cfg.flight_upper) - self.case.waypoint_margin
        for _ in range(200):
            candidate = self.rng.uniform(lower, upper)
            if _flight_clearance(candidate, cfg) < self.case.waypoint_margin:
                continue
            if np.linalg.norm(candidate - state[:3]) < 1.3:
                continue
            if len(obstacles) and np.any(np.linalg.norm(obstacles[:, :3] - candidate, axis=1)
                                         < obstacles[:, 3] + cfg.vehicle_radius + cfg.safety_margin + 0.4):
                continue
            self.goal = candidate
            self.reaches += 1
            self.goals.append(candidate.tolist())
            return


def _flight_clearance(position: np.ndarray, cfg: PLCBFConfig) -> float:
    return float(np.min(flight_clearances(position, cfg)))
