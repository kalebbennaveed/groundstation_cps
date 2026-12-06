"""Starter scenario with a finite waypoint mission and final-goal hover."""
from dataclasses import dataclass

import numpy as np

from .core.bounds import flight_clearances
from .core.plcbf import advance_obstacles
from .scenario import PLCBFScenarioConfig, Waypoints, initial_case


def ned_enu(vector):
    """NED <-> ENU is the same involution for p, v and net acceleration."""
    x, y, z = vector
    return np.array([y, x, -z], dtype=float)


@dataclass(frozen=True)
class ExperimentConfig:
    obstacle_count: int = 10
    goal_count: int = 6
    minimum_mission_duration: float = 0.0  # Minimum random-waypoint time, seconds.
    seed: int = 7
    first_goal_enu: tuple = ()  # Empty retains the original script destination.
    final_goal_enu: tuple = ()  # Empty retains a random final destination.
    obstacle_speed_range: tuple = (.45, .90)
    waypoint_tolerance: float = .35
    waypoint_speed_tolerance: float = .5
    waypoint_margin: float = .65
    settle_speed: float = .08
    settle_distance: float = .12

    def __post_init__(self):
        if not np.isfinite(self.minimum_mission_duration) or self.minimum_mission_duration < 0:
            raise ValueError('minimum_mission_duration must be finite and nonnegative')
        for name, minimum in (('obstacle_count', 0), ('goal_count', 1), ('seed', -1)):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
                raise ValueError(name+' must be an integer >= '+str(minimum))
        for name in ('settle_speed', 'settle_distance'):
            if not np.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(name+' must be finite and positive')
        for name in ('first_goal_enu', 'final_goal_enu'):
            goal = np.asarray(getattr(self, name), dtype=float)
            if goal.shape not in ((0,), (3,)) or not np.isfinite(goal).all():
                raise ValueError(name+' must be empty or three finite ENU coordinates')
            object.__setattr__(self, name, tuple(goal))
        object.__setattr__(self, 'obstacle_speed_range', tuple(self.obstacle_speed_range))


class Experiment:
    """All N spheres move together until G goals have been reached.

    initial_case and Waypoints retain the starter's exact random draws,
    clearances, crossing sphere and independent RNG streams. Only the finite
    arrival counter, configured first/final destinations and terminal hover are added here. Measured state always
    comes from PX4; the script's initial state is guidance for manual setup.
    """

    def __init__(self, control_config, config):
        self.control, self.config = control_config, config
        if config.final_goal_enu and np.min(flight_clearances(
                np.asarray(config.final_goal_enu), self.control)) < 0:
            raise ValueError('Final goal is outside the lab boundary')
        self.phase = 'idle'
        self.obstacles = np.empty((0, 7))
        self.obstacle_ids = []
        self.reached = 0
        self.current_reached = False
        self._case(max(0, config.seed))
        self.start_state, self.goal, _ = initial_case(self._case(max(0, config.seed), count=0))
        self.goal = self._initial_goal(self.goal)
        self.goals = [self.goal.tolist()]

    def _initial_goal(self, original):
        configured = (self.config.final_goal_enu if self.config.goal_count == 1
                      and self.config.minimum_mission_duration == 0
                      and self.config.final_goal_enu else self.config.first_goal_enu)
        goal = np.asarray(configured or original, dtype=float).copy()
        if np.min(flight_clearances(goal, self.control)) < 0:
            raise ValueError('Initial goal is outside the lab boundary')
        return goal

    def _case(self, seed, count=None):
        case = PLCBFScenarioConfig(controller=self.control, model='quadrotor', seed=seed,
            obstacle_count=self.config.obstacle_count if count is None else count,
            obstacle_speed_range=self.config.obstacle_speed_range,
            waypoint_tolerance=self.config.waypoint_tolerance,
            waypoint_speed_tolerance=self.config.waypoint_speed_tolerance,
            waypoint_margin=self.config.waypoint_margin)
        case.validate()
        return case

    def start(self, state, now):
        if not np.isfinite(state).all() or np.min(flight_clearances(state[:3], self.control)) < 0:
            raise ValueError('Vehicle must start inside the configured flight volume')
        if not np.isfinite(now):
            raise ValueError('Experiment time must be finite')
        seed = int(np.random.SeedSequence().generate_state(1)[0]) if self.config.seed == -1 else self.config.seed
        case = self._case(seed)
        start, goal, obstacles = initial_case(case)
        # Preserve the script field rather than silently resampling it around
        # a different manual start. Reject an overlapping real vehicle pose.
        if len(obstacles) and np.any(np.linalg.norm(obstacles[:, :3]-state[:3], axis=1)
                <= obstacles[:, 3]+self.control.vehicle_radius+self.control.safety_margin):
            raise ValueError('Measured start overlaps the generated obstacle field; use the script start position')
        self.resolved_seed = seed
        self.start_state = start
        self.waypoints = Waypoints(case, self._initial_goal(goal))
        self.goal = self.waypoints.goal.copy()
        self.goals = self.waypoints.goals
        self.initial_obstacles = obstacles.copy()
        self.obstacles = obstacles.copy()
        self.obstacle_ids = list(range(1, len(obstacles)+1))
        self.reached = 0
        self.current_reached = False
        self.final_goal_active = (self.config.goal_count == 1
                                  and self.config.minimum_mission_duration == 0)
        self.phase = 'running'
        self.started_at = self.last_time = now

    @property
    def goal_index(self):
        return len(self.goals)

    def update(self, state, now):
        if not np.isfinite(now) or now < self.last_time:
            raise ValueError('Experiment time must be finite and monotonic')
        self.last_time = now
        if self.phase == 'running':
            duration_ready = now-self.started_at >= self.config.minimum_mission_duration
            self.obstacles = advance_obstacles(self.initial_obstacles, now-self.started_at,
                                              self.control.bounce_lower, self.control.bounce_upper)
            arrived = (np.linalg.norm(state[:3]-self.goal) <= self.config.waypoint_tolerance
                       and np.linalg.norm(state[3:6]) <= self.config.waypoint_speed_tolerance)
            if arrived and not self.current_reached:
                self.reached += 1
                self.current_reached = True
                if (self.final_goal_active or (not self.config.final_goal_enu
                        and self.reached >= self.config.goal_count and duration_ready)):
                    # End synthetic obstacles, retain the actual final goal.
                    # The persistent p/v/a reference is never reset here.
                    self.phase = 'settling'
                    self.obstacles = np.empty((0, 7))
                    self.obstacle_ids = []
            if self.phase == 'running':
                if (self.current_reached and self.reached >= self.config.goal_count-1
                        and duration_ready and self.config.final_goal_enu):
                    # Replace only the final random destination; PLCBF still
                    # plans the complete trip there with the moving obstacles.
                    self.waypoints.goal = np.asarray(self.config.final_goal_enu).copy()
                    self.waypoints.goals.append(self.waypoints.goal.tolist())
                    self.waypoints.reaches += 1
                    self.final_goal_active = True
                    self.current_reached = False
                else:
                    self.waypoints.update(state[:6], self.obstacles)
                if not np.array_equal(self.waypoints.goal, self.goal):
                    self.goal = self.waypoints.goal.copy()
                    self.current_reached = False
        if self.phase == 'settling' and (np.linalg.norm(state[3:6]) <= self.config.settle_speed
                and np.linalg.norm(state[:3]-self.goal) <= self.config.settle_distance):
            self.phase = 'hover'
        return self.obstacles
