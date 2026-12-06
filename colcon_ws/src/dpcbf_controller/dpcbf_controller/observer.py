from __future__ import annotations
"""Persistent, ROS-free physical-state observer with explicit estimate quality.

All timestamps are seconds in one *already mapped* clock. Acquisition and
arrival times remain distinct; this module never treats a PX4 boot timestamp
as a ROS epoch. Body rates and rotor speeds are rad/s. ``update_pose`` accepts
an xyzw quaternion for marker-to-world rotation; optional calibrated rigid
transforms map it to body-to-world. ``update_pv`` accepts calibrated world p/v.

Snapshots align asynchronous measurements at their latest common epoch using
bounded constant-acceleration/rate estimates, then predict with the corrected
rigid body and actually held motor command. These are estimates, not a claim
of fully measured state. Candidate prediction never mutates live memory.
"""

from collections import deque
from dataclasses import dataclass
from threading import RLock

import numpy as np

from .core.config import ControllerConfig
from .core.controller import GeometricController, desired_rotation, hat
from .core.dynamics import Quadrotor
from .core.types import Reference, State


def _array(value, shape, name):
    result = np.asarray(value, dtype=np.float64)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f'{name} must be a finite array with shape {shape}')
    return result.copy()


def _immutable(value):
    # A bytes-backed array cannot be made writable again with setflags.
    arr = np.asarray(value, dtype=np.float64)
    return np.frombuffer(arr.tobytes(), dtype=np.float64).reshape(arr.shape)


def _time(value):
    value = float(value)
    if not np.isfinite(value) or value < 0:
        raise ValueError('Timestamp must be finite nonnegative seconds in the mapped clock')
    return value


def _rotation(value):
    result = _array(value, (3, 3), 'rotation')
    if not np.allclose(result.T @ result, np.eye(3), atol=1e-6, rtol=0) or not np.isclose(np.linalg.det(result), 1., atol=1e-6):
        raise ValueError('Rotation must be a proper orthonormal body-to-world matrix')
    return result


def quaternion_rotation(quaternion_xyzw):
    q = _array(quaternion_xyzw, (4,), 'xyzw quaternion')
    norm = np.linalg.norm(q)
    if not np.isclose(norm, 1., atol=1e-3):
        raise ValueError('Orientation must be a unit quaternion')
    x, y, z, w = q / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def so3_exp(vector):
    vector = _array(vector, (3,), 'rotation increment')
    theta = np.linalg.norm(vector)
    matrix = hat(vector)
    if theta < 1e-7:
        return np.eye(3) + (1-theta**2/6)*matrix + (.5-theta**2/24)*(matrix @ matrix)
    return np.eye(3) + np.sin(theta)/theta*matrix + (1-np.cos(theta))/theta**2*(matrix @ matrix)


def so3_log(rotation):
    rotation = _rotation(rotation)
    theta = np.arccos(np.clip((np.trace(rotation)-1)/2, -1., 1.))
    skew = np.array([rotation[2, 1]-rotation[1, 2], rotation[0, 2]-rotation[2, 0], rotation[1, 0]-rotation[0, 1]])
    if theta < 1e-7:
        return (.5+theta**2/12)*skew
    if np.pi-theta < 1e-5:
        # The sign is unobservable at exactly pi. Such increments are rejected
        # by update_pose, rather than manufacturing a unique angular rate.
        raise ValueError('Orientation increment is ambiguous at pi radians')
    return theta/(2*np.sin(theta))*skew


@dataclass(frozen=True)
class ObserverQuality:
    valid: bool
    reasons: tuple[str, ...]
    ages: tuple[tuple[str, float], ...]
    sources: tuple[tuple[str, str], ...]
    rate_filter_delay: float
    pv_filter_delay: float
    alignment_seconds: float
    prediction_seconds: float
    motor_estimated: bool

    def age(self, field):
        return dict(self.ages).get(field, float('inf'))


@dataclass(frozen=True)
class MotorCommandEvent:
    timestamp: float
    command: np.ndarray
    source: str


@dataclass(frozen=True)
class HeldReferenceEvent:
    application_timestamp: float
    reference: np.ndarray
    yaw: float
    source_timestamp: float
    published_at: float | None


@dataclass(frozen=True)
class ObserverSnapshot:
    state: np.ndarray
    timestamp: float
    prediction_epoch: float
    quality: ObserverQuality
    held_motor_command: np.ndarray
    held_reference: np.ndarray | None
    held_yaw: float
    source_times: tuple[tuple[str, float], ...]
    arrival_times: tuple[tuple[str, float], ...]
    command_history: tuple[MotorCommandEvent, ...]
    reference_history: tuple[HeldReferenceEvent, ...]


class PersistentObserver:
    """Assemble full orientation, measured/estimated rates and persistent motors.

    Only call ``set_held_reference`` when the sample actually becomes applied
    in the receiver model. Publishing a future sample must enqueue it outside
    this observer; publication alone does not change the held reference.
    """

    def __init__(self, vehicle, gains=None, *, max_age=.15, max_propagation=.15,
                 max_pose_gap=.15, rate_filter_tau=.03, max_body_rate=30.,
                 integration_dt=.005, world_rotation=None, world_translation=None,
                 marker_from_body=None, body_origin_in_marker=None, history_size=256,
                 wind=None, external_force=None):
        vehicle.validate()
        values = [max_age, max_propagation, max_pose_gap, max_body_rate, integration_dt]
        if not np.isfinite(values).all() or min(values) <= 0 or not np.isfinite(rate_filter_tau) or rate_filter_tau < 0:
            raise ValueError('Observer limits must be positive and filter time constant nonnegative')
        if integration_dt > min(.01, vehicle.motor_time_constant/2):
            raise ValueError('Observer RK4 integration must resolve the motor lag')
        if isinstance(history_size, bool) or not isinstance(history_size, int) or history_size < 2:
            raise ValueError('history_size must be an integer >= 2')
        self.vehicle = vehicle
        self.max_age, self.max_propagation, self.max_pose_gap = max_age, max_propagation, max_pose_gap
        self.rate_filter_tau, self.max_body_rate, self.integration_dt = rate_filter_tau, max_body_rate, integration_dt
        self.world_rotation = _rotation(np.eye(3) if world_rotation is None else world_rotation)
        self.world_translation = _array(np.zeros(3) if world_translation is None else world_translation, (3,), 'world translation')
        self.marker_from_body = _rotation(np.eye(3) if marker_from_body is None else marker_from_body)
        self.body_origin_in_marker = _array(np.zeros(3) if body_origin_in_marker is None else body_origin_in_marker, (3,), 'marker to body translation')
        self._tracker = GeometricController(vehicle, ControllerConfig() if gains is None else gains)
        self._plant = Quadrotor(vehicle,
            _array(np.zeros(3) if wind is None else wind, (3,), 'wind'),
            _array(np.zeros(3) if external_force is None else external_force, (3,), 'external force'))
        self._lock = RLock()
        self._times, self._arrivals = {}, {}
        self._pv = self._acceleration = self._pose_position = self._rotation = None
        self._estimated_rates = self._telemetry_rates = None
        self._rate_delay = self._pv_delay = 0.
        self._motor_speed = np.full(4, np.sqrt(vehicle.mass*vehicle.gravity/(4*vehicle.thrust_coefficient)))
        self._motor_time = None
        self._motor_source = 'hover_prior'
        self._command = self._motor_speed.copy()
        self._command_source = 'hover_prior'
        self._held_reference = None
        self._held_yaw = 0.
        self._commands = deque(maxlen=history_size)
        self._references = deque(maxlen=history_size)
        # Actuator anchors include command changes and speed observations.
        # A fast motor callback must not move the physical measurement epoch
        # forward and thereby skip nonlinear propagation under past commands.
        self._motor_anchors = deque(maxlen=history_size)
        self._revision = 0
        self._snapshot_cache = None

    @property
    def revision(self):
        """Monotone revision of committed observer data, not prediction work."""
        with self._lock:
            return self._revision

    def _changed(self):
        # Called under the observer lock after every successful mutation.
        # Cached snapshots are immutable and valid only at their exact epoch.
        self._revision += 1
        self._snapshot_cache = None

    def _stamp(self, name, timestamp, arrival_time):
        timestamp = _time(timestamp)
        arrival = timestamp if arrival_time is None else _time(arrival_time)
        if arrival < timestamp-1e-9:
            raise ValueError('Arrival precedes acquisition; map source clocks before updating observer')
        if name in self._times and timestamp <= self._times[name]:
            raise ValueError(f'Duplicate or out-of-order {name} timestamp')
        return timestamp, arrival

    def update_pose(self, position, quaternion_xyzw, timestamp, *, arrival_time=None):
        """Apply calibrated marker/body/world transforms; retain all of SO(3)."""
        position = _array(position, (3,), 'marker position')
        raw = np.asarray(quaternion_xyzw)
        raw_rotation = _rotation(raw) if raw.shape == (3, 3) else quaternion_rotation(raw)
        rotation = self.world_rotation @ raw_rotation @ self.marker_from_body
        body_position = self.world_rotation @ (position + raw_rotation @ self.body_origin_in_marker) + self.world_translation
        with self._lock:
            timestamp, arrival = self._stamp('pose', timestamp, arrival_time)
            rates, delay = None, 0.
            if self._rotation is not None:
                dt = timestamp-self._times['pose']
                if dt <= self.max_pose_gap:
                    increment = self._rotation.T @ rotation
                    raw_rates = so3_log(increment)/dt
                    if np.linalg.norm(raw_rates) > self.max_body_rate:
                        raise ValueError('Orientation increment exceeds max_body_rate')
                    weight = 1. if self.rate_filter_tau == 0 else -np.expm1(-dt/self.rate_filter_tau)
                    rates = raw_rates if self._estimated_rates is None else weight*raw_rates + (1-weight)*(increment.T @ self._estimated_rates)
                    delay = dt/2 if self._estimated_rates is None else weight*dt/2 + (1-weight)*(self._rate_delay+dt)
            self._rotation, self._pose_position = rotation, body_position
            self._estimated_rates, self._rate_delay = rates, delay
            self._times['pose'], self._arrivals['pose'] = timestamp, arrival
            if rates is None:
                self._times.pop('estimated_rates', None)
                self._arrivals.pop('estimated_rates', None)
            else:
                self._times['estimated_rates'], self._arrivals['estimated_rates'] = timestamp, arrival
            self._changed()
            return body_position.copy(), rotation.copy()

    def update_pv(self, position, velocity, timestamp, *, acceleration=None, arrival_time=None, filter_delay=0.):
        """Input p/v and optional net acceleration are already in calibrated world."""
        pv = np.r_[_array(position, (3,), 'position'), _array(velocity, (3,), 'velocity')]
        acceleration = np.zeros(3) if acceleration is None else _array(acceleration, (3,), 'acceleration')
        if not np.isfinite(filter_delay) or filter_delay < 0:
            raise ValueError('Filter delay must be finite and nonnegative')
        with self._lock:
            timestamp, arrival = self._stamp('pv', timestamp, arrival_time)
            self._pv, self._acceleration, self._pv_delay = pv, acceleration, float(filter_delay)
            self._times['pv'], self._arrivals['pv'] = timestamp, arrival
            self._changed()

    def update_rates(self, body_rates, timestamp, *, arrival_time=None):
        rates = _array(body_rates, (3,), 'body rates')
        if np.linalg.norm(rates) > self.max_body_rate:
            raise ValueError('Measured body rates exceed max_body_rate')
        with self._lock:
            timestamp, arrival = self._stamp('rates', timestamp, arrival_time)
            self._telemetry_rates = rates
            self._times['rates'], self._arrivals['rates'] = timestamp, arrival
            self._changed()

    def _advance_motors(self, timestamp):
        if self._motor_time is not None:
            if timestamp < self._motor_time-1e-9:
                raise ValueError('Motor event precedes retained actuator history')
            self._motor_speed = self._command + (self._motor_speed-self._command)*np.exp(-(timestamp-self._motor_time)/self.vehicle.motor_time_constant)
        self._motor_time = timestamp

    def update_motor_command(self, command, timestamp, *, source='telemetry', arrival_time=None):
        command = _array(command, (4,), 'motor command')
        if np.any(command < 0) or np.any(command > self.vehicle.max_motor_speed):
            raise ValueError('Motor command exceeds configured physical limits')
        with self._lock:
            timestamp, arrival = self._stamp('motor_command', timestamp, arrival_time)
            self._advance_motors(timestamp)
            self._command, self._command_source = command, str(source)
            self._times['motor_command'], self._arrivals['motor_command'] = timestamp, arrival
            self._commands.append(MotorCommandEvent(timestamp, _immutable(command), str(source)))
            self._motor_anchors.append((timestamp, self._motor_speed.copy(), command.copy()))
            self._changed()

    def update_motor_speeds(self, motor_speeds, timestamp, *, arrival_time=None):
        speeds = _array(motor_speeds, (4,), 'motor speeds')
        if np.any(speeds < 0) or np.any(speeds > self.vehicle.max_motor_speed):
            raise ValueError('Measured motor speeds exceed configured physical limits')
        with self._lock:
            timestamp, arrival = self._stamp('motors', timestamp, arrival_time)
            if self._motor_time is not None and timestamp < self._motor_time-1e-9:
                raise ValueError('Motor measurement precedes retained actuator history')
            self._motor_speed, self._motor_time, self._motor_source = speeds, timestamp, 'telemetry'
            self._times['motors'], self._arrivals['motors'] = timestamp, arrival
            self._motor_anchors.append((timestamp, speeds.copy(), self._command.copy()))
            self._changed()

    def set_held_reference(self, reference, timestamp, *, yaw=None, source_timestamp=None, published_at=None):
        """Record an actual application event, never a speculative future target."""
        if isinstance(reference, Reference):
            packed = np.r_[reference.position, reference.velocity, reference.acceleration]
            yaw = reference.yaw if yaw is None else yaw
        else:
            packed = reference
        packed = _array(packed, (9,), 'held p/v/a reference')
        yaw = 0. if yaw is None else float(yaw)
        if not np.isfinite(yaw):
            raise ValueError('Held yaw must be finite')
        timestamp = _time(timestamp)
        source_timestamp = timestamp if source_timestamp is None else _time(source_timestamp)
        published_at = None if published_at is None else _time(published_at)
        if source_timestamp > timestamp+1e-9 or (published_at is not None and published_at > timestamp+1e-9):
            raise ValueError('Reference source/publication must not follow application')
        with self._lock:
            if self._references and timestamp <= self._references[-1].application_timestamp:
                raise ValueError('Duplicate or out-of-order held reference application')
            self._held_reference, self._held_yaw = packed, yaw
            self._times['held_reference'] = timestamp
            self._references.append(HeldReferenceEvent(timestamp, _immutable(packed), yaw, source_timestamp, published_at))
            self._changed()

    def _rates(self, timestamp):
        if self._telemetry_rates is not None and timestamp-self._times['rates'] <= self.max_age:
            return self._telemetry_rates, self._times['rates'], 'telemetry', 0.
        if self._estimated_rates is not None:
            return self._estimated_rates, self._times['estimated_rates'], 'pose_difference', self._rate_delay
        return np.zeros(3), None, 'missing', 0.

    def snapshot(self, timestamp):
        """Return an immutable estimate; invalid snapshots must never drive output."""
        timestamp = _time(timestamp)
        with self._lock:
            if self._snapshot_cache is not None and self._snapshot_cache.timestamp == timestamp:
                return self._snapshot_cache
            reasons = []
            rates, rate_time, rate_source, rate_delay = self._rates(timestamp)
            pv_time, pose_time = self._times.get('pv'), self._times.get('pose')
            command_time = self._times.get('motor_command')
            fields = {'pv': pv_time, 'pose': pose_time, 'rates': rate_time, 'motor_command': command_time}
            ages = []
            for name, stamp in fields.items():
                age = float('inf') if stamp is None else timestamp-stamp
                if name == 'rates':
                    age += rate_delay
                elif name == 'pv':
                    age += self._pv_delay
                ages.append((name, age))
                if stamp is None:
                    reasons.append(f'missing_{name}')
                elif timestamp < stamp-1e-9:
                    reasons.append(f'future_{name}')
                elif age > self.max_age:
                    reasons.append(f'stale_{name}')
            times = [value for value in (pv_time, pose_time, rate_time) if value is not None]
            common = max(times, default=timestamp)
            earliest = min(times, default=timestamp)
            if self._motor_anchors:
                # Before the first actuator anchor only the hover prior is
                # known. Later motor events are replayed; they do not advance
                # this common physical epoch.
                common = max(common, self._motor_anchors[0][0])
            alignment, prediction = common-earliest, timestamp-common
            if alignment > self.max_propagation:
                reasons.append('alignment_limit')
            if prediction > self.max_propagation or prediction < -1e-9:
                reasons.append('prediction_limit')
            pv = np.zeros(6) if self._pv is None else self._pv.copy()
            rotation = np.eye(3) if self._rotation is None else self._rotation.copy()
            motors = self._motor_speed.copy()
            command = self._command.copy()
            # Bounded alignment uses observed acceleration and angular rate.
            # Filter delays are retained in quality, not silently discarded.
            if pv_time is not None:
                dt = min(max(common-pv_time, 0.), self.max_propagation)
                pv[:3] += dt*pv[3:] + .5*dt*dt*self._acceleration
                pv[3:] += dt*self._acceleration
            if pose_time is not None:
                dt = min(max(common-pose_time, 0.), self.max_propagation)
                rotation = rotation @ so3_exp(dt*rates)
            anchors = [item for item in self._motor_anchors if item[0] <= common+1e-12]
            if anchors:
                motor_epoch, motors, command = anchors[-1]
                motors = command+(motors-command)*np.exp(-(common-motor_epoch)/self.vehicle.motor_time_constant)
            state = State(pv[:3], pv[3:], rotation, rates.copy(), motors)
            actual_epoch = common
            # Do not extrapolate invalid/asynchronously mismatched data. The
            # returned epoch explicitly exposes this, rather than relabeling it.
            if not reasons:
                events = [item for item in self._motor_anchors if common+1e-12 < item[0] <= timestamp+1e-12]
                events.append((timestamp, None, None))
                epoch = common
                for event_time, event_motors, event_command in events:
                    elapsed = max(0., event_time-epoch)
                    while elapsed > 1e-12:
                        dt = min(elapsed, self.integration_dt)
                        before = state.motor_speed.copy()
                        state = self._plant.step(state, command, dt)
                        state.motor_speed = command+(before-command)*np.exp(-dt/self.vehicle.motor_time_constant)
                        elapsed -= dt
                    epoch = event_time
                    if event_command is not None:
                        state.motor_speed, command = event_motors.copy(), event_command.copy()
                actual_epoch = timestamp
            quality = ObserverQuality(not reasons, tuple(reasons), tuple(ages),
                (('pose', 'measured' if pose_time is not None else 'missing'),
                 ('rates', rate_source), ('motors', self._motor_source), ('motor_command', self._command_source)),
                rate_delay, self._pv_delay, alignment, max(0., prediction), self._motor_source != 'telemetry' or timestamp != self._times.get('motors'))
            snapshot = ObserverSnapshot(_immutable(state.pack()), timestamp, actual_epoch, quality,
                _immutable(self._command), None if self._held_reference is None else _immutable(self._held_reference),
                self._held_yaw, tuple(sorted(self._times.items())), tuple(sorted(self._arrivals.items())),
                tuple(self._commands), tuple(self._references))
            self._snapshot_cache = snapshot
            return snapshot

    def shadow_controller_tick(self, timestamp):
        """Advance retained motors and the unchanged shadow tracker at its tick."""
        with self._lock:
            if self._held_reference is None:
                raise ValueError('No actually held reference is available')
            snapshot = self.snapshot(timestamp)
            errors = [reason for reason in snapshot.quality.reasons if reason != 'missing_motor_command']
            if errors:
                raise ValueError('Observer not ready for shadow tracking: '+', '.join(errors))
            packed = self._held_reference
            reference = Reference(packed[:3], packed[3:6], packed[6:9], self._held_yaw,
                heading=desired_rotation(packed[6:9]+np.array([0., 0., self.vehicle.gravity]), self._held_yaw)[:, 0])
            command = self._tracker(State.unpack(snapshot.state), reference)
            self.update_motor_command(command, timestamp, source='shadow_controller')
            return command.copy()
