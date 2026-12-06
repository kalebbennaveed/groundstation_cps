"""Flatness measurement adapter around the unchanged full nonlinear observer.

Each local-position sample supplies a new physical q22 estimate. The source
reconstruction assumes zero jerk/snap and locally constant heading; its rotor
speeds are equilibrium estimates. Between samples the original full plant and
shadow geometric tracker predict the state. The caller supplies the state
epoch: the ROS node uses host receipt time, treating the latest state as current
like Eware, with no transport-delay compensation. For explicitly dated offline
samples, retained motor commands after that epoch are replayed. Reference
segments and actually held reference history are preserved.
"""
from dataclasses import replace

import numpy as np

from .observer import PersistentObserver, _array, _rotation


RECONSTRUCTION_ASSUMPTIONS = dict(
    method='source reconstruct_quadrotor / flat_state_to_reference',
    measured='PX4 VehicleLocalPosition: position, velocity, net acceleration, heading',
    jerk='assumed zero', snap='assumed zero',
    yaw_rate='assumed zero locally', yaw_acceleration='assumed zero locally',
    attitude='estimated from acceleration plus gravity and measured heading',
    body_rates='flatness estimate, not gyro telemetry',
    motors='equilibrium allocation at each sample; motor lag and shadow commands between samples',
    limitation='Reconstruction omits drag and rotor transients; nonlinear propagation retains both',
)


class FlatStateObserver(PersistentObserver):
    def update_reconstruction(self, packed, acceleration, timestamp, *, arrival_time=None):
        """Atomically anchor a validated source reconstruction in ENU/FLU.

        Never pass these estimates to the telemetry update methods: their
        quality labels and monotonic actuator-arrival assumptions differ.
        """
        q = _array(packed, (22,), 'reconstructed quadrotor state')
        acceleration = _array(acceleration, (3,), 'net acceleration')
        rotation = _rotation(q[6:15].reshape(3, 3))
        if np.linalg.norm(q[15:18]) > self.max_body_rate:
            raise ValueError('Reconstructed body rates exceed max_body_rate')
        if np.any(q[18:22] < 0) or np.any(q[18:22] > self.vehicle.max_motor_speed):
            raise ValueError('Reconstructed rotor speeds exceed physical limits')
        with self._lock:
            timestamp, arrival = self._stamp('pv', timestamp, arrival_time)
            # Commands are already committed shadow-controller events. Use the
            # command held at the supplied state epoch, then replay subsequent
            # events if an offline caller supplies a delayed measurement.
            prior = [event for event in self._commands if event.timestamp <= timestamp]
            command = prior[-1].command.copy() if prior else q[18:22].copy()
            if self._commands and not prior and len(self._commands) == self._commands.maxlen:
                raise ValueError('Reconstruction predates retained motor command history')
            motors, epoch = q[18:22].copy(), timestamp
            anchors = [(epoch, motors.copy(), command.copy())]
            for event in self._commands:
                if event.timestamp <= timestamp:
                    continue
                motors = command+(motors-command)*np.exp(-(event.timestamp-epoch)/self.vehicle.motor_time_constant)
                epoch, command = event.timestamp, event.command.copy()
                anchors.append((epoch, motors.copy(), command.copy()))
            self._pv, self._acceleration = q[:6].copy(), acceleration
            self._pose_position, self._rotation = q[:3].copy(), rotation
            self._telemetry_rates = q[15:18].copy()
            for name in ('pv', 'pose', 'rates', 'motors'):
                self._times[name], self._arrivals[name] = timestamp, arrival
            self._motor_speed, self._motor_time = motors, epoch
            self._motor_source = 'flatness_equilibrium_then_motor_lag'
            self._command = command
            if not self._commands:
                self._command_source = 'flatness_equilibrium_prior'
            self._motor_anchors.clear()
            self._motor_anchors.extend(anchors)
            self._changed()

    def _rates(self, timestamp):
        if self._telemetry_rates is None:
            return np.zeros(3), None, 'missing', 0.
        return self._telemetry_rates, self._times['rates'], 'flatness_zero_jerk_constant_yaw', 0.

    def snapshot(self, timestamp):
        snapshot = super().snapshot(timestamp)
        sources = dict(snapshot.quality.sources)
        if 'pose' in self._times:
            sources['pose'] = 'flatness_acceleration_heading'
        quality = replace(snapshot.quality, sources=tuple(sources.items()), motor_estimated=True)
        return replace(snapshot, quality=quality)
