"""Real DDS with a full nonlinear quadrotor peer, not PX4 SITL/hardware."""
import json
import math
import multiprocessing as mp
import queue
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, TrajectorySetpoint, OffboardControlMode
from std_msgs.msg import String
from dasc_msgs.msg import MeschMissionStatus
from visualization_msgs.msg import MarkerArray

from dpcbf_controller.core.controller import GeometricController, desired_rotation
from dpcbf_controller.core.dynamics import Quadrotor
from dpcbf_controller.core.types import Reference, State
from dpcbf_controller.experiment import ned_enu


def physics_peer(model, initial_position, commands, states, stop, watchdog):
    plant = Quadrotor(model.vehicle, np.zeros(3), np.zeros(3))
    tracker = GeometricController(model.vehicle, model.controller)
    speed = np.sqrt(model.vehicle.mass*model.vehicle.gravity/(4*model.vehicle.thrust_coefficient))
    state = State(initial_position.copy(), np.zeros(3), np.eye(3), np.zeros(3), np.full(4, speed))
    held = np.r_[state.position, np.zeros(6)]
    motor = state.motor_speed.copy()
    rclpy.init(args=[])
    receiver = Node('plcbf_nonlinear_receiver')
    def received(msg):
        nonlocal held
        now = time.monotonic()
        with watchdog.get_lock():
            if watchdog[0]:
                gap = now-watchdog[1]
                watchdog[2] = max(watchdog[2], gap)
                watchdog[3] = max(watchdog[3], float(gap >= .2))
                watchdog[1] = now
        held = np.r_[ned_enu(msg.position), ned_enu(msg.velocity), ned_enu(msg.acceleration)]
    receiver.create_subscription(TrajectorySetpoint, '/test_px4/fmu/in/trajectory_setpoint', received, 10)
    previous = control = time.monotonic()
    while not stop.is_set():
        rclpy.spin_once(receiver, timeout_sec=0.)
        now = time.monotonic()
        elapsed, previous = now-previous, now
        # Real DDS receipt and the 200 ms watchdog both run outside the planner.
        # A slow planner/test callback cannot manufacture a receiver timeout.
        with watchdog.get_lock():
            if watchdog[0]:
                age = now-watchdog[1]
                watchdog[2] = max(watchdog[2], age)
                if age >= .2:
                    watchdog[3] = 1.
        try:
            update = commands.get_nowait()
            if update is None:
                state = State(initial_position.copy(), np.zeros(3), np.eye(3), np.zeros(3), np.full(4, speed))
                held = np.r_[state.position, np.zeros(6)]
                motor = state.motor_speed.copy()
            else:
                held = update
        except queue.Empty:
            pass
        if now-control >= .01:
            control = now
            ref = Reference(held[:3], held[3:6], held[6:9], 0.,
                heading=desired_rotation(held[6:9]+[0.,0.,model.vehicle.gravity],0.)[:,0])
            motor = tracker(state, ref)
        while elapsed > 1e-10:
            dt = min(.005, elapsed)
            state = plant.step(state, motor, dt)
            elapsed -= dt
        try:
            states.put_nowait((now, state, plant.derivative(state.pack(), motor)[3:6]))
        except queue.Full:
            pass
        stop.wait(.002)
    receiver.destroy_node()
    rclpy.shutdown()


class Peer(Node):
    def __init__(self, model, initial_position):
        super().__init__('plcbf_test_px4')
        self.model = model
        self.initial_position = initial_position.copy()
        ctx = mp.get_context('spawn')
        self.command_queue, self.state_queue = ctx.Queue(64), ctx.Queue(1)
        self.stop_event = ctx.Event()
        self.watchdog = ctx.Array('d', [0., 0., 0., 0.])
        self.process = ctx.Process(target=physics_peer, args=(model, self.initial_position, self.command_queue, self.state_queue, self.stop_event, self.watchdog), daemon=True)
        self.process.start()
        self.plant = Quadrotor(model.vehicle, np.zeros(3), np.zeros(3))
        self.tracker = GeometricController(model.vehicle, model.controller)
        self.publisher = self.create_publisher(VehicleLocalPosition, '/test_px4/fmu/out/vehicle_local_position', qos_profile_sensor_data)
        self.attitude_pub = self.create_publisher(VehicleAttitude, '/test_px4/fmu/out/vehicle_attitude', qos_profile_sensor_data)
        self.disturb_acceleration = False
        self.sample_count = 0
        self.tilt_samples = []
        self.commands, self.modes, self.statuses = [], [], []
        self.markers = []
        self.obstacle_sub = self.create_subscription(MarkerArray, '/dpcbf_controller/obstacles', self.markers.append, 10)
        self.sub = self.create_subscription(TrajectorySetpoint, '/test_px4/fmu/in/trajectory_setpoint', self.on_command, 10)
        self.mode_sub = self.create_subscription(OffboardControlMode, '/test_px4/fmu/in/offboard_control_mode', self.modes.append, 10)
        self.status_sub = self.create_subscription(String, '/dpcbf_controller/status', lambda m: self.statuses.append(json.loads(m.data)), 10)
        self.mission_pub = self.create_publisher(MeschMissionStatus, '/px4/gs/plcbf_mission_command', 1)
        self.source_offset_us = 0  # Clock epoch persists across vehicle resets.
        self.reset_state()
        self.timer = self.create_timer(.01, self.update)

    def on_command(self, msg):
        self.commands.append(msg)  # Assertions/diagnostics only; DDS watchdog is in the peer process.

    def reset_state(self):
        self.command_queue.put(None)
        self.commands.clear()
        self.modes.clear()
        self.statuses.clear()
        self.markers.clear()
        speed = np.sqrt(self.model.vehicle.mass*self.model.vehicle.gravity/(4*self.model.vehicle.thrust_coefficient))
        self.state = State(self.initial_position.copy(), np.zeros(3), np.eye(3), np.zeros(3), np.full(4, speed))
        self.motor = self.state.motor_speed.copy()
        self.sending = self.valid = self.heading_valid = True
        self.heading_reset = 0
        self.invalid_acceleration = False
        self.reset = 0
        self.freeze_stamp = False
        self.stamp = 1
        self.previous = self.last_control = self.last_message = time.monotonic()

    def update(self):
        now = time.monotonic()
        try:
            sampled, self.state, acceleration = self.state_queue.get_nowait()
        except queue.Empty:
            return
        if not self.freeze_stamp:
            self.stamp = int(sampled*1e6)+self.source_offset_us
        if self.sending:
            msg = VehicleLocalPosition()
            msg.timestamp = msg.timestamp_sample = self.stamp
            msg.x, msg.y, msg.z = map(float, ned_enu(self.state.position))
            msg.vx, msg.vy, msg.vz = map(float, ned_enu(self.state.velocity))
            msg.xy_valid = msg.z_valid = msg.v_xy_valid = msg.v_z_valid = self.valid
            msg.ax, msg.ay, msg.az = map(float, ned_enu(acceleration))
            if self.invalid_acceleration:
                msg.ax = float('nan')
            msg.heading = math.pi/2-math.atan2(self.state.rotation[1, 0], self.state.rotation[0, 0])
            msg.heading_good_for_control = self.heading_valid
            msg.heading_reset_counter = self.heading_reset
            msg.xy_reset_counter = self.reset
            if self.disturb_acceleration:
                # First two measured ENU acceleration samples from the December run,
                # used as alternating disturbances on the emulated acceleration channel.
                disturbances = ((-2.03, -6.83, 1.14), (.17, 6.99, -3.81))
                da = ned_enu(disturbances[self.sample_count % 2])
                msg.ax, msg.ay, msg.az = msg.ax+da[0], msg.ay+da[1], msg.az+da[2]
            self.sample_count += 1
            self.tilt_samples.append((now, np.degrees(np.arccos(np.clip(self.state.rotation[2,2], -1., 1.)))))
            self.publisher.publish(msg)
            att = VehicleAttitude()
            att.timestamp = att.timestamp_sample = self.stamp
            # Independent frame construction: PX4 FRD axes expressed in NED.
            body = self.state.rotation
            in_ned = body[[1, 0, 2], :].copy()
            in_ned[2, :] *= -1
            in_ned[:, 1:] *= -1
            x, y, z, w = Rotation.from_matrix(in_ned).as_quat()
            att.q = [float(w), float(x), float(y), float(z)]
            self.attitude_pub.publish(att)

    def destroy_node(self):
        self.stop_event.set()
        self.process.join(timeout=3.)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=2.)
        self.command_queue.close()
        self.state_queue.close()
        return super().destroy_node()


def spin_until(executor, condition, timeout=3.):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline and not condition():
        executor.spin_once(timeout_sec=.001)
    assert condition(), 'Timed out waiting for ROS condition'


def spin_for(executor, seconds):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=.001)


def enable(node, peer, executor, value=True):
    if not value:
        peer.watchdog[0] = 0.
    peer.mission_pub.publish(MeschMissionStatus(mission_start=value, mission_quit=not value))
    spin_until(executor, lambda: node.enabled == value)
    if value:
        with peer.watchdog.get_lock():
            peer.watchdog[:] = [1., time.monotonic(), 0., 0.]


