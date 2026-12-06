"""Independent PX4 publisher. Only local IPC, reference sampling, and ROS here.

A planner crash does not kill this process. It holds until the GUI explicitly
stops the mission. A normal controller shutdown closes it deliberately.
"""
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np


def send(channel, data):
    try:
        channel.send(json.dumps(data, default=lambda v: v.tolist(), allow_nan=False).encode())
        return True
    except BlockingIOError:
        return False  # Bounded IPC: never stall flight output on a slow reader.


def receive(channel):
    packets = []
    # Bound work per callback even if the peer floods the channel.
    for _ in range(64):
        try:
            packets.append(json.loads(channel.recv(65536)))
        except BlockingIOError:
            break
    return packets


class PublisherProcess:
    def __init__(self, config):
        self.channel, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.channel.setblocking(False)
        child.setblocking(False)
        self.process = subprocess.Popen([sys.executable, '-m', 'dpcbf_controller.publisher',
            str(child.fileno()), json.dumps(config)], pass_fds=(child.fileno(),), start_new_session=True)
        child.close()
        deadline = time.monotonic()+15.
        while time.monotonic() < deadline and self.process.poll() is None:
            if any(p['kind'] == 'ready' for p in self.poll()):
                return
            time.sleep(.01)
        self.close()
        raise RuntimeError('Independent setpoint publisher failed to start')

    def send(self, kind, **data):
        try:
            return send(self.channel, dict(kind=kind, **data))
        except OSError:
            raise RuntimeError('Independent setpoint publisher stopped')

    def poll(self):
        return receive(self.channel)

    def close(self):
        if self.process.poll() is None:
            self.send('close')
            try:
                self.process.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                self.process.wait(timeout=3.)
        self.channel.close()


def main():
    # Do not import node.py, JAX, the observer or the PLCBF configuration class.
    import rclpy
    from rclpy.node import Node
    from dasc_msgs.msg import MeschMissionStatus
    from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint
    from .publication import PublicationState
    from .recorder import Recorder

    channel = socket.socket(fileno=int(sys.argv[1]))
    config = json.loads(sys.argv[2])
    state = PublicationState(SimpleNamespace(**config['bounds']), config['period'],
                             config['tau'], config['max_lateness'], config['reference_mode'])
    recorder = Recorder(Path(config['log_directory'])/'publisher', dict(
        process='independent publication', state_time_basis='host_monotonic',
        receipt='local ROS publication; actual PX4 receipt is unobserved'))
    rclpy.init(args=[])
    node = Node('dpcbf_setpoint_publisher', use_global_arguments=False)
    ns = config['vehicle_namespace'].rstrip('/')
    publisher = node.create_publisher(TrajectorySetpoint, ns+'/fmu/in/trajectory_setpoint', 10)
    mode_pub = (node.create_publisher(OffboardControlMode, ns+'/fmu/in/offboard_control_mode', 10)
                if config['publish_offboard_mode'] else None)
    last_publication = None
    logging_error = ''
    connected, closing = True, False
    last_status = 0.

    def notify(packet):
        nonlocal connected
        if connected:
            try:
                send(channel, packet)
            except OSError:
                connected = False

    def status():
        notify(dict(kind='status', epoch=state.epoch, allowed=state.allowed,
                    enabled=state.enabled, publication=last_publication))

    def gui(msg):
        if msg.mission_quit or msg.mission_start:
            state.gui(msg.mission_start and not msg.mission_quit)
            status()

    node.create_subscription(MeschMissionStatus, '/px4/gs/plcbf_mission_command', gui, 1)

    def tick():
        nonlocal closing, last_publication, logging_error, last_status
        for packet in receive(channel):
            kind = packet['kind']
            if kind == 'close':
                closing = True
                state.stop(state.epoch)
            elif kind == 'start':
                state.start(packet['epoch'], packet['position'], time.monotonic())
            elif kind == 'stop':
                state.stop(packet['epoch'])
            elif kind == 'hold':
                state.hold(packet['epoch'], packet['reason'])
            elif kind == 'target' and not logging_error:
                state.offer(packet, time.monotonic())
        now = time.monotonic()
        if state.enabled and now >= state.next_publication:
            if logging_error:
                state.hold(state.epoch, logging_error)
            scheduled = state.next_publication
            segment, packet, reason = state.prepare(now)
            # A scheduling stall during validation must not activate an old
            # prediction. It still publishes an interior hold immediately.
            if packet and time.monotonic()-scheduled > state.max_lateness:
                state.hold(state.epoch, 'DPCBF application event late; discarding prediction')
                now = time.monotonic()
                segment, packet, reason = state.prepare(now)
            reference = segment.reference
            def ned(v):
                return np.asarray([v[1], v[0], -v[2]], dtype=np.float32).tolist()
            message = TrajectorySetpoint()
            message.timestamp = node.get_clock().now().nanoseconds//1000
            message.position, message.velocity, message.acceleration = map(ned,
                (reference[:3], reference[3:6], reference[6:9]))
            message.jerk = ned((segment.target-reference[6:9])/config['tau'])
            message.yaw = float((math.pi/2-config['yaw_enu']+math.pi) % (2*math.pi)-math.pi)
            message.yawspeed = 0.
            if hasattr(message, 'raw_mode'):
                message.raw_mode = False
            published_at = time.monotonic()
            publisher.publish(message)
            if mode_pub is not None:
                mode = OffboardControlMode(timestamp=message.timestamp, position=True)
                mode_pub.publish(mode)
            state.commit(segment, published_at)
            last_publication = dict(epoch=state.epoch, publication_id=state.publication_id,
                monotonic=now, published_monotonic=published_at, scheduled_publication=scheduled, publication_lateness=now-scheduled,
                next_publication=state.next_publication, reference_enu=reference.tolist(),
                acceleration_target_enu=segment.target.tolist(), hold_reason=reason,
                sequence=packet['sequence'] if packet else 0,
                result=packet['result'] if packet else None,
                recovery=bool(packet and packet['recovery']), setpoint_timestamp=message.timestamp,
                position_ned=list(message.position), velocity_ned=list(message.velocity),
                acceleration_ned=list(message.acceleration), jerk_ned=list(message.jerk), yaw_ned=message.yaw)
            # Separate writer; a blocked disk never runs in this ROS callback.
            try:
                recorder.row('publications', last_publication)
            except RuntimeError as error:
                logging_error = str(error)
            status()
            last_status = now
        elif now-last_status >= .1:
            status()
            last_status = now
        if not connected and not state.enabled:
            closing = True

    node.create_timer(.001, tick)
    notify(dict(kind='ready', pid=os.getpid()))
    def terminate(signum, frame):
        nonlocal closing
        closing = True
    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGINT, terminate)
    try:
        while rclpy.ok() and not closing:
            rclpy.spin_once(node, timeout_sec=.01)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        recorder.close()
        channel.close()


if __name__ == '__main__':
    main()
