"""DPCBF flight adapter for PX4 telemetry and persistent trajectory setpoints."""
from dataclasses import asdict, fields
import json
import math
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import signal
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from dasc_msgs.msg import MeschMissionStatus
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .core.affine_plcbf import AffineProfile
from .core.dpcbf import dpcbf_config_from_mapping
from .core.config import ExperimentConfig as ModelConfig
from .core.plcbf import PLCBFConfig
from .core.reference import ReferenceSegment, reference_at
from .experiment import Experiment, ExperimentConfig, ned_enu
from .lab import original_lab_control, validate_lab_bounds
from .flat_observer import FlatStateObserver, RECONSTRUCTION_ASSUMPTIONS
from .reconstruction import reconstruct_quadrotor
from .observer_plant import CompiledObserverPlant
from .recorder import Recorder
from .worker import ControlWorker
from .setpoint_guard import wire_position, check_segment
from .publication import proposed_segment
from .publisher import PublisherProcess
from .px4_state import attitude_enu_flu


class DPCBFNode(Node):
    def __init__(self, **kwargs):
        super().__init__('dpcbf_controller', **kwargs)
        def parameter(name, default):
            return self.declare_parameter(name, default,
                ParameterDescriptor(read_only=True, description='Startup configuration')).value
        defaults = dict(vehicle_namespace='/px4_201',
            publish_offboard_mode=False, state_timeout=.15,
            max_compute_time=.05, max_event_lateness=.005, yaw_enu=0., frame_id='map',
            log_directory='/tmp/dpcbf_runs', record_rollouts=True,
            algorithm='dpcbf', attitude_source='flatness', reference_screen_step=0.,
            dpcbf_config_json='{"wall_braking":[1.0,1.0,0.5]}')
        self.options = {k: parameter(k, v) for k, v in defaults.items()}
        self.reference_mode = 'persistent'
        self.reference_screen_step = float(self.options['reference_screen_step'])
        if not np.isfinite(self.reference_screen_step) or self.reference_screen_step < 0.:
            raise ValueError('reference_screen_step must be 0 (controller.dt) or a positive step [s]')
        self.attitude_source = self.options['attitude_source']
        if self.attitude_source not in ('px4', 'flatness'):
            raise ValueError("attitude_source must be 'px4' or 'flatness'")
        self.dpcbf_state = 'propagated' if self.attitude_source == 'flatness' else 'measured'
        self.attitude = None
        self.attitude_error = 'Waiting for PX4 VehicleAttitude'
        self.position_stamp = 0
        self.ready_reported = False
        self.algorithm = self.options['algorithm']
        if self.algorithm != 'dpcbf':
            raise ValueError('dpcbf_controller requires algorithm=dpcbf')
        self.dpcbf_config = dpcbf_config_from_mapping(json.loads(self.options['dpcbf_config_json']))
        if self.dpcbf_config.integrate_from != 'measured':
            raise ValueError('Flight DPCBF requires integrate_from=measured (start from each request state)')
        # DPCBF: x_next of the last DPCBF result that was actually published (omega source).
        self.dpcbf_offer = self.dpcbf_model_state = None
        values = {}
        lab_defaults = original_lab_control()
        for field in fields(PLCBFConfig):
            default = 15 if field.name == 'max_obstacles' else getattr(lab_defaults, field.name)
            if field.name == 'flight_polygon':
                value = json.loads(parameter('controller.flight_polygon_json', json.dumps(default)))
                values[field.name] = tuple(tuple(p) for p in value)
            else:
                value = parameter('controller.' + field.name,
                                  list(default) if isinstance(default, tuple) else default)
                values[field.name] = tuple(value) if isinstance(default, tuple) else value
        self.control_config = PLCBFConfig(**values)
        validate_lab_bounds(self.control_config)
        experiment_values = {}
        for field in fields(ExperimentConfig):
            default = ((0., 0., 6.5) if field.name in ('first_goal_enu', 'final_goal_enu')
                       else 75.0 if field.name == 'minimum_mission_duration'
                       else 12 if field.name == 'obstacle_count'
                       else getattr(ExperimentConfig(), field.name))
            value = parameter(field.name, list(default) if isinstance(default, tuple) else default)
            experiment_values[field.name] = tuple(value) if isinstance(default, tuple) else value
        self.experiment_config = ExperimentConfig(**experiment_values)
        self.model = ModelConfig()
        for group in ('vehicle', 'controller'):
            obj = getattr(self.model, group)
            prefix = 'vehicle' if group == 'vehicle' else 'tracker'
            for field in fields(obj):
                setattr(obj, field.name, parameter(prefix+'.'+field.name, getattr(obj, field.name)))
        self.model.trajectory.yaw = self.options['yaw_enu']
        self.model.trajectory.yaw_rate = 0.
        # Preserve the source profile; no reduced horizon/policy/integration mode.
        self.profile = AffineProfile(publication_dt=self.control_config.dt)
        self.model.simulation.dt = self.profile.integration_dt
        self.model.validate()
        for name in ('state_timeout', 'max_compute_time', 'max_event_lateness'):
            if not np.isfinite(self.options[name]) or self.options[name] <= 0:
                raise ValueError(name+' must be finite and positive')
        if self.options['max_compute_time'] > self.control_config.dt:
            raise ValueError('Compute budget cannot exceed the publication period')
        self.experiment = Experiment(self.control_config, self.experiment_config)
        self.state = None
        self.state_valid = False
        self.state_error = 'No VehicleLocalPosition received on /'+self.options['vehicle_namespace'].strip('/')+'/fmu/out/vehicle_local_position'
        self.samples = {}
        self.resets = {}
        self.observer = None
        self.sequence = self.generation = 0
        self.enabled = False
        self.recovery_active = False
        self.fault = ''
        self.holding = False
        self.hold_reason = self.hold_requested = self.logging_error = ''
        self.request_due = self.observer_needs_reset = False
        self.pending = self.answer = None
        self.recorder = Recorder(self.options['log_directory'], dict(
            controller=asdict(self.control_config), experiment=asdict(self.experiment_config),
            model=asdict(self.model), profile=asdict(self.profile), options=self.options,
            internal_frame='ENU/FLU', px4_frame='NED/FRD',
            algorithm=self.algorithm, dpcbf=asdict(self.dpcbf_config),
            formulation=('DPCBF-QP on the 18-state rigid body (squared rotor speeds), RK4 one period; '
                         'bounded target for the persistent p/v/a reference'),
            source='lab-experiment-sim-starter/ros2/plcbf_ros/plcbf_ros/core/dpcbf.py',
            receiver_model='Immediate sample-and-hold at local publication; actual PX4 receipt is unobserved',
            obstacle_source='internally generated synthetic spheres only',
            fallback='last validated transmitted position, zero velocity/acceleration/jerk; continuous 20 Hz',
            recovery='Softened DPCBF QP, spheres first and walls last; logged as uncertified',
            state_reconstruction=RECONSTRUCTION_ASSUMPTIONS,
            solver_attitude_source=self.attitude_source, reference_mode=self.reference_mode,
            dpcbf_state=self.dpcbf_state, reference_tau_seconds=self.profile.reference_tau,
            max_attitude_position_skew_s=self.control_config.dt if self.attitude_source == 'px4' else None,
            motor_state='Flatness equilibrium anchors with persistent shadow commands and motor lag',
            state_time_basis='host_receipt_monotonic',
            clock_model='Latest received state treated as current at host receipt; mission and propagation use elapsed host monotonic time; PX4 sample stamps checked for inter-topic skew in px4 attitude mode; no transport-delay compensation'))
        manifest = Path(__file__).resolve().parents[1]/'core_source.json'
        if not manifest.is_file():
            manifest = Path(get_package_share_directory('dpcbf_controller'))/'core_source.json'
        self.recorder.metadata['core_source'] = json.loads(manifest.read_text())
        self.recorder.metadata['scenario_source'] = json.loads((manifest.parent/'scenario_source.json').read_text())
        self.recorder.metadata['observer_execution'] = 'JAX float64, identical full RK4 and SVD step; parity-tested against source NumPy'
        warmup_started = time.monotonic()
        self.get_logger().info('WARMUP STARTED: compiling DPCBF-QP and observer; flight outputs DISABLED')
        self.worker = ControlWorker(self.control_config, self.model, self.dpcbf_config, self.recorder.incoming)
        deadline = time.monotonic()+180.
        try:
            while True:
                ready = self.worker.poll()
                if ready:
                    if ready['kind'] != 'ready':
                        raise RuntimeError(ready.get('error', 'Numerical worker failed'))
                    self.recorder.metadata.update(ready)
                    self.recorder.save_metadata()
                    break
                if time.monotonic() > deadline or not self.worker.process.is_alive():
                    raise RuntimeError('Numerical worker warmup did not finish')
                time.sleep(.02)
        except Exception:
            self.worker.close()
            self.recorder.close()
            raise
        self.observer_plant = CompiledObserverPlant(self.model.vehicle,
            self.model.simulation.wind, self.model.simulation.external_force)
        self.warmup_seconds = time.monotonic()-warmup_started
        self.recorder.metadata['total_warmup_seconds'] = self.warmup_seconds
        self.recorder.save_metadata()
        ns = '/'+self.options['vehicle_namespace'].strip('/')
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.obstacle_pub = self.create_publisher(MarkerArray, '~/obstacles', 10)
        self.state_sub = self.create_subscription(VehicleLocalPosition, ns+'/fmu/out/vehicle_local_position', self.on_state, qos_profile_sensor_data)
        if self.attitude_source == 'px4':
            self.attitude_sub = self.create_subscription(VehicleAttitude, ns+'/fmu/out/vehicle_attitude',
                                                         self.on_attitude, qos_profile_sensor_data)
        self.publisher_epoch = self.publication_id = 0
        self.held_wire_reference = None
        self.output = PublisherProcess(dict(bounds=asdict(self.control_config),
            period=self.profile.publication_dt, tau=self.profile.reference_tau, reference_mode=self.reference_mode,
            max_lateness=self.options['max_event_lateness'], vehicle_namespace=ns,
            publish_offboard_mode=self.options['publish_offboard_mode'],
            yaw_enu=self.options['yaw_enu'], log_directory=str(self.recorder.path)))
        self.timer = self.create_timer(.001, self.tick)
        self.last_timing_report = 0
        self.diagnostics_timer = self.create_timer(1., self.report_diagnostics)
        self.get_logger().info('WARMUP DONE: solver and observer ready in %.2f s (solver %.2f s). Flight outputs remain DISABLED.' % (
            self.warmup_seconds, ready['warmup_seconds']))
        self.get_logger().info('DPCBF input: %s state, attitude source=%s, body-rate source=%s. Waiting for fresh telemetry.' %
                               (self.dpcbf_state, self.attitude_source,
                                'observer' if self.dpcbf_state == 'propagated' else self.dpcbf_config.body_rate_source))
        self.get_logger().info('INITIAL POSITION: ENU %s m; PX4 local NED %s m. Manually fly here and settle, then press Start Mission in the gs.launch.py GUI.' % (
            self.experiment.start_state[:3].round(3).tolist(), ned_enu(self.experiment.start_state[:3]).round(3).tolist()))
        self.get_logger().info('First destination ENU %s m; %d simultaneous obstacles; at least %d goals and %.1f s before the final leg. Fresh valid PX4 telemetry is required at Start.' % (
            self.experiment.goal.round(3).tolist(), self.experiment_config.obstacle_count,
            self.experiment_config.goal_count, self.experiment_config.minimum_mission_duration))
        self.get_logger().info('OUTPUT: independent 20 Hz publisher with direct GUI Stop; missing updates hold the last transmitted position with zero velocity/acceleration.')
        self.get_logger().info('TIMING: %.1f ms publication period; %.1f ms worker budget. Live summary every second; all samples in %s/timing.csv' % (
            self.profile.publication_dt*1000, self.options['max_compute_time']*1000, self.recorder.path))
        self.event('warmup_done', 'solver_and_observer_seconds=%.6f' % self.warmup_seconds)
        self.publish_status()

    def ros_seconds(self):
        return self.get_clock().now().nanoseconds*1e-9

    def record(self, name, data):
        try:
            self.recorder.row(name, data)
        except RuntimeError as error:
            # Recording errors are visible and stop mission progress, but must
            # never remove the trajectory stream from an airborne vehicle.
            if not self.logging_error:
                self.logging_error = str(error)
                self.get_logger().error(self.logging_error)
            if self.enabled:
                self.request_hold(self.logging_error)

    def event(self, name, detail='', flush=True):
        self.record('events', dict(ros_time=self.ros_seconds(), monotonic=time.monotonic(), event=name, detail=detail))
        # Disk/queue synchronization is never on the active flight path.
        if flush and not self.enabled and not self.logging_error:
            self.recorder.flush()

    def request_hold(self, reason):
        """Request an output hold; only an explicit GUI stop disables output."""
        if self.enabled:
            if self.hold_requested != reason:
                self.output.send('hold', epoch=self.publisher_epoch, reason=reason)
            self.hold_requested = reason
            self.pending = self.answer = None
            self.dpcbf_offer = self.dpcbf_model_state = None
            self.observer_needs_reset = True

    def reset_observer(self, now):
        self.observer = FlatStateObserver(self.model.vehicle, self.model.controller,
            max_age=self.options['state_timeout'], max_propagation=self.options['state_timeout'],
            wind=self.model.simulation.wind, external_force=self.model.simulation.external_force)
        self.observer._plant = self.observer_plant
        quad, acc, received = self.samples['flat']
        self.observer.update_reconstruction(quad, acc, received, arrival_time=received)
        self.observer.set_held_reference(
            self.held_wire_reference if self.held_wire_reference is not None else self.segment.reference,
            self.held_reference_time, yaw=self.options['yaw_enu'])
        self.observer.shadow_controller_tick(now)
        self.next_shadow = now+self.profile.controller_dt
        self.observer_needs_reset = False

    def receive(self, name, msg, resets):
        now = time.monotonic()
        raw = {key: getattr(msg, key) for key in msg.get_fields_and_field_types()}
        self.record(name, dict(received_monotonic=now, ros_time=self.ros_seconds(), **raw))
        changed = resets != self.resets.get(name)
        self.resets[name] = resets
        if self.enabled and changed:
            self.request_hold('Estimator reset: '+name)
        return now

    def on_attitude(self, msg):
        received = self.receive('vehicle_attitude', msg, (msg.quat_reset_counter,))
        stamp = int(msg.timestamp_sample)
        try:
            if stamp <= 0:
                raise ValueError('VehicleAttitude has no sample timestamp')
            rotation = attitude_enu_flu(msg.q)
        except ValueError as error:
            self.attitude_error = 'Invalid VehicleAttitude: '+str(error)
            self.ready_reported = False
            if self.enabled:
                self.request_hold(self.attitude_error)
            return
        if self.attitude is not None:
            _, previous_stamp, previous_receipt = self.attitude
            if stamp == previous_stamp:
                return  # A repeated sample does not refresh its age.
            if stamp < previous_stamp and received-previous_receipt <= self.options['state_timeout']:
                return
        self.attitude = (rotation, stamp, received)
        self.attitude_error = ''
        self.report_input_ready(received)

    def report_input_ready(self, now):
        ready = not self.state_readiness_error(now)
        if ready and not self.ready_reported:
            self.get_logger().info('PX4 STATE READY: local position valid, solver attitude source='+self.attitude_source)
        self.ready_reported = ready

    def solver_state(self):
        """Latest telemetry for PX4 attitude mode and offline comparisons."""
        state = np.array(self.samples['flat'][0][:18], dtype=float)
        if self.attitude_source == 'px4':
            state[6:15] = self.attitude[0].ravel()
        return state

    def on_state(self, msg):
        try:
            received = self.receive('vehicle_state', msg, tuple(getattr(msg, name) for name in
                ('xy_reset_counter', 'z_reset_counter', 'vxy_reset_counter', 'vz_reset_counter', 'heading_reset_counter')))
            state = np.r_[ned_enu([msg.x, msg.y, msg.z]), ned_enu([msg.vx, msg.vy, msg.vz])]
            acceleration = ned_enu([msg.ax, msg.ay, msg.az])
            yaw = math.atan2(math.sin(math.pi/2-msg.heading), math.cos(math.pi/2-msg.heading))
            invalid = [name for name in ('xy_valid', 'z_valid', 'v_xy_valid', 'v_z_valid',
                'heading_good_for_control') if not getattr(msg, name)]
            invalid += [name for name in ('x', 'y', 'z', 'vx', 'vy', 'vz', 'ax', 'ay', 'az',
                'heading') if not np.isfinite(getattr(msg, name))]
            if invalid:
                raise ValueError('VehicleLocalPosition invalid fields: '+', '.join(invalid))
            started = time.perf_counter()
            quad = reconstruct_quadrotor(state, acceleration, yaw, self.model.vehicle)
            reconstruction_ms = (time.perf_counter()-started)*1000
            self.state = state
            self.samples['flat'] = (quad, acceleration, received)
            if self.enabled and not self.observer_needs_reset:
                self.observer.update_reconstruction(quad, acceleration, received, arrival_time=received)
            self.state_valid = True
            self.position_stamp = int(msg.timestamp_sample)
            self.state_error = ''
            self.report_input_ready(received)
            self.record('reconstruction', dict(state_epoch_monotonic=received, received_monotonic=received,
                enabled=self.enabled, state22_enu_flu=quad, acceleration_enu=acceleration, yaw_enu=yaw,
                reconstruction_ms=reconstruction_ms, method='zero_jerk_snap_constant_yaw_equilibrium_rotors'))
        except ValueError as error:
            self.state_valid = self.ready_reported = False
            reason = str(error)
            if not self.enabled and reason != self.state_error:
                self.get_logger().warning('PX4 STATE NOT READY: '+reason)
            self.state_error = reason
            if self.enabled:
                self.request_hold(reason)

    def state_readiness_error(self, now):
        if self.state_error:
            return self.state_error
        if not self.state_valid or 'flat' not in self.samples:
            return 'No valid reconstructed VehicleLocalPosition sample available'
        age = now-self.samples['flat'][-1]
        if age > self.options['state_timeout']:
            return 'No new valid VehicleLocalPosition: %.1f ms since receipt exceeds %.1f ms' % (
                age*1000, self.options['state_timeout']*1000)
        if self.attitude_source == 'px4':
            if self.attitude_error:
                return self.attitude_error
            _, stamp, received = self.attitude
            if now-received > self.options['state_timeout']:
                return 'Stale VehicleAttitude: no fresh sample within state_timeout'
            if self.position_stamp <= 0 or abs(stamp-self.position_stamp)*1e-6 > self.control_config.dt:
                return 'VehicleAttitude and VehicleLocalPosition sample times differ by more than one control period or are missing'
        return ''

    def start(self):
        if self.enabled:
            return
        now = time.monotonic()
        if not self.worker.process.is_alive():
            raise ValueError('Numerical worker is stopped; restart the node')
        if self.worker.busy:
            raise ValueError('Wait for the previous numerical job to finish')
        state_error = self.state_readiness_error(now)
        if state_error:
            raise ValueError(state_error)
        state = self.samples['flat'][0][:6]
        self.hold_position = wire_position(state[:3], self.control_config)
        initial = np.r_[self.hold_position, np.zeros(6)]
        self.segment = ReferenceSegment(initial, np.zeros(3), now, self.profile.reference_tau)
        self.held_wire_reference = initial.copy()
        self.held_reference_time = now
        self.reset_observer(now)
        self.experiment.start(state, now)
        self.recorder.metadata.update(resolved_seed=self.experiment.resolved_seed,
                                      script_start_enu=self.experiment.start_state[:3].tolist(),
                                      first_goal_enu=self.experiment.goal.tolist(),
                                      initial_obstacles_enu=self.experiment.initial_obstacles.tolist(),
                                      mission_start_monotonic=now)
        self.recorder.save_metadata()
        self.next_publication = now+self.profile.publication_dt
        self.next_shadow = now+self.profile.controller_dt
        self.fault = ''
        self.holding = True
        self.hold_reason = 'waiting for first DPCBF result'
        self.hold_requested = ''
        self.recovery_active = False
        self.dpcbf_offer = self.dpcbf_model_state = None
        self.enabled = True
        self.generation += 1
        self.pending = self.answer = None
        self.event('start', 'seed=%d obstacles=%d goals=%d' % (self.experiment.resolved_seed,
            self.experiment_config.obstacle_count, self.experiment_config.goal_count))
        self.next_publication = time.monotonic()+self.profile.publication_dt
        if not self.output.send('start', epoch=self.publisher_epoch, position=self.hold_position):
            self.enabled = False
            raise RuntimeError('Publisher start handoff unavailable; press Stop then Start again')

    def stop(self):
        self.output.send('stop', epoch=self.publisher_epoch)
        self.enabled = False
        self.holding = False
        self.hold_requested = self.hold_reason = ''
        self.request_due = False
        self.recovery_active = False
        self.generation += 1
        self.pending = self.answer = None
        self.experiment.phase = 'idle'
        self.event('stop')
        self.publish_status()

    def on_mission(self, msg):
        if msg.mission_quit:
            self.stop()
        elif msg.mission_start and not self.enabled:
            try:
                self.start()
            except (ValueError, RuntimeError) as error:
                # Do not queue/retry a rejected click when telemetry recovers.
                if self.enabled:
                    self.request_hold(str(error))
                self.output.send('stop', epoch=self.publisher_epoch)
                self.event('start_rejected', str(error))
                self.get_logger().error('GUI start rejected: %s. Press Stop Mission, then Start Mission to retry.' % error)
                self.publish_status(dict(start_error=str(error)))

    def publish_status(self, diagnostics=None):
        state_error = self.state_readiness_error(time.monotonic())
        data = dict(phase=self.experiment.phase, obstacle_count=self.experiment_config.obstacle_count,
            warmup_done=True, warmup_seconds=self.warmup_seconds, enabled=self.enabled,
            active_obstacles=len(self.experiment.obstacles), goal_count=self.experiment_config.goal_count,
            goals_reached=self.experiment.reached, goal_index=self.experiment.goal_index,
            goal_enu=self.experiment.goal.tolist(), script_start_enu=self.experiment.start_state[:3].tolist(),
            fault=self.fault, sequence=self.sequence, motor_estimated=True,
            recovery_active=self.recovery_active, holding=self.holding, hold_reason=self.hold_reason,
            logging_error=self.logging_error,
            state_input=('VehicleLocalPosition + VehicleAttitude' if self.attitude_source == 'px4' else 'VehicleLocalPosition'),
            solver_attitude_source=self.attitude_source, reference_mode=self.reference_mode,
            dpcbf_state=self.dpcbf_state, state_reconstruction=RECONSTRUCTION_ASSUMPTIONS,
            state_ready=not bool(state_error), state_error=state_error, state_time_basis='host_receipt_monotonic',
            timing_summary=self.recorder.timing_summary(), last_timing=self.recorder.last_timing)
        data.update(diagnostics or {})
        self.status_pub.publish(String(data=json.dumps(data)))

    def report_diagnostics(self):
        self.publish_status()
        if self.recorder.count == self.last_timing_report:
            return
        self.last_timing_report = self.recorder.count
        last, summary = self.recorder.last_timing, self.recorder.timing_summary()
        self.get_logger().info('DPCBF TIMING: n=%d solve last/mean/max=%.2f/%.2f/%.2f ms; worker=%.2f ms; request-to-result=%.2f ms (available %.2f ms); late worker/results=%d/%d; over-budget=%d' % (
            summary['samples'], last['compute_ms'], summary['mean_compute_ms'], summary['max_compute_ms'],
            last['worker_ms'], last['request_to_result_ms'], last['available_ms'],
            summary['worker_deadline_misses'], summary['callback_deadline_misses'], summary['compute_budget_exceeded']))

    def publish_obstacles(self, obstacles):
        array = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        array.markers.append(clear)
        for obstacle_id, obstacle in zip(self.experiment.obstacle_ids, obstacles):
            marker = Marker()
            marker.header.frame_id = self.options['frame_id']
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns, marker.id = 'dpcbf', obstacle_id
            marker.type, marker.action = Marker.SPHERE, Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, obstacle[:3])
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = marker.scale.z = float(2*obstacle[3])
            marker.color.r, marker.color.a = 1., .7
            array.markers.append(marker)
        self.obstacle_pub.publish(array)

    def submit(self, now, snapshot=None):
        snapshot = self.observer.snapshot(now) if snapshot is None else snapshot
        if not snapshot.quality.valid:
            raise ValueError('Invalid full state: '+', '.join(snapshot.quality.reasons))
        previous_phase = self.experiment.phase
        obstacles = self.experiment.update(snapshot.state[:6], now)
        self.sequence += 1
        if self.dpcbf_state == 'propagated':
            # Observer snapshot at the request time, anchored on the latest sample (as PLCBF).
            state, model_state = np.array(snapshot.state[:18], dtype=float), None
        else:
            # PX4 attitude. p, v: latest
            # VehicleLocalPosition; R: VehicleAttitude; omega: x_next of the previous published
            # result (body_rate_source=model; None after a hold, then the reconstruction's omega).
            state, model_state = self.solver_state(), self.dpcbf_model_state
        request = dict(sequence=self.sequence, generation=self.generation, source_time=now,
            application_time=self.next_publication, state=state, model_state=model_state,
            obstacles=obstacles.copy(), goal=self.experiment.goal.copy(), continuation_target=None)
        request['persistent_reference'] = reference_at(self.segment, self.next_publication)
        request['reference_tau'] = self.profile.reference_tau
        request['tracking_error'] = float(np.linalg.norm(state[:3]-reference_at(self.segment, now)[:3]))
        # Sample step of the worker's 1.5 s reference-target screen (0 = controller.dt);
        # persistent_reference.select_reference_target explains the wall trap it addresses.
        request['reference_screen_step'] = self.reference_screen_step
        self.pending = request
        self.worker.submit(request)
        if previous_phase != self.experiment.phase and self.experiment.phase in ('settling', 'hover'):
            detail = 'ALL %d GOALS REACHED. Final goal ENU %s m retained; virtual obstacles cleared; %s. Setpoints continue through solver holds until Stop; no automatic landing.' % (
                self.experiment.reached, self.experiment.goal.round(3).tolist(), self.experiment.phase.upper())
            self.get_logger().info(detail)
            self.event(self.experiment.phase, detail, flush=False)
        self.record('requests', dict(**request, observer_quality=asdict(snapshot.quality),
            attitude_source=self.attitude_source, dpcbf_state=self.dpcbf_state, position_timestamp_sample=self.position_stamp,
            attitude_timestamp_sample=self.attitude[1] if self.attitude is not None else None,
            attitude_received_monotonic=self.attitude[2] if self.attitude is not None else None))
        self.record('obstacles', dict(sequence=self.sequence, monotonic=now,
            generation=self.generation, obstacle_ids=self.experiment.obstacle_ids,
            obstacles_enu=obstacles, phase=self.experiment.phase))
        self.record('goals', dict(sequence=self.sequence, generation=self.generation, monotonic=now,
            goal_index=self.experiment.goal_index, goal_count=self.experiment_config.goal_count,
            goals_reached=self.experiment.reached, goal_enu=self.experiment.goal,
            phase=self.experiment.phase))
        self.publish_obstacles(obstacles)

    def candidate_segment(self, now):
        pending, answer = self.pending, self.answer
        reason = self.hold_requested or self.logging_error or self.state_readiness_error(now)
        if reason:
            raise ValueError(reason)
        if pending is None or answer is None:
            raise RuntimeError('DPCBF result unavailable at publication deadline')
        if now-pending['application_time'] > self.options['max_event_lateness']:
            raise RuntimeError('DPCBF application event late; discarding prediction')
        if answer['completed_monotonic'] > pending['application_time']:
            raise RuntimeError('DPCBF computation finished after its publication deadline')
        if answer['processing_seconds'] > self.options['max_compute_time']:
            raise RuntimeError('DPCBF exceeded max_compute_time')
        result = answer['result']
        certified = result['accepted'] and result.get('rotor_certificate_valid', result['certificate_valid'])
        # Softened QP (status 'slack'): published as uncertified recovery, as in the simulator.
        recovery = bool(result['accepted'] and result['recovery_active'] and result['status'] == 'slack')
        if not certified and not recovery:
            raise RuntimeError('DPCBF '+result['status'])
        segment = proposed_segment(self.reference_mode, self.segment, dict(result, obstacles=pending['obstacles'],
            obstacle_epoch=pending['source_time']), now, self.control_config)
        check_segment(segment, self.profile.publication_dt, self.control_config)
        return segment, result, recovery or result.get('reference_recovery', False)

    def receive_publications(self):
        for packet in self.output.poll():
            if packet['kind'] != 'status':
                continue
            if packet['epoch'] > self.publisher_epoch:
                self.publisher_epoch = packet['epoch']
                self.on_mission(MeschMissionStatus(mission_start=packet['allowed'],
                                                  mission_quit=not packet['allowed']))
            publication = packet['publication']
            if (self.enabled and publication and publication['epoch'] == self.publisher_epoch
                    and publication['publication_id'] > self.publication_id):
                self.accept_publication(publication)

    def accept_publication(self, publication):
        """Feed back what the isolated process actually published, before planning."""
        now = publication['monotonic']
        skipped = publication['publication_id'] > self.publication_id+1
        self.publication_id = publication['publication_id']
        segment = ReferenceSegment(publication['reference_enu'],
            publication['acceleration_target_enu'], now, self.profile.reference_tau)
        self.segment = segment
        reference = segment.reference
        reason, result, recovery = (publication[k] for k in ('hold_reason', 'result', 'recovery'))
        self.hold_position = ned_enu(publication['position_ned'])
        self.held_wire_reference = np.r_[self.hold_position,
            ned_enu(publication['velocity_ned']), ned_enu(publication['acceleration_ned'])]
        self.held_reference_time = publication['published_monotonic']
        was_holding, previous_reason = self.holding, self.hold_reason
        was_recovery = self.recovery_active
        self.holding = bool(reason)
        self.hold_reason = reason
        self.hold_requested = ''
        self.recovery_active = recovery
        # Carry rates only from the rotor proposal associated with the acknowledged slot.
        offer, self.dpcbf_offer = self.dpcbf_offer, None
        self.dpcbf_model_state = (offer[1] if offer is not None and not self.holding
                                  and publication['sequence'] == offer[0] else None)
        if self.holding and not was_holding:
            self.generation += 1
            self.observer_needs_reset = True
        if self.holding and (not was_holding or
                (previous_reason == 'waiting for first DPCBF result' and reason != previous_reason)):
            self.get_logger().warning('POSITION HOLD: '+reason+'; setpoints continue at 20 Hz')
            self.event('hold', reason, flush=False)
        elif was_holding and not self.holding:
            self.get_logger().info('DPCBF updates resumed from the published hold reference')
            self.event('hold_ended', flush=False)
        if recovery and not was_recovery:
            label = 'dpcbf_slack_recovery' if result['status'] == 'slack' else 'reference_horizon_recovery'
            self.get_logger().warning(label+'; see rotor and reference clearances in decisions.csv')
            self.event(label, result['status'], flush=False)
        elif was_recovery and not recovery:
            self.event('recovery_ended', 'position hold' if self.holding else 'regular admission resumed', flush=False)
        # Missing acknowledgements require a fresh observer anchor. The child
        # independently recorded every publication, even while this process stalled.
        self.observer_needs_reset |= skipped
        self.pending = self.answer = None
        self.next_publication = publication['next_publication']
        self.request_due = True
        if not self.observer_needs_reset:
            self.observer.set_held_reference(self.held_wire_reference, self.held_reference_time,
                source_timestamp=now, published_at=self.held_reference_time, yaw=self.options['yaw_enu'])
        scope = ('position hold; no obstacle certificate' if self.holding else
                 'persistent reference; checked segment, no rotor certificate on transmitted path')
        self.record('cycles', dict(sequence=publication['sequence'], generation=self.generation,
            monotonic=now, published_monotonic=self.held_reference_time,
            publication_id=self.publication_id, scheduled_publication=publication['scheduled_publication'],
            publication_lateness=publication['publication_lateness'],
            state_enu=self.samples['flat'][0], reference_enu=reference,
            acceleration_target_enu=segment.target, setpoint_timestamp=publication['setpoint_timestamp'],
            position_ned=publication['position_ned'], velocity_ned=publication['velocity_ned'],
            acceleration_ned=publication['acceleration_ned'], jerk_ned=publication['jerk_ned'],
            yaw_ned=publication['yaw_ned'], phase=self.experiment.phase,
            state_epoch_monotonic=self.samples['flat'][-1], output_mode='hold' if self.holding else self.algorithm,
            hold_reason=reason, accepted=bool(result and result['accepted']), recovery_active=recovery,
            rotor_certificate_valid=bool(result and result.get('rotor_certificate_valid', result['certificate_valid'])),
            reference_recovery=bool(result and result.get('reference_recovery')),
            certificate_valid=bool(result and result['certificate_valid']), certificate_scope=scope))
        self.publish_status(dict(status='position_hold' if self.holding else result['status'],
            accepted=bool(result and result['accepted']), certificate_valid=bool(result and result['certificate_valid']),
            certificate_scope=scope))

    def offer_result(self):
        # Prepare for the scheduled slot. The publisher re-samples and checks
        # the exact reference at its actual publication time independently.
        _, result, recovery = self.candidate_segment(self.pending['application_time'])
        self.output.send('target', epoch=self.publisher_epoch, base_publication=self.publication_id,
            application_time=self.pending['application_time'], sequence=self.pending['sequence'],
            target=result['target'], recovery=recovery,
            obstacles=self.pending['obstacles'], obstacle_epoch=self.pending['source_time'],
            result={k: result[k] for k in ('accepted', 'certificate_valid', 'rotor_certificate_valid', 'reference_recovery', 'status') if k in result})
        self.dpcbf_offer = (self.pending['sequence'], np.asarray(result['next_state'], dtype=float))
        self.answer = None

    def tick(self):
        try:
            self.receive_publications()
            response = self.worker.poll()
            if response:
                if response['kind'] == 'error':
                    raise RuntimeError(response['error'])
                result = response['result']
                self.recorder.timing(response['sequence'], result['timings']['total_seconds']*1000,
                    (time.monotonic()-response['source_time'])*1000, self.profile.publication_dt*1000,
                    worker_ms=response['processing_seconds']*1000,
                    available_ms=(response['application_time']-response['source_time'])*1000,
                    compute_budget_ms=self.options['max_compute_time']*1000,
                    worker_late=response['completed_monotonic'] > response['application_time'],
                    generation=response['generation'])
                if self.pending and response['generation'] == self.generation and response['sequence'] == self.pending['sequence']:
                    self.answer = response
                    if self.enabled:
                        self.offer_result()
            if not self.enabled:
                return
            now = time.monotonic()
            reason = self.state_readiness_error(now) or self.logging_error
            if not self.worker.process.is_alive():
                reason = 'Numerical worker stopped; restart node to resume motion'
            if reason:
                self.request_hold(reason)
                return
            if self.hold_requested:
                return  # Wait until the independent publisher commits the hold.
            if self.observer_needs_reset:
                self.reset_observer(now)
            shadow_snapshot = None
            if now >= self.next_shadow:
                shadow_started = time.perf_counter()
                shadow_snapshot = self.observer.snapshot(now)
                command = self.observer.shadow_controller_tick(now)
                self.record('observer', dict(monotonic=now, scheduled_tick=self.next_shadow,
                    state=shadow_snapshot.state, motor_command=command, quality=asdict(shadow_snapshot.quality),
                    compute_ms=(time.perf_counter()-shadow_started)*1000))
                self.next_shadow = now+self.profile.controller_dt
            if self.request_due:
                self.request_due = False
                if not self.worker.busy and now < self.next_publication:
                    self.submit(now, shadow_snapshot)
        except (ValueError, RuntimeError, ArithmeticError) as error:
            self.request_hold(str(error))

    def destroy_node(self, stop_output=True):
        if stop_output:
            self.output.close()
        else:
            # An unexpected planner failure leaves the independent hold alive.
            self.output.channel.close()
        self.worker.close()
        self.recorder.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    def terminate(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    node = None
    unexpected_failure = False
    try:
        node = DPCBFNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except BaseException:
        unexpected_failure = True
        raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if node is not None:
            node.destroy_node(stop_output=not unexpected_failure)
        if rclpy.ok():
            rclpy.shutdown()
