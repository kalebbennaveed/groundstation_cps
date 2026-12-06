# DPCBF ground-station experiment

This ROS 2 Galactic package runs the rotor-space DPCBF from the lab simulator's [dpcbf branch at 346e015](https://github.com/kalebbennaveed/lab-experiment-sim-starter/tree/346e01578e6bef081c8abd50a1613eeede2f3115). The simulator and flight versions of `core/dpcbf.py` have the same SHA-256 as this copy. The source manifest records the revision and file hashes.

## Build and run

For a fresh checkout, follow the [build, replay and offline test instructions](../../../experiments/dpcbf/README.md). In the configured lab ground-station container, use the installed PX4/DASC message workspace.

```bash
cd /root/colcon_ws
source /opt/ros/galactic/setup.bash
colcon build --packages-up-to dpcbf_controller
# This workspace also builds the VehicleAttitude Python/ROS message.
source install/setup.bash
ros2 launch dpcbf_controller experiment.launch.py log_directory:=/root/colcon_ws/dpcbf_runs
```

The existing ground-station image supplies JAX, SciPy, PX4/DASC messages, and the meSch GUI. For the dedicated image, the repository root also contains `Dockerfile.dpcbf` and `docker-compose.dpcbf.yaml`. Its log volume is `./dpcbf_runs`.

Launch one experiment controller for the vehicle at a time. Both packages listen to the same meSch Start/Stop command and publish to the same PX4 trajectory topic. Wait for **WARMUP DONE** and **PX4 STATE READY** before using the usual **Start Mission** button. The publisher stays idle until Start. **Stop Mission** ends its setpoint stream. The existing commander owns arming and flight-mode changes.

## Mission and signals

- Seed 7 generates 12 reflecting virtual spheres. The suggested start is ENU `[-2.53, -1.50, 6.50]` m. The first and final goals are both `[0, 0, 6.5]` m. The mission runs the existing waypoint generator with the same arrival thresholds, six-goal minimum, 75 s minimum before the final leg, and final hover. Intermediate waypoints depend on the arrival state and obstacle positions.
- The lab default uses PLCBF's telemetry and flatness reconstruction. PX4 `VehicleLocalPosition` supplies Vicon/EKF-derived position, velocity, acceleration and heading. The controller converts to ENU, estimates attitude from acceleration and heading, and carries model body rates from the previous acknowledged rotor solve. A hold clears that rate history. The shadow observer runs independently. The optional `attitude_source: px4` uses the onboard FRD-to-NED quaternion, converted to FLU in ENU and checked against the position timestamp.
- With `reference_mode: persistent`, the publisher initializes its reference from the measured start position with zero velocity and acceleration. Every accepted update advances its previous transmitted position, velocity and acceleration to the current tick. The new target changes jerk according to `(target - a) / 0.25`. The target limits are ±2 m/s² east and north, and ±1 m/s² up.
- To translate a rotor intervention to this acceleration interface, the worker compares the predicted velocity at the DPCBF shifted point with a second rotor prediction from the same state and goal under the same rotor bounds. The comparison solve omits sphere and wall constraints. The worker adds the velocity difference divided by the 50 ms period to PLCBF-style reference tracking feedback, then bounds the target. It checks the shaped reference against walls and reflecting spheres over the 1.5 s horizon, trying bounded alternatives when needed. The publisher checks the next segment again at its actual activation time. The decision log distinguishes the rotor QP certificate from the checked, uncertified outgoing trajectory.
- The 18-state model contains position, velocity, a full rotation matrix, and body rates. Its inputs are four squared rotor speeds. The solver uses the branch's shifted-point sphere barriers, wall braking rows, rotor bounds, geometric nominal controller, hard QP and slack fallback. With the flight defaults it integrates one 50 ms period in five RK4 steps. The branch specifies the omissions of motor lag and rotor angular-momentum terms in the DPCBF prediction model.
- The independent 20 Hz publisher sends position, velocity, net acceleration, jerk and fixed yaw in NED on `/px4_100/fmu/in/trajectory_setpoint`. A missing, late or rejected result produces a hold at the last transmitted position with zero velocity, acceleration and jerk. The four squared rotor speeds stay in the model. For an offline comparison with the unstable flight, use `reference_mode: prediction` and `attitude_source: flatness`. That mode publishes the rotor model's one-step predicted position, velocity and acceleration directly with zero jerk.
- Status and obstacle markers use `/dpcbf_controller/status` and `/dpcbf_controller/obstacles`. The flight configuration is in `config/experiment.yaml`.

## Recording and tests

In PX4 attitude mode, `vehicle_attitude.csv` records the received quaternions and resets, `reconstruction.csv` keeps the simultaneous acceleration-based estimates, and `requests.csv` records the state and sample timestamps used by the solver. Each run also records the mission configuration, PX4 telemetry, reconstructed state, goals, moving obstacles, worker requests, decisions, timing, cycles, and the independent publisher's `publications.csv`. DPCBF decision rows include the nominal and solved squared rotor speeds, obstacle barriers, wall margin, slack, predicted state and predicted path. The PLCBF replay importer expects its own policy-rollout fields.

`scripts/test_docker.sh` builds a temporary ROS workspace and runs the package tests on loopback DDS with the lab's nonlinear PX4 emulator. The script uses `groundstation-dpcbf:latest` and builds the attitude message in the disposable workspace when the base image predates it. Numerical tests include the upstream CasADi and convex-QP fixtures and hash checks for the vendored source.
