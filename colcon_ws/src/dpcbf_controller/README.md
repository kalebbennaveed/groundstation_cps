# DPCBF ground-station experiment

This ROS 2 Galactic package runs the rotor-space DPCBF from the lab simulator's [dpcbf branch at a926e55](https://github.com/kalebbennaveed/lab-experiment-sim-starter/tree/a926e5552adb323d479a1f849a4ff9e925fcf75a). The simulator and flight versions of `core/dpcbf.py` have the same SHA-256 as this copy. The ground station uses the DPCBF path from the simulator’s `ros2/plcbf_controller` package and keeps its own `dpcbf_controller` package name and launch command. The source manifest records the upstream revision and numerical file hashes.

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
- With the default `attitude_source: flatness`, PX4 `VehicleLocalPosition` supplies position, velocity, acceleration and heading. Each measurement anchors the observer, which advances the reconstructed state to the request time using the held reference, geometric tracker and motor dynamics. The solver takes all 18 entries from that snapshot, including body rates. It receives no previous rotor prediction in this mode.
- With `attitude_source: px4`, the solver uses the latest position and velocity plus the onboard `VehicleAttitude` quaternion converted to ENU/FLU. Both samples must be fresh and their timestamps must agree within one control period. By default, body rates come from the last acknowledged rotor prediction. A hold clears that history.
- Flight output always uses the persistent reference. The publisher initializes its reference from the measured start position with zero velocity and acceleration. Every accepted update advances its previous transmitted position, velocity and acceleration to the current tick. The new target changes jerk according to `(target - a) / 0.25`. The target limits are ±2 m/s² east and north, and ±1 m/s² up.
- To translate a rotor intervention to this acceleration interface, the worker compares the predicted velocity at the DPCBF shifted point with a second rotor prediction from the same state and goal under the same rotor bounds. The comparison solve omits sphere and wall constraints. The worker adds the velocity difference divided by the 50 ms period to PLCBF-style reference tracking feedback, then bounds the target. It checks the shaped reference against walls and reflecting spheres over the 1.5 s horizon, trying bounded alternatives when needed. The publisher checks the next segment again at its actual activation time. The decision log distinguishes the rotor QP certificate from the checked, uncertified outgoing trajectory.
- `reference_screen_step` controls how often the worker samples the 1.5 s path. The default `0.0` uses the control period of 50 ms. A stationary reference near a wall can reject even a move away from the wall because of the distance allowance between samples. Setting `0.01` in `config/experiment.yaml` reduces that wall allowance while preserving the 50 ms allowance for moving spheres. Both settings keep the 20 Hz publication rate and the publisher’s independent segment checks. The 10 ms setting failed the sphere clearance test in one recorded rerun. See the [validation results](../../../experiments/dpcbf/README.md#validation-against-simulator-revision-a926e55).
- The 18-state model contains position, velocity, a full rotation matrix, and body rates. Its inputs are four squared rotor speeds. The solver uses the branch's shifted-point sphere barriers, wall braking rows, rotor bounds, geometric nominal controller, hard QP and slack fallback. With the flight defaults it integrates one 50 ms period in five RK4 steps. The branch specifies the omissions of motor lag and rotor angular-momentum terms in the DPCBF prediction model.
- The independent 20 Hz publisher sends position, velocity, net acceleration, jerk and fixed yaw in NED on `/px4_201/fmu/in/trajectory_setpoint`. A missing, late or rejected result produces a hold at the last transmitted position with zero velocity, acceleration and jerk. The four squared rotor speeds stay in the model. Direct prediction is available only for offline comparison in `scripts/replay_onset.py`. Remove the old `reference_mode` parameter from local configuration files.
- Status and obstacle markers use `/dpcbf_controller/status` and `/dpcbf_controller/obstacles`. The flight configuration is in `config/experiment.yaml`.

## Recording and tests

The node reports `dpcbf_state` as `propagated` for flatness and `measured` for PX4 attitude. The request log includes that selection and `reference_screen_step`. The rotor solver’s `initial_source=measured` means it accepted the supplied 18-state vector without substituting model rates. This includes the observer snapshot in flatness mode.

In PX4 attitude mode, `vehicle_attitude.csv` records the received quaternions and resets, `reconstruction.csv` keeps the simultaneous acceleration-based estimates, and `requests.csv` records the state and sample timestamps used by the solver. Each run also records the mission configuration, PX4 telemetry, reconstructed state, goals, moving obstacles, worker requests, decisions, timing, cycles, and the independent publisher's `publications.csv`. DPCBF decision rows include the nominal and solved squared rotor speeds, obstacle barriers, wall margin, slack, predicted state and predicted path. The PLCBF replay importer expects its own policy-rollout fields.

`scripts/test_docker.sh` builds a temporary ROS workspace and runs the package tests on loopback DDS with the lab's nonlinear PX4 emulator. The script uses `groundstation-dpcbf:latest` and builds the attitude message in the disposable workspace when the base image predates it. Numerical tests include the upstream CasADi and convex-QP fixtures and hash checks for the vendored source.
