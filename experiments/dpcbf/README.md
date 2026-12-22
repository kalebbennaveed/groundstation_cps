# Reproduce the DPCBF flight onset and test the persistent reference

The archive contains the complete ground-station run `20261206T000921_09b0676c` from the evening of December 5, 2026 in Detroit. The independent publisher's clock and the setpoints it sent to PX4 are in `publisher/20261206T000923_98ef6db2/publications.csv`. The operator initiated the final descent. Use elapsed time from `mission_start_monotonic` in `metadata.json` for onset analysis. The flight recorded reconstructed attitude. Measuring actual roll and pitch would require onboard attitude data from another recording.

## Prepare the experiment workspace

For a fresh checkout of the ground station on `main`, run these commands once from the repository root on the host. The preparation script applies the PX4 message list and GUI changes to the pinned submodules and skips changes that are already present.

```bash
git submodule update --init -- colcon_ws/src/px4_msgs colcon_ws/src/dasc_ros_common colcon_ws/src/dasc_robot_gui
bash docker/dpcbf/prepare.sh colcon_ws/src
```

In the configured Galactic ground-station container, build the packages after initial setup or a source update. The default flight mode uses only `VehicleLocalPosition` for telemetry. The optional measured-attitude mode shares the same Python module, so the workspace must also build the `VehicleAttitude` message type.

```bash
cd /root/colcon_ws
source /opt/ros/galactic/setup.bash
colcon build --packages-up-to dpcbf_controller dasc_robot_gui ground_station_launch
```

## Run one mission at a time

In the existing ground-station container, source the workspace once per shell. The controller waits for **Start Mission** after warmup. Keep only one experiment controller running.

```bash
source /root/colcon_ws/install/setup.bash
ros2 launch dpcbf_controller experiment.launch.py obstacle_count:=5
```

Use `obstacle_count:=8` or `obstacle_count:=14` for the other missions. This setup targets `/px4_201` and writes CSVs to the host's `colcon_ws/dpcbf_runs` directory. Check for **WARMUP DONE** and **PX4 STATE READY** before using the lab's normal flight handover. The controller does not arm the aircraft or enter OFFBOARD.

### Optional dedicated Docker image

Use the host terminal in this checkout with Docker Compose v2. The three scripts set the number of simultaneous **virtual** obstacles. Each uses the same 50 ms default screen, 20 Hz publisher, seed 7, six-goal minimum and 75 s minimum before the final leg.

All three scripts default to `/px4_201` on ROS domain 4. The DPCBF image opens the meSch panel with one robot and `px4_201` as Robot 1. Initializing topics applies the name shown in the panel. Changing that field does not retarget the controller. Its namespace comes from the launch configuration or the `VEHICLE_NAMESPACE` override.

Run an isolated simulation first. The commands below use the local `groundstation-dpcbf:latest` image for its dependencies, rebuild this checkout’s controller in a disposable workspace, and run the noisy nonlinear PX4 peer without network access. For a new machine, build the image as shown below first.

```bash
./experiments/dpcbf/mission_5.sh --simulate
./experiments/dpcbf/mission_8.sh --simulate
./experiments/dpcbf/mission_14.sh --simulate
```

Use `--show-config` to inspect the resolved Compose command without starting a container. The live scripts honor the existing Compose environment overrides for the seed, goal count, duration, namespace and ROS domain. The simulation uses the shipped settings, with only the obstacle count changed.

**Hardware validation is pending.** The scripts without flags build and start a controller on the host ROS network. They do not arm the vehicle, change modes or trigger Start Mission. Pick **one** of the following commands and keep it in the foreground.

```bash
./experiments/dpcbf/mission_5.sh
./experiments/dpcbf/mission_8.sh
./experiments/dpcbf/mission_14.sh
```

Use the existing meSch panel. Wait for **WARMUP DONE** and **PX4 STATE READY** before **Start Mission**. After the mission, use the normal vehicle handover and **Stop Mission** procedure. Close the stopped controller before launching another preset. The scripts share one container name, but separately launched controllers can still conflict on the same PX4 topic. The host’s `dpcbf_runs/` directory contains a timestamped folder per run. Check `experiment.obstacle_count` in its `metadata.json`.

## Unpack and verify all 13 original files

Run these commands from the repository root. Each digest covers the original uncompressed bytes, including both publisher files.

```bash
run=20261206T000921_09b0676c
mkdir -p /tmp/dpcbf-replay
tar -xzf "experiments/dpcbf/$run.tar.gz" -C /tmp/dpcbf-replay
(cd /tmp/dpcbf-replay && sha256sum -c -) < "experiments/dpcbf/$run.sha256"
```

`vehicle_state.csv` and `reconstruction.csv` contain measured and estimated states. Match `requests.csv`, `decisions.csv` and `cycles.csv` by sequence to compare solver input, rotor model prediction and published setpoint. `goals.csv`, `obstacles.csv`, `events.csv`, `timing.csv` and `observer.csv` preserve the mission context. Controller vectors are ENU. Publisher fields ending in `_ned` are the PX4 wire values.

## Build and test the controller

```bash
docker build -f Dockerfile.dpcbf -t groundstation-dpcbf:latest .
bash colcon_ws/src/dpcbf_controller/scripts/test_docker.sh
```

The build applies the lab's PX4 message-list and single-robot GUI changes to copies of the pinned dependencies inside the image. The tests use loopback DDS and a nonlinear quadrotor peer. The suite exercises the 5-, 8- and 14-obstacle presets and the 12-obstacle baseline with both 50 ms and 10 ms wall checks. All missions use the propagated observer state, noisy acceleration, the altitude guard and the first and final goal at ENU `(0, 0, 6.5)` m.

## Replay the recorded inputs through both command paths

From the repository root, after unpacking the archive above, run the replay in an offline container.

```bash
docker run --rm --network none \
  -v "/tmp/dpcbf-replay/$run:/runlog:ro" \
  groundstation-dpcbf:latest bash -ec \
  'source /opt/dpcbf_ws/install/setup.bash && python3 /opt/dpcbf_ws/src/dpcbf_controller/scripts/replay_onset.py /runlog'
```

The default 2.5 s window covers the onset before landing. The replay checks each accepted historical nine-component prediction against the independent publisher log to an absolute tolerance of 1e-6. It evaluates the persistent reference with the same recorded measurements, goals, obstacle positions, body-rate history and publication times. This isolates the effect of reference generation. It reuses the recorded states and does not reconstruct the new observer’s closed-loop response. The separate closed-loop test measures the simulated aircraft's response.

On the saved inputs, 49 published predictions reproduce. The first two north commands were −4.556 and +6.521 m/s². The largest single-slot north acceleration change in the first second is 11.077 m/s² in the recording and 0.363 m/s² for the fixed reference. Its minimum reference altitude in the replay is 6.479 m, with zero holds. The first request after the origin goal targeted ENU (1.377, −2.859, 6.895) m, so the intended leg already had a southward component. The alternating commands are observable independently of that direction.

The [controller README](../../colcon_ws/src/dpcbf_controller/README.md) describes the running experiment, ROS topics, state sources and recording settings.

## Validation against simulator revision `a926e55`

On December 19, 2026, the Galactic image built from the pinned dependencies. The installed Python code, configuration and manifest matched this checkout. All three offscreen GUI tests passed.

The following 50 ms runs reached final hover without an emulated watchdog landing. Each used seed 7 and alternating acceleration disturbances. Timings affect intermediate goals and clearances.

- **5 obstacles** — 16 and 14 goals. Minimum surface gaps were 0.169 m and 0.183 m.
- **8 obstacles** — 13 and 12 goals. Minimum surface gaps were 0.163 m and 0.149 m.
- **14 obstacles** — 11 goals. The minimum surface gap was 0.124 m, only about 4 mm above the configured 0.12 m margin. Minimum clearance to the inset wall was 0.091 m.

These runs test the controller against virtual obstacles in a simulated plant. They do not establish clearance on hardware or on subsequent runs.

Two 12-obstacle runs at the default 50 ms interval reached hover with minimum sphere surface gaps of 0.167 m and 0.142 m. Both exceeded the 0.12 m margin. In the same test batch, one optional 10 ms run passed and one failed. The failed run reached hover but its minimum gap was −0.101 m, indicating overlap with a virtual sphere.

The failed run recorded two missing results at 53.9 s, then six recovery decisions with negative horizon clearance. The publisher rejected the next segments and held position for 32 consecutive ticks beginning at 54.3 s. A moving sphere crossed that position. A hold can maintain publication and still lose clearance to a moving obstacle. These timings describe the observed sequence. They do not establish that the finer sampling alone caused the failure. All three mission scripts use the default 50 ms setting. No physical flight was run.

## Earlier validation at `b1bd7dc`

The public Galactic image built with the pinned submodules on x86-64. The package passed 152 tests, including both DDS missions. Three separate GUI tests passed for the one-, two- and three-robot configurations. In the seed-7 noisy closed-loop test, the simulated vehicle reached 13 goals and final hover. The minimum clearance to the inset lab boundary was 0.398 m, the minimum vehicle-to-sphere surface gap was 0.144 m (configured margin 0.12 m), and peak tilt was 21.8°. The maximum first-second vector acceleration step was 0.362 m/s². Timing and intermediate goals can vary between runs. Hardware validation of the fixed controller is pending.
