# Reproduce the DPCBF flight onset and test the persistent reference

The archive contains the complete ground-station run `20261206T000921_09b0676c` from the evening of December 5, 2026 in Detroit. The independent publisher's clock and the setpoints it sent to PX4 are in `publisher/20261206T000923_98ef6db2/publications.csv`. The operator initiated the final descent. Use elapsed time from `mission_start_monotonic` in `metadata.json` for onset analysis. The flight recorded reconstructed attitude. Measuring actual roll and pitch would require onboard attitude data from another recording.

## Get the experiment on a second computer

The build assumes an x86-64 Linux host with Docker, Git and access to the repository and its submodules.

```bash
git clone -b codex/dpcbf-persistent-reference git@github.com:kalebbennaveed/groundstation_cps.git
cd groundstation_cps
git submodule update --init -- colcon_ws/src/px4_msgs colcon_ws/src/dasc_ros_common colcon_ws/src/dasc_robot_gui
```

## Unpack and verify all 13 original files

Run these commands from the repository root. Each digest covers the original uncompressed bytes, including both publisher files.

```bash
run=20261206T000921_09b0676c
mkdir -p /tmp/dpcbf-replay
tar -xzf "experiments/dpcbf/$run.tar.gz" -C /tmp/dpcbf-replay
(cd /tmp/dpcbf-replay && sha256sum -c -) < "experiments/dpcbf/$run.sha256"
```

`vehicle_state.csv` and `reconstruction.csv` contain measured and estimated states. Match `requests.csv`, `decisions.csv` and `cycles.csv` by sequence to compare solver input, rotor model prediction and published setpoint. `goals.csv`, `obstacles.csv`, `events.csv`, `timing.csv` and `observer.csv` preserve the mission context. Controller vectors are ENU. Publisher fields ending in `_ned` are the PX4 wire values.

## Build and test the fixed controller

```bash
docker build -f Dockerfile.dpcbf -t groundstation-dpcbf:latest .
bash colcon_ws/src/dpcbf_controller/scripts/test_docker.sh
```

The build applies the lab's PX4 message-list and single-robot GUI changes to copies of the pinned dependencies inside the image. The tests use loopback DDS and a nonlinear quadrotor peer. They exercise the historical prediction mode and the fixed lab configuration with noisy acceleration, the altitude guard enabled, and the first and final goal at ENU `(0, 0, 6.5)` m.

## Replay the recorded inputs through both command paths

From the repository root, after unpacking the archive above, run the replay in an offline container.

```bash
docker run --rm --network none \
  -v "/tmp/dpcbf-replay/$run:/runlog:ro" \
  groundstation-dpcbf:latest bash -ec \
  'source /opt/dpcbf_ws/install/setup.bash && python3 /opt/dpcbf_ws/src/dpcbf_controller/scripts/replay_onset.py /runlog'
```

The default 2.5 s window covers the onset before landing. The replay checks each accepted historical nine-component prediction against the independent publisher log to an absolute tolerance of 1e-6. It evaluates the persistent reference with the same recorded measurements, goals, obstacle positions, body-rate history and publication times. The replay measures command sensitivity. The separate closed-loop test measures the simulated aircraft's response.

On the saved inputs, 49 published predictions reproduce. The first two north commands were −4.556 and +6.521 m/s². The largest single-slot north acceleration change in the first second is 11.077 m/s² in the recording and 0.363 m/s² for the fixed reference. Its minimum reference altitude in the replay is 6.479 m, with zero holds. The first request after the origin goal targeted ENU (1.377, −2.859, 6.895) m, so the intended leg already had a southward component. The alternating commands are observable independently of that direction.

The [controller README](../../colcon_ws/src/dpcbf_controller/README.md) describes the running experiment, ROS topics, reference modes and recording settings.

## Validation of this revision

The public Galactic image built with the pinned submodules on x86-64. The package passed 152 tests, including both DDS missions. Three separate GUI tests passed for the one-, two- and three-robot configurations. In the seed-7 noisy closed-loop test, the simulated vehicle reached 13 goals and final hover. The minimum clearance to the inset lab boundary was 0.398 m, the minimum vehicle-to-sphere surface gap was 0.144 m (configured margin 0.12 m), and peak tilt was 21.8°. The maximum first-second vector acceleration step was 0.362 m/s². Timing and intermediate goals can vary between runs. Hardware validation of the fixed controller is pending.
