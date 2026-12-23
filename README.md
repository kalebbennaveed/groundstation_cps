# groundstation_cps
This is the ground station for loading the RVIZ panel to control robots for the Cyber Physical Oceanography Project

## DPCBF flight experiment

The [5-, 8- and 14-obstacle mission scripts](experiments/dpcbf/README.md#run-one-mission-at-a-time) support network-isolated simulation with `--simulate`. Without that flag they start a controller that waits for the meSch GUI. See the [validation limits](experiments/dpcbf/README.md#validation-against-simulator-revision-a926e55) before use.

The [experiment guide](experiments/dpcbf/README.md) includes the complete unstable-flight recording, the offline replay and instructions for building and testing the persistent-reference controller.

## DPCBF flight recordings

The three completed `px4_201` flights on December 22, 2026 (Detroit time) reached final hover. Folder names use UTC, so they start with `20261223`.

On the lab groundstation, open `$HOME/experiments/groundstation_cps/colcon_ws/dpcbf_runs/`. The same directory is mounted at `/root/colcon_ws/dpcbf_runs/` inside the regular ROS container.

- **5 obstacles** — `20261223T000005_89bbc777/` · 16 goals reached
- **10 obstacles** — `20261223T001643_c803d9a9/` · 8 goals reached
- **12 obstacles** — `20261223T003836_d5cb5ada/` · 15 goals reached. Recording ended during descent.

Each run contains 11 CSV files and two metadata files. Start with `metadata.json` for the settings and `events.csv` for mission start and hover times. Use `vehicle_state.csv` for measured PX4 data, `goals.csv` and `obstacles.csv` for the scenario, and `publisher/<publisher-run-id>/publications.csv` for the setpoints published by the groundstation.

The **14-obstacle attempt** is in `20261223T003712_b3423f2b/`. The controller rejected Start because the measured position overlapped a virtual obstacle's safety envelope. That folder contains diagnostic data only.

These December 22 recordings are stored locally. The optional dedicated Docker image writes to `dpcbf_runs/` at the repository root instead.
