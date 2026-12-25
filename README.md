# groundstation_cps
This is the ground station for loading the RVIZ panel to control robots for the Cyber Physical Oceanography Project

## DPCBF flight experiment

The [5-, 8- and 14-obstacle mission scripts](experiments/dpcbf/README.md#run-one-mission-at-a-time) support network-isolated simulation with `--simulate`. Without that flag they start a controller that waits for the meSch GUI. See the [validation limits](experiments/dpcbf/README.md#validation-against-simulator-revision-a926e55) before use.

The [experiment guide](experiments/dpcbf/README.md) includes the complete unstable-flight recording, the offline replay and instructions for building and testing the persistent-reference controller.

## DPCBF flight recordings

The three `px4_201` flights below reached final hover on December 22, 2026 (Detroit time). The archive names use UTC, so they start with `20261223`.

- **5 obstacles** · 16 goals reached · [Download logs (33.3 MiB)](https://raw.githubusercontent.com/kalebbennaveed/groundstation_cps/main/experiments/dpcbf/20261223T000005_89bbc777.tar.gz) · [File checksums](experiments/dpcbf/20261223T000005_89bbc777.sha256)
- **10 obstacles** · 8 goals reached · [Download logs (18.4 MiB)](https://raw.githubusercontent.com/kalebbennaveed/groundstation_cps/main/experiments/dpcbf/20261223T001643_c803d9a9.tar.gz) · [File checksums](experiments/dpcbf/20261223T001643_c803d9a9.sha256)
- **12 obstacles** · 15 goals reached · [Download logs (12.9 MiB)](https://raw.githubusercontent.com/kalebbennaveed/groundstation_cps/main/experiments/dpcbf/20261223T003836_d5cb5ada.tar.gz) · [File checksums](experiments/dpcbf/20261223T003836_d5cb5ada.sha256). Recording ended during descent.

Each archive contains 11 CSVs and two metadata files. Start with `metadata.json` for the settings and `events.csv` for the mission start and hover times. Use `vehicle_state.csv` for measured PX4 data, `goals.csv` and `obstacles.csv` for the scenario, and `publisher/<publisher-run-id>/publications.csv` for the setpoints published by the groundstation.

### Extract and verify a recording

From the repository root, run the following for the 5-obstacle flight. For 10 or 12 obstacles, change `run` to `20261223T001643_c803d9a9` or `20261223T003836_d5cb5ada`, respectively. Each checksum file covers the 13 extracted files.

```bash
run=20261223T000005_89bbc777
out=$(mktemp -d)
tar -xzf "experiments/dpcbf/$run.tar.gz" -C "$out"
(cd "$out" && sha256sum -c -) < "experiments/dpcbf/$run.sha256"
echo "$out/$run"
```

### Local recordings

The regular ROS container writes to `/root/colcon_ws/dpcbf_runs/`, mounted on the lab groundstation at `$HOME/experiments/groundstation_cps/colcon_ws/dpcbf_runs/`. The optional dedicated Docker image writes to `dpcbf_runs/` at the repository root.

The **14-obstacle attempt** stayed local in `20261223T003712_b3423f2b/`. The controller rejected Start because the measured position overlapped a virtual obstacle's safety envelope. That folder contains diagnostic data only.
