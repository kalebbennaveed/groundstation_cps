# groundstation_cps
This is the ground station for loading the RVIZ panel to control robots for the Cyber Physical Oceanography Project

## DPCBF flight experiment

The [5-, 8- and 14-obstacle mission scripts](experiments/dpcbf/README.md#run-one-mission-at-a-time) support network-isolated simulation with `--simulate`. Without that flag they start a controller that waits for the meSch GUI. See the [validation limits](experiments/dpcbf/README.md#validation-against-simulator-revision-a926e55) before use.

The [experiment guide](experiments/dpcbf/README.md) includes the complete unstable-flight recording, the offline replay and instructions for building and testing the persistent-reference controller.
