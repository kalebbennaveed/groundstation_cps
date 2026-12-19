#!/usr/bin/env bash
set -euo pipefail

package_dir="$(cd "$(dirname "$0")/.." && pwd)"
image="${DPCBF_TEST_IMAGE:-groundstation-dpcbf:latest}"
test_target=src/dpcbf_controller/test
case "${1:-}" in
  "") ;;
  5|8|14) test_target+="/test_ros_dpcbf.py::test_dds_dpcbf_mission_reaches_hover[mission_$1]" ;;
  *) echo "Usage: $0 [5|8|14]" >&2; exit 2 ;;
esac
# Use the existing Galactic PX4/DASC message installation. Build and run the
# sibling package in a disposable workspace with only loopback DDS.
docker run --rm --network none --cap-drop ALL --security-opt=no-new-privileges \
  --user "$(id -u):$(id -g)" --read-only --tmpfs /tmp:exec --shm-size=256m \
  --env "TEST_TARGET=$test_target" --env HOME=/tmp --env ROS_LOG_DIR=/tmp/ros-log --env ROS_DOMAIN_ID=191 \
  --env ROS_LOCALHOST_ONLY=1 --env RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  --volume "$package_dir:/source:ro" --volume "$package_dir/../px4_msgs:/px4_src:ro" "$image" bash -ec '
    if [[ -f /opt/dpcbf_ws/install/setup.bash ]]; then
      source /opt/dpcbf_ws/install/setup.bash
    else
      source /opt/plcbf_ws/install/setup.bash
    fi
    mkdir -p /tmp/ws/src
    cp -R /source /tmp/ws/src/dpcbf_controller
    cd /tmp/ws
    if ! python3 -c "from px4_msgs.msg import VehicleAttitude" 2>/dev/null; then
      cp -R /px4_src src/px4_msgs
      colcon build --packages-select px4_msgs --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
      source install/setup.bash
    fi
    colcon build --packages-select dpcbf_controller
    source install/setup.bash
    ros2 pkg executables dpcbf_controller
    if [[ "$TEST_TARGET" == src/dpcbf_controller/test ]]; then
      ros2 launch dpcbf_controller experiment.launch.py --show-args
    fi
    if python3 -m pytest -q -rP --tb=short --show-capture=stdout "$TEST_TARGET" > /tmp/dpcbf-pytest.log; then
      grep -E "Noisy DDS mission|First two published|[0-9]+ passed" /tmp/dpcbf-pytest.log
    else
      cat /tmp/dpcbf-pytest.log
      exit 1
    fi
  '
