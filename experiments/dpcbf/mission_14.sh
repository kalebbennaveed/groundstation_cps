#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export OBSTACLE_COUNT=14
source experiments/dpcbf/mission.bash
