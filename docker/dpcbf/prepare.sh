#!/usr/bin/env bash
# Apply the lab message list and one-drone Start Mission button to pinned sources.
set -euo pipefail
patches="$(cd "$(dirname "$0")" && pwd)"
for package in px4_msgs dasc_robot_gui; do
  (
    cd "${1:?expected colcon source directory}/$package"
    patch="$patches/$package.patch"
    if git apply --reverse --check "$patch" 2>/dev/null; then
      exit 0
    fi
    git apply --check "$patch"
    git apply "$patch"
  )
done
