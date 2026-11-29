#!/usr/bin/env bash
set -euo pipefail
# These processes belong to the isolated course container.
for pattern in '/lib/amphibious_perception/' 'ros2 bag record' 'ros2 launch amphibious_navigation' 'ros2 launch amphibious_gazebo' '/lib/amphibious_control/' '^gz sim '; do
  docker exec amphibious-jazzy pkill -INT -f "$pattern" || true
done
