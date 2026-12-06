#!/usr/bin/env bash
set -euo pipefail
# Cleanly terminate all ROS 2 launch, Gazebo, bridge, and perception/nav nodes in the container.
patterns=(
  'ros2 launch amphibious_'
  '/lib/amphibious_'
  'parameter_bridge'
  'robot_state_publisher'
  'async_slam_toolbox_node'
  'controller_server'
  'planner_server'
  'behavior_server'
  'bt_navigator'
  'lifecycle_manager'
  'ros2 bag record'
  'record_video.py'
  'telemetry_recorder.py'
  'gz sim'
)
for pattern in "${patterns[@]}"; do
  docker exec amphibious-jazzy pkill -INT -f "$pattern" 2>/dev/null || true
done
sleep 1
for pattern in "${patterns[@]}"; do
  docker exec amphibious-jazzy pkill -TERM -f "$pattern" 2>/dev/null || true
done
