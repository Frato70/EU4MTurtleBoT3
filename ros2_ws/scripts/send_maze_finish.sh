#!/usr/bin/env bash
set -euo pipefail
X="${1:-1.80}"
Y="${2:-0.00}"
echo "Dispatching Nav2 goal (x=${X}, y=${Y}) on /goal_pose..."
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: ${X}, y: ${Y}, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
