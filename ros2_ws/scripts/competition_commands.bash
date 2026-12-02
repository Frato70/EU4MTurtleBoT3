#!/usr/bin/env bash
export ROVER="/home/agahanyu/Desktop/VP774A Design and Development Project II/TurtleBot_Rover"
export TB3_PI_IP="172.20.10.7"

_tb3_env() {
  unset FASTDDS_BUILTIN_TRANSPORTS
  if [[ -n "${CONDA_PREFIX:-}" ]]; then conda deactivate 2>/dev/null || true; fi
  source "$ROVER/ros2_ws/hardware_env.bash"
  source "$ROVER/ros2_ws/install/setup.bash"
}

tb3-preflight() {
  local pat="[s]tart_robot\.sh|[c]ompetition_default\.launch|[m]ap_server|[a]mcl|[s]lam_toolbox|[c]ontroller_server|[p]lanner_server|[s]moother_server|[r]oute_server|[b]ehavior_server|[b]t_navigator|[w]aypoint_follower|[v]elocity_smoother|[c]ollision_monitor|[o]pennav_docking|[l]ifecycle_manager|[r]viz2|[e]xplore|[s]pacetry_mission_evaluator|[G]root2|[g]root2"
  pkill -INT -f "$pat" 2>/dev/null || true; sleep 2; pkill -9 -f "$pat" 2>/dev/null || true
  ros2 daemon stop 2>/dev/null || true; pkill -9 -f "[_]ros2_daemon" 2>/dev/null || true
  rm -f /tmp/tb3_launch.log /tmp/rviz2.log /dev/shm/zenoh* 2>/dev/null || true
  ssh -t "ubuntu@${TB3_PI_IP}" 'sudo timedatectl set-ntp true && sudo systemctl restart systemd-timesyncd && sleep 2 && timedatectl | grep -E "Universal time|synchronized"'
  date -u '+Laptop UTC: %Y-%m-%d %H:%M:%S UTC'
  nc -vz -w 3 "$TB3_PI_IP" 7447
}

tb3-set-yaml-pose() {
  /usr/bin/python3 - "$1" "$2" "$3" "$ROVER/ros2_ws/config/competition/nav2_competition.yaml" <<'PY'
import sys, yaml
from pathlib import Path
x, y, yaw, p = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), Path(sys.argv[4])
d = yaml.safe_load(p.read_text())
d["amcl"]["ros__parameters"]["set_initial_pose"] = True
d["amcl"]["ros__parameters"]["initial_pose"] = {"x": x, "y": y, "z": 0.0, "yaw": yaw}
p.write_text(yaml.dump(d, sort_keys=False, width=1000))
print(f"YAML initial_pose -> x={x}, y={y}, yaw={yaw}")
PY
}

# --- TRACK 1: Official Competition Day (Fresh Map) ---
tb3-run1() { "$ROVER/ros2_ws/scripts/start_robot.sh" slam; }

tb3-explore() {
  _tb3_env
  ros2 run explore_lite explore --ros-args -r __node:=explore --params-file "$ROVER/ros2_ws/config/competition/explore_real.yaml"
}

tb3-save-map() {
  _tb3_env
  "$ROVER/ros2_ws/scripts/save_competition_map.sh" real "${1:-event_dec3}"
}

tb3-run2-fresh() {
  local name="${1:-event_dec3}"
  tb3-set-yaml-pose 0.0 0.0 0.0
  "$ROVER/ros2_ws/scripts/start_robot.sh" amcl "$ROVER/ros2_ws/maps/real/${name}.yaml"
}

tb3-finish() {
  _tb3_env
  if [[ -x "$ROVER/ros2_ws/scripts/send_maze_finish.sh" ]]; then
    "$ROVER/ros2_ws/scripts/send_maze_finish.sh"
  else
    tb3-goal 1.80 0.00 0.00
  fi
}

# --- TRACK 2: Saved / Colleague Map (e.g. maze_map_final2.yaml) ---
tb3-run-colleague() {
  local map_file="${1:-$ROVER/ros2_ws/maps/real/maze_map_final2.yaml}"
  tb3-set-yaml-pose "${2:-0.806}" "${3:-3.821}" "${4:-0.060}"
  "$ROVER/ros2_ws/scripts/start_robot.sh" amcl "$map_file"
}

# --- SHARED HELPERS (Work in Both Tracks) ---
tb3-spacetry() {
  _tb3_env
  /usr/bin/python3 "$ROVER/ros2_ws/scripts/spacetry_mission_evaluator.py" "${1:-trial}"
}

tb3-pose() {
  _tb3_env
  /usr/bin/python3 - "${1:-0.0}" "${2:-0.0}" "${3:-0.0}" <<'PY'
import math, sys, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
x, y, yaw = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
rclpy.init(); n = Node("tb3_pose_pub")
pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
m = PoseWithCovarianceStamped(); m.header.frame_id = "map"
m.pose.pose.position.x, m.pose.pose.position.y = x, y
m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
m.pose.covariance[0], m.pose.covariance[7], m.pose.covariance[35] = 0.25, 0.25, 0.0685
for _ in range(6):
    m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); time.sleep(0.1)
n.destroy_node(); rclpy.try_shutdown()
print(f"Published /initialpose -> ({x}, {y}, {yaw})")
PY
}

tb3-run3-prep() {
  _tb3_env
  ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap "{}"
  ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap "{}"
  tb3-pose "${1:-0.0}" "${2:-0.0}" "${3:-0.0}"
}

tb3-pi-reset() {
  ssh -t "ubuntu@${TB3_PI_IP}" 'sudo systemctl restart zenoh-router.service && sleep 2 && sudo systemctl restart turtlebot3-ros2.service cmd-vel-watchdog.service && sleep 4 && free -m'
}

tb3-rviz() {
  _tb3_env
  pkill -9 -f "[r]viz2" 2>/dev/null || true
  setsid rviz2 -d "$ROVER/ros2_ws/config/competition/tb3_competition.rviz" >/tmp/rviz2.log 2>&1 </dev/null &
  echo "Reopened tb3_competition.rviz (Nav2/AMCL unaffected)"
}
