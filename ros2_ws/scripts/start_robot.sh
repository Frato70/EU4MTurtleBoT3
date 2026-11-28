#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROVER="$(cd "${SCRIPT_DIR}/../.." && pwd)"

MODE="${1:-amcl}"  # "slam" (Phase A) or "amcl" (Phase B, default)
MAP_ARG="${2:-${ROVER}/ros2_ws/maps/real/maze_map_final2.yaml}"

unset FASTDDS_BUILTIN_TRANSPORTS
if [[ -n "${CONDA_PREFIX:-}" ]]; then
  conda deactivate 2>/dev/null || true
fi

source "${ROVER}/ros2_ws/hardware_env.bash"
source "${ROVER}/ros2_ws/install/setup.bash"

echo "=== 1. Binding local BT XML & map paths for this workstation ==="
/usr/bin/python3 "${ROVER}/ros2_ws/scripts/bind_local_paths.py" "${MAP_ARG}"

echo "=== 2. Checking TurtleBot3 Zenoh Router (:7447) ==="
nc -vz -w 3 turtlebot3.local 7447

echo "=== 3. Checking 3S LiPo Battery Voltage (must be >= 11.3 V) ==="
VOLT="$(timeout 8s ros2 topic echo /battery_state sensor_msgs/msg/BatteryState --once 2>/dev/null | awk '/voltage:/ {print $2; exit}' || true)"
if [[ -n "$VOLT" ]]; then
  echo "Battery voltage: ${VOLT} V"
  if /usr/bin/python3 -c "import sys; sys.exit(0 if float('$VOLT') >= 11.3 else 1)"; then
    echo "Battery gate: PASS"
  else
    echo "ERROR: Battery ${VOLT} V is below 11.3 V safe threshold. Charge before driving!"
    exit 1
  fi
else
  echo "WARNING: Could not read /battery_state within 8 s; check voltage manually."
fi

LAUNCH_PID=""
RVIZ_PID=""
cleanup() {
  echo ""
  echo "Stopping RViz2 and Nav2/SLAM stack..."
  [[ -n "$RVIZ_PID" ]] && kill "$RVIZ_PID" 2>/dev/null || true
  [[ -n "$LAUNCH_PID" ]] && kill -INT "$LAUNCH_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

echo "=== 4. Launching Default Stack (mode=${MODE}) ==="
ros2 launch "${ROVER}/ros2_ws/launch/competition_default.launch.py" \
  mode:="${MODE}" \
  map:="${MAP_ARG}" &
LAUNCH_PID=$!

echo "=== 5. Waiting for /bt_navigator to reach active [3] before opening RViz2 ==="
for _ in $(seq 1 30); do
  if ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "active \[3\]"; then
    echo "Nav2 & Behavior Tree ACTIVE! Opening RViz2..."
    break
  fi
  sleep 2
done

rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz &
RVIZ_PID=$!

echo "=== Ready! Launch Groot 2 on localhost:1667 for live BT monitoring ==="
wait "$LAUNCH_PID"
