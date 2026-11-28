#!/usr/bin/env bash
# Offline Gazebo simulation environment for VP774A Competition BT verification
if [[ -n "${CONDA_PREFIX:-}" ]]; then
  conda deactivate 2>/dev/null || true
fi

unset ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export TURTLEBOT3_MODEL=burger

export ROVER="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export SIM_MAP="$ROVER/ros2_ws/src/turtlebot_maze_sim/maps/exploration/maze_ekf.yaml"
export COMP_BT="$ROVER/ros2_ws/config/competition/competition_smart_nav_bt.xml"

source /opt/ros/jazzy/setup.bash
if [[ -f "$ROVER/ros2_ws/install/setup.bash" ]]; then
  source "$ROVER/ros2_ws/install/setup.bash"
fi

echo "Sim Competition Env Ready | Domain=$ROS_DOMAIN_ID | RMW=$RMW_IMPLEMENTATION"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
