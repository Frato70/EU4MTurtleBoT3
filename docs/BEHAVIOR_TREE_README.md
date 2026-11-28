# Behavior Tree Autonomy & Navigation Guide (VP774A)

Covers the 17-node reactive Behavior Tree, C++ Nav2 plugins, Zenoh/SLAM tuning, and one-command launcher for the TurtleBot3 Burger in the 45 cm maze.

## 1. Distributed Architecture (Edge vs. Remote PC)
- **OpenCR 1.0:** Real-time motor PID, encoders, IMU, `/battery_state`.
- **Raspberry Pi 3B+ (Onboard `systemd`):** `zenoh-router`, `turtlebot3-ros2`, `lidar-power`, `cmd-vel-watchdog` (0.70 s stop). Uses 368-394 MB / 899 MB RAM (0 MB swap).
- **Remote PC (ROS 2 Jazzy):** `slam_toolbox` / `amcl`, Nav2, `turtlebot_bt_plugins`, RViz2, Groot 2, SpaceTry over Zenoh Domain 30 (`tcp/turtlebot3.local:7447`, 16-27 ms RTT).

## 2. Behavior Tree (`ros2_ws/config/competition/competition_smart_nav_bt.xml`)
Backed by `libturtlebot_bt_plugins_nodes.so` (`ros2_ws/src/turtlebot_bt_plugins/`):
1. **Primary (`NavigateWithReplanning`):** 1 Hz Dijkstra `ComputePathToPose` -> DWB `FollowPath`.
2. **Tier 1 (`DynamicDoorWaitAndPass`):** `IsCorridorBlockedAhead` (+/-0.115 m, `0.40 m`) -> `WaitForDynamicDoor` (`12.0 s` hold, `0.50 s` settle guard, local `0.85 m` costmap flush, `/spacetry/bt_events` telemetry).
3. **Tier 2 (`ClearAndBackUpEscape`):** Local/global `0.85 m` clear + `0.12 m` `BackUp` (`0.06 m/s`).
4. **Tier 3 & 4:** `Wait` (`1.5 s`) and 90 deg `Spin` (`1.57 rad`).

## 3. Hardware Fixes Implemented
- **Zenoh Timeouts:** `default_server_timeout` and BT `server_timeout` set to `2000 ms`.
- **Wireless TF Drops:** `transform_tolerance` / `transform_timeout` set to `0.8 s`.
- **45 cm Corridors:** `inflation_radius: 0.16`, `cost_scaling_factor: 10.0`, `robot_radius: 0.105`.
- **SLAM Map Twisting:** Phase A slow profile (`0.08 m/s`, `0.35 rad/s` ~= 4.3 deg/scan at 4.7 Hz) + `do_loop_closing: false`.
- **`explore_lite` Loop Fix:** Blacklists frontiers within `0.18 m` (`ros2_ws/patches/explore_min_goal_dist.patch`).

## 4. Teammate Setup (One-Time per Laptop)
```bash
git clone --recurse-submodules https://github.com/Frato70/EU4MTurtleBoT3.git TurtleBot_Rover
cd TurtleBot_Rover
git -C ros2_ws/src/m-explore-ros2 apply ../../patches/explore_min_goal_dist.patch || true
source /opt/ros/jazzy/setup.bash && cd ros2_ws
colcon build --packages-select turtlebot_bt_plugins explore_lite --symlink-install
source install/setup.bash && /usr/bin/python3 scripts/bind_local_paths.py
```

## 5. One-Command Physical Robot Launch (Battery >= 11.3 V)
- **Phase A (Run 1 Mapping):** `./ros2_ws/scripts/start_robot.sh slam`
  Save map before closing: `./ros2_ws/scripts/save_competition_map.sh real event_map`
- **Phase B (Runs 2 & 3 AMCL + BT):** `./ros2_ws/scripts/start_robot.sh amcl ros2_ws/maps/real/maze_map_final2.yaml`
  Align pose via **2D Pose Estimate**, connect **Groot 2** (`localhost:1667`), and log runs via `/usr/bin/python3 ros2_ws/scripts/spacetry_mission_evaluator.py real_trial_1`.
