# TurtleBot3 hardware commissioning guide

Prepared 2026-11-18 for TurtleBot_Rover commit 693f8c0.

**Verdict: the original simulation launches are not ready to run unchanged on the physical robot.** This is a staged commissioning procedure, not a claim of hardware certification. Read [the audit](DEPLOYMENT_AUDIT.md) first. Proceed to the next stage only when the stated checks pass.

The recommended first deployment runs autonomy on the **Ubuntu 24.04 laptop**, while the **Pi keeps its existing Zenoh router, TurtleBot bringup, sensors, motors and odometry**. This matches the latest README and earlier integration records. Installing this repository on the Pi is not required for this arrangement.

Earlier records identify **LDS-01**, ROS 2 Jazzy, domain 30 and `geometry_msgs/msg/TwistStamped`. Check the live robot; newer generic hardware descriptions mentioning LDS-02/03 do not prove that its sensor changed.

## 1. Prepare the laptop

Use a new terminal dedicated to this procedure. Keep Gazebo and other robot controllers stopped.

```bash
cd "/home/agahanyu/Desktop/VP774A Design and Development Project II/TurtleBot_Rover"
export ROVER="$PWD"

# Avoid the Conda/Python conflict reproduced during this audit.
# These changes affect only this terminal.
export PATH=/usr/bin:/bin:/usr/sbin:/sbin:/usr/local/bin
unset PYTHONHOME PYTHONPATH CONDA_PREFIX CONDA_DEFAULT_ENV
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
unset ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI
source /opt/ros/jazzy/setup.bash

git submodule update --init --recursive
git submodule status
```

Expected pins:

- `m-explore-ros2`: `326cf8a0b487c34246bb8f3326afbcd69576dc60`
- `sdf2map`: `66feb61af4c0fca37becb7e2ba4dcdd5731f58f1`

They were initialized during the audit. Do not update them to arbitrary newer branches.

If sourcing ROS fails, install ROS 2 Jazzy for Ubuntu 24.04 using the [official installation procedure](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) before continuing. Do not substitute another ROS distribution.

Install the hardware workflow dependencies on the laptop:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop ros-jazzy-rmw-zenoh-cpp \
  ros-jazzy-turtlebot3-description ros-jazzy-turtlebot3-navigation2 \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-tf2-tools ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-rosbag2-storage-mcap \
  python3-colcon-common-extensions python3-rosdep python3-yaml \
  python3-empy python3-catkin-pkg python3-lark \
  avahi-utils libnss-mdns netcat-openbsd

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
cd "$ROVER/ros2_ws"
rosdep install --from-paths \
  src/turtlebot_maze_sim \
  src/m-explore-ros2/explore \
  src/m-explore-ros2/explore_lite_msgs \
  --ignore-src --rosdistro jazzy -r -y

export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --symlink-install --executor sequential \
  --packages-up-to turtlebot_maze_sim \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 \
               -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash

ros2 pkg prefix turtlebot_maze_sim
ros2 pkg prefix explore_lite
ros2 pkg prefix explore_lite_msgs
```

All three package lookups must succeed. The audit built all five workspace packages with Ubuntu Python and configured all ten Nav2 lifecycle nodes with provisional profiles. The overall existing test suite still fails lint/schema checks; those results and the limits of the runtime checks are documented in the audit. This selected build deliberately excludes the simulation map generator and multi-robot map merger, which are unnecessary for one physical TurtleBot. A whole-workspace build has additional dependencies; see the audit.

Do not install ROS dependencies into Conda or use pip to repair a ROS Python mismatch. If an earlier build cached a Conda interpreter, repeat the build with the explicit interpreter arguments and `--cmake-clean-cache`.

## 2. Check the Pi before starting anything new

Connect laptop and robot to the same network. Start with the drive wheels supported clear of the ground and keep the physical power switch reachable.

**Laptop:**

```bash
getent ahostsv4 turtlebot3.local
nc -vz -w 3 turtlebot3.local 22
nc -vz -w 3 turtlebot3.local 7447
ssh ubuntu@turtlebot3.local
```

**Pi, in the SSH terminal:**

```bash
cat /etc/os-release
uname -m
systemctl is-active zenoh-router.service turtlebot3-ros2.service
systemctl cat zenoh-router.service turtlebot3-ros2.service
journalctl -u zenoh-router.service -u turtlebot3-ros2.service -n 80 --no-pager
ls -l /dev/ttyACM* /dev/ttyUSB*
timedatectl status
```

Expected: Ubuntu 24.04, `aarch64`, both services active, successful OpenCR/LiDAR startup, and synchronized time. Read the service environment and any referenced startup script to confirm Jazzy, `ROS_DOMAIN_ID=30`, `rmw_zenoh_cpp`, and the actual `LDS_MODEL`.

**Do not launch a second `turtlebot3_bringup` if the service is already running.** If a service is missing or failing, fix that specific bringup problem before autonomy. The repository contains no authoritative systemd units or complete Pi provisioning procedure; do not blindly replace a working service or reflash OpenCR.

A spinning LiDAR and a reachable TCP port alone are not sufficient checks. The following stages verify messages, transforms and actuation.

## 3. Connect ROS on the laptop

In the laptop terminal from step 1:

```bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_SESSION_CONFIG_URI="$ROVER/ros2_ws/config/zenoh/client.json5"
unset ZENOH_ROUTER_CONFIG_URI ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 daemon stop
ros2 topic list --no-daemon
ros2 node list --no-daemon
timedatectl status
```

Keep this environment in **every** hardware terminal. For repeatability, create a shell-only helper:

```bash
cat > "$ROVER/ros2_ws/hardware_env.bash" <<'EOF'
export PATH=/usr/bin:/bin:/usr/sbin:/sbin:/usr/local/bin
unset PYTHONHOME PYTHONPATH CONDA_PREFIX CONDA_DEFAULT_ENV
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
export ROVER="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$ROVER/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_SESSION_CONFIG_URI="$ROVER/ros2_ws/config/zenoh/client.json5"
unset ZENOH_ROUTER_CONFIG_URI ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export REAL="$ROVER/ros2_ws/config/real_robot"
EOF
```

**Every new laptop terminal used below starts with:**

```bash
source "/home/agahanyu/Desktop/VP774A Design and Development Project II/TurtleBot_Rover/ros2_ws/hardware_env.bash"
```

If your repository is elsewhere, substitute its actual path. This helper selects real-robot communication: use separate shells for simulation.

## 4. Verify sensors, command types and TF

**Laptop, hardware environment loaded:**

```bash
ros2 topic info /scan --verbose
ros2 topic info /imu --verbose
ros2 topic info /odom --verbose
ros2 topic info /cmd_vel --verbose
ros2 topic echo /scan --once --qos-reliability best_effort
ros2 topic echo /odom --once --qos-reliability best_effort
ros2 topic echo /imu --once --qos-reliability best_effort
ros2 topic echo /battery_state --once --qos-reliability best_effort
```

Record the motor node's **subscriber** type on `/cmd_vel`. Historically it was `geometry_msgs/msg/TwistStamped`; if it is `Twist`, use that consistently in later steps. Multiple types on one command topic are a failure, not a valid bridge.

Check rates one at a time; each command exits after about ten seconds:

```bash
timeout --signal=INT 10s ros2 topic hz /scan
timeout --signal=INT 10s ros2 topic hz /odom
timeout --signal=INT 10s ros2 topic hz /imu
timeout --signal=INT 5s ros2 run tf2_ros tf2_echo odom base_footprint
timeout --signal=INT 5s ros2 run tf2_ros tf2_echo base_footprint base_scan
```

Exit status 124 from `timeout` is expected. Old physical records showed approximately 5 Hz scans and 20 Hz odometry/IMU; these are historical baselines, not guaranteed current measurements. Check scan timestamps, nonempty finite ranges, `range_min`/`range_max`, and its actual frame ID. If it is not `base_scan`, use the reported frame in the TF check.

Capture the current TF tree:

```bash
mkdir -p "$ROVER/ros2_ws/logs/hardware-preflight"
cd "$ROVER/ros2_ws/logs/hardware-preflight"
ros2 run tf2_tools view_frames
```

Expected transform ownership:

| Transform | Owner |
|---|---|
| `odom → base_footprint` | Existing Pi bringup |
| `base_footprint → base_link → sensors/wheels` | Pi robot state publisher |
| `map → odom` during mapping | SLAM Toolbox only |
| `map → odom` during localization | AMCL only |

There can legitimately be several publishers on `/tf`; the requirement is **one owner per transform edge**. Inspect publishing nodes and the tree, not just the total publisher count.

Do not run the simulation EKF, odometry covariance injector, simulation robot-state publisher, Gazebo bridges, benchmark route, or legacy TCP scan receiver on the robot network.

**Pass before continuing:** stable sensors; consistent clocks; complete TF chain; exactly one physical `/odom` source; known command type; no competing motion controllers.

## 5. Generate separate provisional hardware profiles

Measure the horizontal distance from `base_footprint` to the furthest part of the assembled robot, including attachments. Use that enclosing radius; do not copy the simulation value 0.11 m without measuring.

**Laptop:**

```bash
read -r -p "Measured enclosing robot radius in metres: " ROBOT_RADIUS
read -r -p "Motor command type, TwistStamped or Twist: " CMD_TYPE

/usr/bin/python3 "$ROVER/docs/prepare_real_robot.py" \
  --robot-radius "$ROBOT_RADIUS" \
  --cmd-type "$CMD_TYPE" \
  --output "$ROVER/ros2_ws/config/real_robot"

export REAL="$ROVER/ros2_ws/config/real_robot"
```

The helper refuses to overwrite an existing directory. Use a new output directory and update `REAL` in the shell helper when preparing another trial.

It creates three YAML profiles from the reviewed project configs:

- Real time throughout; matching velocity message type.
- Navigation limits of 0.05 m/s and 0.3 rad/s for initial tests.
- Measured robot radius, 0.02 m costmap padding, larger inflation.
- Stop circle at measured radius + 0.12 m; slowdown circle at radius + 0.22 m; approach protection enabled.
- Manual AMCL initial pose and an explicit externally supplied map.

**These distances are provisional test margins.** They must exceed measured sensing/network/actuation delay plus braking distance and localization uncertainty. A conservative circle can make a narrow maze impassable; do not reduce it simply to make the planner move. Measure the footprint and stopping behavior first.

Compare the live scan limits with the profiles' 0.12 m minimum, 2.8 m SLAM maximum, 3.0 m obstacle range and 3.5 m raytrace range. Adjust the hardware copies to the sensor's measured usable range. The 2D LiDAR cannot protect against obstacles outside its scan plane, drop-offs or an overhead closing gate.

## 6. Prove manual control and command-loss stopping

Keep wheels elevated for the first test. No Nav2, exploration or benchmark node should be running. A person remains next to the robot's physical stop/power switch.

For a **TwistStamped** motor subscriber:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_footprint \
  -p speed:=0.03 -p turn:=0.2
```

For a **Twist** motor subscriber, omit frame_id:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=false -p speed:=0.03 -p turn:=0.2
```

Use `i` briefly to drive forward, `j`/`l` to turn, and explicitly press `k` to stop. Check direction and stopped wheels. The installed teleop_twist_keyboard 2.4.1 declares speed, turn, stamped and frame_id, but **does not implement repeat_rate or key_timeout parameters**. Releasing a key is not a software stop guarantee. Its Twist mode also rejects a nonempty frame_id, which is why the two commands differ. Do not increase speeds with q/w/e during initial tests.

With the robot supported, verify both:

1. Stopping or killing the command publisher causes the **Pi/OpenCR** to stop within a measured, acceptable timeout.
2. Losing the laptop's Wi-Fi connection also causes the robot to stop without needing a new packet from the laptop.

Do not infer either from a successful zero-command test. A laptop-side collision monitor or smoother cannot stop the robot after the network link has failed. If motors continue, stop physically and repair/implement the onboard watchdog before any floor autonomy.

After those pass, repeat low-speed manual forward/turn/stop tests on an open, level floor. Measure stopping distance. Manual teleop in this stage publishes directly to the base and bypasses Nav2 collision monitoring.

## 7. Make a real map with manual driving

**Terminal A — SLAM:**

```bash
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=false \
  slam_params_file:="$REAL/slam.yaml"
```

Use the upstream launch above. The project's `mapping_slam_toolbox.launch.py` hard-codes simulation time.

**Terminal B — RViz:**

```bash
rviz2 -d "$ROVER/ros2_ws/src/turtlebot_maze_sim/rviz/turtlebot_explore.rviz" \
  --ros-args -p use_sim_time:=false
```

Set Fixed Frame to `map`, LaserScan to `/scan`, and Map to `/map` with Transient Local durability. Hide ground-truth/Cartographer displays: those topics do not exist on the hardware.

**Terminal C — teleop:** use step 6. Drive slowly around a small space, include turns and return to a recognizable location.

**Terminal D — checks and saving:**

```bash
ros2 param get /slam_toolbox use_sim_time
timeout --signal=INT 5s ros2 run tf2_ros tf2_echo map base_footprint
mkdir -p "$ROVER/ros2_ws/maps/real"
export MAP_PREFIX="$ROVER/ros2_ws/maps/real/maze_$(date +%Y%m%d_%H%M%S)"
ros2 run nav2_map_server map_saver_cli \
  -f "$MAP_PREFIX" --ros-args -p use_sim_time:=false
ls -l "$MAP_PREFIX.yaml" "$MAP_PREFIX.pgm"
```

Expected: `use_sim_time=false`, stable TF, walls aligned with scans, no repeated/doubled walls, and both map files saved. Check at least one known physical distance against map scale.

Record the exact YAML path for step 8. Do not use the repository's Gazebo ground-truth or exploration map as the physical map merely because its name is similar.

Stop teleop, confirm stationary wheels, then stop SLAM with Ctrl+C. AMCL and SLAM must not both publish `map → odom`.

## 8. Localize in that saved map

In every relevant hardware terminal:

```bash
export MAP="$ROVER/ros2_ws/maps/real/REPLACE_WITH_YOUR_SAVED_MAP.yaml"
test -f "$MAP"
```

Replace the filename; proceed only if the file exists.

**Terminal A — localization:**

```bash
ros2 launch nav2_bringup localization_launch.py \
  map:="$MAP" params_file:="$REAL/nav2.yaml" \
  use_sim_time:=false autostart:=true use_composition:=False
```

This uses upstream lifecycle handling rather than the project localization launch that hard-codes `bond_timeout=0`.

**Terminal B — RViz:** use step 7. Use **2D Pose Estimate** at the robot's actual position and heading in the saved map.

**Terminal C — checks:**

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 param get /amcl use_sim_time
timeout --signal=INT 5s ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic echo /amcl_pose --once
```

Both lifecycle nodes must be active. Align LiDAR walls with map walls and check the orientation. If needed, use a short controlled manual rotation, then stop and close teleop. Do not send navigation goals until the pose is credible.

## 9. Start navigation, inspect the command chain, then send one goal

**Terminal D — navigation:**

```bash
ros2 launch nav2_bringup navigation_launch.py \
  params_file:="$REAL/nav2.yaml" \
  use_sim_time:=false autostart:=true use_composition:=False
```

Use the capitalized value `use_composition:=False` exactly as shown: lowercase `false` failed in the installed Jazzy launch expression during this audit.

Before sending any goal:

```bash
ros2 lifecycle nodes
for node in controller_server planner_server behavior_server bt_navigator velocity_smoother collision_monitor; do
  ros2 lifecycle get "/$node"
  ros2 param get "/$node" use_sim_time
done

ros2 node info /velocity_smoother
ros2 node info /collision_monitor
ros2 topic info /cmd_vel_nav --verbose
ros2 topic info /cmd_vel_smoothed --verbose
ros2 topic info /cmd_vel --verbose
ros2 param get /collision_monitor cmd_vel_in_topic
ros2 param get /collision_monitor cmd_vel_out_topic
ros2 param get /collision_monitor PolygonStop.radius
ros2 param get /collision_monitor FootprintApproach.enabled
ros2 param get /controller_server FollowPath.max_vel_x
ros2 param get /velocity_smoother max_velocity
ros2 action list -t
```

Expected final command path:

```text
Nav2 controller / behaviors
    → /cmd_vel_nav
    → velocity_smoother
    → /cmd_vel_smoothed
    → collision_monitor
    → /cmd_vel
    → TurtleBot motor subscriber
```

All velocity endpoints must use the same message type. Nav2 launch wiring varies across package versions: if the installed smoother directly publishes to `/cmd_vel`, do not proceed until its remapping is corrected. The collision monitor must be active and must not be bypassed. Stop any teleop, benchmark or other publisher competing on `/cmd_vel`. Inspect any additional lifecycle nodes launched by your installed Nav2 version; startup/configuration failures are a stop condition.

First test collision handling with the robot supported: issue a small goal and place a LiDAR-visible test obstacle in the stop zone, without touching the robot or sensor. Confirm output velocity becomes zero. Remove it and check expected behavior. Test scan-loss stopping in this supported setup as well; `source_timeout` is 0.5 s in the provisional profile. Restore the sensor before further testing.

Then, on an open floor, use RViz **Nav2 Goal** for a nearby reachable pose, approximately 0.3 m ahead in the real map. Do not use hard-coded simulation coordinates.

Pass progressively: straight goal → turn → corner → several turns → stationary obstacle → blocked corridor and alternative route. Log contacts, goal success, endpoint error, stopping distance and localization stability. Keep physical moving gates disabled.

## 10. Autonomous exploration, only after navigation passes

Exploration automatically sends movement goals when started.

First stop navigation and AMCL, leaving Pi bringup running. Start SLAM using step 7 and navigation using step 9, both with the hardware profiles. Do not start Map Server/AMCL for this mapping session.

After `/map`, `map → odom` and the Nav2 action server are available:

```bash
ros2 run explore_lite explore --ros-args \
  -r __node:=explore \
  --params-file "$REAL/explore.yaml"
```

The node rename is required because the project YAML is keyed by `explore`, while the upstream executable defaults to `explore_node`.

Pause exploration:

```bash
ros2 topic pub --once /explore/resume std_msgs/msg/Bool "{data: false}"
```

Resume only when ready:

```bash
ros2 topic pub --once /explore/resume std_msgs/msg/Bool "{data: true}"
```

Pause and verify the robot is stopped before saving the map with step 7. "Exploration complete" does not prove full coverage: the upstream code also reports completion when all remaining frontiers are blacklisted. Inspect the map for reachable unexplored areas.

## 11. Stop, record and shut down

For a normal stop: pause exploration if running; cancel navigation through RViz; stop the exploration process and navigation launch; verify no nonzero command source remains. A software zero does not override a competing publisher reliably.

After command producers have stopped, a supplemental **TwistStamped** zero is:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: auto, twist: {linear: {x: 0.0}, angular: {z: 0.0}}}"
```

For a **Twist** base:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}"
```

In an emergency, use the physical stop/power control. These network commands are not an emergency-stop guarantee.

For a trial recording, start this in a separate prepared terminal before the trial, then Ctrl+C afterwards:

```bash
mkdir -p "$ROVER/ros2_ws/logs/hardware"
ros2 bag record -s mcap \
  -o "$ROVER/ros2_ws/logs/hardware/trial_$(date +%Y%m%d_%H%M%S)" \
  /scan /imu /odom /tf /tf_static /battery_state \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel \
  /map /amcl_pose /plan /collision_monitor_state
```

Save the exact profiles, measured radius, map, package versions, repository/submodule hashes, battery condition and test results with each trial.

Stop laptop launches. Then, when ready to power off the Pi:

```bash
ssh ubuntu@turtlebot3.local
sudo shutdown -h now
```

Wait for the Pi to halt before removing power.

## 12. How the colleague's Docker instructions translate to native Linux

Docker is not required for this deployment. Do not run the Docker startup script during the native procedure.

| Colleague's instruction | Native equivalent used above |
|---|---|
| `bash scripts/start.sh` | Discover the Pi, check TCP 7447, export Zenoh settings in steps 2–3. |
| `docker compose exec ros2 bash` | Open a normal laptop terminal and source `hardware_env.bash`. |
| `/ros2_ws` | `$ROVER/ros2_ws`. |
| Dependencies installed by Dockerfile | Native apt and rosdep commands in step 1. |
| Container workspace build | Native colcon build in step 1. |
| WSLg mounts and DISPLAY variables | Your existing Ubuntu desktop session. |
| Container `/config/zenoh/client.json5` | `$ROVER/ros2_ws/config/zenoh/client.json5`. |
| Compose domain/model settings | Explicit domain 30 and Burger exports in the shell helper. |

The Pi's Zenoh router and middleware are still needed. Removing Docker does not mean reverting the robot to DDS or replacing its working services.

The colleague's [real implementation plan](../../real_implementation.md) is a useful experiment plan, but it omits executable hardware launch adaptations. This guide supplies those adaptations and postpones the EKF until the physical odometry baseline is understood.

## 13. Optional: evaluate the colleague's EKF proposal without changing robot control

First collect the plan's stationary two-minute, measured straight-line, rotation and rectangular-route baselines. Compare odometry with independent physical distance/angle measurements. Inspect the actual wheel and IMU covariances before attempting fusion; do not run the simulation covariance injector.

Only for a separate comparison experiment, run a shadow EKF:

```bash
ros2 run robot_localization ekf_node --ros-args \
  -r __node:=ekf_filter_node \
  --params-file "$ROVER/ros2_ws/src/turtlebot_maze_sim/config/localization/ekf.yaml" \
  -p use_sim_time:=false -p publish_tf:=false -p odom0:=/odom \
  -r odometry/filtered:=/odometry/filtered_shadow
```

Verify the overrides and compare the output:

```bash
ros2 param get /ekf_filter_node use_sim_time
ros2 param get /ekf_filter_node publish_tf
ros2 topic info /odom --verbose
ros2 topic echo /odometry/filtered_shadow --once
```

Both parameters must be false, and the Pi must remain the only /odom publisher and odometry TF authority. The shadow output is not used by the active navigation pipeline. It may require different measurement selection/noise settings for the real sensor. Lower apparent noise alone does not prove better localization. Moving the filtered estimate into control requires a separate, explicit TF/topic migration and repeated physical validation.

## 14. Later: onboard autonomy or physical gates

Moving autonomy onto the Pi is a separate deployment phase: establish CPU/RAM/thermal headroom, build for its architecture, reproduce the tested hardware profiles, and add supervised startup only after interactive tests pass. Do not copy an amd64 build/install directory to ARM64. The supplied Docker image includes Gazebo, RViz and MoveIt and is not a minimal Pi runtime.

The simulation gate controller sends Gazebo pose commands and has no physical gate interface, occupancy interlock or gate-aware wait-versus-detour policy. Physical gate operation remains out of scope for a ready-to-run deployment of this checkout.
