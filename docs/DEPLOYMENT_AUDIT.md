# TurtleBot deployment audit — 18 November 2026

**Decision: the code builds, but the latest project is not ready for unchanged autonomous deployment on the physical TurtleBot.** Native Ubuntu 24.04 + ROS 2 Jazzy is supported by the architecture; Docker is optional and is not used in the main [deployment guide](DEPLOYMENT_GUIDE.md).

Reviewed project: `TurtleBot_Rover`, commit `693f8c0` (2026-11-16). The original tracked application files were left unchanged. Missing pinned submodules were initialized. This audit adds documentation and a helper that prepares separate, provisional hardware profiles only when supplied a measured robot radius and verified command type.

## 1. What was verified

| Check | Result and limit |
|---|---|
| Native ROS build | **PASS: all 5 packages**: explore_lite_msgs, explore_lite, multirobot_map_merge, sdf2map, turtlebot_maze_sim. Built in isolated temporary directories against host Jazzy. |
| Initial build environment | **Failed, then resolved for the audit.** CMake selected Conda Python and rosidl_adapter could not import `em`. Clean shell paths and explicit Ubuntu Python made the build succeed. |
| Existing functional C++ tests | **36/36 passed**: 1 exploration, 12 map-merging, 23 sdf2map cases. These are not physical navigation tests. |
| Full colcon test result | **NOT GREEN: 738 reported tests, 609 failures, 20 skipped, 0 errors.** Colcon counts CTest wrappers as well as underlying results. The underlying xUnit reports contain 599 failed lint/schema checks; all 36 GTest cases passed. |
| First-party style tests | 51 flake8 findings and 5 pep257/docstring findings in turtlebot_maze_sim. CMake lint and package XML lint passed. |
| Dependency style/schema tests | explore_lite: 31 underlying failures; multirobot_map_merge: 512. Includes formatting and package.xml schema failures, not failing functional GTests. |
| Static first-party/earlier-stage checks | 17 Python files parsed; 8 shell scripts passed `bash -n`; 23 YAML/config files parsed; 15 XML/SDF/config files parsed, including Gazebo GUI fragments. Counts exclude third-party submodules and audit additions. JSON5 was structurally parsed using its YAML-compatible form, not validated by a running Zenoh router. |
| Native Nav2 lifecycle parameter/plugin configuration | **PASS: 10/10 nodes configured**, including controller, smoother, planner, route, behaviors, BT navigator, waypoint follower, velocity smoother, collision monitor and docking. No nodes activated; no robot connected. |
| Launch descriptions | All 7 project launch files passed `ros2 launch … --show-args`. This checks launch construction, not sensor-dependent operation. |
| Native Nav2 startup | All 11 launch processes started with the provisional profile and autostart disabled, isolated on localhost/domain 142. Stopped intentionally after 15 seconds. SIGINT-related exit -2 messages occurred during shutdown; no startup error preceded the deliberate interruption. A separate isolated check then successfully configured all 10 Nav2 lifecycle nodes with the provisional profile, without activating them. Activation and navigation remain unverified. |
| Nav2 launch boolean compatibility | Lowercase `use_composition:=false` failed with `name 'false' is not defined` on the installed version. The guide uses **`use_composition:=False`**, which started successfully. |
| Native teleoperation parameters | Inspected installed teleop_twist_keyboard 2.4.1: speed/turn/stamped/frame_id supported; repeat_rate/key_timeout absent; nonempty frame_id rejected for Twist. Guide commands account for these details. |
| Hardware-profile helper | Verified both Twist/TwistStamped branches, real-time settings, speed limits, radius-based zones, AMCL initialization, invalid-number rejection and refusal to overwrite an existing directory. Editor reported no errors. |
| Map assets | Both latest YAML files reference existing PGM images. Headers/data sizes are coherent: ground truth 86×115 at 0.03 m; exploration 78×107 at 0.03 m. Their origins differ. This does not establish physical-map accuracy. |
| Mesh assets | Main and latest maze STL binary lengths match 14,820 triangles each. This is structural verification, not validation of real maze scale or construction. |
| Docker Compose | Configuration parses. WSL-specific GUI variables are unset on native Linux. Both configured Docker Desktop and system daemons were unavailable; no image build was claimed. |
| Robot hardware | **NOT TESTED in this audit.** No SSH login to the robot, no physical topic subscription, no motor commands, no watchdog or stopping-distance measurement. |

Installed host package versions used for checks:

- nav2_bringup: `1.3.13-1noble.20260907.023821`
- slam_toolbox: `2.8.5-1noble.20260905.070219`
- rmw_zenoh_cpp: `0.2.11-1noble.20260915.171026`

The test failures mean this is not a clean test-suite release, even though compilation and the available functional tests pass. Reformatting third-party repositories was not part of this deployment analysis.

## 2. Blocking findings and practical resolutions

### A. Hardware nodes would wait for simulation time

Evidence: [SLAM launch](../ros2_ws/src/turtlebot_maze_sim/launch/mapping_slam_toolbox.launch.py), [Cartographer launch](../ros2_ws/src/turtlebot_maze_sim/launch/mapping.launch.py), [EKF config](../ros2_ws/src/turtlebot_maze_sim/config/localization/ekf.yaml), [exploration config](../ros2_ws/src/turtlebot_maze_sim/config/exploration/explore.yaml), and both Nav2 YAMLs.

Several settings are literal `true`, not launch arguments. Adding `use_sim_time:=false` to a launch that never uses that argument does not fix its nodes.

**Resolution:** separate real-time profiles, upstream SLAM/Nav2 launches with explicit real time, and direct Explore Lite invocation with the correct node name. No Gazebo clock or bridge on the hardware network.

### B. Simulation EKF is incompatible with default physical odometry ownership

Evidence: [ekf.launch.py](../ros2_ws/src/turtlebot_maze_sim/launch/ekf.launch.py) remaps filtered output to `/odom`; [ekf.yaml](../ros2_ws/src/turtlebot_maze_sim/config/localization/ekf.yaml) publishes TF and expects `/odom_cov`; [odom_covariance.py](../ros2_ws/src/turtlebot_maze_sim/scripts/odom_covariance.py) expects `/odom_raw` and overwrites twist covariance with fixed simulation values.

The [November 5 TF snapshots](../../frames_2026-11-05_17.01.38.gv) already show `odom → base_footprint`. Earlier physical notes report the Pi supplying `/odom`. Reusing the simulation pipeline can either leave the EKF without input or introduce a second odometry/TF authority. Remapping topic names alone does not remove the TF conflict.

**Resolution:** use Pi odometry first. If evaluating an EKF later, publish a separate shadow output with `publish_tf=false`, real time and verified input/covariance assumptions. Only replace the odometry authority as a deliberate, separately tested integration.

### C. Collision geometry does not provide a credible physical stopping margin

Evidence: [dynamic Nav2 config](../ros2_ws/src/turtlebot_maze_sim/config/nav2/burger_maze_dynamic.yaml): robot radius 0.11 m plus padding; stop-circle radius 0.10 m; slowdown square extends only ±0.10 m along its axes; FootprintApproach is disabled. The mapping Nav2 config has essentially the same stop-zone issue.

A stop zone smaller than the modelled robot is not a reliable protective envelope. Four-point thresholds can also miss small objects. The dynamic profile allows 0.20 m/s and 1.2 rad/s; successful simulation at those speeds does not validate physical braking.

**Resolution:** measured footprint/enclosing radius, low-speed commissioning profiles, expanded zones and enabled approach protection, then actual stopping tests. The new generator's margins are provisional, not proven safe values. Onboard command-loss stopping is mandatory because the network can fail between laptop and robot.

### D. Message type is historically known, but the live command chain still needs checking

All project command producers/bridges use TwistStamped. Earlier [Artifacts.docx](../../Artifacts.docx) records a physical bag with TwistStamped and subsequent successful Zenoh teleoperation. This makes TwistStamped a justified starting expectation, not an arbitrary guess.

**Resolution:** inspect the motor subscriber and every stage from Nav2 through velocity smoother and collision monitor. Select the helper's matching message type. Do not add a converter unless the live interfaces actually require one. Ensure no direct publisher bypasses collision monitoring during autonomous operation.

The installed Jazzy launch was inspected and routes controller/behaviors to `cmd_vel_nav`, then smoother and collision monitor. Recheck on another machine/version.

### E. Existing maps and initial poses are simulation-specific

Evidence: [map metadata](../ros2_ws/src/turtlebot_maze_sim/maps/), [localization launch](../ros2_ws/src/turtlebot_maze_sim/launch/localization_dynamic.launch.py), and [dynamic parameters](../ros2_ws/src/turtlebot_maze_sim/config/nav2/burger_maze_dynamic.yaml).

The localization launch defaults to the ground-truth map. The YAML embeds an absolute container map path and initializes AMCL at (0,0,0). The README uses different maps/scales in experiments. Neither their filenames nor a plausible image establishes that they match the current physical environment.

**Resolution:** create and save a real map, pass its exact path, disable automatic initial pose and use RViz's measured 2D Pose Estimate. Run either SLAM or AMCL as the map-to-odom authority.

### F. Project packaging relies on undeclared/transitive runtime dependencies

[package.xml](../ros2_ws/src/turtlebot_maze_sim/package.xml) declares core Nav2/SLAM/exploration dependencies, but omits directly used dependencies including robot_localization, rclpy, launch/launch_ros, ament_index_python, message packages, tf2_ros, ros_gz_sim/bridge, turtlebot3_gazebo, cartographer_ros and sdf2map.

The Dockerfile installs many of these indirectly; the native host also already has a broad ROS installation, so its successful build does **not** prove that a clean machine can resolve everything from the manifest alone.

**Resolution:** explicit native dependencies and rosdep for the selected hardware packages in the guide. Longer term, complete the manifest and separate simulation-only dependencies from hardware bringup. A full sdf2map build additionally needs PCL and Gazebo vendor packages; the physical workflow does not need it.

### G. Local build environment and reproducibility

The initial Conda failure is reproducible and the corrected system-Python build passed. Dependency versions installed with apt are not locked; the Docker base uses a floating ROS image tag. The pinned submodules are reproducible, but the full environment is not a sealed release.

**Resolution:** use the guide's dedicated native shell and explicit Python, record installed package versions for each trial, and do not copy compiled artifacts across machine architectures.

### H. The project does not implement physical gate safety or mission optimization

[random_gates.py](../ros2_ws/src/turtlebot_maze_sim/scripts/random_gates.py) drives Gazebo's `set_pose_vector` service. It does not control a physical gate, inspect rover occupancy, or stop a closing gate. Nav2 obstacle avoidance is not a gate interlock, especially for geometry outside a 2D LiDAR plane.

The README describes waiting/replanning/time optimization as continuing development. There is no demonstrated physical wait-versus-detour policy or complete competition mission controller.

**Resolution:** validate static navigation and obstacle response first. Physical gates require separate control/sensing/interlocks and acceptance tests.

## 3. Detailed review of the colleague's real implementation plan

Source: [real_implementation.md](../../real_implementation.md), titled “Plan de pruebas y validación del sistema de autonomía en el TurtleBot3 físico”.

**Assessment:** a sound staged experimental plan, explicitly marked a proposal. It is not an executable deployment recipe or evidence that hardware autonomy already works. Its Docker commands are convenience wrappers around the same ROS graph.

| Plan section | Assessment and native adaptation |
|---|---|
| 1–3: objectives and architecture | Retain laptop autonomy + Pi low-level control. Replace “Docker + rmw_zenoh_cpp” with native Jazzy + rmw_zenoh_cpp. Zenoh remains necessary for the existing robot setup. |
| 4: connection and preflight | Replace the colleague's Windows/WSL path and start script with native hostname/TCP checks, shell exports and the repository's client.json5. Retain one bringup service and TF ownership checks. |
| 5: wheel odometry/IMU/EKF | Correctly warns against deploying the simulation EKF unchanged. Treat filtered output as a comparison signal first; explicitly disable its TF publication. A smoother trace alone is not evidence of better accuracy. |
| 6: SLAM | Retain manual mapping first. The plan says the YAML can be reused, but does not implement the required clock changes. The guide uses a real-time copy and the upstream SLAM launch. Replace every `/ros2_ws` path with the actual native workspace path. |
| 7: exploration | Validate a short Nav2 goal first. The chapter appears before AMCL/Nav2 chapters, but its prerequisites and section 14 correctly require basic navigation first. The guide makes this order explicit. |
| 8–9: AMCL and navigation | Retain real-map validation, manual initial pose, command-type checks, footprint measurements and graded route tests. Add concrete launch commands, lifecycle checks and verified velocity routing. |
| 10: gates | Retain the staged obstacle progression. Explicitly defer physical gate control, trapping prevention and wait/detour decisions because implementation and evidence are absent. |
| 11–12: recording/metrics | Retain bags and repeated trials. Add intermediate velocity topics and collision-monitor state so braking/routing can be diagnosed. Define measured pass criteria before each trial. |
| 13–15: risks and order | The recommendations agree with the audit: unique TF authority, matched Twist/TwistStamped, real sensor tuning, robot-side watchdog, separated simulation/hardware profiles. |

The plan does **not** provide systemd unit files, an onboard watchdog implementation, measured safety-zone dimensions, a native dependency/build recipe, or a corrected hardware launch set. The accompanying guide fills the software procedure gaps while leaving physical acceptance checks explicitly pending.

## 4. Latest project: file-by-file deployment disposition

Paths below are relative to the package [turtlebot_maze_sim](../ros2_ws/src/turtlebot_maze_sim/) unless stated otherwise.

| File(s) | Role and deployment disposition |
|---|---|
| Repository README.md | Useful architecture and simulation workflow; not proof of physical autonomy readiness. Explicitly says final deployment remains future work. |
| Repository .gitmodules | Two pinned dependencies; initially absent, now checked out. |
| Repository .gitignore | Ignores standard colcon outputs, logs and local .env; does not cover every possible hardware map/profile directory. Review generated files before committing. |
| Repository compose.yaml | Optional WSL/Docker setup, domain 30; not needed natively. |
| Repository docker/Dockerfile | Broad desktop/simulation image; not a minimal onboard runtime or complete explicit dependency manifest. |
| Repository docker/entrypoint.sh | Sources ROS and an existing overlay; shell syntax passes. |
| Repository scripts/start.sh | Optional Docker connector only. Mode 0644/100644 means README `./scripts/start.sh` fails without chmod or `bash`. Avahi-present-but-failing does not fall through to getent. A later plain Compose recreation can restore simulation defaults. |
| ros2_ws/config/zenoh/client.json5 | Reusable native client config; hostname must resolve and Pi port/domain/middleware must match. |
| ros2_ws/config/zenoh/router.json5 | Router template only; not evidence of actual systemd router configuration. |
| ros2_ws/config/rviz/turtlebot3.rviz | Useful sensor preflight view; fixed frame odom. |
| ros2_ws/config/rviz/turtlebot3_conf2.rviz, turtlebot3_conf3.rviz | Mapping/experimental views; fixed frame map; require a map-to-odom source. |
| package.xml | XML lint passes, runtime dependencies incomplete. |
| CMakeLists.txt | Installs launches, configs, models, worlds, RViz, maps and six executable scripts. Build passes; tests are mainly lint for this package. |
| LICENSE | Apache-2.0 text matches package.xml; repository README says BSD. Clarify licensing before redistribution. |
| launch/simulation.launch.py | Gazebo only; generates/scales geometry, spawns robot/gates/obstacle, publishes simulated sensors/TF/clock. Do not run on hardware. Ground-truth output path is hard-coded to /ros2_ws. |
| launch/mapping.launch.py | Legacy Cartographer path; hard-coded simulation time and extra visual odometry node. Not the first hardware SLAM path. |
| launch/mapping_slam_toolbox.launch.py | Current simulation SLAM wrapper; hard-coded time. Use upstream launch with hardware copy. |
| launch/ekf.launch.py | Simulation odometry owner. Exclude from initial physical workflow. |
| launch/navigation.launch.py | Supports clock argument but fixes the simulation params file and has no params_file override. Use upstream navigation launch. |
| launch/localization_dynamic.launch.py | Map and clock arguments exist; default sim map/time, autostart false, bond_timeout forcibly zero. Use upstream localization launch for hardware. |
| launch/exploration.launch.py | Loads sim-time YAML without a clock argument; direct run with real-time YAML and node name explore is used in the guide. |
| config/localization/ekf.yaml | Simulation wheel-velocity/IMU fusion. Recalibration and TF ownership required before physical use. |
| config/slam_toolbox/mapper_maze.yaml | Useful SLAM starting values; needs real-time copy and physical sensor/geometry tests. Loop closure is enabled despite a stale comment saying initially disabled. |
| config/exploration/explore.yaml | Frontier settings; clock needs adaptation. 0.10 Hz planner means a periodic 10-second cycle; goal-result callbacks can trigger earlier replanning. |
| config/nav2/burger_maze.yaml | Mapping-stage sim profile; lower speeds than dynamic profile, but same hardware safety/clock concerns. |
| config/nav2/burger_maze_dynamic.yaml | Known-map sim profile; real-time, pose, map, limits, collision geometry and docking examples require adaptation. |
| config/cartographer/turtlebot3_lds_2d.lua | Legacy mapper; pose-graph optimization disabled, IMU required. Do not run alongside SLAM Toolbox/AMCL. |
| config/bridges/gazebo_bridge.yaml | Sim sensors, /clock, /odom_raw and TwistStamped control. Odom TF bridging disabled so simulation EKF owns it. Hardware must not use it. |
| config/bridges/ground_truth_bridge.yaml | Simulation evaluation only. |
| config/bridges/gates_bridge.yaml | Legacy joint-position gate bridges; current kinematic gate controller uses Gazebo pose services instead. Not a hardware gate interface. |
| config/gazebo/gui.config | Simulation GUI/camera settings; no hardware deployment role. |
| scripts/odom_covariance.py | Fixed covariance injection for simulation, not a hardware calibration tool. |
| scripts/cartographer_odometry.py | Pose visualization; zero/unmeasured velocity and imu_link child. Do not fuse as measured wheel odometry. |
| scripts/ground_truth_odometry.py | Gazebo visualization; relabels global truth as odom without coordinate transformation. Not a physical sensor or proof of odometry accuracy. |
| scripts/benchmark_route.py | Ground-truth feedback waypoint driver, direct /cmd_vel output, no LiDAR collision checking and no independent stale-pose timer. Never run on hardware or alongside Nav2. |
| scripts/random_gates.py | Gazebo kinematic service client; no physical safety interlock. |
| scripts/camera_controller.py | Gazebo overview/follow-camera control; not Raspberry Pi camera acquisition. |
| models/maze/model.config, model.sdf, meshes/map.stl | Simulation maze definition; no motor deployment role. Check physical course dimensions independently. |
| models/gates/model.config, model.sdf | Simulation-only gate geometry. |
| models/turtlebot3_burger/model.sdf | Simulation sensors/dynamics, 0.033 m wheel radius, 0.160 m separation; not physical URDF/calibration. References external TurtleBot common meshes. |
| worlds/maze_world.sdf | Simulation world/plugins only. |
| maps/ground_truth/maze_gt.yaml, maze_gt.pgm, maze_gt.pcd | Simulation reference assets; not a measured physical deployment map. |
| maps/exploration/maze_ekf.yaml, maze_ekf.pgm | Existing simulation exploration output; do not overwrite with physical trials. |
| rviz/turtlebot3_conf2.rviz, turtlebot_explore.rviz | Reusable display layouts after hiding simulation-only topics; validate frames and QoS. |

Third-party dependencies:

- **m-explore-ros2:** includes explore_lite, explore_lite_msgs and multirobot_map_merge. Exact pins compiled; functional tests passed. Hardware needs only the first two. Exploration publishes Nav2 goals immediately at startup. It can report completion when remaining frontiers are blacklisted, so map coverage must be inspected.
- **sdf2map:** simulation SDF/mesh sampling and map export, PCL/Gazebo dependencies. Exact pin built and its 23 functional tests passed. Not needed to map the physical robot using LiDAR.
- External test data were downloaded by the map-merge build into the temporary build directory. These are test fixtures, not physical maps.

## 5. Earlier stages and non-deployment material

| Material | Interpretation |
|---|---|
| [TurtleBot_Rover_old](../../TurtleBot_Rover_old/) | Connection-stage predecessor. Keep as history, not a second ROS overlay. Its standalone scan_receiver.py republishes network data on /scan and must not run alongside the real LiDAR. Two old start scripts contain different discovery/runtime behavior. |
| [EU4MTurtleBoT3](../../EU4MTurtleBoT3/) and its VP774A DandDII copy | Hardware descriptions, photos, CAD and quick-start documents; not a deployable autonomy package. |
| [simulation](../../simulation/) | Earlier local simulation setup. Its environment selects domain 42/Fast DDS/localhost; latest hardware uses domain 30/Zenoh. Do not source it in a real-robot terminal. Timed drive/turn scripts use simulation time and TwistStamped. Old Cartographer/Nav2/BT files are historical tuning, not hardware profiles. |
| [maps](../../maps/) | Earlier 2 cm and diagnostic maps. Latest package uses 3 cm maps. Names/resolution alone cannot establish matching geometry or physical calibration. |
| [TF snapshots](../../frames_2026-11-05_17.01.57.gv) and PDFs | Historical evidence of odom/base/sensor transforms, approximately 20 Hz odom TF. Not a live duplicate-authority check. |
| [TurtleBot3_Linux_Connection_Guide.txt](../../TurtleBot3_Linux_Connection_Guide.txt) | Appropriate native Zenoh connection foundation. Does not build the project or configure real SLAM/Nav2. |
| [real_implementation.md](../../real_implementation.md) | Reviewed in detail above; staged physical experiment proposal. |
| [Artifacts.docx](../../Artifacts.docx), [Copy of Artifacts.docx](<../../Copy of Artifacts.docx>) | Historical notes/transcripts with real baseline records and proposed commands interleaved. Evidence includes LDS-01, compatible OpenCR migration, TwistStamped physical bags and Zenoh services; suggestions are not all verified results. The two files differ. |
| [pc_setup.docx](../../pc_setup.docx), [pc_setup_v1.docx](../../pc_setup_v1.docx), [pc_setup_v2.docx](../../pc_setup_v2.docx) | Setup evolution, including older ROS/OS transitions and conflicting/outdated suggestions. Do not repeat firmware flashing, network changes or old installs just because they appear in a transcript. |
| Course/project specification and spring report | Requirements/history, not executable deployment assets. The current specification requires physical experimentation and demonstration; it does not mandate Docker. |
| Quick-start updates and robot handbook | Manufacturer/course reference. Older handbook sections concern ROS 1 and cannot be copied into Jazzy unchanged. |
| Photos, screenshots, STL/STEP/CAD and archives | Inventoried as reference/geometry/evidence assets; not certified for physical construction, wiring, dimensions or deployment by this software audit. |
| simulation/logs | Historical diagnostics. 57 text/log files scanned; no matches for ERROR/Failed/Exception/No transform/not found in that set. Two collection status files explicitly identify timeout 124 as expected. This is limited log evidence, not a system acceptance test. |
| Duplicate VP774A DandDII/course directories | Several project/quick-start Word documents are byte-content-equivalent after extraction. Preserve as archive; use the latest project as the software source. |
| huggingface-vscode-chat, editor/agent/cloud metadata, caches | Unrelated tooling; excluded from the TurtleBot deployment. Credential/configuration stores were not used as project inputs. |

The [file inventory](DEPLOYMENT_FILE_INVENTORY.tsv) records 394 relevant files, sizes, hashes, classifications and available structural checks. Binary reference assets are inventoried rather than claimed to have undergone exhaustive visual/mechanical review. Large historical transcripts/PDFs were text-extracted and searched for deployment evidence; their every historical recommendation was not independently reproduced.

## 6. Acceptance status

| Stage | Current status |
|---|---|
| Native build with initialized submodules and system Python | Verified on this host |
| Existing functional unit tests | Passed; overall suite still fails lint/schema |
| Real-time provisional profile generation | Checked locally, and accepted by all 10 native Nav2 lifecycle configuration transitions; requires actual robot measurements/type |
| Pi services and network health today | Pending live check |
| Sensors, clocks, TF and command compatibility today | Pending live check |
| Robot-side communication-loss stop | Pending physical test; do not skip |
| Measured footprint and stopping margins | Pending physical measurements |
| Manual mapping of the physical environment | Pending |
| Stable AMCL localization on that real map | Pending |
| Low-speed goals and collision protection | Pending |
| Autonomous exploration/coverage | Pending after navigation |
| Physical dynamic gates / complete timed mission | Not implemented/validated by this checkout |

Follow [DEPLOYMENT_GUIDE.md](DEPLOYMENT_GUIDE.md) in order. A successful software build permits controlled commissioning; it does not remove the pending hardware gates.
