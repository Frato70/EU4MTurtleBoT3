cmake_minimum_required(VERSION 3.8)
project(turtlebot_maze_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY
    launch
    config
    models
    worlds
    rviz
    maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/benchmark_route.py
  scripts/ground_truth_odometry.py
  scripts/cartographer_odometry.py
  scripts/random_gates.py
  scripts/camera_controller.py
  scripts/odom_covariance.py
  scripts/scenario_manager.py
  scripts/mission_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
