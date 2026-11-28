cmake_minimum_required(VERSION 3.8)
project(turtlebot_bt_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(BT_PLUGIN_DEPS
  behaviortree_cpp
  nav2_behavior_tree
  nav2_msgs
  rclcpp
  sensor_msgs
  std_msgs
)

# 1. Shared library loaded by Nav2 bt_navigator via plugin_lib_names: ["turtlebot_bt_plugins_nodes"]
add_library(turtlebot_bt_plugins_nodes SHARED
  src/wait_for_dynamic_door.cpp
  src/is_corridor_blocked_ahead.cpp
  src/register_nodes.cpp
)
target_include_directories(turtlebot_bt_plugins_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(turtlebot_bt_plugins_nodes ${BT_PLUGIN_DEPS})
target_compile_definitions(turtlebot_bt_plugins_nodes PRIVATE BT_PLUGIN_EXPORT)

# 2. Companion LDS-01 narrow-corridor blind-zone (< 0.12 m) scan sanitizer executable
add_executable(scan_blindzone_filter src/scan_blindzone_filter_node.cpp)
target_include_directories(scan_blindzone_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(scan_blindzone_filter rclcpp sensor_msgs)

install(TARGETS turtlebot_bt_plugins_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS scan_blindzone_filter
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY behavior_trees/
  DESTINATION share/${PROJECT_NAME}/behavior_trees
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bt_plugins test/test_bt_plugins.cpp)
  target_include_directories(test_bt_plugins PRIVATE include)
  target_link_libraries(test_bt_plugins turtlebot_bt_plugins_nodes)
  ament_target_dependencies(test_bt_plugins ${BT_PLUGIN_DEPS})
endif()

ament_export_include_directories(include)
ament_export_libraries(turtlebot_bt_plugins_nodes)
ament_export_dependencies(${BT_PLUGIN_DEPS})
ament_package()
