#ifndef TURTLEBOT_BT_PLUGINS__WAIT_FOR_DYNAMIC_DOOR_HPP_
#define TURTLEBOT_BT_PLUGINS__WAIT_FOR_DYNAMIC_DOOR_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "nav2_msgs/srv/clear_costmap_around_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

namespace turtlebot_bt_plugins
{

/**
 * @brief SPACERAISE-inspired stateful Behavior Tree node for dynamic servo doors:
 *        - Holds position calmly and rescans /scan at full LiDAR rate (5 Hz on LDS-01).
 *        - Uses Cartesian corridor-tube filtering (|y| <= channel_half_width_m) so
 *          283.5+ mm corridor side walls never cause false door detections.
 *        - Detects physical servo motion (|delta_x| >= motion_detect_thresh_m) to
 *          distinguish a moving door from a static box.
 *        - Immediately flushes ONLY the local doorway costmap radius
 *          (ClearCostmapAroundRobot, preserving static obstacles elsewhere in the maze!)
 *          and returns SUCCESS as soon as open_confirm_scans consecutive scans confirm
 *          the door is open (front_x_min > door_open_dist_m).
 *        - Enforces a RoboSim-style clocked upper bound (max_wait_sec, default 14.0 s for
 *          a 10.0 s closed door cycle) to guarantee deadlock freedom: if still blocked
 *          at timeout, returns FAILURE so the BT switches to MACTA Mode B (detour/replan).
 */
class WaitForDynamicDoor : public BT::StatefulActionNode
{
public:
  WaitForDynamicDoor(
    const std::string & name,
    const BT::NodeConfig & conf);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("scan_topic", "/scan", "LaserScan topic name"),
      BT::InputPort<double>(
        "channel_half_width_m", 0.090,
        "Half-width (m) of inner Cartesian corridor check tube (0.090 m = 180 mm < 283.5 mm)"),
      BT::InputPort<double>(
        "scan_x_offset_m", -0.032,
        "LiDAR X offset (m) relative to base_footprint (-0.032 m on TurtleBot3 Burger)"),
      BT::InputPort<double>(
        "door_open_dist_m", 0.42,
        "Forward clear distance (m) inside tube required to declare door OPEN"),
      BT::InputPort<double>(
        "max_wait_sec", 14.0,
        "Clocked anti-deadlock timeout (s); covers 10 s closed cycle + servo travel"),
      BT::InputPort<int>(
        "open_confirm_scans", 2,
        "Consecutive open LiDAR scans required before passing through"),
      BT::InputPort<double>(
        "motion_detect_thresh_m", 0.020,
        "Range change (m) between scans indicating active servo door movement"),
      BT::InputPort<double>(
        "settle_time_sec", 0.0,
        "Post-braking settling delay (s) before checking door motion"),
      BT::InputPort<double>(
        "clear_reset_distance_m", 0.75,
        "Radius (m) around robot to clear in local/global costmaps on door open"),
      BT::InputPort<std::string>(
        "event_topic", "/spacetry/bt_events",
        "Topic for SpaceTry event-centric telemetry JSON strings"),
      BT::OutputPort<bool>(
        "door_motion_seen", "True if dynamic range motion was observed while waiting")
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void ensureRosInterfaces();
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void clearDoorwayCostmaps(double reset_dist_m);
  void publishSpaceTryEvent(const std::string & event_type, const std::string & detail);

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Client<nav2_msgs::srv::ClearCostmapAroundRobot>::SharedPtr clear_local_cli_;
  rclcpp::Client<nav2_msgs::srv::ClearCostmapAroundRobot>::SharedPtr clear_global_cli_;

  std::string current_scan_topic_;
  std::string current_event_topic_;

  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  uint64_t scan_seq_{0};
  uint64_t last_processed_seq_{0};

  rclcpp::Time start_time_;
  double prev_front_x_min_{-1.0};
  int consecutive_open_scans_{0};
  bool motion_detected_{false};
};

}  // namespace turtlebot_bt_plugins

#endif  // TURTLEBOT_BT_PLUGINS__WAIT_FOR_DYNAMIC_DOOR_HPP_
