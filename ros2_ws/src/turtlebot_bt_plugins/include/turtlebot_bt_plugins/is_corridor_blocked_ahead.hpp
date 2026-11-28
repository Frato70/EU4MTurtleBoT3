#ifndef TURTLEBOT_BT_PLUGINS__IS_CORRIDOR_BLOCKED_AHEAD_HPP_
#define TURTLEBOT_BT_PLUGINS__IS_CORRIDOR_BLOCKED_AHEAD_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace turtlebot_bt_plugins
{

/**
 * @brief BT::ConditionNode returning SUCCESS if an obstacle or closed door currently
 *        occupies the forward Cartesian corridor tube within block_dist_m, or FAILURE
 *        if the corridor ahead is clear.
 */
class IsCorridorBlockedAhead : public BT::ConditionNode
{
public:
  IsCorridorBlockedAhead(
    const std::string & condition_name,
    const BT::NodeConfig & conf);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("scan_topic", "/scan", "LaserScan topic name"),
      BT::InputPort<double>(
        "channel_half_width_m", 0.090,
        "Half-width (m) of inner Cartesian corridor tube (0.090 m = 180 mm)"),
      BT::InputPort<double>(
        "scan_x_offset_m", -0.032,
        "LiDAR X offset (m) relative to base_footprint"),
      BT::InputPort<double>(
        "block_dist_m", 0.35,
        "Forward distance threshold (m) inside tube considered blocked")
    };
  }

  BT::NodeStatus tick() override;

private:
  void ensureSubscription();
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

  std::string current_scan_topic_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
};

}  // namespace turtlebot_bt_plugins

#endif  // TURTLEBOT_BT_PLUGINS__IS_CORRIDOR_BLOCKED_AHEAD_HPP_
