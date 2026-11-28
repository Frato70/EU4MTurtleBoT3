#include "turtlebot_bt_plugins/wait_for_dynamic_door.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

#include "turtlebot_bt_plugins/corridor_scan_analyzer.hpp"

namespace turtlebot_bt_plugins
{

WaitForDynamicDoor::WaitForDynamicDoor(
  const std::string & name,
  const BT::NodeConfig & conf)
: BT::StatefulActionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  callback_group_ = node_->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  callback_group_executor_.add_callback_group(
    callback_group_, node_->get_node_base_interface());

  clear_local_cli_ = node_->create_client<nav2_msgs::srv::ClearCostmapAroundRobot>(
    "local_costmap/clear_around_local_costmap",
    rclcpp::ServicesQoS(),
    callback_group_);
  clear_global_cli_ = node_->create_client<nav2_msgs::srv::ClearCostmapAroundRobot>(
    "global_costmap/clear_around_global_costmap",
    rclcpp::ServicesQoS(),
    callback_group_);
  ensureRosInterfaces();
}

void WaitForDynamicDoor::ensureRosInterfaces()
{
  std::string scan_topic = "/scan";
  getInput("scan_topic", scan_topic);

  if (!scan_sub_ || scan_topic != current_scan_topic_) {
    current_scan_topic_ = scan_topic;
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = callback_group_;
    scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
      current_scan_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&WaitForDynamicDoor::scanCallback, this, std::placeholders::_1),
      sub_opts);
  }

  std::string event_topic = "/spacetry/bt_events";
  getInput("event_topic", event_topic);
  if (!event_pub_ || event_topic != current_event_topic_) {
    current_event_topic_ = event_topic;
    event_pub_ = node_->create_publisher<std_msgs::msg::String>(current_event_topic_, 10);
  }
}

void WaitForDynamicDoor::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  latest_scan_ = msg;
  ++scan_seq_;
}

void WaitForDynamicDoor::clearDoorwayCostmaps(double reset_dist_m)
{
  auto req = std::make_shared<nav2_msgs::srv::ClearCostmapAroundRobot::Request>();
  req->reset_distance = static_cast<float>(reset_dist_m);

  if (clear_local_cli_->service_is_ready()) {
    clear_local_cli_->async_send_request(req);
  }
  if (clear_global_cli_->service_is_ready()) {
    clear_global_cli_->async_send_request(req);
  }
}

void WaitForDynamicDoor::publishSpaceTryEvent(
  const std::string & event_type,
  const std::string & detail)
{
  if (!event_pub_) {
    return;
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "{\"stamp\":" << node_->now().seconds()
      << ",\"node\":\"" << name()
      << "\",\"event_type\":\"" << event_type
      << "\",\"detail\":\"" << detail << "\"}";
  std_msgs::msg::String msg;
  msg.data = oss.str();
  event_pub_->publish(msg);
}

BT::NodeStatus WaitForDynamicDoor::onStart()
{
  ensureRosInterfaces();
  for (int i = 0; i < 8; ++i) { callback_group_executor_.spin_some(); }

  start_time_ = node_->now();
  prev_front_x_min_ = -1.0;
  consecutive_open_scans_ = 0;
  motion_detected_ = false;
  last_processed_seq_ = 0;  // Process latest scan immediately if already available
  setOutput("door_motion_seen", false);

  double max_wait_sec = 14.0;
  getInput("max_wait_sec", max_wait_sec);

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] Holding at doorway/blockage: rescanning /scan for up to %.1f s...",
    name().c_str(), max_wait_sec);
  publishSpaceTryEvent("ReactionEvent", "Entered WaitForDynamicDoor hold-and-rescan state");

  return onRunning();
}

BT::NodeStatus WaitForDynamicDoor::onRunning()
{
  for (int i = 0; i < 8; ++i) { callback_group_executor_.spin_some(); }

  double channel_half_width_m = 0.090;
  double scan_x_offset_m = -0.032;
  double door_open_dist_m = 0.42;
  double max_wait_sec = 14.0;
  int open_confirm_scans = 2;
  double motion_detect_thresh_m = 0.020;
  double settle_time_sec = 0.0;
  double clear_reset_distance_m = 0.75;

  getInput("channel_half_width_m", channel_half_width_m);
  getInput("scan_x_offset_m", scan_x_offset_m);
  getInput("door_open_dist_m", door_open_dist_m);
  getInput("max_wait_sec", max_wait_sec);
  getInput("open_confirm_scans", open_confirm_scans);
  getInput("motion_detect_thresh_m", motion_detect_thresh_m);
  getInput("settle_time_sec", settle_time_sec);
  getInput("clear_reset_distance_m", clear_reset_distance_m);

  const double elapsed_sec = (node_->now() - start_time_).seconds();

  // Process each newly arrived LaserScan once
  if (latest_scan_ && scan_seq_ != last_processed_seq_) {
    last_processed_seq_ = scan_seq_;
    const auto res = analyzeForwardCorridorTube(
      *latest_scan_, channel_half_width_m, scan_x_offset_m);

    // Check for servo door motion signature (|delta_x| across consecutive scans)
    if (std::isfinite(res.front_x_min)) {
      if (elapsed_sec >= settle_time_sec && prev_front_x_min_ > 0.0 &&
        std::abs(res.front_x_min - prev_front_x_min_) >= motion_detect_thresh_m &&
        !motion_detected_)
      {
        motion_detected_ = true;
        setOutput("door_motion_seen", true);
        RCLCPP_INFO(
          node_->get_logger(),
          "[%s] Servo door motion detected (x_front: %.3f -> %.3f m)!",
          name().c_str(), prev_front_x_min_, res.front_x_min);
        publishSpaceTryEvent("DetectionEvent", "Dynamic servo door motion confirmed via LiDAR");
      }
      prev_front_x_min_ = res.front_x_min;
    }

    // Check if doorway is open (either no obstacle in tube or obstacle beyond door_open_dist_m)
    if (res.valid_rays_total > 0 && res.front_x_min > door_open_dist_m) {
      ++consecutive_open_scans_;
      if (consecutive_open_scans_ >= std::max(1, open_confirm_scans)) {
        clearDoorwayCostmaps(clear_reset_distance_m);
        RCLCPP_INFO(
          node_->get_logger(),
          "[%s] Door OPEN confirmed (x_front=%.2f m > %.2f m after %.2f s). "
          "Cleared %.2f m doorway costmap & proceeding!",
          name().c_str(), res.front_x_min, door_open_dist_m, elapsed_sec, clear_reset_distance_m);
        publishSpaceTryEvent(
          "RecoveryEvent", "Doorway open confirmed; local doorway costmap cleared");
        return BT::NodeStatus::SUCCESS;
      }
    } else {
      consecutive_open_scans_ = 0;
    }
  }

  // RoboSim clocked timeout guard: guarantees deadlock freedom if facing a static obstacle
  if (elapsed_sec >= max_wait_sec) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] Clocked wait timeout (%.1f s) expired; corridor still blocked "
      "(motion_seen=%s). Switching to detour/replan!",
      name().c_str(), max_wait_sec, motion_detected_ ? "true" : "false");
    publishSpaceTryEvent(
      "AdaptationEvent", "Door wait timeout reached; escalating to static-obstacle reroute");
    return BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::RUNNING;
}

void WaitForDynamicDoor::onHalted()
{
  consecutive_open_scans_ = 0;
}

}  // namespace turtlebot_bt_plugins
