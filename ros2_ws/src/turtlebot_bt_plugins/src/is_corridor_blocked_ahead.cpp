#include "turtlebot_bt_plugins/is_corridor_blocked_ahead.hpp"

#include "turtlebot_bt_plugins/corridor_scan_analyzer.hpp"

namespace turtlebot_bt_plugins
{

IsCorridorBlockedAhead::IsCorridorBlockedAhead(
  const std::string & condition_name,
  const BT::NodeConfig & conf)
: BT::ConditionNode(condition_name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  callback_group_ = node_->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  callback_group_executor_.add_callback_group(
    callback_group_, node_->get_node_base_interface());
  ensureSubscription();
}

void IsCorridorBlockedAhead::ensureSubscription()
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
      std::bind(&IsCorridorBlockedAhead::scanCallback, this, std::placeholders::_1),
      sub_opts);
  }
}

void IsCorridorBlockedAhead::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  latest_scan_ = msg;
}

BT::NodeStatus IsCorridorBlockedAhead::tick()
{
  ensureSubscription();
  for (int i = 0; i < 8; ++i) { callback_group_executor_.spin_some(); }

  if (!latest_scan_) {
    return BT::NodeStatus::FAILURE;
  }

  double channel_half_width_m = 0.090;
  double scan_x_offset_m = -0.032;
  double block_dist_m = 0.35;
  getInput("channel_half_width_m", channel_half_width_m);
  getInput("scan_x_offset_m", scan_x_offset_m);
  getInput("block_dist_m", block_dist_m);

  const auto res = analyzeForwardCorridorTube(
    *latest_scan_, channel_half_width_m, scan_x_offset_m);

  if (res.valid_rays_total > 0 && res.front_x_min <= block_dist_m) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

}  // namespace turtlebot_bt_plugins
