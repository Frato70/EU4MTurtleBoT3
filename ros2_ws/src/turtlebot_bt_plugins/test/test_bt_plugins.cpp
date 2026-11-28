#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "nav2_behavior_tree/behavior_tree_engine.hpp"
#include "nav2_msgs/srv/clear_costmap_around_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "turtlebot_bt_plugins/corridor_scan_analyzer.hpp"

namespace
{

/**
 * @brief Synthesizes a 360-ray LDS-01 LaserScan inside a 283.50 mm corridor
 *        (side walls at y = +-0.14175 m) with a front door/wall at door_x_m
 *        relative to base_footprint (scan_joint is at x = -0.032 m).
 *        Also simulates LDS-01 returning 0.0 whenever r < 0.12 m!
 */
sensor_msgs::msg::LaserScan makeCorridorScan(
  double corridor_half_width_m,
  double front_door_x_footprint_m,
  double scan_x_offset_m = -0.032)
{
  sensor_msgs::msg::LaserScan scan;
  scan.angle_min = 0.0f;
  scan.angle_max = static_cast<float>(2.0 * M_PI);
  scan.angle_increment = static_cast<float>((2.0 * M_PI) / 360.0);
  scan.range_min = 0.12f;
  scan.range_max = 3.50f;
  scan.ranges.assign(360, 0.0f);

  for (int i = 0; i < 360; ++i) {
    const double theta = i * scan.angle_increment;
    const double c = std::cos(theta);
    const double s = std::sin(theta);

    double r_best = 4.0;
    // Left/right corridor side walls at y = +-corridor_half_width_m
    if (std::abs(s) > 1e-4) {
      const double r_wall = corridor_half_width_m / std::abs(s);
      if (r_wall > 0.0 && r_wall < r_best) {
        r_best = r_wall;
      }
    }
    // Front door/obstacle at x_footprint = front_door_x_footprint_m (so x_scan = door_x - offset)
    const double dx_door = front_door_x_footprint_m - scan_x_offset_m;
    if (c > 1e-4 && dx_door > 0.0) {
      const double r_door = dx_door / c;
      const double y_hit = r_door * s;
      if (std::abs(y_hit) <= corridor_half_width_m && r_door < r_best) {
        r_best = r_door;
      }
    }

    // Physical LDS-01 returns 0.0 if r < 0.12 m or r > 3.50 m
    if (r_best >= 0.12 && r_best <= 3.50) {
      scan.ranges[i] = static_cast<float>(r_best);
    } else {
      scan.ranges[i] = 0.0f;
    }
  }
  return scan;
}

class BtPluginTestFixture : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

}  // namespace

// 1. Verify exact 283.50 mm narrow-corridor geometry does NOT false-trigger on side walls
TEST_F(BtPluginTestFixture, Narrow283mmCorridorIgnoresSideWalls)
{
  // 283.50 mm corridor => half-width = 0.14175 m, open corridor ahead up to 1.80 m
  const auto open_scan = makeCorridorScan(0.14175, 1.80);
  const auto open_res = turtlebot_bt_plugins::analyzeForwardCorridorTube(open_scan, 0.090, -0.032);
  EXPECT_GT(open_res.valid_rays_total, 200);
  EXPECT_GT(open_res.front_x_min, 1.40);

  // Closed servo door at 0.21 m in front of base_footprint (0.242 m from LDS-01 > 0.12 m blind spot)
  const auto closed_scan = makeCorridorScan(0.14175, 0.21);
  const auto closed_res = turtlebot_bt_plugins::analyzeForwardCorridorTube(
    closed_scan, 0.090, -0.032);
  EXPECT_GT(closed_res.hits_in_tube, 5);
  EXPECT_NEAR(closed_res.front_x_min, 0.21, 0.015);
}

// 2. Verify Nav2 Jazzy BehaviorTreeEngine loads libturtlebot_bt_plugins_nodes.so cleanly
//    AND WaitForDynamicDoor waits while closed, detects servo motion, flushes doorway costmap,
//    and returns SUCCESS immediately when door opens!
TEST_F(BtPluginTestFixture, Nav2EngineLoadsPluginAndPassesOpeningServoDoor)
{
  auto bt_node = std::make_shared<rclcpp::Node>("test_bt_nav_node");
  auto env_node = std::make_shared<rclcpp::Node>("test_env_sim_node");

  std::atomic<int> local_clears{0};
  auto srv = env_node->create_service<nav2_msgs::srv::ClearCostmapAroundRobot>(
    "local_costmap/clear_around_local_costmap",
    [&](
      const std::shared_ptr<nav2_msgs::srv::ClearCostmapAroundRobot::Request> req,
      std::shared_ptr<nav2_msgs::srv::ClearCostmapAroundRobot::Response>)
    {
      if (req->reset_distance > 0.5f) {
        ++local_clears;
      }
    });

  auto scan_pub = env_node->create_publisher<sensor_msgs::msg::LaserScan>(
    "/test_scan", rclcpp::SensorDataQoS());

  // Load via Nav2's exact BehaviorTreeEngine plugin loader!
  nav2_behavior_tree::BehaviorTreeEngine engine({"turtlebot_bt_plugins_nodes"}, bt_node);

  auto blackboard = BT::Blackboard::create();
  blackboard->set<rclcpp::Node::SharedPtr>("node", bt_node);

  const std::string xml = R"(
    <root BTCPP_format="4" main_tree_to_execute="MainTree">
      <BehaviorTree ID="MainTree">
        <Sequence>
          <IsCorridorBlockedAhead scan_topic="/test_scan" block_dist_m="0.35"/>
          <WaitForDynamicDoor
            scan_topic="/test_scan"
            door_open_dist_m="0.42"
            max_wait_sec="5.0"
            open_confirm_scans="2"
            motion_detect_thresh_m="0.02"
            clear_reset_distance_m="0.75"
            door_motion_seen="{motion_seen}"/>
        </Sequence>
      </BehaviorTree>
    </root>
  )";

  BT::Tree tree = engine.createTreeFromText(xml, blackboard);

  rclcpp::executors::SingleThreadedExecutor env_exec;
  env_exec.add_node(env_node);

  // Wait for DDS discovery to match both BT plugin subscribers to /test_scan
  for (int i = 0; i < 50 && scan_pub->get_subscription_count() < 2; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    env_exec.spin_some();
  }
  ASSERT_GE(scan_pub->get_subscription_count(), 2u);

  // Step A: Publish closed door at x = 0.21 m -> tree should return RUNNING
  scan_pub->publish(makeCorridorScan(0.14175, 0.21));
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  env_exec.spin_some();
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);

  // Step B: Door servo begins opening (x moves 0.21 -> 0.28 m) -> still RUNNING, motion detected!
  scan_pub->publish(makeCorridorScan(0.14175, 0.28));
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  env_exec.spin_some();
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  bool motion_seen = false;
  ASSERT_TRUE(blackboard->get("motion_seen", motion_seen));
  EXPECT_TRUE(motion_seen);

  // Step C: Door fully open (x = 1.50 m) for 2 consecutive scans -> returns SUCCESS & clears costmap!
  scan_pub->publish(makeCorridorScan(0.14175, 1.50));
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  env_exec.spin_some();
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);  // 1st open scan

  scan_pub->publish(makeCorridorScan(0.14175, 1.50));
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  env_exec.spin_some();
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);  // 2nd open scan -> PASS!

  // Allow async service request to arrive at env_node
  for (int i = 0; i < 10 && local_clears.load() == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    env_exec.spin_some();
  }
  EXPECT_GE(local_clears.load(), 1);
}

// 3. Verify RoboSim clocked anti-deadlock timeout returns FAILURE when facing a permanent static box
TEST_F(BtPluginTestFixture, PermanentStaticObstacleTimesOutWithoutDeadlock)
{
  auto bt_node = std::make_shared<rclcpp::Node>("test_bt_timeout_node");
  auto env_node = std::make_shared<rclcpp::Node>("test_env_timeout_node");
  auto scan_pub = env_node->create_publisher<sensor_msgs::msg::LaserScan>(
    "/test_scan_static", rclcpp::SensorDataQoS());

  nav2_behavior_tree::BehaviorTreeEngine engine({"turtlebot_bt_plugins_nodes"}, bt_node);
  auto blackboard = BT::Blackboard::create();
  blackboard->set<rclcpp::Node::SharedPtr>("node", bt_node);

  const std::string xml = R"(
    <root BTCPP_format="4" main_tree_to_execute="MainTree">
      <BehaviorTree ID="MainTree">
        <WaitForDynamicDoor
          scan_topic="/test_scan_static"
          door_open_dist_m="0.42"
          max_wait_sec="0.25"
          open_confirm_scans="2"
          door_motion_seen="{motion_seen}"/>
      </BehaviorTree>
    </root>
  )";

  BT::Tree tree = engine.createTreeFromText(xml, blackboard);

  // Static obstacle never moves from x = 0.22 m
  scan_pub->publish(makeCorridorScan(0.14175, 0.22));
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);

  std::this_thread::sleep_for(std::chrono::milliseconds(280));
  scan_pub->publish(makeCorridorScan(0.14175, 0.22));
  std::this_thread::sleep_for(std::chrono::milliseconds(20));

  // Must return FAILURE at timeout so BT immediately triggers detour replanning!
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  bool motion_seen = true;
  ASSERT_TRUE(blackboard->get("motion_seen", motion_seen));
  EXPECT_FALSE(motion_seen);
}
