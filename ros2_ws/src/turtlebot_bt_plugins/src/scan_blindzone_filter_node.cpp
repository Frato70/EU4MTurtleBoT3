#include <algorithm>
#include <cmath>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

/**
 * @brief Protects TurtleBot3 Burger narrow-corridor navigation (283.5+ mm width)
 *        against the HLDS LDS-01 0.12 m minimum-range blind spot.
 *
 * Physical issue:
 * On the Burger, LDS-01 outputs r = 0.0 both when r > 3.5 m (far free space) AND
 * when r < 0.12 m (wall right beside the sensor!). In a 283.5 mm corridor, half-width
 * is 141.75 mm, so a 2.5 cm lateral drift brings one wall < 120 mm, turning wall rays
 * into 0.0 and causing costmaps/SLAM to miss or erase the close wall.
 *
 * Solution:
 * If a contiguous gap of 0.0 / invalid rays (up to max_blind_gap_rays) is bounded on
 * BOTH angular sides by valid close wall returns in [range_min, close_neighbor_max_m],
 * those 0.0 rays are physically inside the < 0.12 m blind zone—so we clamp them to
 * clamp_range_m (default 0.121 m, just inside valid range_min = 0.12 m) so Nav2 keeps
 * a continuous wall barrier without ever hallucinating obstacles in open corridors.
 */
class ScanBlindZoneFilterNode : public rclcpp::Node
{
public:
  ScanBlindZoneFilterNode()
  : Node("scan_blindzone_filter")
  {
    declare_parameter("input_topic", "/scan");
    declare_parameter("output_topic", "/scan_sanitized");
    declare_parameter("close_neighbor_max_m", 0.175);
    declare_parameter("clamp_range_m", 0.121);
    declare_parameter("max_blind_gap_rays", 45);

    const auto in_topic = get_parameter("input_topic").as_string();
    const auto out_topic = get_parameter("output_topic").as_string();

    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(out_topic, rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      in_topic,
      rclcpp::SensorDataQoS(),
      std::bind(&ScanBlindZoneFilterNode::scanCb, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "LDS-01 Blind-Zone Sanitizer active: %s -> %s",
      in_topic.c_str(), out_topic.c_str());
  }

private:
  static bool isValidClose(float r, float r_min, float close_max)
  {
    return std::isfinite(r) && r >= r_min && r <= close_max;
  }

  void scanCb(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    auto out = *msg;
    const std::size_t n = out.ranges.size();
    if (n < 8) {
      pub_->publish(out);
      return;
    }

    const float r_min = std::max(0.115f, out.range_min);
    const float close_max = static_cast<float>(get_parameter("close_neighbor_max_m").as_double());
    const float clamp_val = std::max(
      r_min + 0.001f, static_cast<float>(get_parameter("clamp_range_m").as_double()));
    const int max_gap = get_parameter("max_blind_gap_rays").as_int();

    auto is_blind_candidate = [&](std::size_t idx) {
        const float r = out.ranges[idx];
        return (r == 0.0f) || (std::isfinite(r) && r > 0.0f && r < r_min);
      };

    // Find first non-candidate index for clean circular wrap-around
    std::size_t start_offset = 0;
    bool found_valid = false;
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_blind_candidate(i)) {
        start_offset = i;
        found_valid = true;
        break;
      }
    }
    if (!found_valid) {
      pub_->publish(out);
      return;
    }

    std::size_t k = 1;
    while (k <= n) {
      const std::size_t idx = (start_offset + k) % n;
      if (!is_blind_candidate(idx)) {
        ++k;
        continue;
      }
      // Measure contiguous blind-candidate run (circularly)
      std::size_t run_len = 0;
      while ((k + run_len) <= n && is_blind_candidate((start_offset + k + run_len) % n)) {
        ++run_len;
      }

      const std::size_t left_idx = (start_offset + k + n - 1) % n;
      const std::size_t right_idx = (start_offset + k + run_len) % n;

      if (static_cast<int>(run_len) <= max_gap &&
        isValidClose(out.ranges[left_idx], r_min, close_max) &&
        isValidClose(out.ranges[right_idx], r_min, close_max))
      {
        for (std::size_t m = 0; m < run_len; ++m) {
          out.ranges[(start_offset + k + m) % n] = clamp_val;
        }
      }
      k += run_len + 1;
    }

    pub_->publish(out);
  }

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanBlindZoneFilterNode>());
  rclcpp::shutdown();
  return 0;
}
