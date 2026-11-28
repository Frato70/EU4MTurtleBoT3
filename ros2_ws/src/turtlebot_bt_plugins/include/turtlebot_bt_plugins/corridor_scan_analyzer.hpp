#ifndef TURTLEBOT_BT_PLUGINS__CORRIDOR_SCAN_ANALYZER_HPP_
#define TURTLEBOT_BT_PLUGINS__CORRIDOR_SCAN_ANALYZER_HPP_

#include <algorithm>
#include <cmath>
#include <limits>

#include "sensor_msgs/msg/laser_scan.hpp"

namespace turtlebot_bt_plugins
{

struct CorridorScanResult
{
  double front_x_min{std::numeric_limits<double>::infinity()};
  int hits_in_tube{0};
  int valid_rays_total{0};
};

/**
 * @brief Projects a 2D LaserScan into base_footprint Cartesian coordinates and
 *        evaluates forward clearance strictly inside a rectangular corridor tube
 *        (|y| <= channel_half_width_m).
 *
 * Why Cartesian tube instead of a polar angle cone?
 * In a 283.50 mm corridor (side walls at y = +-0.14175 m), a +-22 deg cone hits
 * the side walls at r = 0.14175 / sin(22 deg) = 0.378 m even when the corridor
 * ahead is 100% open! Restricting |y| <= 0.090 m (180 mm inner channel) ignores
 * side walls completely at every forward distance while catching any closed door
 * or obstacle spanning the corridor.
 *
 * Also filters out HLDS LDS-01 0.0 returns (blind spot < 0.12 m or out-of-range).
 */
inline CorridorScanResult analyzeForwardCorridorTube(
  const sensor_msgs::msg::LaserScan & scan,
  double channel_half_width_m = 0.090,
  double scan_x_offset_m = -0.032,
  double min_x_check_m = 0.03,
  double max_x_check_m = 1.50)
{
  CorridorScanResult result;
  const double effective_r_min = std::max(0.05, static_cast<double>(scan.range_min));
  const double effective_r_max =
    (scan.range_max > effective_r_min) ? static_cast<double>(scan.range_max) : 3.50;

  const std::size_t n = scan.ranges.size();
  for (std::size_t i = 0; i < n; ++i) {
    const double r = static_cast<double>(scan.ranges[i]);
    if (!std::isfinite(r) || r < effective_r_min || r > effective_r_max) {
      continue;
    }
    ++result.valid_rays_total;

    const double angle =
      static_cast<double>(scan.angle_min) + static_cast<double>(i) * static_cast<double>(scan.angle_increment);
    const double x = scan_x_offset_m + r * std::cos(angle);
    const double y = r * std::sin(angle);

    if (x >= min_x_check_m && x <= max_x_check_m && std::abs(y) <= channel_half_width_m) {
      ++result.hits_in_tube;
      if (x < result.front_x_min) {
        result.front_x_min = x;
      }
    }
  }
  return result;
}

}  // namespace turtlebot_bt_plugins

#endif  // TURTLEBOT_BT_PLUGINS__CORRIDOR_SCAN_ANALYZER_HPP_
