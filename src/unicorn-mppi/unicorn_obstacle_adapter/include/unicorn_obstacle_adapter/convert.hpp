#pragma once
#include <algorithm>
#include <cmath>

#include <unicorn_mppi_msgs/msg/obstacle_circles.hpp>
#include <ur_msgs/msg/obstacle_array.hpp>

namespace unicorn_obstacle_adapter
{

/// `min_diameter` [m] only enlarges: a partly seen object has a small cluster.
inline unicorn_mppi_msgs::msg::ObstacleCircles toCircles(
  const ur_msgs::msg::ObstacleArray & in, double min_diameter, bool include_dynamic)
{
  unicorn_mppi_msgs::msg::ObstacleCircles out;
  out.header = in.header;
  for (const auto & o : in.obstacles) {
    if (!std::isfinite(o.x_m) || !std::isfinite(o.y_m) || (!include_dynamic && !o.is_static)) {
      continue;
    }
    out.x.push_back(static_cast<float>(o.x_m));
    out.y.push_back(static_cast<float>(o.y_m));
    out.diameter.push_back(
      static_cast<float>(std::isfinite(o.size) ? std::max(o.size, min_diameter) : min_diameter));
  }
  return out;
}

}  // namespace unicorn_obstacle_adapter
