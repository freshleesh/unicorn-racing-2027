#pragma once
#include <cmath>
#include <vector>
#include "unicorn_mppi_core/track.hpp"

inline std::vector<unicorn_mppi::Waypoint> stadium(
  double straight = 8.0, double radius = 2.0, double half_width = 0.8, double speed = 5.0)
{
  std::vector<unicorn_mppi::Waypoint> w;
  const double ds = 0.2;
  auto add = [&](double x, double y) {
      // slower in the bends, like a raceline speed profile (a_y = 5 m/s^2)
      const bool bend = x < 0.0 || x > straight;
      w.push_back({x, y, half_width, half_width, bend ? std::min(speed, std::sqrt(5.0 * radius)) : speed});
    };
  for (double x = 0.0; x < straight; x += ds) {add(x, -radius);}
  for (double a = -M_PI / 2; a < M_PI / 2; a += ds / radius) {add(straight + radius * std::cos(a), radius * std::sin(a));}
  for (double x = straight; x > 0.0; x -= ds) {add(x, radius);}
  for (double a = M_PI / 2; a < 3 * M_PI / 2; a += ds / radius) {add(radius * std::cos(a), radius * std::sin(a));}
  return w;
}
