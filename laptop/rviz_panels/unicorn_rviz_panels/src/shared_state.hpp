// State shared between the two panels (same plugin library, same RViz process).
#pragma once
#include <cmath>

namespace unicorn_rviz_panels
{
struct SharedState
{
  // Servo mapping as last read from / written to the VESC ackermann node.
  bool params_valid = false;
  double gain = NAN;
  double offset = NAN;
  // Steering bias estimate from the yaw-rate panel (rad, actual - commanded).
  bool bias_valid = false;
  double bias_rad = 0.0;
  int bias_samples = 0;
  // Steering ratio k = actual / commanded from steady turns (yaw-rate panel).
  // Suggested gain = gain / k.
  bool k_valid = false;
  double k = 1.0;
  int k_samples = 0;
  int reset_counter = 0;  // ServoTune bumps this after applying -> YawRate clears its window
};
inline SharedState & shared()
{
  static SharedState s;
  return s;
}
}  // namespace unicorn_rviz_panels
