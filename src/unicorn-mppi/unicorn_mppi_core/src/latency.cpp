#include "unicorn_mppi_core/latency.hpp"
#include <algorithm>
#include <cmath>

namespace unicorn_mppi
{

void CommandHistory::add(double time, const Command & command)
{
  while (!items_.empty() && items_.back().first >= time - 1e-9) {items_.pop_back();}
  items_.emplace_back(time, command);
  while (items_.size() > 1 && items_[1].first < time - kKeep) {items_.pop_front();}
}

Command CommandHistory::at(double time) const
{
  if (items_.empty()) {return {};}
  for (auto it = items_.rbegin(); it != items_.rend(); ++it) {
    if (it->first <= time + 1e-9) {return it->second;}
  }
  return items_.front().second;
}

vehicle_dynamics::RolloutStateF predictState(
  const vehicle_dynamics::RolloutParamsF & params, vehicle_dynamics::RolloutStateF state,
  double from, double to, const CommandHistory & history, double step)
{
  const double span = to - from;
  if (span <= 0.0) {return state;}
  const int n = std::max(1, static_cast<int>(std::ceil(span / step - 1e-9)));
  const double h = span / n;
  const double delay = params.actuator.steer_delay;
  for (int i = 0; i < n; ++i) {
    const double t = from + i * h;
    vehicle_dynamics::rolloutStep<vehicle_dynamics::FastMath>(
      params, state, history.at(t - delay).steer, history.at(t).speed, static_cast<float>(h));
  }
  return state;
}

std::vector<float> delayedSteer(
  const CommandHistory & history, double start, int count, float substep, float delay)
{
  std::vector<float> out(count);
  for (int m = 0; m < count; ++m) {out[m] = history.at(start + m * substep - delay).steer;}
  return out;
}

}  // namespace unicorn_mppi
