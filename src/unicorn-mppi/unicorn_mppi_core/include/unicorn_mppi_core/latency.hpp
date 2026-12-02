#pragma once
#include <deque>
#include <utility>
#include <vector>
#include "unicorn_mppi_core/types.hpp"
#include "vehicle_dynamics/rollout.hpp"

namespace unicorn_mppi
{

class CommandHistory
{
public:
  void add(double time, const Command & command);
  Command at(double time) const;
  size_t size() const {return items_.size();}
  void clear() {items_.clear();}

private:
  static constexpr double kKeep = 1.0;  ///< [s]
  std::deque<std::pair<double, Command>> items_;
};

vehicle_dynamics::RolloutStateF predictState(
  const vehicle_dynamics::RolloutParamsF & params, vehicle_dynamics::RolloutStateF state,
  double from, double to, const CommandHistory & history, double step = 0.005);

std::vector<float> delayedSteer(
  const CommandHistory & history, double start, int count, float substep, float delay);

}  // namespace unicorn_mppi
