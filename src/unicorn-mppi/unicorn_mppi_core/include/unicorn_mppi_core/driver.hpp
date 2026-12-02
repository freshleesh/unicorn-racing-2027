#pragma once
#include <limits>
#include <memory>
#include "unicorn_mppi_core/latency.hpp"
#include "unicorn_mppi_core/optimizer.hpp"

namespace unicorn_mppi
{

struct Measurement
{
  double time{0.0};
  float x{0.0f}, y{0.0f}, yaw{0.0f};
  float vx{0.0f}, vy{0.0f}, yaw_rate{0.0f};
  /// driven wheel surface speed; NaN: assume the speed-loop model
  float wheel_speed{std::numeric_limits<float>::quiet_NaN()};
};

class MppiDriver
{
public:
  struct Cycle
  {
    Solution solution;
    double apply_time{0.0};  ///< when the command is assumed to reach the car
    vehicle_dynamics::RolloutStateF start;
    Frenet start_frenet;
  };

  MppiDriver(
    const Config & config, const vehicle_dynamics::RolloutParamsF & params,
    std::shared_ptr<const Track> track);

  void commandSent(double effective_time, const Command & command);

  Cycle cycle(
    double now, double apply_delay, const Measurement & measurement,
    const Environment & environment);

  void reset();

  Mppi & mppi() {return mppi_;}
  const CommandHistory & history() const {return history_;}
  void setTrack(std::shared_ptr<const Track> track);
  void setParams(const vehicle_dynamics::RolloutParamsF & params);

private:
  void observe(const Measurement & m);

  vehicle_dynamics::RolloutParamsF params_;
  std::shared_ptr<const Track> track_;
  Mppi mppi_;
  CommandHistory history_;
  bool observing_{false}, solved_{false};
  double observed_at_{0.0}, last_cycle_{0.0};
  float steer_{0.0f}, wheel_{0.0f}, ax_{0.0f}, last_vx_{0.0f};
  int track_index_{-1};
};

}  // namespace unicorn_mppi
