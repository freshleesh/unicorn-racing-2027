#include "unicorn_mppi_core/driver.hpp"
#include <algorithm>
#include <cmath>

namespace unicorn_mppi
{
namespace vd = vehicle_dynamics;

MppiDriver::MppiDriver(
  const Config & config, const vd::RolloutParamsF & params, std::shared_ptr<const Track> track)
: params_(params), track_(std::move(track)), mppi_(config, params, track_) {}

void MppiDriver::setTrack(std::shared_ptr<const Track> track)
{
  track_ = std::move(track);
  mppi_.setTrack(track_);
  track_index_ = -1;
}

void MppiDriver::setParams(const vd::RolloutParamsF & params)
{
  params_ = params;
  mppi_.setParams(params);
}

void MppiDriver::commandSent(double effective_time, const Command & command)
{
  history_.add(effective_time, command);
}

void MppiDriver::reset()
{
  observing_ = false;
  solved_ = false;
  track_index_ = -1;
}

void MppiDriver::observe(const Measurement & m)
{
  const double gap = m.time - observed_at_;
  if (!observing_ || gap < 0.0 || gap > 0.5) {
    steer_ = history_.at(m.time - params_.actuator.steer_delay).steer;
    wheel_ = std::isfinite(m.wheel_speed) ? m.wheel_speed : m.vx;
    ax_ = 0.0f;
    observing_ = true;
  } else if (gap > 0.0) {
    const int n = std::max(1, static_cast<int>(std::ceil(gap / 0.005 - 1e-9)));
    const float h = static_cast<float>(gap / n);
    for (int i = 0; i < n; ++i) {
      const double t = observed_at_ + i * h;
      steer_ = vd::steeringStep(
        params_.vehicle, params_.actuator, steer_,
        history_.at(t - params_.actuator.steer_delay).steer, h);
      wheel_ = vd::speedStep(
        params_.vehicle, params_.actuator, wheel_, history_.at(t).speed, h);
    }
    if (std::isfinite(m.wheel_speed)) {wheel_ = m.wheel_speed;}
    const float ax = (m.vx - last_vx_) / static_cast<float>(gap);
    ax_ += (ax - ax_) * static_cast<float>(gap / (0.05 + gap));
  }
  observed_at_ = m.time;
  last_vx_ = m.vx;
}

MppiDriver::Cycle MppiDriver::cycle(
  double now, double apply_delay, const Measurement & m, const Environment & environment)
{
  observe(m);
  Cycle out;
  out.apply_time = now + std::max(apply_delay, 0.0);

  vd::RolloutStateF state;
  state.x = m.x; state.y = m.y; state.yaw = m.yaw;
  state.vx = m.vx; state.vy = m.vy; state.yaw_rate = m.yaw_rate;
  state.steer = steer_; state.wheel_speed = wheel_;
  state.ax = std::min(std::max(ax_, -9.5f), 9.5f);
  out.start = predictState(params_, state, m.time, out.apply_time, history_);

  if (track_index_ >= 0) {
    out.start_frenet = track_->project(out.start.x, out.start.y, out.start.yaw, track_index_);
  }
  float x, y, heading;
  if (track_index_ >= 0) {
    track_->toCartesian(out.start_frenet.s, out.start_frenet.d, x, y, heading);
  }
  if (track_index_ < 0 || std::hypot(x - out.start.x, y - out.start.y) > 0.3f ||
    std::fabs(out.start_frenet.d) > 2.0f)
  {
    out.start_frenet = track_->project(
      out.start.x, out.start.y, out.start.yaw, track_->nearestIndex(out.start.x, out.start.y));
  }
  track_index_ = out.start_frenet.index;

  if (!solved_ || now - last_cycle_ > 0.5 || now < last_cycle_) {
    mppi_.reset(std::max(m.vx, 0.0f));
    solved_ = true;
  } else {
    mppi_.shift(static_cast<float>(now - last_cycle_));
  }
  last_cycle_ = now;

  const std::vector<float> before = delayedSteer(
    history_, out.apply_time, mppi_.delaySubsteps(), mppi_.substep(),
    params_.actuator.steer_delay);
  out.solution = mppi_.solve(
    out.start, track_index_, before, history_.at(out.apply_time - 1e-4), environment);
  return out;
}

}  // namespace unicorn_mppi
