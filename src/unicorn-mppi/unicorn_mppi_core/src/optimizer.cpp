#include "unicorn_mppi_core/optimizer.hpp"
#include <omp.h>
#include <algorithm>
#include <cmath>

namespace unicorn_mppi
{
namespace vd = vehicle_dynamics;

namespace
{
constexpr int kBlock = 32;
constexpr int kNoisePoolFactor = 8;
constexpr float kHoldSpeedMargin = 1.0f;  // [m/s]
}  // namespace

void shiftSequence(std::vector<float> & sequence, float steps)
{
  if (steps <= 0.0f || sequence.empty()) {return;}
  const std::vector<float> old = sequence;
  const int last = static_cast<int>(old.size()) - 1;
  for (int i = 0; i <= last; ++i) {
    const float at = i + steps;
    const int low = static_cast<int>(at);
    sequence[i] = low >= last ? old[last] : old[low] + (at - low) * (old[low + 1] - old[low]);
  }
}

Mppi::Mppi(
  const Config & config, const vd::RolloutParamsF & params, std::shared_ptr<const Track> track)
: config_(config), params_(params), track_(std::move(track)),
  critics_(makeDefaultCritics()), rng_(config.seed), lambda_(config.lambda)
{
  const int pool = config_.batch * kNoisePoolFactor;
  // Time-correlated unit noise for both channels: [sequence][horizon][2].
  noise_pool_.resize(static_cast<size_t>(pool) * config_.horizon * 2);
  std::mt19937_64 generator(config_.seed + 1);
  std::normal_distribution<float> normal(0.0f, 1.0f);
  const float a = config_.noise_correlation;
  const float b = std::sqrt(1.0f - a * a);
  for (int q = 0; q < pool; ++q) {
    for (int channel = 0; channel < 2; ++channel) {
      float e = normal(generator);
      for (int j = 0; j < config_.horizon; ++j) {
        if (j) {e = a * e + b * normal(generator);}
        noise_pool_[(static_cast<size_t>(q) * config_.horizon + j) * 2 + channel] = e;
      }
    }
  }
  rollouts_.resize(config_.batch, config_.horizon);
  reset(0.0f);
}

void Mppi::reset(float speed)
{
  speed = std::min(std::max(speed, config_.speed_min), config_.speed_max);
  steer_.assign(config_.horizon, 0.0f);
  speed_.assign(config_.horizon, speed);
  steer_past_.fill(0.0f);
  speed_past_.fill(speed);
  failures_ = 0;
  held_ = 0.0f;
}

void Mppi::shift(float elapsed)
{
  const float steps = elapsed / config_.dt;
  shiftSequence(steer_, steps);
  shiftSequence(speed_, steps);
  if (elapsed > 0.0f && elapsed < 0.2f) {last_elapsed_ = elapsed;}
  if (failures_ > 0) {held_ += elapsed;}
}

int Mppi::delaySubsteps() const
{
  return static_cast<int>(std::ceil(params_.actuator.steer_delay / substep() - 1e-4f));
}

void Mppi::sample()
{
  const int batch = config_.batch, horizon = config_.horizon;
  const uint64_t pool = static_cast<uint64_t>(batch) * kNoisePoolFactor;
  const uint64_t offset = rng_() % pool;
  #pragma omp parallel for num_threads(config_.threads) schedule(static)
  for (int j = 0; j < horizon; ++j) {
    float * steer = &rollouts_.steer_cmd[rollouts_.at(j, 0)];
    float * speed = &rollouts_.speed_cmd[rollouts_.at(j, 0)];
    size_t q = offset;
    for (int k = 0; k < batch; ++k, q = q + 1 == pool ? 0 : q + 1) {
      const float * e = &noise_pool_[(q * horizon + j) * 2];
      const float es = k < 2 ? 0.0f : e[0] * steer_sigma_;
      const float ev = k < 1 ? 0.0f : e[1] * speed_sigma_;
      steer[k] = std::min(std::max(steer_[j] + es, -config_.steer_limit), config_.steer_limit);
      speed[k] = k == 1 ? config_.speed_min :
        std::min(std::max(speed_[j] + ev, config_.speed_min), config_.speed_max);
    }
  }
}

void Mppi::rolloutBlock(
  const vd::RolloutStateF & start, int track_index, const std::vector<float> & steer_history,
  int begin, int end)
{
  const int width = end - begin;
  const int horizon = config_.horizon, substeps = config_.substeps;
  const float h = substep();
  const vd::RolloutParamsF params = params_;
  const float delay = params.actuator.steer_delay;
  const int pending = delaySubsteps();

  float x[kBlock], y[kBlock], yaw[kBlock], vx[kBlock], vy[kBlock], r[kBlock];
  float steer[kBlock], wheel[kBlock], ax[kBlock], target[kBlock], speed[kBlock];
  float progress[kBlock], last_s[kBlock];
  int index[kBlock];
  const Frenet at_start = track_->project(start.x, start.y, start.yaw, track_index);
  for (int i = 0; i < width; ++i) {
    x[i] = start.x; y[i] = start.y; yaw[i] = start.yaw;
    vx[i] = start.vx; vy[i] = start.vy; r[i] = start.yaw_rate;
    steer[i] = start.steer; wheel[i] = start.wheel_speed; ax[i] = start.ax;
    progress[i] = 0.0f; last_s[i] = at_start.s; index[i] = at_start.index;
  }

  for (int j = 0; j < horizon; ++j) {
    const float * speed_now = &rollouts_.speed_cmd[rollouts_.at(j, begin)];
    for (int i = 0; i < width; ++i) {speed[i] = speed_now[i];}
    for (int m = 0; m < substeps; ++m) {
      const int substep_index = j * substeps + m;
      if (substep_index < pending) {
        for (int i = 0; i < width; ++i) {target[i] = steer_history[substep_index];}
      } else {
        const int from = std::min(
          static_cast<int>((substep_index * h - delay) / config_.dt + 1e-4f), horizon - 1);
        const float * delayed = &rollouts_.steer_cmd[rollouts_.at(from, begin)];
        for (int i = 0; i < width; ++i) {target[i] = delayed[i];}
      }
      #pragma omp simd
      for (int i = 0; i < width; ++i) {
        vd::RolloutStateF s{x[i], y[i], yaw[i], vx[i], vy[i], r[i], steer[i], wheel[i], ax[i]};
        vd::rolloutStep<vd::FastMath>(params, s, target[i], speed[i], h);
        x[i] = s.x; y[i] = s.y; yaw[i] = s.yaw; vx[i] = s.vx; vy[i] = s.vy; r[i] = s.yaw_rate;
        steer[i] = s.steer; wheel[i] = s.wheel_speed; ax[i] = s.ax;
      }
    }
    float s_now[kBlock], d_now[kBlock], epsi_now[kBlock];
    track_->projectBlock(width, x, y, yaw, index, s_now, d_now, epsi_now);
    const float length = track_->length();
    const size_t row = rollouts_.at(j, begin);
    #pragma omp simd
    for (int i = 0; i < width; ++i) {
      float gained = s_now[i] - last_s[i];
      gained -= gained > 0.5f * length ? length : 0.0f;
      gained += gained < -0.5f * length ? length : 0.0f;
      progress[i] += gained;
      last_s[i] = s_now[i];
    }
    for (int i = 0; i < width; ++i) {
      const size_t o = row + i;
      rollouts_.x[o] = x[i]; rollouts_.y[o] = y[i]; rollouts_.yaw[o] = yaw[i];
      rollouts_.vx[o] = vx[i]; rollouts_.vy[o] = vy[i];
      rollouts_.s[o] = s_now[i]; rollouts_.d[o] = d_now[i]; rollouts_.epsi[o] = epsi_now[i];
      rollouts_.progress[o] = progress[i]; rollouts_.index[o] = index[i];
    }
  }
}

void Mppi::evaluate(
  const vd::RolloutStateF & start, int track_index, const std::vector<float> & steer_history,
  const Command & previous, const Environment & environment)
{
  const int batch = config_.batch;
  const size_t terms = critics_.size();
  term_costs_.assign(terms * batch, 0.0f);
  first_hit_.assign(batch, config_.horizon);
  const Frenet at_start = track_->project(start.x, start.y, start.yaw, track_index);
  buildLaneReference(config_, *track_, environment, at_start, lane_, &opponent_side_);
  #pragma omp parallel for num_threads(config_.threads) schedule(dynamic, 1)
  for (int begin = 0; begin < batch; begin += kBlock) {
    const int end = std::min(begin + kBlock, batch);
    rolloutBlock(start, track_index, steer_history, begin, end);
    for (size_t c = 0; c < terms; ++c) {
      CriticData data{config_, rollouts_, *track_, environment, previous,
        start.x, start.y, start.yaw, at_start, lane_.data(), &term_costs_[c * batch],
        first_hit_.data()};
      critics_[c]->score(data, begin, end);
    }
  }
}

Solution Mppi::solve(
  const vd::RolloutStateF & start, int track_index, const std::vector<float> & steer_history,
  const Command & previous, const Environment & environment)
{
  const int batch = config_.batch, horizon = config_.horizon;
  Solution out;
  bool failed = false;
  steer_sigma_ = config_.sigma_steer * std::min(
    std::max(config_.sigma_low_speed / std::max(std::fabs(start.vx), 0.01f), 1.0f),
    std::max(config_.sigma_low_speed_max, 1.0f));
  speed_sigma_ = config_.sigma_speed;
  while (true) {
    sample();
    evaluate(start, track_index, steer_history, previous, environment);
    failed = std::all_of(
      first_hit_.begin(), first_hit_.end(),
      [this](int32_t j) {return j < config_.fail_steps;});
    if (!fallback_.retry(failed, config_.retry_limit)) {break;}
    ++out.retries;
    if (config_.keep_plan) {
      steer_sigma_ *= config_.retry_noise;
      speed_sigma_ *= config_.retry_noise;
    } else {
      reset(0.5f * std::max(start.vx, 0.0f));
    }
  }

  cost_.assign(batch, 0.0f);
  for (size_t c = 0; c < critics_.size(); ++c) {
    for (int k = 0; k < batch; ++k) {cost_[k] += term_costs_[c * batch + k];}
  }
  int collided = 0;
  for (int k = 0; k < batch; ++k) {
    if (first_hit_[k] < horizon) {
      cost_[k] += config_.weights.collision *
        (1.0f + static_cast<float>(horizon - first_hit_[k]) / horizon);
      ++collided;
    }
  }
  const std::vector<float> physical = cost_;
  nav2_derived::addInformationCost(
    config_.gamma, steer_sigma_, steer_, rollouts_.steer_cmd, cost_);
  nav2_derived::addInformationCost(
    config_.gamma, speed_sigma_, speed_, rollouts_.speed_cmd, cost_);

  const float ess = nav2_derived::softmaxWeights(cost_, lambda_, weights_);
  out.lambda = lambda_;
  out.ess_ratio = ess / batch;
  out.collided_ratio = static_cast<float>(collided) / batch;
  out.best_cost = *std::min_element(physical.begin(), physical.end());
  for (size_t c = 0; c < critics_.size(); ++c) {
    float mean = 0.0f;
    for (int k = 0; k < batch; ++k) {mean += weights_[k] * term_costs_[c * batch + k];}
    out.term_costs.emplace_back(critics_[c]->name(), mean);
  }

  if (failed && !config_.keep_plan) {
    std::fill(speed_.begin(), speed_.end(), 0.0f);
    out.valid = false;
    out.command = {previous.steer, 0.0f};
    describeSolution(start, steer_history, out);
    return out;
  }
  if (failed) {
    out = failedCycle(start, previous, std::move(out));
    describeSolution(start, steer_history, out);
    return out;
  }
  failures_ = 0;
  held_ = 0.0f;

  for (int j = 0; j < horizon; ++j) {
    float steer = 0.0f, speed = 0.0f;
    const float * vs = &rollouts_.steer_cmd[rollouts_.at(j, 0)];
    const float * vv = &rollouts_.speed_cmd[rollouts_.at(j, 0)];
    for (int k = 0; k < batch; ++k) {
      steer += weights_[k] * vs[k];
      speed += weights_[k] * vv[k];
    }
    steer_[j] = steer;
    speed_[j] = speed;
  }
  nav2_derived::savitzkyGolay(steer_, steer_past_);
  nav2_derived::savitzkyGolay(speed_, speed_past_);
  for (int j = 0; j < horizon; ++j) {
    steer_[j] = std::min(std::max(steer_[j], -config_.steer_limit), config_.steer_limit);
    speed_[j] = std::min(std::max(speed_[j], config_.speed_min), config_.speed_max);
  }
  std::rotate(steer_past_.begin(), steer_past_.begin() + 1, steer_past_.end());
  std::rotate(speed_past_.begin(), speed_past_.begin() + 1, speed_past_.end());
  steer_past_.back() = steer_[0];
  speed_past_.back() = speed_[0];

  if (config_.adapt_lambda) {
    if (out.ess_ratio < config_.ess_low) {lambda_ *= 1.1f;}
    if (out.ess_ratio > config_.ess_high) {lambda_ /= 1.1f;}
    lambda_ = std::min(std::max(lambda_, config_.lambda_min), config_.lambda_max);
  }

  if (config_.speed_slew_up > 0.0f) {
    speed_[0] = std::min(speed_[0], previous.speed + config_.speed_slew_up * last_elapsed_);
  }
  if (config_.speed_slew_down > 0.0f) {
    speed_[0] = std::max(speed_[0], previous.speed - config_.speed_slew_down * last_elapsed_);
  }
  speed_past_.back() = speed_[0];
  out.valid = out.fresh = std::isfinite(steer_[0]) && std::isfinite(speed_[0]);
  out.command = {steer_[0], speed_[0]};
  describeSolution(start, steer_history, out);
  return out;
}

Solution Mppi::failedCycle(
  const vd::RolloutStateF & start, const Command & previous, Solution out)
{
  ++failures_;
  out.failures = failures_;
  out.held = held_;
  // never faster than the command in flight or than the car is: a stalled car must not be driven on at plan speed
  float speed = std::min({speed_[0], previous.speed, std::max(start.vx, 0.0f) + kHoldSpeedMargin});
  out.status = Status::kHold;
  if (held_ > config_.hold_time) {
    out.status = Status::kDecel;
    const float step = config_.fail_decel * last_elapsed_;
    speed = std::max(std::min(previous.speed, std::max(start.vx, 0.0f)) - step, 0.0f);
    // a recovery then starts from the ramp, not from the old plan
    for (int j = 0; j < config_.horizon; ++j) {
      speed_[j] = std::min(speed_[j], std::max(speed - config_.fail_decel * config_.dt * j, 0.0f));
    }
  }
  out.valid = true;
  out.command = {steer_[0], speed};
  std::rotate(steer_past_.begin(), steer_past_.begin() + 1, steer_past_.end());
  std::rotate(speed_past_.begin(), speed_past_.begin() + 1, speed_past_.end());
  steer_past_.back() = out.command.steer;
  speed_past_.back() = out.command.speed;
  return out;
}

void Mppi::describeSolution(
  const vd::RolloutStateF & start, const std::vector<float> & steer_history,
  Solution & out) const
{
  vd::RolloutStateF s = start;
  const float h = substep();
  const int pending = delaySubsteps();
  for (int j = 0; j < config_.horizon; ++j) {
    for (int m = 0; m < config_.substeps; ++m) {
      const int n = j * config_.substeps + m;
      const float target = n < pending ? steer_history[n] :
        steer_[std::min(
          static_cast<int>((n * h - params_.actuator.steer_delay) / config_.dt + 1e-4f),
          config_.horizon - 1)];
      vd::rolloutStep<vd::FastMath>(params_, s, target, speed_[j], h);
    }
    out.x.push_back(s.x);
    out.y.push_back(s.y);
    out.yaw.push_back(s.yaw);
    out.speed.push_back(s.vx);
    out.beta.push_back(std::atan2(s.vy, std::max(std::fabs(s.vx), 0.5f)));
  }
}

}  // namespace unicorn_mppi
