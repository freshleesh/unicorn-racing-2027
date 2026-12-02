#include "unicorn_mppi_core/prediction.hpp"
#include <algorithm>
#include <cmath>

namespace unicorn_mppi
{

void OpponentMemory::observe(double stamp, float s, float d, float vs, const Track & track)
{
  if (seen_ && stamp <= stamp_) {return;}
  bool same = seen_ && stamp - stamp_ <= config_.max_track_age;
  if (same) {
    const float expected = track.wrapArc(s_ + vs_ * static_cast<float>(stamp - stamp_));
    same = std::fabs(track.arcDifference(s, expected)) <= config_.memory_max_jump;
  }
  vs_ = same ? vs_ + config_.memory_speed_gain * (vs - vs_) : vs;
  s_ = s;
  d_ = d;
  stamp_ = stamp;
  seen_ = true;
}

TrackedOpponent OpponentMemory::at(double time) const
{
  TrackedOpponent out;
  const float age = static_cast<float>(time - stamp_);
  // only a car that moves is remembered: what stands still is the static filter's
  const float limit = std::fabs(vs_) < config_.duplicate_min_speed ?
    config_.stale_after : config_.max_track_age;
  out.valid = seen_ && age <= limit;
  if (!out.valid) {return out;}
  out.s = s_;
  out.d = d_;
  out.vs = vs_;
  out.age = age;
  return out;
}

PredictionSource predictOpponent(
  const PredictionConfig & config, const Track & track, int horizon, float dt,
  const TrackedOpponent & tracked, const GpPrediction & gp, OpponentPrediction & out)
{
  out.s.assign(horizon, 0.0f);
  out.d.assign(horizon, 0.0f);
  out.half_length.assign(horizon, 0.0f);
  out.half_width.assign(horizon, 0.0f);

  const int count = static_cast<int>(std::min(gp.s.size(), gp.d.size()));
  auto gpAt = [&](float t, float & s, float & d) {
      const float u = std::max(t / gp.dt, 0.0f);
      const int i = std::min(static_cast<int>(u), count - 2);
      const float f = u - i;
      s = track.wrapArc(gp.s[i] + f * track.arcDifference(gp.s[i + 1], gp.s[i]));
      d = gp.d[i] + std::min(f, 1.0f) * (gp.d[i + 1] - gp.d[i]);
    };

  bool use_gp = gp.valid && count >= 2 && gp.age <= config.max_gp_age;
  if (use_gp && tracked.valid && tracked.age <= config.max_track_age) {
    // a prediction that does not start where the opponent is seen is not about it
    float s, d;
    gpAt(gp.age, s, d);
    use_gp = std::fabs(track.arcDifference(s, tracked.s + tracked.vs * tracked.age)) <=
      config.max_gp_jump;
  }
  const bool use_fallback = !use_gp && tracked.valid && tracked.age <= config.max_track_age;
  out.valid = use_gp || use_fallback;
  if (!out.valid) {return PredictionSource::kNone;}

  const float growth = use_gp ? 1.0f : config.fallback_growth_scale;
  for (int j = 0; j < horizon; ++j) {
    const float tau = (j + 1) * dt;
    if (use_gp) {
      gpAt(gp.age + tau, out.s[j], out.d[j]);
    } else {
      const float t = tracked.age + tau;
      out.s[j] = track.wrapArc(tracked.s + tracked.vs * t);
      out.d[j] = tracked.d * std::exp(-t / config.fallback_d_tau);
    }
    const float unseen = use_gp ? 0.0f : std::max(tracked.age - config.stale_after, 0.0f);
    out.half_length[j] = config.half_length + growth * config.length_growth * (tau + unseen);
    out.half_width[j] = config.half_width + growth * config.width_growth * (tau + unseen);
  }
  return use_gp ? PredictionSource::kGp : PredictionSource::kFallback;
}

void StaticObstacleFilter::update(
  double t, const std::vector<DetectedObstacle> & detections, const Track & track)
{
  std::vector<bool> matched(items_.size(), false);
  for (const DetectedObstacle & detection : detections) {
    const Frenet f = track.project(
      detection.x, detection.y, 0.0f, track.nearestIndex(detection.x, detection.y));
    if (f.d > track.leftBound(f.s) - config_.wall_margin ||
      f.d < -(track.rightBound(f.s) - config_.wall_margin))
    {
      continue;
    }
    int best = -1;
    float best_distance = config_.match_radius;
    for (size_t i = 0; i < items_.size(); ++i) {
      const float distance = std::hypot(items_[i].x - detection.x, items_[i].y - detection.y);
      if (distance < best_distance) {best_distance = distance; best = static_cast<int>(i);}
    }
    if (best < 0) {
      items_.push_back({detection.x, detection.y, detection.size, {}, t, false});
      matched.push_back(false);
      best = static_cast<int>(items_.size()) - 1;
    }
    if (matched[best]) {continue;}     // one hit per frame
    matched[best] = true;
    Item & item = items_[best];
    item.x += 0.3f * (detection.x - item.x);
    item.y += 0.3f * (detection.y - item.y);
    item.size += 0.3f * (detection.size - item.size);
    item.hits.push_back(t);
    item.last_seen = t;
  }
  for (Item & item : items_) {
    item.hits.erase(
      std::remove_if(
        item.hits.begin(), item.hits.end(),
        [&](double h) {return t - h > config_.confirm_window;}),
      item.hits.end());
    item.confirmed |= static_cast<int>(item.hits.size()) >= config_.confirm_hits;
  }
  items_.erase(
    std::remove_if(
      items_.begin(), items_.end(), [&](const Item & item) {
        return t - item.last_seen > (item.confirmed ? config_.time_to_live : config_.confirm_window);
      }),
    items_.end());
}

std::vector<CircleObstacle> StaticObstacleFilter::confirmed(double t) const
{
  std::vector<CircleObstacle> out;
  for (const Item & item : items_) {
    if (item.confirmed && t - item.last_seen <= config_.time_to_live) {
      const float size = std::min(std::max(item.size, config_.min_size), config_.max_size);
      out.push_back({item.x, item.y, 0.5f * size + config_.inflate});
    }
  }
  return out;
}

void removeOpponentDuplicates(
  const PredictionConfig & config, const Track & track, const TrackedOpponent & tracked,
  const OpponentPrediction & opponent, std::vector<CircleObstacle> & obstacles)
{
  if (!opponent.valid || std::fabs(tracked.vs) < config.duplicate_min_speed) {return;}
  float x, y, heading;
  track.toCartesian(opponent.s.front(), opponent.d.front(), x, y, heading);
  obstacles.erase(
    std::remove_if(
      obstacles.begin(), obstacles.end(), [&](const CircleObstacle & o) {
        return std::hypot(o.x - x, o.y - y) < config.duplicate_radius;
      }),
    obstacles.end());
}

}  // namespace unicorn_mppi
