#include "unicorn_mppi_core/critics.hpp"
#include <algorithm>
#include <cmath>
#include "vehicle_dynamics/math.hpp"

namespace unicorn_mppi
{

using vehicle_dynamics::FastMath;

void Rollouts::resize(int batch_size, int steps)
{
  batch = batch_size;
  horizon = steps;
  const size_t n = static_cast<size_t>(batch) * horizon;
  for (auto * v : {&x, &y, &yaw, &vx, &vy, &s, &d, &epsi, &progress, &steer_cmd, &speed_cmd})
  {
    v->assign(n, 0.0f);
  }
  index.assign(n, 0);
}

namespace
{

inline void hit(CriticData & data, int k, int j)
{
  data.first_hit[k] = std::min<int32_t>(data.first_hit[k], j);
}

inline float square(float v) {return v * v;}

class ProgressCritic : public Critic
{
public:
  const char * name() const override {return "progress";}
  void score(CriticData & data, int begin, int end) const override
  {
    const Rollouts & r = data.rollouts;
    const Weights & w = data.config.weights;
    const int last = r.horizon - 1;
    for (int k = begin; k < end; ++k) {
      const size_t i = r.at(last, k);
      const float limit = data.track.speed(r.s[i]) * data.config.reference_speed_scale;
      data.cost[k] += -w.progress * r.progress[i] +
        w.terminal_speed * square(std::max(r.vx[i] - limit, 0.0f));
    }
  }
};

inline float boundMargin(
  const Track & track, const Footprint & car, float s, float d, float epsi)
{
  const float sine = FastMath::sin(epsi);
  const float cosine = FastMath::cos(epsi);
  const float half = car.half_width * std::fabs(cosine);
  const int n = track.size();
  const float inverse_ds = 1.0f / track.spacing();
  float margin = 1e3f;
  for (const float xc : {car.front, car.rear}) {
    int at = static_cast<int>((s + xc * cosine) * inverse_ds + 0.5f);
    at += at < 0 ? n : 0;
    at -= at >= n ? n : 0;
    const float centre = d + xc * sine;
    margin = std::min(
      margin, std::min(track.lefts()[at] - centre - half, track.rights()[at] + centre - half));
  }
  return margin;
}

class BoundaryCritic : public Critic
{
public:
  const char * name() const override {return "boundary";}
  void score(CriticData & data, int begin, int end) const override
  {
    const Rollouts & r = data.rollouts;
    const Weights & w = data.config.weights;
    const Footprint & car = data.config.footprint;
    const float at_start =
      boundMargin(data.track, car, data.start.s, data.start.d, data.start.epsi);
    const float hit_below = at_start < 0.0f ? at_start - w.collision_tolerance : 0.0f;
    const Track & track = data.track;
    const float inverse_depth = 1.0f / w.collision_depth;
    for (int j = 0; j < r.horizon; ++j) {
      const size_t row = r.at(j, 0);
      float * cost = data.cost;
      int32_t * first = data.first_hit;
      #pragma omp simd
      for (int k = begin; k < end; ++k) {
        const float margin =
          boundMargin(track, car, r.s[row + k], r.d[row + k], r.epsi[row + k]);
        const float inside = w.boundary_margin - margin;
        const float soft = inside > 0.0f ? inside : 0.0f;
        cost[k] += w.boundary * soft * soft +
          (margin < 0.0f ? w.collision_step * (1.0f - margin * inverse_depth) : 0.0f);
        first[k] = margin < hit_below && j < first[k] ? j : first[k];
      }
    }
  }
};

inline float clearanceTo(
  const CircleObstacle & o, const Footprint & car, float x, float y, float yaw)
{
  const float c = FastMath::cos(yaw), s = FastMath::sin(yaw);
  float closest = 1e12f;
  for (const float offset : car.circle_offsets) {
    closest = std::min(closest, square(x + offset * c - o.x) + square(y + offset * s - o.y));
  }
  return std::sqrt(closest) - car.circle_radius - o.radius;
}

class ObstacleCritic : public Critic
{
public:
  const char * name() const override {return "obstacle";}
  void score(CriticData & data, int begin, int end) const override
  {
    const Rollouts & r = data.rollouts;
    const Weights & w = data.config.weights;
    const Footprint & car = data.config.footprint;
    for (const CircleObstacle & o : data.environment.obstacles) {
      const float reach = car.circle_radius + o.radius;
      const float far = reach + w.obstacle_range + 0.25f;
      const float at_start = clearanceTo(o, car, data.start_x, data.start_y, data.start_yaw);
      const float hit_below = at_start < 0.0f ? at_start - w.collision_tolerance : 0.0f;
      float * cost = data.cost;
      int32_t * first = data.first_hit;
      for (int j = 0; j < r.horizon; ++j) {
        const size_t row = r.at(j, 0);
        float nearest = 1e12f;
        #pragma omp simd reduction(min : nearest)
        for (int k = begin; k < end; ++k) {
          const float d2 = square(r.x[row + k] - o.x) + square(r.y[row + k] - o.y);
          nearest = d2 < nearest ? d2 : nearest;
        }
        if (nearest > far * far) {continue;}
        #pragma omp simd
        for (int k = begin; k < end; ++k) {
          const float clearance =
            clearanceTo(o, car, r.x[row + k], r.y[row + k], r.yaw[row + k]);
          const float soft = clearance < w.obstacle_range ?
            w.obstacle * FastMath::exp(-clearance / w.obstacle_decay) : 0.0f;
          cost[k] += clearance < 0.0f ?
            w.collision_step * (1.0f - clearance / w.collision_depth) : soft;
          first[k] = clearance < hit_below && j < first[k] ? j : first[k];
        }
      }
    }
  }
};

class OpponentCritic : public Critic
{
public:
  const char * name() const override {return "opponent";}
  void score(CriticData & data, int begin, int end) const override
  {
    const OpponentPrediction & o = data.environment.opponent;
    if (!o.valid) {return;}
    const Rollouts & r = data.rollouts;
    const Weights & w = data.config.weights;
    const int steps = std::min(r.horizon, static_cast<int>(o.s.size()));
    const Track & track = data.track;
    float * cost = data.cost;
    int32_t * first = data.first_hit;
    for (int j = 0; j < steps; ++j) {
      const size_t row = r.at(j, 0);
      const float at_s = o.s[j], at_d = o.d[j];
      const float inverse_length = 1.0f / o.half_length[j], inverse_width = 1.0f / o.half_width[j];
      #pragma omp simd
      for (int k = begin; k < end; ++k) {
        const float q =
          square(track.arcDifference(r.s[row + k], at_s) * inverse_length) +
          square((r.d[row + k] - at_d) * inverse_width);
        const float soft = q < 8.0f ? w.opponent * FastMath::exp(1.0f - q) : 0.0f;
        cost[k] += q < 1.0f ? w.collision_step + w.opponent : soft;
        first[k] = q < 1.0f && j < first[k] ? j : first[k];
      }
    }
  }
};

/// Stay near the reference (the line, or past an obstacle the lane around it),
/// and not faster than the speed profile.
class LineCritic : public Critic
{
public:
  const char * name() const override {return "line";}
  void score(CriticData & data, int begin, int end) const override
  {
    const Rollouts & r = data.rollouts;
    const Weights & w = data.config.weights;
    for (int j = 0; j < r.horizon; ++j) {
      for (int k = begin; k < end; ++k) {
        const size_t i = r.at(j, k);
        const float limit =
          data.track.speeds()[r.index[i]] * data.config.reference_speed_scale;
        const float off = data.lane ? r.d[i] - data.lane[r.index[i]] : r.d[i];
        data.cost[k] += w.line * square(off) +
          w.heading * square(std::max(std::fabs(r.epsi[i]) - w.heading_free, 0.0f)) +
          w.overspeed * square(std::max(r.vx[i] - limit, 0.0f));
      }
    }
  }
};

class ControlRateCritic : public Critic
{
public:
  const char * name() const override {return "control_rate";}
  void score(CriticData & data, int begin, int end) const override
  {
    const Rollouts & r = data.rollouts;
    const Weights & w = data.config.weights;
    const float inverse_dt = 1.0f / data.config.dt;
    for (int j = 0; j < r.horizon; ++j) {
      for (int k = begin; k < end; ++k) {
        const float steer_before = j ? r.steer_cmd[r.at(j - 1, k)] : data.previous.steer;
        const float speed_before = j ? r.speed_cmd[r.at(j - 1, k)] : data.previous.speed;
        data.cost[k] +=
          w.steer_rate * square((r.steer_cmd[r.at(j, k)] - steer_before) * inverse_dt) +
          w.speed_rate * square((r.speed_cmd[r.at(j, k)] - speed_before) * inverse_dt);
      }
    }
  }
};

/// Keep the sideslip small: beyond it the (unidentified) tyre model is not to be
/// trusted.
class SlipCritic : public Critic
{
public:
  const char * name() const override {return "slip";}
  void score(CriticData & data, int begin, int end) const override
  {
    const Rollouts & r = data.rollouts;
    const Weights & w = data.config.weights;
    for (int j = 0; j < r.horizon; ++j) {
      for (int k = begin; k < end; ++k) {
        const size_t i = r.at(j, k);
        const float beta = FastMath::atan(r.vy[i] / std::max(std::fabs(r.vx[i]), 0.5f));
        data.cost[k] += w.slip * square(std::max(std::fabs(beta) - w.slip_limit, 0.0f));
      }
    }
  }
};

}  // namespace

namespace
{
void applyLane(
  const Track & track, float at, float offset, float behind, float after, float hold, float lead,
  std::vector<float> & lane, std::vector<float> & strength)
{
  for (int i = 0; i < track.size(); ++i) {
    const float s = i * track.spacing();
    const float gap = track.arcDifference(at, s);
    const float past = track.arcDifference(s, at);
    float share = 0.0f;
    if ((past >= 0.0f && past <= after) || (gap >= 0.0f && gap <= hold) ||
      (gap < 0.0f && -gap <= behind))
    {
      share = 1.0f;
    } else if (gap > hold && gap < lead) {
      share = (lead - gap) / (lead - hold);
    }
    if (share > strength[i]) {
      strength[i] = share;
      lane[i] = share * offset;
    }
  }
}

void opponentLane(
  const Config & config, const Track & track, const OpponentPrediction & o, const Frenet & start,
  int & side, std::vector<float> & lane, std::vector<float> & strength)
{
  const Weights & w = config.weights;
  const Footprint & car = config.footprint;
  const int steps = static_cast<int>(o.s.size());
  if (!o.valid || steps < 2) {side = 0; return;}
  const float ahead = track.arcDifference(o.s.front(), start.s);
  const float travel = track.arcDifference(o.s.back(), o.s.front());
  const float speed = travel / ((steps - 1) * config.dt);
  const float profile = track.speed(o.s.front()) * config.reference_speed_scale;
  if (ahead < -w.pass_clear || ahead > w.pass_range || speed > w.pass_speed_ratio * profile) {
    side = 0;
    return;
  }
  const float need = o.half_width.back() + w.lane_margin;
  const float left_lane = std::max(o.d.front(), o.d.back()) + need;
  const float right_lane = std::min(o.d.front(), o.d.back()) - need;
  if (left_lane <= 0.0f || right_lane >= 0.0f) {side = 0; return;}
  const float span = std::max(travel, 0.0f);
  float left_room = 1e9f, right_room = 1e9f;
  for (float u = 0.0f; u <= span + track.spacing(); u += 0.25f) {
    const float s = track.wrapArc(o.s.front() + u);
    left_room = std::min(left_room, track.leftBound(s) - car.half_width - left_lane);
    right_room = std::min(right_room, right_lane + track.rightBound(s) - car.half_width);
  }
  if (side > 0 && left_room < 0.0f) {side = 0;}
  if (side < 0 && right_room < 0.0f) {side = 0;}
  if (side == 0) {
    if (left_room >= 0.0f || right_room >= 0.0f) {side = left_room >= right_room ? 1 : -1;}
    if (start.d >= left_lane && left_room >= 0.0f) {side = 1;}
    if (start.d <= right_lane && right_room >= 0.0f) {side = -1;}
  }
  if (side == 0) {return;}
  applyLane(
    track, o.s.front(), side > 0 ? left_lane : right_lane, car.front + 0.7f, span + w.pass_tail,
    w.lane_hold, w.lane_lead, lane, strength);
}
}  // namespace

void buildLaneReference(
  const Config & config, const Track & track, const Environment & environment,
  const Frenet & start, std::vector<float> & lane, int * opponent_side)
{
  const Weights & w = config.weights;
  const Footprint & car = config.footprint;
  lane.assign(track.size(), 0.0f);
  std::vector<float> strength(track.size(), 0.0f);
  for (const CircleObstacle & o : environment.obstacles) {
    const Frenet at = track.project(o.x, o.y, 0.0f, track.nearestIndex(o.x, o.y));
    const float need = o.radius + car.half_width + w.lane_margin;
    const float left_lane = at.d + need;
    const float right_lane = at.d - need;
    if (left_lane <= 0.0f || right_lane >= 0.0f) {continue;}
    const float left_room = track.leftBound(at.s) - car.half_width - left_lane;
    const float right_room = right_lane + track.rightBound(at.s) - car.half_width;
    bool left = left_room >= right_room;
    const bool alongside = std::fabs(track.arcDifference(at.s, start.s)) < w.lane_lead;
    if (alongside && start.d >= left_lane && left_room >= 0.0f) {left = true;}
    if (alongside && start.d <= right_lane && right_room >= 0.0f) {left = false;}
    const float offset = left ? left_lane : right_lane;
    const float behind = car.front + o.radius + 0.2f;
    for (int i = 0; i < track.size(); ++i) {
      const float gap = track.arcDifference(at.s, i * track.spacing());
      float share = 0.0f;
      if (gap >= -behind && gap <= w.lane_hold) {
        share = 1.0f;
      } else if (gap > w.lane_hold && gap < w.lane_lead) {
        share = (w.lane_lead - gap) / (w.lane_lead - w.lane_hold);
      }
      if (share > strength[i]) {
        strength[i] = share;
        lane[i] = share * offset;
      }
    }
  }
  int side = opponent_side ? *opponent_side : 0;
  opponentLane(config, track, environment.opponent, start, side, lane, strength);
  if (opponent_side) {*opponent_side = side;}
}

std::unique_ptr<Critic> makeProgressCritic() {return std::make_unique<ProgressCritic>();}
std::unique_ptr<Critic> makeBoundaryCritic() {return std::make_unique<BoundaryCritic>();}
std::unique_ptr<Critic> makeObstacleCritic() {return std::make_unique<ObstacleCritic>();}
std::unique_ptr<Critic> makeOpponentCritic() {return std::make_unique<OpponentCritic>();}
std::unique_ptr<Critic> makeLineCritic() {return std::make_unique<LineCritic>();}
std::unique_ptr<Critic> makeControlRateCritic() {return std::make_unique<ControlRateCritic>();}
std::unique_ptr<Critic> makeSlipCritic() {return std::make_unique<SlipCritic>();}

std::vector<std::unique_ptr<Critic>> makeDefaultCritics()
{
  std::vector<std::unique_ptr<Critic>> out;
  out.push_back(makeProgressCritic());
  out.push_back(makeBoundaryCritic());
  out.push_back(makeObstacleCritic());
  out.push_back(makeOpponentCritic());
  out.push_back(makeLineCritic());
  out.push_back(makeControlRateCritic());
  out.push_back(makeSlipCritic());
  return out;
}

}  // namespace unicorn_mppi
