#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "vehicle_dynamics/rollout.hpp"
#include "vehicle_dynamics/single_track.hpp"

using namespace vehicle_dynamics;

namespace
{
constexpr double kModelDt = 0.04;
constexpr int kSubsteps = 4;

struct Errors { std::vector<double> pos, yaw_rate, beta, speed; int non_finite{0}; };

double pct(std::vector<double> v, double p)
{
  std::sort(v.begin(), v.end());
  return v.empty() ? NAN : v[static_cast<size_t>(p * (v.size() - 1))];
}

Errors compare(int count, int horizon, const TireParams & tire = TireParams{})
{
  const VehicleParams vp;
  const ActuatorParams ap;
  const RolloutParamsF rp = makeRolloutParams(vp, tire, ap);
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> us(-0.25, 0.25), uv(1.0, 7.0), v0d(0.0, 6.0);
  Errors out;
  for (int n = 0; n < count; ++n) {
    const double v0 = n % 8 == 0 ? 0.0 : v0d(rng);
    std::vector<double> steer(horizon), speed(horizon);
    double a = us(rng), b = v0 + (uv(rng) - 3.5) * 0.3;
    for (int k = 0; k < horizon; ++k) {
      a = std::clamp(a + us(rng) * 0.25, -0.35, 0.35);
      b = std::clamp(b + (uv(rng) - 4.0) * 0.15, 0.0, 8.0);
      steer[k] = a;
      speed[k] = b;
    }

    SingleTrack ref(vp, tire, ap);
    ref.state.v.vx = v0;
    ref.speed.reset(v0);
    const int fine = static_cast<int>(std::lround(horizon * kModelDt / 0.001));
    for (int i = 0; i < fine; ++i) {
      const int k = std::min(static_cast<int>(i * 0.001 / kModelDt + 1e-9), horizon - 1);
      ref.step(steer[k], speed[k], 0.001);
    }

    RolloutStateF s{};
    s.vx = static_cast<float>(v0);
    s.wheel_speed = static_cast<float>(v0);
    const double h = kModelDt / kSubsteps;
    for (int k = 0; k < horizon; ++k) {
      for (int j = 0; j < kSubsteps; ++j) {
        const double t = k * kModelDt + j * h - ap.steer_delay;
        const double target = t < 0.0 ? 0.0 : steer[static_cast<int>(t / kModelDt + 1e-9)];
        rolloutStep<FastMath>(
          rp, s, static_cast<float>(target), static_cast<float>(speed[k]), static_cast<float>(h));
      }
    }
    const double e = std::hypot(s.x - ref.state.x, s.y - ref.state.y);
    if (!std::isfinite(e)) {++out.non_finite; continue;}
    out.pos.push_back(e);
    out.yaw_rate.push_back(std::fabs(s.yaw_rate - ref.state.v.yaw_rate));
    out.speed.push_back(std::fabs(s.vx - ref.state.v.vx));
    out.beta.push_back(
      std::fabs(
        std::atan2(s.vy, std::max(std::fabs(s.vx), 0.5f)) -
        std::atan2(ref.state.v.vy, std::max(std::fabs(ref.state.v.vx), 0.5))));
  }
  return out;
}

void report(const char * name, const Errors & e)
{
  std::printf(
    "  %s: pos median %.3f p95 %.3f max %.3f m | yaw-rate p95 %.3f rad/s | beta p95 %.3f rad | "
    "vx p95 %.3f m/s | non-finite %d\n",
    name, pct(e.pos, .5), pct(e.pos, .95), pct(e.pos, 1.0), pct(e.yaw_rate, .95),
    pct(e.beta, .95), pct(e.speed, .95), e.non_finite);
}
}  // namespace

TEST(RolloutMath, FastTrigIsAccurate)
{
  double e_atan = 0.0, e_sin = 0.0, e_cos = 0.0;
  for (double x = -40.0; x <= 40.0; x += 0.0013) {
    const float xf = static_cast<float>(x);
    e_atan = std::max(e_atan, std::fabs(FastMath::atan(xf) - std::atan(double(xf))));
    e_sin = std::max(e_sin, std::fabs(FastMath::sin(xf) - std::sin(double(xf))));
    e_cos = std::max(e_cos, std::fabs(FastMath::cos(xf) - std::cos(double(xf))));
  }
  EXPECT_LT(e_atan, 5e-5);
  EXPECT_LT(e_sin, 5e-4);
  EXPECT_LT(e_cos, 5e-4);
  EXPECT_NEAR(FastMath::atan(0.01f) / std::atan(0.01), 1.0, 1e-3);
}

TEST(RolloutMath, FastExpIsCloseEnoughForSoftCosts)
{
  for (double x = -20.0; x <= 3.0; x += 0.0007) {
    EXPECT_NEAR(FastMath::exp(static_cast<float>(x)) / std::exp(x), 1.0, 2.5e-3) << x;
  }
  EXPECT_FLOAT_EQ(FastMath::exp(-200.0f), 0.0f);
}

TEST(Rollout, EndPositionAt1p2sWithinQuarterMetreAtP95)
{
  const Errors e = compare(400, 30);
  report("1.2 s", e);
  EXPECT_EQ(e.non_finite, 0);
  EXPECT_LE(pct(e.pos, 0.95), 0.25);
  EXPECT_LE(pct(e.pos, 0.5), 0.02);
}

TEST(Rollout, LowGripStaysAccurate)
{
  TireParams slippery;
  slippery.mu *= 0.7;
  slippery.front.D *= 0.7;
  slippery.rear.D *= 0.7;
  const Errors e = compare(400, 30, slippery);
  report("1.2 s, grip 0.7", e);
  EXPECT_EQ(e.non_finite, 0);
  EXPECT_LE(pct(e.pos, 0.95), 0.30);
}

TEST(Rollout, StandstillStaysPut)
{
  const RolloutParamsF rp = makeRolloutParams(VehicleParams{}, TireParams{}, ActuatorParams{});
  RolloutStateF s{};
  for (int i = 0; i < 400; ++i) {rolloutStep<FastMath>(rp, s, 0.3f, 0.0f, 0.01f);}
  EXPECT_LT(std::hypot(s.x, s.y), 1e-3f);
  EXPECT_LT(std::fabs(s.yaw_rate), 1e-3f);
}
