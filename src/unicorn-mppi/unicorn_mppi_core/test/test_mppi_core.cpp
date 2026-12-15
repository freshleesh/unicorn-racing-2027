#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <deque>
#include <memory>
#include <random>
#include <utility>
#include <vector>
#include "synthetic_track.hpp"
#include "unicorn_mppi_core/driver.hpp"
#include "unicorn_mppi_core/latency.hpp"
#include "unicorn_mppi_core/optimizer.hpp"
#include "unicorn_mppi_core/prediction.hpp"
#include "vehicle_dynamics/single_track.hpp"

using namespace unicorn_mppi;
namespace vd = vehicle_dynamics;

namespace
{
std::shared_ptr<const Track> makeTrack() {return std::make_shared<Track>(stadium());}

struct Loop
{
  vd::VehicleParams vp;
  std::shared_ptr<const Track> track = makeTrack();
  Config config;
  Mppi mppi;
  vd::SingleTrack car{vp, vd::TireParams{}, vd::ActuatorParams{}};
  std::deque<std::pair<double, Command>> history;
  Command command;
  int index{0};
  double progress{0.0}, last_s{0.0}, worst_margin{1e9}, worst_clearance{1e9};
  int invalid{0};
  std::vector<Solution> sols;

  static Config small()
  {
    Config c;
    c.batch = 600;
    c.threads = 2;
    return c;
  }

  explicit Loop(const Config & c = small())
  : config(c), mppi(c, vd::makeRolloutParams(vd::VehicleParams{}, vd::TireParams{}, vd::ActuatorParams{}), track)
  {
    car.state.x = 1.0;
    car.state.y = -2.0;
    index = track->nearestIndex(1.0f, -2.0f);
    last_s = track->project(1.0f, -2.0f, 0.0f, index).s;
    mppi.reset(0.0f);
  }

  float commandAt(double t) const
  {
    float steer = 0.0f;
    for (const auto & h : history) {
      if (h.first <= t + 1e-9) {steer = h.second.steer;}
    }
    return steer;
  }

  void run(double seconds, const Environment & env = {}, bool continuing = false)
  {
    const int cycles = static_cast<int>(std::lround(seconds / 0.02));
    for (int n = 0; n < cycles; ++n) {
      const double now = car.state.time;
      vd::RolloutStateF s;
      s.x = car.state.x; s.y = car.state.y; s.yaw = car.state.yaw;
      s.vx = car.state.v.vx; s.vy = car.state.v.vy; s.yaw_rate = car.state.v.yaw_rate;
      s.steer = car.steering.angle(); s.wheel_speed = car.speed.speed();
      s.ax = car.state.ax_filtered;
      std::vector<float> before(mppi.delaySubsteps());
      for (size_t m = 0; m < before.size(); ++m) {
        before[m] = commandAt(now + m * mppi.substep() - 0.025);
      }
      mppi.shift(n == 0 && !continuing ? 0.0f : 0.02f);
      const auto f = track->project(s.x, s.y, s.yaw, index);
      index = f.index;
      const Solution sol = mppi.solve(s, index, before, command, env);
      sols.push_back(sol);
      if (!sol.valid) {++invalid; command.speed = 0.0f;} else {command = sol.command;}
      history.emplace_back(now, command);
      while (history.size() > 10) {history.pop_front();}
      for (int i = 0; i < 20; ++i) {car.step(command.steer, command.speed, 0.001);}

      const auto g = track->project(car.state.x, car.state.y, car.state.yaw, index);
      progress += track->arcDifference(g.s, static_cast<float>(last_s));
      last_s = g.s;
      for (float xc : {config.footprint.front, config.footprint.rear}) {
        for (float side : {-1.0f, 1.0f}) {
          const double dc = g.d + xc * std::sin(g.epsi) + side * config.footprint.half_width * std::cos(g.epsi);
          worst_margin = std::min({worst_margin, track->leftBound(g.s) - dc, track->rightBound(g.s) + dc});
        }
      }
      for (const auto & o : env.obstacles) {
        for (float offset : config.footprint.circle_offsets) {
          const double cx = car.state.x + offset * std::cos(car.state.yaw);
          const double cy = car.state.y + offset * std::sin(car.state.yaw);
          // 0.1216 = the real half width over the wheels, not the (larger) checking circle
          worst_clearance = std::min(worst_clearance, std::hypot(cx - o.x, cy - o.y) - o.radius - 0.1216);
        }
      }
    }
  }
};
}  // namespace

TEST(Track, ProjectionRoundTripsAndWraps)
{
  const auto t = makeTrack();
  EXPECT_NEAR(t->length(), 2 * 8.0 + 2 * M_PI * 2.0, 0.1);
  for (float s = 0.05f; s < t->length(); s += 0.37f) {
    for (float d : {-0.5f, 0.0f, 0.4f}) {
      float x, y, heading;
      t->toCartesian(s, d, x, y, heading);
      const auto f = t->project(x, y, heading + 0.2f, t->nearestIndex(x, y));
      EXPECT_NEAR(t->arcDifference(f.s, s), 0.0f, 0.03f);
      EXPECT_NEAR(f.d, d, 0.01f);
      EXPECT_NEAR(f.epsi, 0.2f, 0.06f);
    }
  }
  EXPECT_NEAR(t->arcDifference(0.1f, t->length() - 0.1f), 0.2f, 1e-4f);
}

TEST(Track, LocalProjectionFollowsFromAStaleHint)
{
  const auto t = makeTrack();
  float x, y, heading;
  t->toCartesian(3.0f, 0.1f, x, y, heading);
  // hint 0.8 m behind: one 40 ms model step at 10 m/s is 0.4 m
  const auto f = t->project(x, y, heading, t->project(0, -2, 0, 0).index + 22);
  EXPECT_NEAR(f.s, 3.0f, 0.03f);
}

// Against the truth the points were made from, with hints as stale as one 40 ms
// model step at 10 m/s.
TEST(Track, BlockProjectionFindsArcOffsetAndHeading)
{
  const auto t = makeTrack();
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> arc(0.0f, t->length()), side(-0.6f, 0.6f), jump(-0.4f, 0.4f);
  float x[64], y[64], yaw[64], s[64], d[64], e[64], true_s[64], true_d[64], offset[64];
  int index[64];
  for (int k = 0; k < 64; ++k) {
    true_s[k] = k < 4 ? t->wrapArc(0.03f * k - 0.05f) : arc(rng);   // include the wrap
    true_d[k] = side(rng);
    offset[k] = jump(rng);
    float heading;
    t->toCartesian(true_s[k], true_d[k], x[k], y[k], heading);
    yaw[k] = heading + offset[k];
    float hx, hy, hh;
    t->toCartesian(true_s[k] + jump(rng), 0.0f, hx, hy, hh);
    index[k] = t->nearestIndex(hx, hy);
  }
  t->projectBlock(64, x, y, yaw, index, s, d, e);
  for (int k = 0; k < 64; ++k) {
    EXPECT_NEAR(t->arcDifference(s[k], true_s[k]), 0.0f, 0.04f) << k;
    EXPECT_NEAR(d[k], true_d[k], 0.02f) << k;
    EXPECT_NEAR(e[k], offset[k], 0.05f) << k;
    EXPECT_NEAR(t->arcDifference(index[k] * t->spacing(), s[k]), 0.0f, 1.5f * t->spacing()) << k;
  }
}

TEST(Weighting, LowestCostDominatesAndEssCounts)
{
  std::vector<float> w;
  EXPECT_NEAR(nav2_derived::softmaxWeights({1.0f, 1.0f, 1.0f, 1.0f}, 1.0f, w), 4.0f, 1e-4f);
  const float ess = nav2_derived::softmaxWeights({0.0f, 100.0f, 100.0f}, 1.0f, w);
  EXPECT_NEAR(w[0], 1.0f, 1e-6f);
  EXPECT_NEAR(ess, 1.0f, 1e-4f);
}

TEST(Weighting, InformationTermPenalisesPushingFurtherAlongTheNominal)
{
  std::vector<float> cost(2, 0.0f);
  nav2_derived::addInformationCost(1.0f, 0.1f, {0.2f}, {0.3f, 0.1f}, cost);
  EXPECT_GT(cost[0], cost[1]);
  EXPECT_NEAR(cost[0], 1.0f / 0.01f * 0.2f * 0.1f, 1e-4f);
}

TEST(Smoothing, KeepsAQuadraticAndRemovesAlternatingNoise)
{
  std::vector<float> q(40), noisy(40);
  auto f = [](int i) {return 0.001f * i * i - 0.02f * i + 1.0f;};
  for (int i = 0; i < 40; ++i) {q[i] = f(i); noisy[i] = (i % 2 ? 0.1f : -0.1f);}
  nav2_derived::savitzkyGolay(q, {f(-4), f(-3), f(-2), f(-1)});
  for (int i = 0; i < 35; ++i) {EXPECT_NEAR(q[i], f(i), 1e-4f) << i;}
  nav2_derived::savitzkyGolay(noisy, {0, 0, 0, 0});
  for (int i = 8; i < 32; ++i) {EXPECT_LT(std::fabs(noisy[i]), 0.04f);}
}

TEST(Fallback, RetriesUpToTheLimitThenGivesUp)
{
  nav2_derived::Fallback f;
  EXPECT_TRUE(f.retry(true, 1));
  EXPECT_FALSE(f.retry(true, 1));
  EXPECT_FALSE(f.retry(false, 1));
  EXPECT_TRUE(f.retry(true, 1));
}

TEST(Shift, FractionalShiftInterpolatesAndHoldsTheEnd)
{
  std::vector<float> a{0, 1, 2, 3};
  shiftSequence(a, 0.5f);
  EXPECT_EQ(a, (std::vector<float>{0.5f, 1.5f, 2.5f, 3.0f}));
  std::vector<float> b{0, 1, 2, 3};
  shiftSequence(b, 1.0f);
  EXPECT_EQ(b, (std::vector<float>{1, 2, 3, 3}));
  std::vector<float> c{0, 1, 2, 3};
  shiftSequence(c, 9.0f);
  EXPECT_EQ(c, (std::vector<float>{3, 3, 3, 3}));
}

TEST(ClosedLoop, StartsFromStandstillAndLapsWithoutLeavingTheTrack)
{
  Loop loop;
  loop.run(14.0);
  std::printf("  progress %.1f m, worst corner margin %.3f m, v end %.2f\n",
    loop.progress, loop.worst_margin, loop.car.state.v.vx);
  EXPECT_EQ(loop.invalid, 0);
  EXPECT_GT(loop.progress, 2 * loop.track->length() * 0.9);
  EXPECT_GT(loop.worst_margin, 0.0);
}

TEST(ClosedLoop, ComesBackFromFarOffTheLine)
{
  Loop loop;
  loop.car.state.y = -2.0 + 0.45;
  loop.car.state.yaw = 0.35;
  loop.car.state.v.vx = 2.0;
  loop.car.speed.reset(2.0);
  loop.run(3.0);
  EXPECT_GT(loop.worst_margin, 0.0);
  const auto f = loop.track->project(loop.car.state.x, loop.car.state.y, loop.car.state.yaw, loop.index);
  EXPECT_LT(std::fabs(f.d), 0.35f);
}

// A localisation error of a few centimetres, or a brush with the wall, puts the
// outline past the bound. That must not make every sample "colliding" for ever.
TEST(ClosedLoop, AlreadyOverTheBoundStillGetsBack)
{
  Loop loop;
  loop.car.state.y = -2.0 + 0.73;
  loop.car.state.v.vx = 0.5;
  loop.car.speed.reset(0.5);
  loop.run(3.0);
  const auto f = loop.track->project(loop.car.state.x, loop.car.state.y, loop.car.state.yaw, loop.index);
  std::printf("  invalid cycles %d, final d %.2f, progress %.1f m\n", loop.invalid, f.d, loop.progress);
  EXPECT_LT(loop.invalid, 5);
  EXPECT_LT(std::fabs(f.d), 0.4f);
  EXPECT_GT(loop.progress, 2.0);
}

TEST(ClosedLoop, DrivesAroundAStaticObstacle)
{
  Loop loop;
  Environment env;
  env.obstacles.push_back({6.0f, -2.0f, 0.2f});
  loop.run(8.0, env);
  std::printf("  progress %.1f m, clearance %.3f m, margin %.3f m\n",
    loop.progress, loop.worst_clearance, loop.worst_margin);
  EXPECT_GT(loop.progress, 12.0);
  EXPECT_GT(loop.worst_clearance, 0.0);
  EXPECT_GT(loop.worst_margin, 0.0);
}

TEST(ClosedLoop, GoesAroundABigBoxOnTheLine)
{
  for (const float radius : {0.25f, 0.30f}) {
    Loop loop;
    Environment env;
    env.obstacles.push_back({6.0f, -2.0f, radius});
    loop.run(8.0, env);
    std::printf("  radius %.2f: progress %.1f m, clearance %.3f m, margin %.3f m\n",
      radius, loop.progress, loop.worst_clearance, loop.worst_margin);
    EXPECT_GT(loop.progress, 12.0) << radius;
    EXPECT_GT(loop.worst_clearance, 0.0) << radius;
    EXPECT_GT(loop.worst_margin, 0.0) << radius;
  }
}

TEST(ClosedLoop, DrivesOffWhenStandingAcrossTheTrack)
{
  const auto wide = std::make_shared<const Track>(stadium(8.0, 3.0, 1.6));
  for (double offset : {-0.5, 0.5}) {
    for (double yaw : {-1.2, -0.9, 0.9, 1.2}) {
      if (yaw * offset < 0) {continue;}
      Loop loop;
      loop.track = wide;
      loop.mppi.setTrack(wide);
      loop.car.state.x = 2.0;
      loop.car.state.y = -3.0 + offset;
      loop.car.state.yaw = yaw;
      loop.index = wide->nearestIndex(2.0f, static_cast<float>(-3.0 + offset));
      loop.last_s = wide->project(2.0f, static_cast<float>(-3.0 + offset), 0.0f, loop.index).s;
      loop.run(5.0);
      std::printf("  start d %+.1f heading %+.1f rad: progress %.1f m\n", offset, yaw, loop.progress);
      EXPECT_GT(loop.progress, 8.0) << "d " << offset << " heading " << yaw;
    }
  }
}

TEST(ClosedLoop, DoesNotCreepIntoAnObstacleItAlreadyOverlaps)
{
  Loop loop;
  loop.car.state.x = 5.0;
  Environment env;
  // front circle: CoG + 0.179, radius 0.14; this box overlaps it by about 0.08 m
  env.obstacles.push_back({5.0f + 0.179f + 0.14f + 0.35f - 0.08f, -2.0f, 0.35f});
  loop.run(6.0, env);
  std::printf("  moved %.3f m, final speed %.3f\n", loop.car.state.x - 5.0, loop.car.state.v.vx);
  EXPECT_LT(loop.car.state.x - 5.0, 0.03);
  EXPECT_LT(std::fabs(loop.car.state.v.vx), 0.02);
}

namespace
{
Environment wallAhead(double x)
{
  Environment env;
  // the front circle reaches x + 0.179 + 0.14; the wall's edge is 3 cm further
  for (float y = -3.9f; y <= -0.1f; y += 0.2f) {env.obstacles.push_back({static_cast<float>(x + 0.179 + 0.14 + 0.35 + 0.03), y, 0.35f});}
  return env;
}

void drivingAt(Loop & loop, double speed)
{
  loop.car.state.x = 5.0;
  loop.car.state.v.vx = speed;
  loop.car.speed.reset(speed);
  loop.command.speed = static_cast<float>(speed);
}
}  // namespace

TEST(Failure, KeepsThePlanThenSlowsAtALimitedRateAndComesBackWithoutAJump)
{
  Loop loop;
  drivingAt(loop, 3.0);
  loop.run(1.0);
  const float before = loop.command.speed;
  ASSERT_GT(before, 2.0f);
  loop.sols.clear();
  loop.mppi.config().fail_steps = 100;   // every sample counts as collided: a failure that lasts
  for (int n = 0; n < 60; ++n) {loop.run(0.02, {}, n > 0);}
  int hold = 0, decel = 0;
  float previous = before, steepest = 0.0f;
  for (const auto & s : loop.sols) {
    ASSERT_TRUE(s.valid);
    if (s.status == Status::kHold) {
      ++hold;
      EXPECT_GT(s.command.speed, 0.8f * before) << "the plan is not reset";
      EXPECT_EQ(decel, 0) << "hold comes before decel";
    }
    if (s.status == Status::kDecel) {
      if (++decel > 1) {steepest = std::max(steepest, previous - s.command.speed);}  // the first step lands on the measured speed
    }
    previous = s.command.speed;
  }
  EXPECT_NEAR(hold * 0.02, loop.config.hold_time, 0.06);
  EXPECT_GT(decel, 30);
  EXPECT_LE(steepest, loop.mppi.config().fail_decel * 0.02f * 1.05f);
  const float lowest = loop.sols.back().command.speed;
  EXPECT_LT(lowest, before - 0.5f);

  loop.mppi.config().fail_steps = 15;
  loop.sols.clear();
  loop.run(0.3, {}, true);
  ASSERT_FALSE(loop.sols.empty());
  EXPECT_EQ(loop.sols.back().status, Status::kOk);
  EXPECT_TRUE(loop.sols.back().fresh);
  EXPECT_LT(loop.sols.front().command.speed - lowest, 0.6f) << "the first fresh command starts from the ramp";
}

TEST(Smoothing, SlewLimitsBoundTheStepOfTheSpeedCommand)
{
  Config c = Loop::small();
  c.speed_slew_up = 3.0f;
  c.speed_slew_down = 6.0f;
  Loop loop(c);
  float last = 0.0f, up = 0.0f, down = 0.0f;
  for (int n = 0; n < 150; ++n) {
    loop.run(0.02, {}, n > 0);
    up = std::max(up, loop.command.speed - last);
    down = std::max(down, last - loop.command.speed);
    last = loop.command.speed;
  }
  EXPECT_LE(up, 3.0f * 0.02f + 1e-4f);
  EXPECT_LE(down, 6.0f * 0.02f + 1e-4f);
  EXPECT_GT(loop.car.state.v.vx, 1.0) << "it still drives";
}

TEST(Failure, RecoversWithoutASpeedDipAndTheOldBehaviourIsOneParameterAway)
{
  for (const bool keep : {true, false}) {
    Config c = Loop::small();
    c.keep_plan = keep;
    Loop loop(c);
    drivingAt(loop, 3.0);
    loop.run(1.0);
    const float before = loop.command.speed;
    loop.sols.clear();
    loop.run(0.08, wallAhead(loop.car.state.x));
    ASSERT_FALSE(loop.sols.empty());
    EXPECT_EQ(loop.sols.back().valid, keep);
    EXPECT_EQ(loop.sols.back().fresh, false);
    EXPECT_GT(loop.sols.back().command.speed, keep ? 0.8f * before : -1.0f);
    loop.sols.clear();
    loop.run(0.4);
    float lowest = 1e9f;
    for (const auto & s : loop.sols) {lowest = std::min(lowest, s.command.speed);}
    if (keep) {
      EXPECT_GT(lowest, 0.7f * before) << "no dip after the failed cycles";
      EXPECT_EQ(loop.sols.back().status, Status::kOk);
    } else {
      EXPECT_LT(lowest, 0.7f * before) << "the old behaviour restarts from a reduced plan";
    }
  }
}

TEST(ClosedLoop, AFullyBlockedTrackIsReportedInvalidAndStopsTheCar)
{
  Loop loop;
  loop.car.state.v.vx = 2.0;
  loop.car.speed.reset(2.0);
  Environment env;
  for (float y = -2.9f; y <= -1.1f; y += 0.2f) {env.obstacles.push_back({4.0f, y, 0.2f});}
  loop.run(4.0, env);
  EXPECT_LT(std::fabs(loop.car.state.v.vx), 0.3);
  EXPECT_LT(loop.car.state.x, 4.0);
}

TEST(ClosedLoop, PassesASlowOpponentWithoutTouching)
{
  const char * range = std::getenv("TEST_PASS_RANGE");
  Config config = Loop::small();
  if (range) {config.weights.pass_range = std::stof(range);}
  Loop loop(config);
  loop.track = std::make_shared<const Track>(stadium(8.0, 2.0, 1.0));
  loop.mppi.setTrack(loop.track);
  double opp_s = 5.0;
  const double opp_v = 1.5;
  double worst_q = 1e9;
  const PredictionConfig pc;
  for (int n = 0; n < 1000; ++n) {
    Environment env;
    TrackedOpponent tracked{true, loop.track->wrapArc(opp_s), 0.0f, static_cast<float>(opp_v), 0.0f};
    predictOpponent(pc, *loop.track, loop.config.horizon, loop.config.dt, tracked, GpPrediction{}, env.opponent);
    loop.run(0.02, env);
    opp_s += opp_v * 0.02;
    const auto f = loop.track->project(loop.car.state.x, loop.car.state.y, loop.car.state.yaw, loop.index);
    const double ds = loop.track->arcDifference(f.s, loop.track->wrapArc(opp_s));
    const double dd = f.d;
    worst_q = std::min(worst_q, std::max(std::fabs(ds) / 0.58, std::fabs(dd) / 0.2432));
  }
  std::printf("  progress %.1f m vs opponent %.1f m, closest %.2f (>1 = no overlap)\n",
    loop.progress, opp_v * 20.0, worst_q);
  EXPECT_GT(worst_q, 1.0);
  EXPECT_GT(loop.worst_margin, 0.0);
  EXPECT_GT(loop.progress, opp_v * 20.0 + 4.0 + 1.0);
}

TEST(Solve, SteeringNoiseGrowsWhenSlowAndOnlyThen)
{
  const auto t = makeTrack();
  auto spread = [&t](float speed) {
      Config c = Loop::small();
      Mppi mppi(c, vd::makeRolloutParams(vd::VehicleParams{}, vd::TireParams{}, vd::ActuatorParams{}), t);
      mppi.reset(speed);
      vd::RolloutStateF start{};
      start.x = 1.0f; start.y = -2.0f; start.vx = speed; start.wheel_speed = speed;
      const std::vector<float> history(mppi.delaySubsteps(), 0.0f);
      mppi.solve(start, t->nearestIndex(start.x, start.y), history, Command{}, Environment{});
      const Rollouts & r = mppi.rollouts();
      double sum = 0.0;
      for (int k = 2; k < r.batch; ++k) {sum += r.steer_cmd[r.at(0, k)] * r.steer_cmd[r.at(0, k)];}
      return std::sqrt(sum / (r.batch - 2));
    };
  const double sigma = Config{}.sigma_steer;
  EXPECT_NEAR(spread(5.0f), sigma, 0.15 * sigma);
  EXPECT_NEAR(spread(2.0f), sigma, 0.15 * sigma);
  EXPECT_NEAR(spread(1.0f), 2.0 * sigma, 0.3 * sigma);
  EXPECT_NEAR(spread(0.0f), 3.0 * sigma, 0.45 * sigma);
}

TEST(Solve, SameSeedGivesTheSameCommandOnAnyThreadCount)
{
  Command out[2];
  for (int i = 0; i < 2; ++i) {
    Config c = Loop::small();
    c.threads = i == 0 ? 1 : 4;
    Loop loop(c);
    loop.run(0.5);
    out[i] = loop.command;
  }
  EXPECT_FLOAT_EQ(out[0].steer, out[1].steer);
  EXPECT_FLOAT_EQ(out[0].speed, out[1].speed);
}

TEST(LaneReference, MovesOneWayAroundABlockingBoxAndNowhereElse)
{
  const auto t = makeTrack();
  Config c;
  c.weights.lane_lead = 4.0f;
  c.weights.lane_hold = 1.0f;
  Environment env;
  std::vector<float> lane;
  const Frenet start = t->project(1.0f, -2.0f, 0.0f, t->nearestIndex(1.0f, -2.0f));
  auto at = [&](float s) {return lane[static_cast<int>(t->wrapArc(s) / t->spacing())];};
  env.obstacles = {{6.0f, -2.0f, 0.2f}};
  buildLaneReference(c, *t, env, start, lane);
  const float box_s = t->project(6.0f, -2.0f, 0.0f, t->nearestIndex(6.0f, -2.0f)).s;
  EXPECT_NEAR(std::fabs(at(box_s)), 0.2f + c.footprint.half_width + c.weights.lane_margin, 1e-3f);
  EXPECT_FLOAT_EQ(at(box_s - 0.5f), at(box_s));
  EXPECT_NEAR(std::fabs(at(box_s - 2.5f)), std::fabs(at(box_s)) / 2.0f, 0.03f);
  EXPECT_FLOAT_EQ(at(box_s - 4.5f), 0.0f);
  EXPECT_FLOAT_EQ(at(box_s + 1.5f), 0.0f);
  env.obstacles = {{6.0f, -1.8f, 0.2f}};
  buildLaneReference(c, *t, env, start, lane);
  EXPECT_LT(at(t->project(6.0f, -1.8f, 0.0f, t->nearestIndex(6.0f, -1.8f)).s), 0.0f);
  env.obstacles = {{6.0f, -1.35f, 0.2f}};
  buildLaneReference(c, *t, env, start, lane);
  for (float v : lane) {EXPECT_FLOAT_EQ(v, 0.0f);}
}

TEST(LaneReference, MovesAroundASlowOpponentKeepsItsSideAndIgnoresAFastOne)
{
  const auto t = makeTrack();
  Config c;
  PredictionConfig pc;
  const Frenet start = t->project(1.0f, -2.0f, 0.0f, t->nearestIndex(1.0f, -2.0f));
  const float opp_s = t->wrapArc(start.s + 3.0f);
  int side = 0;
  auto lane = [&](float vs, float d) {
      Environment env;
      const TrackedOpponent tracked{true, opp_s, d, vs, 0.0f};
      predictOpponent(pc, *t, c.horizon, c.dt, tracked, GpPrediction{}, env.opponent);
      std::vector<float> out;
      buildLaneReference(c, *t, env, start, out, &side);
      return out[static_cast<int>(opp_s / t->spacing())];
    };
  const float need = pc.half_width + c.weights.lane_margin;
  const float chosen = lane(1.0f, 0.0f);
  EXPECT_GT(std::fabs(chosen), need - 1e-3f);
  const float after = lane(1.0f, 0.05f * (chosen > 0 ? 1.0f : -1.0f));
  EXPECT_GT(after * chosen, 0.0f);
  EXPECT_FLOAT_EQ(lane(5.0f, 0.0f), 0.0f);
  EXPECT_EQ(side, 0);
  EXPECT_FLOAT_EQ(lane(1.0f, 1.0f), 0.0f);
}

TEST(Latency, HistoryIsAZeroOrderHold)
{
  CommandHistory h;
  EXPECT_FLOAT_EQ(h.at(5.0).speed, 0.0f);
  h.add(1.0, {0.1f, 2.0f});
  h.add(1.1, {0.2f, 3.0f});
  EXPECT_FLOAT_EQ(h.at(0.5).speed, 2.0f);
  EXPECT_FLOAT_EQ(h.at(1.05).steer, 0.1f);
  EXPECT_FLOAT_EQ(h.at(1.1).steer, 0.2f);
  h.add(1.06, {0.3f, 4.0f});
  EXPECT_FLOAT_EQ(h.at(1.2).steer, 0.3f);
  for (int i = 0; i < 1000; ++i) {h.add(2.0 + 0.02 * i, {0.0f, 1.0f});}
  EXPECT_LT(h.size(), 200u);
}

TEST(Latency, PredictingForwardMatchesTheCarThatGetsTheSameCommands)
{
  const vd::VehicleParams vp;
  const vd::ActuatorParams ap;
  const auto params = vd::makeRolloutParams(vp, vd::TireParams{}, ap);
  vd::SingleTrack car(vp, vd::TireParams{}, ap);
  car.state.v.vx = 3.0;
  car.speed.reset(3.0);
  CommandHistory history;
  auto commandAt = [](double t) {
      return Command{static_cast<float>(0.2 * std::sin(6.0 * t)), static_cast<float>(3.0 + std::sin(4.0 * t))};
    };
  for (int i = 0; i < 200; ++i) {history.add(0.001 * (20 * (i / 4)), commandAt(0.001 * (20 * (i / 4))));}
  vd::RolloutStateF at_300;
  for (int i = 0; i < 400; ++i) {
    if (i == 300) {
      at_300.x = car.state.x; at_300.y = car.state.y; at_300.yaw = car.state.yaw;
      at_300.vx = car.state.v.vx; at_300.vy = car.state.v.vy; at_300.yaw_rate = car.state.v.yaw_rate;
      at_300.steer = car.steering.angle(); at_300.wheel_speed = car.speed.speed();
      at_300.ax = car.state.ax_filtered;
    }
    const Command c = history.at(i * 0.001);
    car.step(c.steer, c.speed, 0.001);
  }
  const auto predicted = predictState(params, at_300, 0.300, 0.400, history);
  EXPECT_NEAR(predicted.x, car.state.x, 0.005);
  EXPECT_NEAR(predicted.y, car.state.y, 0.005);
  EXPECT_NEAR(predicted.yaw_rate, car.state.v.yaw_rate, 0.08);
  EXPECT_NEAR(predicted.steer, car.steering.angle(), 0.01);
  const auto before = delayedSteer(history, 0.4, 3, 0.01f, 0.025f);
  ASSERT_EQ(before.size(), 3u);
  EXPECT_FLOAT_EQ(before[0], history.at(0.375).steer);
  EXPECT_FLOAT_EQ(before[2], history.at(0.395).steer);
}

TEST(Driver, LapsWithTwentyMillisecondsOfCommandDelay)
{
  const vd::VehicleParams vp;
  const vd::ActuatorParams ap;
  const auto track = makeTrack();
  MppiDriver driver(Loop::small(), vd::makeRolloutParams(vp, vd::TireParams{}, ap), track);
  vd::SingleTrack car(vp, vd::TireParams{}, ap);
  car.state.x = 1.0;
  car.state.y = -2.0;
  const double delay = 0.02;
  std::deque<std::pair<double, Command>> in_flight;
  Command at_car;
  double progress = 0.0, last_s = 0.0, margin = 1e9;
  int hint = track->nearestIndex(1.0f, -2.0f), invalid = 0;
  last_s = track->project(1.0f, -2.0f, 0.0f, hint).s;
  for (int ms = 0; ms < 14000; ++ms) {
    const double t = ms * 0.001;
    if (ms % 20 == 0) {
      Measurement m;
      m.time = t;
      m.x = car.state.x; m.y = car.state.y; m.yaw = car.state.yaw;
      m.vx = car.state.v.vx; m.vy = car.state.v.vy; m.yaw_rate = car.state.v.yaw_rate;
      m.wheel_speed = car.speed.speed();
      const auto cycle = driver.cycle(t, delay, m, Environment{});
      invalid += cycle.solution.valid ? 0 : 1;
      driver.commandSent(cycle.apply_time, cycle.solution.command);
      in_flight.emplace_back(cycle.apply_time, cycle.solution.command);
    }
    while (!in_flight.empty() && in_flight.front().first <= t + 1e-9) {
      at_car = in_flight.front().second;
      in_flight.pop_front();
    }
    car.step(at_car.steer, at_car.speed, 0.001);
    if (ms % 20 == 19) {
      const auto f = track->project(car.state.x, car.state.y, car.state.yaw, hint);
      hint = f.index;
      progress += track->arcDifference(f.s, static_cast<float>(last_s));
      last_s = f.s;
      for (float xc : {0.284f, -0.296f}) {
        const double dc = f.d + xc * std::sin(f.epsi);
        margin = std::min(margin, 0.8 - std::fabs(dc) - 0.1216 * std::cos(f.epsi));
      }
    }
  }
  std::printf("  progress %.1f m, margin %.3f m, invalid %d\n", progress, margin, invalid);
  EXPECT_EQ(invalid, 0);
  EXPECT_GT(progress, 2 * track->length() * 0.9);
  EXPECT_GT(margin, 0.0);
}

TEST(Prediction, FallbackMovesAlongTheTrackAndGrows)
{
  const auto t = makeTrack();
  PredictionConfig pc;
  OpponentPrediction p;
  const TrackedOpponent tracked{true, t->length() - 0.5f, 0.3f, 2.0f, 0.1f};
  EXPECT_EQ(predictOpponent(pc, *t, 40, 0.04f, tracked, GpPrediction{}, p), PredictionSource::kFallback);
  ASSERT_EQ(p.s.size(), 40u);
  EXPECT_NEAR(p.s[39], std::fmod(t->length() - 0.5f + 2.0f * (0.1f + 1.6f), t->length()), 1e-3f);
  EXPECT_LT(p.d[39], 0.3f);
  EXPECT_GT(p.d[39], 0.1f);
  EXPECT_GT(p.half_length[39], p.half_length[0]);
}

TEST(Prediction, FreshGpIsUsedAtTheRightTimeAndStaleGpIsNot)
{
  const auto t = makeTrack();
  PredictionConfig pc;
  GpPrediction gp;
  gp.valid = true;
  gp.age = 0.1f;
  for (int i = 0; i < 200; ++i) {gp.s.push_back(2.0f + 3.0f * 0.02f * i); gp.d.push_back(0.2f);}
  const TrackedOpponent tracked{true, 2.3f, 0.2f, 3.0f, 0.0f};
  OpponentPrediction p;
  EXPECT_EQ(predictOpponent(pc, *t, 40, 0.04f, tracked, gp, p), PredictionSource::kGp);
  EXPECT_NEAR(p.s[0], 2.0f + 3.0f * 0.14f, 1e-3f);
  gp.age = 0.5f;
  EXPECT_EQ(predictOpponent(pc, *t, 40, 0.04f, tracked, gp, p), PredictionSource::kFallback);
  EXPECT_EQ(predictOpponent(pc, *t, 40, 0.04f, TrackedOpponent{}, GpPrediction{}, p), PredictionSource::kNone);
  EXPECT_FALSE(p.valid);
}

TEST(OpponentMemory, KeepsASeenOpponentThroughADropoutAndThenForgets)
{
  const auto t = makeTrack();
  PredictionConfig c;
  OpponentMemory memory(c);
  EXPECT_FALSE(memory.at(0.0).valid);
  for (int i = 0; i <= 40; ++i) {                  // 1 s of frames at 40 Hz, 2 m/s
    memory.observe(0.025 * i, 3.0f + 0.05f * i, 0.2f, 2.0f, *t);
  }
  const TrackedOpponent now = memory.at(1.02);
  ASSERT_TRUE(now.valid);
  EXPECT_NEAR(now.s + now.vs * now.age, 5.04f, 0.02f);
  const TrackedOpponent later = memory.at(1.8);    // 0.8 s without a frame
  ASSERT_TRUE(later.valid);
  EXPECT_NEAR(later.s + later.vs * later.age, 6.6f, 0.05f);
  EXPECT_NEAR(later.d, 0.2f, 1e-5f);
  EXPECT_FALSE(memory.at(1.0 + c.max_track_age + 0.05).valid);
}

TEST(OpponentMemory, OneWildSpeedEstimateDoesNotThrowThePredictionAhead)
{
  const auto t = makeTrack();
  OpponentMemory memory{PredictionConfig{}};
  for (int i = 0; i < 40; ++i) {memory.observe(0.025 * i, 3.0f + 0.05f * i, 0.0f, 2.0f, *t);}
  memory.observe(1.0, 5.0f, 0.0f, 4.0f, *t);
  EXPECT_LT(memory.at(1.5).vs, 2.4f);
  // another car far away: start afresh with its speed, do not blend
  memory.observe(1.025, t->wrapArc(15.0f), 0.0f, 1.0f, *t);
  EXPECT_NEAR(memory.at(1.03).vs, 1.0f, 1e-5f);
}

TEST(OpponentMemory, DoesNotHoldOnToSomethingThatIsNotMoving)
{
  const auto t = makeTrack();
  const PredictionConfig c;
  OpponentMemory memory(c);
  for (int i = 0; i < 10; ++i) {memory.observe(0.025 * i, 3.0f, 0.2f, 0.16f, *t);}
  EXPECT_TRUE(memory.at(0.225 + 0.05).valid);       // the next frame is simply late
  EXPECT_FALSE(memory.at(0.225 + 0.3).valid);
}

TEST(Prediction, AnOlderObservationGivesABiggerEllipse)
{
  const auto t = makeTrack();
  const PredictionConfig c;
  OpponentPrediction fresh, stale;
  predictOpponent(c, *t, 40, 0.04f, TrackedOpponent{true, 3.0f, 0.0f, 2.0f, 0.05f}, GpPrediction{}, fresh);
  predictOpponent(c, *t, 40, 0.04f, TrackedOpponent{true, 3.0f, 0.0f, 2.0f, 0.8f}, GpPrediction{}, stale);
  EXPECT_GT(stale.half_length[0], fresh.half_length[0] + 0.1f);
}

TEST(Prediction, OnlyAMovingOpponentReplacesTheStaticObstacleUnderIt)
{
  const auto t = makeTrack();
  PredictionConfig c;
  float x, y, heading;
  t->toCartesian(6.0f, 0.1f, x, y, heading);
  auto left = [&](float vs) {
      const TrackedOpponent tracked{true, 6.0f, 0.1f, vs, 0.0f};
      OpponentPrediction opponent;
      predictOpponent(c, *t, 40, 0.04f, tracked, GpPrediction{}, opponent);
      std::vector<CircleObstacle> list{{x, y, 0.2f}, {x + 3.0f, y, 0.2f}};
      removeOpponentDuplicates(c, *t, tracked, opponent, list);
      return list.size();
    };
  EXPECT_EQ(left(2.0f), 1u);
  EXPECT_EQ(left(0.2f), 2u);
  EXPECT_EQ(left(-0.2f), 2u);
}

TEST(ObstacleFilter, NeedsRepeatedDetectionsRejectsWallsAndForgets)
{
  const auto t = makeTrack();
  StaticObstacleFilter f;
  const DetectedObstacle real{4.0f, -2.0f, 0.3f};
  const DetectedObstacle on_wall{4.0f, -2.75f, 0.2f};
  for (int i = 0; i < 4; ++i) {f.update(0.025 * i, {real, on_wall}, *t);}
  EXPECT_TRUE(f.confirmed(0.2).empty());
  f.update(0.2, {real, on_wall}, *t);
  ASSERT_EQ(f.confirmed(0.2).size(), 1u);
  EXPECT_NEAR(f.confirmed(0.2)[0].radius, 0.20f, 1e-4f);
  EXPECT_EQ(f.confirmed(2.9).size(), 1u);
  EXPECT_TRUE(f.confirmed(3.5).empty());
}

TEST(ObstacleFilter, SparseFlickerNeverConfirms)
{
  const auto t = makeTrack();
  StaticObstacleFilter f;
  for (int i = 0; i < 40; ++i) {f.update(0.4 * i, {{4.0f, -2.0f, 0.3f}}, *t);}
  EXPECT_TRUE(f.confirmed(16.0).empty());
}

TEST(Raceline, LoadsNamedColumnsAndDropsTheRepeatedClosingPoint)
{
  const std::string path = ::testing::TempDir() + "raceline_test.csv";
  {
    std::ofstream f(path);
    f << "s_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,ax_mps2,d_left,d_right\n"
      << "0.0,0.0,0.0,0.0,0.0,3.0,0.0,0.7,0.4\n"
      << "1.0,1.0,0.0,0.0,0.0,3.5,0.0,0.6,0.5\n"
      << "2.0,1.0,1.0,0.0,0.0,2.5,0.0,0.6,0.5\n"
      << "3.0,0.0,0.0,0.0,0.0,3.0,0.0,0.7,0.4\n";
  }
  const auto line = loadRacelineCsv(path);
  ASSERT_EQ(line.size(), 3u);
  EXPECT_DOUBLE_EQ(line[1].x, 1.0);
  EXPECT_DOUBLE_EQ(line[1].speed, 3.5);
  EXPECT_DOUBLE_EQ(line[0].d_left, 0.7);
  EXPECT_DOUBLE_EQ(line[0].d_right, 0.4);
  EXPECT_THROW(loadRacelineCsv(path + ".missing"), std::runtime_error);
}

// Same input as the old stack's core (built from its sources), compared bit for bit when it was written.
TEST(Equivalence, ClosedLoopWithAnObstacleMatchesTheOldStack)
{
  Config c;
  c.batch = 600;
  c.threads = 1;
  c.seed = 7;
  c.keep_plan = false;
  c.speed_slew_up = c.speed_slew_down = 0.0f;
  Loop loop(c);
  Environment env;
  env.obstacles.push_back({4.0f, -2.0f, 0.2f});
  const double golden[6][6] = {
    {1.36524844, -1.95341661, 0.148458222, 1.680319, 0.135346845, 2.98010421},
    {2.99293, -1.5575096, 0.13743523, 4.77859302, -0.115865551, 5.44267654},
    {5.5205766, -1.73804481, -0.215914307, 5.16548629, 0.0481781922, 5.13843346},
    {7.8965372, -1.92954112, 0.196858888, 3.90581722, 0.0903909728, 3.6014297},
    {9.44920026, -1.08919102, 0.974466057, 3.5879155, 0.230638191, 3.59235072},
    {9.63567589, 0.630859635, 2.01894764, 3.65831663, 0.185130298, 3.78220463}};
  for (const auto & row : golden) {
    loop.run(0.5, env);
    EXPECT_NEAR(loop.car.state.x, row[0], 1e-4);
    EXPECT_NEAR(loop.car.state.y, row[1], 1e-4);
    EXPECT_NEAR(loop.car.state.yaw, row[2], 1e-4);
    EXPECT_NEAR(loop.car.state.v.vx, row[3], 1e-4);
    EXPECT_NEAR(loop.command.steer, row[4], 1e-4);
    EXPECT_NEAR(loop.command.speed, row[5], 1e-4);
  }
}
