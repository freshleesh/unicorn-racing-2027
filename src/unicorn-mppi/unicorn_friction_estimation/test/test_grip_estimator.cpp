#include <gtest/gtest.h>
#include <cmath>
#include <cstdio>
#include <random>
#include "unicorn_friction_estimation/grip_estimator.hpp"
#include "vehicle_dynamics/single_track.hpp"

namespace vd = vehicle_dynamics;
using unicorn_friction_estimation::GripEstimator;
using unicorn_friction_estimation::Sample;

namespace
{
vd::TireParams scaled(double grip, double cornering)
{
  vd::TireParams t;
  t.mu *= grip;
  t.front.D *= grip; t.rear.D *= grip;
  t.front.B *= cornering / grip; t.rear.B *= cornering / grip;
  return t;
}

double weave(
  GripEstimator & estimator, double grip, double cornering, double speed, double amplitude,
  double seconds, unsigned seed = 1)
{
  const vd::VehicleParams vp;
  vd::SingleTrack car(vp, scaled(grip, cornering), vd::ActuatorParams{});
  car.state.v.vx = speed;
  car.speed.reset(speed);
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  double previous_r = 0.0, peak = 0.0;
  for (int ms = 0; ms < static_cast<int>(seconds * 1000); ++ms) {
    const double t = ms * 0.001;
    const double steer = amplitude * std::sin(2.0 * M_PI * t / 2.5) *
      (0.6 + 0.4 * std::sin(2.0 * M_PI * t / 7.1));
    const auto & f = car.step(steer, speed, 0.001);
    if (ms % 20 == 19) {
      Sample s;
      s.vx = car.state.v.vx + 0.02 * noise(rng);
      s.vy = car.state.v.vy + 0.02 * noise(rng);
      s.yaw_rate = car.state.v.yaw_rate + 0.02 * noise(rng);
      s.steer = car.steering.angle();
      s.ax = f.fx / vp.m;
      s.ay = f.fy / vp.m + 0.3 * noise(rng);
      s.yaw_accel = (car.state.v.yaw_rate - previous_r) / 0.02 + 0.8 * noise(rng);
      s.wheel_speed = car.speed.speed();
      previous_r = car.state.v.yaw_rate;
      estimator.update(s);
      peak = std::max(peak, std::fabs(f.fy / vp.m));
    }
  }
  return peak;
}

GripEstimator make()
{
  return GripEstimator(vd::VehicleParams{}, vd::TireParams{}, GripEstimator::Config{});
}
}  // namespace

TEST(GripEstimator, StartsAtNominalAndSaysItDoesNotKnow)
{
  const auto e = make().estimate();
  EXPECT_NEAR(e.grip, 1.0, 0.02);
  EXPECT_NEAR(e.cornering, 1.0, 0.02);
  EXPECT_GT(e.grip_std, 0.1);
  EXPECT_EQ(e.samples, 0);
}

TEST(GripEstimator, FindsLowGripFromHardDriving)
{
  auto est = make();
  const double peak = weave(est, 0.7, 1.0, 5.0, 0.25, 10.0);
  const auto e = est.estimate();
  std::printf("  peak a_y %.1f, grip %.3f +- %.3f, cornering %.3f\n", peak, e.grip, e.grip_std, e.cornering);
  EXPECT_NEAR(e.grip, 0.7, 0.06);
  EXPECT_NEAR(e.cornering, 1.0, 0.1);
}

TEST(GripEstimator, DoesNotInventLowGripOnTheNominalCar)
{
  auto est = make();
  weave(est, 1.0, 1.0, 5.0, 0.2, 10.0);
  const auto e = est.estimate();
  std::printf("  grip %.3f +- %.3f, cornering %.3f\n", e.grip, e.grip_std, e.cornering);
  EXPECT_NEAR(e.grip, 1.0, 0.07);
  EXPECT_NEAR(e.cornering, 1.0, 0.07);
}

TEST(GripEstimator, TellsStiffnessFromGrip)
{
  auto est = make();
  weave(est, 1.0, 0.75, 5.0, 0.2, 12.0);
  const auto e = est.estimate();
  std::printf("  grip %.3f +- %.3f, cornering %.3f +- %.3f\n", e.grip, e.grip_std, e.cornering, e.cornering_std);
  EXPECT_NEAR(e.cornering, 0.75, 0.08);
  EXPECT_GT(e.grip, 0.85);
}

TEST(GripEstimator, GentleDrivingDoesNotMoveGrip)
{
  auto est = make();
  weave(est, 0.7, 1.0, 2.0, 0.06, 20.0);     // a_y below about 1 m/s^2
  const auto e = est.estimate();
  std::printf("  grip %.3f +- %.3f after %d samples\n", e.grip, e.grip_std, e.samples);
  EXPECT_GT(e.grip, 0.85);
}

TEST(GripEstimator, FollowsAChangeWhileDriving)
{
  auto est = make();
  weave(est, 1.0, 1.0, 5.0, 0.22, 10.0, 1);
  EXPECT_GT(est.estimate().grip, 0.9);
  weave(est, 0.7, 1.0, 5.0, 0.22, 10.0, 2);
  const auto e = est.estimate();
  std::printf("  after the change: grip %.3f\n", e.grip);
  EXPECT_NEAR(e.grip, 0.7, 0.08);
}

TEST(GripEstimator, TheDataAloneFindTheTruePeakAtLowAndNominalGrip)
{
  GripEstimator::Config config;
  config.grip_prior_std = 10.0;
  config.cornering_prior_std = 10.0;
  config.forget = 1.0;
  for (const double truth : {0.7, 1.0}) {
    GripEstimator est(vd::VehicleParams{}, vd::TireParams{}, config);
    weave(est, truth, 1.0, 5.0, truth < 0.9 ? 0.22 : 0.30, 30.0);
    const auto e = est.estimate();
    std::printf("  truth %.2f: grip %.3f +- %.3f, cornering %.3f\n", truth, e.grip, e.grip_std, e.cornering);
    EXPECT_NEAR(e.grip, truth, 0.02);
  }
}

// without a wheel speed only the lateral forces can be modelled: biased, but a low
// grip is still seen
TEST(GripEstimator, StillSeesLowGripWithoutAWheelSpeed)
{
  auto est = make();
  const vd::VehicleParams vp;
  vd::SingleTrack car(vp, scaled(0.7, 1.0), vd::ActuatorParams{});
  car.state.v.vx = 5.0;
  car.speed.reset(5.0);
  double previous_r = 0.0;
  for (int ms = 0; ms < 10000; ++ms) {
    const double t = ms * 0.001;
    const auto & f = car.step(0.25 * std::sin(2.0 * M_PI * t / 2.5), 5.0, 0.001);
    if (ms % 20 == 19) {
      Sample s;
      s.vx = car.state.v.vx; s.vy = car.state.v.vy; s.yaw_rate = car.state.v.yaw_rate;
      s.steer = car.steering.angle(); s.ax = f.fx / vp.m; s.ay = f.fy / vp.m;
      s.yaw_accel = (car.state.v.yaw_rate - previous_r) / 0.02;
      previous_r = car.state.v.yaw_rate;
      est.update(s);
    }
  }
  std::printf("  without wheel speed: grip %.3f (true 0.7)\n", est.estimate().grip);
  EXPECT_LT(est.estimate().grip, 0.85);
}
