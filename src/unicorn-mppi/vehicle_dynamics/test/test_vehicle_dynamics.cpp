#include <gtest/gtest.h>
#include <cmath>
#include <string>
#include "vehicle_dynamics/single_track.hpp"

using namespace vehicle_dynamics;

namespace
{
constexpr double kDt = 0.001;

SingleTrack makeCar() { return SingleTrack(VehicleParams{}, TireParams{}, ActuatorParams{}); }

void run(SingleTrack & car, double steer, double speed, double seconds, double dt = kDt)
{
  const int n = static_cast<int>(std::round(seconds / dt));
  for (int i = 0; i < n; ++i) {car.step(steer, speed, dt);}
}
}  // namespace

TEST(Tire, ZeroSlipZeroForceAndOddSymmetry)
{
  const TireParams t;
  EXPECT_DOUBLE_EQ(magicFormulaLateral(t.front, 0.0), 0.0);
  for (double a : {0.05, 0.2, 0.6, 1.2}) {
    EXPECT_NEAR(magicFormulaLateral(t.front, a), -magicFormulaLateral(t.front, -a), 1e-12);
    EXPECT_LT(magicFormulaLateral(t.front, a), 0.0);
  }
}

TEST(Tire, SlopeIsBcdPeakIsDAndFallsAfterPeak)
{
  const TireParams t;
  const double eps = 1e-6;
  EXPECT_NEAR(-magicFormulaLateral(t.rear, eps) / eps, t.rear.B * t.rear.C * t.rear.D, 1e-4);
  double peak = 0.0, peak_at = 0.0;
  for (double a = 0.0; a < 1.5; a += 1e-3) {
    const double f = -magicFormulaLateral(t.front, a);
    if (f > peak) {peak = f; peak_at = a;}
  }
  EXPECT_NEAR(peak, t.front.D, 1e-5);
  EXPECT_NEAR(peak_at, std::tan(M_PI / (2 * t.front.C)) / t.front.B, 2e-3);
  // falls monotonically after the peak (what Gazebo's WheelSlip cannot do), towards
  // sin(C pi/2). With C = 1.5 the drop is gentle: still 90 % of the peak at 1.4 rad.
  double last = peak;
  for (double a = peak_at + 0.01; a < 3.0; a += 0.05) {
    const double f = -magicFormulaLateral(t.front, a);
    EXPECT_LT(f, last);
    last = f;
  }
  EXPECT_NEAR(
    -magicFormulaLateral(t.front, 1e6) / peak, std::sin(t.front.C * M_PI / 2.0), 1e-4);
}

TEST(Load, ConservesWeightAndShiftsRearUnderAcceleration)
{
  const VehicleParams p;
  const auto rest = axleLoads(p, 0.0);
  EXPECT_NEAR(rest.front, p.m * p.g * p.lr / p.wheelbase(), 1e-9);
  for (double ax : {-9.0, -3.0, 0.0, 4.0, 9.0, 1000.0, -1000.0}) {
    const auto l = axleLoads(p, ax);
    EXPECT_NEAR(l.front + l.rear, p.m * p.g, 1e-9);
    EXPECT_GE(l.front, 0.0);
    EXPECT_GE(l.rear, 0.0);
  }
  EXPECT_GT(axleLoads(p, 5.0).rear, rest.rear);
  EXPECT_NEAR(axleLoads(p, 5.0).rear - rest.rear, p.m * 5.0 * p.h / p.wheelbase(), 1e-9);
}

TEST(Friction, CircleLimitsMagnitudeAndKeepsDirection)
{
  double fx = 30.0, fy = 40.0;
  applyFrictionCircle(10.0, fx, fy);
  EXPECT_NEAR(std::hypot(fx, fy), 10.0, 1e-12);
  EXPECT_NEAR(fy / fx, 4.0 / 3.0, 1e-12);
  const VehicleParams p;
  const TireParams t;
  const auto f = computeForces(p, t, {5.0, 0.8, 3.0}, 0.3, 0.0, -8.0);
  for (const auto & a : {f.front, f.rear}) {EXPECT_LE(std::hypot(a.fx, a.fy), t.mu * a.fz + 1e-9);}
}

TEST(Blend, WeightLimitsAndForceContinuity)
{
  const TireParams t;
  EXPECT_DOUBLE_EQ(dynamicWeight(t, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(dynamicWeight(t, t.blend_v_low), 0.0);
  EXPECT_DOUBLE_EQ(dynamicWeight(t, t.blend_v_high), 1.0);
  const VehicleParams p;
  double prev = computeForces(p, t, {0.0, 0.001, 0.0}, 0.2, 0.0, 0.0).fy;
  for (double vx = 0.001; vx < 1.0; vx += 0.001) {
    const double fy = computeForces(p, t, {vx, 0.001, 0.0}, 0.2, vx, 0.0).fy;
    EXPECT_LT(std::abs(fy - prev), 0.6) << "jump at vx=" << vx;
    prev = fy;
  }
}

TEST(Actuator, SteeringDelayRateLimitAndLag)
{
  const VehicleParams p;
  ActuatorParams a;
  SteeringActuator s;
  s.command(0.0, 0.4);
  double t = 0.0;
  while (t < a.steer_delay - 1e-9) {EXPECT_DOUBLE_EQ(s.step(p, a, t, kDt), 0.0); t += kDt;}
  double prev = 0.0;
  for (int i = 0; i < 1000; ++i, t += kDt) {
    const double now = s.step(p, a, t, kDt);
    EXPECT_LE((now - prev) / kDt, p.sv_max + 1e-9);
    prev = now;
  }
  EXPECT_NEAR(prev, 0.4, 1e-6);
  s.command(t, 9.0);
  for (int i = 0; i < 1000; ++i, t += kDt) {s.step(p, a, t, kDt);}
  EXPECT_NEAR(s.angle(), p.s_max, 1e-6);
}

TEST(Actuator, SpeedLoopTimeConstantAndLimits)
{
  const VehicleParams p;
  const ActuatorParams a;
  SpeedActuator v;
  for (int i = 0; i < 210; ++i) {v.step(p, a, 1.0, kDt);}
  EXPECT_NEAR(v.speed(), 1.0 - std::exp(-1.0), 0.01);
  v.reset(0.0);
  double prev = 0.0;
  for (int i = 0; i < 500; ++i) {
    const double now = v.step(p, a, 15.0, kDt);
    EXPECT_LE((now - prev) / kDt, a.accel_limit + 1e-9);
    prev = now;
  }
}

TEST(Vehicle, StraightAccelerationThenStopStaysPut)
{
  auto car = makeCar();
  run(car, 0.0, 3.0, 3.0);
  EXPECT_NEAR(car.state.v.vx, 3.0, 0.02);
  EXPECT_NEAR(car.state.y, 0.0, 1e-9);
  EXPECT_NEAR(car.state.yaw, 0.0, 1e-9);
  run(car, 0.0, 0.0, 2.0);
  EXPECT_NEAR(car.state.v.vx, 0.0, 1e-3);
  const double x = car.state.x;
  run(car, 0.0, 0.0, 5.0);
  EXPECT_NEAR(car.state.x, x, 1e-4);
}

TEST(Vehicle, SteadyCircleMatchesLinearSingleTrackAtSmallLateralAcceleration)
{
  const VehicleParams p;
  const TireParams t;
  auto car = makeCar();
  const double delta = 0.04, v_cmd = 2.0;
  run(car, delta, v_cmd, 8.0);
  const double v = car.state.v.vx;
  const double kf = t.front.B * t.front.C * t.front.D, kr = t.rear.B * t.rear.C * t.rear.D;
  const double r_expected = v * delta / (p.wheelbase() + v * v / p.g * (1.0 / kf - 1.0 / kr));
  EXPECT_NEAR(car.state.v.yaw_rate, r_expected, 0.02 * r_expected);
  const auto & f = car.step(delta, v_cmd, kDt);
  EXPECT_NEAR(f.fy / p.m, v * car.state.v.yaw_rate, 0.02 * v * car.state.v.yaw_rate);
}

TEST(Vehicle, RampSteerSaturatesLateralAcceleration)
{
  const VehicleParams p;
  const TireParams t;
  auto car = makeCar();
  run(car, 0.0, 6.0, 3.0);
  double ay_max = 0.0, ay_at_small = 0.0;
  const int n = 20000;
  for (int i = 0; i < n; ++i) {
    const double delta = p.s_max * i / n;
    const auto & f = car.step(delta, 6.0, kDt);
    const double ay = f.fy / p.m;
    if (std::abs(delta - 0.05) < 1e-5) {ay_at_small = ay;}
    ay_max = std::max(ay_max, ay);
  }
  EXPECT_LE(ay_max, t.mu * p.g + 1e-6);
  EXPECT_GT(ay_max, 0.75 * t.mu * p.g);
  EXPECT_LT(ay_max, 0.6 * 8.0 * ay_at_small);
}

TEST(Vehicle, LowSpeedFollowsKinematicBicycle)
{
  const VehicleParams p;
  auto car = makeCar();
  run(car, 0.3, 0.15, 6.0);
  const double r_kin = car.state.v.vx * std::tan(0.3) / p.wheelbase();
  EXPECT_NEAR(car.state.v.yaw_rate, r_kin, 0.03 * r_kin);
  EXPECT_NEAR(car.state.v.vy - p.lr * car.state.v.yaw_rate, 0.0, 0.003);
}

TEST(Vehicle, RepeatedStartStopAtLowSpeedNeitherDivergesNorCreeps)
{
  auto car = makeCar();
  for (int k = 0; k < 10; ++k) {
    run(car, (k % 2 ? 0.41 : -0.41), 0.4, 0.6);
    run(car, (k % 2 ? 0.41 : -0.41), 0.0, 1.0);
    EXPECT_LT(std::abs(car.state.v.vx), 1e-3);
    EXPECT_LT(std::abs(car.state.v.vy), 1e-3);
    EXPECT_LT(std::abs(car.state.v.yaw_rate), 1e-2);
  }
  const double x = car.state.x, y = car.state.y, yaw = car.state.yaw;
  run(car, 0.41, 0.0, 10.0);
  EXPECT_NEAR(car.state.x, x, 1e-4);
  EXPECT_NEAR(car.state.y, y, 1e-4);
  EXPECT_NEAR(car.state.yaw, yaw, 1e-3);
}

TEST(Vehicle, OneMillisecondStepAgreesWithFiveTimesFinerStep)
{
  auto coarse = makeCar(), fine = makeCar();
  for (auto * c : {&coarse, &fine}) {
    const double dt = c == &coarse ? 1e-3 : 2e-4;
    run(*c, 0.0, 2.0, 1.5, dt);
    run(*c, 0.15, 3.0, 1.5, dt);
    run(*c, -0.25, 4.0, 1.0, dt);
    run(*c, 0.0, 0.0, 1.5, dt);
  }
  EXPECT_NEAR(coarse.state.x, fine.state.x, 0.03);
  EXPECT_NEAR(coarse.state.y, fine.state.y, 0.03);
  EXPECT_NEAR(coarse.state.yaw, fine.state.yaw, 0.02);
}

TEST(Vehicle, AggressiveInputsStayBoundedAtOneMillisecond)
{
  const VehicleParams p;
  auto car = makeCar();
  for (int i = 0; i < 60000; ++i) {
    const double t = i * kDt;
    car.step(0.42 * std::sin(7.0 * t), 4.0 + 6.0 * std::sin(1.3 * t), kDt);
    ASSERT_TRUE(std::isfinite(car.state.v.vx) && std::isfinite(car.state.v.vy));
    ASSERT_LT(std::abs(car.state.v.vx), 25.0);
    ASSERT_LT(std::abs(car.state.v.yaw_rate), 40.0);
  }
}
