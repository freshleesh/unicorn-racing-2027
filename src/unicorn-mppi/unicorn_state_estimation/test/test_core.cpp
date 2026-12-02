#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <vector>
#include "synthetic.hpp"
#include "unicorn_state_estimation/filter.hpp"
#include "unicorn_state_estimation/history.hpp"
#include "unicorn_state_estimation/mount.hpp"
#include "unicorn_state_estimation/smoother.hpp"
#include "vehicle_dynamics/single_track.hpp"

using namespace unicorn_se;
using synth::Truth;

namespace
{
Settings forSensors(const synth::Sensors & s)
{
  Settings c;
  c.imu_x = s.imu_x; c.imu_y = s.imu_y; c.pose_offset = s.pose_offset;
  c.gyro_std = 0.004;
  return c;
}

struct Errors
{
  std::vector<double> vy, beta, r, rdot, pos;
  static double rmse(const std::vector<double> & v)
  {
    double s = 0; for (double e : v) {s += e * e;} return std::sqrt(s / v.size());
  }
  static double p95(std::vector<double> v)
  {
    for (auto & e : v) {e = std::fabs(e);}
    std::sort(v.begin(), v.end());
    return v[static_cast<size_t>(0.95 * (v.size() - 1))];
  }
  void add(const State & x, const Truth & tr)
  {
    vy.push_back(x[kVy] - tr.vy);
    r.push_back(x[kR] - tr.r);
    rdot.push_back(x[kRdot] - tr.rdot);
    pos.push_back(std::hypot(x[kPx] - tr.px, x[kPy] - tr.py));
    if (tr.vx > 1.5) {beta.push_back(std::atan2(x[kVy], x[kVx]) - tr.beta());}
  }
};

Errors run(
  Estimator & e, const std::vector<Measurement> & z, const std::vector<Truth> & truth,
  double from = 3.0)
{
  Errors out;
  for (const auto & m : z) {
    e.add(m);
    if (m.kind == Kind::kImu && m.t > from && e.initialised()) {
      out.add(e.latest().x, synth::at(truth, m.t));
    }
  }
  return out;
}
}  // namespace

TEST(Predict, ImuDrivenModelFollowsTheTruthIncludingTheLeverArm)
{
  synth::Motion motion;
  motion.start = -2.0;
  const auto truth = synth::drive(motion, 1.0);
  synth::Sensors clean;
  clean.accel_std = clean.gyro_std = 0.0;
  clean.gyro_bias = clean.ax_bias = clean.ay_bias = 0.0;
  clean.imu_x = 0.25; clean.imu_y = -0.1;
  Settings s = forSensors(clean);
  const Truth & a = truth.front();
  State x = State::Zero();
  x << a.px, a.py, a.psi, a.vx, a.vy, a.r, a.rdot, 0, 0, 0;
  const double dt = 0.005;
  for (int i = 0; i < 200; ++i) {
    const Truth & mid = synth::at(truth, (i + 0.5) * dt);
    const double ax = mid.ax - mid.rdot * s.imu_y - mid.r * mid.r * s.imu_x;
    const double ay = mid.ay + mid.rdot * s.imu_x - mid.r * mid.r * s.imu_y;
    x[kR] = synth::at(truth, i * dt).r;
    x[kRdot] = mid.rdot;
    x = propagateState(s, x, ax, ay, dt);
  }
  const Truth & b = synth::at(truth, 1.0);
  EXPECT_NEAR(x[kVx], b.vx, 0.02);
  EXPECT_NEAR(x[kVy], b.vy, 0.02);
  EXPECT_NEAR(wrapAngle(x[kPsi] - b.psi), 0.0, 0.002);
  EXPECT_NEAR(std::hypot(x[kPx] - b.px, x[kPy] - b.py), 0.0, 0.02);
}

TEST(Predict, TransitionMatrixMatchesFiniteDifferences)
{
  Settings s;
  s.imu_x = 0.12; s.imu_y = -0.05;
  Snapshot snap;
  snap.initialised = true; snap.have_imu = true;
  snap.ax = 1.5; snap.ay = -3.0;
  snap.x << 1, 2, 0.7, 4.0, -0.6, 1.8, 5.0, 0.01, 0.2, -0.1;
  const double dt = 0.005;
  Snapshot moved = snap;
  StepInfo info;
  predict(s, moved, dt, &info);
  for (int j = 0; j < kStates; ++j) {
    State up = snap.x, down = snap.x;
    up[j] += 1e-6; down[j] -= 1e-6;
    const State col = (propagateState(s, up, snap.ax, snap.ay, dt) -
      propagateState(s, down, snap.ax, snap.ay, dt)) / 2e-6;
    for (int i = 0; i < kStates; ++i) {EXPECT_NEAR(info.F(i, j), col[i], 1e-6) << i << "," << j;}
  }
}

TEST(Filter, RecoversSideslipAndBiasesInASlalom)
{
  const auto truth = synth::drive(synth::Motion{}, 20.0);
  synth::Sensors sensors;
  Estimator e(forSensors(sensors));
  const Errors err = run(e, synth::measure(truth, sensors), truth, 6.0);
  std::printf("  filter: vy rmse %.3f, beta rmse %.4f p95 %.4f, r rmse %.4f, pos rmse %.3f, bg %.4f\n",
    Errors::rmse(err.vy), Errors::rmse(err.beta), Errors::p95(err.beta), Errors::rmse(err.r),
    Errors::rmse(err.pos), e.latest().x[kBg]);
  double peak = 0;
  for (const auto & t : truth) {if (t.vx > 1.5) {peak = std::max(peak, std::fabs(t.beta()));}}
  EXPECT_GT(peak, 0.15);
  EXPECT_LT(Errors::p95(err.beta), 0.03);
  EXPECT_LT(Errors::rmse(err.r), 0.02);
  EXPECT_LT(Errors::rmse(err.pos), 0.03);
  EXPECT_NEAR(e.latest().x[kBg], sensors.gyro_bias, 0.004);
}

TEST(Filter, ZeroVelocityUpdatesHoldAStandingCarAndFindTheGyroBias)
{
  synth::Motion still;
  still.start = 100.0;
  const auto truth = synth::drive(still, 8.0);
  synth::Sensors sensors;
  Estimator e(forSensors(sensors));
  run(e, synth::measure(truth, sensors), truth);
  EXPECT_NEAR(e.latest().x[kVx], 0.0, 0.02);
  EXPECT_NEAR(e.latest().x[kVy], 0.0, 0.02);
  EXPECT_NEAR(e.latest().x[kBg], sensors.gyro_bias, 0.002);
}

TEST(Filter, ASlippingWheelDoesNotDragTheSpeedAlong)
{
  synth::Motion motion;
  motion.r_amp = 0.0; motion.vy_amp = 0.0; motion.speed_amp = 0.0;
  const auto truth = synth::drive(motion, 8.0);
  synth::Sensors sensors;
  auto z = synth::measure(truth, sensors);
  for (auto & m : z) {
    if (m.kind == Kind::kWheel && m.t > 5.0 && m.t < 5.6) {m.value += 2.5;}
  }
  Estimator e(forSensors(sensors));
  double worst = 0;
  for (const auto & m : z) {
    e.add(m);
    if (m.t > 4.0 && m.t < 6.5) {
      worst = std::max(worst, std::fabs(e.latest().x[kVx] - synth::at(truth, e.latest().t).vx));
    }
  }
  std::printf("  worst vx error during 2.5 m/s wheelspin: %.3f\n", worst);
  EXPECT_LT(worst, 0.25);
}

TEST(History, LateAndOutOfOrderMeasurementsGiveTheSameStateAsInOrder)
{
  const auto truth = synth::drive(synth::Motion{}, 6.0);
  synth::Sensors sensors;
  const auto z = synth::measure(truth, sensors);
  Estimator ordered(forSensors(sensors));
  for (const auto & m : z) {ordered.add(m);}
  std::vector<std::pair<double, Measurement>> arrival;
  for (const auto & m : z) {
    const double delay = m.kind == Kind::kPose ? 0.060 : (m.kind == Kind::kWheel ? 0.015 : 0.0);
    arrival.push_back({m.t + delay, m});
  }
  std::stable_sort(arrival.begin(), arrival.end(), [](auto & a, auto & b) {return a.first < b.first;});
  Estimator late(forSensors(sensors));
  for (const auto & a : arrival) {EXPECT_TRUE(late.add(a.second));}
  EXPECT_GT(late.stats().late, 100u);
  EXPECT_EQ(late.stats().too_old, 0u);
  EXPECT_LT((late.latest().x - ordered.latest().x).cwiseAbs().maxCoeff(), 1e-9);
  EXPECT_LT((late.latest().P - ordered.latest().P).cwiseAbs().maxCoeff(), 1e-9);
  std::printf("  late %lu, replayed steps %lu, deepest replay %d, buffer %zu entries\n",
    late.stats().late, late.stats().replayed, late.stats().max_depth, late.size());
}

TEST(History, AMeasurementOlderThanTheBufferIsDropped)
{
  const auto truth = synth::drive(synth::Motion{}, 4.0);
  synth::Sensors sensors;
  const auto z = synth::measure(truth, sensors);
  Estimator e(forSensors(sensors));
  for (const auto & m : z) {e.add(m);}
  const State before = e.latest().x;
  Measurement old; old.kind = Kind::kPose; old.t = e.latest().t - 2.0;
  old.pose_var = {1e-4, 1e-4, 1e-4};
  EXPECT_FALSE(e.add(old));
  EXPECT_EQ(e.stats().too_old, 1u);
  EXPECT_EQ((e.latest().x - before).norm(), 0.0);
  EXPECT_LE(e.size(), static_cast<size_t>(1.2 * 260));
}

namespace
{
struct Faulted
{
  Estimator estimator;
  std::vector<std::pair<double, double>> position_error;
  std::vector<double> beta_error_after;
};
template<typename F>
Faulted faulted(F fault, double fault_at)
{
  const auto truth = synth::drive(synth::Motion{}, 14.0);
  synth::Sensors sensors;
  auto z = synth::measure(truth, sensors);
  std::vector<Measurement> out;
  for (auto m : z) {if (fault(m)) {out.push_back(m);}}
  Faulted f{Estimator(forSensors(sensors)), {}, {}};
  for (const auto & m : out) {
    f.estimator.add(m);
    if (m.kind != Kind::kImu || !f.estimator.initialised()) {continue;}
    const Truth & tr = synth::at(truth, m.t);
    f.position_error.push_back({m.t, std::hypot(f.estimator.latest().x[kPx] - tr.px,
      f.estimator.latest().x[kPy] - tr.py)});
    if (m.t > fault_at + 2.0 && tr.vx > 1.5) {
      f.beta_error_after.push_back(
        std::atan2(f.estimator.latest().x[kVy], f.estimator.latest().x[kVx]) - tr.beta());
    }
  }
  return f;
}
}  // namespace

TEST(Gating, ASingleOutlierIsRejected)
{
  bool done = false;
  auto f = faulted([&](Measurement & m) {
      if (m.kind == Kind::kPose && m.t > 8.0 && !done) {m.x += 2.0; done = true;}
      return true;
    }, 8.0);
  EXPECT_EQ(f.estimator.stats().pose_rejected, 1u);
  EXPECT_EQ(f.estimator.stats().relocalisations, 0u);
  for (const auto & p : f.position_error) {if (p.first > 6.0) {EXPECT_LT(p.second, 0.15);}}
}

TEST(Gating, APersistentJumpIsAcceptedAsRelocalisation)
{
  auto f = faulted([](Measurement & m) {
      if (m.kind == Kind::kPose && m.t > 8.0) {m.x += 0.5;}
      return true;
    }, 8.0);
  EXPECT_EQ(f.estimator.stats().relocalisations, 1u);
  EXPECT_EQ(f.estimator.latest().segment, 1);
  double settled_at = 0;
  for (const auto & p : f.position_error) {
    // against the NEW localisation frame: truth shifted by 0.5 m in x
    if (p.first > 10.0) {EXPECT_NEAR(p.second, 0.5, 0.1);}
  }
  (void)settled_at;
  EXPECT_LT(Errors::p95(f.beta_error_after), 0.03);
}

TEST(Gating, ADropoutIsBridgedAndRecovered)
{
  auto f = faulted([](Measurement & m) {
      return !(m.kind == Kind::kPose && m.t > 8.0 && m.t < 8.5);
    }, 8.0);
  EXPECT_EQ(f.estimator.stats().relocalisations, 0u);
  double during = 0, after = 0;
  for (const auto & p : f.position_error) {
    if (p.first > 8.0 && p.first < 8.6) {during = std::max(during, p.second);}
    if (p.first > 9.0) {after = std::max(after, p.second);}
  }
  std::printf("  0.5 s dropout: worst %.3f m during, %.3f m afterwards\n", during, after);
  EXPECT_LT(during, 0.25);
  EXPECT_LT(after, 0.08);
}

TEST(Gating, DeadReckoningIsReportedDuringADropout)
{
  const auto truth = synth::drive(synth::Motion{}, 6.0);
  synth::Sensors sensors;
  Estimator e(forSensors(sensors));
  bool seen = false;
  for (const auto & m : synth::measure(truth, sensors)) {
    if (m.kind == Kind::kPose && m.t > 4.0) {continue;}
    e.add(m);
    if (m.t < 4.0 && m.t > 3.0) {EXPECT_FALSE(e.deadReckoning(m.t));}
    if (m.t > 4.6) {seen |= e.deadReckoning(m.t);}
  }
  EXPECT_TRUE(seen);
}

TEST(Mount, AnglesRoundTrip)
{
  const auto R = mountRotation(0.1, -0.2, 1.5);
  const auto a = mountAngles(R);
  EXPECT_NEAR(a[0], 0.1, 1e-12); EXPECT_NEAR(a[1], -0.2, 1e-12); EXPECT_NEAR(a[2], 1.5, 1e-12);
}

TEST(Mount, StaticCalibrationFindsTiltAndGyroBias)
{
  // configured 3 deg off in roll and pitch
  const auto R_true = mountRotation(0.05, -0.12, 1.55);
  const auto R_configured = mountRotation(0.0, -0.07, 1.55);
  const Eigen::Vector3d bias(0.006, -0.003, 0.011);
  std::mt19937 rng(3);
  std::normal_distribution<double> n(0, 1);
  std::vector<Eigen::Vector3d> accel, gyro;
  for (int i = 0; i < 400; ++i) {
    accel.push_back(R_true.transpose() * Eigen::Vector3d(0, 0, 9.81) +
      0.02 * Eigen::Vector3d(n(rng), n(rng), n(rng)));
    gyro.push_back(bias + 0.002 * Eigen::Vector3d(n(rng), n(rng), n(rng)));
  }
  const auto c = calibrateStatic(accel, gyro, R_configured);
  ASSERT_TRUE(c.ok) << c.why;
  const Eigen::Vector3d g = c.R * (R_true.transpose() * Eigen::Vector3d(0, 0, 9.81));
  EXPECT_NEAR(g.x(), 0.0, 0.02); EXPECT_NEAR(g.y(), 0.0, 0.02); EXPECT_NEAR(g.z(), 9.81, 0.01);
  EXPECT_NEAR(mountAngles(c.R)[2], 1.55, 0.01);
  EXPECT_NEAR((c.gyro_bias - bias).norm(), 0.0, 5e-4);
}

TEST(Mount, StaticCalibrationRefusesAMovingCarAndWrongUnits)
{
  std::vector<Eigen::Vector3d> accel, gyro;
  for (int i = 0; i < 300; ++i) {
    accel.push_back({std::sin(0.1 * i), 0, 9.81});
    gyro.push_back({0, 0, 0});
  }
  EXPECT_FALSE(calibrateStatic(accel, gyro, Eigen::Matrix3d::Identity()).ok);
  for (auto & a : accel) {a = {0, 0, 1.0};}
  const auto c = calibrateStatic(accel, gyro, Eigen::Matrix3d::Identity());
  EXPECT_FALSE(c.ok);
  EXPECT_NE(std::string(c.why).find("gravity"), std::string::npos);
}

TEST(Mount, IgnoringTheLeverArmCorruptsTheSideslip)
{
  const auto truth = synth::drive(synth::Motion{}, 20.0);
  synth::Sensors sensors;
  sensors.imu_x = 0.25; sensors.imu_y = 0.05;
  const auto z = synth::measure(truth, sensors);
  Estimator with(forSensors(sensors));
  Settings wrong = forSensors(sensors);
  wrong.imu_x = wrong.imu_y = 0.0;
  Estimator without(wrong);
  const double a = Errors::rmse(run(with, z, truth, 6.0).beta);
  const double b = Errors::rmse(run(without, z, truth, 6.0).beta);
  std::printf("  beta rmse with lever compensation %.4f, without %.4f\n", a, b);
  EXPECT_LT(a, 0.75 * b);
}

TEST(Smoother, IsMoreAccurateThanTheFilterAndGivesRdotAndAccelerations)
{
  const auto truth = synth::drive(synth::Motion{}, 20.0);
  synth::Sensors sensors;
  const auto samples = smooth(forSensors(sensors), synth::measure(truth, sensors));
  ASSERT_GT(samples.size(), 3000u);
  Errors f, s;
  std::vector<double> ay, beta_normalised;
  for (const auto & p : samples) {
    if (p.t < 6.0 || p.t > 19.0) {continue;}
    const Truth & tr = synth::at(truth, p.t);
    f.add(p.x_filtered, tr);
    s.add(p.x, tr);
    const Derived d = derive(forSensors(sensors), p, 0.1);
    ay.push_back(d.ay - tr.ay);
    if (tr.vx > 1.5) {beta_normalised.push_back((d.beta - tr.beta()) / d.beta_std);}
  }
  std::printf("  filter  beta rmse %.4f p95 %.4f | rdot rmse %.2f\n", Errors::rmse(f.beta),
    Errors::p95(f.beta), Errors::rmse(f.rdot));
  std::printf("  smooth  beta rmse %.4f p95 %.4f | rdot rmse %.2f | ay rmse %.3f | beta error/std rms %.2f\n",
    Errors::rmse(s.beta), Errors::p95(s.beta), Errors::rmse(s.rdot), Errors::rmse(ay),
    Errors::rmse(beta_normalised));
  EXPECT_LT(Errors::rmse(s.beta), 0.01);
  EXPECT_LT(Errors::p95(s.beta), 0.02);
  EXPECT_LT(Errors::rmse(s.beta), Errors::rmse(f.beta));
  EXPECT_LT(Errors::rmse(s.rdot), 0.7 * Errors::rmse(f.rdot));
  EXPECT_LT(Errors::rmse(ay), 0.25);
  // the reported standard deviation is not wildly optimistic or pessimistic
  EXPECT_GT(Errors::rmse(beta_normalised), 0.3);
  EXPECT_LT(Errors::rmse(beta_normalised), 2.5);
}

TEST(Smoother, DoesNotSmearARelocalisationBackwards)
{
  const auto truth = synth::drive(synth::Motion{}, 14.0);
  synth::Sensors sensors;
  auto z = synth::measure(truth, sensors);
  for (auto & m : z) {if (m.kind == Kind::kPose && m.t > 8.0) {m.x += 0.5;}}
  const auto samples = smooth(forSensors(sensors), z);
  for (const auto & p : samples) {
    const Truth & tr = synth::at(truth, p.t);
    if (p.t > 6.0 && p.t < 7.9) {EXPECT_NEAR(p.x[kPx], tr.px, 0.06) << p.t;}
    if (p.t > 10.0 && p.t < 13.0) {EXPECT_NEAR(p.x[kPx], tr.px + 0.5, 0.06) << p.t;}
  }
  EXPECT_EQ(samples.back().segment, 1);
}

TEST(Smoother, NeverUsesTheTyreModel)
{
  const auto truth = synth::drive(synth::Motion{}, 8.0);
  synth::Sensors sensors;
  const auto z = synth::measure(truth, sensors);
  Settings aided = forSensors(sensors);
  aided.use_tyre_model = true;
  const auto a = smooth(aided, z);
  const auto b = smooth(forSensors(sensors), z);
  ASSERT_EQ(a.size(), b.size());
  EXPECT_EQ((a[a.size() / 2].x - b[b.size() / 2].x).norm(), 0.0);
}

TEST(TyreAid, HelpsTheRealTimeLateralVelocityWhenTheModelIsRight)
{
  namespace vd = vehicle_dynamics;
  vd::VehicleParams vp;
  vd::SingleTrack car(vp, vd::TireParams{}, vd::ActuatorParams{});
  car.state.v.vx = 3.0; car.speed.reset(3.0);
  std::mt19937 rng(11);
  std::normal_distribution<double> n(0, 1);
  auto build = [&](bool aid) {
      Settings s; s.imu_x = 0.1; s.imu_y = 0.0; s.use_tyre_model = aid;
      return Estimator(s);
    };
  Estimator plain = build(false), aided = build(true);
  std::vector<double> err_plain, err_aided;
  double last_r = 0, last_vx = 3.0, last_vy = 0;
  for (int ms = 0; ms < 15000; ++ms) {
    const double t = ms * 0.001;
    const double steer = 0.25 * std::sin(2.2 * t);
    car.step(steer, 3.5, 0.001);
    const auto & v = car.state.v;
    if (ms % 5 == 4) {
      const double ax = (v.vx - last_vx) / 0.005 - v.yaw_rate * v.vy;
      const double ay = (v.vy - last_vy) / 0.005 + v.yaw_rate * v.vx;
      const double rdot = (v.yaw_rate - last_r) / 0.005;
      last_vx = v.vx; last_vy = v.vy; last_r = v.yaw_rate;
      Measurement d; d.kind = Kind::kSteer; d.t = t; d.value = car.steering.angle();
      Measurement z; z.kind = Kind::kImu; z.t = t;
      z.gyro = v.yaw_rate + 0.003 * n(rng);
      z.ax = ax - v.yaw_rate * v.yaw_rate * 0.1 + 0.1 * n(rng);
      z.ay = ay + rdot * 0.1 + 0.25 + 0.1 * n(rng);
      for (Estimator * e : {&plain, &aided}) {e->add(d); e->add(z);}
    }
    if (ms % 200 == 13) {                                   // only 5 Hz poses
      Measurement p; p.kind = Kind::kPose; p.t = t;
      p.x = car.state.x - 0.17145 * std::cos(car.state.yaw) + 0.04 * n(rng);
      p.y = car.state.y - 0.17145 * std::sin(car.state.yaw) + 0.04 * n(rng);
      p.yaw = wrapAngle(car.state.yaw + 0.01 * n(rng));
      p.pose_var = {0.0016, 0.0016, 0.0001};
      plain.add(p); aided.add(p);
    }
    if (ms % 5 == 4 && t > 4.0) {
      err_plain.push_back(plain.latest().x[kVy] - v.vy);
      err_aided.push_back(aided.latest().x[kVy] - v.vy);
    }
  }
  std::printf("  vy rmse without aid %.3f, with aid %.3f\n", Errors::rmse(err_plain),
    Errors::rmse(err_aided));
  EXPECT_LT(Errors::rmse(err_aided), Errors::rmse(err_plain));
}

TEST(Smoother, ReportsEveryPoseWithItsInnovationInTheCarFrame)
{
  const auto truth = synth::drive(synth::Motion{}, 12.0);
  synth::Sensors sensors;
  auto z = synth::measure(truth, sensors);
  for (auto & m : z) {if (m.kind == Kind::kPose && m.t > 8.0) {m.x += 0.5;}}
  std::vector<unicorn_se::PoseRecord> poses;
  smooth(forSensors(sensors), z, 0.0, 0.0, 0.0, &poses);
  size_t expected = 0;
  for (const auto & m : z) {expected += m.kind == Kind::kPose ? 1 : 0;}
  ASSERT_EQ(poses.size(), expected - 1);
  int rejected = 0, relocalised = 0;
  for (const auto & p : poses) {
    if (p.t > 3.0 && p.t < 7.9) {
      EXPECT_EQ(p.result, unicorn_se::PoseResult::kAccepted) << p.t;
      EXPECT_LT(std::hypot(p.innovation[0], p.innovation[1]), 0.10) << p.t;
      EXPECT_LT(p.nis, 16.27) << p.t;
    }
    if (p.result == unicorn_se::PoseResult::kRejected) {
      ++rejected;
      // the map-frame jump, seen in the car's frame
      const double heading = synth::at(truth, p.t).psi;
      EXPECT_NEAR(p.innovation[0], 0.5 * std::cos(heading), 0.15) << p.t;
      EXPECT_NEAR(p.innovation[1], -0.5 * std::sin(heading), 0.15) << p.t;
      EXPECT_GT(p.nis, 16.27) << p.t;
    }
    relocalised += p.result == unicorn_se::PoseResult::kRelocalised ? 1 : 0;
  }
  EXPECT_GE(rejected, 4);
  EXPECT_EQ(relocalised, 1);
}
