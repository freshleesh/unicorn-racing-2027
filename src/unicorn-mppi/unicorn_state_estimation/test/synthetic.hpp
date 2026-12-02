#pragma once
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
#include "unicorn_state_estimation/types.hpp"

namespace synth
{
using unicorn_se::Measurement;
using unicorn_se::Kind;

struct Truth
{
  double t, px, py, psi, vx, vy, r, rdot, ax, ay;   // ax, ay: CoG acceleration, body axes
  double beta() const {return std::atan2(vy, vx);}
};

struct Motion   // slalom: |beta| reaches about 0.2 rad
{
  double speed{4.0}, speed_amp{1.0}, speed_w{0.9}, vy_amp{0.8}, r_amp{2.5}, w{3.0};
  double start{1.0};
  double ramp(double t) const
  {
    const double u = std::clamp(t - start, 0.0, 1.0);
    return u * u * (3 - 2 * u);
  }
  double vx(double t) const {return ramp(t) * (speed + speed_amp * std::sin(speed_w * t));}
  double vy(double t) const {return ramp(t) * vy_amp * std::sin(w * t + 0.7);}
  double r(double t) const {return ramp(t) * r_amp * std::sin(w * t);}
  template<typename F> static double d(F f, double t) {return (f(t + 1e-5) - f(t - 1e-5)) / 2e-5;}
};

inline std::vector<Truth> drive(const Motion & m, double duration, double dt = 1e-4)
{
  std::vector<Truth> out;
  double px = 1.0, py = 2.0, psi = 0.3;
  for (int i = 0; i * dt <= duration; ++i) {
    const double t = i * dt;
    Truth s{t, px, py, psi, m.vx(t), m.vy(t), m.r(t), 0, 0, 0};
    s.rdot = Motion::d([&](double u) {return m.r(u);}, t);
    s.ax = Motion::d([&](double u) {return m.vx(u);}, t) - s.r * s.vy;
    s.ay = Motion::d([&](double u) {return m.vy(u);}, t) + s.r * s.vx;
    out.push_back(s);
    const double tm = t + dt / 2, rm = m.r(tm), psim = psi + s.r * dt / 2;
    px += (std::cos(psim) * m.vx(tm) - std::sin(psim) * m.vy(tm)) * dt;
    py += (std::sin(psim) * m.vx(tm) + std::cos(psim) * m.vy(tm)) * dt;
    psi += rm * dt;
  }
  return out;
}

inline const Truth & at(const std::vector<Truth> & truth, double t)
{
  const double dt = truth[1].t - truth[0].t;
  const long i = std::lround(t / dt);
  return truth[std::clamp<long>(i, 0, static_cast<long>(truth.size()) - 1)];
}

struct Sensors
{
  double imu_rate{200}, pose_rate{10}, wheel_rate{50};
  double accel_std{0.1}, gyro_std{0.003};
  double gyro_bias{0.012}, ax_bias{0.12}, ay_bias{-0.09};
  double pose_std{0.02}, yaw_std{0.005};
  double wheel_std{0.03};
  double imu_x{0.10}, imu_y{0.02};
  double pose_offset{-0.17145};
  unsigned seed{7};
};

inline std::vector<Measurement> measure(const std::vector<Truth> & truth, const Sensors & s)
{
  std::mt19937 rng(s.seed);
  std::normal_distribution<double> n(0.0, 1.0);
  std::vector<Measurement> out;
  const double end = truth.back().t;
  for (double t = 0.0; t <= end; t += 1.0 / s.imu_rate) {
    const Truth & x = at(truth, t);
    Measurement z; z.kind = Kind::kImu; z.t = t;
    z.gyro = x.r + s.gyro_bias + s.gyro_std * n(rng);
    z.ax = x.ax - x.rdot * s.imu_y - x.r * x.r * s.imu_x + s.ax_bias + s.accel_std * n(rng);
    z.ay = x.ay + x.rdot * s.imu_x - x.r * x.r * s.imu_y + s.ay_bias + s.accel_std * n(rng);
    out.push_back(z);
  }
  for (double t = 0.0013; t <= end; t += 1.0 / s.pose_rate) {
    const Truth & x = at(truth, t);
    Measurement z; z.kind = Kind::kPose; z.t = t;
    z.x = x.px + s.pose_offset * std::cos(x.psi) + s.pose_std * n(rng);
    z.y = x.py + s.pose_offset * std::sin(x.psi) + s.pose_std * n(rng);
    z.yaw = unicorn_se::wrapAngle(x.psi + s.yaw_std * n(rng));
    z.pose_var = {s.pose_std * s.pose_std, s.pose_std * s.pose_std, s.yaw_std * s.yaw_std};
    out.push_back(z);
  }
  for (double t = 0.0027; t <= end; t += 1.0 / s.wheel_rate) {
    const Truth & x = at(truth, t);
    Measurement z; z.kind = Kind::kWheel; z.t = t;
    z.value = std::fabs(x.vx) < 1e-3 ? 0.0 : x.vx + s.wheel_std * n(rng);
    out.push_back(z);
  }
  std::stable_sort(out.begin(), out.end(), [](auto & a, auto & b) {return a.t < b.t;});
  return out;
}
}  // namespace synth
