#pragma once
#include <vector>
#include "unicorn_state_estimation/filter.hpp"

namespace unicorn_se
{

struct SmoothedSample
{
  double t{0.0};
  State x{State::Zero()};
  Cov P{Cov::Identity()};
  State x_filtered{State::Zero()};  ///< forward pass only
  Cov P_filtered{Cov::Identity()};
  double imu_ax{0.0}, imu_ay{0.0};
  double steer{0.0};
  bool have_steer{false};
  double wheel{0.0};
  int segment{0};
};

struct PoseRecord
{
  double t{0.0};
  Eigen::Vector3d innovation{Eigen::Vector3d::Zero()};
  double nis{0.0};
  PoseResult result{PoseResult::kNone};
  double vx{0.0}, yaw_rate{0.0};
};

std::vector<SmoothedSample> smooth(
  Settings settings, std::vector<Measurement> measurements, double gyro_bias0 = 0.0,
  double ax_bias0 = 0.0, double ay_bias0 = 0.0, std::vector<PoseRecord> * poses = nullptr);

struct Derived
{
  double beta, beta_std;           ///< atan2(vy, vx) at the CoG; NaN below min_speed
  double ax, ax_std, ay, ay_std;   ///< acceleration of the CoG in body axes
};
Derived derive(
  const Settings & s, const SmoothedSample & sample, double accel_noise_std,
  double min_speed = 0.5);

}  // namespace unicorn_se
