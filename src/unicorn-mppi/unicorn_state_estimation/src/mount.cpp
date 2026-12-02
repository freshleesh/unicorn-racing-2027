#include "unicorn_state_estimation/mount.hpp"

#include <algorithm>
#include <cmath>

namespace unicorn_se
{

Eigen::Matrix3d mountRotation(double roll, double pitch, double yaw)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

Eigen::Vector3d mountAngles(const Eigen::Matrix3d & R)
{
  return {std::atan2(R(2, 1), R(2, 2)), -std::asin(std::clamp(R(2, 0), -1.0, 1.0)),
    std::atan2(R(1, 0), R(0, 0))};
}

StaticCalibration calibrateStatic(
  const std::vector<Eigen::Vector3d> & accel, const std::vector<Eigen::Vector3d> & gyro,
  const Eigen::Matrix3d & R_nominal, const CalibrationLimits & limits)
{
  StaticCalibration out;
  out.R = R_nominal;
  out.samples = static_cast<int>(std::min(accel.size(), gyro.size()));
  if (out.samples < limits.min_samples) {out.why = "too few samples"; return out;}
  Eigen::Vector3d f = Eigen::Vector3d::Zero(), w = Eigen::Vector3d::Zero();
  for (int i = 0; i < out.samples; ++i) {f += accel[i]; w += gyro[i];}
  f /= out.samples;
  w /= out.samples;
  Eigen::Vector3d vf = Eigen::Vector3d::Zero(), vw = Eigen::Vector3d::Zero();
  for (int i = 0; i < out.samples; ++i) {
    vf += (accel[i] - f).cwiseAbs2();
    vw += (gyro[i] - w).cwiseAbs2();
  }
  out.accel_std = std::sqrt(vf.maxCoeff() / out.samples);
  out.gyro_std = std::sqrt(vw.maxCoeff() / out.samples);
  out.gravity = f.norm();
  if (out.accel_std > limits.max_accel_std || out.gyro_std > limits.max_gyro_std) {
    out.why = "not standing still";
    return out;
  }
  if (std::fabs(out.gravity - 9.81) > limits.gravity_tolerance) {
    out.why = "measured gravity is not 9.81 m/s^2: check the accelerometer units (accel_scale)";
    return out;
  }
  const Eigen::Vector3d up = R_nominal * f / out.gravity;
  const Eigen::Matrix3d correction =
    Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const double angle = std::acos(std::clamp(up.z(), -1.0, 1.0));
  if (angle > limits.max_correction) {
    out.why = "gravity disagrees with the configured mount by too much: check the mount angles";
    return out;
  }
  out.R = correction * R_nominal;
  const Eigen::Vector3d a = mountAngles(out.R), a0 = mountAngles(R_nominal);
  out.roll_correction = a[0] - a0[0];
  out.pitch_correction = a[1] - a0[1];
  out.gyro_bias = w;
  out.ok = true;
  out.why = "ok";
  return out;
}

}  // namespace unicorn_se
