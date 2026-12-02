#pragma once
#include <Eigen/Dense>
#include <vector>

namespace unicorn_se
{

/// Rotation taking IMU-frame vectors into body axes: Rz(yaw) Ry(pitch) Rx(roll),
/// the URDF / tf convention for the IMU frame's pose in the body.
Eigen::Matrix3d mountRotation(double roll, double pitch, double yaw);
Eigen::Vector3d mountAngles(const Eigen::Matrix3d & R);   ///< inverse: roll, pitch, yaw

struct StaticCalibration
{
  bool ok{false};
  const char * why{""};
  Eigen::Matrix3d R{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d gyro_bias{Eigen::Vector3d::Zero()};  ///< IMU frame
  double gravity{0.0};
  double roll_correction{0.0}, pitch_correction{0.0};  ///< [rad]
  double accel_std{0.0}, gyro_std{0.0};
  int samples{0};
};

struct CalibrationLimits
{
  double max_accel_std{0.15};
  double max_gyro_std{0.02};       ///< [rad/s]
  double gravity_tolerance{0.4};   ///< [m/s^2] ||f| - 9.81|: wrong units show up here
  double max_correction{0.15};     ///< [rad] larger: the configured mount is wrong
  int min_samples{100};
};

/// `accel` [m/s^2] and `gyro` [rad/s] in the IMU frame, car standing on level
/// ground; R_nominal from the configured mount angles.
StaticCalibration calibrateStatic(
  const std::vector<Eigen::Vector3d> & accel, const std::vector<Eigen::Vector3d> & gyro,
  const Eigen::Matrix3d & R_nominal, const CalibrationLimits & limits = CalibrationLimits{});

}  // namespace unicorn_se
