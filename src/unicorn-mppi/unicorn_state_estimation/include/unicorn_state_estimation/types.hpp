#pragma once
#include <Eigen/Dense>
#include <cstdint>

#include "vehicle_dynamics/params.hpp"

namespace unicorn_se
{

enum Index : int
{
  kPx = 0, kPy, kPsi, kVx, kVy, kR, kRdot, kBg, kBax, kBay, kStates
};

using State = Eigen::Matrix<double, kStates, 1>;
using Cov = Eigen::Matrix<double, kStates, kStates>;

inline double wrapAngle(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  return a < 0.0 ? a + M_PI : a - M_PI;
}

enum class Kind : uint8_t {kImu, kPose, kWheel, kSteer};

struct Measurement
{
  Kind kind{Kind::kImu};
  double t{0.0};
  double gyro{0.0}, ax{0.0}, ay{0.0};
  double x{0.0}, y{0.0}, yaw{0.0};
  Eigen::Vector3d pose_var{Eigen::Vector3d::Zero()};
  // kWheel: rear wheel surface speed [m/s];  kSteer: steering angle [rad]
  double value{0.0};
};

struct Settings
{
  double imu_x{0.0}, imu_y{0.0};  ///< IMU position relative to the CoG [m]
  double pose_offset{-0.17145};

  double q_accel{0.10};           ///< [m/s^2/sqrt(Hz)] accelerometer noise + model error
  double q_rddot{25.0};           ///< [rad/s^3 /sqrt(Hz)] how fast the yaw accel changes
  double q_yaw_rate{0.02};        ///< [rad/s /sqrt(s)] slack in r' = rdot
  double q_gyro_bias{2.0e-4};     ///< [rad/s /sqrt(s)]
  double q_accel_bias{5.0e-3};    ///< [m/s^2 /sqrt(s)]
  double q_position{0.002};       ///< [m /sqrt(s)]

  double gyro_std{0.004};         ///< [rad/s] per sample

  bool use_wheel{true};
  double wheel_std{0.08};         ///< [m/s] at no acceleration
  double wheel_std_per_accel{0.06};  ///< [m/s per m/s^2]
  double wheel_max_accel{4.0};    ///< [m/s^2] above this the sample is ignored
  double wheel_gate{9.0};

  bool use_zupt{true};
  double zupt_wheel{0.05};        ///< [m/s]
  double zupt_gyro{0.05};         ///< [rad/s] |gyro - bias|
  double zupt_std{0.02};

  // ---- auxiliary single-track pseudo-measurement of the lateral acceleration
  //      (REAL TIME ONLY; assumes the tyre model, so never for identification)
  bool use_tyre_model{false};
  double tyre_ay_std{1.5};        ///< [m/s^2] trust in the model's lateral force
  double tyre_min_speed{2.0};     ///< [m/s]
  /// Used only while the tyres still answer to sideslip: near the peak
  /// |d ay / d vy| falls from ~15 to ~1 1/s and a small model error becomes a
  /// large jump in vy.
  double tyre_min_sensitivity{6.0};  ///< [1/s]
  double tyre_interval{0.04};     ///< [s] the model's error is correlated: not every sample

  double pose_gate{16.27};
  int reloc_count{5};
  double reloc_time{0.3};         ///< ... spanning at least this long [s] => jump accepted
  double reloc_consistency{0.20}; ///< [m] how much their innovation may vary
  double reloc_consistency_yaw{0.15};  ///< [rad]
  double dropout_time{0.35};      ///< [s] without an accepted pose => dead reckoning

  double init_speed_std{2.0};
  double init_gyro_bias_std{0.02};
  double init_accel_bias_std{0.3};

  double history{1.0};            ///< [s] how far back a late measurement may reach

  vehicle_dynamics::VehicleParams vehicle;
  vehicle_dynamics::TireParams tyre;
};

enum class PoseResult : uint8_t {kNone, kAccepted, kRejected, kRelocalised};

}  // namespace unicorn_se
