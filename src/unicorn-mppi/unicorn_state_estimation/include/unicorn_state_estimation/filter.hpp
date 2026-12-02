#pragma once
#include <vector>
#include "unicorn_state_estimation/types.hpp"

namespace unicorn_se
{

struct PendingPose
{
  double t{0.0};
  Eigen::Vector3d innovation{Eigen::Vector3d::Zero()};
};

struct Snapshot
{
  bool initialised{false};
  double t{0.0};
  State x{State::Zero()};
  Cov P{Cov::Identity()};
  bool have_imu{false};
  double ax{0.0}, ay{0.0}, gyro{0.0};
  double steer{0.0};
  bool have_steer{false};
  double wheel{0.0};
  bool have_wheel{false};
  double last_pose_accepted{-1e9};
  std::vector<PendingPose> rejected;
  int segment{0};
  double last_tyre{-1e9};
};

struct StepInfo
{
  PoseResult pose{PoseResult::kNone};
  double pose_nis{0.0};
  Eigen::Vector3d pose_innovation{Eigen::Vector3d::Zero()};  ///< x, y [m, map], yaw [rad]
  bool wheel_used{false}, zupt_used{false}, tyre_used{false};
  State x_prior{State::Zero()};
  Cov P_prior{Cov::Identity()};
  Cov F{Cov::Identity()};
};

State propagateState(const Settings & s, const State & x, double ax, double ay, double dt);

void predict(const Settings & s, Snapshot & snap, double t, StepInfo * info = nullptr);

StepInfo step(const Settings & s, Snapshot & snap, const Measurement & z);

Eigen::Vector2d cogAcceleration(const Settings & s, const State & x, double ax, double ay);

}  // namespace unicorn_se
