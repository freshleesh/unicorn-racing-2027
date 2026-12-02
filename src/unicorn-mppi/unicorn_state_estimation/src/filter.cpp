#include "unicorn_state_estimation/filter.hpp"

#include <algorithm>
#include <cmath>

#include "vehicle_dynamics/single_track.hpp"

namespace unicorn_se
{
namespace
{
/// Acceleration the IMU's mounting point has on top of the CoG's: rdot x d - r^2 d.
Eigen::Vector2d lever(const Settings & s, double r, double rdot)
{
  return {-rdot * s.imu_y - r * r * s.imu_x, rdot * s.imu_x - r * r * s.imu_y};
}

template<int M>
void update(
  State & x, Cov & P, const Eigen::Matrix<double, M, 1> & y,
  const Eigen::Matrix<double, M, kStates> & H, const Eigen::Matrix<double, M, M> & R)
{
  const Eigen::Matrix<double, M, M> S = H * P * H.transpose() + R;
  const Eigen::Matrix<double, kStates, M> K = P * H.transpose() * S.inverse();
  x += K * y;
  x[kPsi] = wrapAngle(x[kPsi]);
  const Cov IKH = Cov::Identity() - K * H;
  P = IKH * P * IKH.transpose() + K * R * K.transpose();
  P = 0.5 * (P + P.transpose()).eval();
}

template<int M>
double nis(const Cov & P, const Eigen::Matrix<double, M, 1> & y,
  const Eigen::Matrix<double, M, kStates> & H, const Eigen::Matrix<double, M, M> & R)
{
  return y.dot((H * P * H.transpose() + R).ldlt().solve(y));
}

void initialise(const Settings & s, Snapshot & snap, const Measurement & pose)
{
  const State prior = snap.x;
  snap.x.setZero();
  snap.x[kBg] = prior[kBg]; snap.x[kBax] = prior[kBax]; snap.x[kBay] = prior[kBay];
  snap.x[kPsi] = wrapAngle(pose.yaw);
  snap.x[kPx] = pose.x - s.pose_offset * std::cos(pose.yaw);
  snap.x[kPy] = pose.y - s.pose_offset * std::sin(pose.yaw);
  snap.x[kVx] = snap.have_wheel ? snap.wheel : 0.0;
  snap.x[kR] = snap.have_imu ? snap.gyro - snap.x[kBg] : 0.0;
  State sd;
  sd[kPx] = sd[kPy] = std::sqrt(std::max(pose.pose_var[0], pose.pose_var[1])) + 0.02;
  sd[kPsi] = std::sqrt(pose.pose_var[2]) + 0.01;
  sd[kVx] = snap.have_wheel ? 0.3 : s.init_speed_std;
  sd[kVy] = 0.5;
  sd[kR] = 0.1;
  sd[kRdot] = 3.0;
  sd[kBg] = s.init_gyro_bias_std;
  sd[kBax] = sd[kBay] = s.init_accel_bias_std;
  snap.P = sd.array().square().matrix().asDiagonal();
  snap.initialised = true;
  snap.t = pose.t;
  snap.last_pose_accepted = pose.t;
  snap.rejected.clear();
}

void poseUpdate(const Settings & s, Snapshot & snap, const Measurement & z, StepInfo & info)
{
  const double c = std::cos(snap.x[kPsi]), sn = std::sin(snap.x[kPsi]);
  Eigen::Vector3d y(
    z.x - (snap.x[kPx] + s.pose_offset * c), z.y - (snap.x[kPy] + s.pose_offset * sn),
    wrapAngle(z.yaw - snap.x[kPsi]));
  Eigen::Matrix<double, 3, kStates> H;
  H.setZero();
  H(0, kPx) = 1.0; H(0, kPsi) = -s.pose_offset * sn;
  H(1, kPy) = 1.0; H(1, kPsi) = s.pose_offset * c;
  H(2, kPsi) = 1.0;
  const Eigen::Matrix3d R = z.pose_var.cwiseMax(1e-8).asDiagonal();
  info.pose_nis = nis<3>(snap.P, y, H, R);
  info.pose_innovation = y;
  if (info.pose_nis <= s.pose_gate) {
    update<3>(snap.x, snap.P, y, H, R);
    snap.rejected.clear();
    snap.last_pose_accepted = z.t;
    info.pose = PoseResult::kAccepted;
    return;
  }
  // Rejected. If it keeps happening and the offset stays the same, the
  // localisation has moved (relocalised): follow it.
  info.pose = PoseResult::kRejected;
  snap.rejected.push_back({z.t, y});
  const auto consistent = [&](const PendingPose & p) {
      return std::hypot(p.innovation[0] - y[0], p.innovation[1] - y[1]) <= s.reloc_consistency &&
             std::fabs(wrapAngle(p.innovation[2] - y[2])) <= s.reloc_consistency_yaw;
    };
  // keep only the run of rejections that agrees with the newest one
  auto first = snap.rejected.end();
  while (first != snap.rejected.begin() && consistent(*(first - 1))) {--first;}
  snap.rejected.erase(snap.rejected.begin(), first);
  if (static_cast<int>(snap.rejected.size()) < s.reloc_count ||
    z.t - snap.rejected.front().t < s.reloc_time)
  {
    return;
  }
  snap.x[kPsi] = wrapAngle(z.yaw);
  snap.x[kPx] = z.x - s.pose_offset * std::cos(z.yaw);
  snap.x[kPy] = z.y - s.pose_offset * std::sin(z.yaw);
  for (int i : {kPx, kPy, kPsi}) {
    snap.P.row(i).setZero();
    snap.P.col(i).setZero();
  }
  snap.P(kPx, kPx) = snap.P(kPy, kPy) = 4.0 * std::max(z.pose_var[0], z.pose_var[1]);
  snap.P(kPsi, kPsi) = 4.0 * z.pose_var[2] + 1e-6;
  ++snap.segment;
  snap.rejected.clear();
  snap.last_pose_accepted = z.t;
  info.pose = PoseResult::kRelocalised;
}

void tyreUpdate(const Settings & s, Snapshot & snap, StepInfo & info)
{
  if (!s.use_tyre_model || !snap.have_steer || snap.x[kVx] < s.tyre_min_speed ||
    snap.t - snap.last_tyre < s.tyre_interval - 1e-6)
  {
    return;
  }
  const double wheel = snap.have_wheel ? snap.wheel : snap.x[kVx];
  const auto h = [&](const State & x) {
      const vehicle_dynamics::BodyVelocity v{x[kVx], x[kVy], x[kR]};
      const double ax_load = cogAcceleration(s, x, snap.ax, snap.ay).x();
      const auto f = vehicle_dynamics::computeForces(
        s.vehicle, s.tyre, v, snap.steer, wheel, ax_load);
      return f.fy / s.vehicle.m + x[kBay] + lever(s, x[kR], x[kRdot]).y();
    };
  Eigen::Matrix<double, 1, kStates> H;
  H.setZero();
  for (int j : {kVx, kVy, kR, kRdot, kBay}) {
    State up = snap.x, down = snap.x;
    up[j] += 1e-5;
    down[j] -= 1e-5;
    H[j] = (h(up) - h(down)) / 2e-5;
  }
  if (std::fabs(H[kVy]) < s.tyre_min_sensitivity) {return;}
  snap.last_tyre = snap.t;
  Eigen::Matrix<double, 1, 1> y, R;
  y[0] = snap.ay - h(snap.x);
  R(0, 0) = s.tyre_ay_std * s.tyre_ay_std;
  update<1>(snap.x, snap.P, y, H, R);
  info.tyre_used = true;
}
}  // namespace

State propagateState(const Settings & s, const State & x, double ax, double ay, double dt)
{
  State n = x;
  const double rm = x[kR] + 0.5 * x[kRdot] * dt;
  const Eigen::Vector2d l = lever(s, rm, x[kRdot]);
  const double acx = ax - x[kBax] - l.x(), acy = ay - x[kBay] - l.y();
  const double vxm = x[kVx] + 0.5 * dt * (acx + rm * x[kVy]);
  const double vym = x[kVy] + 0.5 * dt * (acy - rm * x[kVx]);
  n[kVx] = x[kVx] + dt * (acx + rm * vym);
  n[kVy] = x[kVy] + dt * (acy - rm * vxm);
  const double psim = x[kPsi] + 0.5 * dt * rm;
  n[kPx] = x[kPx] + dt * (std::cos(psim) * vxm - std::sin(psim) * vym);
  n[kPy] = x[kPy] + dt * (std::sin(psim) * vxm + std::cos(psim) * vym);
  n[kPsi] = wrapAngle(x[kPsi] + dt * rm);
  n[kR] = x[kR] + dt * x[kRdot];
  return n;
}

Eigen::Vector2d cogAcceleration(const Settings & s, const State & x, double ax, double ay)
{
  const Eigen::Vector2d l = lever(s, x[kR], x[kRdot]);
  return {ax - x[kBax] - l.x(), ay - x[kBay] - l.y()};
}

void predict(const Settings & s, Snapshot & snap, double t, StepInfo * info)
{
  const double dt = t - snap.t;
  if (!snap.initialised || dt <= 0.0) {
    if (info) {info->x_prior = snap.x; info->P_prior = snap.P; info->F.setIdentity();}
    snap.t = std::max(snap.t, t);
    return;
  }
  // long gaps in small steps: the linearisation holds only over short ones
  const int n = std::max(1, static_cast<int>(std::ceil(dt / 0.01)));
  const double h = dt / n;
  Cov F_total = Cov::Identity();
  for (int k = 0; k < n; ++k) {
    Cov F;
    for (int j = 0; j < kStates; ++j) {
      State up = snap.x, down = snap.x;
      up[j] += 1e-6;
      down[j] -= 1e-6;
      State col = propagateState(s, up, snap.ax, snap.ay, h) -
        propagateState(s, down, snap.ax, snap.ay, h);
      col[kPsi] = wrapAngle(col[kPsi]);
      F.col(j) = col / 2e-6;
    }
    snap.x = propagateState(s, snap.x, snap.ax, snap.ay, h);
    State q;
    q.setZero();
    q[kPx] = q[kPy] = s.q_position;
    q[kVx] = q[kVy] = s.q_accel;
    q[kR] = s.q_yaw_rate;
    q[kRdot] = s.q_rddot;
    q[kBg] = s.q_gyro_bias;
    q[kBax] = q[kBay] = s.q_accel_bias;
    snap.P = F * snap.P * F.transpose();
    snap.P.diagonal() += q.array().square().matrix() * h;
    F_total = F * F_total;
  }
  snap.t = t;
  if (info) {info->x_prior = snap.x; info->P_prior = snap.P; info->F = F_total;}
}

StepInfo step(const Settings & s, Snapshot & snap, const Measurement & z)
{
  StepInfo info;
  if (!snap.initialised) {
    switch (z.kind) {
      case Kind::kImu: snap.have_imu = true; snap.ax = z.ax; snap.ay = z.ay; snap.gyro = z.gyro; break;
      case Kind::kWheel: snap.have_wheel = true; snap.wheel = z.value; break;
      case Kind::kSteer: snap.have_steer = true; snap.steer = z.value; break;
      case Kind::kPose:
        if (snap.have_imu) {
          initialise(s, snap, z);
          info.pose = PoseResult::kAccepted;
        }
        break;
    }
    snap.t = std::max(snap.t, z.t);
    info.x_prior = snap.x;
    info.P_prior = snap.P;
    return info;
  }

  if (z.kind == Kind::kImu && snap.have_imu) {
    const double ax = 0.5 * (snap.ax + z.ax), ay = 0.5 * (snap.ay + z.ay);
    Snapshot & m = snap;
    m.ax = ax;
    m.ay = ay;
  }
  predict(s, snap, z.t, &info);

  switch (z.kind) {
    case Kind::kImu: {
        snap.have_imu = true;
        snap.ax = z.ax;
        snap.ay = z.ay;
        snap.gyro = z.gyro;
        Eigen::Matrix<double, 1, kStates> H;
        H.setZero();
        H[kR] = 1.0;
        H[kBg] = 1.0;
        Eigen::Matrix<double, 1, 1> y, R;
        y[0] = z.gyro - snap.x[kR] - snap.x[kBg];
        R(0, 0) = s.gyro_std * s.gyro_std;
        update<1>(snap.x, snap.P, y, H, R);
        if (s.use_zupt && snap.have_wheel && std::fabs(snap.wheel) < s.zupt_wheel &&
          std::fabs(z.gyro - snap.x[kBg]) < s.zupt_gyro)
        {
          Eigen::Matrix<double, 3, kStates> Z;
          Z.setZero();
          Z(0, kVx) = Z(1, kVy) = Z(2, kR) = 1.0;
          const Eigen::Vector3d residual(-snap.x[kVx], -snap.x[kVy], -snap.x[kR]);
          const Eigen::Matrix3d Rz = Eigen::Matrix3d::Identity() * s.zupt_std * s.zupt_std;
          update<3>(snap.x, snap.P, residual, Z, Rz);
          info.zupt_used = true;
        } else {
          tyreUpdate(s, snap, info);
        }
        break;
      }
    case Kind::kPose:
      poseUpdate(s, snap, z, info);
      break;
    case Kind::kWheel: {
        snap.have_wheel = true;
        snap.wheel = z.value;
        if (!s.use_wheel || !snap.have_imu) {break;}
        const double accel = std::fabs(cogAcceleration(s, snap.x, snap.ax, snap.ay).x());
        if (accel > s.wheel_max_accel) {break;}
        Eigen::Matrix<double, 1, kStates> H;
        H.setZero();
        H[kVx] = 1.0;
        Eigen::Matrix<double, 1, 1> y, R;
        y[0] = z.value - snap.x[kVx];
        R(0, 0) = std::pow(s.wheel_std + s.wheel_std_per_accel * accel, 2);
        if (nis<1>(snap.P, y, H, R) > s.wheel_gate) {break;}
        update<1>(snap.x, snap.P, y, H, R);
        info.wheel_used = true;
        break;
      }
    case Kind::kSteer:
      snap.have_steer = true;
      snap.steer = z.value;
      break;
  }
  return info;
}

}  // namespace unicorn_se
