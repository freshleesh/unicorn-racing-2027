#include "unicorn_state_estimation/smoother.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace unicorn_se
{
namespace
{
struct Record
{
  Kind kind;
  double t;
  State x_prior, x_post;
  Cov P_prior, P_post, F;
  double imu_ax, imu_ay, steer, wheel;
  bool have_steer;
  int segment;
};
}  // namespace

std::vector<SmoothedSample> smooth(
  Settings settings, std::vector<Measurement> measurements, double gyro_bias0, double ax_bias0,
  double ay_bias0, std::vector<PoseRecord> * poses)
{
  settings.use_tyre_model = false;   // the fit must not see the model it will fit
  std::stable_sort(
    measurements.begin(), measurements.end(),
    [](const Measurement & a, const Measurement & b) {return a.t < b.t;});
  Snapshot snap;
  snap.x[kBg] = gyro_bias0;
  snap.x[kBax] = ax_bias0;
  snap.x[kBay] = ay_bias0;
  snap.t = -1e18;
  std::vector<Record> records;
  records.reserve(measurements.size());
  for (const Measurement & z : measurements) {
    const bool was_initialised = snap.initialised;
    const StepInfo info = step(settings, snap, z);
    if (!snap.initialised) {continue;}
    if (poses && was_initialised && z.kind == Kind::kPose) {
      const double c = std::cos(info.x_prior[kPsi]), sn = std::sin(info.x_prior[kPsi]);
      const Eigen::Vector3d & y = info.pose_innovation;
      poses->push_back(
        {z.t, {c * y[0] + sn * y[1], -sn * y[0] + c * y[1], y[2]}, info.pose_nis, info.pose,
          info.x_prior[kVx], info.x_prior[kR]});
    }
    Record r;
    r.kind = z.kind;
    r.t = snap.t;
    r.x_prior = info.x_prior;
    r.P_prior = info.P_prior;
    r.F = info.F;
    if (records.empty()) {r.x_prior = snap.x; r.P_prior = snap.P; r.F.setIdentity();}
    r.x_post = snap.x;
    r.P_post = snap.P;
    r.imu_ax = z.kind == Kind::kImu ? z.ax : snap.ax;
    r.imu_ay = z.kind == Kind::kImu ? z.ay : snap.ay;
    r.steer = snap.steer;
    r.have_steer = snap.have_steer;
    r.wheel = snap.wheel;
    r.segment = snap.segment;
    records.push_back(r);
  }

  const size_t n = records.size();
  std::vector<State> xs(n);
  std::vector<Cov> Ps(n);
  for (size_t k = n; k-- > 0; ) {
    const Record & r = records[k];
    if (k + 1 == n || records[k + 1].segment != r.segment) {
      xs[k] = r.x_post;
      Ps[k] = r.P_post;
      continue;
    }
    const Record & next = records[k + 1];
    const Cov C = next.P_prior.ldlt().solve(next.F * r.P_post).transpose();
    State d = xs[k + 1] - next.x_prior;
    d[kPsi] = wrapAngle(d[kPsi]);
    xs[k] = r.x_post + C * d;
    xs[k][kPsi] = wrapAngle(xs[k][kPsi]);
    Ps[k] = r.P_post + C * (Ps[k + 1] - next.P_prior) * C.transpose();
    Ps[k] = 0.5 * (Ps[k] + Ps[k].transpose()).eval();
  }

  std::vector<SmoothedSample> out;
  for (size_t k = 0; k < n; ++k) {
    const Record & r = records[k];
    if (r.kind != Kind::kImu) {continue;}
    SmoothedSample s;
    s.t = r.t;
    s.x = xs[k];
    s.P = Ps[k];
    s.x_filtered = r.x_post;
    s.P_filtered = r.P_post;
    s.imu_ax = r.imu_ax;
    s.imu_ay = r.imu_ay;
    s.steer = r.steer;
    s.have_steer = r.have_steer;
    s.wheel = r.wheel;
    s.segment = r.segment;
    out.push_back(s);
  }
  return out;
}

Derived derive(
  const Settings & s, const SmoothedSample & sample, double accel_noise_std, double min_speed)
{
  Derived d;
  const double vx = sample.x[kVx], vy = sample.x[kVy];
  if (vx > min_speed) {
    d.beta = std::atan2(vy, vx);
    const double q = vx * vx + vy * vy;
    Eigen::Vector2d J(-vy / q, vx / q);
    Eigen::Matrix2d P;
    P << sample.P(kVx, kVx), sample.P(kVx, kVy), sample.P(kVy, kVx), sample.P(kVy, kVy);
    d.beta_std = std::sqrt(std::max(0.0, J.dot(P * J)));
  } else {
    d.beta = d.beta_std = std::numeric_limits<double>::quiet_NaN();
  }
  const Eigen::Vector2d a = cogAcceleration(s, sample.x, sample.imu_ax, sample.imu_ay);
  d.ax = a.x();
  d.ay = a.y();
  Eigen::Matrix<double, 2, kStates> J;
  J.setZero();
  for (int j : {kR, kRdot, kBax, kBay}) {
    State up = sample.x, down = sample.x;
    up[j] += 1e-6;
    down[j] -= 1e-6;
    J.col(j) = (cogAcceleration(s, up, sample.imu_ax, sample.imu_ay) -
      cogAcceleration(s, down, sample.imu_ax, sample.imu_ay)) / 2e-6;
  }
  const Eigen::Matrix2d C = J * sample.P * J.transpose();
  d.ax_std = std::sqrt(std::max(0.0, C(0, 0)) + accel_noise_std * accel_noise_std);
  d.ay_std = std::sqrt(std::max(0.0, C(1, 1)) + accel_noise_std * accel_noise_std);
  return d;
}

}  // namespace unicorn_se
