#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "vehicle_dynamics/params.hpp"
#include "vehicle_dynamics/single_track.hpp"
#include "vehicle_dynamics/tire.hpp"

namespace unicorn_friction_estimation
{

struct Sample
{
  double vx{0.0}, vy{0.0}, yaw_rate{0.0};
  double steer{0.0};
  double ax{0.0}, ay{0.0};  ///< acceleration of the CoG, body frame [m/s^2]
  double yaw_accel{0.0};  ///< [rad/s^2]
  /// driven-wheel surface speed [m/s]; NaN = unknown
  double wheel_speed{std::numeric_limits<double>::quiet_NaN()};
};

struct Estimate
{
  double grip{1.0}, cornering{1.0};
  double grip_std{0.0}, cornering_std{0.0};
  int samples{0};
};

class GripEstimator
{
public:
  struct Config
  {
    // symmetric about 1, so that the prior alone estimates exactly nominal
    double grip_min{0.5}, grip_max{1.5}, grip_step{0.025};
    double cornering_min{0.6}, cornering_max{1.4}, cornering_step{0.05};
    // Grip above nominal cannot be told apart without driving at that limit; 0.2
    // let the estimate drift to 1.08 on the nominal car
    double grip_prior_std{0.12}, cornering_prior_std{0.15};
    double sigma_ay{0.8};         ///< [m/s^2] residual scale
    double sigma_yaw_accel{5.0};  ///< [rad/s^2]
    double temper{0.25};          ///< successive samples are not independent
    double forget{0.995};
    double huber{2.0};
    double min_speed{1.5};        ///< [m/s]
    double min_ay{1.5};           ///< [m/s^2] less says nothing about the tyres
    double max_ax{5.0};           ///< [m/s^2] combined slip is not what this fits
  };

  GripEstimator(
    const vehicle_dynamics::VehicleParams & vehicle,
    const vehicle_dynamics::TireParams & tire, const Config & config)
  : vehicle_(vehicle), tire_(tire), config_(config)
  {
    for (double g = config_.grip_min; g <= config_.grip_max + 1e-9; g += config_.grip_step) {
      grips_.push_back(g);
    }
    for (double c = config_.cornering_min; c <= config_.cornering_max + 1e-9;
      c += config_.cornering_step)
    {
      cornerings_.push_back(c);
    }
    log_likelihood_.assign(grips_.size() * cornerings_.size(), 0.0);
    for (const double grip : grips_) {
      for (const double cornering : cornerings_) {tyres_.push_back(scaled(tire_, grip, cornering));}
    }
  }

  bool update(const Sample & s)
  {
    if (s.vx < config_.min_speed || std::fabs(s.ay) < config_.min_ay ||
      std::fabs(s.ax) > config_.max_ax || !std::isfinite(s.vy + s.ay + s.yaw_accel + s.steer))
    {
      return false;
    }
    const bool with_wheel = std::isfinite(s.wheel_speed);
    const vehicle_dynamics::BodyVelocity velocity{s.vx, s.vy, s.yaw_rate};
    const double c = std::cos(s.steer), sn = std::sin(s.steer);
    const double front_vy = s.vy + vehicle_.lf * s.yaw_rate;
    const double alpha_front = std::atan2(
      -s.vx * sn + front_vy * c, std::max(s.vx * c + front_vy * sn, 1e-3));
    const double alpha_rear = std::atan2(s.vy - vehicle_.lr * s.yaw_rate, std::max(s.vx, 1e-3));
    const auto load = vehicle_dynamics::axleLoads(vehicle_, s.ax);
    for (size_t cell = 0; cell < tyres_.size(); ++cell) {
      const auto & tyre = tyres_[cell];
      double ay = 0.0, yaw_accel = 0.0;
      if (with_wheel) {
        const auto f = vehicle_dynamics::computeForces(
          vehicle_, tyre, velocity, s.steer, s.wheel_speed, s.ax);
        ay = f.fy / vehicle_.m;
        yaw_accel = f.mz / vehicle_.Iz;
      } else {
        const double front = load.front * vehicle_dynamics::magicFormulaLateral(
          tyre.front, alpha_front);
        const double rear = load.rear * vehicle_dynamics::magicFormulaLateral(
          tyre.rear, alpha_rear);
        ay = (front * c + rear) / vehicle_.m;
        yaw_accel = (vehicle_.lf * front * c - vehicle_.lr * rear) / vehicle_.Iz;
      }
      log_likelihood_[cell] = config_.forget * log_likelihood_[cell] - config_.temper *
        (loss((s.ay - ay) / config_.sigma_ay) +
        loss((s.yaw_accel - yaw_accel) / config_.sigma_yaw_accel));
    }
    ++samples_;
    return true;
  }

  Estimate estimate() const
  {
    std::vector<double> log_p(log_likelihood_.size());
    size_t cell = 0;
    for (const double grip : grips_) {
      for (const double cornering : cornerings_) {
        const double a = (grip - 1.0) / config_.grip_prior_std;
        const double b = (cornering - 1.0) / config_.cornering_prior_std;
        log_p[cell] = log_likelihood_[cell] - 0.5 * (a * a + b * b);
        ++cell;
      }
    }
    const double highest = *std::max_element(log_p.begin(), log_p.end());
    double sum = 0, g1 = 0, g2 = 0, c1 = 0, c2 = 0;
    cell = 0;
    for (const double grip : grips_) {
      for (const double cornering : cornerings_) {
        const double p = std::exp(log_p[cell++] - highest);
        sum += p;
        g1 += p * grip; g2 += p * grip * grip;
        c1 += p * cornering; c2 += p * cornering * cornering;
      }
    }
    Estimate out;
    out.grip = g1 / sum;
    out.cornering = c1 / sum;
    out.grip_std = std::sqrt(std::max(g2 / sum - out.grip * out.grip, 0.0));
    out.cornering_std = std::sqrt(std::max(c2 / sum - out.cornering * out.cornering, 0.0));
    out.samples = samples_;
    return out;
  }

  const std::vector<double> & grips() const {return grips_;}
  const std::vector<double> & cornerings() const {return cornerings_;}
  const std::vector<double> & logLikelihood() const {return log_likelihood_;}

  void reset()
  {
    std::fill(log_likelihood_.begin(), log_likelihood_.end(), 0.0);
    samples_ = 0;
  }

private:
  static vehicle_dynamics::TireParams scaled(
    vehicle_dynamics::TireParams t, double grip, double cornering)
  {
    t.mu *= grip;
    for (auto * axle : {&t.front, &t.rear}) {
      axle->D *= grip;
      axle->B *= cornering / grip;
    }
    return t;
  }

  double loss(double r) const
  {
    const double a = std::fabs(r);
    return a <= config_.huber ? 0.5 * r * r : config_.huber * (a - 0.5 * config_.huber);
  }

  vehicle_dynamics::VehicleParams vehicle_;
  vehicle_dynamics::TireParams tire_;
  Config config_;
  std::vector<double> grips_, cornerings_, log_likelihood_;
  std::vector<vehicle_dynamics::TireParams> tyres_;
  int samples_{0};
};

}  // namespace unicorn_friction_estimation
