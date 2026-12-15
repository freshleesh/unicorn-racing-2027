#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <utility>
#include "vehicle_dynamics/params.hpp"

namespace vehicle_dynamics
{

template<class T>
inline T steeringStep(
  const VehicleParamsT<T> & p, const ActuatorParamsT<T> & a, T angle, T target, T dt)
{
  const T lagged = (target - angle) * dt / (a.steer_tau + dt);
  angle += std::min(std::max(lagged, -p.sv_max * dt), p.sv_max * dt);
  return std::min(std::max(angle, p.s_min), p.s_max);
}

/// servo = gain * angle + offset, as the VESC driver (vesc.yaml) computes it.
struct ServoMap
{
  double gain{1.0}, offset{0.0};
};

/// The car's real linkage: wheel angle = scale * (angle the driver decodes) + offset.
struct SteeringLink
{
  double scale{1.0}, offset{0.0};
};

inline double wheelAngleTarget(double servo, const ServoMap & driver, const SteeringLink & link)
{
  const double decoded = (servo - driver.offset) / driver.gain;
  return link.scale * decoded + link.offset;
}

/// For a linkage that turns less to the right than the driver's single gain assumes (wheel = right_gain * command).
inline double wheelFromCommand(double command, double right_gain)
{
  return command < 0.0 ? command * right_gain : command;
}

inline double commandFromWheel(double wheel, double right_gain)
{
  return wheel < 0.0 ? wheel / right_gain : wheel;
}

struct Resistance
{
  double rolling_accel{0.0};       ///< [m/s^2]
  double drag{0.0};                ///< [1/m]
};

inline double resistanceAccel(const Resistance & r, double vx)
{
  return -(r.rolling_accel * std::tanh(vx / 0.05) + r.drag * vx * std::fabs(vx));
}

template<class T>
inline T speedStep(
  const VehicleParamsT<T> & p, const ActuatorParamsT<T> & a, T speed, T command, T dt)
{
  const T target = std::min(std::max(command, p.v_min), p.v_max);
  const bool braking = speed * (target - speed) < T(0);
  const T magnitude = std::fabs(speed);
  const T limit = braking ? a.decel_limit :
    a.accel_limit * (magnitude > p.v_switch ? p.v_switch / magnitude : T(1));
  const T tau = braking ? a.speed_tau_decel : a.speed_tau_accel;
  const T rate = std::min(std::max((target - speed) / (tau + dt), -limit), limit);
  return speed + rate * dt;
}

class SteeringActuator
{
public:
  /// Record a command issued at time `t` [s].
  void command(double t, double angle) { queue_.emplace_back(t, angle); }

  double step(const VehicleParams & p, const ActuatorParams & a, double t, double dt)
  {
    while (!queue_.empty() && queue_.front().first <= t - a.steer_delay + 5e-7) {
      target_ = std::clamp(queue_.front().second, p.s_min, p.s_max);
      queue_.pop_front();
    }
    angle_ = steeringStep(p, a, angle_, target_, dt);
    return angle_;
  }

  double angle() const { return angle_; }
  void reset(double angle = 0.0) { queue_.clear(); target_ = angle_ = angle; }

private:
  std::deque<std::pair<double, double>> queue_;
  double target_{0.0};
  double angle_{0.0};
};

class SpeedActuator
{
public:
  double step(const VehicleParams & p, const ActuatorParams & a, double command, double dt)
  {
    speed_ = speedStep(p, a, speed_, command, dt);
    return speed_;
  }

  double speed() const { return speed_; }
  void reset(double speed = 0.0) { speed_ = speed; }

private:
  double speed_{0.0};
};

}  // namespace vehicle_dynamics
