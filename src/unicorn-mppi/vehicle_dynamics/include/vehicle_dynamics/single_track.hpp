#pragma once
#include <algorithm>
#include <cmath>
#include "vehicle_dynamics/actuators.hpp"
#include "vehicle_dynamics/params.hpp"
#include "vehicle_dynamics/tire.hpp"

namespace vehicle_dynamics
{

/// Planar velocity of the centre of gravity, body frame (x forward, y left).
struct BodyVelocity { double vx{0.0}, vy{0.0}, yaw_rate{0.0}; };

struct AxleState
{
  double slip_angle{0.0};   ///< [rad], velocity direction relative to the wheel heading
  double slip_ratio{0.0};
  double fz{0.0};           ///< vertical load [N]
  double fx{0.0}, fy{0.0};  ///< tyre force in the WHEEL frame [N]
  double fx_body{0.0}, fy_body{0.0};
};

struct Forces
{
  AxleState front, rear;
  double dynamic_weight{0.0};
  double fx{0.0}, fy{0.0};  ///< sum in the body frame [N]
  double mz{0.0};           ///< yaw moment about the CoG [N m]
};

namespace detail
{
inline AxleState axleForce(
  const TireParams & t, const AxleTire & shape, double g, double fz,
  double u, double w, double wheel_speed, double weight)
{
  AxleState s;
  s.fz = fz;
  s.slip_angle = std::atan2(w, std::max(std::abs(u), 1e-3));
  s.slip_ratio = (wheel_speed - u) / std::max(std::abs(u), t.slip_v_ref);

  s.fx = fz * std::clamp(t.kx * s.slip_ratio, -t.mu, t.mu);

  const double fy_dynamic = fz * magicFormulaLateral(shape, s.slip_angle);
  const double fy_kinematic = std::clamp(-(fz / g) * w / t.lateral_tau, -t.mu * fz, t.mu * fz);
  s.fy = weight * fy_dynamic + (1.0 - weight) * fy_kinematic;

  applyFrictionCircle(t.mu * fz, s.fx, s.fy);
  return s;
}
}  // namespace detail

inline Forces computeForces(
  const VehicleParams & p, const TireParams & t, const BodyVelocity & v,
  double steer, double wheel_speed, double ax_for_load)
{
  Forces out;
  out.dynamic_weight = dynamicWeight(t, std::hypot(v.vx, v.vy));
  const AxleLoads fz = axleLoads(p, ax_for_load);

  const double c = std::cos(steer), s = std::sin(steer);
  const double vy_front = v.vy + p.lf * v.yaw_rate;
  const double vy_rear = v.vy - p.lr * v.yaw_rate;

  out.front = detail::axleForce(
    t, t.front, p.g, fz.front,
    v.vx * c + vy_front * s, -v.vx * s + vy_front * c, wheel_speed / c, out.dynamic_weight);
  out.rear = detail::axleForce(
    t, t.rear, p.g, fz.rear, v.vx, vy_rear, wheel_speed, out.dynamic_weight);

  out.front.fx_body = out.front.fx * c - out.front.fy * s;
  out.front.fy_body = out.front.fx * s + out.front.fy * c;
  out.rear.fx_body = out.rear.fx;
  out.rear.fy_body = out.rear.fy;

  out.fx = out.front.fx_body + out.rear.fx_body;
  out.fy = out.front.fy_body + out.rear.fy_body;
  out.mz = p.lf * out.front.fy_body - p.lr * out.rear.fy_body;
  return out;
}

inline double filterAx(const TireParams & t, double previous, double ax, double dt)
{
  return previous + (ax - previous) * dt / (t.load_transfer_tau + dt);
}

class SingleTrack
{
public:
  struct State
  {
    double x{0.0}, y{0.0}, yaw{0.0};  ///< CoG pose in the world
    BodyVelocity v;
    double ax_filtered{0.0};
    double time{0.0};
  };

  SingleTrack(VehicleParams p, TireParams t, ActuatorParams a) : p_(p), t_(t), a_(a) {}

  const Forces & step(double steer_cmd, double speed_cmd, double dt)
  {
    steering.command(state.time, steer_cmd);
    const double delta = steering.step(p_, a_, state.time, dt);
    const double vw = speed.step(p_, a_, speed_cmd, dt);
    forces_ = computeForces(p_, t_, state.v, delta, vw, state.ax_filtered);
    state.ax_filtered = filterAx(t_, state.ax_filtered, forces_.fx / p_.m, dt);

    const BodyVelocity v = state.v;
    state.v.vx += (forces_.fx / p_.m + v.vy * v.yaw_rate) * dt;
    state.v.vy += (forces_.fy / p_.m - v.vx * v.yaw_rate) * dt;
    state.v.yaw_rate += forces_.mz / p_.Iz * dt;
    state.yaw += state.v.yaw_rate * dt;
    state.x += (state.v.vx * std::cos(state.yaw) - state.v.vy * std::sin(state.yaw)) * dt;
    state.y += (state.v.vx * std::sin(state.yaw) + state.v.vy * std::cos(state.yaw)) * dt;
    state.time += dt;
    return forces_;
  }

  State state;
  SteeringActuator steering;
  SpeedActuator speed;

private:
  VehicleParams p_;
  TireParams t_;
  ActuatorParams a_;
  Forces forces_;
};

}  // namespace vehicle_dynamics
