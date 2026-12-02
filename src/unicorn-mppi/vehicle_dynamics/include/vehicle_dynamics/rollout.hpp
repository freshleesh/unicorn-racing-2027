#pragma once
#include <algorithm>
#include <cmath>
#include "vehicle_dynamics/actuators.hpp"
#include "vehicle_dynamics/math.hpp"
#include "vehicle_dynamics/params.hpp"
#include "vehicle_dynamics/tire.hpp"

namespace vehicle_dynamics
{

struct RolloutParamsF
{
  VehicleParamsT<float> vehicle;
  TireParamsT<float> tire;
  ActuatorParamsT<float> actuator;
};

inline RolloutParamsF makeRolloutParams(
  const VehicleParams & v, const TireParams & t, const ActuatorParams & a)
{
  return {convert<float>(v), convert<float>(t), convert<float>(a)};
}

struct RolloutStateF
{
  float x{0.0f}, y{0.0f}, yaw{0.0f};
  float vx{0.0f}, vy{0.0f}, yaw_rate{0.0f};
  float steer{0.0f};
  float wheel_speed{0.0f};
  float ax{0.0f};
};

namespace detail
{
/// Force of one axle in its wheel frame; u, w are the contact-patch velocity.
template<class M>
inline void rolloutAxle(
  const TireParamsT<float> & t, const AxleTireT<float> & shape, float g, float fz,
  float u, float w, float wheel_speed, float weight, float h, float & fx, float & fy)
{
  const float alpha = M::atan(w / std::max(std::fabs(u), 1e-3f));

  const float vref = std::max(std::fabs(u), t.slip_v_ref);
  const float slip = (wheel_speed - u) / vref;
  const float damping = 1.0f / (1.0f + h * t.kx * g / vref);
  fx = fz * std::min(std::max(t.kx * slip * damping, -t.mu), t.mu);

  const float fy_dynamic = fz * magicFormula<M, float>(shape, alpha);
  const float fy_kinematic = std::min(
    std::max(-(fz / g) * w / (t.lateral_tau + h), -t.mu * fz), t.mu * fz);
  fy = weight * fy_dynamic + (1.0f - weight) * fy_kinematic;

  frictionCircle<M, float>(t.mu * fz, fx, fy);
}
}  // namespace detail

template<class M = FastMath>
inline void rolloutStep(
  const RolloutParamsF & p, RolloutStateF & s, float steer_target, float speed_cmd, float h)
{
  const VehicleParamsT<float> & v = p.vehicle;
  const TireParamsT<float> & t = p.tire;

  const float target = std::min(std::max(steer_target, v.s_min), v.s_max);
  s.steer = steeringStep(v, p.actuator, s.steer, target, h);
  s.wheel_speed = speedStep(v, p.actuator, s.wheel_speed, speed_cmd, h);

  const float weight = dynamicWeight(t, M::sqrt(s.vx * s.vx + s.vy * s.vy));
  const float fz_front = frontAxleLoad(v, s.ax);
  const float fz_rear = v.m * v.g - fz_front;

  const float c = M::cos(s.steer), sn = M::sin(s.steer);
  const float vy_front = s.vy + v.lf * s.yaw_rate;
  const float vy_rear = s.vy - v.lr * s.yaw_rate;

  float ffx, ffy, rfx, rfy;
  detail::rolloutAxle<M>(
    t, t.front, v.g, fz_front, s.vx * c + vy_front * sn, -s.vx * sn + vy_front * c,
    s.wheel_speed / c, weight, h, ffx, ffy);
  detail::rolloutAxle<M>(
    t, t.rear, v.g, fz_rear, s.vx, vy_rear, s.wheel_speed, weight, h, rfx, rfy);

  const float front_x = ffx * c - ffy * sn;
  const float front_y = ffx * sn + ffy * c;
  const float fx = front_x + rfx;
  const float fy = front_y + rfy;
  const float mz = v.lf * front_y - v.lr * rfy;

  s.ax += (fx / v.m - s.ax) * h / (t.load_transfer_tau + h);

  const float vx = s.vx, vy = s.vy, r = s.yaw_rate;
  s.vx += (fx / v.m + vy * r) * h;
  s.vy += (fy / v.m - vx * r) * h;
  s.yaw_rate += mz / v.Iz * h;
  s.yaw += s.yaw_rate * h;
  const float cy = M::cos(s.yaw), sy = M::sin(s.yaw);
  s.x += (s.vx * cy - s.vy * sy) * h;
  s.y += (s.vx * sy + s.vy * cy) * h;
}

}  // namespace vehicle_dynamics
