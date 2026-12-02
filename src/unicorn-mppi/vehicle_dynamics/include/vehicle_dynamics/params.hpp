#pragma once

namespace vehicle_dynamics
{

// The structs are templates only so the float rollout (rollout.hpp) can hold the
// SAME definitions as converted copies; the double aliases are the originals.

template<typename T>
struct VehicleParamsT
{
  T m{T(3.47)};        ///< total mass [kg]
  T Iz{T(0.04712)};    ///< yaw inertia about the CoG [kg m^2]
  T lf{T(0.15875)};    ///< CoG -> front axle [m]
  T lr{T(0.17145)};    ///< CoG -> rear axle [m]
  T h{T(0.074)};       ///< CoG height [m]
  T g{T(9.81)};        ///< gravity [m/s^2]
  T s_min{T(-0.4189)}; ///< steering limits [rad]
  T s_max{T(0.4189)};
  T sv_max{T(3.2)};    ///< steering rate limit [rad/s]
  T v_min{T(-5.0)};    ///< commanded speed limits [m/s]
  T v_max{T(20.0)};
  T v_switch{T(7.319)};
  T wheelbase() const { return lf + lr; }
};

template<typename T>
struct AxleTireT
{
  T B{T(3.1453)}, C{T(1.5)}, D{T(1.0489)}, E{T(0.0)};
};

template<typename T>
struct TireParamsT
{
  T mu{T(1.0489)};
  AxleTireT<T> front{T(3.145333), T(1.5), T(1.0489), T(0.0)};
  AxleTireT<T> rear{T(3.637467), T(1.5), T(1.0489), T(0.0)};
  T kx{T(15.0)};             ///< longitudinal slip stiffness per load [1/slip]
  T slip_v_ref{T(0.5)};      ///< speed floor of the slip-ratio denominator [m/s]
  T load_transfer_tau{T(0.02)};
  T blend_v_low{T(0.2)};
  T blend_v_high{T(0.5)};
  T lateral_tau{T(0.01)};    ///< time constant of the kinematic no-sideslip force [s]
};

template<typename T>
struct ActuatorParamsT
{
  T steer_delay{T(0.025)};   ///< pure transport delay [s]
  T steer_tau{T(0.02)};      ///< first-order servo lag [s]
  T speed_tau_accel{T(0.21)};
  T speed_tau_decel{T(0.0525)};
  T accel_limit{T(9.51)};    ///< [m/s^2]
  T decel_limit{T(9.51)};
  T command_timeout{T(0.25)};///< no command for this long => speed command 0 [s]
};

template<typename U, typename T>
VehicleParamsT<U> convert(const VehicleParamsT<T> & p)
{
  return {U(p.m), U(p.Iz), U(p.lf), U(p.lr), U(p.h), U(p.g), U(p.s_min), U(p.s_max),
    U(p.sv_max), U(p.v_min), U(p.v_max), U(p.v_switch)};
}

template<typename U, typename T>
AxleTireT<U> convert(const AxleTireT<T> & t)
{
  return {U(t.B), U(t.C), U(t.D), U(t.E)};
}

template<typename U, typename T>
TireParamsT<U> convert(const TireParamsT<T> & t)
{
  return {U(t.mu), convert<U>(t.front), convert<U>(t.rear), U(t.kx), U(t.slip_v_ref),
    U(t.load_transfer_tau), U(t.blend_v_low), U(t.blend_v_high), U(t.lateral_tau)};
}

template<typename U, typename T>
ActuatorParamsT<U> convert(const ActuatorParamsT<T> & a)
{
  return {U(a.steer_delay), U(a.steer_tau), U(a.speed_tau_accel), U(a.speed_tau_decel),
    U(a.accel_limit), U(a.decel_limit), U(a.command_timeout)};
}

using VehicleParams = VehicleParamsT<double>;
using AxleTire = AxleTireT<double>;
using TireParams = TireParamsT<double>;
using ActuatorParams = ActuatorParamsT<double>;

}  // namespace vehicle_dynamics
