#pragma once
#include <algorithm>
#include <cmath>
#include "vehicle_dynamics/math.hpp"
#include "vehicle_dynamics/params.hpp"

namespace vehicle_dynamics
{

/// Normalised lateral force Fy/Fz for slip angle `alpha` [rad]. Opposes the slip.
template<class M, class T>
inline T magicFormula(const AxleTireT<T> & t, T alpha)
{
  const T x = t.B * alpha;
  // E = 0 drops the inner term exactly; skipping its atan matters in the rollout,
  // where the (loop-invariant) test is hoisted out of the vectorised loop
  const T inner = t.E == T(0) ? x : x - t.E * (x - M::atan(x));
  return -t.D * M::sin(t.C * M::atan(inner));
}

inline double magicFormulaLateral(const AxleTire & t, double alpha)
{
  return magicFormula<StdMath, double>(t, alpha);
}

struct AxleLoads { double front, rear; };

template<class T>
inline T frontAxleLoad(const VehicleParamsT<T> & p, T ax)
{
  return std::min(std::max(p.m * (p.g * p.lr - ax * p.h) / p.wheelbase(), T(0)), p.m * p.g);
}

inline AxleLoads axleLoads(const VehicleParams & p, double ax)
{
  const double front = frontAxleLoad(p, ax);
  return {front, p.m * p.g - front};
}

/// Scale (fx, fy) back onto the circle of radius `limit` if they exceed it.
/// Both are scaled by the same factor, so the force keeps its direction.
template<class M, class T>
inline void frictionCircle(T limit, T & fx, T & fy)
{
  const T mag = M::sqrt(fx * fx + fy * fy);
  const T k = mag > limit && mag > T(0) ? limit / mag : T(1);
  fx *= k;
  fy *= k;
}

inline void applyFrictionCircle(double limit, double & fx, double & fy)
{
  frictionCircle<StdMath, double>(limit, fx, fy);
}

template<class T>
inline T dynamicWeight(const TireParamsT<T> & t, T speed)
{
  const T s = std::min(
    std::max((speed - t.blend_v_low) / (t.blend_v_high - t.blend_v_low), T(0)), T(1));
  return s * s * (T(3) - T(2) * s);
}

}  // namespace vehicle_dynamics
