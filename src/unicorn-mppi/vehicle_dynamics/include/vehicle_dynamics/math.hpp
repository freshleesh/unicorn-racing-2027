#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace vehicle_dynamics
{

struct StdMath
{
  static double atan(double x) {return std::atan(x);}
  static double sin(double x) {return std::sin(x);}
  static double cos(double x) {return std::cos(x);}
  static double sqrt(double x) {return std::sqrt(x);}
};

struct FastMath
{
  /// Abramowitz & Stegun 4.4.49-style minimax on [0, 1], reflected for |x| > 1.
  /// Error below 2e-5 rad, including the slope at the origin.
  static inline float atan(float x)
  {
    const float ax = std::fabs(x);
    const float z = ax > 1.0f ? 1.0f / ax : ax;
    const float z2 = z * z;
    const float p = z * (0.99997726f + z2 * (-0.33262347f + z2 * (0.19354346f +
      z2 * (-0.11643287f + z2 * (0.05265332f + z2 * -0.01172120f)))));
    const float r = ax > 1.0f ? 1.57079633f - p : p;
    return std::copysign(r, x);
  }
  static inline float sin(float a)
  {
    const float k = std::nearbyintf(a * 0.15915494f);
    float x = a - k * 6.28318531f;                    // [-pi, pi]
    x = x > 1.57079633f ? 3.14159265f - x : x;
    x = x < -1.57079633f ? -3.14159265f - x : x;      // [-pi/2, pi/2]
    const float x2 = x * x;
    return x * (1.0f + x2 * (-0.16666667f + x2 * (0.00833333f +
           x2 * (-0.00019841f + x2 * 0.0000027557f))));
  }
  static inline float cos(float a) {return sin(a + 1.57079633f);}
  static inline float sqrt(float x) {return std::sqrt(x);}
  static inline float exp(float x)
  {
    const float y = x < -80.0f ? -80.0f : (x > 80.0f ? 80.0f : x);
    const float t = y * 1.44269504f;
    const float whole = std::floor(t);
    const float f = t - whole;
    const float p = 1.0f + f * (0.69583282f + f * (0.22606716f + f * 0.07802452f));
    union {float value; int32_t bits;} scale;
    scale.bits = (static_cast<int32_t>(whole) + 127) << 23;
    return x < -80.0f ? 0.0f : p * scale.value;
  }
};

}  // namespace vehicle_dynamics
