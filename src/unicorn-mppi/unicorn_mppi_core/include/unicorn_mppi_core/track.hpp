#pragma once
#include <cmath>
#include <string>
#include <vector>

namespace unicorn_mppi
{

struct Waypoint
{
  double x{0.0}, y{0.0};
  double d_left{1.0}, d_right{1.0};  ///< distance from the line to each bound [m]
  double speed{1.0};                 ///< reference speed [m/s]
};

/// maps/<map>/raceline/raceline.csv: columns x_m, y_m, vx_mps, d_left, d_right are used.
std::vector<Waypoint> loadRacelineCsv(const std::string & path);

struct Frenet
{
  float s{0.0f};
  float d{0.0f};
  float epsi{0.0f};   ///< heading relative to the line, [-pi, pi]
  int index{0};
};

class Track
{
public:
  explicit Track(const std::vector<Waypoint> & points, double spacing = 0.1);

  int size() const {return static_cast<int>(x_.size());}
  float spacing() const {return ds_;}
  float length() const {return length_;}

  /// Exhaustive search. Only for the first projection or after a jump.
  int nearestIndex(float x, float y) const;
  /// Local projection from `hint`: it walks along the line, so it cannot jump to
  /// another part of the track that happens to be closer (parallel straights).
  Frenet project(float x, float y, float yaw, int hint) const;

  void projectBlock(
    int count, const float * x, const float * y, const float * yaw, int * index,
    float * s, float * d, float * epsi) const;

  /// Interpolated quantities at arc length s (any value, wrapped).
  float leftBound(float s) const {return interpolate(left_, s);}
  float rightBound(float s) const {return interpolate(right_, s);}
  float speed(float s) const {return interpolate(speed_, s);}
  void toCartesian(float s, float d, float & x, float & y, float & heading) const;
  float arcDifference(float a, float b) const
  {
    const float d = a - b;
    return d - length_ * std::floor(d / length_ + 0.5f);
  }
  float wrapArc(float s) const;

  const float * lefts() const {return left_.data();}
  const float * rights() const {return right_.data();}
  const float * speeds() const {return speed_.data();}

private:
  float interpolate(const std::vector<float> & v, float s) const;

  float ds_{0.1f}, length_{0.0f};
  std::vector<float> x_, y_, cos_, sin_, psi_, curvature_, left_, right_, speed_;
};

}  // namespace unicorn_mppi
