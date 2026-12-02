#include "unicorn_mppi_core/track.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace unicorn_mppi
{
namespace
{
constexpr float kPi = 3.14159265f;
inline float wrapAngle(float a) {return a - 2.0f * kPi * std::nearbyint(a / (2.0f * kPi));}
}  // namespace

std::vector<Waypoint> loadRacelineCsv(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {throw std::runtime_error("cannot read raceline " + path);}
  std::string line;
  std::getline(file, line);
  std::map<std::string, size_t> column;
  {
    std::stringstream header(line);
    std::string name;
    for (size_t i = 0; std::getline(header, name, ','); ++i) {
      while (!name.empty() && (name.back() == '\r' || name.back() == ' ')) {name.pop_back();}
      column[name] = i;
    }
  }
  for (const char * key : {"x_m", "y_m", "vx_mps", "d_left", "d_right"}) {
    if (!column.count(key)) {throw std::runtime_error(path + ": missing column " + key);}
  }
  std::vector<Waypoint> out;
  while (std::getline(file, line)) {
    if (line.empty()) {continue;}
    std::vector<double> v;
    std::stringstream row(line);
    std::string item;
    while (std::getline(row, item, ',')) {v.push_back(std::stod(item));}
    if (v.size() < column.size()) {throw std::runtime_error(path + ": short row");}
    out.push_back({v[column["x_m"]], v[column["y_m"]], v[column["d_left"]], v[column["d_right"]],
        v[column["vx_mps"]]});
  }
  // the file repeats the first point at the end; Track closes the loop itself
  if (out.size() > 2 && std::hypot(out.front().x - out.back().x, out.front().y - out.back().y) < 1e-3) {
    out.pop_back();
  }
  return out;
}

Track::Track(const std::vector<Waypoint> & points, double spacing)
{
  std::vector<Waypoint> p = points;
  while (p.size() > 1 &&
    std::hypot(p.back().x - p.front().x, p.back().y - p.front().y) < 1e-3)
  {
    p.pop_back();
  }
  if (p.size() < 4) {throw std::invalid_argument("Track needs at least 4 distinct points");}

  const size_t n = p.size();
  std::vector<double> arc(n + 1, 0.0);
  for (size_t i = 0; i < n; ++i) {
    const Waypoint & a = p[i];
    const Waypoint & b = p[(i + 1) % n];
    arc[i + 1] = arc[i] + std::hypot(b.x - a.x, b.y - a.y);
  }
  const double total = arc[n];
  const int count = std::max(4, static_cast<int>(std::lround(total / spacing)));
  const double ds = total / count;
  ds_ = static_cast<float>(ds);
  length_ = static_cast<float>(total);

  size_t seg = 0;
  for (int k = 0; k < count; ++k) {
    const double s = k * ds;
    while (seg + 1 < n && arc[seg + 1] <= s) {++seg;}
    const double len = arc[seg + 1] - arc[seg];
    const double t = len > 0.0 ? (s - arc[seg]) / len : 0.0;
    const Waypoint & a = p[seg];
    const Waypoint & b = p[(seg + 1) % n];
    auto mix = [t](double u, double v) {return static_cast<float>(u + t * (v - u));};
    x_.push_back(mix(a.x, b.x));
    y_.push_back(mix(a.y, b.y));
    left_.push_back(mix(a.d_left, b.d_left));
    right_.push_back(mix(a.d_right, b.d_right));
    speed_.push_back(mix(a.speed, b.speed));
  }
  for (int k = 0; k < count; ++k) {
    const int next = (k + 1) % count, prev = (k + count - 1) % count;
    const float psi = std::atan2(y_[next] - y_[prev], x_[next] - x_[prev]);
    psi_.push_back(psi);
    cos_.push_back(std::cos(psi));
    sin_.push_back(std::sin(psi));
  }
  for (int k = 0; k < count; ++k) {
    const int next = (k + 1) % count, prev = (k + count - 1) % count;
    curvature_.push_back(wrapAngle(psi_[next] - psi_[prev]) / (2.0f * ds_));
  }
}

int Track::nearestIndex(float x, float y) const
{
  int best = 0;
  float best2 = 1e30f;
  for (int i = 0; i < size(); ++i) {
    const float d2 = (x - x_[i]) * (x - x_[i]) + (y - y_[i]) * (y - y_[i]);
    if (d2 < best2) {best2 = d2; best = i;}
  }
  return best;
}

Frenet Track::project(float x, float y, float yaw, int hint) const
{
  const int n = size();
  int i = ((hint % n) + n) % n;
  float along = 0.0f;
  for (int iteration = 0; iteration < 6; ++iteration) {
    along = (x - x_[i]) * cos_[i] + (y - y_[i]) * sin_[i];
    int step = static_cast<int>(std::nearbyint(along / ds_));
    if (step == 0 || iteration == 5) {break;}
    step = std::min(std::max(step, -10), 10);
    i = (i + step + n) % n;
  }
  Frenet f;
  f.index = i;
  f.s = wrapArc(i * ds_ + along);
  f.d = -(x - x_[i]) * sin_[i] + (y - y_[i]) * cos_[i];
  const float t = std::min(std::max(along / ds_, -1.0f), 1.0f);
  const int j = t >= 0.0f ? (i + 1) % n : (i + n - 1) % n;
  const float heading = psi_[i] + std::fabs(t) * wrapAngle(psi_[j] - psi_[i]);
  f.epsi = wrapAngle(yaw - heading);
  return f;
}

void Track::projectBlock(
  int count, const float * x, const float * y, const float * yaw, int * index,
  float * s, float * d, float * epsi) const
{
  const int n = size();
  const float ds = ds_, inverse = 1.0f / ds_, length = length_;
  const float * px = x_.data();
  const float * py = y_.data();
  const float * pc = cos_.data();
  const float * ps = sin_.data();
  const float * psi = psi_.data();
  const float * curvature = curvature_.data();
  #pragma omp simd
  for (int k = 0; k < count; ++k) {
    int i = index[k];
    {
      const float along = (x[k] - px[i]) * pc[i] + (y[k] - py[i]) * ps[i];
      int step = static_cast<int>(std::floor(along * inverse + 0.5f));
      step = step < -10 ? -10 : (step > 10 ? 10 : step);
      i += step;
      i += i < 0 ? n : 0;
      i -= i >= n ? n : 0;
    }
    float along = (x[k] - px[i]) * pc[i] + (y[k] - py[i]) * ps[i];
    along = along < -ds ? -ds : (along > ds ? ds : along);
    float arc = i * ds + along;
    arc += arc < 0.0f ? length : 0.0f;
    arc -= arc >= length ? length : 0.0f;
    index[k] = i;
    s[k] = arc;
    d[k] = -(x[k] - px[i]) * ps[i] + (y[k] - py[i]) * pc[i];
    float e = yaw[k] - psi[i] - curvature[i] * along;
    e -= 2.0f * kPi * std::floor(e / (2.0f * kPi) + 0.5f);
    epsi[k] = e;
  }
}

float Track::wrapArc(float s) const
{
  // floor, not fmod: this runs for every sample and step
  s -= length_ * std::floor(s / length_);
  return s < length_ ? s : 0.0f;
}

float Track::interpolate(const std::vector<float> & v, float s) const
{
  const float u = wrapArc(s) / ds_;
  const int i = static_cast<int>(u) % size();
  const float t = u - std::floor(u);
  return v[i] + t * (v[(i + 1) % size()] - v[i]);
}

void Track::toCartesian(float s, float d, float & x, float & y, float & heading) const
{
  const float u = wrapArc(s) / ds_;
  const int i = static_cast<int>(u) % size();
  const int j = (i + 1) % size();
  const float t = u - std::floor(u);
  heading = wrapAngle(psi_[i] + t * wrapAngle(psi_[j] - psi_[i]));
  x = x_[i] + t * (x_[j] - x_[i]) - d * std::sin(heading);
  y = y_[i] + t * (y_[j] - y_[i]) + d * std::cos(heading);
}

}  // namespace unicorn_mppi
