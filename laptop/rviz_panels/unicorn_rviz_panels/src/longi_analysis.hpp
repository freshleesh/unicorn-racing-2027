// Longitudinal identification math (no ROS / Qt; unit-testable).
// Units: speed m/s, acceleration m/s^2 (body x, + forward), current A, time s (car clock).
#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

namespace unicorn_rviz_panels::longi
{

struct TS { double t, v; };                 // generic time series sample
using Series = std::vector<TS>;

// ------------------------------------------------------------------ helpers
inline double interp(const Series & s, double t)
{
  if (s.empty()) {return NAN;}
  if (t <= s.front().t) {return s.front().v;}
  if (t >= s.back().t) {return s.back().v;}
  auto it = std::lower_bound(s.begin(), s.end(), t, [](const TS & a, double x) {return a.t < x;});
  const TS & b = *it;
  const TS & a = *(it - 1);
  const double w = (t - a.t) / std::max(1e-9, b.t - a.t);
  return a.v + w * (b.v - a.v);
}

inline double mean(const std::vector<double> & v)
{
  if (v.empty()) {return NAN;}
  double s = 0;
  for (double x : v) {s += x;}
  return s / v.size();
}

inline double percentile(std::vector<double> v, double p)
{
  if (v.empty()) {return NAN;}
  std::sort(v.begin(), v.end());
  const double idx = p * (v.size() - 1);
  const size_t i = static_cast<size_t>(idx);
  const double f = idx - i;
  return i + 1 < v.size() ? v[i] * (1 - f) + v[i + 1] * f : v[i];
}

inline double meanIn(const Series & s, double a, double b)
{
  std::vector<double> v;
  for (const auto & x : s) {if (x.t >= a && x.t <= b) {v.push_back(x.v);}}
  return mean(v);
}

inline Series movingAverage(const Series & s, double window)
{
  Series out;
  out.reserve(s.size());
  size_t lo = 0;
  double sum = 0;
  for (size_t hi = 0; hi < s.size(); ++hi) {
    sum += s[hi].v;
    while (s[hi].t - s[lo].t > window) {sum -= s[lo].v; ++lo;}
    out.push_back({s[hi].t - 0.5 * (s[hi].t - s[lo].t), sum / (hi - lo + 1)});
  }
  return out;
}

// least squares y = a*x + b ; returns {a, b, r2}
struct Lin { double a = NAN, b = NAN, r2 = NAN; int n = 0; };
inline Lin linfit(const std::vector<double> & x, const std::vector<double> & y)
{
  Lin r;
  const size_t n = std::min(x.size(), y.size());
  r.n = static_cast<int>(n);
  if (n < 2) {return r;}
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  for (size_t i = 0; i < n; ++i) {sx += x[i]; sy += y[i]; sxx += x[i] * x[i]; sxy += x[i] * y[i];}
  const double d = n * sxx - sx * sx;
  if (std::fabs(d) < 1e-12) {return r;}
  r.a = (n * sxy - sx * sy) / d;
  r.b = (sy - r.a * sx) / n;
  double ss_res = 0, ss_tot = 0;
  const double my = sy / n;
  for (size_t i = 0; i < n; ++i) {
    const double e = y[i] - (r.a * x[i] + r.b);
    ss_res += e * e;
    ss_tot += (y[i] - my) * (y[i] - my);
  }
  r.r2 = ss_tot > 1e-12 ? 1.0 - ss_res / ss_tot : 1.0;
  return r;
}

// ------------------------------------------------------------------ 1. speed_to_erpm
struct SpeedPoint { double v_loc, erpm; };
// ERPM = gain * v + offset
inline Lin fitSpeedToErpm(const std::vector<SpeedPoint> & pts)
{
  std::vector<double> x, y;
  for (const auto & p : pts) {if (std::isfinite(p.v_loc) && std::isfinite(p.erpm)) {x.push_back(p.v_loc); y.push_back(p.erpm);}}
  return linfit(x, y);
}

// ------------------------------------------------------------------ 2/3. accel / brake maps
struct MapBin { double v_lo, v_hi, value; int n; };

// samples: (speed, accel). Returns p-th percentile per speed bin (bins with < min_n samples dropped).
inline std::vector<MapBin> binPercentile(const std::vector<std::pair<double, double>> & samples,
  double bin, double p, int min_n = 8)
{
  std::map<int, std::vector<double>> b;
  for (const auto & s : samples) {
    if (!std::isfinite(s.first) || !std::isfinite(s.second)) {continue;}
    b[static_cast<int>(std::floor(s.first / bin))].push_back(s.second);
  }
  std::vector<MapBin> out;
  for (auto & [k, v] : b) {
    if (static_cast<int>(v.size()) < min_n) {continue;}
    out.push_back({k * bin, (k + 1) * bin, percentile(v, p), static_cast<int>(v.size())});
  }
  return out;
}

// a(v) = a_max for v <= v_switch, a_max * v_switch / v above. Returns {a_max, v_switch (NAN if not reached)}.
struct AccelModel { double a_max = NAN, v_switch = NAN; bool switch_reached = false; };
inline AccelModel fitAccelModel(const std::vector<MapBin> & bins)
{
  AccelModel m;
  std::vector<MapBin> b;
  for (const auto & x : bins) {if (x.v_lo >= 0.0 && std::isfinite(x.value)) {b.push_back(x);}}
  if (b.size() < 2) {return m;}
  // a_max: median of the plateau = bins within 10 % of the running max at low speed
  double peak = 0;
  for (const auto & x : b) {peak = std::max(peak, x.value);}
  std::vector<double> plateau;
  for (const auto & x : b) {if (x.value >= 0.9 * peak) {plateau.push_back(x.value);}}
  std::sort(plateau.begin(), plateau.end());
  m.a_max = plateau[plateau.size() / 2];
  // bins clearly below the plateau, above the plateau's speed range -> 1/v region
  double plateau_v_hi = 0;
  for (const auto & x : b) {if (x.value >= 0.9 * peak) {plateau_v_hi = std::max(plateau_v_hi, x.v_hi);}}
  double num = 0, den = 0;
  int n = 0;
  for (const auto & x : b) {
    const double v = 0.5 * (x.v_lo + x.v_hi);
    // 1/v (power-limited) region only: below the plateau, but not the top-speed region where
    // back-EMF and drag make a(v) fall faster than 1/v
    if (x.v_lo < plateau_v_hi - 1e-9 || x.value >= 0.9 * m.a_max || x.value < 0.5 * m.a_max) {continue;}
    num += x.value / v;
    den += 1.0 / (v * v);
    ++n;
  }
  if (n >= 1 && den > 0) {
    m.v_switch = num / (m.a_max * den);
    m.switch_reached = true;
  }
  return m;
}

// ------------------------------------------------------------------ 6. coast-down
// m * a = -(Cr0 + Cr2 v^2)  ->  a = -(Cr0/m) - (Cr2/m) v^2   (fit a vs v^2)
struct Coast { double cr0 = NAN, cr2 = NAN, r2 = NAN; int n = 0; };
inline Coast fitCoastdown(const std::vector<std::pair<double, double>> & v_a, double mass)
{
  std::vector<double> x, y;
  for (const auto & s : v_a) {
    if (std::isfinite(s.first) && std::isfinite(s.second)) {x.push_back(s.first * s.first); y.push_back(s.second);}
  }
  const Lin l = linfit(x, y);
  Coast c;
  c.n = l.n;
  c.r2 = l.r2;
  c.cr0 = -l.b * mass;
  c.cr2 = -l.a * mass;
  return c;
}

// ------------------------------------------------------------------ 7. latency
// Time from t_cmd until the signal leaves its pre-step band: |x - pre_mean| > max(k*sigma, frac*|step|),
// in the direction of the step. pre window [t_cmd - pre, t_cmd]; step size from [t_cmd + post_a, t_cmd + post_b].
inline double onsetDelay(const Series & s, double t_cmd, double pre = 0.3, double post_a = 0.3,
  double post_b = 0.6, double k = 4.0, double frac = 0.2)
{
  std::vector<double> before;
  for (const auto & x : s) {if (x.t >= t_cmd - pre && x.t < t_cmd) {before.push_back(x.v);}}
  if (before.size() < 3) {return NAN;}
  const double m0 = mean(before);
  double var = 0;
  for (double x : before) {var += (x - m0) * (x - m0);}
  const double sigma = std::sqrt(var / before.size());
  const double after = meanIn(s, t_cmd + post_a, t_cmd + post_b);
  const double step = after - m0;
  if (!std::isfinite(step) || std::fabs(step) < 1e-6) {return NAN;}
  const double thr = std::max(k * sigma, frac * std::fabs(step));
  if (thr >= std::fabs(step)) {return NAN;}  // step not distinguishable from noise
  double prev_t = NAN, prev_d = NAN;
  for (const auto & x : s) {
    if (x.t < t_cmd) {continue;}
    const double d = (x.v - m0) * (step > 0 ? 1 : -1);
    if (d > thr) {
      if (std::isfinite(prev_d) && d > prev_d) {
        // jumped by more than half the step between two samples (coarse sampling): the onset is
        // anywhere in between -> midpoint (unbiased). Otherwise interpolate along the slope.
        if (d - prev_d > 0.5 * std::fabs(step)) {return 0.5 * (prev_t + x.t) - t_cmd;}
        return prev_t + (thr - prev_d) / (d - prev_d) * (x.t - prev_t) - t_cmd;
      }
      return x.t - t_cmd;
    }
    prev_t = x.t;
    prev_d = d;
  }
  return NAN;
}

// Localization speed lags the wheel speed (scan rate + smoothing). Find the shift tau in [0, max]
// that best aligns them: v_loc(t + tau) ~ v_wheel(t). Median absolute error is robust to the
// slip / lock parts (a minority of the samples).
inline double median(std::vector<double> v);
inline double estimateLag(const Series & v_wheel, const Series & v_loc, double max_lag = 0.5)
{
  if (v_wheel.size() < 20 || v_loc.size() < 5) {return 0.0;}
  double best = 0.0, best_cost = INFINITY;
  for (double tau = 0.0; tau <= max_lag + 1e-9; tau += 0.01) {
    std::vector<double> e;
    for (const auto & w : v_wheel) {
      if (std::fabs(w.v) < 0.3 || w.t + tau > v_loc.back().t || w.t + tau < v_loc.front().t) {continue;}
      e.push_back(std::fabs(w.v - interp(v_loc, w.t + tau)));
    }
    if (e.size() < 20) {continue;}
    const double c = median(e);
    if (c < best_cost) {best_cost = c; best = tau;}
  }
  return best;
}

inline double median(std::vector<double> v)
{
  v.erase(std::remove_if(v.begin(), v.end(), [](double x) {return !std::isfinite(x);}), v.end());
  if (v.empty()) {return NAN;}
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

}  // namespace unicorn_rviz_panels::longi
