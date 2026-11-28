// Step-response analysis for the steering rate test (no ROS / Qt; unit-testable).
// Input: commanded steering steps (car clock) and the measured wheel angle series
// delta_act(t) = atan(w * L / v) from the IMU yaw rate.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace unicorn_rviz_panels
{

struct Sample { double t, v; };

struct StepResult
{
  double t0 = 0;           // command step time [s]
  double cmd_from = 0, cmd_to = 0;
  double act_from = 0, act_to = 0;
  double delay = NAN;      // t0 -> response start (10% point extrapolated back along the 10-90 slope) [s]
  double t10 = NAN, t90 = NAN;
  double rise = NAN;       // 10-90 % time [s]
  double rate_avg = NAN;   // 0.8 |delta| / rise [rad/s]
  double rate_peak = NAN;  // max |d delta/dt| of the smoothed series [rad/s]
  bool valid = false;
  const char * why = "";
};

inline double meanIn(const std::vector<Sample> & s, double a, double b)
{
  double sum = 0; int n = 0;
  for (const auto & x : s) {if (x.t >= a && x.t <= b) {sum += x.v; ++n;}}
  return n ? sum / n : NAN;
}

// moving average over +-k samples
inline std::vector<Sample> smooth(const std::vector<Sample> & s, int k)
{
  std::vector<Sample> out(s.size());
  for (size_t i = 0; i < s.size(); ++i) {
    double sum = 0; int n = 0;
    for (int j = -k; j <= k; ++j) {
      const long idx = static_cast<long>(i) + j;
      if (idx >= 0 && idx < static_cast<long>(s.size())) {sum += s[idx].v; ++n;}
    }
    out[i] = {s[i].t, sum / n};
  }
  return out;
}

// act: measured steering angle series (sorted by t). t0: command change time.
// t_end: next command change (or end of data). Levels: before = [t0-pre, t0], after = last 30 % of hold.
inline StepResult analyzeStep(const std::vector<Sample> & act_raw, double t0, double t_end,
  double cmd_from, double cmd_to, int smooth_k = 2, double pre = 0.15)
{
  StepResult r;
  r.t0 = t0; r.cmd_from = cmd_from; r.cmd_to = cmd_to;
  const auto act = smooth(act_raw, smooth_k);
  r.act_from = meanIn(act, t0 - pre, t0);
  r.act_to = meanIn(act, t_end - 0.3 * (t_end - t0), t_end);
  if (!std::isfinite(r.act_from) || !std::isfinite(r.act_to)) {r.why = "데이터 부족"; return r;}
  const double d = r.act_to - r.act_from;
  if (std::fabs(d) < 0.3 * std::fabs(cmd_to - cmd_from) || std::fabs(d) < 0.03) {r.why = "응답 작음"; return r;}
  // crossings (linear interpolation), searched from t0 on
  auto cross = [&](double frac) -> double {
      double prev_t = NAN, prev_f = NAN;
      for (const auto & x : act) {
        if (x.t < t0 || x.t > t_end) {continue;}
        const double f = (x.v - r.act_from) / d;
        if (f >= frac) {
          if (std::isfinite(prev_f) && f > prev_f) {return prev_t + (frac - prev_f) / (f - prev_f) * (x.t - prev_t);}
          return x.t;
        }
        prev_t = x.t; prev_f = f;
      }
      return NAN;
    };
  r.t10 = cross(0.1);
  r.t90 = cross(0.9);
  if (!std::isfinite(r.t10) || !std::isfinite(r.t90) || r.t90 <= r.t10) {r.why = "90% 도달 못 함"; return r;}
  r.rise = r.t90 - r.t10;
  r.rate_avg = 0.8 * std::fabs(d) / r.rise;
  r.delay = std::max(0.0, r.t10 - 0.125 * r.rise - t0);  // 0% point on the 10-90 line
  // peak slope (central difference) between t0 and t90 + rise
  double peak = 0;
  for (size_t i = 1; i + 1 < act.size(); ++i) {
    if (act[i].t < t0 || act[i].t > r.t90 + r.rise) {continue;}
    const double dt = act[i + 1].t - act[i - 1].t;
    if (dt > 1e-4) {peak = std::max(peak, std::fabs((act[i + 1].v - act[i - 1].v) / dt));}
  }
  r.rate_peak = peak;
  r.valid = true;
  return r;
}

inline double median(std::vector<double> v)
{
  v.erase(std::remove_if(v.begin(), v.end(), [](double x) {return !std::isfinite(x);}), v.end());
  if (v.empty()) {return NAN;}
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

}  // namespace unicorn_rviz_panels
