#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "unicorn_mppi_core/driver.hpp"
#include "unicorn_mppi_core/parameters.hpp"
#include "unicorn_mppi_core/prediction.hpp"
#include "vehicle_dynamics/single_track.hpp"

using namespace unicorn_mppi;
namespace vd = vehicle_dynamics;

namespace
{
struct Grid
{
  int w{0}, h{0};
  double res{0.025}, ox{0}, oy{0};
  std::vector<uint8_t> occ;
  bool occupied(double x, double y) const
  {
    const int c = static_cast<int>((x - ox) / res), r = static_cast<int>((y - oy) / res);
    return c >= 0 && c < w && r >= 0 && r < h && occ[static_cast<size_t>(r) * w + c];
  }
};

constexpr double kBodyLength = 0.58, kBodyWidth = 0.2432, kBodyCentre = 0.1651;
constexpr double kLr = 0.17145;

struct Pose {double x, y, yaw;};

double wallClearance(const Grid & g, const Pose & p, double reach = 0.15)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  std::vector<std::pair<double, double>> outline;
  for (double u = -kBodyLength / 2; u <= kBodyLength / 2 + 1e-9; u += 0.029) {
    for (double v : {-kBodyWidth / 2, kBodyWidth / 2}) {outline.push_back({u, v});}
  }
  for (double v = -kBodyWidth / 2; v <= kBodyWidth / 2 + 1e-9; v += 0.025) {
    for (double u : {-kBodyLength / 2, kBodyLength / 2}) {outline.push_back({u, v});}
  }
  const int cells = static_cast<int>(reach / g.res) + 1;
  double best = reach;
  for (const auto & point : outline) {
    const double u = point.first + kBodyCentre, v = point.second;
    const double x = p.x + c * u - s * v, y = p.y + s * u + c * v;
    if (g.occupied(x, y)) {return 0.0;}
    for (int dy = -cells; dy <= cells; ++dy) {
      for (int dx = -cells; dx <= cells; ++dx) {
        const double d = std::hypot(dx * g.res, dy * g.res);
        if (d < best && g.occupied(x + dx * g.res, y + dy * g.res)) {best = d;}
      }
    }
  }
  return best;
}

double carGap(const Pose & a, const Pose & b)
{
  auto corners = [](const Pose & p, double out[4][2]) {
      const double c = std::cos(p.yaw), s = std::sin(p.yaw);
      const double us[4] = {1, 1, -1, -1}, vs[4] = {1, -1, -1, 1};
      for (int i = 0; i < 4; ++i) {
        const double u = kBodyCentre + us[i] * kBodyLength / 2, v = vs[i] * kBodyWidth / 2;
        out[i][0] = p.x + c * u - s * v;
        out[i][1] = p.y + s * u + c * v;
      }
    };
  double ca[4][2], cb[4][2];
  corners(a, ca);
  corners(b, cb);
  double gap = -1e9;
  for (double yaw : {a.yaw, a.yaw + M_PI / 2, b.yaw, b.yaw + M_PI / 2}) {
    const double ax = std::cos(yaw), ay = std::sin(yaw);
    double a0 = 1e9, a1 = -1e9, b0 = 1e9, b1 = -1e9;
    for (int i = 0; i < 4; ++i) {
      const double pa = ca[i][0] * ax + ca[i][1] * ay, pb = cb[i][0] * ax + cb[i][1] * ay;
      a0 = std::min(a0, pa); a1 = std::max(a1, pa); b0 = std::min(b0, pb); b1 = std::max(b1, pb);
    }
    gap = std::max(gap, std::max(a0 - b1, b0 - a1));
  }
  return gap;
}

double percentile(std::vector<double> v, double p)
{
  if (v.empty()) {return -1.0;}   // no samples: keep the output valid JSON
  std::sort(v.begin(), v.end());
  return v[static_cast<size_t>(p * (v.size() - 1))];
}

std::vector<double> numbers(const std::string & text)
{
  std::vector<double> out;
  std::stringstream stream(text);
  std::string item;
  while (std::getline(stream, item, ',')) {out.push_back(std::stod(item));}
  return out;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: mppi_track_sim <prefix> [key=value ...]\n");
    return 2;
  }
  const std::string prefix = argv[1];
  std::map<std::string, std::string> args;
  std::vector<std::vector<double>> obstacle_args;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    const size_t eq = a.find('=');
    const std::string key = a.substr(0, eq), value = a.substr(eq + 1);
    if (key == "obstacle") {obstacle_args.push_back(numbers(value));} else {args[key] = value;}
  }
  auto take = [&args](const char * key, double fallback) {
      const auto it = args.find(key);
      if (it == args.end()) {return fallback;}
      const double v = std::stod(it->second);
      args.erase(it);
      return v;
    };
  auto text = [&args](const char * key) {
      const auto it = args.find(key);
      if (it == args.end()) {return std::string();}
      const std::string v = it->second;
      args.erase(it);
      return v;
    };

  std::vector<Waypoint> line;
  {
    std::ifstream f(prefix + "_line.csv");
    std::string row;
    while (std::getline(f, row)) {
      const auto v = numbers(row);
      line.push_back({v[0], v[1], v[2], v[3], v[4]});
    }
  }
  Grid grid;
  {
    std::ifstream f(prefix + "_map.bin", std::ios::binary);
    int32_t wh[2];
    double meta[3];
    f.read(reinterpret_cast<char *>(wh), 8);
    f.read(reinterpret_cast<char *>(meta), 24);
    grid.w = wh[0]; grid.h = wh[1]; grid.res = meta[0]; grid.ox = meta[1]; grid.oy = meta[2];
    grid.occ.resize(static_cast<size_t>(grid.w) * grid.h);
    f.read(reinterpret_cast<char *>(grid.occ.data()), grid.occ.size());
    if (!f || line.size() < 4) {std::fprintf(stderr, "cannot read %s_*\n", prefix.c_str()); return 2;}
  }
  const auto track = std::make_shared<Track>(line);

  const int laps_wanted = static_cast<int>(take("laps", 5));
  const double delay = take("delay", 0.02);
  const double max_time = take("max_time", 20.0 + laps_wanted * 20.0);
  const double grip = take("grip", 1.0), cornering = take("cornering", 1.0);
  const double mass = take("mass", 1.0), servo_delay = take("servo_delay", 0.0);
  const double model_grip = take("model_grip", 1.0);
  const std::string opponent_arg = text("opponent"), trace_path = text("trace");
  const double opp_blind = take("opp_blind", 0.0), opp_d_bias = take("opp_d_bias", 0.0);
  const double opp_vs_noise = take("opp_vs_noise", 0.0);
  const std::string start_arg = text("start");
  const std::vector<double> start = start_arg.empty() ?
    std::vector<double>{0.5, 0.0, 0.0, 0.0} : numbers(start_arg);

  Config config;
  PredictionConfig prediction;
  for (const auto & kv : args) {
    if (!setParameter(config, kv.first, std::stod(kv.second)) &&
      !setParameter(prediction, kv.first, std::stod(kv.second)))
    {
      std::fprintf(stderr, "unknown key %s\n", kv.first.c_str());
      return 2;
    }
  }

  vd::VehicleParams vp;
  vd::TireParams tp;
  vd::ActuatorParams ap;
  vd::VehicleParams plant_vp = vp;
  vd::TireParams plant_tp = tp;
  vd::ActuatorParams plant_ap = ap;
  // grip: peak friction only (B compensates, so the cornering stiffness stays);
  // cornering: stiffness only
  plant_tp.mu *= grip;
  plant_tp.front.D *= grip; plant_tp.rear.D *= grip;
  plant_tp.front.B *= cornering / grip; plant_tp.rear.B *= cornering / grip;
  plant_vp.m *= mass; plant_vp.Iz *= mass;
  plant_ap.steer_delay += servo_delay;
  vd::TireParams model_tp = tp;
  model_tp.mu *= model_grip;
  model_tp.front.D *= model_grip; model_tp.rear.D *= model_grip;
  model_tp.front.B /= model_grip; model_tp.rear.B /= model_grip;

  OpponentMemory opponent_memory(prediction);
  uint32_t noise_state = 1234567u;
  auto uniform = [&noise_state]() {             // [-1, 1], the same every run
      noise_state = noise_state * 1664525u + 1013904223u;
      return noise_state / 2147483647.5 - 1.0;
    };
  MppiDriver driver(config, vd::makeRolloutParams(vp, model_tp, ap), track);
  vd::SingleTrack car(plant_vp, plant_tp, plant_ap);
  {
    float x, y, heading;
    track->toCartesian(static_cast<float>(start[0]), static_cast<float>(start[1]), x, y, heading);
    car.state.x = x; car.state.y = y; car.state.yaw = heading + start[2];
    car.state.v.vx = start[3];
    car.speed.reset(start[3]);
  }

  Environment static_env;
  std::vector<CircleObstacle> obstacles;
  for (const auto & o : obstacle_args) {
    float x, y, heading;
    track->toCartesian(static_cast<float>(o[0]), static_cast<float>(o[1]), x, y, heading);
    obstacles.push_back({x, y, static_cast<float>(o[2])});
  }
  bool has_opponent = !opponent_arg.empty();
  double opp_scale = 0.0, opp_s = 0.0, opp_d = 0.0;
  if (has_opponent) {
    const auto v = numbers(opponent_arg);
    opp_scale = v[0]; opp_s = v[1]; opp_d = v[2];
  }
  auto opponentPose = [&](double s) {
      float x, y, heading;
      track->toCartesian(static_cast<float>(s), static_cast<float>(opp_d), x, y, heading);
      return Pose{x, y, heading};
    };

  std::ofstream trace;
  if (!trace_path.empty()) {
    trace.open(trace_path);
    trace << "t,x,y,yaw,v,s,d,steer,speed,ess,collided,valid\n";
  }

  std::deque<std::pair<double, Command>> in_flight;
  Command at_car;
  std::vector<double> laps, solve_ms, lat, beta, ess;
  double lap_start = -1.0, progress = 0.0, last_s = start[0], unwrapped = start[0];
  double min_wall = 0.15, min_obstacle = 1e9, min_gap = 1e9;
  int contacts = 0, invalid = 0, obstacle_hits = 0, opp_hits = 0, passes = 0, side_flips = 0;
  bool touching = false, obstacle_touch = false, opp_touch = false;
  int hint = track->nearestIndex(car.state.x, car.state.y);
  double opp_travel = opp_s, last_relative = 0.0;
  int ahead_state = 0, side = 0;

  for (int ms = 0; ms < static_cast<int>(max_time * 1000); ++ms) {
    const double t = ms * 0.001;
    if (has_opponent && ms % 20 == 0 && ms) {
      const double v = opp_scale * track->speed(static_cast<float>(opp_s));
      opp_s = track->wrapArc(static_cast<float>(opp_s + v * 0.02));
      opp_travel += v * 0.02;
    }
    if (ms % 20 == 0) {
      Measurement m;
      m.time = t;
      m.x = car.state.x; m.y = car.state.y; m.yaw = car.state.yaw;
      m.vx = car.state.v.vx; m.vy = car.state.v.vy; m.yaw_rate = car.state.v.yaw_rate;
      m.wheel_speed = car.speed.speed();
      Environment env;
      env.obstacles = obstacles;
      if (has_opponent) {
        const float v = static_cast<float>(opp_scale * track->speed(static_cast<float>(opp_s)));
        const Pose at = opponentPose(opp_s);
        if (std::hypot(at.x - car.state.x, at.y - car.state.y) > opp_blind) {
          opponent_memory.observe(
            t, static_cast<float>(opp_s), static_cast<float>(opp_d + opp_d_bias),
            v + static_cast<float>(opp_vs_noise * uniform()), *track);
        }
        const TrackedOpponent tracked = opponent_memory.at(t + delay);
        predictOpponent(
          prediction, *track, config.horizon, config.dt, tracked, GpPrediction{}, env.opponent);
      }
      const auto before = std::chrono::steady_clock::now();
      const auto cycle = driver.cycle(t, delay, m, env);
      solve_ms.push_back(
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count());
      Command command = cycle.solution.command;
      if (!cycle.solution.valid) {++invalid; command.speed = 0.0f;}
      ess.push_back(cycle.solution.ess_ratio);
      driver.commandSent(cycle.apply_time, command);
      in_flight.emplace_back(cycle.apply_time, command);
      if (trace.is_open()) {
        trace << t << ',' << car.state.x << ',' << car.state.y << ',' << car.state.yaw << ','
              << car.state.v.vx << ',' << cycle.start_frenet.s << ',' << cycle.start_frenet.d << ','
              << command.steer << ',' << command.speed << ',' << cycle.solution.ess_ratio << ','
              << cycle.solution.collided_ratio << ',' << cycle.solution.valid << '\n';
      }
    }
    while (!in_flight.empty() && in_flight.front().first <= t + 1e-9) {
      at_car = in_flight.front().second;
      in_flight.pop_front();
    }
    car.step(at_car.steer, at_car.speed, 0.001);

    if (ms % 10 == 9) {
      const Pose base{car.state.x - kLr * std::cos(car.state.yaw),
        car.state.y - kLr * std::sin(car.state.yaw), car.state.yaw};
      const auto f = track->project(car.state.x, car.state.y, car.state.yaw, hint);
      hint = f.index;
      const double ds = track->arcDifference(f.s, static_cast<float>(last_s));
      if (ds > 0 && last_s > track->length() - 2.0 && f.s < 2.0) {
        const double over = f.s;
        const double crossed = t + 0.001 - 0.010 * (over / ds);
        if (lap_start >= 0) {laps.push_back(crossed - lap_start);}
        lap_start = crossed;
      }
      last_s = f.s;
      unwrapped += ds;
      progress += ds;
      lat.push_back(std::fabs(f.d));
      if (std::fabs(car.state.v.vx) > 1.0) {
        beta.push_back(std::fabs(std::atan2(car.state.v.vy, car.state.v.vx)));
      }
      const double wall = wallClearance(grid, base);
      min_wall = std::min(min_wall, wall);
      if (wall <= 0.0 && !touching) {++contacts;}
      touching = wall <= 0.0;
      bool hit_now = false;
      for (const auto & o : obstacles) {
        const double c = std::cos(base.yaw), s = std::sin(base.yaw);
        const double dx = o.x - base.x, dy = o.y - base.y;
        const double u = c * dx + s * dy - kBodyCentre, v = -s * dx + c * dy;
        const double gap = std::hypot(
          std::max(std::fabs(u) - kBodyLength / 2, 0.0),
          std::max(std::fabs(v) - kBodyWidth / 2, 0.0)) - o.radius;
        min_obstacle = std::min(min_obstacle, gap);
        hit_now |= gap <= 0.0;
      }
      if (hit_now && !obstacle_touch) {++obstacle_hits;}
      obstacle_touch = hit_now;
      if (has_opponent) {
        const double gap = carGap(base, opponentPose(opp_s));
        min_gap = std::min(min_gap, gap);
        if (gap <= 0.0 && !opp_touch) {++opp_hits;}
        opp_touch = gap <= 0.0;
        const double relative = track->arcDifference(f.s, static_cast<float>(opp_s));
        if (relative < -0.7 && relative > -6.0) {ahead_state = -1;}
        if (relative > 0.7 && relative < 6.0 && ahead_state == -1) {++passes; ahead_state = 1;}
        if (std::fabs(relative) < 3.0) {
          const double lateral = f.d - opp_d;
          const int now_side = lateral > 0.12 ? 1 : (lateral < -0.12 ? -1 : side);
          if (side && now_side != side) {++side_flips;}
          side = now_side;
        } else {side = 0;}
        last_relative = relative;
      }
      if (static_cast<int>(laps.size()) >= laps_wanted) {break;}
    }
  }
  (void)last_relative;
  const size_t laps_done = laps.size();
  if (laps.empty()) {laps.push_back(-1.0);}   // keep the output valid JSON
  double lat_mean = 0.0;
  for (double v : lat) {lat_mean += v;}
  lat_mean /= std::max<size_t>(lat.size(), 1);
  std::printf(
    "{\"laps\": %zu, \"lap_median\": %.3f, \"lap_min\": %.3f, \"lap_max\": %.3f, "
    "\"progress_m\": %.1f, \"wall_contacts\": %d, \"min_wall_m\": %.3f, "
    "\"obstacle_hits\": %d, \"min_obstacle_m\": %.3f, \"opp_hits\": %d, \"min_opp_gap_m\": %.3f, "
    "\"passes\": %d, \"side_flips\": %d, \"invalid\": %d, "
    "\"lat_mean\": %.3f, \"lat_p95\": %.3f, \"lat_max\": %.3f, \"beta_p99\": %.3f, "
    "\"ess_median\": %.3f, \"solve_ms_median\": %.2f, \"solve_ms_p99\": %.2f}\n",
    laps_done, percentile(laps, 0.5), percentile(laps, 0.0), percentile(laps, 1.0), progress,
    contacts, min_wall, obstacle_hits, obstacles.empty() ? -1.0 : min_obstacle, opp_hits,
    has_opponent ? min_gap : -1.0, passes, side_flips, invalid, lat_mean, percentile(lat, 0.95),
    percentile(lat, 1.0), percentile(beta, 0.99), percentile(ess, 0.5),
    percentile(solve_ms, 0.5), percentile(solve_ms, 0.99));
  return 0;
}
