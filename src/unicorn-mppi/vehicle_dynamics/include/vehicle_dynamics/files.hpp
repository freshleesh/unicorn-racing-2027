// The one C++ reader of vehicle parameters. Files are read from the source tree
// under $UNICORN_WS (no install path), so a value change needs no rebuild.
#pragma once
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include "vehicle_dynamics/actuators.hpp"
#include "vehicle_dynamics/params.hpp"

namespace vehicle_dynamics
{

struct Geometry
{
  double track_front{0.0}, track_rear{0.0};
  double width_over_wheels{0.0};
  double body_width{0.0};
  double length{0.0};
  double rear_overhang{-1.0};  ///< rear axle to tail; negative: body centred on the axles
};

namespace files_detail
{
inline YAML::Node at(const YAML::Node & root, const std::string & path, const std::string & key)
{
  YAML::Node node = YAML::Clone(root);
  size_t begin = 0;
  while (begin <= key.size()) {
    const size_t end = std::min(key.find('.', begin), key.size());
    const std::string part = key.substr(begin, end - begin);
    if (!node.IsMap() || !node[part]) {
      throw std::runtime_error(path + ": missing key " + key);
    }
    node.reset(node[part]);
    begin = end + 1;
  }
  return node;
}

inline YAML::Node open(const std::string & path)
{
  try {
    return YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("cannot read " + path + ": " + e.what());
  }
}

struct Reader
{
  explicit Reader(const std::string & p)
  : path(p), root(open(p)) {}
  double operator()(const std::string & key) const
  {
    try {
      return at(root, path, key).as<double>();
    } catch (const YAML::Exception &) {
      throw std::runtime_error(path + ": " + key + " is not a number");
    }
  }
  std::string path;
  YAML::Node root;
};

inline YAML::Node rosParameters(const YAML::Node & root, const std::string & path)
{
  return at(at(root, path, "/**"), path, "ros__parameters");
}
}  // namespace files_detail

inline std::string workspaceRoot()
{
  const char * ws = std::getenv("UNICORN_WS");
  if (!ws || !*ws) {
    throw std::runtime_error(
            "UNICORN_WS is not set: source unicorn.sh (vehicle files are read from "
            "$UNICORN_WS/src/unicorn-mppi/config/<vehicle>/)");
  }
  return ws;
}

inline std::string vehicleDir(const std::string & vehicle)
{
  return workspaceRoot() + "/src/unicorn-mppi/config/" + vehicle;
}

inline std::string teamConfigDir() {return workspaceRoot() + "/src/unicorn_bringup/config";}

inline void loadVehicleFile(
  const std::string & path, VehicleParams & v, Geometry * geometry = nullptr)
{
  const files_detail::Reader y(path);
  v.m = y("mass");
  v.Iz = y("yaw_inertia");
  v.lf = y("cg_to_front");
  v.lr = y("cg_to_rear");
  v.h = y("cg_height");
  const Geometry g{y("track_front"), y("track_rear"), y("width_over_wheels"), y("body_width"),
    y("length")};
  if (geometry) {
    *geometry = g;
    if (y.root["rear_overhang"]) {geometry->rear_overhang = y("rear_overhang");}
  }
}

/// Steering angle and speed limits are not here: they come from cmd_gate.yaml.
inline void loadActuatorFile(const std::string & path, VehicleParams & v, ActuatorParams & a)
{
  const files_detail::Reader y(path);
  v.sv_max = y("steering.rate_max");
  v.v_switch = y("speed.v_switch");
  a.steer_delay = y("steering.delay");
  a.steer_tau = y("steering.tau");
  a.speed_tau_accel = y("speed.tau_accel");
  a.speed_tau_decel = y("speed.tau_decel");
  a.accel_limit = y("speed.accel_limit");
  a.decel_limit = y("speed.decel_limit");
  a.command_timeout = y("command_timeout");
}

inline void loadTireFile(const std::string & path, TireParams & t)
{
  const files_detail::Reader y(path);
  t.mu = y("tire.mu");
  t.front = {y("tire.front.B"), y("tire.front.C"), y("tire.front.D"), y("tire.front.E")};
  t.rear = {y("tire.rear.B"), y("tire.rear.C"), y("tire.rear.D"), y("tire.rear.E")};
  t.kx = y("tire.kx");
  t.slip_v_ref = y("tire.slip_v_ref");
  t.load_transfer_tau = y("load_transfer.tau");
  t.blend_v_low = y("low_speed.blend_v_low");
  t.blend_v_high = y("low_speed.blend_v_high");
  t.lateral_tau = y("low_speed.lateral_tau");
}

inline Resistance loadResistance(const std::string & path)
{
  const files_detail::Reader y(path);
  return {y("resistance.rolling_accel"), y("resistance.drag")};
}

inline SteeringLink loadSteeringLink(const std::string & path)
{
  const files_detail::Reader y(path);
  return {y("steering.link_scale"), y("steering.link_offset")};
}

/// Team VESC calibration (src/unicorn_bringup/config/vesc.yaml).
struct VescFile
{
  double erpm_gain{0.0}, erpm_offset{0.0};
  ServoMap servo;
  double wheelbase{0.0};
  double servo_min{0.0}, servo_max{1.0}, speed_min{0.0}, speed_max{0.0};
};

inline VescFile loadVescFile(const std::string & path)
{
  const auto root = files_detail::open(path);
  const auto p = files_detail::rosParameters(root, path);
  auto num = [&](const char * key) {return files_detail::at(p, path, key).as<double>();};
  return {num("speed_to_erpm_gain"), num("speed_to_erpm_offset"),
    {num("steering_angle_to_servo_gain"), num("steering_angle_to_servo_offset")},
    num("wheelbase"), num("servo_min"), num("servo_max"), num("speed_min"), num("speed_max")};
}

/// Team command limits (src/unicorn_bringup/config/cmd_gate.yaml).
struct CmdGateFile
{
  double max_speed{0.0}, max_steering_left{0.0}, max_steering_right{0.0};
  double timeout{0.0}, rate{0.0};
};

inline CmdGateFile loadCmdGateFile(const std::string & path)
{
  const auto root = files_detail::open(path);
  const auto p = files_detail::rosParameters(root, path);
  auto num = [&](const char * key) {return files_detail::at(p, path, key).as<double>();};
  return {num("max_speed"), num("max_steering_left"), num("max_steering_right"), num("timeout"),
    num("rate")};
}

inline void applyCmdGate(const CmdGateFile & gate, VehicleParams & v)
{
  v.s_min = -gate.max_steering_right;
  v.s_max = gate.max_steering_left;
  v.v_max = gate.max_speed;
  v.v_min = -gate.max_speed;
}

/// Wheel-angle limits of a stack whose gate is not cmd_gate; 0 keeps the cmd_gate.yaml value.
inline void applySteeringLimits(double left, double right, VehicleParams & v)
{
  if (left > 0.0) {v.s_max = left;}
  if (right > 0.0) {v.s_min = -right;}
}

/// A pose in a parent frame: p [m], rotation matrix (frame -> parent).
struct Pose3
{
  std::array<double, 3> p{{0.0, 0.0, 0.0}};
  std::array<std::array<double, 3>, 3> R{{{{1, 0, 0}}, {{0, 1, 0}}, {{0, 0, 1}}}};

  /// URDF convention, R = Rz(yaw) Ry(pitch) Rx(roll).
  static Pose3 fromRpy(const std::array<double, 3> & xyz, const std::array<double, 3> & rpy)
  {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]),
      sp = std::sin(rpy[1]), cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    Pose3 out;
    out.p = xyz;
    out.R = {{{{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr}},
      {{sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr}},
      {{-sp, cp * sr, cp * cr}}}};
    return out;
  }
  std::array<double, 3> rpy() const
  {
    return {{std::atan2(R[2][1], R[2][2]),
      -std::asin(std::fmax(-1.0, std::fmin(1.0, R[2][0]))), std::atan2(R[1][0], R[0][0])}};
  }
};

/// Pose of `frame` in base_link from sensors_tf.yaml (parent + transforms.<frame>.{x,y,z,roll,pitch,yaw}).
inline Pose3 loadMounting(const std::string & path, const std::string & frame)
{
  const auto root = files_detail::open(path);
  const auto t = files_detail::at(root, path, "transforms." + frame);
  auto num = [&](const char * key) {
      const auto n = t[key];
      return n ? n.as<double>() : 0.0;
    };
  return Pose3::fromRpy({{num("x"), num("y"), num("z")}}, {{num("roll"), num("pitch"), num("yaw")}});
}

/// Planner collision outline about the CoG, rounded to the millimetre.
struct Outline
{
  double front, rear, half_width;
  std::array<double, 3> circle_offsets;
};

inline Outline outline(const VehicleParams & v, const Geometry & g)
{
  auto mm = [](double x) {return std::round(x * 1000.0) / 1000.0;};
  const double centre = (v.lf - v.lr) / 2.0;
  Outline out;
  out.rear = mm(g.rear_overhang < 0.0 ? centre - g.length / 2.0 : -v.lr - g.rear_overhang);
  out.front = mm(g.rear_overhang < 0.0 ? centre + g.length / 2.0 : out.rear + g.length);
  out.half_width = std::round(g.width_over_wheels / 2.0 * 10000.0) / 10000.0;
  const double middle = mm((out.front + out.rear) / 2.0);
  out.circle_offsets = {{mm(middle - 0.185), middle, mm(middle + 0.185)}};
  return out;
}

/// Everything a node needs about one vehicle, from the one set of files.
struct Vehicle
{
  std::string name, surface, dir;
  VehicleParams v;
  Geometry geometry;
  ActuatorParams a;
  TireParams t;
  Resistance resistance;
  SteeringLink link;
  VescFile vesc;
  CmdGateFile gate;
};

constexpr double kWheelbaseTolerance = 1e-4;

inline Vehicle loadVehicle(const std::string & name, const std::string & surface = "default")
{
  Vehicle out;
  out.name = name;
  out.surface = surface;
  out.dir = vehicleDir(name);
  loadVehicleFile(out.dir + "/vehicle.yaml", out.v, &out.geometry);
  loadActuatorFile(out.dir + "/actuators.yaml", out.v, out.a);
  loadTireFile(out.dir + "/tires/" + surface + ".yaml", out.t);
  out.resistance = loadResistance(out.dir + "/actuators.yaml");
  out.link = loadSteeringLink(out.dir + "/actuators.yaml");
  out.vesc = loadVescFile(teamConfigDir() + "/vesc.yaml");
  out.gate = loadCmdGateFile(teamConfigDir() + "/cmd_gate.yaml");
  applyCmdGate(out.gate, out.v);
  if (std::fabs(out.v.lf + out.v.lr - out.vesc.wheelbase) > kWheelbaseTolerance) {
    throw std::runtime_error(
            out.dir + "/vehicle.yaml: cg_to_front + cg_to_rear = " +
            std::to_string(out.v.lf + out.v.lr) + " differs from the wheelbase " +
            std::to_string(out.vesc.wheelbase) + " in vesc.yaml");
  }
  return out;
}

}  // namespace vehicle_dynamics
