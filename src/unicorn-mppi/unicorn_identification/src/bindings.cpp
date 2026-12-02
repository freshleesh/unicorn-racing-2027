#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "vehicle_dynamics/actuators.hpp"
#include "vehicle_dynamics/files.hpp"
#include "vehicle_dynamics/single_track.hpp"
#include "vehicle_dynamics/tire.hpp"

namespace py = pybind11;
namespace vd = vehicle_dynamics;
using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;

namespace
{
std::vector<double> vec(const Array & a)
{
  return std::vector<double>(a.data(), a.data() + a.size());
}

Array array(const std::vector<double> & v)
{
  return Array(static_cast<py::ssize_t>(v.size()), v.data());
}

void sameSize(const std::vector<std::vector<double>> & all)
{
  for (const auto & v : all) {
    if (v.size() != all.front().size()) {throw std::invalid_argument("arrays differ in length");}
  }
}

int subSteps(double dt)
{
  return std::max(1, static_cast<int>(std::ceil(dt / 0.001 - 1e-6)));
}

struct Held
{
  const std::vector<double> & t;
  const std::vector<double> & u;
  size_t next{0};
  double value;
  Held(const std::vector<double> & t_, const std::vector<double> & u_, double before)
  : t(t_), u(u_), value(before) {}
  double at(double now)
  {
    while (next < t.size() && t[next] <= now + 1e-9) {value = u[next++];}
    return value;
  }
  /// The mean of the held command over (from, to]: continuous in a delay, so a
  /// least-squares fit has a gradient. Calls must advance.
  double mean(double from, double to)
  {
    at(from);
    double sum = 0.0, last = from;
    while (next < t.size() && t[next] < to) {
      sum += value * (t[next] - last);
      last = t[next];
      value = u[next++];
    }
    sum += value * (to - last);
    return to > from ? sum / (to - from) : value;
  }
};

Array servoResponse(
  const Array & grid, const Array & cmd_t, const Array & cmd, double delay, double tau,
  double rate_max, double gain, double offset, double s_min, double s_max, double initial)
{
  const auto t = vec(grid), ct = vec(cmd_t), cu = vec(cmd);
  sameSize({ct, cu});
  vd::VehicleParams p;
  p.s_min = s_min; p.s_max = s_max; p.sv_max = rate_max;
  vd::ActuatorParams a;
  a.steer_delay = delay; a.steer_tau = tau;
  std::vector<double> out(t.size());
  double angle = initial;
  Held held(ct, cu, cu.empty() ? 0.0 : cu.front());
  for (size_t i = 0; i < t.size(); ++i) {
    const double dt = i ? t[i] - t[i - 1] : 0.0;
    if (dt > 0.0) {
      const int n = subSteps(dt);
      const double h = dt / n;
      for (int k = 0; k < n; ++k) {
        const double from = t[i - 1] + k * h - delay;
        const double target = std::clamp(gain * held.mean(from, from + h) + offset, s_min, s_max);
        angle = vd::steeringStep(p, a, angle, target, h);
      }
    }
    out[i] = angle;
  }
  return array(out);
}

Array speedResponse(
  const Array & grid, const Array & cmd_t, const Array & cmd, double delay, double tau_accel,
  double tau_decel, double accel_limit, double decel_limit, double v_switch, double initial)
{
  const auto t = vec(grid), ct = vec(cmd_t), cu = vec(cmd);
  sameSize({ct, cu});
  vd::VehicleParams p;
  p.v_switch = v_switch;
  vd::ActuatorParams a;
  a.speed_tau_accel = tau_accel; a.speed_tau_decel = tau_decel;
  a.accel_limit = accel_limit; a.decel_limit = decel_limit;
  std::vector<double> out(t.size());
  double speed = initial;
  Held held(ct, cu, 0.0);
  for (size_t i = 0; i < t.size(); ++i) {
    const double dt = i ? t[i] - t[i - 1] : 0.0;
    if (dt > 0.0) {
      const int n = subSteps(dt);
      const double h = dt / n;
      for (int k = 0; k < n; ++k) {
        const double from = t[i - 1] + k * h - delay;
        speed = vd::speedStep(p, a, speed, held.mean(from, from + h), h);
      }
    }
    out[i] = speed;
  }
  return array(out);
}

py::dict forces(
  const vd::VehicleParams & vp, const vd::TireParams & tp, const Array & vx, const Array & vy,
  const Array & r, const Array & steer, const Array & wheel, const Array & ax)
{
  const auto a = vec(vx), b = vec(vy), c = vec(r), d = vec(steer), w = vec(wheel), x = vec(ax);
  sameSize({a, b, c, d, w, x});
  const size_t n = a.size();
  std::vector<double> ffx(n), ffy(n), rfx(n), rfy(n), ffz(n), rfz(n), sf(n), sr(n), alf(n), alr(n),
    bfx(n), bfy(n), mz(n);
  for (size_t i = 0; i < n; ++i) {
    const auto f = vd::computeForces(vp, tp, {a[i], b[i], c[i]}, d[i], w[i], x[i]);
    ffx[i] = f.front.fx; ffy[i] = f.front.fy; rfx[i] = f.rear.fx; rfy[i] = f.rear.fy;
    ffz[i] = f.front.fz; rfz[i] = f.rear.fz;
    sf[i] = f.front.slip_ratio; sr[i] = f.rear.slip_ratio;
    alf[i] = f.front.slip_angle; alr[i] = f.rear.slip_angle;
    bfx[i] = f.fx; bfy[i] = f.fy; mz[i] = f.mz;
  }
  py::dict out;
  out["fx_front"] = array(ffx); out["fy_front"] = array(ffy);
  out["fx_rear"] = array(rfx); out["fy_rear"] = array(rfy);
  out["fz_front"] = array(ffz); out["fz_rear"] = array(rfz);
  out["slip_front"] = array(sf); out["slip_rear"] = array(sr);
  out["alpha_front"] = array(alf); out["alpha_rear"] = array(alr);
  out["fx_body"] = array(bfx); out["fy_body"] = array(bfy); out["mz"] = array(mz);
  return out;
}

py::tuple bicycle(
  const vd::VehicleParams & vp, const vd::TireParams & tp, const Array & grid,
  const Array & steer, const Array & vx, const Array & wheel, const Array & ax,
  double vy0, double r0)
{
  const auto t = vec(grid), d = vec(steer), u = vec(vx), w = vec(wheel), x = vec(ax);
  sameSize({t, d, u, w, x});
  std::vector<double> vy(t.size()), r(t.size());
  double lat = vy0, yaw = r0;
  for (size_t i = 0; i < t.size(); ++i) {
    vy[i] = lat; r[i] = yaw;
    if (i + 1 == t.size()) {break;}
    double dt = t[i + 1] - t[i];
    if (dt <= 0.0) {continue;}
    const int n = subSteps(dt);
    const double h = dt / n;
    for (int k = 0; k < n; ++k) {
      const double s = (k + 0.5) / n;
      const auto at = [i, s](const std::vector<double> & v) {return v[i] + s * (v[i + 1] - v[i]);};
      const double ui = at(u);
      const auto f = vd::computeForces(vp, tp, {ui, lat, yaw}, at(d), at(w), at(x));
      const double dlat = f.fy / vp.m - ui * yaw;
      yaw += f.mz / vp.Iz * h;
      lat += dlat * h;
    }
  }
  return py::make_tuple(array(vy), array(r));
}

py::dict simulate(
  const vd::VehicleParams & vp, const vd::TireParams & tp, const vd::ActuatorParams & ap,
  const Array & cmd_t, const Array & cmd_steer, const Array & cmd_speed, double duration,
  double rate, double v0)
{
  const auto ct = vec(cmd_t), cs = vec(cmd_steer), cv = vec(cmd_speed);
  sameSize({ct, cs, cv});
  vd::SingleTrack car(vp, tp, ap);
  car.state.v.vx = v0;
  car.speed.reset(v0);
  Held steer(ct, cs, 0.0), speed(ct, cv, v0);
  std::vector<double> t, x, y, yaw, vx, vy, r, rdot, ax, ay, delta, wheel;
  const double dt = 0.001;
  const int every = std::max(1, static_cast<int>(std::lround(1.0 / (rate * dt))));
  const int steps = static_cast<int>(std::lround(duration / dt));
  for (int k = 0; k < steps; ++k) {
    const double now = k * dt;
    const auto & f = car.step(steer.at(now), speed.at(now), dt);
    if (k % every == 0) {
      t.push_back(car.state.time); x.push_back(car.state.x); y.push_back(car.state.y);
      yaw.push_back(car.state.yaw); vx.push_back(car.state.v.vx); vy.push_back(car.state.v.vy);
      r.push_back(car.state.v.yaw_rate); rdot.push_back(f.mz / vp.Iz); ax.push_back(f.fx / vp.m);
      ay.push_back(f.fy / vp.m); delta.push_back(car.steering.angle());
      wheel.push_back(car.speed.speed());
    }
  }
  py::dict out;
  out["t"] = array(t); out["x"] = array(x); out["y"] = array(y); out["yaw"] = array(yaw);
  out["vx"] = array(vx); out["vy"] = array(vy); out["r"] = array(r); out["rdot"] = array(rdot);
  out["ax"] = array(ax); out["ay"] = array(ay); out["steer"] = array(delta);
  out["wheel"] = array(wheel);
  return out;
}
}  // namespace

PYBIND11_MODULE(unicorn_identification_vd, m)
{
  m.doc() = "vehicle_dynamics for the identification tool";
  py::class_<vd::VehicleParams>(m, "VehicleParams").def(py::init<>())
  .def_readwrite("m", &vd::VehicleParams::m).def_readwrite("Iz", &vd::VehicleParams::Iz)
  .def_readwrite("lf", &vd::VehicleParams::lf).def_readwrite("lr", &vd::VehicleParams::lr)
  .def_readwrite("h", &vd::VehicleParams::h).def_readwrite("g", &vd::VehicleParams::g)
  .def_readwrite("s_min", &vd::VehicleParams::s_min)
  .def_readwrite("s_max", &vd::VehicleParams::s_max)
  .def_readwrite("sv_max", &vd::VehicleParams::sv_max)
  .def_readwrite("v_min", &vd::VehicleParams::v_min)
  .def_readwrite("v_max", &vd::VehicleParams::v_max)
  .def_readwrite("v_switch", &vd::VehicleParams::v_switch)
  .def("copy", [](const vd::VehicleParams & s) {return s;});
  py::class_<vd::AxleTire>(m, "AxleTire").def(py::init<>())
  .def_readwrite("B", &vd::AxleTire::B).def_readwrite("C", &vd::AxleTire::C)
  .def_readwrite("D", &vd::AxleTire::D).def_readwrite("E", &vd::AxleTire::E)
  .def("copy", [](const vd::AxleTire & s) {return s;});
  py::class_<vd::TireParams>(m, "TireParams").def(py::init<>())
  .def_readwrite("mu", &vd::TireParams::mu).def_readwrite("front", &vd::TireParams::front)
  .def_readwrite("rear", &vd::TireParams::rear).def_readwrite("kx", &vd::TireParams::kx)
  .def_readwrite("slip_v_ref", &vd::TireParams::slip_v_ref)
  .def_readwrite("load_transfer_tau", &vd::TireParams::load_transfer_tau)
  .def_readwrite("blend_v_low", &vd::TireParams::blend_v_low)
  .def_readwrite("blend_v_high", &vd::TireParams::blend_v_high)
  .def_readwrite("lateral_tau", &vd::TireParams::lateral_tau)
  .def("copy", [](const vd::TireParams & s) {return s;});
  py::class_<vd::ActuatorParams>(m, "ActuatorParams").def(py::init<>())
  .def_readwrite("steer_delay", &vd::ActuatorParams::steer_delay)
  .def_readwrite("steer_tau", &vd::ActuatorParams::steer_tau)
  .def_readwrite("speed_tau_accel", &vd::ActuatorParams::speed_tau_accel)
  .def_readwrite("speed_tau_decel", &vd::ActuatorParams::speed_tau_decel)
  .def_readwrite("accel_limit", &vd::ActuatorParams::accel_limit)
  .def_readwrite("decel_limit", &vd::ActuatorParams::decel_limit)
  .def_readwrite("command_timeout", &vd::ActuatorParams::command_timeout)
  .def("copy", [](const vd::ActuatorParams & s) {return s;});
  m.def(
    "load", [](const std::string & vehicle, const std::string & surface) {
      const vd::Vehicle car = vd::loadVehicle(vehicle, surface);
      return py::make_tuple(car.v, car.t, car.a);
    }, "(VehicleParams, TireParams, ActuatorParams) of $UNICORN_WS/src/unicorn-mppi/config/<vehicle>");
  m.def(
    "magic_formula", [](const vd::AxleTire & axle, const Array & alpha) {
      auto out = vec(alpha);
      // the identification's sign: positive slip angle gives positive force
      for (double & x : out) {x = -vd::magicFormulaLateral(axle, x);}
      return array(out);
    }, "Fy/Fz of an axle for slip angles (positive in -> positive out)");
  m.def("servo_response", &servoResponse);
  m.def("speed_response", &speedResponse);
  m.def("forces", &forces);
  m.def("bicycle", &bicycle);
  m.def("simulate", &simulate);
}
