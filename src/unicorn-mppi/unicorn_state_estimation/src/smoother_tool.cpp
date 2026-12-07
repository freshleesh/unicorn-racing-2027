#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/reader.hpp>

#include "adapters.hpp"
#include "unicorn_state_estimation/history.hpp"
#include "unicorn_state_estimation/smoother.hpp"

namespace
{
const char * kHeader =
  "t,px,py,psi,vx,vy,r,rdot,beta,ax_cg,ay_cg,std_px,std_py,std_psi,std_vx,std_vy,std_r,std_rdot,"
  "std_beta,std_ax,std_ay,bg,bax,bay,steer,wheel,segment,dead_reckoning\n";

void row(
  std::ofstream & f, const unicorn_se::Settings & s, const unicorn_se::SmoothedSample & p,
  double noise, bool dead)
{
  using namespace unicorn_se;
  const Derived d = derive(s, p, noise);
  auto sd = [&p](int i) {return std::sqrt(std::max(0.0, p.P(i, i)));};
  char line[640];
  std::snprintf(
    line, sizeof(line),
    "%.6f,%.5f,%.5f,%.6f,%.5f,%.5f,%.6f,%.5f,%.6f,%.5f,%.5f,%.5f,%.5f,%.6f,%.5f,%.5f,%.6f,%.5f,"
    "%.6f,%.5f,%.5f,%.6f,%.5f,%.5f,%.5f,%.5f,%d,%d\n",
    p.t, p.x[kPx], p.x[kPy], p.x[kPsi], p.x[kVx], p.x[kVy], p.x[kR], p.x[kRdot], d.beta, d.ax,
    d.ay, sd(kPx), sd(kPy), sd(kPsi), sd(kVx), sd(kVy), sd(kR), sd(kRdot), d.beta_std, d.ax_std,
    d.ay_std, p.x[kBg], p.x[kBax], p.x[kBay], p.have_steer ? p.steer : std::nan(""), p.wheel,
    p.segment, dead ? 1 : 0);
  f << line;
}
}  // namespace

int main(int argc, char ** argv)
{
  using namespace unicorn_se;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("state_estimator");
  const std::string bag = node->declare_parameter("bag", std::string());
  const std::string out = node->declare_parameter("out", std::string());
  if (bag.empty() || out.empty()) {
    std::fprintf(stderr, "need -p bag:=<dir> -p out:=<prefix>\n");
    return 2;
  }

  std::vector<Measurement> all;
  std::unique_ptr<Estimator> online;
  std::unique_ptr<Adapters> adapters;
  std::ofstream online_csv(out + "_online.csv");
  online_csv << kHeader;
  bool seeded = false;
  adapters = std::make_unique<Adapters>(
    *node, [&](const Measurement & z) {
      all.push_back(z);
      if (!online) {online = std::make_unique<Estimator>(adapters->settings());}
      if (!seeded) {
        seeded = true;
        online->setInitialBiases(adapters->gyroBias(), 0.0, 0.0);
      }
      online->add(z);
      if (z.kind == Kind::kImu && online->initialised()) {
        const Snapshot & s = online->latest();
        SmoothedSample p;
        p.t = s.t; p.x = s.x; p.P = s.P; p.imu_ax = s.ax; p.imu_ay = s.ay;
        p.steer = s.steer; p.have_steer = s.have_steer; p.wheel = s.wheel; p.segment = s.segment;
        row(online_csv, online->settings(), p, adapters->imuNoiseStd(), online->deadReckoning(s.t));
      }
    });

  const Topics & t = adapters->topics();
  std::map<std::string, std::string> inputs{
    {t.imu, "imu"}, {t.pose, "pose"}, {t.wheel, "wheel"}, {t.command, "command"}};
  if (!t.stamp_filter.empty()) {inputs[t.stamp_filter] = "stamp_filter";}
  if (!adapters->mounted()) {inputs["/tf_static"] = "tf_static";}
  std::map<std::string, size_t> counts;
  rosbag2_cpp::Reader reader;
  reader.open(bag);
  while (reader.has_next()) {
    const auto m = reader.read_next();
    const auto it = inputs.find(m->topic_name);
    if (it == inputs.end()) {continue;}
    ++counts[it->second];
    const rclcpp::SerializedMessage raw(*m->serialized_data);
    adapters->feed(it->second, raw, static_cast<double>(m->recv_timestamp) * 1e-9);
  }
  for (const auto & kv : inputs) {
    std::printf("  %-12s %-36s %zu messages\n", kv.second.c_str(), kv.first.c_str(),
      counts[kv.second]);
  }

  if (!online) {
    std::fprintf(stderr, "no usable measurements (mount.source tf needs /tf_static in the bag)\n");
    return 1;
  }

  std::vector<PoseRecord> poses;
  const auto samples = smooth(
    adapters->settings(), all, adapters->gyroBias(), 0.0, 0.0, &poses);
  std::ofstream pose_csv(out + "_poses.csv");
  pose_csv << "t,innovation_along,innovation_across,innovation_yaw,nis,result,vx,yaw_rate\n";
  for (const auto & p : poses) {
    const char * result = p.result == PoseResult::kAccepted ? "1" :
      p.result == PoseResult::kRelocalised ? "3" : p.result == PoseResult::kRejected ? "2" : "0";
    char line[200];
    std::snprintf(
      line, sizeof(line), "%.6f,%.5f,%.5f,%.6f,%.3f,%s,%.4f,%.5f\n", p.t, p.innovation[0],
      p.innovation[1], p.innovation[2], p.nis, result, p.vx, p.yaw_rate);
    pose_csv << line;
  }
  std::ofstream smoothed(out + "_smoothed.csv");
  smoothed << kHeader;
  for (const auto & p : samples) {row(smoothed, adapters->settings(), p, adapters->imuNoiseStd(), false);}

  const HistoryStats h = online->stats();
  const Settings & s = adapters->settings();
  std::ofstream meta(out + "_meta.yaml");
  meta << "bag: " << bag << "\nreference_point: centre_of_gravity\n"
       << "mass: " << s.vehicle.m << "\nyaw_inertia: " << s.vehicle.Iz << "\nlf: " << s.vehicle.lf
       << "\nlr: " << s.vehicle.lr << "\nimu_lever: [" << s.imu_x << ", " << s.imu_y << "]\n"
       << "calibration: {applied: " << (adapters->calibration().ok ? "true" : "false")
       << ", reason: '" << adapters->calibration().why << "', roll_correction: "
       << adapters->calibration().roll_correction << ", pitch_correction: "
       << adapters->calibration().pitch_correction << ", gyro_bias_z: " << adapters->gyroBias()
       << "}\nonline: {pose_accepted: " << h.pose_accepted << ", pose_rejected: " << h.pose_rejected
       << ", relocalisations: " << h.relocalisations << ", late: " << h.late << ", too_old: "
       << h.too_old << ", replayed_steps: " << h.replayed << ", max_replay_depth: " << h.max_depth
       << "}\npose_dropped_by_stamp_filter: " << adapters->poseDroppedByFilter()
       << "\nsamples: " << samples.size() << "\n";
  std::printf(
    "  calibration %s | online: poses accepted %lu rejected %lu relocalised %lu, late %lu "
    "(deepest replay %d), too old %lu | smoothed samples %zu\n",
    adapters->calibration().ok ? "applied" : adapters->calibration().why, h.pose_accepted,
    h.pose_rejected, h.relocalisations, h.late, h.max_depth, h.too_old, samples.size());
  rclcpp::shutdown();
  return samples.empty() ? 1 : 0;
}
