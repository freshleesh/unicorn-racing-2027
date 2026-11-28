// SOSLAB GL-5 -> sensor_msgs/LaserScan using the official SOSLAB SDK.
//
// SDK geometry (soslab_api/internal/Sensor/src/GL5.cpp): N points over h_fov = 270 deg,
// angle_i = i * 270/(N-1) - 45 [deg], x = d cos(a), y = d sin(a), d in mm, d == 0 -> no return.
// The sensor's forward direction is SDK angle 90 deg, so ROS angle = SDK angle - 90 deg,
// i.e. angle_min = -135 deg, angle_max = +135 deg (x forward, counter-clockwise).
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <sys/stat.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "Lidar.h"
#include "soslab_diag.h"

class GL5Node : public rclcpp::Node
{
public:
  GL5Node() : Node("gl5_node")
  {
    sensor_ip_ = declare_parameter<std::string>("sensor_ip", "10.110.1.2");
    sensor_port_ = declare_parameter<int>("sensor_port", 2000);
    pc_ip_ = declare_parameter<std::string>("pc_ip", "10.110.1.3");
    pc_port_ = declare_parameter<int>("pc_port", 3000);
    frame_id_ = declare_parameter<std::string>("frame_id", "gl5_laser");
    topic_ = declare_parameter<std::string>("topic", "scan");
    fov_deg_ = declare_parameter<double>("fov_deg", 270.0);
    range_min_ = declare_parameter<double>("range_min", 0.05);
    range_max_ = declare_parameter<double>("range_max", 25.0);
    reverse_ = declare_parameter<bool>("reverse", false);   // true if the scan comes out mirrored
    query_info_ = declare_parameter<bool>("query_info", false);  // log serial/FW/ethernet config at startup
    // header.stamp = receive time + time_offset = time of the FIRST beam (LaserScan convention).
    // Negative: the frame was measured before it arrived.
    time_offset_ = declare_parameter<double>("time_offset", 0.0);
    // Diagnostics (2026-11-23): one CSV line per frame in <diag_dir>/gl5diag_<MMDD_HHMMSS>.csv ("" = off) and a
    // WARN on every inter-frame gap > gap_warn_s, with the SDK counters over the gap (see soslab_diag.h).
    diag_dir_ = declare_parameter<std::string>("diag_dir", "~/gl5diag");
    gap_warn_s_ = declare_parameter<double>("gap_warn_s", 0.06);
    open_diag();

    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(topic_, rclcpp::SensorDataQoS());
  }

  ~GL5Node() override
  {
    if (diag_) { std::fclose(diag_); diag_ = nullptr; }
    // Stop and disconnect first: unregistering while the SDK's receive thread is still
    // running makes it call an empty std::function (std::bad_function_call on shutdown).
    if (lidar_) {
      lidar_->streamStop();
      lidar_->disconnectLidar();
      lidar_.reset();
    }
  }

  bool start()
  {
    soslab::lidarParameters p;
    p.lidarTypeValue = soslab::lidarType::GL5;
    p.conectionTypeValue = soslab::connectionType::ETHERNET;
    p.lidarIP = sensor_ip_;
    p.lidarPort = sensor_port_;
    p.pcIP = pc_ip_;
    p.pcPort = pc_port_;

    lidar_ = std::make_shared<soslab::Lidar>();
    lidar_->setParameters(p);
    RCLCPP_INFO(get_logger(), "SOSLAB SDK %s | connecting GL-5 %s:%d from %s:%d",
                lidar_->getSDKVersion().c_str(), sensor_ip_.c_str(), sensor_port_, pc_ip_.c_str(), pc_port_);
    if (!lidar_->connectLidar()) {
      RCLCPP_ERROR(get_logger(), "connectLidar failed (check IP/port and the PC interface address)");
      return false;
    }

    if (query_info_) {
      std::string serial, fw;
      if (lidar_->getSerialNum(serial)) RCLCPP_INFO(get_logger(), "serial: %s", serial.c_str());
      if (lidar_->getFWVersion(fw)) RCLCPP_INFO(get_logger(), "firmware: %s", fw.c_str());
      std::string sip, pip, mask, gw, mac;
      int sport = 0, pport = 0;
      if (lidar_->getEthernetInfo(sip, sport, pip, pport, mask, gw, mac)) {
        RCLCPP_INFO(get_logger(), "sensor config: sensor %s:%d  pc %s:%d  mask %s  mac %s",
                    sip.c_str(), sport, pip.c_str(), pport, mask.c_str(), mac.c_str());
      }
    }

    lidar_->registerGetDataCallBack(
      [this](std::shared_ptr<const soslab::FrameData> f) { on_frame(f); });
    lidar_->streamStop();
    if (!lidar_->streamStart()) {
      RCLCPP_ERROR(get_logger(), "streamStart failed");
      return false;
    }
    RCLCPP_INFO(get_logger(), "streaming -> %s (frame %s)", pub_->get_topic_name(), frame_id_.c_str());
    return true;
  }

private:
  void on_frame(std::shared_ptr<const soslab::FrameData> f)
  {
    if (!f || f->depth.empty() || f->depth[0].size() < 2) {
      return;
    }
    const auto now = this->now();
    const auto t_cb0 = std::chrono::steady_clock::now();
    const auto & depth = f->depth[0];
    const bool has_int = !f->intensity.empty() && f->intensity[0].size() == depth.size();
    const size_t n = depth.size();

    auto msg = std::make_unique<sensor_msgs::msg::LaserScan>();
    msg->header.stamp = now + rclcpp::Duration::from_seconds(time_offset_);
    msg->header.frame_id = frame_id_;
    const double fov = fov_deg_ * M_PI / 180.0;
    msg->angle_min = static_cast<float>(-fov / 2.0);
    msg->angle_max = static_cast<float>(fov / 2.0);
    msg->angle_increment = static_cast<float>(fov / static_cast<double>(n - 1));
    if (last_stamp_.nanoseconds() > 0) {
      const double dt = (now - last_stamp_).seconds();
      if (dt > 0.0 && dt < 1.0) scan_time_ = 0.9 * scan_time_ + 0.1 * dt;
    }
    last_stamp_ = now;
    msg->scan_time = static_cast<float>(scan_time_);
    // Beams are measured in index order (angle_min first, verified 2026-11-06 floor-spin bag).
    // One revolution = scan_time; the n published beams cover fov of 2*pi, so the beam spacing is
    // scan_time * fov / (2*pi) / n (12.5 us at 40 Hz / 270 deg / 1500 beams).
    msg->time_increment = static_cast<float>(scan_time_ * fov / (2.0 * M_PI) / static_cast<double>(n));
    msg->range_min = static_cast<float>(range_min_);
    msg->range_max = static_cast<float>(range_max_);
    msg->ranges.resize(n);
    if (has_int) msg->intensities.resize(n);

    for (size_t i = 0; i < n; ++i) {
      const size_t src = reverse_ ? (n - 1 - i) : i;
      const double r = static_cast<double>(depth[src]) / 1000.0;
      msg->ranges[i] = (depth[src] == 0 || r < range_min_ || r > range_max_)
                         ? std::numeric_limits<float>::infinity()
                         : static_cast<float>(r);
      if (has_int) msg->intensities[i] = static_cast<float>(f->intensity[0][src]);
    }
    const auto t_pub0 = std::chrono::steady_clock::now();
    pub_->publish(std::move(msg));
    const auto t_pub1 = std::chrono::steady_clock::now();
    log_frame(now, std::chrono::duration<double, std::milli>(t_pub0 - t_cb0).count(),
              std::chrono::duration<double, std::milli>(t_pub1 - t_pub0).count());
  }

  void open_diag()
  {
    if (diag_dir_.empty()) return;
    std::string d = diag_dir_;
    if (d[0] == '~') { const char * h = std::getenv("HOME"); d = std::string(h ? h : "") + d.substr(1); }
    ::mkdir(d.c_str(), 0775);
    char ts[32]; std::time_t t = std::time(nullptr); std::strftime(ts, sizeof(ts), "%m%d_%H%M%S", std::localtime(&t));
    const std::string fn = d + "/gl5diag_" + ts + ".csv";
    diag_ = std::fopen(fn.c_str(), "w");
    if (!diag_) { RCLCPP_WARN(get_logger(), "diag: cannot open %s", fn.c_str()); return; }
    std::fprintf(diag_, "t,dt_ms,udp_rx,udp_q_drop,parse_err,frames,frame_q_drop,word,prep_ms,pub_ms,prev_pub_ms\n");
    RCLCPP_INFO(get_logger(), "diag -> %s", fn.c_str());
  }

  // Called once per published frame (SDK callback thread).
  void log_frame(const rclcpp::Time & now, double prep_ms, double pub_ms)
  {
    namespace D = soslab::diag;
    const uint64_t rx = D::udp_rx, qd = D::udp_q_drop, pe = D::parse_err, fr = D::frames, fd = D::frame_q_drop;
    const uint32_t w = D::last_word;
    const double dt = diag_last_.nanoseconds() > 0 ? (now - diag_last_).seconds() : 0.0;
    if (diag_) std::fprintf(diag_, "%.4f,%.1f,%lu,%lu,%lu,%lu,%lu,%u,%.2f,%.2f,%.2f\n", now.seconds(), dt * 1e3,
                            (unsigned long)rx, (unsigned long)qd, (unsigned long)pe, (unsigned long)fr, (unsigned long)fd, w,
                            prep_ms, pub_ms, prev_pub_ms_);
    if (diag_ && ++diag_n_ % 40 == 0) std::fflush(diag_);
    if (dt > gap_warn_s_) {
      RCLCPP_WARN(get_logger(), "gap %.0f ms: udp_rx +%lu, udp_q_drop +%lu, parse_err +%lu, frames +%lu, frame_q_drop +%lu, "
                  "word %u->%u, previous publish took %.1f ms", dt * 1e3, (unsigned long)(rx - p_rx_), (unsigned long)(qd - p_qd_),
                  (unsigned long)(pe - p_pe_), (unsigned long)(fr - p_fr_), (unsigned long)(fd - p_fd_), p_w_, w, prev_pub_ms_);
    }
    diag_last_ = now; p_rx_ = rx; p_qd_ = qd; p_pe_ = pe; p_fr_ = fr; p_fd_ = fd; p_w_ = w; prev_pub_ms_ = pub_ms;
  }

  std::string sensor_ip_, pc_ip_, frame_id_, topic_;
  int sensor_port_, pc_port_;
  double fov_deg_, range_min_, range_max_;
  bool reverse_;
  bool query_info_;
  double time_offset_;
  std::string diag_dir_;
  double gap_warn_s_ = 0.06;
  std::FILE * diag_ = nullptr;
  uint64_t diag_n_ = 0, p_rx_ = 0, p_qd_ = 0, p_pe_ = 0, p_fr_ = 0, p_fd_ = 0;
  uint32_t p_w_ = 0;
  double prev_pub_ms_ = 0.0;
  rclcpp::Time diag_last_{0, 0, RCL_ROS_TIME};
  double scan_time_ = 1.0 / 15.0;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  std::shared_ptr<soslab::Lidar> lidar_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GL5Node>();
  if (!node->start()) {
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
