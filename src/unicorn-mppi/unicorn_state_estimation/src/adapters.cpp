#include "adapters.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/serialization.hpp>
#include <std_msgs/msg/float32.hpp>
#include <vesc_msgs/msg/vesc_state_stamped.hpp>

#include "vehicle_dynamics/files.hpp"

namespace unicorn_se
{
namespace
{
double seconds(const builtin_interfaces::msg::Time & t) {return t.sec + 1e-9 * t.nanosec;}

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

template<typename M>
M decode(const rclcpp::SerializedMessage & raw)
{
  M m;
  rclcpp::Serialization<M>().deserialize_message(&raw, &m);
  return m;
}

/// The header stamp of ANY message whose first field is a std_msgs/Header,
/// without knowing its type: after the 4-byte CDR header come sec and nanosec.
double headerStamp(const rclcpp::SerializedMessage & raw)
{
  const auto & r = raw.get_rcl_serialized_message();
  if (r.buffer_length < 12) {return -1.0;}
  int32_t sec;
  uint32_t nanosec;
  std::memcpy(&sec, r.buffer + 4, 4);
  std::memcpy(&nanosec, r.buffer + 8, 4);
  return sec + 1e-9 * nanosec;
}
}  // namespace

Adapters::Adapters(rclcpp::Node & node, Sink sink)
: logger_(node.get_logger()), sink_(std::move(sink))
{
  auto d = [&node](const std::string & name, double value) {
      return node.declare_parameter(name, value);
    };
  auto text = [&node](const std::string & name, const std::string & value) {
      return node.declare_parameter(name, value);
    };
  auto flag = [&node](const std::string & name, bool value) {
      return node.declare_parameter(name, value);
    };

  Settings & s = settings_;
  namespace vd = vehicle_dynamics;
  const std::string vehicle_name = text("vehicle", "SIM");
  const vd::Vehicle car = vd::loadVehicle(vehicle_name, text("surface", "default"));
  s.vehicle = car.v;
  s.tyre = car.t;
  actuator_ = car.a;
  const std::string source = text("mount.source", "file");
  if (source != "file" && source != "tf") {
    throw std::runtime_error("mount.source: " + source + " (file | tf)");
  }
  mount_from_tf_ = source == "tf";
  base_frame_ = text("mount.base_frame", "base_link");
  tf_topic_ = text("mount.tf_topic", "/tf_static");
  const std::string mounting =
    mount_from_tf_ ? tf_topic_ : vd::teamConfigDir() + "/sensors_tf.yaml";
  RCLCPP_INFO(logger_, "vehicle '%s' (%s), transforms '%s'", vehicle_name.c_str(), car.dir.c_str(),
    mounting.c_str());

  topics_.imu = text("imu.topic", "/microstrain/imu/data");
  imu_time_offset_ = d("imu.time_offset", 0.0);
  accel_scale_ = d("imu.accel_scale", 1.0);
  accel_noise_std_ = d("imu.accel_noise_std", 0.1);
  s.gyro_std = d("imu.gyro_std", s.gyro_std);
  imu_frame_ = text("imu.mount_frame", "imu_link");
  const char * parts[6] = {"x", "y", "z", "roll", "pitch", "yaw"};
  for (int i = 0; i < 6; ++i) {
    replaced_[i] = d(
      std::string("imu.mount.") + parts[i], std::numeric_limits<double>::quiet_NaN());
  }

  topics_.pose = text("pose.topic", "/locest/odometry");
  topics_.pose_type = text("pose.type", "odometry");
  pose_time_offset_ = d("pose.time_offset", 0.0);
  pose_std_ = {d("pose.std_x", 0.03), d("pose.std_y", 0.03), d("pose.std_yaw", 0.01)};
  use_msg_covariance_ = flag("pose.use_message_covariance", true);
  pose_min_interval_ = d("pose.min_interval", 0.0);
  pose_frame_ = text("pose.reference_frame", "base_link");
  topics_.stamp_filter = text("pose.stamp_filter_topic", "");
  topics_.stamp_filter_type = text("pose.stamp_filter_type", "sensor_msgs/msg/PointCloud2");
  stamp_tolerance_ = d("pose.stamp_filter_tolerance", 2.0e-6);

  topics_.wheel = text("wheel.topic", "/vesc/sensors/core");
  topics_.wheel_type = text("wheel.type", "vesc_state");
  wheel_time_offset_ = d("wheel.time_offset", 0.0);
  erpm_gain_ = car.vesc.erpm_gain;
  erpm_offset_ = car.vesc.erpm_offset;
  s.use_wheel = flag("wheel.use", s.use_wheel);
  s.wheel_std = d("wheel.std", s.wheel_std);
  s.wheel_std_per_accel = d("wheel.std_per_accel", s.wheel_std_per_accel);
  s.wheel_max_accel = d("wheel.max_accel", s.wheel_max_accel);
  s.use_zupt = flag("wheel.zero_velocity_update", s.use_zupt);

  // ---- steering command -> servo model -> angle (only the tyre aid needs it)
  topics_.command = text("command.topic", "/vesc/ackermann_cmd");
  command_delay_ = d("command.apply_delay", 0.0);
  right_gain_ = d("steering.right_gain", 1.0);
  vd::applySteeringLimits(d("steering.max_left", 0.0), d("steering.max_right", 0.0), s.vehicle);

  s.q_accel = d("filter.q_accel", s.q_accel);
  s.q_rddot = d("filter.q_rddot", s.q_rddot);
  s.q_yaw_rate = d("filter.q_yaw_rate", s.q_yaw_rate);
  s.q_gyro_bias = d("filter.q_gyro_bias", s.q_gyro_bias);
  s.q_accel_bias = d("filter.q_accel_bias", s.q_accel_bias);
  s.q_position = d("filter.q_position", s.q_position);
  s.pose_gate = d("filter.pose_gate", s.pose_gate);
  s.reloc_count = static_cast<int>(node.declare_parameter("filter.reloc_count", s.reloc_count));
  s.reloc_time = d("filter.reloc_time", s.reloc_time);
  s.reloc_consistency = d("filter.reloc_consistency", s.reloc_consistency);
  s.reloc_consistency_yaw = d("filter.reloc_consistency_yaw", s.reloc_consistency_yaw);
  s.dropout_time = d("filter.dropout_time", s.dropout_time);
  s.history = d("filter.history", s.history);
  s.use_tyre_model = flag("filter.use_tyre_model", false);
  s.tyre_ay_std = d("filter.tyre_ay_std", s.tyre_ay_std);
  output_x_ = d("output.reference_x", -s.vehicle.lr);

  calibrating_ = flag("init.static_calibration", true);
  calibration_seconds_ = d("init.static_seconds", 2.0);
  limits_.max_accel_std = d("init.max_accel_std", limits_.max_accel_std);
  limits_.max_gyro_std = d("init.max_gyro_std", limits_.max_gyro_std);
  limits_.max_correction = d("init.max_tilt_correction", limits_.max_correction);
  limits_.min_samples = static_cast<int>(
    node.declare_parameter("init.min_samples", limits_.min_samples));

  if (!mount_from_tf_) {
    applyMount(
      vd::loadMounting(mounting, imu_frame_),
      pose_frame_ == "base_link" ? vd::Pose3{} : vd::loadMounting(mounting, pose_frame_));
  }
}

void Adapters::applyMount(
  const vehicle_dynamics::Pose3 & imu, const vehicle_dynamics::Pose3 & pose_point)
{
  Settings & s = settings_;
  if (std::fabs(pose_point.p[1]) > 0.005) {
    throw std::runtime_error(
            "pose.reference_frame " + pose_frame_ + " sits off the centre line: unsupported");
  }
  s.pose_offset = pose_point.p[0] - s.vehicle.lr;
  const auto rpy = imu.rpy();
  auto pick = [this](int i, double mounted) {
      return std::isnan(replaced_[i]) ? mounted : replaced_[i];
    };
  s.imu_x = pick(0, imu.p[0] - s.vehicle.lr);
  s.imu_y = pick(1, imu.p[1]);
  imu_z_ = pick(2, imu.p[2] - s.vehicle.h);
  const double roll = pick(3, rpy[0]), pitch = pick(4, rpy[1]), yaw = pick(5, rpy[2]);
  R_ = mountRotation(roll, pitch, yaw);
  mounted_ = true;
  RCLCPP_INFO(
    logger_, "IMU '%s' from the CoG: x %+.4f y %+.4f z %+.4f m, rpy %+.4f %+.4f %+.4f rad",
    imu_frame_.c_str(), s.imu_x, s.imu_y, imu_z_, roll, pitch, yaw);
}

void Adapters::onTransforms(const tf2_msgs::msg::TFMessage & m)
{
  if (!mount_from_tf_) {return;}
  transforms_.add(m);
  const auto imu = transforms_.pose(base_frame_, imu_frame_);
  std::optional<vehicle_dynamics::Pose3> pose_point{vehicle_dynamics::Pose3{}};
  if (pose_frame_ != "base_link") {pose_point = transforms_.pose(base_frame_, pose_frame_);}
  if (!imu || !pose_point) {return;}
  if (!mounted_) {
    applyMount(*imu, *pose_point);
    mounted_pose_ = *imu;
  } else if (imu->p != mounted_pose_.p || imu->R != mounted_pose_.R) {
    RCLCPP_WARN(
      logger_, "%s -> %s changed on %s: restart this node to use the new mount",
      base_frame_.c_str(), imu_frame_.c_str(), tf_topic_.c_str());
  }
}

void Adapters::finishCalibration()
{
  calibrating_ = false;
  calibration_ = calibrateStatic(still_accel_, still_gyro_, R_, limits_);
  if (calibration_.ok) {
    R_ = calibration_.R;
    gyro_bias0_ = (R_ * calibration_.gyro_bias).z();
    RCLCPP_INFO(
      logger_, "static calibration: roll %+.4f pitch %+.4f rad correction, gyro bias %+.4f rad/s, "
      "gravity %.3f m/s^2 (%d samples)", calibration_.roll_correction,
      calibration_.pitch_correction, gyro_bias0_, calibration_.gravity, calibration_.samples);
  } else {
    RCLCPP_WARN(
      logger_, "static calibration NOT applied: %s (%d samples, accel std %.3f, gyro std %.4f, "
      "|g| %.3f). Using the configured mount and no gyro bias.", calibration_.why,
      calibration_.samples, calibration_.accel_std, calibration_.gyro_std, calibration_.gravity);
  }
  still_accel_.clear();
  still_gyro_.clear();
}

void Adapters::onImu(const sensor_msgs::msg::Imu & m)
{
  const double t = seconds(m.header.stamp) + imu_time_offset_;
  const Eigen::Vector3d f = accel_scale_ * Eigen::Vector3d(
    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
  const Eigen::Vector3d w(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
  if (!f.allFinite() || !w.allFinite()) {return;}
  if (calibrating_) {
    const bool wheel_still = !have_wheel_ || std::fabs(last_wheel_) < settings_.zupt_wheel;
    if (!wheel_still) {
      RCLCPP_WARN(logger_, "the car moved during the static calibration window");
      finishCalibration();
    } else {
      if (calibration_start_ < 0.0) {calibration_start_ = t;}
      still_accel_.push_back(f);
      still_gyro_.push_back(w);
      if (t - calibration_start_ < calibration_seconds_) {return;}
      finishCalibration();
    }
  }
  if (!commands_.empty()) {
    const double dt = steer_time_ < 0.0 ? 0.0 : t - steer_time_;
    if (dt >= 0.0 && dt < 0.2) {
      const double target_time = t - actuator_.steer_delay;
      double target = commands_.front().second;
      for (const auto & c : commands_) {
        if (c.first > target_time) {break;}
        target = c.second;
      }
      steer_ = vehicle_dynamics::steeringStep(settings_.vehicle, actuator_, steer_, target, dt);
    }
    steer_time_ = t;
    Measurement z;
    z.kind = Kind::kSteer;
    z.t = t;
    z.value = steer_;
    sink_(z);
  }
  const Eigen::Vector3d fb = R_ * f, wb = R_ * w;
  Measurement z;
  z.kind = Kind::kImu;
  z.t = t;
  z.ax = fb.x();
  z.ay = fb.y();
  z.gyro = wb.z();
  sink_(z);
}

void Adapters::emitPose(const Pose & p)
{
  if (p.t - last_pose_t_ < pose_min_interval_ - 1e-4 && p.t >= last_pose_t_) {return;}
  last_pose_t_ = p.t;
  Measurement z;
  z.kind = Kind::kPose;
  z.t = p.t;
  z.x = p.x;
  z.y = p.y;
  z.yaw = p.yaw;
  z.pose_var = p.var;
  sink_(z);
}

void Adapters::onPose(const Pose & p)
{
  if (calibrating_ || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw)) {return;}
  if (topics_.stamp_filter.empty()) {
    emitPose(p);
    return;
  }
  // only poses whose stamp also appears on the filter topic (a real fix)
  for (auto it = filter_stamps_.begin(); it != filter_stamps_.end(); ++it) {
    if (std::fabs(*it - (p.t - pose_time_offset_)) <= stamp_tolerance_) {
      filter_stamps_.erase(it);
      emitPose(p);
      return;
    }
  }
  held_poses_.push_back(p);
  while (held_poses_.size() > 400) {held_poses_.pop_front(); ++filtered_out_;}
}

void Adapters::onStamp(double t)
{
  for (auto it = held_poses_.rbegin(); it != held_poses_.rend(); ++it) {
    if (std::fabs(t - (it->t - pose_time_offset_)) <= stamp_tolerance_) {
      emitPose(*it);
      held_poses_.erase(std::next(it).base());
      return;
    }
  }
  filter_stamps_.push_back(t);
  while (filter_stamps_.size() > 50) {filter_stamps_.pop_front();}
}

void Adapters::onWheel(double t, double speed)
{
  if (!std::isfinite(speed)) {return;}
  last_wheel_ = speed;
  have_wheel_ = true;
  if (calibrating_) {return;}
  Measurement z;
  z.kind = Kind::kWheel;
  z.t = t + wheel_time_offset_;
  z.value = speed;
  sink_(z);
}

void Adapters::onCommand(double t, double steer)
{
  if (!std::isfinite(steer)) {return;}
  commands_.emplace_back(t + command_delay_, steer);
  while (commands_.size() > 200) {commands_.pop_front();}
}

void Adapters::feed(
  const std::string & input, const rclcpp::SerializedMessage & raw, double received)
{
  auto stampOr = [received](const builtin_interfaces::msg::Time & t) {
      const double s = seconds(t);
      return s > 0.0 ? s : received;
    };
  if (input == "tf_static") {
    onTransforms(decode<tf2_msgs::msg::TFMessage>(raw));
    return;
  }
  if (!mounted_) {return;}
  if (input == "imu") {
    onImu(decode<sensor_msgs::msg::Imu>(raw));
  } else if (input == "pose") {
    Pose p;
    std::array<double, 36> cov{};
    geometry_msgs::msg::Pose pose;
    if (topics_.pose_type == "odometry") {
      const auto m = decode<nav_msgs::msg::Odometry>(raw);
      p.t = seconds(m.header.stamp);
      pose = m.pose.pose;
      std::copy(m.pose.covariance.begin(), m.pose.covariance.end(), cov.begin());
    } else if (topics_.pose_type == "pose_with_covariance") {
      const auto m = decode<geometry_msgs::msg::PoseWithCovarianceStamped>(raw);
      p.t = seconds(m.header.stamp);
      pose = m.pose.pose;
      std::copy(m.pose.covariance.begin(), m.pose.covariance.end(), cov.begin());
    } else {
      const auto m = decode<geometry_msgs::msg::PoseStamped>(raw);
      p.t = seconds(m.header.stamp);
      pose = m.pose;
    }
    p.t += pose_time_offset_;
    p.x = pose.position.x;
    p.y = pose.position.y;
    p.yaw = yawOf(pose.orientation);
    p.var = pose_std_.cwiseAbs2();
    // a message covariance is used only when it says something (kiss: all zero)
    if (use_msg_covariance_ && cov[0] > 0.0 && cov[7] > 0.0 && cov[35] > 0.0) {
      p.var = {cov[0], cov[7], cov[35]};
    }
    onPose(p);
  } else if (input == "stamp_filter") {
    onStamp(headerStamp(raw));
  } else if (input == "wheel") {
    if (topics_.wheel_type == "odometry") {
      const auto m = decode<nav_msgs::msg::Odometry>(raw);
      onWheel(stampOr(m.header.stamp), m.twist.twist.linear.x);
    } else {
      const auto m = decode<vesc_msgs::msg::VescStateStamped>(raw);
      onWheel(stampOr(m.header.stamp), (m.state.speed - erpm_offset_) / erpm_gain_);
    }
  } else if (input == "command") {
    const auto m = decode<ackermann_msgs::msg::AckermannDriveStamped>(raw);
    onCommand(
      stampOr(m.header.stamp),
      vehicle_dynamics::wheelFromCommand(m.drive.steering_angle, right_gain_));
  }
}

void Adapters::subscribe(rclcpp::Node & node)
{
  const auto qos = rclcpp::QoS(100).best_effort();
  auto add = [&](const std::string & input, const std::string & topic, const std::string & type) {
      if (topic.empty()) {return;}
      subscriptions_.push_back(
        node.create_generic_subscription(
          topic, type, qos,
          [this, input, &node](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            feed(input, *raw, node.get_clock()->now().seconds());
          }));
    };
  const std::string pose_type = topics_.pose_type == "odometry" ? "nav_msgs/msg/Odometry" :
    topics_.pose_type == "pose_with_covariance" ? "geometry_msgs/msg/PoseWithCovarianceStamped" :
    "geometry_msgs/msg/PoseStamped";
  if (mount_from_tf_) {
    subscriptions_.push_back(
      node.create_subscription<tf2_msgs::msg::TFMessage>(
        tf_topic_, rclcpp::QoS(100).reliable().transient_local(),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) {onTransforms(*m);}));
    waiting_timer_ = node.create_wall_timer(
      std::chrono::seconds(2), [this]() {
        if (mounted_) {
          waiting_timer_->cancel();
          return;
        }
        RCLCPP_WARN(
          logger_, "waiting for %s %s -> %s: no state until the sensor TF is published",
          tf_topic_.c_str(), base_frame_.c_str(), imu_frame_.c_str());
      });
  }
  add("imu", topics_.imu, "sensor_msgs/msg/Imu");
  add("pose", topics_.pose, pose_type);
  add("stamp_filter", topics_.stamp_filter, topics_.stamp_filter_type);
  add("wheel", topics_.wheel, topics_.wheel_type == "odometry" ?
    "nav_msgs/msg/Odometry" : "vesc_msgs/msg/VescStateStamped");
  add("command", topics_.command, "ackermann_msgs/msg/AckermannDriveStamped");
}

}  // namespace unicorn_se
