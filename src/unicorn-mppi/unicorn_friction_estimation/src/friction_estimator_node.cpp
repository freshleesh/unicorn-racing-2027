
#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <utility>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "unicorn_friction_estimation/grip_estimator.hpp"
#include "unicorn_state_estimation/tf_mount.hpp"
#include "vehicle_dynamics/actuators.hpp"
#include "vehicle_dynamics/files.hpp"

namespace vd = vehicle_dynamics;
using unicorn_friction_estimation::GripEstimator;

class DynamicsEstimatorNode : public rclcpp::Node
{
public:
  DynamicsEstimatorNode()
  : rclcpp::Node("friction_estimator")
  {
    const auto name = declare_parameter("vehicle", std::string("CAR"));
    const vd::Vehicle car = vd::loadVehicle(name, declare_parameter("surface", std::string("default")));
    vehicle_ = car.v;
    right_gain_ = declare_parameter("steering.right_gain", 1.0);
    vd::applySteeringLimits(
      declare_parameter("steering.max_left", 0.0), declare_parameter("steering.max_right", 0.0),
      vehicle_);
    actuator_ = car.a;
    const auto imu_frame = declare_parameter("imu_frame", std::string("imu_link"));
    const auto source = declare_parameter("mount.source", std::string("file"));
    const auto base_frame = declare_parameter("mount.base_frame", std::string("base_link"));
    const auto tf_topic = declare_parameter("mount.tf_topic", std::string("/tf_static"));
    if (source == "file") {
      mount_ = vd::loadMounting(vd::teamConfigDir() + "/sensors_tf.yaml", imu_frame);
      mounted_ = true;
    } else if (source == "tf") {
      tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
        tf_topic, rclcpp::QoS(100).reliable().transient_local(),
        [this, base_frame, imu_frame](tf2_msgs::msg::TFMessage::ConstSharedPtr m) {
          if (mounted_) {return;}
          transforms_.add(*m);
          const auto pose = transforms_.pose(base_frame, imu_frame);
          if (pose) {
            mount_ = *pose;
            mounted_ = true;
            RCLCPP_INFO(get_logger(), "IMU mount from /tf_static");
          }
        });
    } else {
      throw std::runtime_error("mount.source: " + source + " (file | tf)");
    }
    // a drive_gate state topic: learn only while it passes the commands the echo shows
    const auto gate_topic = declare_parameter("gate_state_topic", std::string());
    if (!gate_topic.empty()) {
      driving_ = false;
      gate_sub_ = create_subscription<std_msgs::msg::String>(
        gate_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
          driving_ = m->data.rfind("Autonomous", 0) == 0;
        });
    }
    imu_sign_ = declare_parameter("imu_gyro_sign", 1.0);
    filter_tau_ = declare_parameter("filter_tau", 0.05);
    grip_rate_ = declare_parameter("grip_rate_limit", 0.2);
    cornering_rate_ = declare_parameter("cornering_rate_limit", 0.2);
    command_delay_ = declare_parameter("apply_delay", 0.0);
    GripEstimator::Config config;
    config.forget = declare_parameter("forget", config.forget);
    config.min_ay = declare_parameter("min_ay", config.min_ay);
    config.temper = declare_parameter("temper", config.temper);
    config.sigma_ay = declare_parameter("sigma_ay", config.sigma_ay);
    config.sigma_yaw_accel = declare_parameter("sigma_yaw_accel", config.sigma_yaw_accel);
    config_ = config;
    tire_ = car.t;
    RCLCPP_INFO(get_logger(), "vehicle '%s' (%s), IMU frame %s", name.c_str(), car.dir.c_str(),
      imu_frame.c_str());
    estimator_ = std::make_unique<GripEstimator>(vehicle_, tire_, config_);

    out_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("/friction_estimator/scales", 10);
    raw_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
      "/friction_estimator/raw", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter("odom_topic", std::string("/state_estimator/odom")), 20,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {onOdom(*m);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      declare_parameter("imu_topic", std::string("/microstrain/imu/data")), 50,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {onImu(*m);});
    echo_sub_ = create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
      declare_parameter("command_echo_topic", std::string("/vesc/ackermann_cmd")), 20,
      [this](ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr m) {
        commands_.emplace_back(
          now().seconds() + command_delay_,
          vd::wheelFromCommand(m->drive.steering_angle, right_gain_));
        while (commands_.size() > 200) {commands_.pop_front();}
      });
    reset_sub_ = create_subscription<std_msgs::msg::Empty>(
      declare_parameter("reset_topic", std::string("/friction_estimator/reset")), 5,
      [this](std_msgs::msg::Empty::ConstSharedPtr) {
        estimator_ = std::make_unique<GripEstimator>(vehicle_, tire_, config_);
        grip_out_ = cornering_out_ = 1.0;
      });
    wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter("wheel_odom_topic", std::string("/vesc/odom")), 20,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {onWheel(*m);});
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(0.1), [this]() {publish();});
  }

private:
  static double seconds(const builtin_interfaces::msg::Time & t) {return t.sec + 1e-9 * t.nanosec;}

  double steerCommandAt(double t) const
  {
    double out = commands_.empty() ? 0.0 : commands_.front().second;
    for (const auto & c : commands_) {
      if (c.first > t) {break;}
      out = c.second;
    }
    return out;
  }

  /// The same first-order filter on every signal keeps their relative phase.
  void low_pass(double & state, double value, double dt) const
  {
    state += (value - state) * dt / (filter_tau_ + dt);
  }

  void onImu(const sensor_msgs::msg::Imu & m)
  {
    if (!mounted_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "waiting for the IMU mount on /tf_static");
      return;
    }
    const double t = seconds(m.header.stamp);
    const double dt = t - imu_time_;
    imu_time_ = t;
    const auto & R = mount_.R;
    const auto & f = m.linear_acceleration;
    const auto & w = m.angular_velocity;
    const double ax = R[0][0] * f.x + R[0][1] * f.y + R[0][2] * f.z;
    const double ay = R[1][0] * f.x + R[1][1] * f.y + R[1][2] * f.z;
    const double r = imu_sign_ * (R[2][0] * w.x + R[2][1] * w.y + R[2][2] * w.z);
    if (dt <= 0.0 || dt > 0.2) {
      f_ax_ = ax; f_ay_ = ay; f_r_ = r; f_rdot_ = 0.0;
      have_imu_ = true;
      return;
    }
    const double before = f_r_;
    low_pass(f_ax_, ax, dt);
    low_pass(f_ay_, ay, dt);
    low_pass(f_r_, r, dt);
    f_rdot_ = (f_r_ - before) / dt;
    const double target = steerCommandAt(t - actuator_.steer_delay);
    steer_ = vd::steeringStep(vehicle_, actuator_, steer_, target, dt);
    low_pass(f_steer_, steer_, dt);
  }

  void onWheel(const nav_msgs::msg::Odometry & m)
  {
    const double t = seconds(m.header.stamp);
    const double dt = t - wheel_time_;
    wheel_time_ = t;
    if (dt <= 0.0 || dt > 0.2) {f_wheel_ = m.twist.twist.linear.x; return;}
    low_pass(f_wheel_, m.twist.twist.linear.x, dt);
  }

  void onOdom(const nav_msgs::msg::Odometry & m)
  {
    if (!have_imu_) {return;}
    const double t = seconds(m.header.stamp);
    const double dt = t - odom_time_;
    odom_time_ = t;
    const auto & twist = m.twist.twist;
    if (dt <= 0.0 || dt > 0.2) {
      f_vx_ = twist.linear.x; f_vy_ = twist.linear.y;
      return;
    }
    low_pass(f_vx_, twist.linear.x, dt);
    low_pass(f_vy_, twist.linear.y, dt);
    if (std::fabs(t - imu_time_) > 0.05 || t - last_sample_ < 0.019) {return;}
    last_sample_ = t;
    unicorn_friction_estimation::Sample s;
    s.vx = f_vx_;
    s.vy = f_vy_ + vehicle_.lr * f_r_;             // base_link -> CoG
    s.yaw_rate = f_r_;
    s.steer = f_steer_;
    s.ax = f_ax_ - vehicle_.lr * f_r_ * f_r_;
    s.ay = f_ay_ + vehicle_.lr * f_rdot_;
    s.yaw_accel = f_rdot_;
    if (wheel_time_ >= 0.0 && std::fabs(t - wheel_time_) < 0.1) {
      s.wheel_speed = f_wheel_;
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "no fresh wheel speed: lateral forces only, the grip estimate is biased");
    }
    if (driving_) {estimator_->update(s);}
  }

  void publish()
  {
    const auto e = estimator_->estimate();
    const double t = now().seconds();
    const double dt = published_at_ > 0.0 ? std::clamp(t - published_at_, 0.0, 0.5) : 0.0;
    published_at_ = t;
    // never plan with MORE grip than nominal: the speed profile assumes nominal
    const double grip = std::clamp(e.grip, 0.5, 1.05);
    grip_out_ += std::clamp(grip - grip_out_, -grip_rate_ * dt, grip_rate_ * dt);
    cornering_out_ += std::clamp(
      e.cornering - cornering_out_, -cornering_rate_ * dt, cornering_rate_ * dt);
    std_msgs::msg::Float32MultiArray out;
    out.data = {static_cast<float>(grip_out_), static_cast<float>(cornering_out_)};
    out_pub_->publish(out);
    std_msgs::msg::Float32MultiArray raw;
    raw.data = {static_cast<float>(e.grip), static_cast<float>(e.cornering),
      static_cast<float>(e.grip_std), static_cast<float>(e.cornering_std),
      static_cast<float>(e.samples), static_cast<float>(t)};
    raw_pub_->publish(raw);
  }

  vd::VehicleParams vehicle_;
  vd::ActuatorParams actuator_;
  vd::TireParams tire_;
  GripEstimator::Config config_;
  std::unique_ptr<GripEstimator> estimator_;
  vd::Pose3 mount_;
  unicorn_se::StaticTransforms transforms_;
  bool mounted_{false}, driving_{true};
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gate_sub_;
  double imu_sign_, filter_tau_, grip_rate_, cornering_rate_, command_delay_;
  double right_gain_{1.0};
  double imu_time_{-1.0}, odom_time_{-1.0}, last_sample_{-1.0}, published_at_{-1.0};
  bool have_imu_{false};
  double f_ax_{0}, f_ay_{0}, f_r_{0}, f_rdot_{0}, f_vx_{0}, f_vy_{0}, f_steer_{0}, steer_{0};
  double grip_out_{1.0}, cornering_out_{1.0};
  double wheel_time_{-1.0}, f_wheel_{0.0};
  std::deque<std::pair<double, double>> commands_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr out_pub_, raw_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, wheel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr echo_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynamicsEstimatorNode>());
  rclcpp::shutdown();
  return 0;
}
