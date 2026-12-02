#include <chrono>
#include <cmath>
#include <memory>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "adapters.hpp"
#include "unicorn_state_estimation/history.hpp"

namespace unicorn_se
{

constexpr const char * kDiagnosticsFields =
  "t, dead_reckoning, segment, pose_accepted, pose_rejected, relocalisations, late, too_old, "
  "max_replay_depth, step_us_mean, step_us_max, bg, bax, bay, vx_std, vy_std, filtered_poses";

class EstimatorNode : public rclcpp::Node
{
public:
  EstimatorNode()
  : rclcpp::Node("state_estimator")
  {
    adapters_ = std::make_unique<Adapters>(*this, [this](const Measurement & z) {onMeasurement(z);});
    estimator_ = std::make_unique<Estimator>(adapters_->settings());
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      declare_parameter("output.topic", std::string("/state_estimator/odom")), 20);
    diag_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      declare_parameter("output.diagnostics_topic", std::string("/state_estimator/diagnostics")), 10);
    map_frame_ = declare_parameter("output.frame_id", std::string("map"));
    child_frame_ = declare_parameter("output.child_frame_id", std::string("base_link"));
    adapters_->subscribe(*this);
    reset_sub_ = create_subscription<std_msgs::msg::Empty>(
      declare_parameter("reset_topic", std::string("/state_estimator/reset")), 5,
      [this](std_msgs::msg::Empty::ConstSharedPtr) {
        estimator_ = std::make_unique<Estimator>(adapters_->settings());
        calibrated_ = false;
        segment_ = 0;
        RCLCPP_INFO(get_logger(), "reset");
      });
    const auto & s = adapters_->settings();
    RCLCPP_INFO(
      get_logger(), "IMU %s (lever %.3f, %.3f m from the CoG), pose %s [%s]%s, wheel %s%s",
      adapters_->topics().imu.c_str(), s.imu_x, s.imu_y, adapters_->topics().pose.c_str(),
      adapters_->topics().pose_type.c_str(),
      adapters_->topics().stamp_filter.empty() ? "" :
      (" filtered by " + adapters_->topics().stamp_filter).c_str(),
      adapters_->topics().wheel.c_str(), s.use_tyre_model ? ", TYRE-MODEL AID ON" : "");
  }

private:
  void onMeasurement(const Measurement & z)
  {
    if (!calibrated_ && !adapters_->calibrating()) {
      calibrated_ = true;
      estimator_->setInitialBiases(adapters_->gyroBias(), 0.0, 0.0);
    }
    const auto before = std::chrono::steady_clock::now();
    estimator_->add(z);
    const double us = std::chrono::duration<double, std::micro>(
      std::chrono::steady_clock::now() - before).count();
    us_sum_ += us;
    us_max_ = std::max(us_max_, us);
    ++us_count_;
    if (z.kind == Kind::kImu && estimator_->initialised()) {publish();}
  }

  void publish()
  {
    const Snapshot & s = estimator_->latest();
    const double ox = adapters_->outputReferenceX();
    const double psi = s.x[kPsi];
    nav_msgs::msg::Odometry m;
    m.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(s.t * 1e9)));
    m.header.frame_id = map_frame_;
    m.child_frame_id = child_frame_;
    m.pose.pose.position.x = s.x[kPx] + ox * std::cos(psi);
    m.pose.pose.position.y = s.x[kPy] + ox * std::sin(psi);
    m.pose.pose.orientation.z = std::sin(psi / 2.0);
    m.pose.pose.orientation.w = std::cos(psi / 2.0);
    m.pose.covariance[0] = s.P(kPx, kPx);
    m.pose.covariance[1] = m.pose.covariance[6] = s.P(kPx, kPy);
    m.pose.covariance[7] = s.P(kPy, kPy);
    m.pose.covariance[35] = s.P(kPsi, kPsi);
    m.twist.twist.linear.x = s.x[kVx];
    m.twist.twist.linear.y = s.x[kVy] + s.x[kR] * ox;       // CoG -> output point
    m.twist.twist.angular.z = s.x[kR];
    m.twist.covariance[0] = s.P(kVx, kVx);
    m.twist.covariance[7] = s.P(kVy, kVy) + ox * ox * s.P(kR, kR) + 2.0 * ox * s.P(kVy, kR);
    m.twist.covariance[35] = s.P(kR, kR);
    odom_pub_->publish(m);

    if (++diag_divider_ % 20 == 0) {
      const HistoryStats h = estimator_->stats();
      std_msgs::msg::Float64MultiArray d;
      d.data = {s.t, estimator_->deadReckoning(s.t) ? 1.0 : 0.0, static_cast<double>(s.segment),
        static_cast<double>(h.pose_accepted), static_cast<double>(h.pose_rejected),
        static_cast<double>(h.relocalisations), static_cast<double>(h.late),
        static_cast<double>(h.too_old), static_cast<double>(h.max_depth),
        us_count_ ? us_sum_ / us_count_ : 0.0, us_max_, s.x[kBg], s.x[kBax], s.x[kBay],
        std::sqrt(s.P(kVx, kVx)), std::sqrt(s.P(kVy, kVy)),
        static_cast<double>(adapters_->poseDroppedByFilter())};
      diag_pub_->publish(d);
    }
    if (estimator_->deadReckoning(s.t)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "no accepted pose for %.1f s: dead reckoning",
        s.t - s.last_pose_accepted);
    }
    if (s.segment != segment_) {
      segment_ = s.segment;
      RCLCPP_WARN(get_logger(), "localisation jumped: relocalised");
    }
  }

  std::unique_ptr<Adapters> adapters_;
  std::unique_ptr<Estimator> estimator_;
  bool calibrated_{false};
  int segment_{0};
  uint64_t diag_divider_{0}, us_count_{0};
  double us_sum_{0.0}, us_max_{0.0};
  std::string map_frame_, child_frame_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
};

}  // namespace unicorn_se

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<unicorn_se::EstimatorNode>());
  rclcpp::shutdown();
  return 0;
}
