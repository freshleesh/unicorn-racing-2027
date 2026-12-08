#pragma once
#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "unicorn_state_estimation/mount.hpp"
#include "unicorn_state_estimation/tf_mount.hpp"
#include "unicorn_state_estimation/types.hpp"
#include "vehicle_dynamics/actuators.hpp"

namespace unicorn_se
{

struct Topics
{
  std::string imu, pose, pose_type, wheel, wheel_type, command, stamp_filter, stamp_filter_type;
};

class Adapters
{
public:
  using Sink = std::function<void (const Measurement &)>;

  Adapters(rclcpp::Node & node, Sink sink);

  const Settings & settings() const {return settings_;}
  const Topics & topics() const {return topics_;}
  double imuNoiseStd() const {return accel_noise_std_;}
  double outputReferenceX() const {return output_x_;}

  void feed(const std::string & input, const rclcpp::SerializedMessage & raw, double received);

  void subscribe(rclcpp::Node & node);

  /// False with mount.source tf until the transforms arrived; every input is dropped until then.
  bool mounted() const {return mounted_;}
  bool calibrating() const {return calibrating_;}
  const StaticCalibration & calibration() const {return calibration_;}
  double gyroBias() const {return gyro_bias0_;}
  const Eigen::Matrix3d & mountMatrix() const {return R_;}
  double erpmGain() const {return erpm_gain_;}
  const vehicle_dynamics::ActuatorParams & actuator() const {return actuator_;}
  uint64_t poseDroppedByFilter() const {return filtered_out_;}

private:
  struct Pose
  {
    double t, x, y, yaw;
    Eigen::Vector3d var;
  };
  void onTransforms(const tf2_msgs::msg::TFMessage & m);
  void applyMount(const vehicle_dynamics::Pose3 & imu, const vehicle_dynamics::Pose3 & pose_point);
  void onImu(const sensor_msgs::msg::Imu & m);
  void onPose(const Pose & p);
  void onStamp(double t);
  void onWheel(double t, double speed);
  void onCommand(double t, double steer);
  void emitPose(const Pose & p);
  void finishCalibration();

  rclcpp::Logger logger_;
  Sink sink_;
  Settings settings_;
  Topics topics_;

  bool mounted_{false}, mount_from_tf_{false};
  std::string base_frame_, imu_frame_, pose_frame_, tf_topic_;
  std::array<double, 6> replaced_{};            ///< imu.mount.{x,y,z,roll,pitch,yaw}, NaN: keep
  StaticTransforms transforms_;
  vehicle_dynamics::Pose3 mounted_pose_;
  rclcpp::TimerBase::SharedPtr waiting_timer_;

  double imu_time_offset_{0.0}, accel_scale_{1.0}, accel_noise_std_{0.1};
  Eigen::Matrix3d R_{Eigen::Matrix3d::Identity()};
  double imu_z_{0.0};
  double pose_time_offset_{0.0};
  Eigen::Vector3d pose_std_{0.03, 0.03, 0.01};
  bool use_msg_covariance_{true};
  double stamp_tolerance_{2.0e-6};
  double pose_min_interval_{0.0}, last_pose_t_{-1e18};
  std::deque<Pose> held_poses_;
  std::deque<double> filter_stamps_;
  uint64_t filtered_out_{0};
  double wheel_time_offset_{0.0}, erpm_gain_{3447.54}, erpm_offset_{0.0};
  double last_wheel_{0.0};
  bool have_wheel_{false};
  vehicle_dynamics::ActuatorParams actuator_;
  std::deque<std::pair<double, double>> commands_;
  double steer_{0.0}, steer_time_{-1.0};
  double command_delay_{0.0};
  double right_gain_{1.0};
  bool calibrating_{false};
  double calibration_seconds_{2.0}, calibration_start_{-1.0};
  std::vector<Eigen::Vector3d> still_accel_, still_gyro_;
  CalibrationLimits limits_;
  StaticCalibration calibration_;
  double gyro_bias0_{0.0};
  double output_x_{-0.17145};

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
};

}  // namespace unicorn_se
