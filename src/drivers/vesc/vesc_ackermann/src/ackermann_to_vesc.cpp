// Copyright 2020 F1TENTH Foundation
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
//   * Neither the name of the {copyright_holder} nor the names of its
//     contributors may be used to endorse or promote products derived from
//     this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

// -*- mode:c++; fill-column: 100; -*-

#include "vesc_ackermann/ackermann_to_vesc.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <std_msgs/msg/float64.hpp>

namespace vesc_ackermann
{

using ackermann_msgs::msg::AckermannDriveStamped;
using std::placeholders::_1;
using std_msgs::msg::Float64;

AckermannToVesc::AckermannToVesc(const rclcpp::NodeOptions & options)
: Node("ackermann_to_vesc_node", options)
{
  // get conversion parameters
  speed_to_erpm_gain_ = declare_parameter<double>("speed_to_erpm_gain");
  speed_to_erpm_offset_ = declare_parameter<double>("speed_to_erpm_offset");
  steering_to_servo_gain_ =
    declare_parameter<double>("steering_angle_to_servo_gain");
  steering_to_servo_offset_ =
    declare_parameter<double>("steering_angle_to_servo_offset");

  // Conversion parameters are live-tunable (servo offset/gain tuning while driving).
  param_cb_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult res;
      res.successful = true;
      for (const auto & p : params) {
        const auto & n = p.get_name();
        if (n == "speed_to_erpm_gain") {speed_to_erpm_gain_ = p.as_double();}
        else if (n == "speed_to_erpm_offset") {speed_to_erpm_offset_ = p.as_double();}
        else if (n == "steering_angle_to_servo_gain") {steering_to_servo_gain_ = p.as_double();}
        else if (n == "steering_angle_to_servo_offset") {steering_to_servo_offset_ = p.as_double();}
        else {continue;}
        RCLCPP_INFO(get_logger(), "%s = %.5f", n.c_str(), p.as_double());
      }
      return res;
    });

  // create publishers to vesc electric-RPM (speed) and servo commands
  erpm_pub_ = create_publisher<Float64>("commands/motor/speed", 10);
  servo_pub_ = create_publisher<Float64>("commands/servo/position", 10);

  // servo override: only effective while messages keep arriving (< 0.5 s old)
  servo_override_sub_ = create_subscription<Float64>(
    "servo_override", 10, [this](const Float64::SharedPtr m) {
      if (std::isfinite(m->data)) {
        servo_override_ = m->data;
        servo_override_stamp_ = steady_clock_.now();
      }
    });

  // motor override (current / brake / duty), see motor_override.py header
  current_pub_ = create_publisher<Float64>("commands/motor/current", 10);
  brake_pub_ = create_publisher<Float64>("commands/motor/brake", 10);
  duty_pub_ = create_publisher<Float64>("commands/motor/duty_cycle", 10);
  motor_override_applied_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>("motor_override_applied", 10);
  motor_state_sub_ = create_subscription<vesc_msgs::msg::VescStateStamped>(
    "sensors/core", 10, [this](const vesc_msgs::msg::VescStateStamped::SharedPtr m) {
      if (std::fabs(speed_to_erpm_gain_) > 1e-9) {
        wheel_speed_ = (m->state.speed - speed_to_erpm_offset_) / speed_to_erpm_gain_;
      }
    });
  motor_override_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
    "motor_override", 10, [this](const std_msgs::msg::Float64MultiArray::SharedPtr m) {
      if (m->data.size() < 4) {return;}
      for (double x : m->data) {if (!std::isfinite(x)) {return;}}
      motor_override_ = m->data;
      motor_override_stamp_ = motor_override_clock_.now();
      applyMotorOverride();  // apply right away (latency), and again on every ackermann_cmd
    });

  // subscribe to ackermann topic
  ackermann_sub_ = create_subscription<AckermannDriveStamped>(
    "ackermann_cmd", 10, std::bind(&AckermannToVesc::ackermannCmdCallback, this, _1));
}

void AckermannToVesc::ackermannCmdCallback(const AckermannDriveStamped::SharedPtr cmd)
{
  // calc vesc electric RPM (speed)
  Float64 erpm_msg;
  erpm_msg.data = speed_to_erpm_gain_ * cmd->drive.speed + speed_to_erpm_offset_;

  // calc steering angle (servo)
  Float64 servo_msg;
  servo_msg.data = steering_to_servo_gain_ * cmd->drive.steering_angle + steering_to_servo_offset_;

  // servo override (bench / linkage work): hold the servo, keep the motor stopped
  if ((steady_clock_.now() - servo_override_stamp_).seconds() < 0.5) {
    servo_msg.data = servo_override_;
    erpm_msg.data = speed_to_erpm_offset_;
    RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 2000,
      "servo override active: servo %.4f, motor stopped", servo_override_);
  }

  // motor override replaces the speed command while fresh
  if (applyMotorOverride()) {
    if (rclcpp::ok()) {servo_pub_->publish(servo_msg);}
    return;
  }

  // publish
  if (rclcpp::ok()) {
    erpm_pub_->publish(erpm_msg);
    servo_pub_->publish(servo_msg);
  }
}

bool AckermannToVesc::applyMotorOverride()
{
  if (motor_override_.size() < 4 ||
    (motor_override_clock_.now() - motor_override_stamp_).seconds() >= 0.25)
  {
    return false;
  }
  int mode = static_cast<int>(motor_override_[0]);
  double value = motor_override_[1];
  const double v_limit = motor_override_[2] > 0.0 ? motor_override_[2] : 2.0;
  const double brake = std::fabs(motor_override_[3]);
  // car-side speed cap (driving modes only)
  if ((mode == 1 || mode == 3) &&
    ((value > 0.0 && wheel_speed_ >= v_limit) || (value < 0.0 && wheel_speed_ <= -v_limit)))
  {
    mode = 2;
    value = brake;
  }
  Float64 out;
  out.data = value;
  if (mode == 1) {current_pub_->publish(out);}
  else if (mode == 2) {out.data = std::fabs(value); brake_pub_->publish(out);}
  else if (mode == 3) {out.data = std::max(-1.0, std::min(1.0, value)); duty_pub_->publish(out);}
  else {return false;}
  geometry_msgs::msg::Vector3Stamped ap;
  ap.header.stamp = now();
  ap.vector.x = mode;
  ap.vector.y = out.data;
  ap.vector.z = wheel_speed_;
  motor_override_applied_pub_->publish(ap);
  RCLCPP_WARN_THROTTLE(get_logger(), motor_override_clock_, 2000,
    "motor override active: mode %d value %.3f (v %.2f, cap %.2f)", mode, out.data, wheel_speed_, v_limit);
  return true;
}

}  // namespace vesc_ackermann

#include "rclcpp_components/register_node_macro.hpp"  // NOLINT

RCLCPP_COMPONENTS_REGISTER_NODE(vesc_ackermann::AckermannToVesc)
