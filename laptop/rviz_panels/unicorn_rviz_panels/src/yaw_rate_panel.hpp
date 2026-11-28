// Live yaw-rate panel for steering calibration.
//   measured : MicroStrain IMU gyro z, localization twist (KISS-ICP) angular z
//   expected : v * tan(delta_cmd) / L   (v = wheel speed /vesc/odom, delta_cmd = /vesc/ackermann_cmd)
// Steering bias = atan(w_meas * L / v) - delta_cmd, averaged while driving
// (|v| > min speed, optionally only near-straight commands).
#pragma once

#include <deque>

#include <QtCharts/QChartView>
#include <QtCharts/QLineSeries>
#include <QtCharts/QValueAxis>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/imu.hpp>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QTimer;

namespace unicorn_rviz_panels
{

class YawRatePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit YawRatePanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void refresh();
  void resetStats();

private:
  struct Sample { double t, v; };
  struct BiasSample { double t, imu, loc; };

  double now() const;
  void push(std::deque<Sample> & d, double v);
  void onTick();  // 50 Hz sampler: builds expected yaw rate + bias samples

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr loc_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_sub_;

  // latest values (+ receive time, for staleness)
  double w_imu_ = 0, w_loc_ = 0, v_ = 0, delta_cmd_ = 0, v_cmd_ = 0;
  double t_imu_ = -1, t_loc_ = -1, t_odom_ = -1, t_cmd_ = -1;

  std::deque<Sample> h_imu_, h_loc_, h_exp_;
  std::deque<BiasSample> bias_;
  // gain estimate: k = atan(w*L/v) / delta_cmd during steady turns
  struct GainSample { double t, dcmd, k; };
  std::deque<GainSample> gain_;
  double last_dcmd_ = 0.0, t_cmd_change_ = -1.0;
  int seen_reset_ = 0;

  QtCharts::QChartView * view_;
  QtCharts::QLineSeries * s_imu_, * s_loc_, * s_exp_;
  QtCharts::QValueAxis * ax_x_, * ax_y_;
  QLabel * lbl_now_, * lbl_bias_, * lbl_gain_, * lbl_hint_;
  QDoubleSpinBox * sp_hist_, * sp_avg_, * sp_vmin_, * sp_wb_, * sp_straight_;
  QDoubleSpinBox * sp_gmin_, * sp_settle_;
  QCheckBox * cb_straight_;
  QComboBox * cb_src_;
  QTimer * timer_;
  QTimer * tick_;
};

}  // namespace unicorn_rviz_panels
