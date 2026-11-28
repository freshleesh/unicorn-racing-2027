// Steering rate test: drive at constant speed, apply steering steps, and measure the
// response of the actual wheel angle delta_act = atan(w * L / v) from the IMU yaw rate.
// Per step: delay (dead time), 10-90 % rise time, average and peak steering rate.
// Timing uses car-side stamps only (/vesc/ackermann_cmd header and IMU header).
#pragma once

#include <vector>

#include <QtCharts/QChartView>
#include <QtCharts/QLineSeries>
#include <QtCharts/QValueAxis>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "fast_node.hpp"
#include "steer_rate_analysis.hpp"

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTableWidget;
class QTimer;

namespace unicorn_rviz_panels
{

class SteerRatePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit SteerRatePanel(QWidget * parent = nullptr);
  ~SteerRatePanel() override;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void startTest();
  void stopTest(const QString & why = "정지");
  void tick();
  void subscribeImu();

private:
  double now() const;
  void publishDrive(double v, double delta);
  void analyze();

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<FastNode> fast_;   // full-rate recording subscriptions
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  double v_meas_ = 0, t_odom_ = -1, t_imu_ = -1;  // laptop receive times (staleness only)

  // test
  bool running_ = false, recording_ = false;
  std::vector<double> plan_;
  double t_start_ = 0;      // laptop clock
  int stop_burst_ = 0;
  int esc_id_ = 0;
  std::vector<Sample> cmd_, act_;  // car clock
  std::vector<StepResult> results_;

  // ui
  QDoubleSpinBox * sp_v_, * sp_amp_, * sp_hold_, * sp_wb_;
  QSpinBox * sp_n_;
  QComboBox * cb_pattern_, * cb_imu_;
  QPushButton * btn_start_, * btn_stop_;
  QLabel * lbl_state_, * lbl_summary_;
  QTableWidget * table_;
  QtCharts::QChartView * view_;
  QtCharts::QLineSeries * s_cmd_, * s_act_;
  QtCharts::QValueAxis * ax_x_, * ax_y_;
  QTimer * timer_;
};

}  // namespace unicorn_rviz_panels
