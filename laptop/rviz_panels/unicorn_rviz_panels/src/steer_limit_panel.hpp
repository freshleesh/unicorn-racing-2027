// Steering limit test panel.
//  1) Shows the command limits per side: cmd_gate max_steering_left/right and the VESC
//     servo clamp (servo_min/max through gain/offset).
//  2) Sweep test: drives circles at speed v with a list of steering commands per side and
//     measures the actual wheel angle from the IMU yaw rate: delta_act = atan(w * L / v).
//     Result: actual vs commanded per side -> asymmetry, mechanical saturation, min radius.
//  3) Sets cmd_gate left/right limits live and saves them to cmd_gate.yaml (via unicorn_manager).
#pragma once

#include <memory>
#include <vector>

#include <QJsonObject>
#include <QtCharts/QChartView>
#include <QtCharts/QLineSeries>
#include <QtCharts/QScatterSeries>
#include <QtCharts/QValueAxis>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QTableWidget;
class QTimer;

namespace unicorn_rviz_panels
{

class SteerLimitPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit SteerLimitPanel(QWidget * parent = nullptr);
  ~SteerLimitPanel() override;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void readParams();
  void startTest();
  void stopTest(const QString & why = "정지");
  void tick();
  void applyGate();
  void fillFromResults();
  void saveGate();

private:
  struct Result
  {
    double cmd;    // requested steering [rad], + = left
    double sent;   // after cmd_gate and servo clamps [rad]
    double servo;  // servo position command [0..1]
    double act;    // measured wheel angle [rad]
    double v;      // measured speed [m/s]
    bool valid;
  };

  double now() const;
  double clampChain(double cmd, double * servo) const;  // -> wheel angle commanded after clamps
  void updateLimits();
  void addResult(const Result & r);
  void updateSummary();
  void publishDrive(double v, double delta);
  void setParams(const std::string & node, const std::vector<rclcpp::Parameter> & ps, const QString & what);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mgr_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mgr_pub_;
  std::shared_ptr<rclcpp::AsyncParametersClient> pc_driver_, pc_ack_, pc_gate_;

  // live values
  double servo_min_ = NAN, servo_max_ = NAN, gain_ = NAN, offset_ = NAN;
  double gate_l_ = NAN, gate_r_ = NAN;
  double w_ = 0, v_ = 0, t_imu_ = -1, t_odom_ = -1;
  QJsonObject mgr_;
  double t_mgr_ = -1;
  bool save_pending_ = false;

  // test state
  bool running_ = false;
  std::vector<double> plan_;
  size_t step_ = 0;
  double t_step_ = 0;
  double sum_w_ = 0, sum_v_ = 0;
  int n_ = 0;
  int stop_burst_ = 0;
  int esc_id_ = 0;
  std::vector<Result> results_;

  // ui
  QLabel * lbl_limits_, * lbl_state_, * lbl_summary_, * lbl_status_, * lbl_yaml_;
  QDoubleSpinBox * sp_v_, * sp_settle_, * sp_meas_, * sp_wb_, * sp_gl_, * sp_gr_;
  QLineEdit * ed_steps_;
  QComboBox * cb_side_;
  QPushButton * btn_start_, * btn_stop_;
  QTableWidget * table_;
  QtCharts::QChartView * view_;
  QtCharts::QScatterSeries * s_left_, * s_right_;
  QtCharts::QLineSeries * s_ideal_, * s_gate_l_, * s_gate_r_;
  QtCharts::QValueAxis * ax_x_, * ax_y_;
  QTimer * timer_, * slow_;
};

}  // namespace unicorn_rviz_panels
