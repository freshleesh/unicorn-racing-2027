// Longitudinal identification panel (speed_to_erpm, accel/brake maps, a_max, v_switch, v_max,
// v_min, current->accel map, rolling resistance / drag, drive latency).
//
// Motor commands go through the car-side motor override in ackermann_to_vesc
// (/vesc/motor_override, effective only while fresh < 0.25 s, car-side speed cap -> brake).
// /drive is always published too (speed 0 when an override drives), so if the laptop link drops
// the car falls back to cmd_gate -> speed 0 within 0.25 s.
// All analysis uses car-side stamps: /vesc/sensors/core, IMU, /kiss_loc/*, /vesc/ackermann_cmd,
// /vesc/motor_override_applied.
#pragma once

#include <array>
#include <vector>

#include <QtCharts/QChartView>
#include <QtCharts/QLineSeries>
#include <QtCharts/QValueAxis>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <vesc_msgs/msg/vesc_state_stamped.hpp>

#include "fast_node.hpp"
#include "longi_analysis.hpp"

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;
class QSpinBox;
class QTabWidget;
class QTableWidget;
class QTimer;

namespace unicorn_rviz_panels
{

class LongiPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit LongiPanel(QWidget * parent = nullptr);
  ~LongiPanel() override;
  void onInitialize() override;
  // ROS setup; onInitialize() calls this with RViz's node. Public for the laptop sim harness.
  void initNode(rclcpp::Node::SharedPtr node);
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void startRun();
  void abortRun(const QString & why);
  void tick();
  void clearData();
  void subscribeImu();
  void applyErpm();

private:
  enum Test { SPEED = 0, ACCEL, BRAKE, REVERSE, CURMAP, COAST, LATENCY, NTEST };
  enum Phase { IDLE, STATIC, MAIN, STOPPING };

  struct RunData
  {
    longi::Series erpm, imot, ax, vloc, cmd_speed;   // car stamps
    longi::Series duty, volt;                         // VESC duty cycle, battery voltage
    std::vector<std::array<double, 3>> applied;      // t, mode, value
    std::vector<std::array<double, 3>> pos;          // t, x, y
  };
  struct Cmd { double drive_v = 0; int mode = 0; double value = 0; double v_limit = 3.0; bool done = false; };

  double now() const;
  RunData & run() {return runs_[test_].back();}
  Cmd stepTest(double el, double el_phase);
  void enter(int phase_main_substate);
  void publish(const Cmd & c);
  void analyze(Test t);
  void updateChart();
  void updateSummary();
  void saveCsv(Test t);
  double wheelSpeed(double erpm) const;
  double staticBias(const RunData & r) const;
  longi::Series axCorrected(const RunData & r, double smooth_s) const;
  // applied override state at time t (mode, value); mode 0 when none
  std::pair<int, double> appliedAt(const RunData & r, double t) const;
  double distanceSinceStart() const;

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<FastNode> fast_;   // full-rate recording subscriptions
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ov_pub_;
  rclcpp::Subscription<vesc_msgs::msg::VescStateStamped>::SharedPtr core_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr loc_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pos_sub_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr ack_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr applied_sub_;
  // apply speed_to_erpm to the car: live params + vesc.yaml via unicorn_manager
  std::shared_ptr<rclcpp::AsyncParametersClient> pc_ack_, pc_odom_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mgr_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mgr_sub_;
  bool save_pending_ = false;
  QStringList apply_log_;
  QPushButton * btn_erpm_apply_;
  QLabel * lbl_erpm_apply_;

  // live (laptop receive time for staleness)
  double t_core_ = -1, t_imu_ = -1, t_loc_ = -1, t_pos_ = -1;
  double v_loc_ = 0, v_wheel_ = 0, i_motor_ = 0, x_ = 0, y_ = 0;
  double x0_ = 0, y0_ = 0;
  double dist_wheel_ = 0, t_core_prev_ = -1;   // wheel-integrated distance of the current run

  // run state
  Test test_ = SPEED;
  Phase phase_ = IDLE;
  int sub_ = 0;               // test-specific sub-phase
  double t_run_ = 0, t_phase_ = 0, t_sub_ = 0;
  double hold_i_ = 0;         // latency test: measured holding current
  double reached_since_ = -1;
  bool recording_ = false;
  int stop_burst_ = 0;
  int esc_id_ = 0;
  QString stop_reason_;
  std::array<std::vector<RunData>, NTEST> runs_;

  // results
  struct Results
  {
    double erpm_gain = NAN, erpm_offset = NAN, erpm_r2 = NAN;
    std::vector<longi::MapBin> accel_map, brake_map;
    double a_max = NAN, v_switch = NAN, v_max = NAN, v_min = NAN;
    bool v_switch_reached = false, v_max_plateau = false, v_min_plateau = false;
    double cr0 = NAN, cr2 = NAN, coast_r2 = NAN;
    double lat_current = NAN, lat_imu = NAN;
    double k_drive = NAN, k_brake = NAN;   // m/s^2 per A
    QString curmap_text;
  } res_;

  // ui: common
  QComboBox * cb_imu_;
  QDoubleSpinBox * sp_mass_, * sp_dist_, * sp_stop_brake_, * sp_erpm_gain_, * sp_erpm_off_;
  QTabWidget * tabs_;
  QPushButton * btn_start_, * btn_stop_, * btn_clear_;
  QLabel * lbl_state_, * lbl_runs_;
  // per test settings
  QLineEdit * ed_speeds_;
  QDoubleSpinBox * sp_spd_settle_, * sp_spd_meas_;
  QDoubleSpinBox * sp_acc_i_, * sp_acc_cap_;
  QDoubleSpinBox * sp_brk_v_, * sp_brk_i_;
  QDoubleSpinBox * sp_rev_i_, * sp_rev_cap_, * sp_rev_t_;
  QLineEdit * ed_cur_drive_, * ed_cur_brake_;
  QDoubleSpinBox * sp_cur_step_, * sp_cur_cap_;
  QDoubleSpinBox * sp_coast_v0_, * sp_coast_vend_;
  QDoubleSpinBox * sp_lat_v_, * sp_lat_di_;
  QSpinBox * sp_lat_n_;
  std::array<QLabel *, NTEST> lbl_res_;
  QTableWidget * tbl_map_;      // accel/brake/current map view
  QTableWidget * tbl_sum_;
  QPlainTextEdit * yaml_;
  // chart
  QtCharts::QChartView * view_;
  QtCharts::QLineSeries * s_vloc_, * s_vwheel_, * s_ax_, * s_cur_;
  QtCharts::QValueAxis * ax_x_, * ax_y_;
  QTimer * timer_;
};

}  // namespace unicorn_rviz_panels
