// Timed drive command panel: publishes AckermannDriveStamped on /drive at 50 Hz
// for a set duration, then stops. Inputs: speed v [m/s], yaw rate w [rad/s], time [s].
// Steering = atan(w * L / v) (bicycle model). cmd_gate on the car still clamps
// speed/steering and stops the car if /drive goes quiet for 0.25 s.
#pragma once

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QTimer;

namespace unicorn_rviz_panels
{

class DriveCmdPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit DriveCmdPanel(QWidget * parent = nullptr);
  ~DriveCmdPanel() override;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void start();
  void stop();
  void tick();
  void updatePreview();

private:
  double steering(double v, double w) const;
  double now() const;
  void publish(double v, double delta);
  void makePublisher();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr pub_;

  bool running_ = false;
  double t_start_ = 0, run_v_ = 0, run_delta_ = 0, run_T_ = 0;
  int stop_burst_ = 0;  // keep sending zeros for a moment after stop
  int esc_id_ = 0;      // EscStop registration

  QLineEdit * ed_topic_;
  QDoubleSpinBox * sp_v_, * sp_w_, * sp_T_, * sp_wb_, * sp_vmax_;
  QPushButton * btn_start_, * btn_stop_;
  QLabel * lbl_preview_, * lbl_state_;
  QTimer * timer_;
};

}  // namespace unicorn_rviz_panels
