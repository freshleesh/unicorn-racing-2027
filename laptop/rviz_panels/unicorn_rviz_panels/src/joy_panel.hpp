// Joy panel: a keyboard "joystick" with AUTO / MANUAL / STOP, like an RC transmitter's mode switch.
//
// The mode lives in cmd_gate on the car (/cmd_gate/mode, latched String), so a WiFi drop can never hand control to
// the wrong source:
//   AUTO    cmd_gate passes /drive (ff controller, DriveCmd panel) - the default
//   MANUAL  cmd_gate passes only /drive_manual = this panel's arrow keys; the controller's /drive is ignored
//   STOP    cmd_gate sends speed 0 / steering 0 whatever comes in          (button, Space in the pad, Esc anywhere)
// Keys (click the pad first, it turns blue when it has the keyboard): Up = forward, Down = brake / reverse,
// Left / Right = steer. Releasing a key brings speed / steering back to 0 (ramped). Losing focus releases all keys.
// /drive_manual is sent at 50 Hz while MANUAL is selected; cmd_gate stops the car 0.25 s after it goes quiet.
// The status line shows the mode cmd_gate actually reports (/cmd_gate/state), not just the button pressed.
#pragma once

#include <set>

#include <QFrame>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>

class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QTimer;

namespace unicorn_rviz_panels
{

class DrivePad : public QFrame
{
  Q_OBJECT

public:
  explicit DrivePad(QWidget * parent = nullptr);
  std::set<int> keys;      // arrow keys held

Q_SIGNALS:
  void stopPressed();

protected:
  void keyPressEvent(QKeyEvent * e) override;
  void keyReleaseEvent(QKeyEvent * e) override;
  void focusInEvent(QFocusEvent * e) override;
  void focusOutEvent(QFocusEvent * e) override;
  void mousePressEvent(QMouseEvent * e) override;

private:
  void style();
};

class JoyPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit JoyPanel(QWidget * parent = nullptr);
  ~JoyPanel() override;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void tick();
  void setMode(const QString & m);

private:
  void showState();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr pub_drive_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_mode_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_state_;

  QString mode_ = "auto";          // last mode this panel requested
  bool user_set_ = false;          // until a button is pressed, follow the mode the car reports
  QString car_state_;              // last /cmd_gate/state JSON (written from the ROS thread)
  double t_state_ = -1.0;
  double v_ = 0.0, delta_ = 0.0;   // manual command being sent
  double t_last_ = -1.0;
  int esc_id_ = 0;

  DrivePad * pad_;
  QPushButton * btn_auto_, * btn_manual_, * btn_stop_;
  QDoubleSpinBox * sp_vmax_, * sp_vrev_, * sp_acc_, * sp_steer_, * sp_srate_;
  QLabel * lbl_car_, * lbl_cmd_;
  QTimer * timer_;
};

}  // namespace unicorn_rviz_panels
