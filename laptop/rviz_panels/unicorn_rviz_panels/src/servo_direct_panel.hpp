// Direct servo control for bench / linkage work (car lifted).
//  - While ON, publishes /vesc/servo_override at 20 Hz; ackermann_to_vesc then holds the
//    servo at that value and keeps the motor stopped. Stops within 0.5 s if RViz dies.
//  - Mark straight / left end / right end, set servo_min / servo_max live on the VESC driver,
//    save them to vesc.yaml (via unicorn_manager).
#pragma once

#include <memory>

#include <QJsonObject>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSlider;
class QTimer;

namespace unicorn_rviz_panels
{

class ServoDirectPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit ServoDirectPanel(QWidget * parent = nullptr);
  ~ServoDirectPanel() override;
  void onInitialize() override;

private Q_SLOTS:
  void setEnabledOverride(bool on);
  void tick();
  void readParams();
  void applyLimits();
  void fillLimitsFromMarks();
  void saveLimits();

private:
  void setValue(double v);
  void refreshInfo();
  double now() const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr fb_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mgr_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mgr_pub_;
  std::shared_ptr<rclcpp::AsyncParametersClient> pc_driver_, pc_ack_;

  bool on_ = false;
  double value_ = 0.5;
  double servo_min_ = NAN, servo_max_ = NAN, gain_ = NAN, offset_ = NAN;
  double fb_ = NAN, t_fb_ = -1;
  double mark_straight_ = NAN, mark_left_ = NAN, mark_right_ = NAN;
  QJsonObject mgr_;
  double t_mgr_ = -1;
  bool save_pending_ = false;
  int esc_id_ = 0;

  QPushButton * btn_on_;
  QSlider * slider_;
  QDoubleSpinBox * sp_val_, * sp_min_, * sp_max_, * sp_margin_;
  QLabel * lbl_left_end_, * lbl_right_end_, * lbl_info_, * lbl_marks_, * lbl_status_, * lbl_yaml_;
  QTimer * timer_, * slow_;
};

}  // namespace unicorn_rviz_panels
