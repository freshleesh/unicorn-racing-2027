// Live tuning of steering_angle_to_servo_offset / _gain.
// Writes both VESC nodes that use the mapping so they stay consistent:
//   /vesc/ackermann_to_vesc_node  (command: servo = gain * delta + offset)
//   /vesc/vesc_to_odom_node       (odom yaw rate from the servo command)
// Changes are live only; copy the final values into unicorn_bringup/config/vesc.yaml.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <QJsonObject>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>

class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QTimer;

namespace unicorn_rviz_panels
{

class ServoTunePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit ServoTunePanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void readParams();
  void apply();
  void applySuggested();
  void applySuggestedGain();
  void nudge(double d);
  void poll();
  void saveYaml();

private:
  void makeClients();
  void setStatus(const QString & s, bool err = false);

  rclcpp::Node::SharedPtr node_;
  std::vector<std::shared_ptr<rclcpp::AsyncParametersClient>> clients_;
  std::vector<std::string> client_names_;
  int pending_ = 0;
  // car-side unicorn_manager: reads/writes vesc.yaml
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mgr_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mgr_pub_;
  QJsonObject mgr_status_;
  double t_mgr_ = -1;
  bool save_pending_ = false;
  QLabel * lbl_yaml_state_;

  QLineEdit * ed_nodes_;
  QDoubleSpinBox * sp_offset_, * sp_gain_;
  QLabel * lbl_cur_, * lbl_sugg_, * lbl_status_, * lbl_yaml_;
  QTimer * poll_;
};

}  // namespace unicorn_rviz_panels
