// PhoneDrive panel (nuc2): iPhone driving and recording from RViz, no taps on the phone.
// Car side: phonedrive_link (unicorn_bringup) + esp_gate.lisp on the VESC; the iPhone runs PhoneDrive in
// "RViz 원격 모드" (auto-connects to the ESP32). This panel only starts/stops unicorn_manager profiles:
//   iphone_drive   iPhone model drives (VESC passes the ESP's commands, cmd_gate muted)
//   record_iphone  bag + iPhone recording together      iphone_record  iPhone only      record  bag only
//   ff_controller  roboracer stack (stopped by STOP ALL too)
// Status: /phonedrive/status (JSON, transient_local), /unicorn_manager/status (JSON).
#pragma once

#include <QJsonObject>
#include <QString>
#include <map>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QTimer;

namespace unicorn_rviz_panels
{

class PhoneDrivePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit PhoneDrivePanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void refresh();

private:
  void send(const QString & op, const QString & profile, const QJsonObject & args = {});
  QString profileState(const QString & name) const;
  static void led(QLabel * l, bool on, const QString & text, const char * on_color = "#2e7d32");

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr pd_sub_, mgr_sub_, ppc_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_, ppc_pub_;
  QJsonObject pd_, mgr_, ppc_;
  double t_pd_ = -1, t_mgr_ = -1, t_ppc_ = -1;
  bool ppc_loaded_ = false;                       // spin boxes filled from the phone once
  std::map<QString, QDoubleSpinBox *> ppc_box_;   // PPCParams name -> spin box
  QCheckBox * ppc_ccw_;
  QLabel * l_ppc_;
  void loadPPCFromPhone();
  void sendPPC();

  QLabel * l_link_, * l_lisp_, * l_esp_, * l_phone_, * l_mode_, * l_rec_, * l_msg_;
  QPushButton * b_drive_, * b_drive_stop_, * b_rec_both_, * b_rec_phone_, * b_rec_bag_, * b_rec_stop_, * b_stop_all_;
  QLineEdit * e_name_;
  QTimer * timer_;
};

}  // namespace unicorn_rviz_panels
