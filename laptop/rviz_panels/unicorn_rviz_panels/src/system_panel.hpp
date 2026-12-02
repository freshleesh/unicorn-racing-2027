// System panel: start/stop car launch profiles, watch sensor rates and logs, pick maps.
// Talks only to the car-side unicorn_manager node (unicorn_bringup):
//   /unicorn_manager/status  std_msgs/String JSON (1 Hz, transient_local)
//   /unicorn_manager/cmd     std_msgs/String JSON {"op","profile","args"}
#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <QJsonArray>
#include <QJsonObject>
#include <QString>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/string.hpp>

class QCheckBox;
class QComboBox;
class QGridLayout;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QProcess;
class QPushButton;
class QSlider;
class QTimer;
class QWidget;

namespace unicorn_rviz_panels
{

class SystemPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit SystemPanel(QWidget * parent = nullptr);
  ~SystemPanel() override;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void refresh();

private:
  struct ArgWidget
  {
    QString name, type, need;
    QComboBox * combo = nullptr;  // type map
    QLineEdit * edit = nullptr;   // type name / other
    QCheckBox * check = nullptr;  // type bool
  };
  struct Row
  {
    QLabel * led, * label, * state;
    QPushButton * start, * stop, * kill;
    std::vector<ArgWidget> args;
  };

  void send(const QString & op, const QString & profile, const QJsonObject & args = {});
  void buildRows(const QJsonArray & profiles);
  void updateRows(const QJsonArray & profiles);
  void updateTopics(const QJsonArray & topics);
  void updateMapCombos();
  void browseMap(const QString & profile, size_t arg_index);
  void browseDir(const QString & profile, size_t arg_index);
  QStringList mapsFor(const QString & need) const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;

  QJsonObject status_;
  double t_status_ = -1;
  QString sig_;  // profile names, to rebuild rows on change
  std::map<QString, Row> rows_;
  std::map<QString, QString> last_map_;  // remembered selection per profile

  void updateSystem(const QJsonObject & sys);
  QLabel * lbl_conn_, * lbl_msg_, * lbl_bat_, * lbl_sys_;
  QWidget * prof_box_;
  QWidget * sys_box_;
  QGridLayout * prof_grid_;
  QGridLayout * topic_grid_;
  std::map<QString, std::pair<QLabel *, QLabel *>> topic_rows_;
  // laptop gamepad: joy_node run by this panel (nuc2: pad on the laptop, /joy -> car cmd_gate mux).
  // Shown only when the RViz config sets laptop_joy: true.
  void joyStart();
  void joyStop();
  void joyRefresh();
  QList<qint64> joyPids() const;  // every joy_node of this user (ours + strays)
  bool joy_enabled_ = false;
  bool joy_auto_ = true;
  bool joy_auto_done_ = false;
  QProcess * joy_proc_ = nullptr;
  QWidget * joy_box_ = nullptr;
  QLabel * joy_led_ = nullptr, * joy_state_ = nullptr;
  QPushButton * joy_start_ = nullptr, * joy_stop_ = nullptr;
  QCheckBox * joy_auto_cb_ = nullptr;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  std::vector<double> joy_stamps_;  // receive times, last 2 s
  double joy_last_ = -1;
  double joy_pid_check_ = -1;
  QList<qint64> joy_pids_cache_;
  QComboBox * cb_log_;
  QPlainTextEdit * log_;
  QTimer * timer_;
  // live /locest parameters as sliders under the Localization rows (2026-12-02): submap length, scan range
  struct LiveSlider
  {
    QSlider * slider = nullptr;
    QLabel * value = nullptr, * state = nullptr;
    std::string node, param;   // e.g. /locest est.two_sub_T, /obstacles margin
    bool integer = false;      // integer parameter (sent and read as int)
    double step = 0.5;
    QString unit;
    bool synced = false;
    double poll = -1;
    std::shared_ptr<std::atomic<double>> read;   // value read from /locest (set in the ROS callback, applied in refresh)
    std::shared_ptr<std::atomic<int>> result;    // 1 ok, -1 failed (set in the ROS callback)
  };
  void addLive(int & row, const QString & label, const std::string & node, const std::string & param, double step,
    int lo, int hi, double init, const QString & unit, const QString & tip, bool integer = false);
  std::shared_ptr<rclcpp::AsyncParametersClient> paramClient(const std::string & node);
  std::map<std::string, std::shared_ptr<rclcpp::AsyncParametersClient>> pcs_;
  void liveRefresh();
  void liveSend(size_t i);
  std::vector<LiveSlider> live_;
  std::shared_ptr<rclcpp::AsyncParametersClient> pc_locest_;
};

}  // namespace unicorn_rviz_panels
