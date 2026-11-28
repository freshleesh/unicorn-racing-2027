#include "joy_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QKeyEvent>
#include <QLabel>
#include <QMetaObject>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include "esc_stop.hpp"

namespace unicorn_rviz_panels
{

static double nowSec()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

static double approach(double x, double target, double step)
{
  return x < target ? std::min(x + step, target) : std::max(x - step, target);
}

static QDoubleSpinBox * spin(double lo, double hi, double val, double step, int dec, const char * suffix)
{
  auto * s = new QDoubleSpinBox;
  s->setRange(lo, hi);
  s->setDecimals(dec);
  s->setSingleStep(step);
  s->setValue(val);
  s->setSuffix(suffix);
  return s;
}

// ---------------------------------------------------------------------------------------------- pad
DrivePad::DrivePad(QWidget * parent)
: QFrame(parent)
{
  setFocusPolicy(Qt::StrongFocus);
  setMinimumHeight(70);
  setFrameShape(QFrame::StyledPanel);
  auto * l = new QLabel("여기를 클릭하고 화살표 키로 조작\n↑ 전진   ↓ 감속·후진   ← → 조향   Space 정지", this);
  l->setAlignment(Qt::AlignCenter);
  auto * lay = new QVBoxLayout(this);
  lay->addWidget(l);
  style();
}

void DrivePad::style()
{
  setStyleSheet(hasFocus() ? "DrivePad{background:#1565c0;border:2px solid #0d47a1} QLabel{color:white;font-weight:bold}"
                           : "DrivePad{background:#e0e0e0;border:2px dashed #9e9e9e} QLabel{color:#424242}");
}

void DrivePad::keyPressEvent(QKeyEvent * e)
{
  const int k = e->key();
  if (k == Qt::Key_Space) {
    keys.clear();
    Q_EMIT stopPressed();
    return;
  }
  if (k == Qt::Key_Up || k == Qt::Key_Down || k == Qt::Key_Left || k == Qt::Key_Right) {
    if (!e->isAutoRepeat()) {keys.insert(k);}
    e->accept();
    return;
  }
  QFrame::keyPressEvent(e);
}

void DrivePad::keyReleaseEvent(QKeyEvent * e)
{
  if (e->isAutoRepeat()) {return;}
  keys.erase(e->key());
  QFrame::keyReleaseEvent(e);
}

void DrivePad::focusInEvent(QFocusEvent * e) {QFrame::focusInEvent(e); style();}
void DrivePad::focusOutEvent(QFocusEvent * e) {keys.clear(); QFrame::focusOutEvent(e); style();}
void DrivePad::mousePressEvent(QMouseEvent * e) {setFocus(); QFrame::mousePressEvent(e);}

// ---------------------------------------------------------------------------------------------- panel
JoyPanel::JoyPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto big = [](const char * text, const char * bg) {
      auto * b = new QPushButton(text);
      b->setMinimumHeight(44);
      b->setCheckable(true);
      b->setStyleSheet(QString("QPushButton{background:#eeeeee;color:#424242;font-weight:bold;font-size:12pt}"
                               "QPushButton:checked{background:%1;color:white}").arg(bg));
      return b;
    };
  btn_auto_ = big("AUTO", "#2e7d32");
  btn_manual_ = big("MANUAL", "#1565c0");
  btn_stop_ = big("STOP (Esc)", "#c62828");
  btn_stop_->setStyleSheet("QPushButton{background:#ef9a9a;color:white;font-weight:bold;font-size:12pt}"
                           "QPushButton:checked{background:#c62828;color:white}");

  pad_ = new DrivePad;
  lbl_car_ = new QLabel("차 cmd_gate: 응답 없음");
  lbl_car_->setTextFormat(Qt::RichText);
  lbl_cmd_ = new QLabel;
  lbl_cmd_->setTextFormat(Qt::RichText);

  sp_vmax_ = spin(0.2, 6.0, 1.5, 0.1, 1, " m/s");
  sp_vrev_ = spin(0.0, 2.0, 0.8, 0.1, 1, " m/s");
  sp_acc_ = spin(0.5, 6.0, 2.0, 0.5, 1, " m/s²");
  sp_steer_ = spin(0.05, 0.31, 0.31, 0.01, 2, " rad");
  sp_srate_ = spin(0.5, 8.0, 2.0, 0.5, 1, " rad/s");

  auto * modes = new QHBoxLayout;
  modes->addWidget(btn_auto_);
  modes->addWidget(btn_manual_);
  modes->addWidget(btn_stop_);
  auto * form = new QFormLayout;
  form->addRow("최대 속도 (↑)", sp_vmax_);
  form->addRow("후진 속도 (↓)", sp_vrev_);
  form->addRow("가속도", sp_acc_);
  form->addRow("최대 조향", sp_steer_);
  form->addRow("조향 속도", sp_srate_);

  auto * lay = new QVBoxLayout(this);
  lay->addLayout(modes);
  lay->addWidget(lbl_car_);
  lay->addWidget(pad_);
  lay->addWidget(lbl_cmd_);
  lay->addLayout(form);
  lay->addStretch(1);

  connect(btn_auto_, &QPushButton::clicked, this, [this]() {setMode("auto");});
  connect(btn_manual_, &QPushButton::clicked, this, [this]() {setMode("manual"); pad_->setFocus();});
  connect(btn_stop_, &QPushButton::clicked, this, [this]() {setMode("stop");});
  connect(pad_, &DrivePad::stopPressed, this, [this]() {setMode("stop");});
  esc_id_ = EscStop::instance().add([this]() {setMode("stop");});   // Esc anywhere in RViz

  timer_ = new QTimer(this);
  timer_->setTimerType(Qt::PreciseTimer);
  connect(timer_, &QTimer::timeout, this, &JoyPanel::tick);
  btn_auto_->setChecked(true);
}

JoyPanel::~JoyPanel()
{
  EscStop::instance().remove(esc_id_);
  timer_->stop();
}

void JoyPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  pub_drive_ = node_->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive_manual", 10);
  pub_mode_ = node_->create_publisher<std_msgs::msg::String>("/cmd_gate/mode", rclcpp::QoS(1).reliable().transient_local());
  sub_state_ = node_->create_subscription<std_msgs::msg::String>("/cmd_gate/state", 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        const QString s = QString::fromStdString(m->data);
        QMetaObject::invokeMethod(this, [this, s]() {car_state_ = s; t_state_ = nowSec(); showState();},
          Qt::QueuedConnection);
      });
  timer_->start(20);   // 50 Hz
}

void JoyPanel::setMode(const QString & m)
{
  user_set_ = true;
  mode_ = m;
  btn_auto_->setChecked(m == "auto");
  btn_manual_->setChecked(m == "manual");
  btn_stop_->setChecked(m == "stop");
  v_ = 0.0;
  delta_ = 0.0;
  if (pub_mode_) {
    std_msgs::msg::String msg;
    msg.data = m.toStdString();
    pub_mode_->publish(msg);
  }
  showState();
}

void JoyPanel::tick()
{
  const double t = nowSec();
  const double dt = t_last_ < 0 ? 0.02 : std::clamp(t - t_last_, 0.0, 0.1);
  t_last_ = t;
  if (mode_ != "manual") {
    v_ = 0.0;
    delta_ = 0.0;
    if (t_state_ > 0 && t - t_state_ > 1.0) {showState();}
    return;
  }
  const auto & k = pad_->keys;
  const bool up = k.count(Qt::Key_Up), down = k.count(Qt::Key_Down);
  const bool left = k.count(Qt::Key_Left), right = k.count(Qt::Key_Right);
  const double acc = sp_acc_->value();
  double vt = 0.0;
  if (up && !down) {vt = sp_vmax_->value();}
  if (down && !up) {vt = v_ > 0.05 ? 0.0 : -sp_vrev_->value();}
  const double rate = (std::fabs(vt) < std::fabs(v_) || vt * v_ < 0) ? 2.0 * acc : acc;   // brake faster
  v_ = approach(v_, vt, rate * dt);
  double dtgt = 0.0;
  if (left && !right) {dtgt = sp_steer_->value();}
  if (right && !left) {dtgt = -sp_steer_->value();}
  const double srate = sp_srate_->value() * (dtgt == 0.0 ? 2.0 : 1.0);   // centre faster
  delta_ = approach(delta_, dtgt, srate * dt);

  ackermann_msgs::msg::AckermannDriveStamped msg;
  msg.header.stamp = node_->now();
  msg.header.frame_id = "base_link";
  msg.drive.speed = static_cast<float>(v_);
  msg.drive.steering_angle = static_cast<float>(delta_);
  pub_drive_->publish(msg);
  lbl_cmd_->setText(QString("수동 명령: <b>%1 m/s</b>, 조향 <b>%2 rad</b>%3")
    .arg(v_, 0, 'f', 2).arg(delta_, 0, 'f', 3)
    .arg(pad_->hasFocus() ? "" : "  <span style='color:#c62828'>(패드를 클릭해야 키가 먹힘)</span>"));
  if (t_state_ > 0 && t - t_state_ > 1.0) {showState();}
}

void JoyPanel::showState()
{
  if (mode_ != "manual") {lbl_cmd_->setText("");}
  if (t_state_ < 0 || nowSec() - t_state_ > 1.0) {
    lbl_car_->setText("<span style='color:#c62828'>차 cmd_gate: 응답 없음 (low_level 꺼짐 / 연결 끊김)</span>");
    return;
  }
  const QJsonObject o = QJsonDocument::fromJson(car_state_.toUtf8()).object();
  const QString m = o.value("mode").toString();
  if (!user_set_ && !m.isEmpty() && m != mode_) {      // panel just opened: show what the car is doing
    mode_ = m;
    btn_auto_->setChecked(m == "auto");
    btn_manual_->setChecked(m == "manual");
    btn_stop_->setChecked(m == "stop");
  }
  const char * col = m == "auto" ? "#2e7d32" : m == "manual" ? "#1565c0" : "#c62828";
  QString src = m == "auto" ? (o.value("auto_fresh").toBool() ? "컨트롤러 /drive 수신 중" : "/drive 없음 → 정지")
              : m == "manual" ? (o.value("manual_fresh").toBool() ? "수동 명령 수신 중" : "수동 명령 없음 → 정지")
              : "출력 0";
  QString warn = (m != mode_) ? QString("  <span style='color:#ef6c00'>(요청 %1 반영 대기)</span>").arg(mode_.toUpper()) : "";
  lbl_car_->setText(QString("차: <b style='color:%1'>%2</b> · %3 · 출력 %4 m/s, %5 rad%6")
    .arg(col).arg(m.toUpper()).arg(src)
    .arg(o.value("speed").toDouble(), 0, 'f', 2).arg(o.value("steering").toDouble(), 0, 'f', 3).arg(warn));
}

void JoyPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("v_max", sp_vmax_->value());
  config.mapSetValue("v_rev", sp_vrev_->value());
  config.mapSetValue("accel", sp_acc_->value());
  config.mapSetValue("steer_max", sp_steer_->value());
  config.mapSetValue("steer_rate", sp_srate_->value());
}

void JoyPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  float f;
  if (config.mapGetFloat("v_max", &f)) {sp_vmax_->setValue(f);}
  if (config.mapGetFloat("v_rev", &f)) {sp_vrev_->setValue(f);}
  if (config.mapGetFloat("accel", &f)) {sp_acc_->setValue(f);}
  if (config.mapGetFloat("steer_max", &f)) {sp_steer_->setValue(f);}
  if (config.mapGetFloat("steer_rate", &f)) {sp_srate_->setValue(f);}
}

}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::JoyPanel, rviz_common::Panel)
