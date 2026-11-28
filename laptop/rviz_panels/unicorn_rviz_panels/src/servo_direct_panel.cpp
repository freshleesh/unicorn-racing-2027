#include "servo_direct_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include "esc_stop.hpp"

namespace unicorn_rviz_panels
{

static QDoubleSpinBox * spin(double lo, double hi, double val, double step, int dec)
{
  auto * s = new QDoubleSpinBox;
  s->setRange(lo, hi);
  s->setDecimals(dec);
  s->setSingleStep(step);
  s->setValue(val);
  return s;
}

static QString fmt(double v, int d = 4) {return std::isfinite(v) ? QString::number(v, 'f', d) : QString("--");}

ServoDirectPanel::ServoDirectPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * warn = new QLabel("⚠ <b>차를 들어 올린 상태에서만</b> 사용. 켜져 있는 동안 서보는 이 값에 고정되고 "
                           "<b>모터는 정지</b>(주행 명령 무시). Esc 또는 OFF로 해제, RViz가 죽으면 0.5초 뒤 자동 해제.");
  warn->setWordWrap(true);
  warn->setTextFormat(Qt::RichText);
  warn->setStyleSheet("background:#fff3e0; color:#5d4037; padding:4px; border-radius:3px;");

  btn_on_ = new QPushButton("서보 직접 제어: OFF");
  btn_on_->setCheckable(true);
  btn_on_->setMinimumHeight(36);
  btn_on_->setStyleSheet("QPushButton{font-weight:bold;font-size:11pt}"
                         "QPushButton:checked{background:#e65100;color:white}");

  // value
  auto * gb_val = new QGroupBox("서보 값 (0 ~ 1)");
  auto * vg = new QGridLayout(gb_val);
  slider_ = new QSlider(Qt::Horizontal);
  slider_->setRange(0, 1000);
  slider_->setValue(500);
  sp_val_ = spin(0.0, 1.0, 0.5, 0.001, 4);
  lbl_left_end_ = new QLabel("0");
  lbl_right_end_ = new QLabel("1");
  vg->addWidget(lbl_left_end_, 0, 0);
  vg->addWidget(slider_, 0, 1, 1, 6);
  vg->addWidget(lbl_right_end_, 0, 7);
  int c = 0;
  for (double d : {-0.01, -0.005, -0.001, +0.001, +0.005, +0.01}) {
    auto * b = new QPushButton(QString::asprintf("%+.3f", d));
    connect(b, &QPushButton::clicked, this, [this, d]() {setValue(value_ + d);});
    vg->addWidget(b, 1, 1 + c++);
  }
  vg->addWidget(new QLabel("값"), 2, 0);
  vg->addWidget(sp_val_, 2, 1, 1, 2);
  auto * btn_center = new QPushButton("직진 (현재 offset)");
  connect(btn_center, &QPushButton::clicked, this, [this]() {if (std::isfinite(offset_)) {setValue(offset_);}});
  vg->addWidget(btn_center, 2, 3, 1, 4);
  lbl_info_ = new QLabel;
  lbl_info_->setTextFormat(Qt::RichText);
  lbl_info_->setWordWrap(true);
  vg->addWidget(lbl_info_, 3, 0, 1, 8);

  // marks
  auto * gb_mark = new QGroupBox("위치 기록 (바퀴를 보면서)");
  auto * mg = new QGridLayout(gb_mark);
  auto * b_ml = new QPushButton("여기가 왼쪽 끝");
  auto * b_ms = new QPushButton("여기가 직진");
  auto * b_mr = new QPushButton("여기가 오른쪽 끝");
  b_ml->setToolTip("바퀴가 기구 끝에 닿기 직전 (서보가 힘쓰며 웅웅거리기 전)");
  b_mr->setToolTip(b_ml->toolTip());
  connect(b_ml, &QPushButton::clicked, this, [this]() {mark_left_ = value_; refreshInfo();});
  connect(b_ms, &QPushButton::clicked, this, [this]() {mark_straight_ = value_; refreshInfo();});
  connect(b_mr, &QPushButton::clicked, this, [this]() {mark_right_ = value_; refreshInfo();});
  lbl_marks_ = new QLabel;
  lbl_marks_->setTextFormat(Qt::RichText);
  lbl_marks_->setWordWrap(true);
  mg->addWidget(b_ml, 0, 0); mg->addWidget(b_ms, 0, 1); mg->addWidget(b_mr, 0, 2);
  mg->addWidget(lbl_marks_, 1, 0, 1, 3);

  // limits
  auto * gb_lim = new QGroupBox("VESC 서보 한계 (servo_min / servo_max)");
  auto * lg = new QGridLayout(gb_lim);
  sp_min_ = spin(0.0, 1.0, 0.2526, 0.001, 4);
  sp_max_ = spin(0.0, 1.0, 1.0, 0.001, 4);
  sp_margin_ = spin(0.0, 0.05, 0.005, 0.001, 3);
  sp_margin_->setToolTip("기록한 끝에서 이만큼 안쪽으로 한계를 둠 (서보가 끝에서 힘쓰지 않게)");
  auto * b_fill = new QPushButton("기록한 끝으로 채우기");
  auto * b_apply = new QPushButton("적용 (실시간)");
  auto * b_save = new QPushButton("💾 vesc.yaml에 저장");
  lbl_status_ = new QLabel;
  lbl_status_->setWordWrap(true);
  lbl_yaml_ = new QLabel;
  lbl_yaml_->setTextFormat(Qt::RichText);
  lbl_yaml_->setWordWrap(true);
  lg->addWidget(new QLabel("servo_min"), 0, 0); lg->addWidget(sp_min_, 0, 1);
  lg->addWidget(new QLabel("servo_max"), 0, 2); lg->addWidget(sp_max_, 0, 3);
  lg->addWidget(new QLabel("여유"), 1, 0); lg->addWidget(sp_margin_, 1, 1);
  lg->addWidget(b_fill, 1, 2, 1, 2);
  lg->addWidget(b_apply, 2, 0, 1, 2); lg->addWidget(b_save, 2, 2, 1, 2);
  lg->addWidget(lbl_yaml_, 3, 0, 1, 4);
  lg->addWidget(lbl_status_, 4, 0, 1, 4);

  auto * lay = new QVBoxLayout(this);
  lay->addWidget(warn);
  lay->addWidget(btn_on_);
  lay->addWidget(gb_val);
  lay->addWidget(gb_mark);
  lay->addWidget(gb_lim);
  lay->addStretch(1);

  connect(btn_on_, &QPushButton::toggled, this, &ServoDirectPanel::setEnabledOverride);
  connect(slider_, &QSlider::valueChanged, this, [this](int v) {
      if (std::fabs(v / 1000.0 - value_) > 0.0005) {setValue(v / 1000.0);}
    });
  connect(sp_val_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double v) {
      if (std::fabs(v - value_) > 1e-6) {setValue(v);}
    });
  connect(b_fill, &QPushButton::clicked, this, &ServoDirectPanel::fillLimitsFromMarks);
  connect(b_apply, &QPushButton::clicked, this, &ServoDirectPanel::applyLimits);
  connect(b_save, &QPushButton::clicked, this, &ServoDirectPanel::saveLimits);
  esc_id_ = EscStop::instance().add([this]() {if (on_) {btn_on_->setChecked(false);}});

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &ServoDirectPanel::tick);
  slow_ = new QTimer(this);
  connect(slow_, &QTimer::timeout, this, &ServoDirectPanel::readParams);
}

ServoDirectPanel::~ServoDirectPanel()
{
  // No ROS calls here; the override expires on the car 0.5 s after the last message.
  EscStop::instance().remove(esc_id_);
  timer_->stop();
  slow_->stop();
}

double ServoDirectPanel::now() const
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void ServoDirectPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  pub_ = node_->create_publisher<std_msgs::msg::Float64>("/vesc/servo_override", 10);
  fb_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
    "/vesc/sensors/servo_position_command", 10, [this](std_msgs::msg::Float64::ConstSharedPtr m) {
      fb_ = m->data; t_fb_ = now();
    });
  mgr_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/unicorn_manager/status", rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::String::ConstSharedPtr m) {
      const auto doc = QJsonDocument::fromJson(QByteArray::fromStdString(m->data));
      if (!doc.isObject()) {return;}
      mgr_ = doc.object(); t_mgr_ = now();
      if (save_pending_) {
        const QString msg = mgr_.value("msg").toString();
        if (msg.startsWith("vesc.yaml") || msg.startsWith("오류")) {
          save_pending_ = false;
          lbl_status_->setStyleSheet(msg.startsWith("오류") ? "color:#c62828;" : "color:#2e7d32;");
          lbl_status_->setText(msg);
        }
      }
    });
  mgr_pub_ = node_->create_publisher<std_msgs::msg::String>("/unicorn_manager/cmd", 10);
  pc_driver_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/vesc/vesc_driver_node");
  pc_ack_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/vesc/ackermann_to_vesc_node");
  timer_->start(50);   // 20 Hz override + UI
  slow_->start(2000);
  QTimer::singleShot(800, this, &ServoDirectPanel::readParams);
}

void ServoDirectPanel::readParams()
{
  if (pc_driver_ && pc_driver_->service_is_ready()) {
    pc_driver_->get_parameters({"servo_min", "servo_max"},
      [this](std::shared_future<std::vector<rclcpp::Parameter>> f) {
        try {
          const auto ps = f.get();
          const bool first = std::isnan(servo_min_);
          servo_min_ = ps.at(0).as_double(); servo_max_ = ps.at(1).as_double();
          if (first) {sp_min_->setValue(servo_min_); sp_max_->setValue(servo_max_);}
        } catch (...) {}
      });
  }
  if (pc_ack_ && pc_ack_->service_is_ready()) {
    pc_ack_->get_parameters({"steering_angle_to_servo_gain", "steering_angle_to_servo_offset"},
      [this](std::shared_future<std::vector<rclcpp::Parameter>> f) {
        try {
          const auto ps = f.get();
          const bool first = std::isnan(offset_);
          gain_ = ps.at(0).as_double(); offset_ = ps.at(1).as_double();
          if (first && !on_) {setValue(offset_);}
        } catch (...) {}
      });
  }
}

void ServoDirectPanel::setValue(double v)
{
  value_ = std::max(0.0, std::min(1.0, v));
  slider_->blockSignals(true);
  slider_->setValue(static_cast<int>(std::lround(value_ * 1000)));
  slider_->blockSignals(false);
  sp_val_->blockSignals(true);
  sp_val_->setValue(value_);
  sp_val_->blockSignals(false);
  refreshInfo();
}

void ServoDirectPanel::setEnabledOverride(bool on)
{
  if (on && std::isfinite(offset_) && !on_) {
    // start from straight so the wheels do not jump
    setValue(offset_);
  }
  on_ = on;
  btn_on_->setText(on ? "서보 직접 제어: ON  (모터 정지, Esc로 해제)" : "서보 직접 제어: OFF");
  refreshInfo();
}

void ServoDirectPanel::tick()
{
  if (on_ && pub_) {
    std_msgs::msg::Float64 m;
    m.data = value_;
    pub_->publish(m);
  }
  refreshInfo();
}

void ServoDirectPanel::refreshInfo()
{
  // which end is left: steering + (left) = gain * delta  -> gain < 0: smaller servo = left
  const bool small_is_left = !std::isfinite(gain_) || gain_ < 0;
  lbl_left_end_->setText(small_is_left ? "0 ← 왼쪽" : "0 ← 오른쪽");
  lbl_right_end_->setText(small_is_left ? "오른쪽 → 1" : "왼쪽 → 1");

  QString t;
  if (std::isfinite(gain_) && std::isfinite(offset_)) {
    const double d = (value_ - offset_) / gain_;
    t += QString("이 값의 조향 명령: <b>%1 rad (%2°)</b> %3 &nbsp; (gain %4, offset %5)")
      .arg(d, 0, 'f', 3).arg(d * 180.0 / M_PI, 0, 'f', 1)
      .arg(std::fabs(d) < 1e-3 ? "직진" : (d > 0 ? "왼쪽" : "오른쪽")).arg(fmt(gain_)).arg(fmt(offset_));
  }
  if (std::isfinite(servo_min_)) {
    if (value_ < servo_min_ - 1e-6 || value_ > servo_max_ + 1e-6) {
      t += QString("<br><span style='color:#c62828'>VESC 한계(%1 ~ %2) 밖 → %3로 잘림. "
                   "더 보려면 아래 servo_min/max를 넓혀 적용</span>")
        .arg(fmt(servo_min_)).arg(fmt(servo_max_)).arg(fmt(std::max(servo_min_, std::min(servo_max_, value_))));
    }
  }
  const bool fb_ok = now() - t_fb_ < 0.5;
  t += QString("<br>VESC 실제 출력: <b>%1</b>%2").arg(fb_ok ? fmt(fb_) : QString("--"))
    .arg(on_ ? (fb_ok && std::fabs(fb_ - value_) > 1e-3 ? " (잘림)" : "") :
               QString(" <span style='color:gray'>(직접 제어 OFF — 평소 주행 명령)</span>"));
  lbl_info_->setText(t);

  QString m = QString("왼쪽 끝 <b>%1</b> &nbsp; 직진 <b>%2</b> &nbsp; 오른쪽 끝 <b>%3</b>")
    .arg(fmt(mark_left_)).arg(fmt(mark_straight_)).arg(fmt(mark_right_));
  if (std::isfinite(mark_left_) && std::isfinite(mark_right_) && std::isfinite(mark_straight_)) {
    const double l = std::fabs(mark_straight_ - mark_left_), r = std::fabs(mark_right_ - mark_straight_);
    m += QString("<br>직진에서 끝까지 서보 이동량: 왼쪽 %1, 오른쪽 %2 (%3)")
      .arg(l, 0, 'f', 4).arg(r, 0, 'f', 4)
      .arg(std::fabs(l - r) < 0.01 ? QString("대칭") :
           QString("<span style='color:#e65100'>%1쪽이 %2 더 김 → 직진 중심을 %3 쪽으로 %4 옮기면 대칭</span>")
           .arg(l > r ? "왼" : "오른").arg(std::fabs(l - r), 0, 'f', 4)
           .arg(l > r ? "왼" : "오른").arg(std::fabs(l - r) / 2, 0, 'f', 4));
  }
  lbl_marks_->setText(m);

  const auto y = mgr_.value("vesc_yaml").toObject();
  if (t_mgr_ < 0 || now() - t_mgr_ > 3.0) {
    lbl_yaml_->setText("<span style='color:gray'>vesc.yaml: 차량 매니저 연결 안 됨</span>");
  } else if (y.contains("servo_min")) {
    const double ymin = y.value("servo_min").toDouble(), ymax = y.value("servo_max").toDouble();
    QString s = QString("vesc.yaml: servo_min <b>%1</b>, servo_max <b>%2</b>").arg(fmt(ymin)).arg(fmt(ymax));
    if (std::isfinite(servo_min_)) {
      s += QString(" &nbsp; VESC 현재: %1 ~ %2 ").arg(fmt(servo_min_)).arg(fmt(servo_max_));
      s += (std::fabs(ymin - servo_min_) < 5e-5 && std::fabs(ymax - servo_max_) < 5e-5) ?
        "<span style='color:#2e7d32'>✓ 저장됨</span>" : "<span style='color:#e65100'><b>● 저장 안 됨</b></span>";
    }
    lbl_yaml_->setText(s);
  }
}

void ServoDirectPanel::fillLimitsFromMarks()
{
  const double mg = sp_margin_->value();
  const bool small_is_left = !std::isfinite(gain_) || gain_ < 0;
  const double lo_mark = small_is_left ? mark_left_ : mark_right_;
  const double hi_mark = small_is_left ? mark_right_ : mark_left_;
  if (std::isfinite(lo_mark)) {sp_min_->setValue(std::min(1.0, lo_mark + mg));}
  if (std::isfinite(hi_mark)) {sp_max_->setValue(std::max(0.0, hi_mark - mg));}
  lbl_status_->setStyleSheet("color: gray;");
  lbl_status_->setText(std::isfinite(lo_mark) || std::isfinite(hi_mark) ?
    "기록한 끝(여유 포함)으로 채움 — '적용'을 눌러야 반영" : "먼저 왼쪽/오른쪽 끝을 기록");
}

void ServoDirectPanel::applyLimits()
{
  if (!pc_driver_ || !pc_driver_->service_is_ready()) {
    lbl_status_->setStyleSheet("color:#c62828;");
    lbl_status_->setText("/vesc/vesc_driver_node 파라미터 서비스 없음");
    return;
  }
  const double lo = sp_min_->value(), hi = sp_max_->value();
  pc_driver_->set_parameters({{"servo_min", lo}, {"servo_max", hi}},
    [this, lo, hi](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
      QString err;
      try {
        for (const auto & r : f.get()) {if (!r.successful) {err = QString::fromStdString(r.reason);}}
      } catch (const std::exception & e) {err = e.what();}
      lbl_status_->setStyleSheet(err.isEmpty() ? "color:#2e7d32;" : "color:#c62828;");
      lbl_status_->setText(err.isEmpty() ? QString("VESC 서보 한계 %1 ~ %2 적용됨").arg(fmt(lo)).arg(fmt(hi)) :
                                           "적용 실패: " + err);
      readParams();
    });
}

void ServoDirectPanel::saveLimits()
{
  if (!std::isfinite(servo_min_)) {lbl_status_->setText("VESC 값 못 읽음"); return;}
  QJsonObject args{{"servo_min", servo_min_}, {"servo_max", servo_max_}};
  QJsonObject c{{"op", "save_vesc"}, {"profile", ""}, {"args", args}};
  std_msgs::msg::String m;
  m.data = QJsonDocument(c).toJson(QJsonDocument::Compact).toStdString();
  mgr_pub_->publish(m);
  save_pending_ = true;
  lbl_status_->setStyleSheet("color: gray;");
  lbl_status_->setText(QString("저장 요청 (VESC 현재값): %1 ~ %2 ...").arg(fmt(servo_min_)).arg(fmt(servo_max_)));
}

}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::ServoDirectPanel, rviz_common::Panel)
