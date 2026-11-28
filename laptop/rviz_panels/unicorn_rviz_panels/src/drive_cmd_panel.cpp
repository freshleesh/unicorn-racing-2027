#include "drive_cmd_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include "esc_stop.hpp"

namespace unicorn_rviz_panels
{

static constexpr double kMaxSteer = 0.31;  // cmd_gate max_steering [rad]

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

DriveCmdPanel::DriveCmdPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  ed_topic_ = new QLineEdit("/drive");
  sp_vmax_ = spin(0.1, 10.0, 10.0, 0.1, 1, " m/s");
  sp_v_ = spin(-10.0, 10.0, 1.0, 0.1, 2, " m/s");
  sp_w_ = spin(-5.0, 5.0, 0.0, 0.05, 3, " rad/s");
  sp_T_ = spin(0.1, 60.0, 3.0, 0.5, 1, " s");
  sp_wb_ = spin(0.1, 1.0, 0.33, 0.005, 3, " m");

  btn_start_ = new QPushButton("START");
  btn_start_->setMinimumHeight(40);
  btn_start_->setStyleSheet("QPushButton{background:#2e7d32;color:white;font-weight:bold;font-size:13pt}");
  btn_stop_ = new QPushButton("STOP  (Esc)");
  btn_stop_->setMinimumHeight(40);
  btn_stop_->setStyleSheet("QPushButton{background:#c62828;color:white;font-weight:bold;font-size:13pt}");

  lbl_preview_ = new QLabel;
  lbl_preview_->setTextFormat(Qt::RichText);
  lbl_preview_->setWordWrap(true);
  lbl_state_ = new QLabel("정지");
  lbl_state_->setTextFormat(Qt::RichText);

  auto * form = new QFormLayout;
  form->addRow("선속도 v", sp_v_);
  form->addRow("각속도 ω", sp_w_);
  form->addRow("시간", sp_T_);
  form->addRow("휠베이스 L", sp_wb_);
  form->addRow("속도 상한", sp_vmax_);
  form->addRow("토픽", ed_topic_);

  auto * btns = new QHBoxLayout;
  btns->addWidget(btn_start_);
  btns->addWidget(btn_stop_);

  auto * lay = new QVBoxLayout(this);
  lay->addLayout(form);
  lay->addWidget(lbl_preview_);
  lay->addLayout(btns);
  lay->addWidget(lbl_state_);
  lay->addStretch(1);

  connect(btn_start_, &QPushButton::clicked, this, &DriveCmdPanel::start);
  connect(btn_stop_, &QPushButton::clicked, this, &DriveCmdPanel::stop);
  esc_id_ = EscStop::instance().add([this]() {stop();});  // Esc stops from anywhere in RViz
  for (auto * s : {sp_v_, sp_w_, sp_wb_, sp_vmax_}) {
    connect(s, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &DriveCmdPanel::updatePreview);
  }
  connect(sp_vmax_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
    [this](double m) {sp_v_->setRange(-m, m);});
  connect(ed_topic_, &QLineEdit::editingFinished, this, &DriveCmdPanel::makePublisher);
  timer_ = new QTimer(this);
  timer_->setTimerType(Qt::PreciseTimer);
  connect(timer_, &QTimer::timeout, this, &DriveCmdPanel::tick);
  updatePreview();
}

DriveCmdPanel::~DriveCmdPanel()
{
  // No ROS calls here: at RViz shutdown the context may already be gone.
  // If we were driving, cmd_gate stops the car 0.25 s after /drive goes quiet.
  EscStop::instance().remove(esc_id_);
  timer_->stop();
}

void DriveCmdPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  makePublisher();
  timer_->start(20);  // 50 Hz
}

void DriveCmdPanel::makePublisher()
{
  if (!node_) {return;}
  if (running_) {stop();}
  pub_ = node_->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
    ed_topic_->text().trimmed().toStdString(), 10);
}

double DriveCmdPanel::now() const
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

double DriveCmdPanel::steering(double v, double w) const
{
  if (std::fabs(v) < 1e-3) {return 0.0;}
  return std::atan(w * sp_wb_->value() / v);  // atan keeps the sign right in reverse too
}

void DriveCmdPanel::updatePreview()
{
  const double v = sp_v_->value(), w = sp_w_->value();
  const double d = steering(v, w);
  QString s = QString("조향각 δ = <b>%1 rad</b> (%2°)").arg(d, 0, 'f', 4).arg(d * 180.0 / M_PI, 0, 'f', 2);
  if (std::fabs(v) < 1e-3 && std::fabs(w) > 1e-6) {
    s += "<br><span style='color:#c62828'>v=0이면 각속도를 낼 수 없음 (δ=0으로 보냄)</span>";
  } else if (std::fabs(d) > kMaxSteer) {
    const double w_max = std::fabs(v) * std::tan(kMaxSteer) / sp_wb_->value();
    s += QString("<br><span style='color:#c62828'>cmd_gate가 ±%1 rad로 자름 → 실제 |ω| ≤ %2 rad/s</span>")
      .arg(kMaxSteer, 0, 'f', 2).arg(w_max, 0, 'f', 2);
  }
  if (std::fabs(d) > 1e-6) {
    s += QString("<br>회전 반경 %1 m").arg(sp_wb_->value() / std::tan(std::fabs(d)), 0, 'f', 2);
  }
  lbl_preview_->setText(s);
}

void DriveCmdPanel::publish(double v, double delta)
{
  ackermann_msgs::msg::AckermannDriveStamped m;
  m.header.stamp = node_->now();
  m.header.frame_id = "base_link";
  m.drive.speed = static_cast<float>(v);
  m.drive.steering_angle = static_cast<float>(delta);
  pub_->publish(m);
}

void DriveCmdPanel::start()
{
  if (!pub_) {return;}
  run_v_ = std::max(-sp_vmax_->value(), std::min(sp_vmax_->value(), sp_v_->value()));
  run_delta_ = std::max(-kMaxSteer, std::min(kMaxSteer, steering(run_v_, sp_w_->value())));
  run_T_ = sp_T_->value();
  t_start_ = now();
  running_ = true;
  stop_burst_ = 0;
}

void DriveCmdPanel::stop()
{
  const bool was = running_;
  running_ = false;
  stop_burst_ = 25;  // 0.5 s of zero commands
  if (pub_) {publish(0.0, 0.0);}
  lbl_state_->setText(was ? "<b>정지</b> (STOP)" : "정지");
}

void DriveCmdPanel::tick()
{
  if (!pub_) {return;}
  if (running_) {
    const double el = now() - t_start_;
    if (el >= run_T_) {
      stop();
      lbl_state_->setText(QString("<b>완료</b> (%1 s)").arg(run_T_, 0, 'f', 1));
      return;
    }
    publish(run_v_, run_delta_);
    lbl_state_->setText(QString("<span style='color:#2e7d32'><b>주행 중</b></span> %1 / %2 s &nbsp; "
                                "v %3 m/s, δ %4 rad")
      .arg(el, 0, 'f', 1).arg(run_T_, 0, 'f', 1).arg(run_v_, 0, 'f', 2).arg(run_delta_, 0, 'f', 4));
  } else if (stop_burst_ > 0) {
    --stop_burst_;
    publish(0.0, 0.0);
  }
}

void DriveCmdPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("topic", ed_topic_->text());
  config.mapSetValue("v", sp_v_->value());
  config.mapSetValue("w", sp_w_->value());
  config.mapSetValue("T", sp_T_->value());
  config.mapSetValue("wheelbase", sp_wb_->value());
  config.mapSetValue("v_max", sp_vmax_->value());
}

void DriveCmdPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString s; float f;
  if (config.mapGetString("topic", &s)) {ed_topic_->setText(s); makePublisher();}
  if (config.mapGetFloat("v_max", &f)) {sp_vmax_->setValue(f);}
  if (config.mapGetFloat("v", &f)) {sp_v_->setValue(f);}
  if (config.mapGetFloat("w", &f)) {sp_w_->setValue(f);}
  if (config.mapGetFloat("T", &f)) {sp_T_->setValue(f);}
  if (config.mapGetFloat("wheelbase", &f)) {sp_wb_->setValue(f);}
  updatePreview();
}

}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::DriveCmdPanel, rviz_common::Panel)
