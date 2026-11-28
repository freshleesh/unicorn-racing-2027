#include "yaw_rate_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <QtCharts/QChart>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include "shared_state.hpp"

using namespace QtCharts;

namespace unicorn_rviz_panels
{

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

YawRatePanel::YawRatePanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * chart = new QChart;
  chart->legend()->setAlignment(Qt::AlignBottom);
  chart->setMargins(QMargins(2, 2, 2, 2));
  s_imu_ = new QLineSeries; s_imu_->setName("IMU (MicroStrain)");
  s_loc_ = new QLineSeries; s_loc_->setName("Localization");
  s_exp_ = new QLineSeries; s_exp_->setName("명령 기대값 v·tanδ/L");
  s_imu_->setPen(QPen(QColor(220, 60, 50), 2));
  s_loc_->setPen(QPen(QColor(40, 120, 220), 2));
  s_exp_->setPen(QPen(QColor(40, 160, 70), 2, Qt::DashLine));
  for (auto * s : {s_imu_, s_loc_, s_exp_}) {chart->addSeries(s);}
  ax_x_ = new QValueAxis; ax_x_->setTitleText("t [s]"); ax_x_->setLabelFormat("%.0f");
  ax_y_ = new QValueAxis; ax_y_->setTitleText("yaw rate [rad/s]"); ax_y_->setLabelFormat("%.2f");
  chart->addAxis(ax_x_, Qt::AlignBottom);
  chart->addAxis(ax_y_, Qt::AlignLeft);
  for (auto * s : {s_imu_, s_loc_, s_exp_}) {s->attachAxis(ax_x_); s->attachAxis(ax_y_);}
  view_ = new QChartView(chart);
  view_->setRenderHint(QPainter::Antialiasing);
  view_->setMinimumHeight(220);

  lbl_now_ = new QLabel("데이터 대기 중...");
  lbl_now_->setTextFormat(Qt::RichText);
  lbl_bias_ = new QLabel;
  lbl_bias_->setTextFormat(Qt::RichText);
  lbl_gain_ = new QLabel;
  lbl_gain_->setTextFormat(Qt::RichText);
  lbl_hint_ = new QLabel;
  lbl_hint_->setWordWrap(true);
  sp_gmin_ = spin(0.01, 0.3, 0.05, 0.01, 2, " rad");
  sp_settle_ = spin(0.0, 5.0, 1.0, 0.25, 2, " s");

  sp_hist_ = spin(2, 120, 15, 1, 0, " s");
  sp_avg_ = spin(0.5, 60, 4, 0.5, 1, " s");
  sp_vmin_ = spin(0.1, 10, 0.8, 0.1, 1, " m/s");
  sp_wb_ = spin(0.1, 1.0, 0.33, 0.005, 3, " m");
  sp_straight_ = spin(0.0, 0.3, 0.03, 0.005, 3, " rad");
  cb_straight_ = new QCheckBox("직진 명령일 때만 (|δ_cmd| <)");
  cb_straight_->setChecked(true);
  cb_src_ = new QComboBox;
  cb_src_->addItems({"IMU", "Localization"});
  auto * btn_reset = new QPushButton("평균 리셋");

  auto * opts = new QGridLayout;
  opts->addWidget(new QLabel("그래프 길이"), 0, 0); opts->addWidget(sp_hist_, 0, 1);
  opts->addWidget(new QLabel("평균 구간"), 0, 2); opts->addWidget(sp_avg_, 0, 3);
  opts->addWidget(new QLabel("최소 속도"), 1, 0); opts->addWidget(sp_vmin_, 1, 1);
  opts->addWidget(new QLabel("휠베이스 L"), 1, 2); opts->addWidget(sp_wb_, 1, 3);
  opts->addWidget(cb_straight_, 2, 0, 1, 2); opts->addWidget(sp_straight_, 2, 2);
  opts->addWidget(new QLabel("bias 기준"), 3, 0); opts->addWidget(cb_src_, 3, 1);
  opts->addWidget(btn_reset, 3, 3);
  opts->addWidget(new QLabel("gain: 최소 |δ_cmd|"), 4, 0); opts->addWidget(sp_gmin_, 4, 1);
  opts->addWidget(new QLabel("명령 변경 후 대기"), 4, 2); opts->addWidget(sp_settle_, 4, 3);

  auto * lay = new QVBoxLayout(this);
  lay->addWidget(view_, 1);
  lay->addWidget(lbl_now_);
  lay->addWidget(lbl_bias_);
  lay->addWidget(lbl_gain_);
  lay->addWidget(lbl_hint_);
  lay->addLayout(opts);

  connect(btn_reset, &QPushButton::clicked, this, &YawRatePanel::resetStats);
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &YawRatePanel::refresh);
  tick_ = new QTimer(this);
  connect(tick_, &QTimer::timeout, this, [this]() {onTick();});
}

double YawRatePanel::now() const
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void YawRatePanel::push(std::deque<Sample> & d, double v)
{
  d.push_back({now(), v});
  const double keep = sp_hist_->value() + 1.0;
  while (!d.empty() && d.front().t < d.back().t - keep) {d.pop_front();}
}

void YawRatePanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  const auto qos = rclcpp::SensorDataQoS();
  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    "/microstrain/imu/data", qos, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
      // imu_link is mounted backwards (yaw ~177 deg) but level: its z axis is still up.
      w_imu_ = m->angular_velocity.z; t_imu_ = now();
      push(h_imu_, w_imu_);
    });
  loc_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/kiss_loc/twist", qos, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
      w_loc_ = m->twist.angular.z; t_loc_ = now();
      push(h_loc_, w_loc_);
    });
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/vesc/odom", qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      v_ = m->twist.twist.linear.x; t_odom_ = now();
    });
  cmd_sub_ = node_->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
    "/vesc/ackermann_cmd", qos, [this](ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr m) {
      delta_cmd_ = m->drive.steering_angle; v_cmd_ = m->drive.speed; t_cmd_ = now();
      if (std::fabs(delta_cmd_ - last_dcmd_) > 0.002) {t_cmd_change_ = t_cmd_; last_dcmd_ = delta_cmd_;}
    });
  tick_->start(20);
  timer_->start(100);
}

void YawRatePanel::onTick()
{
  const double t = now();
  const bool odom_ok = t - t_odom_ < 0.5;
  const bool cmd_ok = t - t_cmd_ < 0.5;
  const double L = sp_wb_->value();
  const double dcmd = cmd_ok ? delta_cmd_ : 0.0;
  if (odom_ok) {push(h_exp_, v_ * std::tan(dcmd) / L);}

  // bias sample
  if (odom_ok && cmd_ok && std::fabs(v_) >= sp_vmin_->value() &&
    (!cb_straight_->isChecked() || std::fabs(dcmd) < sp_straight_->value()))
  {
    const double imu = (t - t_imu_ < 0.2) ? std::atan(w_imu_ * L / v_) - dcmd : NAN;
    const double loc = (t - t_loc_ < 0.3) ? std::atan(w_loc_ * L / v_) - dcmd : NAN;
    bias_.push_back({t, imu, loc});
  }
  while (!bias_.empty() && bias_.front().t < t - sp_avg_->value()) {bias_.pop_front();}

  // gain sample: steady turn (|delta_cmd| large enough, unchanged for the settle time)
  if (odom_ok && cmd_ok && std::fabs(v_) >= sp_vmin_->value() &&
    std::fabs(dcmd) >= sp_gmin_->value() && t - t_cmd_change_ >= sp_settle_->value())
  {
    const bool use_loc = cb_src_->currentIndex() == 1;
    const double w = use_loc ? w_loc_ : w_imu_;
    const double tw = use_loc ? t_loc_ : t_imu_;
    if (t - tw < (use_loc ? 0.3 : 0.2)) {
      const double k = std::atan(w * L / v_) / dcmd;
      if (k > 0.2 && k < 3.0) {gain_.push_back({t, dcmd, k});}  // drop nonsense (wrong sign etc.)
    }
  }
  while (gain_.size() > 6000) {gain_.pop_front();}  // ~2 min of turning at 50 Hz
}

void YawRatePanel::resetStats()
{
  bias_.clear();
  gain_.clear();
}

void YawRatePanel::refresh()
{
  auto & sh = shared();
  if (sh.reset_counter != seen_reset_) {seen_reset_ = sh.reset_counter; resetStats();}

  const double t = now();
  const double hist = sp_hist_->value();
  double ymax = 0.2;
  auto fill = [&](QLineSeries * s, const std::deque<Sample> & d) {
      QVector<QPointF> pts;
      pts.reserve(static_cast<int>(d.size()));
      for (const auto & p : d) {
        if (p.t < t - hist) {continue;}
        pts.append(QPointF(p.t - t, p.v));
        ymax = std::max(ymax, std::fabs(p.v));
      }
      s->replace(pts);
    };
  fill(s_imu_, h_imu_);
  fill(s_loc_, h_loc_);
  fill(s_exp_, h_exp_);
  ax_x_->setRange(-hist, 0.0);
  ymax = std::ceil(ymax * 1.1 * 10.0) / 10.0;
  ax_y_->setRange(-ymax, ymax);

  auto val = [&](double v, double tt, double stale, const char * fmt) {
      return (t - tt < stale) ? QString::asprintf(fmt, v) : QString("<span style='color:gray'>--</span>");
    };
  const double L = sp_wb_->value();
  const double exp_w = (t - t_odom_ < 0.5) ? v_ * std::tan((t - t_cmd_ < 0.5) ? delta_cmd_ : 0.0) / L : NAN;
  lbl_now_->setText(
    QString("<b>IMU</b> %1 &nbsp; <b>Loc</b> %2 &nbsp; <b>기대</b> %3 rad/s<br>"
            "<b>v</b> %4 m/s &nbsp; <b>δ_cmd</b> %5 rad (%6°) &nbsp; <b>v_cmd</b> %7 m/s")
    .arg(val(w_imu_, t_imu_, 0.3, "%+.3f"), val(w_loc_, t_loc_, 0.5, "%+.3f"),
         val(exp_w, t_odom_, 0.5, "%+.3f"), val(v_, t_odom_, 0.5, "%+.2f"),
         val(delta_cmd_, t_cmd_, 0.5, "%+.4f"), val(delta_cmd_ * 180.0 / M_PI, t_cmd_, 0.5, "%+.2f"),
         val(v_cmd_, t_cmd_, 0.5, "%+.2f")));

  // mean bias over the averaging window
  const bool use_loc = cb_src_->currentIndex() == 1;
  double sum = 0, sum_i = 0, sum_l = 0; int n = 0, n_i = 0, n_l = 0;
  for (const auto & b : bias_) {
    if (std::isfinite(b.imu)) {sum_i += b.imu; ++n_i;}
    if (std::isfinite(b.loc)) {sum_l += b.loc; ++n_l;}
    const double x = use_loc ? b.loc : b.imu;
    if (std::isfinite(x)) {sum += x; ++n;}
  }
  sh.bias_valid = n >= 25;  // >= 0.5 s of driving samples
  sh.bias_rad = n ? sum / n : 0.0;
  sh.bias_samples = n;

  QString txt = QString("<b>조향 bias</b> (실제−명령, %1 s 평균, %2 샘플): ")
    .arg(sp_avg_->value(), 0, 'f', 1).arg(n);
  auto deg = [](double r) {return r * 180.0 / M_PI;};
  txt += n_i ? QString("IMU <b>%1°</b> ").arg(deg(sum_i / n_i), 0, 'f', 2) : QString("IMU -- ");
  txt += n_l ? QString("Loc <b>%1°</b>").arg(deg(sum_l / n_l), 0, 'f', 2) : QString("Loc --");
  if (sh.bias_valid && sh.params_valid) {
    const double sugg = sh.offset - sh.gain * sh.bias_rad;
    txt += QString("<br><b>추천 offset</b>: <span style='font-size:14pt'><b>%1</b></span>"
                   " (현재 %2, Δ %3)")
      .arg(sugg, 0, 'f', 4).arg(sh.offset, 0, 'f', 4).arg(sugg - sh.offset, 0, 'f', 4);
  } else if (!sh.params_valid) {
    txt += "<br>추천 offset: ServoTune 패널에서 현재 값 읽기 필요";
  } else {
    txt += "<br>추천 offset: 주행 데이터 부족";
  }
  lbl_bias_->setText(txt);

  // gain estimate: left and right averaged separately, then combined so an
  // offset error (which shifts left/right k in opposite directions) cancels.
  double kl = 0, kr = 0; int nl = 0, nr = 0;
  double dl = 0, dr = 0;
  for (const auto & g : gain_) {
    if (g.dcmd > 0) {kl += g.k; dl += g.dcmd; ++nl;} else {kr += g.k; dr += g.dcmd; ++nr;}
  }
  if (nl) {kl /= nl; dl /= nl;}
  if (nr) {kr /= nr; dr /= nr;}
  const int nk = nl + nr;
  const double k = (nl && nr) ? 0.5 * (kl + kr) : (nl ? kl : kr);
  sh.k_valid = nk >= 50;  // >= 1 s of steady turning
  sh.k = k;
  sh.k_samples = nk;
  QString g = QString("<b>조향 비율 k</b> (실제/명령, 리셋 후 누적): ");
  g += nl ? QString("좌 <b>%1</b> (δ %2, %3) ").arg(kl, 0, 'f', 3).arg(dl, 0, 'f', 2).arg(nl) : QString("좌 -- ");
  g += nr ? QString("우 <b>%1</b> (δ %2, %3)").arg(kr, 0, 'f', 3).arg(dr, 0, 'f', 2).arg(nr) : QString("우 --");
  if (sh.k_valid && sh.params_valid) {
    g += QString("<br><b>추천 gain</b>: <span style='font-size:14pt'><b>%1</b></span> (현재 %2, k %3%4)")
      .arg(sh.gain / k, 0, 'f', 4).arg(sh.gain, 0, 'f', 4).arg(k, 0, 'f', 3)
      .arg((nl && nr) ? "" : ", 한쪽만");
    if (nl && nr && std::fabs(kl - kr) > 0.1) {
      g += "<br><span style='color:#c62828'>좌우 k 차이 큼 → offset 먼저 다시 확인</span>";
    }
  } else {
    g += "<br>추천 gain: 일정 조향 원선회 데이터 부족";
  }
  lbl_gain_->setText(g);
  lbl_hint_->setText(
    "offset: 직진 명령(δ_cmd≈0) 주행 → yaw rate 0이 되게. bias + = 왼쪽으로 돎. "
    "gain: offset 맞춘 뒤 저속(~1 m/s) 일정 조향 원선회를 좌우 모두 → 추천 gain 적용.");
}

void YawRatePanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("history_s", sp_hist_->value());
  config.mapSetValue("avg_s", sp_avg_->value());
  config.mapSetValue("min_speed", sp_vmin_->value());
  config.mapSetValue("wheelbase", sp_wb_->value());
  config.mapSetValue("straight_only", cb_straight_->isChecked());
  config.mapSetValue("straight_rad", sp_straight_->value());
  config.mapSetValue("bias_source", cb_src_->currentIndex());
  config.mapSetValue("gain_min_steer", sp_gmin_->value());
  config.mapSetValue("gain_settle_s", sp_settle_->value());
}

void YawRatePanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  float f; bool b; int i;
  if (config.mapGetFloat("history_s", &f)) {sp_hist_->setValue(f);}
  if (config.mapGetFloat("avg_s", &f)) {sp_avg_->setValue(f);}
  if (config.mapGetFloat("min_speed", &f)) {sp_vmin_->setValue(f);}
  if (config.mapGetFloat("wheelbase", &f)) {sp_wb_->setValue(f);}
  if (config.mapGetBool("straight_only", &b)) {cb_straight_->setChecked(b);}
  if (config.mapGetFloat("straight_rad", &f)) {sp_straight_->setValue(f);}
  if (config.mapGetInt("bias_source", &i)) {cb_src_->setCurrentIndex(i);}
  if (config.mapGetFloat("gain_min_steer", &f)) {sp_gmin_->setValue(f);}
  if (config.mapGetFloat("gain_settle_s", &f)) {sp_settle_->setValue(f);}
}

}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::YawRatePanel, rviz_common::Panel)
