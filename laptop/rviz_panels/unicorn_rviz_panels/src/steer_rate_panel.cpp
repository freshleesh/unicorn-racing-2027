#include "steer_rate_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <QtCharts/QChart>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include "esc_stop.hpp"

using namespace QtCharts;

namespace unicorn_rviz_panels
{

static constexpr double kLeadIn = 1.5;  // s straight before the first step (reach speed)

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

static double stampSec(const builtin_interfaces::msg::Time & t) {return t.sec + 1e-9 * t.nanosec;}

SteerRatePanel::SteerRatePanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * gb = new QGroupBox("조향 속도 테스트 (일정 속도 + 조향 스텝, IMU yaw rate로 응답 측정)");
  auto * g = new QGridLayout(gb);
  sp_v_ = spin(0.5, 3.0, 1.0, 0.1, 1, " m/s");
  sp_amp_ = spin(0.05, 0.35, 0.25, 0.01, 2, " rad");
  sp_hold_ = spin(0.6, 3.0, 1.2, 0.1, 1, " s");
  sp_n_ = new QSpinBox;
  sp_n_->setRange(2, 20);
  sp_n_->setValue(6);
  sp_wb_ = spin(0.1, 1.0, 0.33, 0.005, 3, " m");
  cb_pattern_ = new QComboBox;
  cb_pattern_->addItems({"+A ↔ −A 교대 (Δ = 2A, 슬라럼)", "0 → +A → 0 → −A … (Δ = A)"});
  cb_imu_ = new QComboBox;
  cb_imu_->addItem("Mid-360 IMU (200 Hz)", "/livox/imu");
  cb_imu_->addItem("MicroStrain raw (100 Hz)", "/microstrain/imu/data_raw");
  btn_start_ = new QPushButton("테스트 START");
  btn_start_->setMinimumHeight(34);
  btn_start_->setStyleSheet("QPushButton{background:#2e7d32;color:white;font-weight:bold}");
  btn_stop_ = new QPushButton("STOP (Esc)");
  btn_stop_->setMinimumHeight(34);
  btn_stop_->setStyleSheet("QPushButton{background:#c62828;color:white;font-weight:bold}");
  lbl_state_ = new QLabel("대기");
  lbl_state_->setTextFormat(Qt::RichText);
  lbl_state_->setWordWrap(true);
  g->addWidget(new QLabel("속도"), 0, 0); g->addWidget(sp_v_, 0, 1);
  g->addWidget(new QLabel("진폭 A"), 0, 2); g->addWidget(sp_amp_, 0, 3);
  g->addWidget(new QLabel("유지 시간"), 1, 0); g->addWidget(sp_hold_, 1, 1);
  g->addWidget(new QLabel("스텝 수"), 1, 2); g->addWidget(sp_n_, 1, 3);
  g->addWidget(new QLabel("패턴"), 2, 0); g->addWidget(cb_pattern_, 2, 1, 1, 3);
  g->addWidget(new QLabel("IMU"), 3, 0); g->addWidget(cb_imu_, 3, 1);
  g->addWidget(new QLabel("휠베이스 L"), 3, 2); g->addWidget(sp_wb_, 3, 3);
  auto * hb = new QHBoxLayout;
  hb->addWidget(btn_start_);
  hb->addWidget(btn_stop_);
  g->addLayout(hb, 4, 0, 1, 4);
  g->addWidget(lbl_state_, 5, 0, 1, 4);

  auto * chart = new QChart;
  chart->legend()->setAlignment(Qt::AlignBottom);
  chart->setMargins(QMargins(2, 2, 2, 2));
  s_cmd_ = new QLineSeries; s_cmd_->setName("명령 (cmd_gate 출력)");
  s_cmd_->setPen(QPen(QColor(120, 120, 120), 1.5, Qt::DashLine));
  s_act_ = new QLineSeries; s_act_->setName("실제 (yaw rate 기반)");
  s_act_->setPen(QPen(QColor(220, 60, 50), 1.5));
  chart->addSeries(s_cmd_);
  chart->addSeries(s_act_);
  ax_x_ = new QValueAxis; ax_x_->setTitleText("t [s]"); ax_x_->setLabelFormat("%.1f");
  ax_y_ = new QValueAxis; ax_y_->setTitleText("조향각 [rad]"); ax_y_->setRange(-0.4, 0.4);
  chart->addAxis(ax_x_, Qt::AlignBottom);
  chart->addAxis(ax_y_, Qt::AlignLeft);
  for (auto * s : {s_cmd_, s_act_}) {s->attachAxis(ax_x_); s->attachAxis(ax_y_);}
  view_ = new QChartView(chart);
  view_->setRenderHint(QPainter::Antialiasing);
  view_->setMinimumHeight(220);

  table_ = new QTableWidget(0, 7);
  table_->setHorizontalHeaderLabels({"방향", "Δ명령", "Δ실제", "지연", "10-90%", "평균 속도", "최대"});
  table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  table_->verticalHeader()->setVisible(false);
  table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table_->setMinimumHeight(140);

  lbl_summary_ = new QLabel;
  lbl_summary_->setTextFormat(Qt::RichText);
  lbl_summary_->setWordWrap(true);
  auto * note = new QLabel(
    "<span style='color:gray'>실제 조향각은 yaw rate에서 역산하므로 차량 yaw 응답(타이어) 지연이 섞임 → "
    "측정 속도는 서보 속도의 하한, 지연은 상한. 속도를 바꿔(예: 1.0 / 1.5 m/s) 결과가 비슷하면 서보가 지배적. "
    "공간: 슬라럼 폭 수 m, 길이 v × 스텝 수 × 유지 시간.</span>");
  note->setWordWrap(true);
  note->setTextFormat(Qt::RichText);

  auto * lay = new QVBoxLayout(this);
  lay->addWidget(gb);
  lay->addWidget(view_, 1);
  lay->addWidget(table_);
  lay->addWidget(lbl_summary_);
  lay->addWidget(note);

  connect(btn_start_, &QPushButton::clicked, this, &SteerRatePanel::startTest);
  connect(btn_stop_, &QPushButton::clicked, this, [this]() {stopTest();});
  connect(cb_imu_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {subscribeImu();});
  esc_id_ = EscStop::instance().add([this]() {if (running_) {stopTest("Esc");}});
  timer_ = new QTimer(this);
  timer_->setTimerType(Qt::PreciseTimer);
  connect(timer_, &QTimer::timeout, this, &SteerRatePanel::tick);
}

SteerRatePanel::~SteerRatePanel()
{
  EscStop::instance().remove(esc_id_);
  timer_->stop();
}

double SteerRatePanel::now() const
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void SteerRatePanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  fast_ = std::make_unique<FastNode>(this, "unicorn_steer_rate_rec");
  drive_pub_ = node_->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive", 10);
  cmd_sub_ = fast_->node()->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
    "/vesc/ackermann_cmd", FastNode::qos(),
    [this](ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr m) {
      if (recording_) {cmd_.push_back({stampSec(m->header.stamp), m->drive.steering_angle});}
    });
  odom_sub_ = fast_->node()->create_subscription<nav_msgs::msg::Odometry>(
    "/vesc/odom", FastNode::qos(), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      v_meas_ = m->twist.twist.linear.x; t_odom_ = now();
    });
  subscribeImu();
  timer_->start(20);
}

void SteerRatePanel::subscribeImu()
{
  if (!fast_) {return;}
  const std::string topic = cb_imu_->currentData().toString().toStdString();
  imu_sub_ = fast_->node()->create_subscription<sensor_msgs::msg::Imu>(
    topic, FastNode::qos(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
      t_imu_ = now();
      // both IMUs are mounted level: body z is up, + = turning left
      if (recording_ && std::fabs(v_meas_) > 0.3) {
        act_.push_back({stampSec(m->header.stamp),
            std::atan(m->angular_velocity.z * sp_wb_->value() / v_meas_)});
      }
    });
}

void SteerRatePanel::publishDrive(double v, double delta)
{
  ackermann_msgs::msg::AckermannDriveStamped m;
  m.header.stamp = node_->now();
  m.header.frame_id = "base_link";
  m.drive.speed = static_cast<float>(v);
  m.drive.steering_angle = static_cast<float>(delta);
  drive_pub_->publish(m);
}

void SteerRatePanel::startTest()
{
  if (running_) {return;}
  if (now() - t_odom_ > 0.5 || now() - t_imu_ > 0.5) {
    lbl_state_->setText("<span style='color:#c62828'>/vesc/odom 또는 IMU 데이터 없음 — low_level 확인</span>");
    return;
  }
  const double a = sp_amp_->value();
  plan_.clear();
  for (int i = 0; i < sp_n_->value(); ++i) {
    if (cb_pattern_->currentIndex() == 0) {plan_.push_back(i % 2 == 0 ? +a : -a);}
    else {const int k = i % 4; plan_.push_back(k == 0 ? +a : (k == 2 ? -a : 0.0));}
  }
  cmd_.clear(); act_.clear(); results_.clear();
  table_->setRowCount(0);
  s_cmd_->clear(); s_act_->clear();
  lbl_summary_->clear();
  t_start_ = now();
  running_ = recording_ = true;
  stop_burst_ = 0;
  btn_start_->setEnabled(false);
}

void SteerRatePanel::stopTest(const QString & why)
{
  const bool was = running_;
  running_ = false;
  recording_ = false;
  stop_burst_ = 25;
  if (drive_pub_) {publishDrive(0.0, 0.0);}
  btn_start_->setEnabled(true);
  if (was) {
    analyze();
    lbl_state_->setText(QString("<b>%1</b> — 스텝 %2개 분석").arg(why).arg(results_.size()));
  }
}

void SteerRatePanel::tick()
{
  if (!drive_pub_) {return;}
  if (!running_) {
    if (stop_burst_ > 0) {--stop_burst_; publishDrive(0.0, 0.0);}
    return;
  }
  const double t = now();
  if (t - t_odom_ > 0.5 || t - t_imu_ > 0.5) {stopTest("센서 끊김으로 중단"); return;}
  const double el = t - t_start_;
  const double hold = sp_hold_->value();
  double delta = 0.0;
  QString phase;
  if (el < kLeadIn) {
    phase = "가속 (직진)";
  } else {
    const size_t i = static_cast<size_t>((el - kLeadIn) / hold);
    if (i >= plan_.size()) {stopTest("완료"); return;}
    delta = plan_[i];
    phase = QString("스텝 %1/%2: %3 rad").arg(i + 1).arg(plan_.size()).arg(delta, 0, 'f', 2);
  }
  publishDrive(sp_v_->value(), delta);
  lbl_state_->setText(QString("<span style='color:#2e7d32'><b>주행 중</b></span> %1 &nbsp; v %2 m/s")
    .arg(phase).arg(v_meas_, 0, 'f', 2));
}

void SteerRatePanel::analyze()
{
  if (cmd_.size() < 10 || act_.size() < 20) {lbl_summary_->setText("데이터 부족"); return;}
  std::sort(cmd_.begin(), cmd_.end(), [](auto & a, auto & b) {return a.t < b.t;});
  std::sort(act_.begin(), act_.end(), [](auto & a, auto & b) {return a.t < b.t;});
  const double t_ref = std::min(cmd_.front().t, act_.front().t);

  // chart
  QVector<QPointF> pc, pa;
  for (const auto & c : cmd_) {pc.append(QPointF(c.t - t_ref, c.v));}
  for (const auto & a : act_) {pa.append(QPointF(a.t - t_ref, a.v));}
  s_cmd_->replace(pc);
  s_act_->replace(pa);
  ax_x_->setRange(0, std::max(cmd_.back().t, act_.back().t) - t_ref);
  double ym = 0.1;
  for (const auto & a : act_) {ym = std::max(ym, std::fabs(a.v));}
  for (const auto & c : cmd_) {ym = std::max(ym, std::fabs(c.v));}
  ax_y_->setRange(-ym * 1.15, ym * 1.15);

  // steps from the car-side command stream
  struct Change {double t, from, to;};
  std::vector<Change> ch;
  for (size_t i = 1; i < cmd_.size(); ++i) {
    if (std::fabs(cmd_[i].v - cmd_[i - 1].v) > 0.02) {ch.push_back({cmd_[i].t, cmd_[i - 1].v, cmd_[i].v});}
  }
  const double hold = sp_hold_->value();
  results_.clear();
  table_->setRowCount(0);
  for (size_t j = 0; j < ch.size(); ++j) {
    const double t_end = j + 1 < ch.size() ? ch[j + 1].t : cmd_.back().t;
    if (t_end - ch[j].t < 0.6 * hold) {continue;}  // e.g. the final return to 0 while stopping
    const auto r = analyzeStep(act_, ch[j].t, t_end, ch[j].from, ch[j].to);
    results_.push_back(r);
    const int row = table_->rowCount();
    table_->insertRow(row);
    auto cell = [&](int c, const QString & s) {table_->setItem(row, c, new QTableWidgetItem(s));};
    cell(0, r.cmd_to > r.cmd_from ? "→ 왼쪽" : "→ 오른쪽");
    cell(1, QString::number(r.cmd_to - r.cmd_from, 'f', 2));
    if (!r.valid) {cell(2, QString::fromUtf8(r.why)); continue;}
    cell(2, QString::number(r.act_to - r.act_from, 'f', 3));
    cell(3, QString::number(r.delay * 1e3, 'f', 0) + " ms");
    cell(4, QString::number(r.rise * 1e3, 'f', 0) + " ms");
    cell(5, QString("%1 (%2°/s)").arg(r.rate_avg, 0, 'f', 2).arg(r.rate_avg * 180 / M_PI, 0, 'f', 0));
    cell(6, QString::number(r.rate_peak, 'f', 2));
  }

  auto summary = [&](int dir) {  // 0 all, +1 toward left, -1 toward right
      std::vector<double> d, rs, ra, rp;
      for (const auto & r : results_) {
        if (!r.valid) {continue;}
        const int sd = r.cmd_to > r.cmd_from ? 1 : -1;
        if (dir && sd != dir) {continue;}
        d.push_back(r.delay); rs.push_back(r.rise); ra.push_back(r.rate_avg); rp.push_back(r.rate_peak);
      }
      if (d.empty()) {return QString("--");}
      return QString("지연 <b>%1 ms</b>, 10-90% %2 ms, 평균 속도 <b>%3 rad/s (%4°/s)</b>, 최대 %5 rad/s (%6스텝)")
        .arg(median(d) * 1e3, 0, 'f', 0).arg(median(rs) * 1e3, 0, 'f', 0)
        .arg(median(ra), 0, 'f', 2).arg(median(ra) * 180 / M_PI, 0, 'f', 0)
        .arg(median(rp), 0, 'f', 2).arg(d.size());
    };
  lbl_summary_->setText(QString("<b>전체 (중앙값)</b>: %1<br>왼쪽으로: %2<br>오른쪽으로: %3")
    .arg(summary(0), summary(+1), summary(-1)));
}

void SteerRatePanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("speed", sp_v_->value());
  config.mapSetValue("amp", sp_amp_->value());
  config.mapSetValue("hold", sp_hold_->value());
  config.mapSetValue("steps", sp_n_->value());
  config.mapSetValue("pattern", cb_pattern_->currentIndex());
  config.mapSetValue("imu", cb_imu_->currentIndex());
  config.mapSetValue("wheelbase", sp_wb_->value());
}

void SteerRatePanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  float f; int i;
  if (config.mapGetFloat("speed", &f)) {sp_v_->setValue(f);}
  if (config.mapGetFloat("amp", &f)) {sp_amp_->setValue(f);}
  if (config.mapGetFloat("hold", &f)) {sp_hold_->setValue(f);}
  if (config.mapGetInt("steps", &i)) {sp_n_->setValue(i);}
  if (config.mapGetInt("pattern", &i)) {cb_pattern_->setCurrentIndex(i);}
  if (config.mapGetInt("imu", &i)) {cb_imu_->setCurrentIndex(i);}
  if (config.mapGetFloat("wheelbase", &f)) {sp_wb_->setValue(f);}
}

}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::SteerRatePanel, rviz_common::Panel)
