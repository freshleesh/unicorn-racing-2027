#include "steer_limit_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <QtCharts/QChart>
#include <QtCharts/QLegendMarker>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include "esc_stop.hpp"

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

static QString deg(double r) {return QString::number(r * 180.0 / M_PI, 'f', 1) + "°";}

SteerLimitPanel::SteerLimitPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  // --- 1. limits ---
  auto * gb_lim = new QGroupBox("현재 명령 한계 (+ = 왼쪽)");
  auto * lim_lay = new QVBoxLayout(gb_lim);
  lbl_limits_ = new QLabel("파라미터 읽는 중...");
  lbl_limits_->setTextFormat(Qt::RichText);
  auto * btn_read = new QPushButton("다시 읽기");
  lim_lay->addWidget(lbl_limits_);
  lim_lay->addWidget(btn_read, 0, Qt::AlignLeft);

  // --- 2. sweep test ---
  auto * gb_test = new QGroupBox("스윕 테스트 (원선회, IMU yaw rate로 실제 조향각 측정)");
  auto * tg = new QGridLayout(gb_test);
  sp_v_ = spin(0.3, 3.0, 1.0, 0.1, 1, " m/s");
  ed_steps_ = new QLineEdit("0.10, 0.15, 0.20, 0.25, 0.30, 0.33, 0.36");
  ed_steps_->setToolTip("한쪽 기준 조향 명령 크기 [rad]. 좌/우 각각 이 순서로 돎. "
                        "명령 한계보다 큰 값은 cmd_gate/서보에서 잘림 (표에 '보낸 값'으로 표시)");
  sp_settle_ = spin(0.5, 5.0, 1.5, 0.25, 2, " s");
  sp_meas_ = spin(0.5, 10.0, 2.0, 0.5, 1, " s");
  sp_wb_ = spin(0.1, 1.0, 0.33, 0.005, 3, " m");
  cb_side_ = new QComboBox;
  cb_side_->addItems({"좌 → 우", "좌만", "우만"});
  btn_start_ = new QPushButton("테스트 START");
  btn_start_->setMinimumHeight(34);
  btn_start_->setStyleSheet("QPushButton{background:#2e7d32;color:white;font-weight:bold}");
  btn_stop_ = new QPushButton("STOP (Esc)");
  btn_stop_->setMinimumHeight(34);
  btn_stop_->setStyleSheet("QPushButton{background:#c62828;color:white;font-weight:bold}");
  lbl_state_ = new QLabel("대기");
  lbl_state_->setTextFormat(Qt::RichText);
  lbl_state_->setWordWrap(true);
  tg->addWidget(new QLabel("속도"), 0, 0); tg->addWidget(sp_v_, 0, 1);
  tg->addWidget(new QLabel("방향"), 0, 2); tg->addWidget(cb_side_, 0, 3);
  tg->addWidget(new QLabel("조향 단계"), 1, 0); tg->addWidget(ed_steps_, 1, 1, 1, 3);
  tg->addWidget(new QLabel("안정 대기"), 2, 0); tg->addWidget(sp_settle_, 2, 1);
  tg->addWidget(new QLabel("측정 시간"), 2, 2); tg->addWidget(sp_meas_, 2, 3);
  tg->addWidget(new QLabel("휠베이스 L"), 3, 0); tg->addWidget(sp_wb_, 3, 1);
  auto * hb = new QHBoxLayout;
  hb->addWidget(btn_start_);
  hb->addWidget(btn_stop_);
  tg->addLayout(hb, 4, 0, 1, 4);
  tg->addWidget(lbl_state_, 5, 0, 1, 4);

  // chart: actual vs sent
  auto * chart = new QChart;
  chart->legend()->setAlignment(Qt::AlignBottom);
  chart->setMargins(QMargins(2, 2, 2, 2));
  s_ideal_ = new QLineSeries; s_ideal_->setName("이상 (실제 = 명령)");
  s_ideal_->setPen(QPen(QColor(150, 150, 150), 1, Qt::DashLine));
  s_ideal_->append(-0.5, -0.5); s_ideal_->append(0.5, 0.5);
  s_gate_l_ = new QLineSeries; s_gate_l_->setName("명령 한계");
  s_gate_r_ = new QLineSeries;
  for (auto * s : {s_gate_l_, s_gate_r_}) {s->setPen(QPen(QColor(230, 140, 0), 1, Qt::DotLine));}
  s_left_ = new QScatterSeries; s_left_->setName("왼쪽"); s_left_->setColor(QColor(40, 120, 220));
  s_right_ = new QScatterSeries; s_right_->setName("오른쪽"); s_right_->setColor(QColor(220, 60, 50));
  for (auto * s : {s_left_, s_right_}) {s->setMarkerSize(9);}
  for (QAbstractSeries * s : std::initializer_list<QAbstractSeries *>{s_ideal_, s_gate_l_, s_gate_r_, s_left_, s_right_}) {
    chart->addSeries(s);
  }
  ax_x_ = new QValueAxis; ax_x_->setTitleText("보낸 조향각 [rad]"); ax_x_->setRange(-0.45, 0.45);
  ax_y_ = new QValueAxis; ax_y_->setTitleText("실제 조향각 [rad]"); ax_y_->setRange(-0.45, 0.45);
  chart->addAxis(ax_x_, Qt::AlignBottom);
  chart->addAxis(ax_y_, Qt::AlignLeft);
  for (QAbstractSeries * s : chart->series()) {s->attachAxis(ax_x_); s->attachAxis(ax_y_);}
  chart->legend()->markers(s_gate_r_).first()->setVisible(false);
  view_ = new QChartView(chart);
  view_->setRenderHint(QPainter::Antialiasing);
  view_->setMinimumHeight(230);

  table_ = new QTableWidget(0, 7);
  table_->setHorizontalHeaderLabels({"방향", "명령", "보낸 값", "서보", "실제", "실제/보냄", "반경"});
  table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  table_->verticalHeader()->setVisible(false);
  table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table_->setMinimumHeight(150);

  lbl_summary_ = new QLabel;
  lbl_summary_->setTextFormat(Qt::RichText);
  lbl_summary_->setWordWrap(true);

  // --- 3. gate limits ---
  auto * gb_gate = new QGroupBox("cmd_gate 좌우 조향 한계");
  auto * gg = new QGridLayout(gb_gate);
  sp_gl_ = spin(0.05, 0.6, 0.31, 0.005, 3, " rad");
  sp_gr_ = spin(0.05, 0.6, 0.31, 0.005, 3, " rad");
  auto * btn_apply = new QPushButton("적용 (실시간)");
  auto * btn_fill = new QPushButton("측정 결과로 채우기");
  btn_fill->setToolTip("각 방향에서 실제 조향각이 더 이상 늘지 않기 직전의 '보낸 값'으로 채움");
  auto * btn_save = new QPushButton("💾 cmd_gate.yaml에 저장");
  lbl_status_ = new QLabel;
  lbl_status_->setWordWrap(true);
  lbl_yaml_ = new QLabel;
  lbl_yaml_->setTextFormat(Qt::RichText);
  gg->addWidget(new QLabel("왼쪽"), 0, 0); gg->addWidget(sp_gl_, 0, 1);
  gg->addWidget(new QLabel("오른쪽"), 0, 2); gg->addWidget(sp_gr_, 0, 3);
  gg->addWidget(btn_fill, 1, 0, 1, 2); gg->addWidget(btn_apply, 1, 2, 1, 2);
  gg->addWidget(btn_save, 2, 0, 1, 4);
  gg->addWidget(lbl_yaml_, 3, 0, 1, 4);
  gg->addWidget(lbl_status_, 4, 0, 1, 4);

  auto * lay = new QVBoxLayout(this);
  lay->addWidget(gb_lim);
  lay->addWidget(gb_test);
  lay->addWidget(view_, 1);
  lay->addWidget(table_);
  lay->addWidget(lbl_summary_);
  lay->addWidget(gb_gate);

  connect(btn_read, &QPushButton::clicked, this, &SteerLimitPanel::readParams);
  connect(btn_start_, &QPushButton::clicked, this, &SteerLimitPanel::startTest);
  connect(btn_stop_, &QPushButton::clicked, this, [this]() {stopTest();});
  connect(btn_apply, &QPushButton::clicked, this, &SteerLimitPanel::applyGate);
  connect(btn_fill, &QPushButton::clicked, this, &SteerLimitPanel::fillFromResults);
  connect(btn_save, &QPushButton::clicked, this, &SteerLimitPanel::saveGate);
  esc_id_ = EscStop::instance().add([this]() {if (running_) {stopTest("Esc");}});

  timer_ = new QTimer(this);
  timer_->setTimerType(Qt::PreciseTimer);
  connect(timer_, &QTimer::timeout, this, &SteerLimitPanel::tick);
  slow_ = new QTimer(this);
  connect(slow_, &QTimer::timeout, this, [this]() {if (!running_) {readParams();} updateLimits();});
}

SteerLimitPanel::~SteerLimitPanel()
{
  EscStop::instance().remove(esc_id_);
  timer_->stop();
  slow_->stop();
}

double SteerLimitPanel::now() const
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void SteerLimitPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  drive_pub_ = node_->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive", 10);
  const auto qos = rclcpp::SensorDataQoS();
  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    "/microstrain/imu/data", qos, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
      w_ = m->angular_velocity.z; t_imu_ = now();
      if (running_ && n_ >= 0 && step_ < plan_.size() && now() - t_step_ >= sp_settle_->value()) {
        sum_w_ += w_; sum_v_ += v_; ++n_;
      }
    });
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/vesc/odom", qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      v_ = m->twist.twist.linear.x; t_odom_ = now();
    });
  mgr_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/unicorn_manager/status", rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::String::ConstSharedPtr m) {
      const auto doc = QJsonDocument::fromJson(QByteArray::fromStdString(m->data));
      if (!doc.isObject()) {return;}
      mgr_ = doc.object(); t_mgr_ = now();
      if (save_pending_) {
        const QString msg = mgr_.value("msg").toString();
        if (msg.startsWith("cmd_gate.yaml") || msg.startsWith("오류")) {
          save_pending_ = false;
          lbl_status_->setStyleSheet(msg.startsWith("오류") ? "color:#c62828;" : "color:#2e7d32;");
          lbl_status_->setText(msg);
        }
      }
    });
  mgr_pub_ = node_->create_publisher<std_msgs::msg::String>("/unicorn_manager/cmd", 10);
  pc_driver_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/vesc/vesc_driver_node");
  pc_ack_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/vesc/ackermann_to_vesc_node");
  pc_gate_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/cmd_gate");
  timer_->start(20);
  slow_->start(2000);
  QTimer::singleShot(1000, this, &SteerLimitPanel::readParams);
}

void SteerLimitPanel::readParams()
{
  auto get = [this](std::shared_ptr<rclcpp::AsyncParametersClient> & c, std::vector<std::string> names,
    std::function<void(const std::vector<rclcpp::Parameter> &)> fn) {
      if (!c || !c->service_is_ready()) {return;}
      c->get_parameters(names, [fn](std::shared_future<std::vector<rclcpp::Parameter>> f) {
          try {fn(f.get());} catch (...) {}
        });
    };
  get(pc_driver_, {"servo_min", "servo_max"}, [this](const auto & ps) {
      servo_min_ = ps.at(0).as_double(); servo_max_ = ps.at(1).as_double(); updateLimits();
    });
  get(pc_ack_, {"steering_angle_to_servo_gain", "steering_angle_to_servo_offset"}, [this](const auto & ps) {
      gain_ = ps.at(0).as_double(); offset_ = ps.at(1).as_double(); updateLimits();
    });
  get(pc_gate_, {"max_steering_left", "max_steering_right"}, [this](const auto & ps) {
      const bool first = std::isnan(gate_l_);
      gate_l_ = ps.at(0).as_double(); gate_r_ = ps.at(1).as_double();
      if (first) {sp_gl_->setValue(gate_l_); sp_gr_->setValue(gate_r_);}
      updateLimits();
    });
}

double SteerLimitPanel::clampChain(double cmd, double * servo) const
{
  double d = cmd;
  if (std::isfinite(gate_l_)) {d = std::max(-gate_r_, std::min(gate_l_, d));}
  if (std::isfinite(gain_) && std::isfinite(offset_)) {
    double s = gain_ * d + offset_;
    if (std::isfinite(servo_min_)) {s = std::max(servo_min_, std::min(servo_max_, s));}
    if (servo) {*servo = s;}
    return (s - offset_) / gain_;
  }
  if (servo) {*servo = NAN;}
  return d;
}

void SteerLimitPanel::updateLimits()
{
  const bool have_servo = std::isfinite(servo_min_) && std::isfinite(gain_);
  QString t;
  if (!std::isfinite(gate_l_)) {
    t += "<span style='color:#c62828'>cmd_gate 파라미터 못 읽음 — low_level 실행 중? "
         "(좌우 한계는 새 cmd_gate부터 지원: low_level 재시작 필요할 수 있음)</span><br>";
  }
  double sl = NAN, sr = NAN;
  if (have_servo) {
    // servo clamp in wheel-angle terms (gain sign decides which servo end is left)
    const double a = (servo_min_ - offset_) / gain_, b = (servo_max_ - offset_) / gain_;
    sl = std::max(a, b); sr = -std::min(a, b);
    t += QString("서보 범위 %1 ~ %2 → 서보 한계: 왼쪽 <b>%3</b> (%4), 오른쪽 <b>%5</b> (%6)<br>")
      .arg(servo_min_, 0, 'f', 4).arg(servo_max_, 0, 'f', 4)
      .arg(sl, 0, 'f', 3).arg(deg(sl)).arg(sr, 0, 'f', 3).arg(deg(sr));
  }
  if (std::isfinite(gate_l_)) {
    t += QString("cmd_gate 한계: 왼쪽 <b>%1</b>, 오른쪽 <b>%2</b><br>").arg(gate_l_, 0, 'f', 3).arg(gate_r_, 0, 'f', 3);
  }
  if (have_servo && std::isfinite(gate_l_)) {
    const double el = std::min(sl, gate_l_), er = std::min(sr, gate_r_);
    t += QString("<b>실제 명령 한계</b>: 왼쪽 <b>%1</b> (%2, %3) &nbsp; 오른쪽 <b>%4</b> (%5, %6)")
      .arg(el, 0, 'f', 3).arg(deg(el)).arg(sl < gate_l_ ? "서보" : "cmd_gate")
      .arg(er, 0, 'f', 3).arg(deg(er)).arg(sr < gate_r_ ? "서보" : "cmd_gate");
    s_gate_l_->replace(QVector<QPointF>{QPointF(el, -0.5), QPointF(el, 0.5)});
    s_gate_r_->replace(QVector<QPointF>{QPointF(-er, -0.5), QPointF(-er, 0.5)});
  }
  lbl_limits_->setText(t);

  // yaml state
  const auto y = mgr_.value("cmd_gate_yaml").toObject();
  if (t_mgr_ < 0 || now() - t_mgr_ > 3.0) {
    lbl_yaml_->setText("<span style='color:gray'>cmd_gate.yaml: 차량 매니저 연결 안 됨</span>");
  } else if (!y.contains("max_steering_left")) {
    lbl_yaml_->setText("<span style='color:gray'>cmd_gate.yaml: 좌우 한계 없음 (max_steering 하나만) — 저장하면 추가됨</span>");
  } else {
    const double yl = y.value("max_steering_left").toDouble(), yr = y.value("max_steering_right").toDouble();
    QString s = QString("cmd_gate.yaml: 왼쪽 <b>%1</b>, 오른쪽 <b>%2</b>").arg(yl, 0, 'f', 3).arg(yr, 0, 'f', 3);
    if (std::isfinite(gate_l_)) {
      s += (std::fabs(yl - gate_l_) < 5e-4 && std::fabs(yr - gate_r_) < 5e-4) ?
        " &nbsp; <span style='color:#2e7d32'>✓ 저장됨</span>" :
        " &nbsp; <span style='color:#e65100'><b>● 저장 안 됨</b></span>";
    }
    lbl_yaml_->setText(s);
  }
}

void SteerLimitPanel::publishDrive(double v, double delta)
{
  ackermann_msgs::msg::AckermannDriveStamped m;
  m.header.stamp = node_->now();
  m.header.frame_id = "base_link";
  m.drive.speed = static_cast<float>(v);
  m.drive.steering_angle = static_cast<float>(delta);
  drive_pub_->publish(m);
}

void SteerLimitPanel::startTest()
{
  if (running_) {return;}
  std::vector<double> mags;
  for (const auto & part : ed_steps_->text().split(',', Qt::SkipEmptyParts)) {
    bool ok = false;
    const double x = part.trimmed().toDouble(&ok);
    if (ok && x > 0.0 && x <= 0.6) {mags.push_back(x);}
  }
  if (mags.empty()) {lbl_state_->setText("<span style='color:#c62828'>조향 단계가 비었음</span>"); return;}
  if (now() - t_odom_ > 0.5 || now() - t_imu_ > 0.5) {
    lbl_state_->setText("<span style='color:#c62828'>/vesc/odom 또는 IMU 데이터 없음 — low_level 확인</span>");
    return;
  }
  plan_.clear();
  const int side = cb_side_->currentIndex();
  if (side == 0 || side == 1) {for (double m : mags) {plan_.push_back(+m);}}
  if (side == 0 || side == 2) {for (double m : mags) {plan_.push_back(-m);}}
  results_.clear();
  table_->setRowCount(0);
  s_left_->clear();
  s_right_->clear();
  lbl_summary_->clear();
  readParams();
  step_ = 0;
  t_step_ = now();
  sum_w_ = sum_v_ = 0; n_ = 0;
  running_ = true;
  stop_burst_ = 0;
  btn_start_->setEnabled(false);
}

void SteerLimitPanel::stopTest(const QString & why)
{
  const bool was = running_;
  running_ = false;
  stop_burst_ = 25;
  if (drive_pub_) {publishDrive(0.0, 0.0);}
  btn_start_->setEnabled(true);
  if (was) {lbl_state_->setText("<b>" + why + "</b> — " + QString::number(results_.size()) + "단계 측정됨");}
}

void SteerLimitPanel::tick()
{
  if (!drive_pub_) {return;}
  if (!running_) {
    if (stop_burst_ > 0) {--stop_burst_; publishDrive(0.0, 0.0);}
    return;
  }
  const double t = now();
  if (t - t_odom_ > 0.5 || t - t_imu_ > 0.5) {stopTest("센서 끊김으로 중단"); return;}
  const double cmd = plan_[step_];
  publishDrive(sp_v_->value(), cmd);

  const double el = t - t_step_;
  const double settle = sp_settle_->value(), meas = sp_meas_->value();
  lbl_state_->setText(QString("<span style='color:#2e7d32'><b>주행 중</b></span> 단계 %1/%2: %3 %4 rad (%5) — %6")
    .arg(step_ + 1).arg(plan_.size()).arg(cmd > 0 ? "왼쪽" : "오른쪽").arg(std::fabs(cmd), 0, 'f', 3)
    .arg(deg(std::fabs(cmd))).arg(el < settle ? "안정 대기" : QString("측정 %1 s").arg(el - settle, 0, 'f', 1)));

  if (el >= settle + meas) {
    Result r;
    r.cmd = cmd;
    r.sent = clampChain(cmd, &r.servo);
    r.v = n_ ? sum_v_ / n_ : 0.0;
    const double w = n_ ? sum_w_ / n_ : 0.0;
    r.valid = n_ > 10 && std::fabs(r.v) > 0.3;
    r.act = r.valid ? std::atan(w * sp_wb_->value() / r.v) : NAN;
    addResult(r);
    ++step_;
    t_step_ = t;
    sum_w_ = sum_v_ = 0; n_ = 0;
    if (step_ >= plan_.size()) {stopTest("완료");}
  }
}

void SteerLimitPanel::addResult(const Result & r)
{
  results_.push_back(r);
  const int row = table_->rowCount();
  table_->insertRow(row);
  auto cell = [&](int c, const QString & s) {table_->setItem(row, c, new QTableWidgetItem(s));};
  cell(0, r.cmd > 0 ? "왼쪽" : "오른쪽");
  cell(1, QString::number(std::fabs(r.cmd), 'f', 3));
  cell(2, QString::number(std::fabs(r.sent), 'f', 3) + (std::fabs(r.sent) < std::fabs(r.cmd) - 1e-4 ? " (잘림)" : ""));
  cell(3, std::isfinite(r.servo) ? QString::number(r.servo, 'f', 4) : "-");
  if (r.valid) {
    cell(4, QString::number(std::fabs(r.act), 'f', 3) + " (" + deg(std::fabs(r.act)) + ")");
    cell(5, std::fabs(r.sent) > 1e-3 ? QString::number(r.act / r.sent, 'f', 3) : "-");
    cell(6, QString::number(sp_wb_->value() / std::tan(std::fabs(r.act)), 'f', 2) + " m");
    (r.cmd > 0 ? s_left_ : s_right_)->append(r.sent, r.act);
  } else {
    cell(4, "속도 부족");
  }
  table_->scrollToBottom();
  updateSummary();
}

void SteerLimitPanel::updateSummary()
{
  QString s;
  for (int side : {+1, -1}) {
    std::vector<Result> rs;
    for (const auto & r : results_) {if (r.valid && (r.cmd > 0) == (side > 0)) {rs.push_back(r);}}
    if (rs.empty()) {continue;}
    std::sort(rs.begin(), rs.end(), [](auto & a, auto & b) {return std::fabs(a.sent) < std::fabs(b.sent);});
    double max_act = 0;
    for (const auto & r : rs) {max_act = std::max(max_act, std::fabs(r.act));}
    // saturation: sent grows but actual barely does
    QString sat;
    for (size_t i = 1; i < rs.size(); ++i) {
      const double ds = std::fabs(rs[i].sent) - std::fabs(rs[i - 1].sent);
      const double da = std::fabs(rs[i].act) - std::fabs(rs[i - 1].act);
      if (ds > 0.01 && da < 0.3 * ds) {
        sat = QString(", <span style='color:#e65100'>보낸 값 %1 이후 실제 조향 안 늘어남 (기구 한계)</span>")
          .arg(std::fabs(rs[i - 1].sent), 0, 'f', 3);
        break;
      }
    }
    s += QString("<b>%1</b>: 최대 실제 %2 rad (%3), 최소 반경 %4 m%5<br>")
      .arg(side > 0 ? "왼쪽" : "오른쪽").arg(max_act, 0, 'f', 3).arg(deg(max_act))
      .arg(sp_wb_->value() / std::tan(max_act), 0, 'f', 2).arg(sat);
  }
  lbl_summary_->setText(s);
}

void SteerLimitPanel::fillFromResults()
{
  for (int side : {+1, -1}) {
    std::vector<Result> rs;
    for (const auto & r : results_) {if (r.valid && (r.cmd > 0) == (side > 0)) {rs.push_back(r);}}
    if (rs.size() < 2) {continue;}
    std::sort(rs.begin(), rs.end(), [](auto & a, auto & b) {return std::fabs(a.sent) < std::fabs(b.sent);});
    double lim = std::fabs(rs.back().sent);  // no saturation seen -> largest tested
    for (size_t i = 1; i < rs.size(); ++i) {
      const double ds = std::fabs(rs[i].sent) - std::fabs(rs[i - 1].sent);
      const double da = std::fabs(rs[i].act) - std::fabs(rs[i - 1].act);
      if (ds > 0.01 && da < 0.3 * ds) {lim = std::fabs(rs[i - 1].sent); break;}
    }
    (side > 0 ? sp_gl_ : sp_gr_)->setValue(lim);
  }
  lbl_status_->setStyleSheet("color: gray;");
  lbl_status_->setText("측정 결과로 채움 — '적용'을 눌러야 차량에 반영");
}

void SteerLimitPanel::setParams(const std::string & node_name, const std::vector<rclcpp::Parameter> & ps,
  const QString & what)
{
  (void)node_name;
  if (!pc_gate_ || !pc_gate_->service_is_ready()) {
    lbl_status_->setStyleSheet("color:#c62828;");
    lbl_status_->setText("/cmd_gate 파라미터 서비스 없음");
    return;
  }
  pc_gate_->set_parameters(ps, [this, what](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
      QString err;
      try {
        for (const auto & r : f.get()) {if (!r.successful) {err = QString::fromStdString(r.reason);}}
      } catch (const std::exception & e) {err = e.what();}
      if (err.isEmpty() && f.get().size() == 2) {
        lbl_status_->setStyleSheet("color:#2e7d32;");
        lbl_status_->setText(what + " 적용됨");
        readParams();
      } else {
        lbl_status_->setStyleSheet("color:#c62828;");
        lbl_status_->setText(what + " 실패: " + (err.isEmpty() ? QString("cmd_gate가 좌우 한계를 모름 — low_level 재시작 필요") : err));
      }
    });
}

void SteerLimitPanel::applyGate()
{
  setParams("/cmd_gate", {{"max_steering_left", sp_gl_->value()}, {"max_steering_right", sp_gr_->value()}},
    QString("cmd_gate 왼쪽 %1 / 오른쪽 %2").arg(sp_gl_->value(), 0, 'f', 3).arg(sp_gr_->value(), 0, 'f', 3));
}

void SteerLimitPanel::saveGate()
{
  if (!std::isfinite(gate_l_)) {lbl_status_->setText("cmd_gate 값 못 읽음"); return;}
  QJsonObject args{{"max_steering_left", gate_l_}, {"max_steering_right", gate_r_}};
  QJsonObject c{{"op", "save_cmd_gate"}, {"profile", ""}, {"args", args}};
  std_msgs::msg::String m;
  m.data = QJsonDocument(c).toJson(QJsonDocument::Compact).toStdString();
  mgr_pub_->publish(m);
  save_pending_ = true;
  lbl_status_->setStyleSheet("color: gray;");
  lbl_status_->setText(QString("저장 요청 (차량 현재값): 왼쪽 %1, 오른쪽 %2 ...").arg(gate_l_, 0, 'f', 3).arg(gate_r_, 0, 'f', 3));
}

void SteerLimitPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("speed", sp_v_->value());
  config.mapSetValue("steps", ed_steps_->text());
  config.mapSetValue("settle_s", sp_settle_->value());
  config.mapSetValue("measure_s", sp_meas_->value());
  config.mapSetValue("wheelbase", sp_wb_->value());
  config.mapSetValue("side", cb_side_->currentIndex());
}

void SteerLimitPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  float f; QString s; int i;
  if (config.mapGetFloat("speed", &f)) {sp_v_->setValue(f);}
  if (config.mapGetString("steps", &s)) {ed_steps_->setText(s);}
  if (config.mapGetFloat("settle_s", &f)) {sp_settle_->setValue(f);}
  if (config.mapGetFloat("measure_s", &f)) {sp_meas_->setValue(f);}
  if (config.mapGetFloat("wheelbase", &f)) {sp_wb_->setValue(f);}
  if (config.mapGetInt("side", &i)) {cb_side_->setCurrentIndex(i);}
}

}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::SteerLimitPanel, rviz_common::Panel)
