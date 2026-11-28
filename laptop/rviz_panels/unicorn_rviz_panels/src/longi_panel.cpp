#include "longi_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>

#include <QComboBox>
#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFormLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRandomGenerator>
#include <QSpinBox>
#include <QTabBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>
#include <QtCharts/QChart>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include "esc_stop.hpp"

using namespace QtCharts;
using namespace unicorn_rviz_panels::longi;

namespace unicorn_rviz_panels
{

static constexpr double kG = 9.80665;
static const char * kTestName[] = {"speed_cal", "accel", "brake", "reverse", "current_map", "coastdown", "latency"};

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
static double st(const builtin_interfaces::msg::Time & t) {return t.sec + 1e-9 * t.nanosec;}
static std::vector<double> parseList(const QString & s)
{
  std::vector<double> out;
  for (const auto & p : s.split(',', Qt::SkipEmptyParts)) {
    bool ok = false;
    const double x = p.trimmed().toDouble(&ok);
    if (ok) {out.push_back(x);}
  }
  return out;
}
static QString f(double v, int d = 2) {return std::isfinite(v) ? QString::number(v, 'f', d) : QString("--");}

// ======================================================================== UI
LongiPanel::LongiPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * warn = new QLabel("⚠ 긴 직선, 주변 사람 없음. 모터를 직접(전류/제동) 제어함. "
                           "<b>Esc / STOP</b> 즉시 해제(→ 속도 0), 링크 끊기면 0.25 s 뒤 차량이 속도 0으로 복귀. "
                           "차량 쪽 속도 상한(cap)을 넘으면 차량이 자동 제동.");
  warn->setWordWrap(true);
  warn->setTextFormat(Qt::RichText);
  warn->setStyleSheet("background:#fff3e0; color:#5d4037; padding:4px; border-radius:3px;");

  // common
  auto * gb = new QGroupBox("공통");
  auto * cg = new QGridLayout(gb);
  cb_imu_ = new QComboBox;
  cb_imu_->addItem("MicroStrain raw (100 Hz, 뒤로 장착: x 반전)", "/microstrain/imu/data_raw");
  cb_imu_->addItem("Mid-360 IMU (200 Hz, 단위 g)", "/livox/imu");
  sp_mass_ = spin(0.5, 20.0, 3.8, 0.1, 2, " kg");
  sp_mass_->setToolTip("차량 실측 질량 (타력 감속 Cr0/Cr2 계산에 사용)");
  sp_dist_ = spin(2.0, 1000.0, 15.0, 5.0, 0, " m");
  sp_dist_->setToolTip("정지까지 포함한 총 거리. 주행거리(휠속도 적분과 위치추정 중 큰 값) + 반응 0.25 s + 4 m/s² 제동거리가 "
                        "이 값을 넘기 전에 제동 시작");
  sp_stop_brake_ = spin(5.0, 100.0, 30.0, 5.0, 0, " A");
  sp_erpm_gain_ = spin(1000, 20000, 7200, 10, 1, "");
  sp_erpm_off_ = spin(-2000, 2000, 0, 10, 1, "");
  cg->addWidget(new QLabel("IMU"), 0, 0); cg->addWidget(cb_imu_, 0, 1, 1, 3);
  cg->addWidget(new QLabel("질량"), 1, 0); cg->addWidget(sp_mass_, 1, 1);
  cg->addWidget(new QLabel("거리 제한 (정지 포함)"), 1, 2); cg->addWidget(sp_dist_, 1, 3);
  cg->addWidget(new QLabel("정지 제동"), 2, 0); cg->addWidget(sp_stop_brake_, 2, 1);
  cg->addWidget(new QLabel("휠속도 변환 ERPM/(m/s), offset"), 3, 0, 1, 2);
  auto * eh = new QHBoxLayout; eh->addWidget(sp_erpm_gain_); eh->addWidget(sp_erpm_off_);
  cg->addLayout(eh, 3, 2, 1, 2);

  // tabs
  tabs_ = new QTabWidget;
  auto addTab = [&](Test t, const QString & title, QWidget * settings, const QString & how) {
      auto * w = new QWidget;
      auto * l = new QVBoxLayout(w);
      auto * h = new QLabel("<span style='color:gray'>" + how + "</span>");
      h->setWordWrap(true);
      h->setTextFormat(Qt::RichText);
      l->addWidget(h);
      if (settings) {l->addWidget(settings);}
      lbl_res_[t] = new QLabel("결과 없음");
      lbl_res_[t]->setTextFormat(Qt::RichText);
      lbl_res_[t]->setWordWrap(true);
      lbl_res_[t]->setTextInteractionFlags(Qt::TextSelectableByMouse);
      l->addWidget(lbl_res_[t]);
      l->addStretch(1);
      tabs_->addTab(w, title);
    };
  auto form = [](std::initializer_list<std::pair<const char *, QWidget *>> rows) {
      auto * w = new QWidget;
      auto * fl = new QFormLayout(w);
      fl->setContentsMargins(0, 0, 0, 0);
      for (auto & r : rows) {fl->addRow(r.first, r.second);}
      return w;
    };
  ed_speeds_ = new QLineEdit("1.0, 1.5, 2.0, 2.5, 3.0");
  sp_spd_settle_ = spin(0.5, 5, 1.5, 0.5, 1, " s");
  sp_spd_meas_ = spin(0.5, 10, 2.0, 0.5, 1, " s");
  auto * erpm_box = new QWidget;
  {
    auto * l = new QVBoxLayout(erpm_box);
    l->setContentsMargins(0, 0, 0, 0);
    l->addWidget(form({{"속도 [m/s]", ed_speeds_}, {"안정", sp_spd_settle_}, {"측정", sp_spd_meas_}}));
    btn_erpm_apply_ = new QPushButton("결과를 차량에 적용 (실시간 + vesc.yaml 저장)");
    btn_erpm_apply_->setEnabled(false);
    lbl_erpm_apply_ = new QLabel;
    lbl_erpm_apply_->setWordWrap(true);
    lbl_erpm_apply_->setTextFormat(Qt::RichText);
    l->addWidget(btn_erpm_apply_);
    l->addWidget(lbl_erpm_apply_);
    connect(btn_erpm_apply_, &QPushButton::clicked, this, &LongiPanel::applyErpm);
  }
  addTab(SPEED, "1 ERPM", erpm_box,
    "speed_to_erpm_gain/offset: 여러 일정 속도로 직진하며 ERPM과 위치추정 속도를 기록 → 직선 피팅 (ERPM = gain·v + offset). "
    "거리 ≈ Σ v·(안정+측정).");
  sp_acc_i_ = spin(5, 120, 100, 5, 0, " A");
  sp_acc_cap_ = spin(1, 40, 5, 0.5, 1, " m/s");
  addTab(ACCEL, "2 가속", form({{"전 스로틀 전류", sp_acc_i_}, {"속도 상한 (차량 cap)", sp_acc_cap_}}),
    "정지 → 전 스로틀로 cap/거리 제한까지 가속, 3회. 바퀴 슬립(휠속도 > 위치추정 ×1.1) 제외, 속도 구간별 IMU ax p95 "
    "→ ax_max_machines, a_max(저속 평탄), v_switch(a = a_max·v_switch/v 피팅), v_max(가속이 0으로 수렴한 속도).");
  sp_brk_v_ = spin(1, 40, 4, 0.5, 1, " m/s");
  sp_brk_i_ = spin(5, 150, 60, 5, 0, " A");
  addTab(BRAKE, "3 제동", form({{"제동 시작 속도", sp_brk_v_}, {"전제동 전류", sp_brk_i_}}),
    "가속 탭의 전 스로틀 전류로 목표 속도까지 → 전제동으로 정지, 3회. 바퀴 잠김(휠속도 < 위치추정 ×0.7) 제외, 속도 구간별 감속 p95 → b_ax_max_machines.");
  sp_rev_i_ = spin(5, 100, 40, 5, 0, " A");
  sp_rev_cap_ = spin(0.5, 40, 3, 0.5, 1, " m/s");
  sp_rev_t_ = spin(1, 60, 4, 0.5, 1, " s");
  addTab(REVERSE, "4 후진", form({{"후진 전류", sp_rev_i_}, {"속도 상한", sp_rev_cap_}, {"시간", sp_rev_t_}}),
    "후진 전 스로틀 → 위치추정 속도의 최소값(가장 빠른 후진) = v_min. 가속이 0으로 수렴했으면 '도달'.");
  ed_cur_drive_ = new QLineEdit("5, 10, 15, 20, 30, 40");
  ed_cur_brake_ = new QLineEdit("5, 10, 15, 20, 30, 40");
  sp_cur_step_ = spin(0.5, 5, 1.5, 0.25, 2, " s");
  sp_cur_cap_ = spin(1, 40, 4, 0.5, 1, " m/s");
  addTab(CURMAP, "5 전류맵", form({{"구동 전류 [A]", ed_cur_drive_}, {"제동 전류 [A]", ed_cur_brake_},
    {"단계 시간", sp_cur_step_}, {"속도 상한", sp_cur_cap_}}),
    "구동 전류 I_k, 제동 전류 B_k를 번갈아 단계별 인가 → 전류 대비 IMU ax를 속도 구간별로 기록 (각 단계 처음 0.25 s 제외). "
    "속도가 상한 70%를 넘으면 단계 전에 제동으로 감속.");
  sp_coast_v0_ = spin(1, 40, 4, 0.5, 1, " m/s");
  sp_coast_vend_ = spin(0.2, 3, 0.6, 0.1, 1, " m/s");
  addTab(COAST, "6 타력", form({{"시작 속도", sp_coast_v0_}, {"끝 속도", sp_coast_vend_}}),
    "가속 탭의 전 스로틀 전류로 시작 속도까지 → 모터 전류 0(타력) → 감속 곡선. m·a = −(Cr0 + Cr2·v²) 피팅. 질량 입력 필수. "
    "바닥 기울기 영향 상쇄하려면 반대 방향으로도 같은 횟수.");
  sp_lat_v_ = spin(0.5, 10, 1.5, 0.1, 1, " m/s");
  sp_lat_di_ = spin(2, 50, 15, 1, 0, " A");
  sp_lat_n_ = new QSpinBox; sp_lat_n_->setRange(1, 30); sp_lat_n_->setValue(10);
  addTab(LATENCY, "7 지연", form({{"정속", sp_lat_v_}, {"전류 스텝 ΔI", sp_lat_di_}, {"스텝 수", sp_lat_n_}}),
    "정속 주행 중 전류 스텝(유지 전류 + ΔI) → 명령 시각(차량에서 VESC로 보낸 시각)부터 VESC current_motor, IMU ax가 "
    "변하기 시작한 시각까지. current_motor는 50 Hz라 스텝 시작을 0~19 ms 무작위로 흔들어 양자화 오차를 평균냄 (스텝 10개 이상 권장).");
  // summary tab
  {
    auto * w = new QWidget;
    auto * l = new QVBoxLayout(w);
    tbl_sum_ = new QTableWidget(0, 3);
    tbl_sum_->setHorizontalHeaderLabels({"파라미터", "값", "비고"});
    tbl_sum_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    tbl_sum_->verticalHeader()->setVisible(false);
    tbl_sum_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    yaml_ = new QPlainTextEdit;
    yaml_->setReadOnly(true);
    yaml_->setStyleSheet("font-family: monospace; font-size: 8pt;");
    l->addWidget(tbl_sum_, 1);
    l->addWidget(new QLabel("YAML (복사해서 사용):"));
    l->addWidget(yaml_, 1);
    tabs_->addTab(w, "결과");
  }

  btn_start_ = new QPushButton("런 START");
  btn_start_->setMinimumHeight(34);
  btn_start_->setStyleSheet("QPushButton{background:#2e7d32;color:white;font-weight:bold}");
  btn_stop_ = new QPushButton("STOP (Esc)");
  btn_stop_->setMinimumHeight(34);
  btn_stop_->setStyleSheet("QPushButton{background:#c62828;color:white;font-weight:bold}");
  btn_clear_ = new QPushButton("이 테스트 데이터 지우기");
  lbl_state_ = new QLabel("대기");
  lbl_state_->setTextFormat(Qt::RichText);
  lbl_state_->setWordWrap(true);
  lbl_runs_ = new QLabel;
  auto * hb = new QHBoxLayout;
  hb->addWidget(btn_start_, 2);
  hb->addWidget(btn_stop_, 2);
  hb->addWidget(btn_clear_, 1);

  tbl_map_ = new QTableWidget(0, 0);
  tbl_map_->verticalHeader()->setVisible(true);
  tbl_map_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  tbl_map_->setMinimumHeight(120);

  auto * chart = new QChart;
  chart->legend()->setAlignment(Qt::AlignBottom);
  chart->setMargins(QMargins(2, 2, 2, 2));
  s_vloc_ = new QLineSeries; s_vloc_->setName("v 위치추정 [m/s]"); s_vloc_->setPen(QPen(QColor(40, 120, 220), 2));
  s_vwheel_ = new QLineSeries; s_vwheel_->setName("v 휠 [m/s]"); s_vwheel_->setPen(QPen(QColor(120, 120, 120), 1, Qt::DashLine));
  s_ax_ = new QLineSeries; s_ax_->setName("ax [m/s²]"); s_ax_->setPen(QPen(QColor(220, 60, 50), 1.2));
  s_cur_ = new QLineSeries; s_cur_->setName("전류/10 [A]"); s_cur_->setPen(QPen(QColor(46, 125, 50), 1.2));
  for (auto * s : {s_vloc_, s_vwheel_, s_ax_, s_cur_}) {chart->addSeries(s);}
  ax_x_ = new QValueAxis; ax_x_->setTitleText("t [s]");
  ax_y_ = new QValueAxis;
  chart->addAxis(ax_x_, Qt::AlignBottom);
  chart->addAxis(ax_y_, Qt::AlignLeft);
  for (auto * s : {s_vloc_, s_vwheel_, s_ax_, s_cur_}) {s->attachAxis(ax_x_); s->attachAxis(ax_y_);}
  view_ = new QChartView(chart);
  view_->setRenderHint(QPainter::Antialiasing);
  view_->setMinimumHeight(220);

  auto * lay = new QVBoxLayout(this);
  lay->addWidget(warn);
  lay->addWidget(gb);
  lay->addWidget(tabs_, 2);
  lay->addLayout(hb);
  lay->addWidget(lbl_state_);
  lay->addWidget(lbl_runs_);
  lay->addWidget(view_, 2);
  lay->addWidget(tbl_map_, 1);

  connect(btn_start_, &QPushButton::clicked, this, &LongiPanel::startRun);
  connect(btn_stop_, &QPushButton::clicked, this, [this]() {abortRun("STOP");});
  connect(btn_clear_, &QPushButton::clicked, this, &LongiPanel::clearData);
  connect(cb_imu_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {subscribeImu();});
  connect(tabs_, &QTabWidget::currentChanged, this, [this](int i) {
      if (phase_ != IDLE) {return;}
      if (i < NTEST) {test_ = static_cast<Test>(i); updateChart();}
      lbl_runs_->setText(i < NTEST ? QString("이 테스트 런 수: %1").arg(runs_[i].size()) : QString());
    });
  esc_id_ = EscStop::instance().add([this]() {if (phase_ != IDLE) {abortRun("Esc");}});
  timer_ = new QTimer(this);
  timer_->setTimerType(Qt::PreciseTimer);
  connect(timer_, &QTimer::timeout, this, &LongiPanel::tick);
  updateSummary();
}

LongiPanel::~LongiPanel()
{
  EscStop::instance().remove(esc_id_);
  timer_->stop();
}

double LongiPanel::now() const
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void LongiPanel::onInitialize()
{
  initNode(getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node());
}

void LongiPanel::initNode(rclcpp::Node::SharedPtr node)
{
  node_ = node;
  fast_ = std::make_unique<FastNode>(this, "unicorn_longi_rec");
  const auto rec = fast_->node();
  drive_pub_ = node_->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive", 10);
  ov_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>("/vesc/motor_override", 10);
  const auto sd = FastNode::qos();
  core_sub_ = rec->create_subscription<vesc_msgs::msg::VescStateStamped>(
    "/vesc/sensors/core", sd, [this](vesc_msgs::msg::VescStateStamped::ConstSharedPtr m) {
      t_core_ = now();
      v_wheel_ = wheelSpeed(m->state.speed);
      i_motor_ = 0.8 * i_motor_ + 0.2 * m->state.current_motor;
      const double ts = st(m->header.stamp);
      if (phase_ != IDLE && t_core_prev_ > 0 && ts > t_core_prev_ && ts - t_core_prev_ < 0.2) {
        dist_wheel_ += std::fabs(v_wheel_) * (ts - t_core_prev_);
      }
      t_core_prev_ = ts;
      if (recording_) {
        run().erpm.push_back({ts, m->state.speed});
        run().imot.push_back({ts, m->state.current_motor});
        run().duty.push_back({ts, m->state.duty_cycle});
        run().volt.push_back({ts, m->state.voltage_input});
      }
    });
  loc_sub_ = rec->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/kiss_loc/twist", sd, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
      t_loc_ = now();
      v_loc_ = m->twist.linear.x;
      if (recording_) {run().vloc.push_back({st(m->header.stamp), m->twist.linear.x});}
    });
  pos_sub_ = rec->create_subscription<nav_msgs::msg::Odometry>(
    "/kiss_loc/odometry", sd, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      t_pos_ = now();
      x_ = m->pose.pose.position.x; y_ = m->pose.pose.position.y;
      if (recording_) {run().pos.push_back({st(m->header.stamp), x_, y_});}
    });
  ack_sub_ = rec->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
    "/vesc/ackermann_cmd", sd, [this](ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr m) {
      if (recording_) {run().cmd_speed.push_back({st(m->header.stamp), m->drive.speed});}
    });
  applied_sub_ = rec->create_subscription<geometry_msgs::msg::Vector3Stamped>(
    "/vesc/motor_override_applied", rclcpp::QoS(200), [this](geometry_msgs::msg::Vector3Stamped::ConstSharedPtr m) {
      if (recording_) {run().applied.push_back({st(m->header.stamp), m->vector.x, m->vector.y});}
    });
  pc_ack_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/vesc/ackermann_to_vesc_node");
  pc_odom_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/vesc/vesc_to_odom_node");
  mgr_pub_ = node_->create_publisher<std_msgs::msg::String>("/unicorn_manager/cmd", 10);
  mgr_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/unicorn_manager/status", rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::String::ConstSharedPtr m) {
      if (!save_pending_) {return;}
      const auto o = QJsonDocument::fromJson(QByteArray::fromStdString(m->data)).object();
      const QString msg = o.value("msg").toString();
      if (msg.startsWith("vesc.yaml") || msg.startsWith("오류")) {
        save_pending_ = false;
        apply_log_ << (msg.startsWith("오류") ? "<span style='color:#c62828'>" : "<span style='color:#2e7d32'>") + msg + "</span>";
        lbl_erpm_apply_->setText(apply_log_.join("<br>"));
      }
    });
  subscribeImu();
  timer_->start(20);
}

void LongiPanel::applyErpm()
{
  if (!std::isfinite(res_.erpm_gain) || !std::isfinite(res_.erpm_offset)) {return;}
  const double g = res_.erpm_gain, o = res_.erpm_offset;
  apply_log_.clear();
  apply_log_ << QString("적용: speed_to_erpm_gain %1, offset %2").arg(g, 0, 'f', 1).arg(o, 0, 'f', 1);
  const std::vector<rclcpp::Parameter> ps{{"speed_to_erpm_gain", g}, {"speed_to_erpm_offset", o}};
  for (auto [client, name] : {std::make_pair(pc_ack_, QString("ackermann_to_vesc")),
                              std::make_pair(pc_odom_, QString("vesc_to_odom"))}) {
    if (!client->service_is_ready()) {
      apply_log_ << "<span style='color:#c62828'>" + name + ": 파라미터 서비스 없음 (low_level 실행 중?)</span>";
      continue;
    }
    client->set_parameters(ps, [this, name](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
        QString err;
        try {for (const auto & r : f.get()) {if (!r.successful) {err = QString::fromStdString(r.reason);}}}
        catch (const std::exception & e) {err = e.what();}
        apply_log_ << (err.isEmpty() ? "<span style='color:#2e7d32'>" + name + ": 실시간 적용됨</span>"
                                     : "<span style='color:#c62828'>" + name + ": 실패 " + err + "</span>");
        lbl_erpm_apply_->setText(apply_log_.join("<br>"));
      });
  }
  QJsonObject args{{"speed_to_erpm_gain", g}, {"speed_to_erpm_offset", o}};
  QJsonObject c{{"op", "save_vesc"}, {"profile", ""}, {"args", args}};
  std_msgs::msg::String m;
  m.data = QJsonDocument(c).toJson(QJsonDocument::Compact).toStdString();
  mgr_pub_->publish(m);
  save_pending_ = true;
  apply_log_ << "vesc.yaml 저장 요청...";
  lbl_erpm_apply_->setText(apply_log_.join("<br>"));
}

void LongiPanel::subscribeImu()
{
  if (!fast_) {return;}
  const bool livox = cb_imu_->currentIndex() == 1;
  imu_sub_ = fast_->node()->create_subscription<sensor_msgs::msg::Imu>(
    cb_imu_->currentData().toString().toStdString(), FastNode::qos(),
    [this, livox](sensor_msgs::msg::Imu::ConstSharedPtr m) {
      t_imu_ = now();
      // body x forward: MicroStrain imu_link is mounted backwards (x = -body x); Mid-360 reports g
      const double ax = livox ? m->linear_acceleration.x * kG : -m->linear_acceleration.x;
      if (recording_) {run().ax.push_back({st(m->header.stamp), ax});}
    });
}

double LongiPanel::wheelSpeed(double erpm) const
{
  return (erpm - sp_erpm_off_->value()) / sp_erpm_gain_->value();
}

double LongiPanel::distanceSinceStart() const
{
  // Localization position can lag far behind at high speed (seen on the car: 10 m reported for
  // 17.6 m driven at ~11 m/s) -> take the larger of it and the wheel-integrated distance.
  return std::max(std::hypot(x_ - x0_, y_ - y0_), dist_wheel_);
}

// ======================================================================== run control
void LongiPanel::startRun()
{
  if (phase_ != IDLE) {return;}
  const int tab = tabs_->currentIndex();
  if (tab >= NTEST) {lbl_state_->setText("테스트 탭을 선택하세요"); return;}
  const double t = now();
  QStringList missing;
  if (t - t_core_ > 0.5) {missing << "/vesc/sensors/core";}
  if (t - t_imu_ > 0.5) {missing << "IMU";}
  if (t - t_loc_ > 0.5) {missing << "/kiss_loc/twist (localization)";}
  if (t - t_pos_ > 1.0) {missing << "/kiss_loc/odometry";}
  if (!missing.isEmpty()) {
    lbl_state_->setText("<span style='color:#c62828'>데이터 없음: " + missing.join(", ") + "</span>");
    return;
  }
  test_ = static_cast<Test>(tab);
  runs_[test_].push_back({});
  x0_ = x_; y0_ = y_;
  dist_wheel_ = 0;
  t_core_prev_ = -1;
  phase_ = STATIC;
  sub_ = 0;
  t_run_ = t_phase_ = t_sub_ = t;
  reached_since_ = -1;
  recording_ = true;
  stop_burst_ = 0;
  btn_start_->setEnabled(false);
  tabs_->tabBar()->setEnabled(false);
}

void LongiPanel::abortRun(const QString & why)
{
  if (phase_ == IDLE) {return;}
  phase_ = IDLE;
  recording_ = false;
  stop_burst_ = 25;
  publish({});
  btn_start_->setEnabled(true);
  tabs_->tabBar()->setEnabled(true);
  lbl_state_->setText("<b>" + why + "</b> — 런 중단 (데이터는 보관, 분석에 포함)");
  analyze(test_);
}

void LongiPanel::clearData()
{
  if (phase_ != IDLE) {return;}
  const int tab = tabs_->currentIndex();
  if (tab >= NTEST) {return;}
  runs_[tab].clear();
  lbl_res_[tab]->setText("결과 없음");
  lbl_runs_->setText("이 테스트 런 수: 0");
  updateChart();
}

void LongiPanel::publish(const Cmd & c)
{
  if (!drive_pub_) {return;}
  ackermann_msgs::msg::AckermannDriveStamped d;
  d.header.stamp = node_->now();
  d.header.frame_id = "base_link";
  d.drive.speed = static_cast<float>(c.drive_v);
  drive_pub_->publish(d);
  if (c.mode) {
    std_msgs::msg::Float64MultiArray o;
    o.data = {static_cast<double>(c.mode), c.value, c.v_limit, sp_stop_brake_->value()};
    ov_pub_->publish(o);
  }
}

void LongiPanel::tick()
{
  if (phase_ == IDLE) {
    if (stop_burst_ > 0) {--stop_burst_; publish({});}
    return;
  }
  const double t = now();
  if (t - t_core_ > 0.5 || t - t_imu_ > 0.5 || t - t_loc_ > 0.5) {abortRun("센서 끊김"); return;}
  const double el = t - t_phase_;
  Cmd c;
  QString what;
  if (phase_ == STATIC) {
    what = "정지 (IMU bias 측정)";
    if (el >= 1.0) {phase_ = MAIN; t_phase_ = t_sub_ = t; sub_ = 0; reached_since_ = -1;}
  } else if (phase_ == MAIN) {
    // stop WITHIN the limit: reaction (0.25 s: link + override timeout) + braking at a
    // conservative 4 m/s^2
    const double v = std::max(std::fabs(v_wheel_), std::fabs(v_loc_));
    const double needed = distanceSinceStart() + 0.25 * v + v * v / (2.0 * 4.0);
    if (needed > sp_dist_->value()) {
      phase_ = STOPPING; t_phase_ = t;
      stop_reason_ = QString("거리 제한 → 정지 (주행 %1 m, 정지거리 포함 예상 %2 m, 속도 %3 m/s)")
        .arg(distanceSinceStart(), 0, 'f', 1).arg(needed, 0, 'f', 1).arg(v, 0, 'f', 1);
    } else {
      c = stepTest(t - t_run_, el);
      if (c.done) {phase_ = STOPPING; t_phase_ = t; c = Cmd{};}
      what = QString("측정 중 (단계 %1)").arg(sub_ + 1);
    }
  }
  if (phase_ == STOPPING) {
    c = Cmd{0.0, 2, sp_stop_brake_->value(), 1.0};
    what = "정지 중 (제동)";
    if ((std::fabs(v_wheel_) < 0.1 && std::fabs(v_loc_) < 0.1) || t - t_phase_ > 6.0) {
      phase_ = IDLE;
      stop_burst_ = 25;
      publish({});
      // keep recording a moment so the last samples arrive, then analyze
      QTimer::singleShot(400, this, [this]() {
          recording_ = false;
          btn_start_->setEnabled(true);
          tabs_->tabBar()->setEnabled(true);
          saveCsv(test_);
          analyze(test_);
          lbl_state_->setText(QString("<b>런 완료</b> — %1번째 런. 다음 런 위치로 옮긴 뒤 START").arg(runs_[test_].size())
            + (stop_reason_.isEmpty() ? QString() : "<br>" + stop_reason_));
          stop_reason_.clear();
          lbl_runs_->setText(QString("이 테스트 런 수: %1").arg(runs_[test_].size()));
        });
      return;
    }
  }
  publish(c);
  lbl_state_->setText(QString("<span style='color:#2e7d32'><b>%1</b></span> &nbsp; v %2 m/s (휠 %3), 전류 %4 A, 거리 %5 m")
    .arg(what).arg(v_loc_, 0, 'f', 2).arg(v_wheel_, 0, 'f', 2).arg(i_motor_, 0, 'f', 1)
    .arg(distanceSinceStart(), 0, 'f', 1));
}

LongiPanel::Cmd LongiPanel::stepTest(double, double el)
{
  const double t = now();
  const double es = t - t_sub_;
  auto next = [&]() {++sub_; t_sub_ = t; reached_since_ = -1;};
  auto reached = [&](double v_target, double hold) {
      if (std::fabs(v_loc_) >= 0.95 * std::fabs(v_target)) {
        if (reached_since_ < 0) {reached_since_ = t;}
        return t - reached_since_ >= hold;
      }
      reached_since_ = -1;
      return false;
    };
  Cmd c;
  switch (test_) {
    case SPEED: {
        const auto sp = parseList(ed_speeds_->text());
        const double seg = sp_spd_settle_->value() + sp_spd_meas_->value();
        const size_t i = static_cast<size_t>(el / seg);
        if (i >= sp.size()) {c.done = true; break;}
        sub_ = static_cast<int>(i);
        c.drive_v = sp[i];
        break;
      }
    case ACCEL:
      c = {0.0, 1, sp_acc_i_->value(), sp_acc_cap_->value()};
      if (v_wheel_ >= 0.98 * sp_acc_cap_->value() || el > 120.0) {c.done = true;}
      break;
    case BRAKE:
      if (sub_ == 0) {
        // run-up with the full-throttle current (speed mode is capped at 10 m/s by cmd_gate/VESC)
        c = {0.0, 1, sp_acc_i_->value(), sp_brk_v_->value() + 2.0};
        if (v_wheel_ >= sp_brk_v_->value() || es > 120.0) {next();}
      } else {
        c = {0.0, 2, sp_brk_i_->value(), 1.0};
        if ((std::fabs(v_wheel_) < 0.1 && std::fabs(v_loc_) < 0.15) || es > 6.0) {c.done = true;}
      }
      break;
    case REVERSE:
      c = {0.0, 1, -sp_rev_i_->value(), sp_rev_cap_->value()};
      if (el > sp_rev_t_->value()) {c.done = true;}
      break;
    case CURMAP: {
        const auto dr = parseList(ed_cur_drive_->text());
        const auto br = parseList(ed_cur_brake_->text());
        std::vector<std::pair<int, double>> steps;
        for (size_t k = 0; k < std::max(dr.size(), br.size()); ++k) {
          if (k < dr.size()) {steps.push_back({1, std::fabs(dr[k])});}
          if (k < br.size()) {steps.push_back({2, std::fabs(br[k])});}
        }
        if (sub_ >= static_cast<int>(steps.size())) {c.done = true; break;}
        const auto [mode, val] = steps[sub_];
        const double cap = sp_cur_cap_->value();
        // pre-step conditioning: slow down before a drive step if too fast; skip brakes at standstill
        if (es < 0.05 && mode == 2 && std::fabs(v_loc_) < 0.3) {next(); c = {0.0, 1, 0.0, cap}; break;}
        if (mode == 1 && reached_since_ < 0 && std::fabs(v_loc_) > 0.7 * cap) {
          c = {0.0, 2, sp_stop_brake_->value(), cap};
          t_sub_ = t;  // the step starts after slowing down
          if (std::fabs(v_loc_) < 0.4 * cap) {reached_since_ = t;}
          break;
        }
        reached_since_ = t;
        c = {0.0, mode, val, cap};
        if (es >= sp_cur_step_->value()) {next();}
        break;
      }
    case COAST:
      if (sub_ == 0) {
        // run-up with the full-throttle current (speed mode is capped at 10 m/s by cmd_gate/VESC)
        c = {0.0, 1, sp_acc_i_->value(), sp_coast_v0_->value() + 2.0};
        if (v_wheel_ >= sp_coast_v0_->value() || es > 120.0) {next();}
      } else {
        c = {0.0, 1, 0.0, sp_coast_v0_->value() + 2.0};
        if (std::fabs(v_loc_) < sp_coast_vend_->value() || es > 120.0) {c.done = true;}
      }
      break;
    case LATENCY: {
        const int n = sp_lat_n_->value();
        const double v = sp_lat_v_->value();
        if (sub_ >= 2 * n) {c.done = true; break;}
        if (sub_ % 2 == 0) {            // cruise
          c.drive_v = v;
          if (es > (sub_ == 0 ? 2.5 : 1.5)) {
            hold_i_ = i_motor_;
            next();
            // Dither the step onset 0-19 ms off the 50 Hz tick grid: the VESC current is sampled at
            // 50 Hz too, and with a fixed phase every step would carry the same quantization error.
            const int jitter = QRandomGenerator::global()->bounded(20);
            const double i_step = hold_i_ + sp_lat_di_->value();
            QTimer::singleShot(jitter, Qt::PreciseTimer, this, [this, v, i_step]() {
                if (phase_ == MAIN && test_ == LATENCY) {publish({v, 1, i_step, v + 1.5});}
              });
            c.drive_v = v;              // this tick: still cruising
            break;
          }
        } else {                        // current step
          if (es < 0.02) {c.drive_v = v; break;}  // the dithered first override is sent by the timer
          c = {v, 1, hold_i_ + sp_lat_di_->value(), v + 1.5};
          if (es > 0.8) {next();}
        }
        break;
      }
    default:
      c.done = true;
  }
  return c;
}

// ======================================================================== analysis
double LongiPanel::staticBias(const RunData & r) const
{
  // STATIC phase = before the first motion command (speed command or override)
  double t_end = INFINITY;
  for (const auto & s : r.cmd_speed) {if (std::fabs(s.v) > 0.01) {t_end = s.t; break;}}
  if (!r.applied.empty()) {t_end = std::min(t_end, r.applied.front()[0]);}
  if (!std::isfinite(t_end)) {return 0.0;}
  const double b = meanIn(r.ax, t_end - 0.85, t_end - 0.05);
  return std::isfinite(b) ? b : 0.0;
}

Series LongiPanel::axCorrected(const RunData & r, double smooth_s) const
{
  const double bias = staticBias(r);
  Series s;
  s.reserve(r.ax.size());
  for (const auto & x : r.ax) {s.push_back({x.t, x.v - bias});}
  std::sort(s.begin(), s.end(), [](auto & a, auto & b) {return a.t < b.t;});
  return smooth_s > 0 ? movingAverage(s, smooth_s) : s;
}

std::pair<int, double> LongiPanel::appliedAt(const RunData & r, double t) const
{
  auto it = std::upper_bound(r.applied.begin(), r.applied.end(), t,
    [](double x, const std::array<double, 3> & a) {return x < a[0];});
  if (it == r.applied.begin()) {return {0, 0.0};}
  --it;
  if (t - (*it)[0] > 0.06) {return {0, 0.0};}  // echoes come at >= 50 Hz while an override is active
  return {static_cast<int>((*it)[1]), (*it)[2]};
}

void LongiPanel::analyze(Test test)
{
  auto & runs = runs_[test];
  for (auto & r : runs) {
    for (auto * s : {&r.erpm, &r.imot, &r.ax, &r.vloc, &r.cmd_speed}) {
      std::sort(s->begin(), s->end(), [](auto & a, auto & b) {return a.t < b.t;});
    }
    std::sort(r.applied.begin(), r.applied.end());
  }
  // localization lag per run (v_loc(t + lag) ~ v_wheel(t)); used wherever loc speed is compared
  // with instantaneous signals (slip / lock tests, binning during hard accel/brake, coast)
  auto lagOf = [this](const RunData & r) {
      Series w;
      w.reserve(r.erpm.size());
      for (const auto & x : r.erpm) {w.push_back({x.t, wheelSpeed(x.v)});}
      return estimateLag(w, r.vloc);
    };
  std::vector<double> lags;
  QString out;
  tbl_map_->clear();
  tbl_map_->setRowCount(0);
  tbl_map_->setColumnCount(0);
  auto showMap = [&](const std::vector<MapBin> & m, const char * what) {
      tbl_map_->setColumnCount(static_cast<int>(m.size()));
      tbl_map_->setRowCount(2);
      tbl_map_->setVerticalHeaderLabels({what, "샘플"});
      QStringList hdr;
      for (size_t i = 0; i < m.size(); ++i) {
        hdr << QString("%1–%2").arg(m[i].v_lo, 0, 'f', 1).arg(m[i].v_hi, 0, 'f', 1);
        tbl_map_->setItem(0, static_cast<int>(i), new QTableWidgetItem(f(m[i].value)));
        tbl_map_->setItem(1, static_cast<int>(i), new QTableWidgetItem(QString::number(m[i].n)));
      }
      tbl_map_->setHorizontalHeaderLabels(hdr);
    };

  switch (test) {
    case SPEED: {
        std::vector<SpeedPoint> pts;
        QStringList rows;
        const double meas = sp_spd_meas_->value();
        for (const auto & r : runs) {
          size_t i = 0;
          while (i < r.cmd_speed.size()) {
            size_t j = i;
            while (j + 1 < r.cmd_speed.size() && std::fabs(r.cmd_speed[j + 1].v - r.cmd_speed[i].v) < 1e-3) {++j;}
            const double t0 = r.cmd_speed[i].t, t1 = r.cmd_speed[j].t, vc = r.cmd_speed[i].v;
            if (std::fabs(vc) > 0.2 && t1 - t0 >= meas + 0.3) {
              const SpeedPoint p{meanIn(r.vloc, t1 - meas, t1), meanIn(r.erpm, t1 - meas, t1)};
              if (std::isfinite(p.v_loc) && std::isfinite(p.erpm)) {
                pts.push_back(p);
                rows << QString("명령 %1 → 위치추정 %2 m/s, ERPM %3").arg(vc, 0, 'f', 2).arg(p.v_loc, 0, 'f', 3).arg(p.erpm, 0, 'f', 0);
              }
            }
            i = j + 1;
          }
        }
        const Lin l = fitSpeedToErpm(pts);
        res_.erpm_gain = l.a; res_.erpm_offset = l.b; res_.erpm_r2 = l.r2;
        out = rows.join("<br>");
        if (pts.size() >= 2) {
          out += QString("<br><b>speed_to_erpm_gain = %1</b>, <b>offset = %2</b> (R² %3, %4점) &nbsp; 현재 설정 %5 / %6")
            .arg(l.a, 0, 'f', 1).arg(l.b, 0, 'f', 1).arg(l.r2, 0, 'f', 5).arg(pts.size())
            .arg(sp_erpm_gain_->value(), 0, 'f', 1).arg(sp_erpm_off_->value(), 0, 'f', 1);
          sp_erpm_gain_->setValue(l.a);
          sp_erpm_off_->setValue(l.b);
          btn_erpm_apply_->setEnabled(true);
          out += "<br><span style='color:gray'>→ 이 패널의 휠속도 변환에 적용함 (차량 vesc.yaml은 직접 반영)</span>";
        } else {
          out += "<br>점이 2개 이상 필요";
        }
        break;
      }
    case ACCEL: {
        std::vector<std::pair<double, double>> samples;
        std::map<int, std::pair<int, int>> bin_slip;   // speed bin -> (slip, total), by localization speed
        int slip = 0;
        double vmax = NAN, a_slip = 0;
        bool plateau = false;
        std::vector<double> slip_ax;
        for (const auto & r : runs) {
          const auto ax = axCorrected(r, 0.05);
          const double lag = lagOf(r);
          lags.push_back(lag);
          double t_last = NAN;
          for (const auto & a : ax) {
            const auto [mode, val] = appliedAt(r, a.t);
            if (mode != 1 || val <= 0) {continue;}
            const double vl = interp(r.vloc, a.t + lag), vw = wheelSpeed(interp(r.erpm, a.t));
            auto & bs = bin_slip[static_cast<int>(std::floor(std::max(0.0, vl) / 0.5))];
            ++bs.second;
            if (vw > 1.1 * vl + 0.15) {++slip; ++bs.first; slip_ax.push_back(a.v); continue;}
            samples.push_back({vl, a.v});
            vmax = std::isfinite(vmax) ? std::max(vmax, vl) : vl;
            t_last = a.t;
          }
          if (std::isfinite(t_last) && meanIn(ax, t_last - 0.5, t_last) < 0.3) {plateau = true;}
        }
        a_slip = percentile(slip_ax, 0.95);
        res_.accel_map = binPercentile(samples, 0.5, 0.95);
        auto m = fitAccelModel(res_.accel_map);
        // the plateau must be seen at low speed; if the slip-free map only starts high, a_max is unknown
        const double v_first = res_.accel_map.empty() ? NAN : res_.accel_map.front().v_lo;
        const bool low_ok = std::isfinite(v_first) && v_first < 1.0;
        if (!low_ok) {m.a_max = NAN; m.v_switch = NAN; m.switch_reached = false;}
        res_.a_max = m.a_max; res_.v_switch = m.v_switch; res_.v_switch_reached = m.switch_reached;
        res_.v_max = vmax; res_.v_max_plateau = plateau;
        // what limited the top speed: duty saturation (battery voltage) or something else
        QString limit_txt;
        {
          double best_v = -1, t_best = 0;
          const RunData * rb = nullptr;
          for (const auto & r : runs) {
            for (const auto & v : r.vloc) {if (v.v > best_v) {best_v = v.v; t_best = v.t; rb = &r;}}
          }
          if (rb && !rb->duty.empty()) {
            const double d = meanIn(rb->duty, t_best - 0.2, t_best + 0.05);
            const double u = meanIn(rb->volt, t_best - 0.2, t_best + 0.05);
            const double i = meanIn(rb->imot, t_best - 0.2, t_best + 0.05);
            limit_txt = QString("<br>최고속 %1 m/s 지점: duty %2, 배터리 %3 V, 모터 전류 %4 A → ")
              .arg(best_v, 0, 'f', 2).arg(d, 0, 'f', 3).arg(u, 0, 'f', 1).arg(i, 0, 'f', 0);
            if (std::fabs(d) >= 0.92) {
              limit_txt += "<b>전압(듀티) 한계</b> — 배터리 전압이 최고속을 정함 (만충일수록 빠름)";
            } else if (plateau) {
              limit_txt += "<b>duty 여유가 있는데 수렴</b> — VESC 펌웨어 Max ERPM / 전류 제한 설정 확인 (VESC Tool)";
            } else {
              limit_txt += "아직 가속 중이었음 (거리 제한/cap으로 종료) — 더 긴 직선 필요";
            }
          }
        }
        showMap(res_.accel_map, "ax p95 [m/s²]");
        // slip % row under the map
        tbl_map_->setRowCount(3);
        tbl_map_->setVerticalHeaderLabels({"ax p95 [m/s²]", "샘플", "슬립 %"});
        for (int c = 0; c < static_cast<int>(res_.accel_map.size()); ++c) {
          const auto & bs = bin_slip[static_cast<int>(std::lround(res_.accel_map[c].v_lo / 0.5))];
          tbl_map_->setItem(2, c, new QTableWidgetItem(bs.second ? QString::number(100.0 * bs.first / bs.second, 'f', 0) : ""));
        }
        out = QString("<b>a_max = %1 m/s²</b> &nbsp; <b>v_switch = %2</b> %3 &nbsp; <b>v_max = %4 m/s</b> %5"
                      "<br>샘플 %6 (슬립 제외 %7) &nbsp; 위치추정 지연 보정 %8 ms")
          .arg(f(m.a_max)).arg(f(m.v_switch))
          .arg(!low_ok ? "" : (m.switch_reached ? "" : "(1/v 구간 미도달 — cap/거리 늘리기)"))
          .arg(f(vmax)).arg(plateau ? "(가속 수렴 — 도달)" : "(미도달: 최고 기록, cap/거리 늘리기)")
          .arg(samples.size()).arg(slip).arg(f(1e3 * median(lags), 0));
        out += limit_txt;
        if (low_ok) {
          int worst = 0;
          for (auto & [b, sv] : bin_slip) {
            if ((b + 1) * 0.5 <= 3.0 && sv.second >= 5) {worst = std::max(worst, 100 * sv.first / sv.second);}
          }
          if (worst > 30) {
            out += QString("<br><span style='color:#e65100'>저속 구간 슬립 최대 %1% → a_max는 트랙션 한계 근처 값. "
                           "슬립 없는 a_max가 필요하면 전 스로틀 전류를 낮춰 다시 측정</span>").arg(worst);
          }
        }
        if (!low_ok) {
          QString until;
          for (auto & [b, sv] : bin_slip) {if (sv.second && sv.first * 2 > sv.second) {until = QString::number((b + 1) * 0.5, 'f', 1);}}
          out += QString("<br><span style='color:#e65100'><b>a_max / v_switch 미확정</b>: 저속에서 바퀴가 헛돎(슬립 > 50%, ~%1 m/s까지) "
                         "→ 슬립 없는 구간이 %2 m/s부터라 저속 평탄 구간이 안 보임. "
                         "전 스로틀 전류를 낮춰(슬립 직전) 다시 측정하거나 트랙션 한계로 참고: 슬립 중 ax p95 = %3 m/s²</span>")
            .arg(until.isEmpty() ? "?" : until).arg(f(v_first, 1)).arg(f(a_slip));
        }
        break;
      }
    case BRAKE: {
        // speed axis = wheel speed (exact while not locked; localization lags ~0.1-0.2 s at 10 Hz,
        // which near standstill looked like 'still moving'). Lock = wheel clearly slower than the car.
        std::vector<std::pair<double, double>> samples;
        int lock = 0;
        for (const auto & r : runs) {
          const auto ax = axCorrected(r, 0.05);
          const double lag = lagOf(r);
          lags.push_back(lag);
          for (const auto & a : ax) {
            const auto [mode, val] = appliedAt(r, a.t);
            if (mode != 2 || std::fabs(val - sp_brk_i_->value()) > 0.5) {continue;}
            const double vl = interp(r.vloc, a.t + lag), vw = wheelSpeed(interp(r.erpm, a.t));
            if (vw < 0.3) {continue;}
            if (vl > 0.5 && vw < 0.7 * vl - 0.2) {++lock; continue;}
            samples.push_back({vw, -a.v});
          }
        }
        res_.brake_map = binPercentile(samples, 0.5, 0.95);
        showMap(res_.brake_map, "감속 p95 [m/s²]");
        double peak = 0;
        for (const auto & b : res_.brake_map) {peak = std::max(peak, b.value);}
        out = QString("<b>b_ax_max_machines</b>: %1개 구간, 최대 감속 %2 m/s² &nbsp; 샘플 %3 (잠김 제외 %4) &nbsp; 위치추정 지연 보정 %5 ms")
          .arg(res_.brake_map.size()).arg(f(peak)).arg(samples.size()).arg(lock).arg(f(1e3 * median(lags), 0));
        if (lock > static_cast<int>(samples.size())) {
          out += "<br><span style='color:#e65100'>잠김 샘플이 더 많음 → 제동 전류가 접지 한계를 넘음. 전류를 낮춰 다시 측정하면 잠김 없는 최대 감속을 얻음</span>";
        }
        break;
      }
    case REVERSE: {
        double vmin = NAN;
        bool plateau = false;
        for (const auto & r : runs) {
          const auto ax = axCorrected(r, 0.05);
          double t_last = NAN;
          for (const auto & v : r.vloc) {
            const auto [mode, val] = appliedAt(r, v.t);
            if (mode != 1 || val >= 0) {continue;}
            vmin = std::isfinite(vmin) ? std::min(vmin, v.v) : v.v;
            t_last = v.t;
          }
          if (std::isfinite(t_last) && std::fabs(meanIn(ax, t_last - 0.5, t_last)) < 0.3) {plateau = true;}
        }
        res_.v_min = vmin; res_.v_min_plateau = plateau;
        out = QString("<b>v_min = %1 m/s</b> %2").arg(f(vmin))
          .arg(plateau ? "(가속 수렴 — 도달)" : "(미도달: 최고 기록, 시간/cap 늘리기)");
        break;
      }
    case CURMAP: {
        // key: +I drive, -B brake ; speed bins of 1 m/s
        std::map<double, std::map<int, std::vector<double>>> cells;
        std::map<double, std::vector<double>> meas_i;
        std::vector<double> xd, yd, xb, yb;
        for (const auto & r : runs) {
          const auto ax = axCorrected(r, 0.05);
          double t_change = -1, last_key = NAN;
          for (const auto & a : ax) {
            const auto [mode, val] = appliedAt(r, a.t);
            const double key = mode == 1 ? val : (mode == 2 ? -val : NAN);
            if (!std::isfinite(key) || (mode == 1 && val <= 0)) {last_key = NAN; continue;}
            if (key != last_key) {last_key = key; t_change = a.t;}
            if (a.t - t_change < 0.25) {continue;}
            // wheel speed: exact without slip and no localization lag (brake steps reach standstill)
            const double vw = wheelSpeed(interp(r.erpm, a.t));
            if (mode == 2 && vw < 0.3) {continue;}
            cells[key][static_cast<int>(std::floor(std::max(0.0, vw)))].push_back(a.v);
            meas_i[key].push_back(interp(r.imot, a.t));
            (mode == 1 ? xd : xb).push_back(val);
            (mode == 1 ? yd : yb).push_back(a.v);
          }
        }
        int max_bin = 0;
        for (auto & [k, m] : cells) {for (auto & [b, v] : m) {max_bin = std::max(max_bin, b);}}
        tbl_map_->setColumnCount(max_bin + 2);
        tbl_map_->setRowCount(static_cast<int>(cells.size()));
        QStringList hdr{"측정 전류 [A]"};
        for (int b = 0; b <= max_bin; ++b) {hdr << QString("%1–%2 m/s").arg(b).arg(b + 1);}
        tbl_map_->setHorizontalHeaderLabels(hdr);
        QStringList vh;
        int row = 0;
        QString txt;
        for (auto it = cells.rbegin(); it != cells.rend(); ++it, ++row) {
          vh << (it->first >= 0 ? QString("구동 %1 A").arg(it->first) : QString("제동 %1 A").arg(-it->first));
          tbl_map_->setItem(row, 0, new QTableWidgetItem(f(mean(meas_i[it->first]), 1)));
          QStringList line;
          for (int b = 0; b <= max_bin; ++b) {
            const auto c = it->second.find(b);
            const QString v = c != it->second.end() && c->second.size() >= 5 ? f(mean(c->second)) : QString("");
            tbl_map_->setItem(row, b + 1, new QTableWidgetItem(v));
            line << (v.isEmpty() ? "null" : v);
          }
          txt += QString("    - {cmd: %1, ax: [%2]}\n").arg(it->first, 0, 'f', 1).arg(line.join(", "));
        }
        tbl_map_->setVerticalHeaderLabels(vh);
        const Lin ld = linfit(xd, yd), lb = linfit(xb, yb);
        res_.k_drive = ld.a; res_.k_brake = lb.a;
        res_.curmap_text = QString("  bins_mps: [%1]\n  rows:\n%2").arg([&] {
            QStringList b; for (int i = 0; i <= max_bin; ++i) {b << QString::number(i + 0.5, 'f', 1);} return b.join(", ");
          }()).arg(txt);
        out = QString("구동: ax ≈ <b>%1</b>·I %2 (R² %3) &nbsp; 제동: ax ≈ <b>%4</b>·B %5 (R² %6) &nbsp; [m/s² per A]")
          .arg(f(ld.a, 4)).arg(ld.b >= 0 ? "+ " + f(ld.b) : "− " + f(-ld.b)).arg(f(ld.r2, 3))
          .arg(f(lb.a, 4)).arg(lb.b >= 0 ? "+ " + f(lb.b) : "− " + f(-lb.b)).arg(f(lb.r2, 3));
        break;
      }
    case COAST: {
        std::vector<std::pair<double, double>> va;
        for (const auto & r : runs) {
          const auto ax = axCorrected(r, 0.2);
          const double lag = lagOf(r);
          double t_start = -1;
          for (const auto & a : ax) {
            const auto [mode, val] = appliedAt(r, a.t);
            if (mode != 1 || std::fabs(val) > 0.01) {t_start = -1; continue;}
            if (t_start < 0) {t_start = a.t;}
            if (a.t - t_start < 0.3) {continue;}
            const double vl = interp(r.vloc, a.t + lag);
            if (vl < sp_coast_vend_->value()) {continue;}
            va.push_back({vl, a.v});
          }
        }
        const auto c = fitCoastdown(va, sp_mass_->value());
        res_.cr0 = c.cr0; res_.cr2 = c.cr2; res_.coast_r2 = c.r2;
        out = QString("<b>Cr0 = %1 N</b>, <b>Cr2 = %2 N·s²/m²</b> (질량 %3 kg, 샘플 %4, R² %5)"
                      "<br><span style='color:gray'>a(v) = −(Cr0 + Cr2·v²)/m → v=2: %6, v=4: %7 m/s²</span>")
          .arg(f(c.cr0, 3)).arg(f(c.cr2, 4)).arg(sp_mass_->value(), 0, 'f', 2).arg(c.n).arg(f(c.r2, 3))
          .arg(f(-(c.cr0 + c.cr2 * 4) / sp_mass_->value(), 3)).arg(f(-(c.cr0 + c.cr2 * 16) / sp_mass_->value(), 3));
        break;
      }
    case LATENCY: {
        std::vector<double> dc, di;
        QStringList rows;
        for (const auto & r : runs) {
          const auto ax = axCorrected(r, 0.02);
          double prev_t = -1, prev_v = NAN;
          for (const auto & a : r.applied) {
            const bool gap = prev_t < 0 || a[0] - prev_t > 0.1;
            const bool up = static_cast<int>(a[1]) == 1 && (gap || a[2] > prev_v + 0.5 * sp_lat_di_->value());
            prev_t = a[0];
            prev_v = a[2];
            if (!up) {continue;}
            const double lc = onsetDelay(r.imot, a[0]), li = onsetDelay(ax, a[0]);
            dc.push_back(lc); di.push_back(li);
            rows << QString("스텝 %1: 전류 %2 ms, IMU %3 ms").arg(dc.size()).arg(f(lc * 1e3, 0)).arg(f(li * 1e3, 0));
          }
        }
        res_.lat_current = median(dc); res_.lat_imu = median(di);
        out = rows.join("<br>") + QString("<br><b>지연 중앙값: VESC current_motor %1 ms, IMU ax %2 ms</b> (%3스텝)")
          .arg(f(res_.lat_current * 1e3, 0)).arg(f(res_.lat_imu * 1e3, 0)).arg(dc.size());
        break;
      }
    default: break;
  }
  lbl_res_[test]->setText(out.isEmpty() ? "결과 없음" : out);
  updateChart();
  updateSummary();
}

void LongiPanel::updateChart()
{
  for (auto * s : {s_vloc_, s_vwheel_, s_ax_, s_cur_}) {s->clear();}
  if (runs_[test_].empty()) {return;}
  const auto & r = runs_[test_].back();
  if (r.erpm.empty()) {return;}
  const double t0 = r.erpm.front().t;
  QVector<QPointF> a, b, c, d;
  double lo = -1, hi = 1, tmax = 0;
  for (const auto & x : r.vloc) {a.append(QPointF(x.t - t0, x.v));}
  for (const auto & x : r.erpm) {b.append(QPointF(x.t - t0, wheelSpeed(x.v)));}
  for (const auto & x : axCorrected(r, 0.05)) {c.append(QPointF(x.t - t0, x.v));}
  for (const auto & x : r.imot) {d.append(QPointF(x.t - t0, x.v / 10.0));}
  for (const auto * v : {&a, &b, &c, &d}) {
    for (const auto & p : *v) {lo = std::min(lo, p.y()); hi = std::max(hi, p.y()); tmax = std::max(tmax, p.x());}
  }
  s_vloc_->replace(a); s_vwheel_->replace(b); s_ax_->replace(c); s_cur_->replace(d);
  ax_x_->setRange(0, std::max(1.0, tmax));
  ax_y_->setRange(std::floor(lo), std::ceil(hi));
}

void LongiPanel::updateSummary()
{
  struct Row { QString name, value, note; };
  std::vector<Row> rows = {
    {"speed_to_erpm_gain", f(res_.erpm_gain, 1), std::isfinite(res_.erpm_r2) ? "R² " + f(res_.erpm_r2, 5) : ""},
    {"speed_to_erpm_offset", f(res_.erpm_offset, 1), ""},
    {"a_max [m/s²]", f(res_.a_max), ""},
    {"v_switch [m/s]", f(res_.v_switch), res_.v_switch_reached || !std::isfinite(res_.a_max) ? "" : "미도달"},
    {"v_max [m/s]", f(res_.v_max), std::isfinite(res_.v_max) ? (res_.v_max_plateau ? "도달" : "미도달 (하한)") : ""},
    {"v_min [m/s]", f(res_.v_min), std::isfinite(res_.v_min) ? (res_.v_min_plateau ? "도달" : "미도달 (하한)") : ""},
    {"ax_max_machines", QString("%1 구간").arg(res_.accel_map.size()), "p95"},
    {"b_ax_max_machines", QString("%1 구간").arg(res_.brake_map.size()), "p95"},
    {"전류→가속 (구동) [m/s²/A]", f(res_.k_drive, 4), "선형 근사"},
    {"전류→가속 (제동) [m/s²/A]", f(res_.k_brake, 4), "선형 근사"},
    {"Cr0 [N]", f(res_.cr0, 3), std::isfinite(res_.cr0) ? QString("질량 %1 kg").arg(sp_mass_->value(), 0, 'f', 2) : ""},
    {"Cr2 [N·s²/m²]", f(res_.cr2, 4), std::isfinite(res_.coast_r2) ? "R² " + f(res_.coast_r2, 3) : ""},
    {"drive latency (current) [s]", f(res_.lat_current, 3), "VESC current_motor"},
    {"drive latency (IMU) [s]", f(res_.lat_imu, 3), "IMU ax"},
  };
  tbl_sum_->setRowCount(static_cast<int>(rows.size()));
  for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
    tbl_sum_->setItem(i, 0, new QTableWidgetItem(rows[i].name));
    tbl_sum_->setItem(i, 1, new QTableWidgetItem(rows[i].value));
    tbl_sum_->setItem(i, 2, new QTableWidgetItem(rows[i].note));
  }
  auto mapYaml = [](const std::vector<MapBin> & m) {
      QStringList l;
      for (const auto & b : m) {l << QString("[%1, %2]").arg(0.5 * (b.v_lo + b.v_hi), 0, 'f', 2).arg(b.value, 0, 'f', 3);}
      return "[" + l.join(", ") + "]";
    };
  auto num = [](double v, int d) {return std::isfinite(v) ? QString::number(v, 'f', d) : QString("null");};
  QString y;
  y += "# measured " + QDateTime::currentDateTime().toString("yyyy-MM-dd hh:mm") + " (Longitudinal panel)\n";
  y += "speed_to_erpm_gain: " + num(res_.erpm_gain, 1) + "\n";
  y += "speed_to_erpm_offset: " + num(res_.erpm_offset, 1) + "\n";
  y += "a_max: " + num(res_.a_max, 3) + "\n";
  y += "v_switch: " + num(res_.v_switch, 3) + "\n";
  y += "v_max: " + num(res_.v_max, 3) + (res_.v_max_plateau ? "" : "   # lower bound") + "\n";
  y += "v_min: " + num(res_.v_min, 3) + (res_.v_min_plateau ? "" : "   # lower bound (magnitude)") + "\n";
  y += "ax_max_machines: " + mapYaml(res_.accel_map) + "   # [v, a] p95\n";
  y += "b_ax_max_machines: " + mapYaml(res_.brake_map) + "   # [v, decel] p95\n";
  y += "Cr0: " + num(res_.cr0, 4) + "\nCr2: " + num(res_.cr2, 5) + "\n";
  y += "drive_latency_current: " + num(res_.lat_current, 4) + "\ndrive_latency_imu: " + num(res_.lat_imu, 4) + "\n";
  if (!res_.curmap_text.isEmpty()) {y += "current_to_accel_map:   # ax [m/s^2] per speed bin; cmd + drive A, - brake A\n" + res_.curmap_text;}
  yaml_->setPlainText(y);
}

void LongiPanel::saveCsv(Test t)
{
  if (runs_[t].empty()) {return;}
  const QString dir = QDir::homePath() + "/unicorn_calib";
  QDir().mkpath(dir);
  const QString path = QString("%1/%2_%3.csv").arg(dir, kTestName[t],
      QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss"));
  QFile file(path);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {return;}
  QTextStream o(&file);
  o << "stream,t,a,b\n";
  const auto & r = runs_[t].back();
  auto dump = [&](const char * name, const Series & s) {
      for (const auto & x : s) {o << name << ',' << QString::number(x.t, 'f', 6) << ',' << x.v << ",\n";}
    };
  dump("erpm", r.erpm); dump("current_motor", r.imot); dump("ax_raw", r.ax); dump("v_loc", r.vloc);
  dump("cmd_speed", r.cmd_speed); dump("duty", r.duty); dump("voltage", r.volt);
  for (const auto & a : r.applied) {o << "applied," << QString::number(a[0], 'f', 6) << ',' << a[1] << ',' << a[2] << '\n';}
  for (const auto & p : r.pos) {o << "pos," << QString::number(p[0], 'f', 6) << ',' << p[1] << ',' << p[2] << '\n';}
  lbl_runs_->setText(QString("이 테스트 런 수: %1 &nbsp; 저장: %2").arg(runs_[t].size()).arg(path));
}

void LongiPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("mass", sp_mass_->value());
  config.mapSetValue("dist", sp_dist_->value());
  config.mapSetValue("imu", cb_imu_->currentIndex());
  config.mapSetValue("erpm_gain", sp_erpm_gain_->value());
  config.mapSetValue("erpm_offset", sp_erpm_off_->value());
}

void LongiPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  float v; int i;
  if (config.mapGetFloat("mass", &v)) {sp_mass_->setValue(v);}
  if (config.mapGetFloat("dist", &v)) {sp_dist_->setValue(v);}
  if (config.mapGetInt("imu", &i)) {cb_imu_->setCurrentIndex(i);}
  if (config.mapGetFloat("erpm_gain", &v)) {sp_erpm_gain_->setValue(v);}
  if (config.mapGetFloat("erpm_offset", &v)) {sp_erpm_off_->setValue(v);}
}

}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::LongiPanel, rviz_common::Panel)
