#include "phonedrive_panel.hpp"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>

namespace unicorn_rviz_panels
{

namespace
{
double nowSec()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

PhoneDrivePanel::PhoneDrivePanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * root = new QVBoxLayout(this);

  auto * st = new QGroupBox("상태");
  auto * g = new QGridLayout(st);
  l_link_ = new QLabel; l_lisp_ = new QLabel; l_esp_ = new QLabel; l_phone_ = new QLabel;
  l_mode_ = new QLabel; l_rec_ = new QLabel;
  g->addWidget(l_link_, 0, 0); g->addWidget(l_lisp_, 0, 1);
  g->addWidget(l_esp_, 1, 0); g->addWidget(l_phone_, 1, 1);
  g->addWidget(l_mode_, 2, 0, 1, 2); g->addWidget(l_rec_, 3, 0, 1, 2);
  root->addWidget(st);

  auto * dr = new QGroupBox("아이폰 모델 주행 (앱 상한 0.5 m/s, ±0.20 rad)");
  auto * dh = new QHBoxLayout(dr);
  b_drive_ = new QPushButton("주행 시작");
  b_drive_stop_ = new QPushButton("주행 정지");
  b_drive_->setStyleSheet("font-weight: bold;");
  dh->addWidget(b_drive_); dh->addWidget(b_drive_stop_);
  root->addWidget(dr);

  auto * rc = new QGroupBox("기록 (주행과 별개)");
  auto * rg = new QGridLayout(rc);
  e_name_ = new QLineEdit;
  e_name_->setPlaceholderText("이름 (비우면 자동: rec_MMDD_HHMM)");
  b_rec_both_ = new QPushButton("bag + 아이폰");
  b_rec_phone_ = new QPushButton("아이폰만");
  b_rec_bag_ = new QPushButton("bag만");
  b_rec_stop_ = new QPushButton("기록 정지");
  rg->addWidget(e_name_, 0, 0, 1, 3);
  rg->addWidget(b_rec_both_, 1, 0); rg->addWidget(b_rec_phone_, 1, 1); rg->addWidget(b_rec_bag_, 1, 2);
  rg->addWidget(b_rec_stop_, 2, 0, 1, 3);
  root->addWidget(rc);

  // ---- PPC (path-ppc app: model path -> pure pursuit), tuned live over Wi-Fi (phonedrive_path, UDP 8770) ----
  auto * pg = new QGroupBox("아이폰 PPC (경로 추종) 튜닝");
  auto * pl = new QGridLayout(pg);
  struct Spec {const char * key; const char * label; double lo, hi, step; const char * unit;};
  const Spec specs[] = {
    {"lookaheadBase", "Ld 기본", 0.2, 2.0, 0.05, " m"}, {"lookaheadPerSpeed", "Ld 속도계수", 0.0, 1.0, 0.05, " s"},
    {"lookaheadMin", "Ld 최소", 0.3, 2.0, 0.05, " m"}, {"lookaheadMax", "Ld 최대", 0.5, 4.0, 0.1, " m"},
    {"maxSpeed", "최고 속도", 0.3, 3.0, 0.1, " m/s"}, {"minSpeed", "최저 속도", 0.2, 1.5, 0.1, " m/s"},
    {"lateralAccel", "옆가속 한도", 0.5, 6.0, 0.25, " m/s²"}, {"steerLimit", "조향 상한", 0.05, 0.20, 0.01, " rad"}};
  int i = 0;
  for (const auto & sp : specs) {
    auto * box = new QDoubleSpinBox;
    box->setRange(sp.lo, sp.hi); box->setSingleStep(sp.step); box->setDecimals(2); box->setSuffix(sp.unit);
    box->setToolTip(sp.key);
    pl->addWidget(new QLabel(sp.label), i / 2, (i % 2) * 2);
    pl->addWidget(box, i / 2, (i % 2) * 2 + 1);
    ppc_box_[sp.key] = box;
    ++i;
  }
  ppc_ccw_ = new QCheckBox("반시계 (CCW) 트랙");
  pl->addWidget(ppc_ccw_, 4, 0, 1, 2);
  auto * b_ppc_load = new QPushButton("폰 값 불러오기");
  auto * b_ppc_send = new QPushButton("폰에 적용");
  b_ppc_send->setStyleSheet("font-weight: bold;");
  pl->addWidget(b_ppc_load, 5, 0, 1, 2); pl->addWidget(b_ppc_send, 5, 2, 1, 2);
  l_ppc_ = new QLabel; l_ppc_->setWordWrap(true);
  pl->addWidget(l_ppc_, 6, 0, 1, 4);
  root->addWidget(pg);
  connect(b_ppc_load, &QPushButton::clicked, this, [this] {loadPPCFromPhone();});
  connect(b_ppc_send, &QPushButton::clicked, this, [this] {sendPPC();});

  b_stop_all_ = new QPushButton("STOP ALL (아이폰 주행 + roboracer 주행)");
  b_stop_all_->setStyleSheet("background: #c62828; color: white; font-weight: bold; padding: 6px;");
  root->addWidget(b_stop_all_);
  l_msg_ = new QLabel;
  l_msg_->setWordWrap(true);
  root->addWidget(l_msg_);
  root->addStretch(1);

  connect(b_drive_, &QPushButton::clicked, this, [this] {send("start", "iphone_drive");});
  connect(b_drive_stop_, &QPushButton::clicked, this, [this] {send("stop", "iphone_drive");});
  auto name_args = [this](bool with_dir) {
      QJsonObject a;
      if (!e_name_->text().trimmed().isEmpty()) {a["name"] = e_name_->text().trimmed();}
      if (with_dir) {a["dir"] = "~/bags";}
      return a;
    };
  connect(b_rec_both_, &QPushButton::clicked, this, [=] {send("start", "record_iphone", name_args(true));});
  connect(b_rec_phone_, &QPushButton::clicked, this, [=] {send("start", "iphone_record", name_args(false));});
  connect(b_rec_bag_, &QPushButton::clicked, this, [=] {send("start", "record", name_args(true));});
  connect(b_rec_stop_, &QPushButton::clicked, this, [this] {
      for (const char * p : {"record_iphone", "iphone_record", "record"}) {
        if (profileState(p) == "running") {send("stop", p);}
      }
    });
  connect(b_stop_all_, &QPushButton::clicked, this, [this] {
      send("stop", "iphone_drive");
      send("stop", "ff_controller");
    });

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &PhoneDrivePanel::refresh);
}

void PhoneDrivePanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  auto parse = [](const std::string & s, QJsonObject & out, double & t) {
      const auto doc = QJsonDocument::fromJson(QByteArray::fromStdString(s));
      if (doc.isObject()) {out = doc.object(); t = nowSec();}
    };
  pd_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/phonedrive/status", qos, [this, parse](std_msgs::msg::String::ConstSharedPtr m) {parse(m->data, pd_, t_pd_);});
  mgr_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/unicorn_manager/status", qos,
    [this, parse](std_msgs::msg::String::ConstSharedPtr m) {parse(m->data, mgr_, t_mgr_);});
  pub_ = node_->create_publisher<std_msgs::msg::String>("/unicorn_manager/cmd", 10);
  ppc_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/phonedrive/ppc_state", qos, [this, parse](std_msgs::msg::String::ConstSharedPtr m) {parse(m->data, ppc_, t_ppc_);});
  ppc_pub_ = node_->create_publisher<std_msgs::msg::String>("/phonedrive/ppc_set", 10);
  timer_->start(250);
}

void PhoneDrivePanel::send(const QString & op, const QString & profile, const QJsonObject & args)
{
  if (!pub_) {return;}
  QJsonObject c{{"op", op}, {"profile", profile}, {"args", args}};
  std_msgs::msg::String m;
  m.data = QJsonDocument(c).toJson(QJsonDocument::Compact).toStdString();
  pub_->publish(m);
  l_msg_->setStyleSheet("color: gray;");
  l_msg_->setText(QString("→ %1 %2").arg(op, profile));
}

QString PhoneDrivePanel::profileState(const QString & name) const
{
  for (const auto & v : mgr_.value("profiles").toArray()) {
    const auto p = v.toObject();
    if (p.value("name").toString() == name) {return p.value("state").toString();}
  }
  return {};
}

void PhoneDrivePanel::led(QLabel * l, bool on, const QString & text, const char * on_color)
{
  l->setText(QString("● %1").arg(text));
  l->setStyleSheet(QString("color: %1;").arg(on ? on_color : "#9e9e9e"));
}

void PhoneDrivePanel::refresh()
{
  const double t = nowSec();
  const bool car = t_mgr_ > 0 && t - t_mgr_ < 3.0;
  const bool pd = t_pd_ > 0 && t - t_pd_ < 3.0;
  const bool low = profileState("low_level") == "running";
  led(l_link_, car && low, car ? (low ? "nuc2 low_level" : "low_level 꺼짐") : "차량 응답 없음");
  led(l_lisp_, pd && pd_.value("lisp_alive").toBool(), "VESC 관문 (Lisp)");
  led(l_esp_, pd && pd_.value("esp_seen").toBool(), "ESP32");
  led(l_phone_, pd && pd_.value("iphone_seen").toBool(), "아이폰 (원격 모드)");

  const bool driving = pd && pd_.value("driving").toBool();
  const QString drv = profileState("iphone_drive"), ff = profileState("ff_controller");
  QString mode = driving ? "모드: 아이폰 주행 중 (cmd_gate 꺼짐)" :
    (ff == "running" ? "모드: roboracer 주행 (ff_controller)" : "모드: PC (ESP 명령 차단)");
  const QString gm = pd_.value("gate_mode").toString();
  if (drv == "running" && !driving) {
    mode += gm == "auto" ? "  · 주행 요청됨, 관문 대기" : "  · 주행 요청됨: 패드 RB = AUTO 로 출발";
  }
  if (!gm.isEmpty()) {mode += QString("  [패드 mux: %1]").arg(gm.toUpper());}
  if (driving && !pd_.value("iphone_seen").toBool()) {mode += "  · 아이폰 명령 없음 (앱 확인)";}
  l_mode_->setText(mode);
  l_mode_->setStyleSheet(driving ? "color: #e65100; font-weight: bold;" : "");

  QString rec_prof;
  for (const char * p : {"record_iphone", "iphone_record", "record"}) {
    if (profileState(p) == "running") {rec_prof = p;}
  }
  const QString rec_name = pd_.value("rec").toString();
  if (!rec_prof.isEmpty()) {
    l_rec_->setText(QString("기록 중: %1%2").arg(rec_prof,
      rec_name.isEmpty() ? "" : QString("  (아이폰 #%1, %2)").arg(pd_.value("recseq").toInt() % 32).arg(rec_name)));
    l_rec_->setStyleSheet("color: #c62828; font-weight: bold;");
  } else {
    l_rec_->setText("기록 안 함");
    l_rec_->setStyleSheet("");
  }

  b_drive_->setEnabled(car && low && drv != "running" && ff != "running");
  b_drive_stop_->setEnabled(drv == "running");
  const bool any_rec = !rec_prof.isEmpty();
  for (auto * b : {b_rec_both_, b_rec_phone_, b_rec_bag_}) {b->setEnabled(car && low && !any_rec);}
  b_rec_stop_->setEnabled(any_rec);

  // PPC line: what the phone runs now
  const QJsonObject ppc = ppc_.value("ppc").toObject();
  const double age = ppc_.value("age_s").toDouble(1e9);
  const bool ppc_live = t_ppc_ > 0 && t - t_ppc_ < 3.0 && age < 2.0 && !ppc.isEmpty();
  if (ppc_live) {
    if (!ppc_loaded_) {loadPPCFromPhone();}
    l_ppc_->setText(QString("폰 %1 · 조향 %2 rad · 목표 %3 m/s · Ld %4 m · 자기속도 %5 m/s\n폰 설정: Ld %6+%7v [%8, %9] · vmax %10 · aLat %11 · %12")
      .arg(ppc_.value("phone").toString())
      .arg(ppc_.value("steer").toDouble(), 0, 'f', 3).arg(ppc_.value("speed").toDouble(), 0, 'f', 2)
      .arg(ppc_.value("ld").toDouble(), 0, 'f', 2).arg(ppc_.value("ego_v").toDouble(), 0, 'f', 2)
      .arg(ppc.value("lookaheadBase").toDouble(), 0, 'f', 2).arg(ppc.value("lookaheadPerSpeed").toDouble(), 0, 'f', 2)
      .arg(ppc.value("lookaheadMin").toDouble(), 0, 'f', 2).arg(ppc.value("lookaheadMax").toDouble(), 0, 'f', 2)
      .arg(ppc.value("maxSpeed").toDouble(), 0, 'f', 1).arg(ppc.value("lateralAccel").toDouble(), 0, 'f', 2)
      .arg(ppc.value("counterClockwise").toBool() ? "CCW" : "CW"));
    l_ppc_->setStyleSheet("");
  } else {
    l_ppc_->setText("폰 경로 신호 없음 (path-ppc 앱, 와이파이 hmcl_5G, 앱의 RViz PC 주소 = nuc2)");
    l_ppc_->setStyleSheet("color: gray;");
  }

  const QString msg = mgr_.value("msg").toString();
  if (!msg.isEmpty()) {l_msg_->setText(msg);}
}

}  // namespace unicorn_rviz_panels

namespace unicorn_rviz_panels
{
void PhoneDrivePanel::loadPPCFromPhone()
{
  const QJsonObject ppc = ppc_.value("ppc").toObject();
  if (ppc.isEmpty()) {return;}
  for (auto & [key, box] : ppc_box_) {
    if (ppc.contains(key)) {box->setValue(ppc.value(key).toDouble());}
  }
  ppc_ccw_->setChecked(ppc.value("counterClockwise").toBool(true));
  ppc_loaded_ = true;
}

void PhoneDrivePanel::sendPPC()
{
  if (!ppc_pub_) {return;}
  QJsonObject p;
  for (auto & [key, box] : ppc_box_) {p[key] = box->value();}
  p["counterClockwise"] = ppc_ccw_->isChecked();
  std_msgs::msg::String m;
  m.data = QJsonDocument(p).toJson(QJsonDocument::Compact).toStdString();
  ppc_pub_->publish(m);
  l_msg_->setStyleSheet("color: gray;");
  l_msg_->setText("→ PPC 설정 전송 (폰이 범위로 자르고 저장, 위 줄에 반영되면 적용된 것)");
}
}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::PhoneDrivePanel, rviz_common::Panel)
