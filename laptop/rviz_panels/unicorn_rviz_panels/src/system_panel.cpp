#include "system_panel.hpp"

#include <chrono>
#include <cmath>
#include <csignal>
#include <sys/types.h>
#include <unistd.h>

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QProcess>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QListWidget>
#include <QRegularExpression>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollBar>
#include <QSlider>
#include <QTimer>
#include <QTreeWidget>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace unicorn_rviz_panels
{

static double nowSec()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

static QString led(const QString & color)
{
  return QString("<span style='color:%1;font-size:16pt'>●</span>").arg(color);
}

static QString humanSize(double b)
{
  const char * u[] = {"B", "KB", "MB", "GB"};
  int i = 0;
  while (b >= 1024 && i < 3) {b /= 1024; ++i;}
  return QString::number(b, 'f', i ? 1 : 0) + " " + u[i];
}

SystemPanel::SystemPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  lbl_conn_ = new QLabel;
  lbl_conn_->setTextFormat(Qt::RichText);
  lbl_msg_ = new QLabel;
  lbl_msg_->setWordWrap(true);

  auto * gb_sys = new QGroupBox("배터리 / 차량 컴퓨터");
  auto * sys_lay = new QVBoxLayout(gb_sys);
  lbl_bat_ = new QLabel("--");
  lbl_bat_->setTextFormat(Qt::RichText);
  lbl_sys_ = new QLabel;
  lbl_sys_->setTextFormat(Qt::RichText);
  lbl_sys_->setWordWrap(true);
  sys_lay->addWidget(lbl_bat_);
  sys_lay->addWidget(lbl_sys_);
  sys_box_ = gb_sys;

  auto * gb_prof = new QGroupBox("프로세스");
  prof_grid_ = new QGridLayout(gb_prof);
  prof_grid_->setColumnStretch(1, 1);
  prof_box_ = gb_prof;

  auto * gb_joy = new QGroupBox("노트북 게임패드 (joy_node → /joy → 차량 cmd_gate)");
  auto * joy_lay = new QGridLayout(gb_joy);
  joy_led_ = new QLabel; joy_led_->setTextFormat(Qt::RichText);
  joy_state_ = new QLabel; joy_state_->setTextFormat(Qt::RichText); joy_state_->setWordWrap(true);
  joy_start_ = new QPushButton("Start");
  joy_stop_ = new QPushButton("Stop");
  joy_start_->setStyleSheet("QPushButton:enabled{color:#2e7d32;font-weight:bold}");
  joy_stop_->setStyleSheet("QPushButton:enabled{color:#c62828;font-weight:bold}");
  joy_stop_->setToolTip("이 노트북의 joy_node 전부 종료 (패널 밖에서 켜진 것 포함)");
  joy_auto_cb_ = new QCheckBox("RViz 켜면 자동 시작");
  joy_auto_cb_->setChecked(true);
  joy_lay->addWidget(joy_led_, 0, 0);
  joy_lay->addWidget(new QLabel("<b>joy_node</b>"), 0, 1);
  joy_lay->addWidget(joy_start_, 0, 2);
  joy_lay->addWidget(joy_stop_, 0, 3);
  joy_lay->addWidget(joy_state_, 1, 1, 1, 3);
  joy_lay->addWidget(joy_auto_cb_, 2, 1, 1, 3);
  joy_lay->setColumnStretch(1, 1);
  joy_box_ = gb_joy;
  gb_joy->setVisible(false);
  connect(joy_start_, &QPushButton::clicked, this, [this] {joyStart();});
  connect(joy_stop_, &QPushButton::clicked, this, [this] {joyStop();});
  connect(joy_auto_cb_, &QCheckBox::toggled, this, [this](bool on) {joy_auto_ = on; Q_EMIT configChanged();});

  auto * gb_topic = new QGroupBox("센서 / 출력 (Hz)");
  topic_grid_ = new QGridLayout(gb_topic);

  auto * gb_log = new QGroupBox("로그");
  auto * log_lay = new QVBoxLayout(gb_log);
  cb_log_ = new QComboBox;
  log_ = new QPlainTextEdit;
  log_->setReadOnly(true);
  log_->setMaximumBlockCount(500);
  log_->setLineWrapMode(QPlainTextEdit::NoWrap);
  log_->setStyleSheet("font-family: monospace; font-size: 8pt;");
  log_->setMinimumHeight(140);
  log_lay->addWidget(cb_log_);
  log_lay->addWidget(log_, 1);

  auto * lay = new QVBoxLayout(this);
  lay->addWidget(lbl_conn_);
  lay->addWidget(gb_sys);
  lay->addWidget(gb_prof);
  lay->addWidget(gb_joy);
  lay->addWidget(lbl_msg_);
  lay->addWidget(gb_topic);
  lay->addWidget(gb_log, 1);

  connect(cb_log_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {refresh();});
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &SystemPanel::refresh);
}

void SystemPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/unicorn_manager/status", qos, [this](std_msgs::msg::String::ConstSharedPtr m) {
      const auto doc = QJsonDocument::fromJson(QByteArray::fromStdString(m->data));
      if (doc.isObject()) {status_ = doc.object(); t_status_ = nowSec();}
    });
  pub_ = node_->create_publisher<std_msgs::msg::String>("/unicorn_manager/cmd", 10);
  pc_locest_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/locest");
  joy_sub_ = node_->create_subscription<sensor_msgs::msg::Joy>(
    "/joy", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Joy::ConstSharedPtr) {
      const double t = nowSec();
      joy_last_ = t;
      joy_stamps_.push_back(t);
    });
  timer_->start(250);
}

void SystemPanel::send(const QString & op, const QString & profile, const QJsonObject & args)
{
  QJsonObject c{{"op", op}, {"profile", profile}, {"args", args}};
  std_msgs::msg::String m;
  m.data = QJsonDocument(c).toJson(QJsonDocument::Compact).toStdString();
  pub_->publish(m);
  lbl_msg_->setStyleSheet("color: gray;");
  lbl_msg_->setText(QString("→ %1 %2 ...").arg(op, profile));
}

QStringList SystemPanel::mapsFor(const QString & need) const
{
  QStringList out;
  for (const auto & v : status_.value("maps").toArray()) {
    const auto m = v.toObject();
    const QString name = m.value("name").toString();
    if (need.isEmpty()) {out << name; continue;}
    const QString want = QString(need).replace("{map}", name);
    for (const auto & f : m.value("files").toArray()) {
      if (f.toObject().value("path").toString() == want) {out << name; break;}
    }
  }
  return out;
}

void SystemPanel::buildRows(const QJsonArray & profiles)
{
  // clear
  while (auto * it = prof_grid_->takeAt(0)) {
    if (it->widget()) {it->widget()->deleteLater();}
    if (it->layout()) {
      while (auto * c = it->layout()->takeAt(0)) {
        if (c->widget()) {c->widget()->deleteLater();}
        delete c;
      }
      it->layout()->deleteLater();
    }
    delete it;
  }
  rows_.clear();
  live_.clear();   // their widgets go with the old rows
  const QString cur_log = cb_log_->currentData().toString();
  cb_log_->blockSignals(true);
  cb_log_->clear();

  int r = 0;
  for (const auto & v : profiles) {
    const auto p = v.toObject();
    const QString name = p.value("name").toString();
    Row row;
    row.led = new QLabel; row.led->setTextFormat(Qt::RichText);
    row.label = new QLabel("<b>" + p.value("label").toString() + "</b>");
    row.label->setTextFormat(Qt::RichText);
    row.state = new QLabel; row.state->setTextFormat(Qt::RichText);
    row.start = new QPushButton("Start");
    row.stop = new QPushButton("Stop");
    row.kill = new QPushButton("외부 종료");
    row.kill->setToolTip("패널 밖에서 켜진 같은 프로세스를 종료 (SIGINT → 3초 후 SIGKILL)");
    row.start->setStyleSheet("QPushButton:enabled{color:#2e7d32;font-weight:bold}");
    row.stop->setStyleSheet("QPushButton:enabled{color:#c62828;font-weight:bold}");

    prof_grid_->addWidget(row.led, r, 0);
    prof_grid_->addWidget(row.label, r, 1);
    prof_grid_->addWidget(row.start, r, 2);
    prof_grid_->addWidget(row.stop, r, 3);
    prof_grid_->addWidget(row.kill, r, 4);
    prof_grid_->addWidget(row.state, r + 1, 1, 1, 4);

    // arguments
    int ar = r + 2;
    const auto spec = p.value("arg_spec").toArray();
    for (int i = 0; i < spec.size(); ++i) {
      const auto a = spec[i].toObject();
      ArgWidget aw;
      aw.name = a.value("name").toString();
      aw.type = a.value("type").toString();
      aw.need = a.value("need").toString();
      auto * h = new QHBoxLayout;
      if (aw.type != "bool") {h->addWidget(new QLabel(aw.name));}
      if (aw.type == "bool") {
        // checkbox, remembered per profile/arg like the other inputs
        const QString key = name + "/" + aw.name;
        aw.check = new QCheckBox(a.value("label").toString().isEmpty() ? aw.name : a.value("label").toString());
        aw.check->setChecked(last_map_.count(key) ? last_map_[key] == "true" :
          a.value("default").toString().toLower() == "true");
        connect(aw.check, &QCheckBox::toggled, this,
          [this, key](bool on) {last_map_[key] = on ? "true" : "false";});
        h->addWidget(aw.check);
        h->addStretch(1);
      } else if (aw.type == "map") {
        aw.combo = new QComboBox;
        aw.combo->setMinimumContentsLength(14);
        aw.combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        auto * browse = new QPushButton("📂 찾아보기");
        const size_t idx = row.args.size();
        connect(browse, &QPushButton::clicked, this, [this, name, idx]() {browseMap(name, idx);});
        connect(aw.combo, QOverload<int>::of(&QComboBox::activated), this,
          [this, name, c = aw.combo](int) {last_map_[name] = c->currentText();});
        h->addWidget(aw.combo, 1);
        h->addWidget(browse);
      } else if (aw.type == "dir") {
        // editable: pick ~/bags or a sub-folder, or type a new path (created on start)
        aw.combo = new QComboBox;
        aw.combo->setEditable(true);
        aw.combo->setInsertPolicy(QComboBox::NoInsert);
        aw.combo->setToolTip("차량의 녹화 폴더. 목록 = ~/bags 와 그 하위 폴더. 새 경로를 직접 써도 됨 (자동 생성)");
        aw.combo->setEditText(last_map_.count(name + "/" + aw.name) ? last_map_[name + "/" + aw.name]
                                                                     : a.value("default").toString());
        connect(aw.combo, &QComboBox::currentTextChanged, this,
          [this, key = name + "/" + aw.name](const QString & t) {last_map_[key] = t;});
        auto * browse = new QPushButton("📂 찾아보기");
        const size_t idx = row.args.size();
        connect(browse, &QPushButton::clicked, this, [this, name, idx]() {browseDir(name, idx);});
        h->addWidget(aw.combo, 1);
        h->addWidget(browse);
      } else {
        aw.edit = new QLineEdit;
        aw.edit->setPlaceholderText(aw.type == "name" ?
          "비우면 자동: " + a.value("auto").toString() : a.value("default").toString());
        h->addWidget(aw.edit, 1);
      }
      prof_grid_->addLayout(h, ar++, 1, 1, 4);
      row.args.push_back(aw);
    }
    if (name == "locest_curve") {
      addLive(ar, "submap", "/locest", "est.two_sub_T", 0.5, 2, 20, 5.0, "s",
        "locest가 최근 몇 초의 스캔(라이다 오도메트리 로컬맵 = 서브맵)을 맵에 맞추는지");
    }
    if (name == "locest_curve" || name == "locest_simple") {
      addLive(ar, "scan range", "/locest", "est.max_range", 0.5, 4, 30, 12.0, "m",
        "locest가 쓰는 스캔 최대 거리 (이보다 먼 빔은 버림)");
    }
    if (name == "obstacles") {
      addLive(ar, "margin", "/obstacles", "margin", 0.05, 0, 12, 0.30, "m",
        "맵 경계에서 이만큼 트랙 안쪽에 있는 스캔 점만 장애물 후보 (벽 오차 / 위치 오차를 흡수)");
      addLive(ar, "confirm", "/obstacles", "confirm", 1.0, 1, 20, 3.0, "scans",
        "같은 물체가 이만큼 연속 스캔에서 보여야 장애물로 취급", true);
    }
    if (r > 0) {
      // thin separator above each profile
    }

    connect(row.start, &QPushButton::clicked, this, [this, name]() {
        auto & rw = rows_[name];
        QJsonObject args;
        for (const auto & aw : rw.args) {
          const QString v = aw.check ? QString(aw.check->isChecked() ? "true" : "false") :
            aw.combo ? aw.combo->currentText() : aw.edit->text().trimmed();
          if (!v.isEmpty()) {args[aw.name] = v;}
        }
        send("start", name, args);
        cb_log_->setCurrentIndex(cb_log_->findData(name));
      });
    connect(row.stop, &QPushButton::clicked, this, [this, name]() {send("stop", name);});
    connect(row.kill, &QPushButton::clicked, this, [this, name]() {
        if (QMessageBox::question(this, "외부 프로세스 종료",
          name + ": 패널 밖에서 켜진 프로세스를 종료할까요?") == QMessageBox::Yes)
        {
          send("kill_external", name);
        }
      });

    rows_[name] = row;
    cb_log_->addItem(p.value("label").toString(), name);
    r = ar + 1;
  }
  const int i = cb_log_->findData(cur_log);
  cb_log_->setCurrentIndex(i >= 0 ? i : 0);
  cb_log_->blockSignals(false);
  updateMapCombos();
}

void SystemPanel::updateMapCombos()
{
  for (auto & [name, row] : rows_) {
    for (auto & aw : row.args) {
      if (!aw.combo) {continue;}
      if (aw.type == "dir") {
        QStringList dirs;
        for (const auto & d : status_.value("bag_dirs").toArray()) {dirs << d.toString();}
        QStringList have;
        for (int i = 0; i < aw.combo->count(); ++i) {have << aw.combo->itemText(i);}
        if (have != dirs) {
          const QString keep = aw.combo->currentText();
          aw.combo->blockSignals(true);
          aw.combo->clear();
          aw.combo->addItems(dirs);
          aw.combo->setEditText(keep);
          aw.combo->blockSignals(false);
        }
        continue;
      }
      const QStringList maps = mapsFor(aw.need);
      QStringList have;
      for (int i = 0; i < aw.combo->count(); ++i) {have << aw.combo->itemText(i);}
      if (have == maps) {continue;}
      const QString keep = last_map_.count(name) ? last_map_[name] : aw.combo->currentText();
      aw.combo->clear();
      aw.combo->addItems(maps);
      const int i = aw.combo->findText(keep);
      if (i >= 0) {aw.combo->setCurrentIndex(i);}
    }
  }
}

void SystemPanel::updateRows(const QJsonArray & profiles)
{
  std::map<QString, bool> group_busy;
  for (const auto & v : profiles) {
    const auto p = v.toObject();
    const QString st = p.value("state").toString();
    if (!p.value("group").toString().isEmpty() && (st == "running" || st == "external")) {
      group_busy[p.value("group").toString()] = true;
    }
  }
  for (const auto & v : profiles) {
    const auto p = v.toObject();
    const QString name = p.value("name").toString();
    if (!rows_.count(name)) {continue;}
    auto & row = rows_[name];
    const QString st = p.value("state").toString();
    QString color = "#9e9e9e", text = "꺼짐";
    if (st == "running") {
      color = "#2e7d32";
      const int up = static_cast<int>(p.value("uptime").toDouble());
      text = QString("실행 중 %1:%2 (pid %3)").arg(up / 60).arg(up % 60, 2, 10, QChar('0'))
        .arg(p.value("pid").toInt());
      QStringList a;
      const auto args = p.value("args").toObject();
      for (auto it = args.begin(); it != args.end(); ++it) {a << it.key() + "=" + it.value().toString();}
      if (!a.isEmpty()) {text += " &nbsp; " + a.join(", ");}
    } else if (st == "stopping") {
      color = "#f9a825"; text = "종료 중...";
    } else if (st == "external") {
      color = "#1565c0";
      QStringList pids;
      for (const auto & x : p.value("external_pids").toArray()) {pids << QString::number(x.toInt());}
      text = "패널 밖에서 실행 중 (pid " + pids.mid(0, 4).join(" ") + ") — 끄려면 '외부 종료'";
    } else if (st == "crashed") {
      color = "#c62828";
      text = QString("비정상 종료 (code %1) — 로그 확인").arg(p.value("exit_code").toInt());
    }
    row.led->setText(led(color));
    row.state->setText("<span style='color:gray'>" + text + "</span>");
    const bool grp_blocked = !p.value("group").toString().isEmpty() &&
      group_busy[p.value("group").toString()] && st != "running";
    row.start->setEnabled(st == "stopped" || st == "crashed");
    if (grp_blocked) {row.start->setEnabled(false);}
    row.stop->setEnabled(st == "running");
    row.kill->setVisible(st == "external");
    for (auto & aw : row.args) {
      if (aw.combo) {aw.combo->setEnabled(st != "running");}
      if (aw.edit) {aw.edit->setEnabled(st != "running");}
    }
  }
}

void SystemPanel::updateTopics(const QJsonArray & topics)
{
  int r = static_cast<int>(topic_rows_.size());
  for (const auto & v : topics) {
    const auto t = v.toObject();
    const QString topic = t.value("topic").toString();
    if (!topic_rows_.count(topic)) {
      auto * l = new QLabel; l->setTextFormat(Qt::RichText);
      auto * h = new QLabel; h->setTextFormat(Qt::RichText);
      h->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
      topic_grid_->addWidget(l, r / 2, (r % 2) * 2);
      topic_grid_->addWidget(h, r / 2, (r % 2) * 2 + 1);
      topic_rows_[topic] = {l, h};
      ++r;
    }
    const double hz = t.value("hz").toDouble();
    const double exp = t.value("expected").toDouble();
    QString color = "#9e9e9e";
    if (exp > 0) {color = hz >= 0.8 * exp ? "#2e7d32" : (hz > 0 ? "#f9a825" : "#c62828");}
    else if (hz > 0) {color = "#2e7d32";}
    auto & [l, h] = topic_rows_[topic];
    l->setText(led(color) + " " + t.value("label").toString());
    l->setToolTip(topic);
    h->setText(QString("<b>%1</b>%2").arg(hz, 0, 'f', hz < 20 ? 1 : 0)
      .arg(exp > 0 ? QString(" / %1").arg(exp) : QString()));
  }
}

void SystemPanel::updateSystem(const QJsonObject & s)
{
  auto has = [&](const char * k) {return s.contains(k);};
  auto num = [&](const char * k) {return s.value(k).toDouble();};
  // battery (VESC input voltage)
  if (has("battery_v")) {
    const double v = num("battery_v"), cell = num("cell_v");
    const double warn = num("cell_warn"), crit = num("cell_crit");
    const QString color = cell <= crit ? "#c62828" : (cell <= warn ? "#f9a825" : "#2e7d32");
    QString t = led(color) + QString(" 배터리 <span style='font-size:15pt;color:%1'><b>%2 V</b></span>"
                                     " &nbsp; 셀당 <b>%3 V</b> (%4S)")
      .arg(color).arg(v, 0, 'f', 2).arg(cell, 0, 'f', 2).arg(s.value("cells").toInt());
    if (cell <= crit) {t += " &nbsp; <span style='color:#c62828'><b>즉시 충전/교체</b></span>";}
    else if (cell <= warn) {t += " &nbsp; <span style='color:#f9a825'><b>배터리 낮음</b></span>";}
    // this VESC firmware/driver reports temperatures as exactly 0 -> hide them then
    const bool temps = num("temp_fet") != 0.0 || num("temp_motor") != 0.0;
    t += QString("<br><span style='color:gray'>입력 %1 A, %2 W%3%4</span>")
      .arg(num("current_in"), 0, 'f', 1).arg(num("power_w"), 0, 'f', 0)
      .arg(temps ? QString(" &nbsp; VESC FET %1°C, 모터 %2°C").arg(num("temp_fet"), 0, 'f', 0)
                   .arg(num("temp_motor"), 0, 'f', 0) : QString())
      .arg(s.value("vesc_fault").toInt() ? QString(", <span style='color:#c62828'>fault %1</span>")
           .arg(s.value("vesc_fault").toInt()) : QString());
    lbl_bat_->setText(t);
  } else {
    lbl_bat_->setText(led("#9e9e9e") + " 배터리 <b>--</b> <span style='color:gray'>(VESC 데이터 없음 — low_level 꺼짐?)</span>");
  }
  // computer
  QStringList parts;
  if (has("cpu_temp")) {
    const double t = num("cpu_temp");
    const QString c = t >= 90 ? "#c62828" : (t >= 80 ? "#f9a825" : "inherit");
    parts << QString("CPU <span style='color:%1'><b>%2°C</b></span>").arg(c).arg(t, 0, 'f', 0);
  }
  if (has("cpu_pct")) {parts << QString("사용률 <b>%1%</b>").arg(num("cpu_pct"), 0, 'f', 0);}
  if (has("load1")) {parts << QString("load %1/%2").arg(num("load1"), 0, 'f', 1).arg(s.value("ncpu").toInt());}
  if (has("mem_pct")) {
    parts << QString("메모리 <b>%1%</b> (%2 GB)").arg(num("mem_pct"), 0, 'f', 0).arg(num("mem_total_gb"), 0, 'f', 0);
  }
  if (has("disk_free_gb")) {
    const double f = num("disk_free_gb");
    parts << QString("디스크 여유 <span style='color:%1'><b>%2 GB</b></span>")
      .arg(f < 10 ? "#c62828" : (f < 30 ? "#f9a825" : "inherit")).arg(f, 0, 'f', 0);
  }
  lbl_sys_->setText(parts.join(" &nbsp;·&nbsp; "));
}

SystemPanel::~SystemPanel()
{
  // the joy_node this panel started goes with it (strays started elsewhere are left alone)
  if (joy_proc_ && joy_proc_->state() != QProcess::NotRunning) {
    ::kill(static_cast<pid_t>(joy_proc_->processId()), SIGINT);
    if (!joy_proc_->waitForFinished(1500)) {joy_proc_->kill(); joy_proc_->waitForFinished(500);}
  }
}

QList<qint64> SystemPanel::joyPids() const
{
  QList<qint64> out;
  const uid_t me = ::getuid();
  for (const QString & d : QDir("/proc").entryList(QDir::Dirs | QDir::NoDotAndDotDot)) {
    bool ok = false;
    const qint64 pid = d.toLongLong(&ok);
    if (!ok) {continue;}
    QFile f("/proc/" + d + "/cmdline");
    if (!f.open(QIODevice::ReadOnly)) {continue;}
    const QByteArray argv0 = f.readAll().split('\0').value(0);
    if (!argv0.endsWith("/lib/joy/joy_node")) {continue;}
    QFile st("/proc/" + d + "/status");
    if (!st.open(QIODevice::ReadOnly)) {continue;}
    for (const QByteArray & l : st.readAll().split('\n')) {
      if (l.startsWith("Uid:")) {
        if (l.simplified().split(' ').value(1).toUInt() == me) {out << pid;}
        break;
      }
    }
  }
  return out;
}

void SystemPanel::joyStart()
{
  if (!joyPids().isEmpty()) {return;}
  if (!joy_proc_) {joy_proc_ = new QProcess(this);}
  if (joy_proc_->state() != QProcess::NotRunning) {return;}
  QDir().mkpath(QDir::homePath() + "/.ros/log");
  joy_proc_->setProcessChannelMode(QProcess::MergedChannels);
  joy_proc_->setStandardOutputFile(QDir::homePath() + "/.ros/log/unicorn_joy_nuc2.log", QIODevice::Append);
  // exec: the panel owns joy_node itself (a "ros2 run" wrapper would leave it orphaned when killed)
  joy_proc_->start("/bin/bash", {"-c", "exec \"$(ros2 pkg prefix joy)/lib/joy/joy_node\" --ros-args "
    "-p autorepeat_rate:=30.0 -p deadzone:=0.05"});
  joy_pid_check_ = -1;
}

void SystemPanel::joyStop()
{
  const auto pids = joyPids();
  for (const qint64 pid : pids) {::kill(static_cast<pid_t>(pid), SIGINT);}
  QTimer::singleShot(2000, this, [this, pids] {
    const auto left = joyPids();
    for (const qint64 pid : pids) {if (left.contains(pid)) {::kill(static_cast<pid_t>(pid), SIGKILL);}}
    joy_pid_check_ = -1;
  });
  joy_pid_check_ = -1;
}

void SystemPanel::joyRefresh()
{
  if (!joy_enabled_) {return;}
  const double t = nowSec();
  if (t - joy_pid_check_ > 1.0) {joy_pids_cache_ = joyPids(); joy_pid_check_ = t;}
  const bool pad = !QDir("/dev/input").entryList({"js*"}, QDir::System).isEmpty();
  if (joy_auto_ && !joy_auto_done_) {
    joy_auto_done_ = true;
    if (pad && joy_pids_cache_.isEmpty()) {joyStart(); joy_pids_cache_ = joyPids();}
  }
  while (!joy_stamps_.empty() && t - joy_stamps_.front() > 2.0) {joy_stamps_.erase(joy_stamps_.begin());}
  const double hz = joy_stamps_.size() / 2.0;
  const auto & pids = joy_pids_cache_;
  const bool ours = joy_proc_ && joy_proc_->state() != QProcess::NotRunning;
  QString color = "#9e9e9e", text = "꺼짐";
  if (!pids.isEmpty()) {
    QStringList ps;
    for (const qint64 p : pids) {ps << QString::number(p);}
    color = (pids.size() > 1 || !pad) ? "#f9a825" : "#2e7d32";
    text = QString("실행 중 (pid %1)%2").arg(ps.join(" "), ours ? "" : " — 패널 밖에서 켜짐");
    if (pids.size() > 1) {text += " — <b>여러 개 실행 중: Stop 후 Start</b>";}
  }
  text += pad ? " &nbsp; 패드 연결됨" : " &nbsp; <b>패드 없음</b> (/dev/input/js*)";
  text += QString(" &nbsp; /joy %1 Hz").arg(hz, 0, 'f', 0);
  if (joy_last_ > 0 && t - joy_last_ > 1.0) {text += QString(" (마지막 %1 s 전)").arg(t - joy_last_, 0, 'f', 0);}
  joy_led_->setText(led(color));
  joy_state_->setText("<span style='color:gray'>" + text + "</span>");
  joy_start_->setEnabled(pids.isEmpty());
  joy_stop_->setEnabled(!pids.isEmpty());
}

std::shared_ptr<rclcpp::AsyncParametersClient> SystemPanel::paramClient(const std::string & node)
{
  auto & c = pcs_[node];
  if (!c && node_) {c = std::make_shared<rclcpp::AsyncParametersClient>(node_, node);}
  return c;
}

void SystemPanel::addLive(int & row, const QString & label, const std::string & node, const std::string & param,
  double step, int lo, int hi, double init, const QString & unit, const QString & tip, bool integer)
{
  // a live /locest parameter as a slider line under a profile row, like an argument line (2026-12-02)
  LiveSlider ls;
  ls.node = node; ls.param = param; ls.integer = integer; ls.step = step; ls.unit = unit;
  ls.read = std::make_shared<std::atomic<double>>(-1.0);
  ls.result = std::make_shared<std::atomic<int>>(0);
  auto * h = new QHBoxLayout;
  h->addWidget(new QLabel(label));
  ls.slider = new QSlider(Qt::Horizontal);
  ls.slider->setRange(lo, hi);          // x step
  ls.slider->setSingleStep(1);
  ls.slider->setPageStep(2);
  ls.slider->setTickPosition(QSlider::TicksBelow);
  ls.slider->setTickInterval(2);
  ls.slider->setValue(static_cast<int>(std::lround(init / step)));
  ls.slider->setEnabled(false);
  ls.slider->setToolTip(tip + ". locest 실행 중에만 바뀜, 놓는 순간 적용 (재시작 불필요)");
  ls.value = new QLabel(QString::number(init, 'f', integer ? 0 : (step < 0.1 ? 2 : 1)) + " " + unit);
  ls.value->setMinimumWidth(48);
  ls.state = new QLabel;
  ls.state->setStyleSheet("color: gray;");
  h->addWidget(ls.slider, 1);
  h->addWidget(ls.value);
  h->addWidget(ls.state);
  prof_grid_->addLayout(h, row++, 1, 1, 4);
  const size_t i = live_.size();
  live_.push_back(ls);
  connect(ls.slider, &QSlider::valueChanged, this, [this, i](int val) {
      if (i >= live_.size()) {return;}
      auto & l = live_[i];
      l.value->setText(QString::number(val * l.step, 'f', l.integer ? 0 : (l.step < 0.1 ? 2 : 1)) + " " + l.unit);
      if (!l.slider->isSliderDown()) {liveSend(i);}   // keyboard / click on the track
    });
  connect(ls.slider, &QSlider::sliderReleased, this, [this, i] {liveSend(i);});
}

void SystemPanel::liveRefresh()
{
  // every slider follows the value locest really uses (read every 2 s): after a locest restart, or a set that did
  // not arrive, it shows the node's value, not a stale one (2026-12-02, rec_1202_1844)
  const double now = nowSec();
  for (auto & l : live_) {
    auto pc = paramClient(l.node);
    if (!pc) {continue;}
    const bool up = pc->service_is_ready();
    if (!up) {
      l.synced = false;
      l.slider->setEnabled(false);
      l.state->setStyleSheet("color: gray;");
      l.state->setText(QString::fromStdString("(" + l.node.substr(1) + " 꺼짐)"));
      continue;
    }
    const double r = l.read->exchange(-1.0);
    if (r > 0 && !l.slider->isSliderDown()) {
      const int want = static_cast<int>(std::lround(r / l.step));
      if (!l.synced || want != l.slider->value()) {
        l.state->setStyleSheet(l.synced ? "color:#ef6c00;" : "color: gray;");
        l.state->setText(l.synced ? "locest 값으로 맞춤" : "");
        l.slider->blockSignals(true);
        l.slider->setValue(want);
        l.slider->blockSignals(false);
      }
      l.value->setText(QString::number(r, 'f', l.integer ? 0 : (l.step < 0.1 ? 2 : 1)) + " " + l.unit);
      l.slider->setEnabled(true);
      l.synced = true;
    }
    const int res = l.result->exchange(0);
    if (res == 1) {
      l.state->setStyleSheet("color:#2e7d32;");
      l.state->setText("적용됨");
    } else if (res == -1) {
      l.state->setStyleSheet("color:#c62828;");
      l.state->setText("실패");
      l.state->setToolTip(QString::fromStdString(l.node + " 가 " + l.param + " 를 모름 — 차 코드 업데이트 필요"));
      l.synced = false;                    // read the real value again
    }
    if (!l.slider->isSliderDown() && now - l.poll > (l.synced ? 2.0 : 1.0)) {
      l.poll = now;
      auto rd = l.read;
      pc->get_parameters({l.param}, [rd](std::shared_future<std::vector<rclcpp::Parameter>> f) {
          try {
            const auto ps = f.get();
            if (ps.empty()) {return;}
            if (ps[0].get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {*rd = ps[0].as_double();}
            if (ps[0].get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {*rd = static_cast<double>(ps[0].as_int());}
          } catch (...) {}
        });
    }
  }
}

void SystemPanel::liveSend(size_t i)
{
  if (i >= live_.size() || !live_[i].synced) {return;}
  auto & l = live_[i];
  auto pc = paramClient(l.node);
  if (!pc || !pc->service_is_ready()) {return;}
  l.state->setStyleSheet("color: gray;");
  l.state->setText("...");
  auto res = l.result;
  const auto p = l.integer ? rclcpp::Parameter(l.param, static_cast<int64_t>(l.slider->value() * l.step + 0.5))
                           : rclcpp::Parameter(l.param, l.slider->value() * l.step);
  pc->set_parameters({p},
    [res](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
      bool ok = false;
      try {const auto rs = f.get(); ok = !rs.empty() && rs[0].successful;} catch (...) {}
      *res = ok ? 1 : -1;
    });
}

void SystemPanel::refresh()
{
  joyRefresh();
  liveRefresh();
  const double age = t_status_ < 0 ? 1e9 : nowSec() - t_status_;
  if (age > 3.0) {
    lbl_conn_->setText(led("#c62828") + " <b>차량 매니저 연결 안 됨</b> — 차량 와이파이 / unicorn-manager 서비스 확인");
    prof_box_->setEnabled(false);
    sys_box_->setEnabled(false);
    return;
  }
  prof_box_->setEnabled(true);
  sys_box_->setEnabled(true);
  lbl_conn_->setText(led("#2e7d32") + QString(" 차량 <b>%1</b> 연결됨 &nbsp; <span style='color:gray'>맵 폴더 %2</span>")
    .arg(status_.value("host").toString(), status_.value("maps_dir").toString()));

  const auto profiles = status_.value("profiles").toArray();
  QString sig;
  for (const auto & v : profiles) {sig += v.toObject().value("name").toString() + ";";}
  if (sig != sig_) {sig_ = sig; buildRows(profiles);}
  updateMapCombos();
  updateRows(profiles);
  updateTopics(status_.value("topics").toArray());
  updateSystem(status_.value("system").toObject());

  const QString msg = status_.value("msg").toString();
  if (!msg.isEmpty()) {
    lbl_msg_->setStyleSheet(msg.startsWith("오류") ? "color:#c62828;" : "color:#2e7d32;");
    lbl_msg_->setText(msg);
  }

  // log of the selected profile
  const QString want = cb_log_->currentData().toString();
  for (const auto & v : profiles) {
    const auto p = v.toObject();
    if (p.value("name").toString() != want) {continue;}
    QStringList lines;
    for (const auto & l : p.value("log").toArray()) {lines << l.toString();}
    const QString text = lines.join("\n");
    if (text != log_->toPlainText()) {
      auto * sb = log_->verticalScrollBar();
      const bool at_end = sb->value() >= sb->maximum() - 2;
      log_->setPlainText(text);
      if (at_end) {sb->setValue(sb->maximum());}
    }
  }
}

void SystemPanel::browseMap(const QString & profile, size_t arg_index)
{
  if (!rows_.count(profile) || arg_index >= rows_[profile].args.size()) {return;}
  auto & aw = rows_[profile].args[arg_index];
  const QStringList ok = mapsFor(aw.need);

  QDialog dlg(this);
  dlg.setWindowTitle("맵 선택 — " + status_.value("maps_dir").toString());
  dlg.resize(620, 420);
  auto * tree = new QTreeWidget;
  tree->setHeaderLabels({"이름", "종류 / 크기", "수정 시각"});
  tree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  QTreeWidgetItem * sel = nullptr;
  for (const auto & v : status_.value("maps").toArray()) {
    const auto m = v.toObject();
    const QString name = m.value("name").toString();
    QStringList kinds;
    if (m.value("cells").toBool()) {kinds << "셀맵";}
    if (m.value("curve").toBool()) {kinds << "곡선맵";}
    if (m.value("raceline").toBool()) {kinds << "레이스라인";}
    auto * it = new QTreeWidgetItem(tree, {"📁 " + name, kinds.join(" + "),
        QDateTime::fromSecsSinceEpoch(static_cast<qint64>(m.value("mtime").toDouble()))
        .toString("yyyy-MM-dd hh:mm")});
    it->setData(0, Qt::UserRole, name);
    const bool usable = ok.contains(name);
    if (!usable) {
      it->setForeground(0, QBrush(Qt::gray));
      it->setToolTip(0, "이 프로필에 필요한 파일 없음: " + QString(aw.need).replace("{map}", name));
      it->setFlags(it->flags() & ~Qt::ItemIsSelectable);
    }
    for (const auto & fv : m.value("files").toArray()) {
      const auto f = fv.toObject();
      auto * c = new QTreeWidgetItem(it, {"   " + f.value("path").toString(),
          humanSize(f.value("size").toDouble()),
          QDateTime::fromSecsSinceEpoch(static_cast<qint64>(f.value("mtime").toDouble()))
          .toString("yyyy-MM-dd hh:mm")});
      c->setFlags(c->flags() & ~Qt::ItemIsSelectable);
    }
    if (name == aw.combo->currentText()) {sel = it;}
  }
  if (sel) {tree->setCurrentItem(sel); sel->setExpanded(true);}
  auto * need = new QLabel("필요 파일: <b>" + (aw.need.isEmpty() ? QString("-") : aw.need) + "</b>"
    " &nbsp; (회색 = 이 프로필에 못 씀)");
  auto * bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  connect(tree, &QTreeWidget::itemDoubleClicked, &dlg, [&dlg](QTreeWidgetItem * it, int) {
      if (!it->parent() && (it->flags() & Qt::ItemIsSelectable)) {dlg.accept();}
    });
  auto * l = new QVBoxLayout(&dlg);
  l->addWidget(need);
  l->addWidget(tree, 1);
  l->addWidget(bb);
  if (dlg.exec() != QDialog::Accepted) {return;}
  auto * it = tree->currentItem();
  if (!it) {return;}
  if (it->parent()) {it = it->parent();}
  const QString name = it->data(0, Qt::UserRole).toString();
  if (!ok.contains(name)) {return;}
  // rows_ may have been rebuilt while the dialog was open
  if (rows_.count(profile) && arg_index < rows_[profile].args.size() && rows_[profile].args[arg_index].combo) {
    auto * c = rows_[profile].args[arg_index].combo;
    c->setCurrentIndex(c->findText(name));
  }
  last_map_[profile] = name;
}

void SystemPanel::browseDir(const QString & profile, size_t arg_index)
{
  if (!rows_.count(profile) || arg_index >= rows_[profile].args.size()) {return;}
  QString start = rows_[profile].args[arg_index].combo->currentText().trimmed();
  if (start.isEmpty()) {start = "~/bags";}

  QDialog dlg(this);
  dlg.setWindowTitle("녹화 폴더 선택 — 차량 파일 시스템");
  dlg.resize(820, 520);

  // places (left)
  auto * places = new QListWidget;
  places->setMaximumWidth(230);
  auto addPlace = [&](const QString & text, const QString & path, const QString & tip = QString()) {
      auto * it = new QListWidgetItem(text, places);
      it->setData(Qt::UserRole, path);
      if (!tip.isEmpty()) {it->setToolTip(tip);}
    };
  addPlace("🏠 홈 (~)", "~");
  addPlace("📦 백 폴더 (~/bags)", "~/bags");
  for (const auto & v : status_.value("drives").toArray()) {
    const auto d = v.toObject();
    addPlace(QString("💾 %1  (%2 남음)").arg(d.value("label").toString(), humanSize(d.value("free").toDouble())),
      d.value("path").toString(),
      QString("%1  %2  전체 %3%4").arg(d.value("path").toString(), d.value("fs").toString(),
        humanSize(d.value("size").toDouble()), d.value("writable").toBool() ? "" : "  (쓰기 불가)"));
  }
  addPlace("🖥 루트 (/)", "/");

  // path bar
  auto * path_edit = new QLineEdit;
  auto * btn_up = new QPushButton("⬆ 위로");
  auto * btn_go = new QPushButton("이동");
  auto * top = new QHBoxLayout;
  top->addWidget(btn_up); top->addWidget(path_edit, 1); top->addWidget(btn_go);

  // entries
  auto * list = new QTreeWidget;
  list->setHeaderLabels({"이름", "크기 / 길이", "수정 시각"});
  list->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  list->setRootIsDecorated(false);
  auto * info = new QLabel; info->setTextFormat(Qt::RichText);
  auto * target = new QLabel; target->setTextFormat(Qt::RichText);
  auto * btn_new = new QPushButton("새 폴더…");
  btn_new->setToolTip("지금 폴더 아래 새 폴더 (녹화 시작할 때 차량에서 만들어짐)");

  QString cur, requested, pending_new;
  auto when = [](double t) {return QDateTime::fromSecsSinceEpoch(static_cast<qint64>(t)).toString("yyyy-MM-dd hh:mm");};
  auto chosen = [&]() -> QString {
      auto * it = list->currentItem();
      if (it && it->data(0, Qt::UserRole + 1).toString() == "dir") {return it->data(0, Qt::UserRole).toString();}
      return cur;
    };
  auto updateTarget = [&]() {
      const QString c = chosen();
      target->setText(c.isEmpty() ? QString() : "녹화 위치: <b>" + c.toHtmlEscaped() + "/&lt;이름&gt;</b>");
    };
  auto join = [](const QString & dir, const QString & nm) {return dir.endsWith('/') ? dir + nm : dir + "/" + nm;};
  auto navigate = [&](QString path) {
      path = path.trimmed();
      while (path.size() > 1 && path.endsWith('/')) {path.chop(1);}
      if (path.isEmpty()) {return;}
      requested = path;
      path_edit->setText(path);
      list->clear();
      info->setText("<span style='color:gray'>불러오는 중...</span>");
      send("list_dir", "", QJsonObject{{"path", path}});
    };
  // apply a listing when it arrives (status is spun while the dialog is open)
  QTimer poll;
  connect(&poll, &QTimer::timeout, &dlg, [&]() {
      if (requested.isEmpty()) {return;}
      const auto L = status_.value("dir_listing").toObject();
      if (L.isEmpty() || (L.value("path").toString() != requested && L.value("abs").toString() != requested)) {return;}
      requested.clear();
      cur = L.value("path").toString();
      path_edit->setText(cur);
      list->clear();
      if (!L.value("error").toString().isEmpty()) {
        info->setText("<span style='color:#c62828'>열 수 없음: " + L.value("error").toString().toHtmlEscaped() + "</span>");
        updateTarget();
        return;
      }
      int nd = 0, nb = 0;
      for (const auto & v : L.value("entries").toArray()) {
        const auto e = v.toObject();
        const QString nm = e.value("name").toString(), full = join(cur, nm);
        QTreeWidgetItem * it;
        if (e.value("kind").toString() == "dir") {
          it = new QTreeWidgetItem(list, {"📁 " + nm, "", when(e.value("mtime").toDouble())});
          it->setData(0, Qt::UserRole + 1, "dir"); ++nd;
        } else {
          const double dur = e.value("duration").toDouble();
          it = new QTreeWidgetItem(list, {"🎞 " + nm, humanSize(e.value("size").toDouble()) +
            (dur > 0 ? QString(" / %1:%2").arg(int(dur) / 60).arg(int(dur) % 60, 2, 10, QChar('0')) : QString()),
            when(e.value("mtime").toDouble())});
          for (int c = 0; c < 3; ++c) {it->setForeground(c, QBrush(Qt::gray));}
          it->setFlags(it->flags() & ~Qt::ItemIsSelectable);
          it->setData(0, Qt::UserRole + 1, "bag"); ++nb;
        }
        it->setData(0, Qt::UserRole, full);
      }
      if (!pending_new.isEmpty() && join(cur, pending_new).size()) {pending_new.clear();}
      const bool w = L.value("writable").toBool();
      info->setText(QString("폴더 %1개, 백 %2개 &nbsp;|&nbsp; 남은 공간 <b>%3</b> &nbsp;|&nbsp; 드라이브 %4 &nbsp;|&nbsp; %5")
        .arg(nd).arg(nb).arg(L.value("free").isNull() ? QString("?") : humanSize(L.value("free").toDouble()))
        .arg(L.value("mount").toString().toHtmlEscaped())
        .arg(w ? "<span style='color:#2e7d32'>쓰기 가능</span>" : "<span style='color:#c62828'><b>쓰기 불가</b></span>"));
      updateTarget();
    });
  poll.start(100);

  connect(places, &QListWidget::itemClicked, &dlg, [&](QListWidgetItem * it) {navigate(it->data(Qt::UserRole).toString());});
  connect(btn_go, &QPushButton::clicked, &dlg, [&]() {navigate(path_edit->text());});
  connect(path_edit, &QLineEdit::returnPressed, &dlg, [&]() {navigate(path_edit->text());});
  connect(btn_up, &QPushButton::clicked, &dlg, [&]() {
      if (cur.isEmpty() || cur == "/") {return;}
      QString p = cur;
      if (p == "~") {p = QString::fromStdString(std::string("/home"));}
      else {p = p.section('/', 0, -2); if (p.isEmpty()) {p = "/";}}
      navigate(p);
    });
  connect(list, &QTreeWidget::itemDoubleClicked, &dlg, [&](QTreeWidgetItem * it, int) {
      if (it->data(0, Qt::UserRole + 1).toString() == "dir") {navigate(it->data(0, Qt::UserRole).toString());}
    });
  connect(list, &QTreeWidget::currentItemChanged, &dlg, [&](QTreeWidgetItem *, QTreeWidgetItem *) {updateTarget();});
  connect(btn_new, &QPushButton::clicked, &dlg, [&]() {
      if (cur.isEmpty()) {return;}
      bool ok = false;
      const QString nm = QInputDialog::getText(&dlg, "새 폴더", cur + "/ 아래 새 폴더 이름:", QLineEdit::Normal, QString(), &ok).trimmed();
      if (!ok || nm.isEmpty()) {return;}
      if (!QRegularExpression("^[^/\\x00-\\x1f'\"`$\\\;&|<>*?]+$").match(nm).hasMatch()) {
        QMessageBox::warning(&dlg, "새 폴더", "/ 와 특수문자(' \" ` $ \\ ; & | < > * ?)는 쓸 수 없어요.");
        return;
      }
      auto * it = new QTreeWidgetItem(list, {"📁 " + nm, "새 폴더 (녹화 시작 시 생성)", ""});
      it->setForeground(1, QBrush(QColor("#2e7d32")));
      it->setData(0, Qt::UserRole, join(cur, nm));
      it->setData(0, Qt::UserRole + 1, "dir");
      list->setCurrentItem(it);
    });

  auto * bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  bb->button(QDialogButtonBox::Ok)->setText("이 폴더에 녹화");
  connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  auto * right = new QVBoxLayout;
  right->addLayout(top);
  right->addWidget(list, 1);
  right->addWidget(info);
  auto * bottom = new QHBoxLayout;
  bottom->addWidget(btn_new);
  bottom->addWidget(target, 1);
  right->addLayout(bottom);
  auto * body = new QHBoxLayout;
  body->addWidget(places);
  body->addLayout(right, 1);
  auto * l = new QVBoxLayout(&dlg);
  l->addLayout(body, 1);
  l->addWidget(bb);

  navigate(start);
  if (dlg.exec() != QDialog::Accepted) {return;}
  const QString c = chosen();
  if (c.isEmpty()) {return;}
  if (rows_.count(profile) && arg_index < rows_[profile].args.size() && rows_[profile].args[arg_index].combo) {
    rows_[profile].args[arg_index].combo->setEditText(c);
  }
}

void SystemPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  for (const auto & [p, m] : last_map_) {config.mapSetValue("map_" + p, m);}
  if (joy_enabled_) {config.mapSetValue("laptop_joy", true); config.mapSetValue("laptop_joy_auto", joy_auto_);}
}

void SystemPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  for (const char * p : {"locest_curve", "locest_simple", "obstacles", "ff_locest", "record/dir"}) {
    QString m;
    if (config.mapGetString(QString("map_") + p, &m)) {last_map_[p] = m;}
  }
  bool b = false;
  if (config.mapGetBool("laptop_joy", &b)) {joy_enabled_ = b;}
  if (config.mapGetBool("laptop_joy_auto", &b)) {joy_auto_ = b;}
  joy_auto_cb_->blockSignals(true); joy_auto_cb_->setChecked(joy_auto_); joy_auto_cb_->blockSignals(false);
  joy_box_->setVisible(joy_enabled_);
}

}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::SystemPanel, rviz_common::Panel)
