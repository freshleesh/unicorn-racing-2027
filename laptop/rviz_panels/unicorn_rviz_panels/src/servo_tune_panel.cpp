#include "servo_tune_panel.hpp"

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <QJsonDocument>

#include <chrono>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include "shared_state.hpp"

namespace unicorn_rviz_panels
{

static const char * kOffset = "steering_angle_to_servo_offset";
static const char * kGain = "steering_angle_to_servo_gain";

ServoTunePanel::ServoTunePanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  ed_nodes_ = new QLineEdit("/vesc/ackermann_to_vesc_node, /vesc/vesc_to_odom_node");
  sp_offset_ = new QDoubleSpinBox;
  sp_offset_->setRange(0.0, 1.0);
  sp_offset_->setDecimals(4);
  sp_offset_->setSingleStep(0.001);
  sp_offset_->setValue(0.6263);
  sp_gain_ = new QDoubleSpinBox;
  sp_gain_->setRange(-5.0, 5.0);
  sp_gain_->setDecimals(4);
  sp_gain_->setSingleStep(0.01);
  sp_gain_->setValue(-1.2135);

  lbl_cur_ = new QLabel("현재: (읽기 전)");
  lbl_cur_->setTextFormat(Qt::RichText);
  lbl_sugg_ = new QLabel;
  lbl_sugg_->setTextFormat(Qt::RichText);
  lbl_status_ = new QLabel;
  lbl_status_->setWordWrap(true);
  lbl_yaml_ = new QLabel;
  lbl_yaml_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  lbl_yaml_->setStyleSheet("font-family: monospace;");

  auto * btn_read = new QPushButton("현재 값 읽기");
  auto * btn_apply = new QPushButton("적용");
  btn_apply->setStyleSheet("font-weight: bold;");
  auto * btn_sugg = new QPushButton("추천 offset 적용");
  auto * btn_sugg_g = new QPushButton("추천 gain 적용");

  auto * nudges = new QHBoxLayout;
  for (double d : {-0.01, -0.005, -0.001, +0.001, +0.005, +0.01}) {
    auto * b = new QPushButton(QString::asprintf("%+.3f", d));
    b->setToolTip("offset을 이만큼 바꾸고 바로 적용");
    connect(b, &QPushButton::clicked, this, [this, d]() {nudge(d);});
    nudges->addWidget(b);
  }

  auto * form = new QFormLayout;
  form->addRow("대상 노드", ed_nodes_);
  form->addRow("servo offset", sp_offset_);
  form->addRow("servo gain", sp_gain_);

  auto * btns = new QHBoxLayout;
  btns->addWidget(btn_read);
  btns->addWidget(btn_apply);
  btns->addWidget(btn_sugg);
  btns->addWidget(btn_sugg_g);

  auto * lay = new QVBoxLayout(this);
  lay->addWidget(lbl_cur_);
  lay->addLayout(form);
  lay->addWidget(new QLabel("offset 미세조정 (즉시 적용):"));
  lay->addLayout(nudges);
  lay->addLayout(btns);
  lay->addWidget(lbl_sugg_);
  lay->addWidget(lbl_status_);
  auto * btn_save = new QPushButton("💾 차량 vesc.yaml에 저장");
  btn_save->setToolTip("차량의 현재 gain/offset을 unicorn_bringup/config/vesc.yaml에 기록 (다음 low_level 시작부터 적용)");
  lbl_yaml_state_ = new QLabel;
  lbl_yaml_state_->setTextFormat(Qt::RichText);
  lbl_yaml_state_->setWordWrap(true);
  lay->addWidget(btn_save);
  lay->addWidget(lbl_yaml_state_);
  lay->addWidget(lbl_yaml_);
  lay->addStretch(1);
  connect(btn_save, &QPushButton::clicked, this, &ServoTunePanel::saveYaml);

  connect(btn_read, &QPushButton::clicked, this, &ServoTunePanel::readParams);
  connect(btn_apply, &QPushButton::clicked, this, &ServoTunePanel::apply);
  connect(btn_sugg, &QPushButton::clicked, this, &ServoTunePanel::applySuggested);
  connect(btn_sugg_g, &QPushButton::clicked, this, &ServoTunePanel::applySuggestedGain);
  connect(ed_nodes_, &QLineEdit::editingFinished, this, [this]() {makeClients(); readParams();});
  poll_ = new QTimer(this);
  connect(poll_, &QTimer::timeout, this, &ServoTunePanel::poll);
}

void ServoTunePanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  makeClients();
  mgr_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/unicorn_manager/status", rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::String::ConstSharedPtr m) {
      const auto doc = QJsonDocument::fromJson(QByteArray::fromStdString(m->data));
      if (!doc.isObject()) {return;}
      mgr_status_ = doc.object();
      t_mgr_ = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (save_pending_) {
        const QString msg = mgr_status_.value("msg").toString();
        if (msg.startsWith("vesc.yaml") || msg.startsWith("오류")) {
          save_pending_ = false;
          setStatus(msg, msg.startsWith("오류"));
        }
      }
    });
  mgr_pub_ = node_->create_publisher<std_msgs::msg::String>("/unicorn_manager/cmd", 10);
  poll_->start(200);
  QTimer::singleShot(1500, this, &ServoTunePanel::readParams);
}

void ServoTunePanel::makeClients()
{
  clients_.clear();
  client_names_.clear();
  if (!node_) {return;}
  for (auto part : ed_nodes_->text().split(',', Qt::SkipEmptyParts)) {
    const std::string name = part.trimmed().toStdString();
    if (name.empty()) {continue;}
    clients_.push_back(std::make_shared<rclcpp::AsyncParametersClient>(node_, name));
    client_names_.push_back(name);
  }
}

void ServoTunePanel::setStatus(const QString & s, bool err)
{
  lbl_status_->setStyleSheet(err ? "color: #c0392b;" : "color: #2e7d32;");
  lbl_status_->setText(s);
}

void ServoTunePanel::readParams()
{
  if (clients_.empty()) {return;}
  auto c = clients_.front();  // the command node is the source of truth
  if (!c->service_is_ready()) {
    setStatus(QString("%1 파라미터 서비스 없음 (차량 low_level 실행 중?)")
      .arg(QString::fromStdString(client_names_.front())), true);
    return;
  }
  c->get_parameters({kGain, kOffset},
    [this](std::shared_future<std::vector<rclcpp::Parameter>> f) {
      // runs in RViz's executor (GUI thread)
      try {
        const auto ps = f.get();
        auto & sh = shared();
        sh.gain = ps.at(0).as_double();
        sh.offset = ps.at(1).as_double();
        sh.params_valid = true;
        sp_gain_->setValue(sh.gain);
        sp_offset_->setValue(sh.offset);
        setStatus("현재 값 읽음");
      } catch (const std::exception & e) {
        setStatus(QString("읽기 실패: %1").arg(e.what()), true);
      }
    });
}

void ServoTunePanel::apply()
{
  const double off = sp_offset_->value();
  const double gain = sp_gain_->value();
  const std::vector<rclcpp::Parameter> ps{{kOffset, off}, {kGain, gain}};
  int sent = 0;
  QStringList missing;
  for (size_t i = 0; i < clients_.size(); ++i) {
    auto & c = clients_[i];
    const QString name = QString::fromStdString(client_names_[i]);
    if (!c->service_is_ready()) {missing << name; continue;}
    ++sent;
    ++pending_;
    c->set_parameters(ps,
      [this, name, off, gain](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
        --pending_;
        bool ok = true;
        QString why;
        try {
          for (const auto & r : f.get()) {
            if (!r.successful) {ok = false; why = QString::fromStdString(r.reason);}
          }
        } catch (const std::exception & e) {ok = false; why = e.what();}
        if (!ok) {setStatus(QString("%1 적용 실패: %2").arg(name, why), true); return;}
        if (name == QString::fromStdString(client_names_.front())) {
          auto & sh = shared();
          sh.offset = off;
          sh.gain = gain;
          sh.params_valid = true;
          sh.reset_counter++;  // new mapping -> restart the bias average
        }
        if (pending_ == 0) {
          setStatus(QString("적용됨: offset %1, gain %2").arg(off, 0, 'f', 4).arg(gain, 0, 'f', 4));
        }
      });
  }
  if (!missing.isEmpty()) {
    setStatus(QString("서비스 없음: %1%2").arg(missing.join(", "),
      sent ? " (나머지는 적용 요청함)" : ""), true);
  }
}

void ServoTunePanel::applySuggested()
{
  auto & sh = shared();
  if (!sh.params_valid) {setStatus("먼저 현재 값 읽기", true); return;}
  if (!sh.bias_valid) {setStatus("YawRate 패널의 주행 데이터가 부족함 (직진으로 더 달리기)", true); return;}
  sp_offset_->setValue(sh.offset - sh.gain * sh.bias_rad);
  apply();
}

void ServoTunePanel::applySuggestedGain()
{
  auto & sh = shared();
  if (!sh.params_valid) {setStatus("먼저 현재 값 읽기", true); return;}
  if (!sh.k_valid) {setStatus("YawRate 패널의 원선회 데이터가 부족함 (일정 조향으로 더 돌기)", true); return;}
  sp_gain_->setValue(sh.gain / sh.k);
  apply();
}

void ServoTunePanel::saveYaml()
{
  auto & sh = shared();
  if (!sh.params_valid) {setStatus("먼저 현재 값 읽기", true); return;}
  // Save what the car is actually running (last read/applied), not unapplied spinbox edits.
  QJsonObject args{{kGain, sh.gain}, {kOffset, sh.offset}};
  QJsonObject c{{"op", "save_vesc"}, {"profile", ""}, {"args", args}};
  std_msgs::msg::String m;
  m.data = QJsonDocument(c).toJson(QJsonDocument::Compact).toStdString();
  mgr_pub_->publish(m);
  save_pending_ = true;
  setStatus(QString("저장 요청: offset %1, gain %2 ...").arg(sh.offset, 0, 'f', 4).arg(sh.gain, 0, 'f', 4));
}

void ServoTunePanel::nudge(double d)
{
  sp_offset_->setValue(sp_offset_->value() + d);
  apply();
}

void ServoTunePanel::poll()
{
  auto & sh = shared();
  if (sh.params_valid) {
    lbl_cur_->setText(QString("<b>차량 현재</b>: offset <b>%1</b> &nbsp; gain <b>%2</b>")
      .arg(sh.offset, 0, 'f', 4).arg(sh.gain, 0, 'f', 4));
  }
  lbl_yaml_->hide();

  // vesc.yaml on the car vs live values
  const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  const auto y = mgr_status_.value("vesc_yaml").toObject();
  if (t_mgr_ < 0 || now - t_mgr_ > 3.0) {
    lbl_yaml_state_->setText("<span style='color:gray'>vesc.yaml: 차량 매니저 연결 안 됨 (저장 불가)</span>");
  } else if (!y.contains(kGain) || !y.contains(kOffset)) {
    lbl_yaml_state_->setText("<span style='color:#c62828'>vesc.yaml에서 gain/offset 못 읽음</span>");
  } else {
    const double yg = y.value(kGain).toDouble(), yo = y.value(kOffset).toDouble();
    QString s = QString("vesc.yaml: offset <b>%1</b> &nbsp; gain <b>%2</b>").arg(yo, 0, 'f', 4).arg(yg, 0, 'f', 4);
    if (sh.params_valid) {
      const bool same = std::fabs(yg - sh.gain) < 5e-5 && std::fabs(yo - sh.offset) < 5e-5;
      s += same ? " &nbsp; <span style='color:#2e7d32'>✓ 저장됨</span>"
                : " &nbsp; <span style='color:#e65100'><b>● 저장 안 됨</b> (재시작하면 yaml 값으로 돌아감)</span>";
    }
    lbl_yaml_state_->setText(s);
  }
  if (sh.params_valid && sh.bias_valid) {
    lbl_sugg_->setText(QString("추천 offset <b>%1</b> (bias %2°, %3 샘플)")
      .arg(sh.offset - sh.gain * sh.bias_rad, 0, 'f', 4)
      .arg(sh.bias_rad * 180.0 / M_PI, 0, 'f', 2).arg(sh.bias_samples));
  } else {
    lbl_sugg_->setText("추천 offset: --");
  }
  if (sh.params_valid && sh.k_valid) {
    lbl_sugg_->setText(lbl_sugg_->text() + QString("<br>추천 gain <b>%1</b> (k %2, %3 샘플)")
      .arg(sh.gain / sh.k, 0, 'f', 4).arg(sh.k, 0, 'f', 3).arg(sh.k_samples));
  } else {
    lbl_sugg_->setText(lbl_sugg_->text() + "<br>추천 gain: --");
  }
}

void ServoTunePanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("nodes", ed_nodes_->text());
}

void ServoTunePanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString s;
  if (config.mapGetString("nodes", &s)) {ed_nodes_->setText(s); makeClients();}
}

}  // namespace unicorn_rviz_panels

PLUGINLIB_EXPORT_CLASS(unicorn_rviz_panels::ServoTunePanel, rviz_common::Panel)
