// End-to-end test of the Longitudinal panel against laptop/sim (mock car + real ackermann_to_vesc).
// Drives the real panel widget offscreen: picks each tab, presses START, waits, reads results.
//   QT_QPA_PLATFORM=offscreen longi_sim_harness <out_dir>
#include <QApplication>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QTabWidget>
#include <QTimer>
#include <cstdio>
#include <rclcpp/rclcpp.hpp>
#include "../src/longi_panel.hpp"

using unicorn_rviz_panels::LongiPanel;

// Like RViz: the panel's host node is spun with spin_some() only once per frame (~30 fps).
static void pump(rclcpp::Node::SharedPtr n, int ms)
{
  static QElapsedTimer frame;
  if (!frame.isValid()) {frame.start();}
  QElapsedTimer t; t.start();
  while (t.elapsed() < ms) {
    QApplication::processEvents(QEventLoop::AllEvents, 5);
    if (frame.elapsed() >= 33) {rclcpp::spin_some(n); frame.restart();}
  }
}
static QString plain(QString s)
{
  s.replace("<br>", "\n");
  s.remove(QRegularExpression("<[^>]*>"));
  s.replace("&nbsp;", " ");
  return s;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  const QString out = argc > 1 ? argv[1] : "/tmp";
  auto node = std::make_shared<rclcpp::Node>("longi_harness");
  LongiPanel panel;
  panel.resize(900, 1500);
  panel.show();
  panel.initNode(node);
  pump(node, 3000);  // discovery + first data

  auto * tabs = panel.findChild<QTabWidget *>();
  QPushButton * start = nullptr;
  for (auto * b : panel.findChildren<QPushButton *>()) {if (b->text().contains("START")) {start = b;}}
  auto setSpin = [&](const QString & suffix_hint, int nth, double v) {
      int k = 0;
      for (auto * s : tabs->widget(tabs->currentIndex())->findChildren<QDoubleSpinBox *>()) {
        if (s->suffix().contains(suffix_hint) && k++ == nth) {s->setValue(v); return;}
      }
    };
  // dist limit (common): allow long runs for v_max
  const double dist = qEnvironmentVariableIsSet("HARNESS_DIST") ? qEnvironmentVariable("HARNESS_DIST").toDouble() : 80.0;
  for (auto * s : panel.findChildren<QDoubleSpinBox *>()) {if (s->suffix() == " m" && s->maximum() >= 100) {s->setValue(dist);}}

  struct Plan { int tab; int runs; const char * name; };
  const Plan plan[] = {{0, 1, "ERPM"}, {1, 2, "accel 100A (wheelspin)"}, {1, 2, "accel 35A (no slip)"},
                       {2, 2, "brake"}, {3, 1, "reverse"},
                       {4, 1, "current map"}, {5, 2, "coast"}, {6, 1, "latency"}};
  QPushButton * clear = nullptr;
  for (auto * b : panel.findChildren<QPushButton *>()) {if (b->text().contains("지우기")) {clear = b;}}
  int accel_pass = 0;
  const QString only = qEnvironmentVariable("HARNESS_ONLY");   // e.g. "0,7" (plan indices)
  int pi = -1;
  for (const auto & p : plan) {
    ++pi;
    if (!only.isEmpty() && !only.split(',').contains(QString::number(pi))) {continue;}
    tabs->setCurrentIndex(p.tab);
    pump(node, 200);
    if (p.tab == 1) {                                  // accel cap 10 m/s -> reach v_max
      setSpin("m/s", 0, 10.0);
      if (accel_pass++ == 1) {clear->click(); setSpin("A", 0, 35.0);}
    }
    if (p.tab == 2) {setSpin("A", 0, 30.0);}         // brake 30 A (no lock in the sim)
    for (int r = 0; r < p.runs; ++r) {
      start->click();
      QElapsedTimer t; t.start();
      pump(node, 500);
      while (!start->isEnabled() && t.elapsed() < 90000) {pump(node, 100);}
      pump(node, 800);
      std::printf("[%s] run %d done in %.1f s\n", p.name, r + 1, t.elapsed() / 1000.0);
      std::fflush(stdout);
    }
    QLabel * res = nullptr;
    for (auto * l : tabs->widget(p.tab)->findChildren<QLabel *>()) {res = l;}  // last label = result
    std::printf("=== %s ===\n%s\n\n", p.name, plain(res->text()).toUtf8().constData());
    if (p.tab == 0) {   // apply the fitted speed_to_erpm to the (simulated) car
      for (auto * b : panel.findChildren<QPushButton *>()) {
        if (b->text().contains("차량에 적용")) {
          std::printf("[apply] button enabled=%d\n", b->isEnabled());
          b->click();
        }
      }
      pump(node, 2500);
      for (auto * l : panel.findChildren<QLabel *>()) {
        if (l->text().startsWith("적용:")) {std::printf("[apply]\n%s\n\n", plain(l->text()).toUtf8().constData());}
      }
    }
    panel.grab().save(QString("%1/longi_%2.png").arg(out).arg(p.tab));
  }
  tabs->setCurrentIndex(7);
  pump(node, 300);
  panel.grab().save(out + "/longi_summary.png");
  std::printf("=== YAML ===\n%s\n", panel.findChild<QPlainTextEdit *>()->toPlainText().toUtf8().constData());
  rclcpp::shutdown();
  return 0;
}
