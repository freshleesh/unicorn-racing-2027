// One app-wide Esc handler shared by every panel that drives the car.
// (Two QShortcuts on the same key would be ambiguous and neither would fire.)
// The event is not consumed, so dialogs still close on Esc.
#pragma once

#include <functional>
#include <map>

#include <QApplication>
#include <QEvent>
#include <QKeyEvent>
#include <QObject>

namespace unicorn_rviz_panels
{

class EscStop : public QObject
{
public:
  static EscStop & instance()
  {
    static EscStop * s = [] {
        auto * e = new EscStop;
        qApp->installEventFilter(e);
        return e;
      }();
    return *s;
  }
  int add(std::function<void()> cb) {cbs_[++next_] = std::move(cb); return next_;}
  void remove(int id) {cbs_.erase(id);}

protected:
  bool eventFilter(QObject * obj, QEvent * ev) override
  {
    if (ev->type() == QEvent::KeyPress && static_cast<QKeyEvent *>(ev)->key() == Qt::Key_Escape &&
      !static_cast<QKeyEvent *>(ev)->isAutoRepeat())
    {
      // A key press is delivered through several objects (window, widgets); fire once
      // per physical press. Event objects can reuse an address, so dedupe by timestamp.
      const auto ts = static_cast<QKeyEvent *>(ev)->timestamp();
      if (ts != last_ts_ || ts == 0) {
        last_ts_ = ts;
        auto copy = cbs_;
        for (auto & [id, cb] : copy) {cb();}
      }
    }
    return QObject::eventFilter(obj, ev);
  }

private:
  std::map<int, std::function<void()>> cbs_;
  int next_ = 0;
  unsigned long last_ts_ = ~0ul;
};

}  // namespace unicorn_rviz_panels
