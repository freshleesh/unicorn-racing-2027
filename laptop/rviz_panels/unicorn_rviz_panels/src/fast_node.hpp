// A panel-owned ROS node for full-rate recording.
//
// RViz spins its own node once per render frame with spin_some(), which takes at most ONE message
// per subscription per call -> every topic is capped at the frame rate (~25-30 Hz) and the rest is
// dropped by the QoS queue. Panels that record high-rate data (100-200 Hz IMU, 50 Hz VESC) put
// their subscriptions on this node instead: a 5 ms Qt timer drains everything queued with
// spin_all(), still on the GUI thread (no locking needed in the callbacks).
#pragma once

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>

#include <QObject>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>

namespace unicorn_rviz_panels
{

class FastNode
{
public:
  FastNode(QObject * parent, const std::string & base_name)
  {
    static std::atomic<int> counter{0};
    const std::string name = base_name + "_" + std::to_string(getpid()) + "_" + std::to_string(counter++);
    node_ = std::make_shared<rclcpp::Node>(
      name, rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false));
    exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    exec_->add_node(node_);
    timer_ = new QTimer(parent);
    timer_->setTimerType(Qt::PreciseTimer);
    QObject::connect(timer_, &QTimer::timeout, [this]() {
        if (rclcpp::ok()) {exec_->spin_all(std::chrono::milliseconds(3));}
      });
    timer_->start(5);
  }
  ~FastNode()
  {
    timer_->stop();
    exec_->remove_node(node_);
  }
  rclcpp::Node::SharedPtr node() const {return node_;}
  // deep best-effort queue: survives a GUI stall of ~1 s at 200 Hz
  static rclcpp::QoS qos() {return rclcpp::QoS(rclcpp::KeepLast(200)).best_effort();}

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  QTimer * timer_;
};

}  // namespace unicorn_rviz_panels
