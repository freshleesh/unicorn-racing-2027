// Sensor mounts taken from the running /tf_static instead of sensors_tf.yaml.
#pragma once
#include <optional>
#include <string>

#include <tf2/buffer_core.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "vehicle_dynamics/files.hpp"

namespace unicorn_se
{

class StaticTransforms
{
public:
  void add(const tf2_msgs::msg::TFMessage & m)
  {
    for (const auto & t : m.transforms) {buffer_.setTransform(t, "tf_static", true);}
  }

  /// Pose of `frame` in `base`, empty while the chain is incomplete.
  std::optional<vehicle_dynamics::Pose3> pose(
    const std::string & base, const std::string & frame) const
  {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = buffer_.lookupTransform(base, frame, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
    const auto & q = t.transform.rotation;
    const auto & p = t.transform.translation;
    vehicle_dynamics::Pose3 out;
    out.p = {{p.x, p.y, p.z}};
    out.R = {{
      {{1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w),
        2 * (q.x * q.z + q.y * q.w)}},
      {{2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z),
        2 * (q.y * q.z - q.x * q.w)}},
      {{2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w),
        1 - 2 * (q.x * q.x + q.y * q.y)}}}};
    return out;
  }

private:
  tf2::BufferCore buffer_;
};

}  // namespace unicorn_se
