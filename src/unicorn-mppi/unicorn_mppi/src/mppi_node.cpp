// MPPI controller node: state + raceline + obstacles -> /drive (command_topic).
// Stopping on manual, stop or timeout is the gate's job; this node only refuses to command
// motion from inputs it cannot use (no or stale state, no raceline, no valid solution).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "unicorn_mppi_core/driver.hpp"
#include "unicorn_mppi_core/parameters.hpp"
#include "unicorn_mppi_core/prediction.hpp"
#include "unicorn_mppi_msgs/msg/mppi_diagnostics.hpp"
#include "unicorn_mppi_msgs/msg/obstacle_circles.hpp"
#include "unicorn_mppi_msgs/msg/reference_line.hpp"
#include "vehicle_dynamics/files.hpp"

namespace unicorn_mppi_ros
{
namespace um = unicorn_mppi;
namespace vd = vehicle_dynamics;
using Diagnostics = unicorn_mppi_msgs::msg::MppiDiagnostics;

double seconds(const builtin_interfaces::msg::Time & t) {return t.sec + 1e-9 * t.nanosec;}

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

class MppiNode : public rclcpp::Node
{
public:
  MppiNode()
  : rclcpp::Node("mppi")
  {
    declareCoreParameters();
    apply_delay_ = declare_parameter("apply_delay", 0.02);
    gate_period_ = declare_parameter("gate_period", 0.02);
    rate_ = declare_parameter("rate", 50.0);
    odom_timeout_ = declare_parameter("odom_timeout", 0.1);
    wheel_timeout_ = declare_parameter("wheel_timeout", 0.1);
    stale_decel_ = declare_parameter("stale_decel", 4.0);
    use_obstacles_ = declare_parameter("use_obstacles", true);
    obstacle_radius_ = declare_parameter("obstacle_radius", 0.15);
    use_estimate_ = declare_parameter("use_dynamics_estimate", false);
    publish_markers_ = declare_parameter("publish_markers", true);
    publish_candidates_ = declare_parameter("publish_candidates", false);
    candidate_count_ = declare_parameter("candidate_count", 50);
    candidate_rate_ = declare_parameter("candidate_rate", 10.0);

    loadVehicle();
    loadRaceline();

    auto topic = [this](const char * name, const char * fallback) {
        return declare_parameter(name, std::string(fallback));
      };
    odom_topic_ = topic("odom_topic", "/state_estimator/odom");
    const auto wheel = topic("wheel_odom_topic", "/vesc/odom");
    const auto echo = topic("command_echo_topic", "/vesc/ackermann_cmd");
    const auto obstacles = topic("obstacle_topic", "/obstacles/poses");
    const auto dynamics = topic("dynamics_topic", "/friction_estimator/scales");
    const auto command = topic("command_topic", "/drive");
    const auto reset = topic("reset_topic", "/mppi/reset");
    const auto reference = topic("reference_topic", "");

    command_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(command, 10);
    diagnostics_pub_ = create_publisher<Diagnostics>("/mppi/diagnostics", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/mppi/optimal_path", 5);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/mppi/markers", 5);
    if (publish_candidates_) {
      candidate_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/mppi/candidates", 2);
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {odom_ = m;});
    wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      wheel, 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {wheel_ = m;});
    echo_sub_ = create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
      echo, 10, [this](ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr m) {
        onEcho(*m);
      });
    subscribeObstacles(obstacles);
    dynamics_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      dynamics, 10, [this](std_msgs::msg::Float32MultiArray::ConstSharedPtr m) {
        if (use_estimate_ && m->data.size() >= 2) {setScales(m->data[0], m->data[1]);}
      });
    reset_sub_ = create_subscription<std_msgs::msg::Empty>(
      reset, 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {resetDriver();});
    if (!reference.empty()) {
      reference_sub_ = create_subscription<unicorn_mppi_msgs::msg::ReferenceLine>(
        reference, rclcpp::QoS(1).reliable().transient_local(),
        [this](unicorn_mppi_msgs::msg::ReferenceLine::ConstSharedPtr m) {onReference(*m);});
    }
    mode_sub_ = create_subscription<std_msgs::msg::String>(
      "/cmd_gate/mode", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        if (gate_mode_ != "auto" && m->data == "auto") {resetDriver();}
        gate_mode_ = m->data;
      });

    parameter_callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & changed) {return onParameters(changed);});

    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate_), [this]() {cycle();});
    RCLCPP_INFO(
      get_logger(), "MPPI: K=%d H=%d dt=%.3f x%d, %d threads, apply_delay %.3f s, gate period %.3f s",
      config_.batch, config_.horizon, config_.dt, config_.substeps, config_.threads,
      apply_delay_, gate_period_);
  }

private:
  void loadVehicle()
  {
    const auto name = declare_parameter("vehicle", std::string("CAR"));
    const auto surface = declare_parameter("surface", std::string("default"));
    const vd::Vehicle car = vd::loadVehicle(name, surface);
    vehicle_ = car.v;
    right_gain_ = declare_parameter("steering.right_gain", 1.0);
    vd::applySteeringLimits(
      declare_parameter("steering.max_left", 0.0), declare_parameter("steering.max_right", 0.0),
      vehicle_);
    actuator_ = car.a;
    tire_ = car.t;
    const auto o = vd::outline(vehicle_, car.geometry);
    config_.footprint.front = static_cast<float>(o.front);
    config_.footprint.rear = static_cast<float>(o.rear);
    config_.footprint.half_width = static_cast<float>(o.half_width);
    for (int i = 0; i < 3; ++i) {
      config_.footprint.circle_offsets[i] = static_cast<float>(o.circle_offsets[i]);
    }
    RCLCPP_INFO(
      get_logger(), "vehicle '%s' (%s): m %.4g kg, Iz %.4g, lf %.5g, lr %.5g, h %.3g, accel %.3g, "
      "steer delay %.3g s, D %.4g/%.4g, half width %.4f m",
      name.c_str(), car.dir.c_str(), vehicle_.m, vehicle_.Iz, vehicle_.lf, vehicle_.lr, vehicle_.h,
      actuator_.accel_limit, actuator_.steer_delay, tire_.front.D, tire_.rear.D,
      static_cast<double>(config_.footprint.half_width));
  }

  void loadRaceline()
  {
    std::string file = declare_parameter("raceline_file", std::string());
    const auto map = declare_parameter("map", std::string());
    if (file.empty()) {
      if (map.empty()) {throw std::runtime_error("set the map or the raceline_file parameter");}
      file = vd::workspaceRoot() + "/maps/" + map + "/raceline/raceline.csv";
    }
    line_ = um::loadRacelineCsv(file);
    track_ = std::make_shared<um::Track>(line_);
    base_speed_scale_ = config_.reference_speed_scale;
    driver_ = std::make_unique<um::MppiDriver>(config_, modelParams(), track_);
    RCLCPP_INFO(
      get_logger(), "raceline %s: %zu points, %.2f m", file.c_str(), line_.size(),
      track_->length());
  }

  /// The plan and the obstacle filter are kept: they live in the map frame, not on the line.
  void onReference(const unicorn_mppi_msgs::msg::ReferenceLine & m)
  {
    const size_t n = m.x.size();
    bool valid = n >= 4 && m.y.size() == n && m.speed.size() == n && m.d_left.size() == n &&
      m.d_right.size() == n;
    std::vector<um::Waypoint> line;
    for (size_t i = 0; valid && i < n; ++i) {
      valid = std::isfinite(m.x[i] + m.y[i] + m.speed[i] + m.d_left[i] + m.d_right[i]) &&
        m.speed[i] >= 0.0f;
      line.push_back({m.x[i], m.y[i], m.d_left[i], m.d_right[i], m.speed[i]});
    }
    if (!valid) {
      RCLCPP_ERROR(get_logger(), "reference line '%s' rejected: keeping the last one", m.name.c_str());
      return;
    }
    line_ = std::move(line);
    track_ = std::make_shared<um::Track>(line_);
    driver_->setTrack(track_);
    RCLCPP_INFO(get_logger(), "reference line '%s': %.2f m", m.name.c_str(), track_->length());
  }

  void declareCoreParameters()
  {
    auto declare = [this](const char * name, auto & member) {
        using T = std::decay_t<decltype(member)>;
        if constexpr (std::is_same_v<T, bool>) {
          member = declare_parameter(name, member);
        } else if constexpr (std::is_integral_v<T>) {
          member = static_cast<T>(declare_parameter(name, static_cast<int64_t>(member)));
        } else {
          member = static_cast<T>(declare_parameter(name, static_cast<double>(member)));
        }
      };
    um::forEachParameter(config_, declare);
    um::forEachFilterParameter(filter_config_, declare);
    filter_ = um::StaticObstacleFilter(filter_config_);
  }

  /// Weights and sampling settings can be tuned while driving; sizes cannot.
  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & changed)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & p : changed) {
      const auto & name = p.get_name();
      if (name == "publish_candidates" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
        publish_candidates_ = p.as_bool();
        if (publish_candidates_ && !candidate_pub_) {
          candidate_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "/mppi/candidates", 2);
        }
        continue;
      }
      double value = 0.0;
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {value = p.as_double();}
      else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        value = static_cast<double>(p.as_int());
      } else {continue;}
      if (name == "batch" || name == "horizon" || name == "substeps" || name == "dt") {
        result.successful = false;
        result.reason = name + " needs a restart";
      } else if (name == "apply_delay") {
        apply_delay_ = value;
      } else if (name == "candidate_count") {
        candidate_count_ = static_cast<int>(value);
      } else if (name == "candidate_rate") {
        candidate_rate_ = value;
      } else if (um::setParameter(config_, name, value)) {
        if (name == "reference_speed_scale") {
          base_speed_scale_ = value / std::sqrt(std::min(grip_, 1.0));
        }
        if (driver_) {driver_->mppi().config() = config_;}
      }
    }
    return result;
  }

  void setScales(double grip, double cornering)
  {
    grip = std::clamp(grip, 0.4, 1.3);
    cornering = std::clamp(cornering, 0.5, 1.5);
    if (std::fabs(grip - grip_) < 1e-3 && std::fabs(cornering - cornering_) < 1e-3) {return;}
    grip_ = grip;
    cornering_ = cornering;
    driver_->setParams(modelParams());
    // the speed profile assumes full grip: v_max in a bend scales with sqrt(mu)
    config_.reference_speed_scale =
      static_cast<float>(base_speed_scale_ * std::sqrt(std::min(grip_, 1.0)));
    driver_->mppi().config().reference_speed_scale = config_.reference_speed_scale;
  }

  vd::RolloutParamsF modelParams() const
  {
    vd::TireParams t = tire_;
    // grip: peak friction (B compensates so the stiffness stays); cornering: stiffness
    t.mu *= grip_;
    t.front.D *= grip_; t.rear.D *= grip_;
    t.front.B *= cornering_ / grip_; t.rear.B *= cornering_ / grip_;
    return vd::makeRolloutParams(vehicle_, t, actuator_);
  }

  void subscribeObstacles(const std::string & topic)
  {
    const auto type = declare_parameter("obstacle_msg", std::string("poses"));
    if (type == "poses") {
      obstacle_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
        topic, 10, [this](geometry_msgs::msg::PoseArray::ConstSharedPtr m) {onObstacles(*m);});
    } else if (type == "circles") {
      circle_sub_ = create_subscription<unicorn_mppi_msgs::msg::ObstacleCircles>(
        topic, 10, [this](unicorn_mppi_msgs::msg::ObstacleCircles::ConstSharedPtr m) {
          onCircles(*m);
        });
    } else {
      throw std::runtime_error("obstacle_msg: " + type + " (poses | circles)");
    }
  }

  void resetDriver()
  {
    if (driver_) {driver_->reset();}
    filter_.clear();
  }

  /// The echo is the command cmd_gate sent: it still waits for the link, not for cmd_gate's next tick.
  void onEcho(const ackermann_msgs::msg::AckermannDriveStamped & m)
  {
    const double now = this->now().seconds();
    last_echo_ = now;
    const double link_delay = std::max(apply_delay_ - 0.5 * gate_period_, 0.0);
    driver_->commandSent(
      now + link_delay,
      {static_cast<float>(vd::wheelFromCommand(m.drive.steering_angle, right_gain_)),
        static_cast<float>(m.drive.speed)});
  }

  void onObstacles(const geometry_msgs::msg::PoseArray & m)
  {
    if (!use_obstacles_) {return;}
    std::vector<um::DetectedObstacle> detections;
    for (const auto & p : m.poses) {
      detections.push_back(
        {static_cast<float>(p.position.x), static_cast<float>(p.position.y),
          static_cast<float>(2.0 * obstacle_radius_)});
    }
    filter_.update(this->now().seconds(), detections, *track_);
  }

  void onCircles(const unicorn_mppi_msgs::msg::ObstacleCircles & m)
  {
    if (!use_obstacles_) {return;}
    std::vector<um::DetectedObstacle> detections;
    const size_t count = std::min({m.x.size(), m.y.size(), m.diameter.size()});
    for (size_t i = 0; i < count; ++i) {
      detections.push_back({m.x[i], m.y[i], m.diameter[i]});
    }
    filter_.update(this->now().seconds(), detections, *track_);
  }

  void brake(Diagnostics & diagnostics, const std::string & reason)
  {
    diagnostics.valid = false;
    diagnostics.reason = reason;
    ackermann_msgs::msg::AckermannDriveStamped msg;
    msg.header.stamp = diagnostics.header.stamp;
    msg.header.frame_id = "base_link";
    // hold the steering: straightening mid-corner would drive into the wall
    msg.drive.steering_angle = vd::commandFromWheel(last_command_.steer, right_gain_);
    float speed = 0.0f;
    if (stale_decel_ > 0.0 && reason == "stale_odom") {
      float known = last_command_.speed;
      if (wheel_ && now().seconds() - seconds(wheel_->header.stamp) <= wheel_timeout_) {
        known = std::min(known, static_cast<float>(wheel_->twist.twist.linear.x));
      }
      speed = std::max(known - static_cast<float>(stale_decel_ / rate_), 0.0f);
    }
    msg.drive.speed = speed;
    command_pub_->publish(msg);
    record({last_command_.steer, speed});
    diagnostics_pub_->publish(diagnostics);
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "braking: %s", reason.c_str());
  }

  /// Without an echo (cmd_gate silent) our own command is the history.
  void record(const um::Command & command)
  {
    last_command_ = command;
    const double now = this->now().seconds();
    if (now - last_echo_ > 0.5 || now < last_echo_) {
      driver_->commandSent(now + apply_delay_, command);
    }
  }

  void cycle()
  {
    const rclcpp::Time stamp = this->now();
    const double now = stamp.seconds();
    Diagnostics diagnostics;
    diagnostics.header.stamp = stamp;
    diagnostics.apply_delay = static_cast<float>(apply_delay_);
    diagnostics.grip_scale = static_cast<float>(grip_);
    diagnostics.cornering_scale = static_cast<float>(cornering_);
    if (!odom_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "no command yet: waiting for %s", odom_topic_.c_str());
      return;
    }
    const double odom_time = seconds(odom_->header.stamp);
    diagnostics.odom_age = static_cast<float>(now - odom_time);
    if (now - odom_time > odom_timeout_ || now - odom_time < -0.1) {
      brake(diagnostics, "stale_odom");
      return;
    }
    const auto started = std::chrono::steady_clock::now();

    um::Measurement m;
    m.time = odom_time;
    const double yaw = yawOf(odom_->pose.pose.orientation);
    const auto & twist = odom_->twist.twist;
    // base_link (rear axle) -> centre of gravity
    m.x = static_cast<float>(odom_->pose.pose.position.x + vehicle_.lr * std::cos(yaw));
    m.y = static_cast<float>(odom_->pose.pose.position.y + vehicle_.lr * std::sin(yaw));
    m.yaw = static_cast<float>(yaw);
    m.vx = static_cast<float>(twist.linear.x);
    m.vy = static_cast<float>(twist.linear.y + vehicle_.lr * twist.angular.z);
    m.yaw_rate = static_cast<float>(twist.angular.z);
    if (!std::isfinite(m.x + m.y + m.yaw + m.vx + m.vy + m.yaw_rate)) {
      brake(diagnostics, "stale_odom");
      return;
    }
    if (wheel_ && std::fabs(odom_time - seconds(wheel_->header.stamp)) <= wheel_timeout_) {
      m.wheel_speed = static_cast<float>(wheel_->twist.twist.linear.x);
    }

    um::Environment environment;
    if (use_obstacles_) {environment.obstacles = filter_.confirmed(now);}

    const auto result = driver_->cycle(now, apply_delay_, m, environment);
    const um::Solution & solution = result.solution;
    diagnostics.solve_ms = static_cast<float>(
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
      .count());
    diagnostics.s = result.start_frenet.s;
    diagnostics.d = result.start_frenet.d;
    diagnostics.ess_ratio = solution.ess_ratio;
    diagnostics.temperature = solution.lambda;
    diagnostics.collided_ratio = solution.collided_ratio;
    diagnostics.best_cost = solution.best_cost;
    diagnostics.retries = static_cast<uint8_t>(solution.retries);
    for (const auto & term : solution.term_costs) {
      diagnostics.term_names.push_back(term.first);
      diagnostics.term_costs.push_back(term.second);
    }
    diagnostics.prediction = Diagnostics::PREDICTION_NONE;
    diagnostics.obstacle_count = static_cast<uint8_t>(
      std::min<size_t>(environment.obstacles.size(), 255));
    for (const auto & o : environment.obstacles) {
      diagnostics.obstacles.insert(diagnostics.obstacles.end(), {o.x, o.y, o.radius});
    }
    publishPath(solution, stamp);
    if (publish_markers_) {publishMarkers(environment, stamp);}
    if (publish_candidates_) {publishCandidates(solution, stamp);}

    if (!solution.valid) {brake(diagnostics, "no_solution"); return;}
    diagnostics.held_s = solution.held;
    diagnostics.failures = static_cast<uint16_t>(std::min(solution.failures, 65535));
    if (!solution.fresh) {
      diagnostics.reason = solution.status == um::Status::kHold ? "hold_plan" : "fail_decel";
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "no collision-free sample: %s (%.2f s, %d cycles)",
        diagnostics.reason.c_str(), solution.held, solution.failures);
    }

    ackermann_msgs::msg::AckermannDriveStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";
    msg.drive.steering_angle = vd::commandFromWheel(solution.command.steer, right_gain_);
    msg.drive.speed = solution.command.speed;
    command_pub_->publish(msg);
    record(solution.command);
    diagnostics.command_speed = solution.command.speed;
    diagnostics.command_steer = solution.command.steer;
    diagnostics.valid = solution.fresh;
    diagnostics_pub_->publish(diagnostics);
  }

  void publishPath(const um::Solution & solution, const rclcpp::Time & stamp)
  {
    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = "map";
    for (size_t i = 0; i < solution.x.size(); ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = solution.x[i] - vehicle_.lr * std::cos(solution.yaw[i]);
      pose.pose.position.y = solution.y[i] - vehicle_.lr * std::sin(solution.yaw[i]);
      pose.pose.orientation.z = std::sin(solution.yaw[i] / 2);
      pose.pose.orientation.w = std::cos(solution.yaw[i] / 2);
      path.poses.push_back(pose);
    }
    path_pub_->publish(path);
  }

  void publishMarkers(const um::Environment & environment, const rclcpp::Time & stamp)
  {
    if (++marker_divider_ % 5) {return;}
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);
    int id = 0;
    for (const auto & o : environment.obstacles) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "map";
      marker.header.stamp = stamp;
      marker.ns = "mppi";
      marker.id = id++;
      marker.type = visualization_msgs::msg::Marker::CYLINDER;
      marker.pose.position.x = o.x;
      marker.pose.position.y = o.y;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = marker.scale.y = 2 * o.radius;
      marker.scale.z = 0.1;
      marker.color.r = 1.0f; marker.color.g = 0.4f; marker.color.a = 0.6f;
      array.markers.push_back(marker);
    }
    marker_pub_->publish(array);
  }

  /// A subset of the sampled trajectories: the best by weight plus random ones, coloured by
  /// weight. Sample 1 is the braking candidate (speed command at its minimum).
  void publishCandidates(const um::Solution & solution, const rclcpp::Time & stamp)
  {
    const double now = stamp.seconds();
    if (now - last_candidates_ < 1.0 / std::max(candidate_rate_, 0.1)) {return;}
    last_candidates_ = now;
    const um::Mppi & mppi = driver_->mppi();
    const um::Rollouts & r = mppi.rollouts();
    const auto & weights = mppi.weights();
    if (r.batch == 0 || static_cast<int>(weights.size()) != r.batch) {return;}

    const int count = std::clamp(candidate_count_, 2, r.batch);
    std::vector<int> order(r.batch);
    std::iota(order.begin(), order.end(), 0);
    const int best = count / 2;
    std::partial_sort(
      order.begin(), order.begin() + best, order.end(),
      [&weights](int a, int b) {return weights[a] > weights[b];});
    std::vector<int> chosen(order.begin(), order.begin() + best);
    std::mt19937 random(static_cast<uint32_t>(now * 1000.0));
    while (static_cast<int>(chosen.size()) < count) {
      const int k = static_cast<int>(random() % r.batch);
      if (std::find(chosen.begin(), chosen.end(), k) == chosen.end()) {chosen.push_back(k);}
    }
    if (std::find(chosen.begin(), chosen.end(), 1) == chosen.end()) {chosen.back() = 1;}
    const float top = std::max(*std::max_element(weights.begin(), weights.end()), 1e-12f);
    const bool fallback = solution.retries > 0 || !solution.fresh;

    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);
    int id = 0;
    for (const int k : chosen) {
      visualization_msgs::msg::Marker line;
      line.header.frame_id = "map";
      line.header.stamp = stamp;
      line.ns = k == 1 ? "mppi_brake_candidate" : "mppi_candidates";
      line.id = id++;
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.pose.orientation.w = 1.0;
      line.scale.x = k == 1 ? 0.02 : 0.006;
      const float w = std::sqrt(std::min(weights[k] / top, 1.0f));
      if (k == 1) {
        line.color.r = 1.0f; line.color.g = 1.0f; line.color.b = 1.0f; line.color.a = 0.9f;
      } else {
        line.color.r = w; line.color.g = 0.2f + 0.3f * (1.0f - w); line.color.b = 1.0f - w;
        line.color.a = 0.25f + 0.6f * w;
        if (fallback) {line.color.g = 0.0f; line.color.b = 0.0f;}
      }
      for (int j = 0; j < r.horizon; ++j) {
        const size_t o = r.at(j, k);
        geometry_msgs::msg::Point p;
        p.x = r.x[o] - vehicle_.lr * std::cos(r.yaw[o]);
        p.y = r.y[o] - vehicle_.lr * std::sin(r.yaw[o]);
        p.z = 0.03;
        line.points.push_back(p);
      }
      array.markers.push_back(line);
    }
    if (fallback) {
      visualization_msgs::msg::Marker text;
      text.header.frame_id = "map";
      text.header.stamp = stamp;
      text.ns = "mppi_fallback";
      text.id = 0;
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.pose.position.x = solution.x.empty() ? 0.0 : solution.x.front();
      text.pose.position.y = solution.y.empty() ? 0.0 : solution.y.front();
      text.pose.position.z = 0.5;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.2;
      text.color.r = 1.0f; text.color.a = 1.0f;
      text.text = solution.fresh ? "FALLBACK retry " + std::to_string(solution.retries) :
        solution.valid ? "FALLBACK no collision-free sample: plan hold / limited decel" :
        "FALLBACK no collision-free sample: braking";
      array.markers.push_back(text);
    }
    candidate_pub_->publish(array);
  }

  um::Config config_;
  um::FilterConfig filter_config_;
  um::StaticObstacleFilter filter_;
  vd::VehicleParams vehicle_;
  vd::TireParams tire_;
  vd::ActuatorParams actuator_;
  double grip_{1.0}, cornering_{1.0};
  float base_speed_scale_{1.0f};

  double apply_delay_, gate_period_, rate_, odom_timeout_, wheel_timeout_;
  double stale_decel_{4.0};
  double right_gain_{1.0};
  double obstacle_radius_, candidate_rate_;
  int candidate_count_;
  bool use_obstacles_, use_estimate_, publish_markers_, publish_candidates_;
  int marker_divider_{0};
  double last_candidates_{-1e9};
  std::string gate_mode_{"auto"};
  std::string odom_topic_;

  std::vector<um::Waypoint> line_;
  std::shared_ptr<const um::Track> track_;
  std::unique_ptr<um::MppiDriver> driver_;
  um::Command last_command_;
  double last_echo_{-1e9};

  nav_msgs::msg::Odometry::ConstSharedPtr odom_, wheel_;

  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr command_pub_;
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_, candidate_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, wheel_sub_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr echo_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<unicorn_mppi_msgs::msg::ObstacleCircles>::SharedPtr circle_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr dynamics_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<unicorn_mppi_msgs::msg::ReferenceLine>::SharedPtr reference_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace unicorn_mppi_ros

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<unicorn_mppi_ros::MppiNode>());
  rclcpp::shutdown();
  return 0;
}
