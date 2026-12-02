
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <deque>
#include <random>
#include <utility>
#include <string>
#include <thread>
#include <atomic>
#include <algorithm>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Pose.hh>

#include <sensor_msgs/msg/imu.hpp>
#include <vesc_msgs/msg/vesc_state_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <unicorn_mppi_msgs/msg/gt_state.hpp>

#include "vehicle_dynamics/files.hpp"
#include "vehicle_dynamics/single_track.hpp"

namespace unicorn_gz
{
namespace vd = vehicle_dynamics;

class VehicleDynamicsSystem
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  ~VehicleDynamicsSystem() override
  {
    if (executor_) {executor_->cancel();}
    if (spinner_.joinable()) {spinner_.join();}
    if (context_ && context_->is_valid()) {context_->shutdown("plugin unloaded");}
  }

  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    model_ = gz::sim::Model(entity);
    const std::string name = model_.Name(ecm);

    base_ = gz::sim::Link(model_.LinkByName(ecm, "base_link"));
    if (!base_.Valid(ecm)) {
      gzerr << "[vehicle_dynamics] " << name << ": no base_link\n";
      return;
    }
    probe_ = base_.CollisionByName(ecm, "body_collision");
    if (probe_ == gz::sim::kNullEntity) {
      gzerr << "[vehicle_dynamics] " << name << ": base_link has no body_collision\n";
      return;
    }
    probe_in_base_ = ecm.Component<gz::sim::components::Pose>(probe_)->Data();
    gz::sim::enableComponent<gz::sim::components::WorldPose>(ecm, probe_, true);
    gz::sim::enableComponent<gz::sim::components::WorldLinearVelocity>(ecm, probe_, true);
    gz::sim::enableComponent<gz::sim::components::WorldAngularVelocity>(ecm, probe_, true);
    const auto inertial = ecm.Component<gz::sim::components::Inertial>(base_.Entity());
    base_com_ = inertial->Data().Pose().Pos();

    for (const char * j : {"steer_fl_joint", "steer_fr_joint"}) {
      steer_joints_.emplace_back(model_.JointByName(ecm, j));
    }
    for (const char * j : {"wheel_fl_joint", "wheel_fr_joint"}) {
      front_wheels_.emplace_back(model_.JointByName(ecm, j));
    }
    for (const char * j : {"wheel_rl_joint", "wheel_rr_joint"}) {
      rear_wheels_.emplace_back(model_.JointByName(ecm, j));
    }

    auto num = [&sdf](const char * key, double fallback) {
        return sdf->HasElement(key) ? sdf->Get<double>(key) : fallback;
      };
    auto text = [&sdf](const char * key, const std::string & fallback) {
        return sdf->HasElement(key) ? sdf->Get<std::string>(key) : fallback;
      };
    try {
      const vd::Vehicle car = vd::loadVehicle(text("vehicle", "SIM"), text("surface", "default"));
      vp_ = car.v;
      tp_ = car.t;
      ap_ = car.a;
      resistance_ = car.resistance;
      link_ = car.link;
      vesc_ = car.vesc;
      track_ = car.geometry.track_front;
      imu_mount_ = vd::loadMounting(vd::teamConfigDir() + "/sensors_tf.yaml", "imu_link");
      gzmsg << "[vehicle_dynamics] vehicle files: " << car.dir << "\n";
    } catch (const std::exception & e) {
      gzerr << "[vehicle_dynamics] cannot load the vehicle files: " << e.what() << "\n";
      return;
    }
    const double mass_scale = num("mass_scale", 1.0);
    vp_.m *= mass_scale;
    vp_.Iz *= mass_scale;
    wheel_radius_ = num("wheel_radius", 0.05);

    // Not worldEntity(entity, ecm): for a model spawned at run time the parent
    // chain is not queryable yet in Configure, and the 9.81 default would stay.
    gz::sim::World world(gz::sim::worldEntity(ecm));
    if (const auto g = world.Gravity(ecm)) {
      vp_.g = std::abs(g->Z());
    } else {
      gzerr << "[vehicle_dynamics] world gravity not found, using " << vp_.g << "\n";
    }

    const double mu_scale = num("mu_scale", 1.0);
    const double csf = num("cornering_scale_front", 1.0);
    const double csr = num("cornering_scale_rear", 1.0);
    tp_.mu *= mu_scale;
    tp_.front.D *= mu_scale;
    tp_.rear.D *= mu_scale;
    tp_.front.B *= csf;
    tp_.rear.B *= csr;
    // peak friction only: the cornering stiffness B*C*D stays
    const double grip = num("grip_scale", 1.0);
    scaleGrip(tp_, grip, 1.0);
    tp_nominal_ = tp_;
    command_delay_ = std::max(0.0, num("command_delay", 0.0));
    if (const double d = num("steer_delay", -1.0); d >= 0.0) {ap_.steer_delay = d;}
    const double lag = num("actuator_lag_scale", 1.0);
    ap_.steer_tau *= lag;
    ap_.speed_tau_accel *= lag;
    ap_.speed_tau_decel *= lag;

    const char * mode = std::getenv("UNICORN_GZ_SIM_TIME_MODE");
    stamp_with_sim_time_ = !(mode && std::string(mode) == "wall");
    const char * watch = std::getenv("UNICORN_GZ_RTF_WATCHDOG");
    watch_rtf_ = !(watch && (std::string(watch) == "false" || std::string(watch) == "False"));
    clock_period_ = num("clock_period", clock_period_);

    configureSensors(sdf, num);

    startRos(sdf, name);
    configured_ = true;
    gzmsg << "[vehicle_dynamics] " << name << " ready: m=" << vp_.m << " mu=" << tp_.mu
          << " Bf=" << tp_.front.B << " Br=" << tp_.rear.B << " g=" << vp_.g
          << " steer_delay=" << ap_.steer_delay << "\n";
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (!configured_ || info.paused) {return;}
    if (clear_velocity_cmd_) {
      // The velocity commands set by a relocation stay until removed and would pin the body.
      ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(base_.Entity());
      ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(base_.Entity());
      clear_velocity_cmd_ = false;
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (dt <= 0.0) {return;}
    const double t = std::chrono::duration<double>(info.simTime).count();

    if (t >= next_clock_) {
      publishClock(t);
      next_clock_ = std::max(next_clock_ + clock_period_, t);
    }
    if (watch_rtf_) {watchRtf(t);}

    gz::math::Pose3d link_pose;
    gz::math::Vector3d link_velocity, link_rate;
    if (!readBase(ecm, link_pose, link_velocity, link_rate)) {
      return;                                // first step: components not filled yet
    }
    const gz::math::Pose3d * pose = &link_pose;
    const gz::math::Vector3d * v_origin = &link_velocity;
    const gz::math::Vector3d * w = &link_rate;

    const double yaw = pose->Rot().Yaw();
    const double c = std::cos(yaw), s = std::sin(yaw);
    vd::BodyVelocity v;
    v.yaw_rate = w->Z();
    v.vx = c * v_origin->X() + s * v_origin->Y();
    v.vy = -s * v_origin->X() + c * v_origin->Y() + v.yaw_rate * vp_.lr;  // origin -> CoG

    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      if (cmd_new_) {
        delayed_.push_back({t, cmd_servo_, cmd_speed_});
        cmd_new_ = false;
      }
      if (relocate_new_) {
        applyRelocation(ecm);
        relocate_new_ = false;
      }
      if (scale_new_) {
        tp_ = tp_nominal_;
        scaleGrip(tp_, scale_grip_, scale_cornering_);
        scale_new_ = false;
        gzmsg << "[vehicle_dynamics] tyre scale at t=" << t << ": grip " << scale_grip_
              << " cornering " << scale_cornering_ << "\n";
      }
    }
    while (!delayed_.empty() && delayed_.front().time <= t - command_delay_ + 5e-7) {
      steering_.command(t, vd::wheelAngleTarget(delayed_.front().servo, vesc_.servo, link_));
      steer_cmd_ = delayed_.front().servo;
      speed_cmd_ = delayed_.front().speed;
      cmd_time_ = t;
      delayed_.pop_front();
    }
    if (t - cmd_time_ > ap_.command_timeout) {speed_cmd_ = 0.0;}
    const double delta = steering_.step(vp_, ap_, t, dt);
    double wheel_speed = speed_.step(vp_, ap_, speed_cmd_, dt);
    if (coast_.load()) {
      wheel_speed = v.vx;
      speed_.reset(v.vx);
    }

    const vd::Forces f = vd::computeForces(vp_, tp_, v, delta, wheel_speed, ax_filtered_);
    ax_filtered_ = vd::filterAx(tp_, ax_filtered_, f.fx / vp_.m, dt);

    applyAxle(ecm, f.front, vp_.lf + vp_.lr, c, s);
    applyAxle(ecm, f.rear, 0.0, c, s);
    double resistance_force = 0.0;
    if (resistance_.rolling_accel != 0.0 || resistance_.drag != 0.0) {
      resistance_force = vp_.m * vd::resistanceAccel(resistance_, v.vx);
      base_.AddWorldForce(
        ecm, gz::math::Vector3d(c * resistance_force, s * resistance_force, 0.0),
        gz::math::Vector3d(vp_.lr, 0.0, vp_.h) - base_com_);
    }

    // ---- joints: display only (the wheels carry no tangential force)
    for (auto & j : steer_joints_) {
      j.ResetPosition(ecm, {delta});
      j.ResetVelocity(ecm, {0.0});
    }
    for (auto & j : front_wheels_) {
      j.SetVelocity(ecm, {wheel_speed / std::cos(delta) / wheel_radius_});
    }
    for (auto & j : rear_wheels_) {j.SetVelocity(ecm, {wheel_speed / wheel_radius_});}

    // ---- ROS outputs, on a simulation-time grid. A subscriber's clock must not
    // lag the stamps it receives, so /clock goes out first.
    if (t >= next_odom_ && t > last_clock_) {publishClock(t);}
    if (t >= next_odom_) {
      publishTruthOdom(t, *pose, v);
      next_odom_ = std::max(next_odom_ + odom_period_, t);
    }
    updateExternalImu(t, *pose, *v_origin, *w);
    updateVescCore(t, wheel_speed);
    if (t >= next_gt_) {
      publishGt(t, *pose, yaw, v, delta, wheel_speed, f, resistance_force);
      next_gt_ = std::max(next_gt_ + gt_period_, t);
    }
  }

private:
  bool readBase(
    const gz::sim::EntityComponentManager & ecm, gz::math::Pose3d & pose,
    gz::math::Vector3d & velocity, gz::math::Vector3d & rate) const
  {
    const auto at = ecm.Component<gz::sim::components::WorldPose>(probe_);
    const auto v = ecm.Component<gz::sim::components::WorldLinearVelocity>(probe_);
    const auto w = ecm.Component<gz::sim::components::WorldAngularVelocity>(probe_);
    if (!at || !v || !w || at->Data() == gz::math::Pose3d::Zero) {return false;}
    pose = at->Data() * probe_in_base_.Inverse();
    rate = w->Data();
    velocity = v->Data() + rate.Cross(pose.Pos() - at->Data().Pos());
    return true;
  }

  /// Moves the car and clears everything that remembers the old motion.
  void applyRelocation(gz::sim::EntityComponentManager & ecm)
  {
    model_.SetWorldPoseCmd(ecm, relocate_pose_);
    base_.SetLinearVelocity(ecm, gz::math::Vector3d::Zero);
    base_.SetAngularVelocity(ecm, gz::math::Vector3d::Zero);
    clear_velocity_cmd_ = true;
    delayed_.clear();
    steering_.reset();
    speed_.reset(0.0);
    speed_cmd_ = 0.0;
    cmd_time_ = -1e9;
    cmd_speed_ = 0.0;
    ax_filtered_ = 0.0;
    imu_.have_last = false;
    imu_.queue.clear();
    core_.queue.clear();
    gzmsg << "[vehicle_dynamics] relocated to " << relocate_pose_.Pos() << "\n";
  }

  void applyAxle(
    gz::sim::EntityComponentManager & ecm, const vd::AxleState & a, double x,
    double c, double s)
  {
    const gz::math::Vector3d half(
      0.5 * (c * a.fx_body - s * a.fy_body), 0.5 * (s * a.fx_body + c * a.fy_body), 0.0);
    for (const double y : {0.5 * track_, -0.5 * track_}) {
      base_.AddWorldForce(ecm, half, gz::math::Vector3d(x, y, 0.0) - base_com_);
    }
  }

  static void scaleGrip(vd::TireParams & t, double grip, double cornering)
  {
    t.mu *= grip;
    t.front.D *= grip;
    t.rear.D *= grip;
    t.front.B *= cornering / grip;
    t.rear.B *= cornering / grip;
  }

  void publishClock(double t)
  {
    rosgraph_msgs::msg::Clock m;
    m.clock = fromNanoseconds(static_cast<int64_t>(std::llround(t * 1e9)));
    clock_pub_->publish(m);
    last_clock_ = t;
  }

  void watchRtf(double t)
  {
    const auto now = std::chrono::steady_clock::now();
    if (rtf_wall_ == std::chrono::steady_clock::time_point{}) {
      rtf_wall_ = now;
      rtf_sim_ = t;
      return;
    }
    const double wall = std::chrono::duration<double>(now - rtf_wall_).count();
    if (wall < 1.0) {return;}
    const double rtf = (t - rtf_sim_) / wall;
    rtf_wall_ = now;
    rtf_sim_ = t;
    rtf_low_for_ = rtf < kRtfThreshold ? rtf_low_for_ + wall : 0.0;
    rtf_since_log_ += wall;
    if (!stamp_with_sim_time_) {
      if (rtf_low_for_ >= 3.0 && rtf_since_log_ >= 5.0) {
        RCLCPP_WARN(
          node_->get_logger(),
          "RTF %.3f < %.2f for %.0f s: wall-clock stamps (sim_time_mode:=wall) no longer "
          "match the physics; use sim_time_mode:=sim", rtf, kRtfThreshold, rtf_low_for_);
        rtf_since_log_ = 0.0;
      }
    } else if (rtf_since_log_ >= 30.0) {
      RCLCPP_INFO(node_->get_logger(), "RTF %.3f (sim time mode)", rtf);
      rtf_since_log_ = 0.0;
    }
  }

  static builtin_interfaces::msg::Time fromNanoseconds(int64_t ns)
  {
    builtin_interfaces::msg::Time out;
    out.sec = static_cast<int32_t>(ns / 1000000000LL);
    out.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    return out;
  }

  void startRos(const std::shared_ptr<const sdf::Element> & sdf, const std::string & model)
  {
    auto text = [&sdf](const char * key, const std::string & fallback) {
        return sdf->HasElement(key) ? sdf->Get<std::string>(key) : fallback;
      };
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>(
      "vehicle_dynamics_" + model, rclcpp::NodeOptions().context(context_));

    servo_echo_pub_ = node_->create_publisher<std_msgs::msg::Float64>(
      text("servo_echo_topic", "/vesc/sensors/servo_position_command"), 10);

    motor_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
      text("motor_topic", "/vesc/commands/motor/speed"), 10,
      [this](const std_msgs::msg::Float64 & msg) {
        if (!std::isfinite(msg.data)) {return;}
        const double erpm = std::clamp(msg.data, vesc_.speed_min, vesc_.speed_max);
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        cmd_speed_ = (erpm - vesc_.erpm_offset) / vesc_.erpm_gain;
        cmd_new_ = true;
      });
    servo_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
      text("servo_topic", "/vesc/commands/servo/position"), 10,
      [this](const std_msgs::msg::Float64 & msg) {
        if (!std::isfinite(msg.data)) {return;}
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        cmd_servo_ = std::clamp(msg.data, vesc_.servo_min, vesc_.servo_max);
        cmd_new_ = true;
        std_msgs::msg::Float64 echo;
        echo.data = cmd_servo_;
        servo_echo_pub_->publish(echo);
      });
    relocate_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      text("relocate_topic", "/sim/relocate"), 5,
      [this](const geometry_msgs::msg::PoseStamped & msg) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        relocate_pose_ = gz::math::Pose3d(
          msg.pose.position.x, msg.pose.position.y, msg.pose.position.z,
          msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y,
          msg.pose.orientation.z);
        relocate_new_ = true;
      });
    scale_sub_ = node_->create_subscription<std_msgs::msg::Float32MultiArray>(
      text("tire_scale_topic", "/sim/tire_scale"), 10,
      [this](const std_msgs::msg::Float32MultiArray & msg) {
        if (msg.data.size() < 2 || !(msg.data[0] > 0.1f) || !(msg.data[1] > 0.1f)) {return;}
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        scale_grip_ = msg.data[0];
        scale_cornering_ = msg.data[1];
        scale_new_ = true;
      });
    coast_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      text("coast_topic", "/sim/coast"), 10,
      [this](const std_msgs::msg::Bool & msg) {coast_.store(msg.data);});
    state_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
      text("truth_odom_topic", "/sim/odom_truth"), 10);
    gt_pub_ = node_->create_publisher<unicorn_mppi_msgs::msg::GtState>(
      text("gt_topic", "/sim/gt_state"), 10);
    imu_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(
      text("imu_topic", "/microstrain/imu/data"), 50);
    imu_raw_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(
      text("imu_raw_topic", "/microstrain/imu/data_raw"), 50);
    core_pub_ = node_->create_publisher<vesc_msgs::msg::VescStateStamped>(
      text("vesc_core_topic", "/vesc/sensors/core"), 20);

    tf_pub_ = node_->create_publisher<tf2_msgs::msg::TFMessage>("/tf", 100);
    clock_pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);

    rclcpp::ExecutorOptions options;
    options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
    executor_->add_node(node_);
    spinner_ = std::thread([this]() {executor_->spin();});
  }

  builtin_interfaces::msg::Time stamp(double sim_time) const
  {
    const int64_t ns = stamp_with_sim_time_ ?
      static_cast<int64_t>(std::llround(sim_time * 1e9)) :
      std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    return fromNanoseconds(ns);
  }

  // Exact state of base_link in map; the twist is in the body frame.
  void publishTruthOdom(double t, const gz::math::Pose3d & pose, const vd::BodyVelocity & v)
  {
    nav_msgs::msg::Odometry m;
    m.header.stamp = stamp(t);
    m.header.frame_id = "map";
    m.child_frame_id = "base_link";
    m.pose.pose.position.x = pose.Pos().X();
    m.pose.pose.position.y = pose.Pos().Y();
    m.pose.pose.position.z = pose.Pos().Z();
    m.pose.pose.orientation.x = pose.Rot().X();
    m.pose.pose.orientation.y = pose.Rot().Y();
    m.pose.pose.orientation.z = pose.Rot().Z();
    m.pose.pose.orientation.w = pose.Rot().W();
    m.twist.twist.linear.x = v.vx;
    m.twist.twist.linear.y = v.vy - v.yaw_rate * vp_.lr;   // CoG -> base_link
    m.twist.twist.angular.z = v.yaw_rate;
    state_pub_->publish(m);

    geometry_msgs::msg::TransformStamped tf;
    tf.header = m.header;
    tf.child_frame_id = "base_link_truth";
    tf.transform.translation.x = m.pose.pose.position.x;
    tf.transform.translation.y = m.pose.pose.position.y;
    tf.transform.translation.z = m.pose.pose.position.z;
    tf.transform.rotation = m.pose.pose.orientation;
    tf2_msgs::msg::TFMessage tfm;
    tfm.transforms.push_back(tf);
    tf_pub_->publish(tfm);
  }

  void publishGt(
    double t, const gz::math::Pose3d & pose, double yaw, const vd::BodyVelocity & v,
    double delta, double wheel_speed, const vd::Forces & f, double resistance_force)
  {
    unicorn_mppi_msgs::msg::GtState m;
    m.header.stamp = stamp(t);
    m.header.frame_id = "map";
    m.child_frame_id = "base_link";
    m.x = pose.Pos().X();
    m.y = pose.Pos().Y();
    m.yaw = yaw;
    m.v_x = v.vx;
    m.v_y = v.vy;
    m.yaw_rate = v.yaw_rate;
    m.beta = std::atan2(v.vy, std::max(std::abs(v.vx), 1e-3));
    m.steering_angle = delta;
    m.wheel_speed = wheel_speed;
    m.dynamic_weight = f.dynamic_weight;
    m.slip_angle_front = f.front.slip_angle;
    m.slip_angle_rear = f.rear.slip_angle;
    m.slip_ratio_front = f.front.slip_ratio;
    m.slip_ratio_rear = f.rear.slip_ratio;
    m.fx_front = f.front.fx;
    m.fx_rear = f.rear.fx;
    m.fy_front = f.front.fy;
    m.fy_rear = f.rear.fy;
    m.fz_front = f.front.fz;
    m.fz_rear = f.rear.fz;
    m.a_x = (f.fx + resistance_force) / vp_.m;
    m.a_y = f.fy / vp_.m;
    m.yaw_accel = f.mz / vp_.Iz;
    gt_pub_->publish(m);
  }

  template<typename Num>
  void configureSensors(const std::shared_ptr<const sdf::Element> &, const Num & num)
  {
    imu_.enabled = num("imu_rate", 0.0) > 0.0;
    if (imu_.enabled) {
      imu_.period = 1.0 / num("imu_rate", 100.0);
      imu_.delay = std::max(0.0, num("imu_delay", 0.0));
      imu_.from_origin.Set(imu_mount_.p[0], imu_mount_.p[1], imu_mount_.p[2]);
      const auto rpy = imu_mount_.rpy();
      imu_.mount = gz::math::Quaterniond(rpy[0], rpy[1], rpy[2]);
      imu_.accel_noise = num("imu_accel_noise", 0.0);
      imu_.gyro_noise = num("imu_gyro_noise", 0.0);
      imu_.accel_walk = num("imu_accel_walk", 0.0);
      imu_.gyro_walk = num("imu_gyro_walk", 0.0);
      imu_.accel_bias.Set(
        num("imu_accel_bias_x", 0.0), num("imu_accel_bias_y", 0.0), num("imu_accel_bias_z", 0.0));
      imu_.gyro_bias.Set(
        num("imu_gyro_bias_x", 0.0), num("imu_gyro_bias_y", 0.0), num("imu_gyro_bias_z", 0.0));
    }
    core_.period = num("vesc_core_rate", 0.0) > 0.0 ? 1.0 / num("vesc_core_rate", 50.0) : 0.0;
    core_.erpm_gain = vesc_.erpm_gain;
    core_.erpm_offset = vesc_.erpm_offset;
    core_.erpm_noise = num("erpm_noise", 0.0);
    core_.delay = std::max(0.0, num("vesc_core_delay", 0.0));
    rng_.seed(static_cast<uint32_t>(num("sensor_seed", 1.0)));
  }

  gz::math::Vector3d noise(double std)
  {
    return gz::math::Vector3d(std * normal_(rng_), std * normal_(rng_), std * normal_(rng_));
  }

  void updateExternalImu(
    double t, const gz::math::Pose3d & pose, const gz::math::Vector3d & v_origin,
    const gz::math::Vector3d & w)
  {
    if (!imu_.enabled) {return;}
    if (t >= imu_.next) {
      const gz::math::Vector3d v = v_origin + w.Cross(pose.Rot().RotateVector(imu_.from_origin));
      const double T = t - imu_.last_t;
      if (imu_.have_last && T > 0.0 && T < 0.1) {
        const gz::math::Vector3d a = (v - imu_.last_v) / T + gz::math::Vector3d(0, 0, vp_.g);
        const gz::math::Vector3d mean_w = 0.5 * (w + imu_.last_w);
        const auto to_imu = [&](const gz::math::Vector3d & world) {
            return imu_.mount.RotateVectorReverse(pose.Rot().RotateVectorReverse(world));
          };
        imu_.accel_bias += noise(imu_.accel_walk * std::sqrt(T));
        imu_.gyro_bias += noise(imu_.gyro_walk * std::sqrt(T));
        const gz::math::Vector3d f = to_imu(a) + imu_.accel_bias + noise(imu_.accel_noise);
        const gz::math::Vector3d g = to_imu(mean_w) + imu_.gyro_bias + noise(imu_.gyro_noise);
        sensor_msgs::msg::Imu m;
        m.header.stamp = stamp(t - 0.5 * T);
        m.header.frame_id = "imu_link";
        m.linear_acceleration.x = f.X();
        m.linear_acceleration.y = f.Y();
        m.linear_acceleration.z = f.Z();
        m.angular_velocity.x = g.X();
        m.angular_velocity.y = g.Y();
        m.angular_velocity.z = g.Z();
        m.orientation_covariance[0] = -1.0;
        imu_.queue.emplace_back(t + imu_.delay, m);
      }
      imu_.last_v = v;
      imu_.last_w = w;
      imu_.last_t = t;
      imu_.have_last = true;
      imu_.next = std::max(imu_.next + imu_.period, t + 0.5 * imu_.period);
    }
    while (!imu_.queue.empty() && imu_.queue.front().first <= t + 5e-7) {
      imu_pub_->publish(imu_.queue.front().second);
      imu_raw_pub_->publish(imu_.queue.front().second);
      imu_.queue.pop_front();
    }
  }

  void updateVescCore(double t, double wheel_speed)
  {
    if (core_.period <= 0.0) {return;}
    if (t >= core_.next) {
      vesc_msgs::msg::VescStateStamped m;
      m.header.stamp = stamp(t);
      m.state.speed = std::round(
        wheel_speed * core_.erpm_gain + core_.erpm_offset + core_.erpm_noise * normal_(rng_));
      core_.queue.emplace_back(t + core_.delay, m);
      core_.next = std::max(core_.next + core_.period, t + 0.5 * core_.period);
    }
    while (!core_.queue.empty() && core_.queue.front().first <= t + 5e-7) {
      core_pub_->publish(core_.queue.front().second);
      core_.queue.pop_front();
    }
  }

  bool configured_{false};
  gz::sim::Model model_;
  gz::sim::Link base_;
  gz::sim::Entity probe_{gz::sim::kNullEntity};
  gz::math::Pose3d probe_in_base_;
  gz::math::Vector3d base_com_;
  std::vector<gz::sim::Joint> steer_joints_, front_wheels_, rear_wheels_;

  vd::VehicleParams vp_;
  vd::TireParams tp_;
  vd::ActuatorParams ap_;
  vd::SteeringActuator steering_;
  vd::SpeedActuator speed_;
  double wheel_radius_{0.05};
  double track_{0.2032};
  vd::SteeringLink link_;
  vd::VescFile vesc_;
  vd::Pose3 imu_mount_;
  vd::Resistance resistance_;
  std::atomic<bool> coast_{false};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr coast_sub_;
  double ax_filtered_{0.0};

  std::mutex cmd_mutex_;
  double cmd_speed_{0.0}, cmd_servo_{0.5};
  bool cmd_new_{false};
  struct Pending {double time, servo, speed;};
  std::deque<Pending> delayed_;
  double command_delay_{0.0};
  vd::TireParams tp_nominal_;
  double scale_grip_{1.0}, scale_cornering_{1.0};
  bool scale_new_{false};
  double speed_cmd_{0.0}, steer_cmd_{0.0}, cmd_time_{-1e9};

  bool stamp_with_sim_time_{false};
  const double odom_period_{1.0 / 80.0};
  const double gt_period_{0.01};
  double next_odom_{0.0}, next_gt_{0.0};
  bool relocate_new_{false};
  bool clear_velocity_cmd_{false};
  gz::math::Pose3d relocate_pose_;
  double clock_period_{0.01};
  double next_clock_{0.0}, last_clock_{-1.0};

  struct ExternalImu
  {
    bool enabled{false}, have_last{false};
    double period{0.005}, delay{0.0}, next{0.0}, last_t{0.0};
    gz::math::Vector3d from_origin, last_v, last_w, accel_bias, gyro_bias;
    gz::math::Quaterniond mount;
    double accel_noise{0.0}, gyro_noise{0.0}, accel_walk{0.0}, gyro_walk{0.0};
    std::deque<std::pair<double, sensor_msgs::msg::Imu>> queue;
  } imu_;
  struct VescCore
  {
    double period{0.0}, delay{0.0}, next{0.0}, erpm_gain{1.0}, erpm_offset{0.0}, erpm_noise{0.0};
    std::deque<std::pair<double, vesc_msgs::msg::VescStateStamped>> queue;
  } core_;
  std::mt19937 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_, imu_raw_pub_;
  rclcpp::Publisher<vesc_msgs::msg::VescStateStamped>::SharedPtr core_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr servo_echo_pub_;

  static constexpr double kRtfThreshold = 0.95;
  bool watch_rtf_{true};
  std::chrono::steady_clock::time_point rtf_wall_{};
  double rtf_sim_{0.0}, rtf_low_for_{0.0}, rtf_since_log_{1e9};

  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spinner_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr motor_sub_, servo_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr relocate_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr scale_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr state_pub_;
  rclcpp::Publisher<unicorn_mppi_msgs::msg::GtState>::SharedPtr gt_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
};

}  // namespace unicorn_gz

GZ_ADD_PLUGIN(
  unicorn_gz::VehicleDynamicsSystem, gz::sim::System,
  unicorn_gz::VehicleDynamicsSystem::ISystemConfigure,
  unicorn_gz::VehicleDynamicsSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(unicorn_gz::VehicleDynamicsSystem, "unicorn_gz::VehicleDynamicsSystem")
