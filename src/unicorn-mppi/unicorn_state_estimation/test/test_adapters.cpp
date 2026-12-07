#include <gtest/gtest.h>

#include <cstdlib>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "adapters.hpp"
#include "unicorn_state_estimation/mount.hpp"

using unicorn_se::Adapters;

namespace
{
std::shared_ptr<rclcpp::Node> makeNode(
  const std::string & vehicle, std::vector<rclcpp::Parameter> extra = {})
{
  setenv("UNICORN_WS", WORKSPACE_DIR, 1);
  std::vector<std::string> args{"test", "--ros-args", "--params-file",
    std::string(ESTIMATOR_CONFIG_DIR) + "/state_estimator.yaml"};
  rclcpp::NodeOptions options;
  options.arguments(args);
  extra.emplace_back("vehicle", vehicle);
  options.parameter_overrides(extra);
  return std::make_shared<rclcpp::Node>("state_estimator", options);
}

template<typename M>
rclcpp::SerializedMessage serialized(const M & m)
{
  rclcpp::SerializedMessage raw;
  rclcpp::Serialization<M>().serialize_message(&m, &raw);
  return raw;
}

geometry_msgs::msg::TransformStamped transform(
  const std::string & parent, const std::string & child, double x, double y, double z,
  double roll, double pitch, double yaw)
{
  const Eigen::Quaterniond q(unicorn_se::mountRotation(roll, pitch, yaw));
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = parent;
  t.child_frame_id = child;
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.translation.z = z;
  t.transform.rotation.w = q.w();
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  return t;
}

void feedTf(Adapters & a, const std::vector<geometry_msgs::msg::TransformStamped> & transforms)
{
  tf2_msgs::msg::TFMessage m;
  m.transforms = transforms;
  a.feed("tf_static", serialized(m), 0.0);
}

void feedImu(Adapters & a, double t)
{
  sensor_msgs::msg::Imu m;
  m.header.stamp.sec = static_cast<int>(t);
  m.header.stamp.nanosec = static_cast<uint32_t>((t - static_cast<int>(t)) * 1e9);
  m.linear_acceleration.x = 0.4;
  m.linear_acceleration.y = -9.8;
  m.linear_acceleration.z = 0.7;
  m.angular_velocity.x = 0.01;
  m.angular_velocity.y = -0.5;
  m.angular_velocity.z = 0.02;
  a.feed("imu", serialized(m), t);
}

std::vector<rclcpp::Parameter> tfSource()
{
  return {rclcpp::Parameter("mount.source", std::string("tf")),
    rclcpp::Parameter("init.static_calibration", false)};
}
}  // namespace

TEST(Adapters, TakesVehicleMountServoAndErpmFromTheirFiles)
{
  auto node = makeNode("SIM");
  Adapters a(*node, [](const unicorn_se::Measurement &) {});
  const auto & s = a.settings();
  EXPECT_EQ(s.vehicle.m, 3.47);
  EXPECT_EQ(s.vehicle.lr, 0.17145);
  EXPECT_NEAR(s.imu_x, 0.27 - 0.17145, 1e-12);
  EXPECT_NEAR(s.imu_y, 0.0, 1e-12);
  EXPECT_TRUE(a.mountMatrix().isApprox(unicorn_se::mountRotation(-1.5688, -0.0051, 3.1416), 1e-9));
  EXPECT_EQ(a.erpmGain(), 4675.0);
  EXPECT_EQ(a.actuator().steer_delay, 0.025);
  EXPECT_EQ(s.pose_offset, -0.17145);
  EXPECT_EQ(a.outputReferenceX(), -0.17145);
}

TEST(Adapters, CarReadsTheCarFiles)
{
  auto node = makeNode("CAR");
  Adapters a(*node, [](const unicorn_se::Measurement &) {});
  EXPECT_EQ(a.settings().vehicle.m, 3.83);
  EXPECT_EQ(a.settings().pose_offset, -0.1599);
  EXPECT_EQ(a.actuator().steer_delay, 0.04);
}

TEST(Adapters, SingleMountValuesCanBeReplacedAndAPoseFrameIsLookedUp)
{
  auto node = makeNode(
    "CAR", {rclcpp::Parameter("imu.mount.pitch", 0.249),
      rclcpp::Parameter("pose.reference_frame", std::string("gl5_laser"))});
  Adapters a(*node, [](const unicorn_se::Measurement &) {});
  EXPECT_TRUE(a.mountMatrix().isApprox(
      unicorn_se::mountRotation(-1.5688, 0.249, 3.1416), 1e-9));
  EXPECT_NEAR(a.settings().pose_offset, 0.13 - 0.1599, 1e-12);
}

TEST(AdaptersTfMount, InputsAreDroppedUntilTheMountArrives)
{
  auto node = makeNode("SIM", tfSource());
  int emitted = 0;
  Adapters a(*node, [&](const unicorn_se::Measurement &) {++emitted;});
  EXPECT_FALSE(a.mounted());
  feedImu(a, 10.0);
  EXPECT_EQ(emitted, 0);
  feedTf(a, {transform("base_link", "laser", 0.27, 0.0, 0.1, 0.0, 0.0, 0.0)});
  EXPECT_FALSE(a.mounted());
  feedTf(a, {transform("base_link", "imu_link", 0.27, 0.0, 0.18, -1.5688, -0.0051, 3.1416)});
  EXPECT_TRUE(a.mounted());
  feedImu(a, 10.01);
  EXPECT_EQ(emitted, 1);
}

TEST(AdaptersTfMount, SameValuesGiveTheSameMeasurementsAsTheFile)
{
  std::vector<unicorn_se::Measurement> from_file, from_tf;
  auto file_node = makeNode("SIM", {rclcpp::Parameter("init.static_calibration", false)});
  auto tf_node = makeNode("SIM", tfSource());
  Adapters f(*file_node, [&](const unicorn_se::Measurement & z) {from_file.push_back(z);});
  Adapters t(*tf_node, [&](const unicorn_se::Measurement & z) {from_tf.push_back(z);});
  // a chain, as a URDF would publish it
  feedTf(t, {transform("base_link", "deck", 0.2, 0.0, 0.1, 0.0, 0.0, 0.0),
      transform("deck", "imu_link", 0.07, 0.0, 0.08, -1.5688, -0.0051, 3.1416)});
  EXPECT_TRUE(f.mounted());
  ASSERT_TRUE(t.mounted());
  EXPECT_NEAR(t.settings().imu_x, f.settings().imu_x, 1e-9);
  EXPECT_NEAR(t.settings().imu_y, f.settings().imu_y, 1e-9);
  EXPECT_NEAR(t.settings().pose_offset, f.settings().pose_offset, 1e-12);
  EXPECT_TRUE(t.mountMatrix().isApprox(f.mountMatrix(), 1e-9));
  feedImu(f, 5.0);
  feedImu(t, 5.0);
  ASSERT_EQ(from_file.size(), 1u);
  ASSERT_EQ(from_tf.size(), 1u);
  EXPECT_NEAR(from_tf[0].ax, from_file[0].ax, 1e-9);
  EXPECT_NEAR(from_tf[0].ay, from_file[0].ay, 1e-9);
  EXPECT_NEAR(from_tf[0].gyro, from_file[0].gyro, 1e-9);
}

TEST(AdaptersTfMount, PoseFrameAndSingleReplacementsAreAppliedToTheTransforms)
{
  auto params = tfSource();
  params.emplace_back("imu.mount.pitch", 0.249);
  params.emplace_back("pose.reference_frame", std::string("laser"));
  auto node = makeNode("CAR", params);
  Adapters a(*node, [](const unicorn_se::Measurement &) {});
  feedTf(a, {transform("base_link", "imu_link", 0.27, 0.0, 0.05, 0.0, 0.0, 3.14159265)});
  EXPECT_FALSE(a.mounted());
  feedTf(a, {transform("base_link", "laser", 0.27, 0.0, 0.087, 0.0, 0.0, 0.0)});
  ASSERT_TRUE(a.mounted());
  EXPECT_TRUE(a.mountMatrix().isApprox(unicorn_se::mountRotation(0.0, 0.249, 3.14159265), 1e-7));
  EXPECT_NEAR(a.settings().pose_offset, 0.27 - a.settings().vehicle.lr, 1e-12);
}

TEST(AdaptersTfMount, AnUnknownSourceIsRefused)
{
  auto node = makeNode("SIM", {rclcpp::Parameter("mount.source", std::string("urdf"))});
  EXPECT_THROW(Adapters(*node, [](const unicorn_se::Measurement &) {}), std::runtime_error);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
