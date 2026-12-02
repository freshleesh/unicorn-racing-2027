#include <gtest/gtest.h>

#include <cstdlib>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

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
  EXPECT_EQ(a.settings().vehicle.m, 4.62);
  EXPECT_EQ(a.settings().pose_offset, -0.1559);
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
  EXPECT_NEAR(a.settings().pose_offset, 0.13 - 0.1559, 1e-12);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
