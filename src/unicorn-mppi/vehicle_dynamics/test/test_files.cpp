#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "vehicle_dynamics/files.hpp"
#include "vehicle_dynamics/tire.hpp"

using namespace vehicle_dynamics;
namespace fs = std::filesystem;

namespace
{
class Files : public ::testing::Test
{
protected:
  void SetUp() override {setenv("UNICORN_WS", WORKSPACE_DIR, 1);}
};

std::string temp(const std::string & name, const std::string & text)
{
  const std::string path = testing::TempDir() + "/" + name;
  std::ofstream(path) << text;
  return path;
}

void write(const fs::path & path, const std::string & text)
{
  fs::create_directories(path.parent_path());
  std::ofstream(path) << text;
}

void expectSameTire(const TireParams & a, const TireParams & b)
{
  EXPECT_EQ(a.mu, b.mu);
  for (auto [x, y] : {std::pair{a.front, b.front}, std::pair{a.rear, b.rear}}) {
    EXPECT_EQ(x.B, y.B); EXPECT_EQ(x.C, y.C); EXPECT_EQ(x.D, y.D); EXPECT_EQ(x.E, y.E);
  }
  EXPECT_EQ(a.kx, b.kx); EXPECT_EQ(a.slip_v_ref, b.slip_v_ref);
  EXPECT_EQ(a.load_transfer_tau, b.load_transfer_tau);
  EXPECT_EQ(a.blend_v_low, b.blend_v_low); EXPECT_EQ(a.blend_v_high, b.blend_v_high);
  EXPECT_EQ(a.lateral_tau, b.lateral_tau);
}
}  // namespace

TEST_F(Files, EveryShippedVehicleLoadsAndMatchesTheWheelbase)
{
  for (const std::string name : {"SIM", "CAR", "SIM_IDTEST"}) {
    const Vehicle v = loadVehicle(name);
    EXPECT_NEAR(v.v.lf + v.v.lr, v.vesc.wheelbase, kWheelbaseTolerance) << name;
  }
}

TEST_F(Files, TeamFilesAreTheSourceOfTheLimitsAndTheCalibration)
{
  const Vehicle v = loadVehicle("SIM");
  EXPECT_EQ(v.vesc.wheelbase, 0.33);
  EXPECT_EQ(v.vesc.erpm_gain, 4675.0);
  EXPECT_EQ(v.vesc.servo.gain, -1.0);
  EXPECT_EQ(v.vesc.servo.offset, 0.463);
  EXPECT_LT(v.vesc.servo_min, v.vesc.servo_max);
  EXPECT_EQ(v.vesc.speed_max, -v.vesc.speed_min);
  EXPECT_EQ(v.v.s_max, v.gate.max_steering_left);
  EXPECT_EQ(v.v.s_min, -v.gate.max_steering_right);
  EXPECT_EQ(v.v.v_max, v.gate.max_speed);
}

TEST_F(Files, SimKeepsTheOldValuesExceptTheWheelbaseFit)
{
  const Vehicle v = loadVehicle("SIM");
  EXPECT_EQ(v.v.m, 3.47); EXPECT_EQ(v.v.Iz, 0.04712); EXPECT_EQ(v.v.lr, 0.17145);
  EXPECT_EQ(v.v.h, 0.074); EXPECT_EQ(v.v.lf, 0.15855);
  EXPECT_EQ(v.v.sv_max, 3.2); EXPECT_EQ(v.a.accel_limit, 9.51);
  EXPECT_EQ(v.a.steer_delay, 0.025); EXPECT_EQ(v.a.steer_tau, 0.02);
  const TireParams defaults;
  expectSameTire(v.t, defaults);
}

TEST_F(Files, CarKeepsItsOwnBodyAndTheMovedAccelerationLimit)
{
  const Vehicle car = loadVehicle("CAR"), sim = loadVehicle("SIM");
  EXPECT_EQ(car.v.m, 3.83); EXPECT_EQ(car.v.Iz, 0.048); EXPECT_EQ(car.v.lf, 0.1701);
  EXPECT_EQ(car.v.lr, 0.1599); EXPECT_EQ(car.v.h, 0.014); EXPECT_EQ(car.a.accel_limit, 3.0);
  EXPECT_EQ(car.a.steer_delay, 0.04);
  expectSameTire(car.t, sim.t);
}

TEST_F(Files, MissingKeyAndMissingFileAreNamed)
{
  VehicleParams v;
  try {
    loadVehicleFile(temp("v.yaml", "mass: 1.0\n"), v);
    FAIL() << "a missing key must throw";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("yaw_inertia"), std::string::npos) << e.what();
  }
  TireParams t;
  EXPECT_THROW(loadTireFile("/nonexistent.yaml", t), std::runtime_error);
}

TEST_F(Files, WithoutTheWorkspaceVariableTheErrorSaysSo)
{
  unsetenv("UNICORN_WS");
  try {
    loadVehicle("SIM");
    FAIL() << "UNICORN_WS unset must throw";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("UNICORN_WS"), std::string::npos) << e.what();
  }
}

TEST_F(Files, AWheelbaseThatDisagreesWithVescYamlFails)
{
  const fs::path ws = fs::path(testing::TempDir()) / "ws_mismatch";
  fs::remove_all(ws);
  for (const char * f : {"vehicle.yaml", "actuators.yaml", "tires/default.yaml"}) {
    fs::create_directories((ws / "src/unicorn-mppi/config/X" / f).parent_path());
    fs::copy_file(fs::path(WORKSPACE_DIR) / "src/unicorn-mppi/config/SIM" / f,
      ws / "src/unicorn-mppi/config/X" / f);
  }
  for (const char * f : {"cmd_gate.yaml"}) {
    fs::create_directories(ws / "src/unicorn_bringup/config");
    fs::copy_file(fs::path(WORKSPACE_DIR) / "src/unicorn_bringup/config" / f,
      ws / "src/unicorn_bringup/config" / f);
  }
  write(ws / "src/unicorn_bringup/config/vesc.yaml",
    "/**:\n  ros__parameters:\n    speed_to_erpm_gain: 4675.0\n    speed_to_erpm_offset: 0.0\n"
    "    steering_angle_to_servo_gain: -1.0\n    steering_angle_to_servo_offset: 0.463\n"
    "    wheelbase: 0.307\n    servo_min: 0.06\n    servo_max: 0.89\n"
    "    speed_min: -46750.0\n    speed_max: 46750.0\n");
  setenv("UNICORN_WS", ws.c_str(), 1);
  try {
    loadVehicle("X");
    FAIL() << "a + b != wheelbase must throw";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("wheelbase"), std::string::npos) << e.what();
  }
}

TEST_F(Files, MountingReadsTheTeamSensorFile)
{
  const std::string path = temp("tf.yaml",
    "parent: base_link\ntransforms:\n"
    "  gl5_laser: {x: 0.130, y: 0.0, z: 0.140, roll: 0.0, pitch: 0.0, yaw: 0.015}\n"
    "  imu_link: {x: 0.27, y: 0.0, z: 0.18, roll: -1.5688, pitch: -0.0051, yaw: 3.1416}\n");
  const Pose3 laser = loadMounting(path, "gl5_laser");
  EXPECT_NEAR(laser.p[0], 0.13, 1e-12);
  EXPECT_NEAR(laser.p[2], 0.14, 1e-12);
  EXPECT_NEAR(laser.rpy()[2], 0.015, 1e-12);
  const Pose3 imu = loadMounting(path, "imu_link");
  EXPECT_NEAR(imu.rpy()[0], -1.5688, 1e-9);
  EXPECT_NEAR(imu.rpy()[1], -0.0051, 1e-9);
  EXPECT_THROW(loadMounting(path, "nowhere"), std::runtime_error);
}

TEST_F(Files, TeamSensorFileHasTheFramesTheStackUses)
{
  const std::string path = teamConfigDir() + "/sensors_tf.yaml";
  EXPECT_NO_THROW(loadMounting(path, "gl5_laser"));
  EXPECT_NO_THROW(loadMounting(path, "imu_link"));
}

TEST_F(Files, OutlineOfTheSimCar)
{
  const Vehicle sim = loadVehicle("SIM");
  const Outline o = outline(sim.v, sim.geometry);
  EXPECT_EQ(static_cast<float>(o.front), 0.284f);
  EXPECT_EQ(static_cast<float>(o.rear), -0.296f);
  EXPECT_EQ(static_cast<float>(o.half_width), 0.1216f);
  EXPECT_EQ(static_cast<float>(o.circle_offsets[0]), -0.191f);
  EXPECT_EQ(static_cast<float>(o.circle_offsets[1]), -0.006f);
  EXPECT_EQ(static_cast<float>(o.circle_offsets[2]), 0.179f);
}

TEST_F(Files, OutlineUsesTheRearOverhangWhenGiven)
{
  VehicleParams v;
  v.lf = 0.1701;
  v.lr = 0.1599;
  Geometry g{0.237, 0.237, 0.286, 0.2032, 0.545};
  g.rear_overhang = 0.125;
  const Outline o = outline(v, g);
  EXPECT_NEAR(o.rear, -0.285, 1e-9);
  EXPECT_NEAR(o.front, 0.260, 1e-9);
}

TEST(RightGain, ConvertsOnlyRightTurnsAndRoundTrips)
{
  EXPECT_DOUBLE_EQ(wheelFromCommand(0.3, 0.83), 0.3);
  EXPECT_DOUBLE_EQ(wheelFromCommand(-0.5, 0.83), -0.415);
  EXPECT_DOUBLE_EQ(commandFromWheel(0.3, 0.83), 0.3);
  EXPECT_DOUBLE_EQ(commandFromWheel(-0.415, 0.83), -0.5);
  EXPECT_DOUBLE_EQ(commandFromWheel(-0.4, 1.0), -0.4);
}

TEST(SteeringLink, NeutralLinkReturnsTheDecodedAngle)
{
  const ServoMap driver{-1.0, 0.463};
  for (const double angle : {0.0, 0.1234567, -0.38, 0.3}) {
    EXPECT_NEAR(wheelAngleTarget(driver.gain * angle + driver.offset, driver, {}), angle, 1e-15);
  }
}

TEST(SteeringLink, ALinkScalesAndShiftsTheDecodedAngle)
{
  const ServoMap driver{-1.0, 0.463};
  const SteeringLink link{0.95, 0.02};
  for (const double angle : {-0.3, 0.0, 0.25}) {
    EXPECT_NEAR(wheelAngleTarget(driver.gain * angle + driver.offset, driver, link),
      0.95 * angle + 0.02, 1e-12);
  }
}

TEST_F(Files, ResistanceIsZeroInSimAndCarAndPresentInTheIdentificationSet)
{
  for (const std::string name : {"SIM", "CAR"}) {
    const Vehicle v = loadVehicle(name);
    EXPECT_EQ(v.resistance.rolling_accel, 0.0);
    EXPECT_EQ(v.resistance.drag, 0.0);
  }
  EXPECT_GT(loadVehicle("SIM_IDTEST").resistance.rolling_accel, 0.0);
}

TEST_F(Files, IdentificationSetTyresPeakEarlyAndFallAway)
{
  const Vehicle v = loadVehicle("SIM_IDTEST");
  for (const auto & [axle, peak] : {std::pair{v.t.front, 0.18}, std::pair{v.t.rear, 0.22}}) {
    double best = 0.0, at = 0.0;
    for (double a = 0.0; a < 1.5; a += 0.001) {
      const double f = -magicFormulaLateral(axle, a);
      if (f > best) {best = f; at = a;}
    }
    EXPECT_NEAR(at, peak, 0.004);
    EXPECT_NEAR(-magicFormulaLateral(axle, 1e6) / best, 0.65, 0.01);
    EXPECT_LT(axle.E, 0.0);
  }
}

TEST_F(Files, IdentificationSetActuatorsAndLinkDifferFromSim)
{
  const Vehicle id = loadVehicle("SIM_IDTEST"), sim = loadVehicle("SIM");
  EXPECT_EQ(id.a.steer_delay, 0.035);
  EXPECT_EQ(id.a.steer_tau, 0.030);
  EXPECT_EQ(id.v.sv_max, 2.5);
  EXPECT_EQ(id.a.accel_limit, 5.0);
  EXPECT_NE(id.a.speed_tau_accel, sim.a.speed_tau_accel);
  EXPECT_EQ(id.link.scale, 0.95);
  EXPECT_EQ(id.link.offset, 0.02);
  EXPECT_EQ(sim.link.scale, 1.0);
}
