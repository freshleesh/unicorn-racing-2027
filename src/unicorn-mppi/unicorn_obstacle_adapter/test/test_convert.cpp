#include <gtest/gtest.h>

#include <limits>

#include "unicorn_obstacle_adapter/convert.hpp"

namespace
{
ur_msgs::msg::Obstacle obstacle(double x, double y, double size, bool is_static = true)
{
  ur_msgs::msg::Obstacle o;
  o.x_m = x;
  o.y_m = y;
  o.size = size;
  o.is_static = is_static;
  return o;
}

ur_msgs::msg::ObstacleArray array(std::vector<ur_msgs::msg::Obstacle> obstacles)
{
  ur_msgs::msg::ObstacleArray a;
  a.header.frame_id = "map";
  a.header.stamp.sec = 7;
  a.obstacles = std::move(obstacles);
  return a;
}
}  // namespace

TEST(Convert, ASizeBelowTheMinimumIsRaisedAndALargerOneKept)
{
  const auto out = unicorn_obstacle_adapter::toCircles(
    array({obstacle(1.0, 2.0, 0.05), obstacle(3.0, -4.0, 0.42)}), 0.30, true);
  ASSERT_EQ(out.x.size(), 2u);
  EXPECT_FLOAT_EQ(out.x[0], 1.0f);
  EXPECT_FLOAT_EQ(out.y[0], 2.0f);
  EXPECT_FLOAT_EQ(out.diameter[0], 0.30f);
  EXPECT_FLOAT_EQ(out.x[1], 3.0f);
  EXPECT_FLOAT_EQ(out.y[1], -4.0f);
  EXPECT_FLOAT_EQ(out.diameter[1], 0.42f);
  EXPECT_EQ(out.header.frame_id, "map");
  EXPECT_EQ(out.header.stamp.sec, 7);
}

TEST(Convert, UnusableValuesAreDroppedOrReplaced)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto out = unicorn_obstacle_adapter::toCircles(
    array({obstacle(nan, 0.0, 0.2), obstacle(0.0, nan, 0.2), obstacle(1.0, 1.0, nan)}), 0.30, true);
  ASSERT_EQ(out.x.size(), 1u);
  EXPECT_FLOAT_EQ(out.diameter[0], 0.30f);
}

TEST(Convert, MovingObstaclesCanBeLeftOut)
{
  const auto in = array({obstacle(1.0, 0.0, 0.3, true), obstacle(2.0, 0.0, 0.3, false)});
  EXPECT_EQ(unicorn_obstacle_adapter::toCircles(in, 0.30, true).x.size(), 2u);
  const auto out = unicorn_obstacle_adapter::toCircles(in, 0.30, false);
  ASSERT_EQ(out.x.size(), 1u);
  EXPECT_FLOAT_EQ(out.x[0], 1.0f);
}
