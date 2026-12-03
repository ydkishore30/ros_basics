#include <gtest/gtest.h>
#include "my_robot_practice/diff_drive_math.hpp"

using namespace my_robot_practice;

TEST(WheelSpeeds, SpinInPlace)
{
  auto s = wheelSpeeds(0.0, 1.0, 0.30, 0.05);
  EXPECT_DOUBLE_EQ(s.left, -3.0);
  EXPECT_DOUBLE_EQ(s.right, 3.0);
}

TEST(WheelSpeeds, Straight)
{
  auto s = wheelSpeeds(0.2, 0.0, 0.30, 0.05);
  EXPECT_DOUBLE_EQ(s.left, 4.0);
  EXPECT_DOUBLE_EQ(s.right, 4.0);
}

TEST(RobotVelocity, TurnLeft)
{
  auto r = robotVelocity(0.02, 0.05, 0.30, 0.1);
  EXPECT_NEAR(r.v, 0.35, 1e-9);
  EXPECT_NEAR(r.w, 1.0, 1e-9);
}