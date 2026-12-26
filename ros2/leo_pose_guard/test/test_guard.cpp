#include <limits>
#include <gtest/gtest.h>
#include "guard.hpp"

using namespace std::chrono_literals;
using leo::Guard;

class PoseTest : public testing::Test
{
protected:
  Guard guard{"slam_world", 0.1, 1.0};
  Guard::Clock::time_point now{};
  Guard::Pose msg;

  void SetUp() override
  {
    msg.header.frame_id = "slam_world";
    msg.pose.orientation.w = 1;
    ASSERT_EQ("OK", guard.observe(msg, now));
    msg.header.stamp.sec = 1;
  }
};

TEST_F(PoseTest, MeasuresThreeDimensionalStep)
{
  msg.pose.position.x = 0.1;
  EXPECT_EQ("OK", guard.observe(msg, now));
  msg.pose.position.y = msg.pose.position.z = 0.08;
  msg.header.stamp.sec++;
  EXPECT_EQ("JUMP", guard.observe(msg, now));
  msg.header.stamp.sec++;
  EXPECT_EQ("OK", guard.observe(msg, now));
}

TEST_F(PoseTest, RejectsDuplicateAndReorderedTime)
{
  EXPECT_EQ("OK", guard.observe(msg, now));
  EXPECT_EQ("INVALID_TIME", guard.observe(msg, now));
  msg.header.stamp.sec = 0;
  EXPECT_EQ("INVALID_TIME", guard.observe(msg, now));
}

TEST_F(PoseTest, InvalidInputsDoNotReplacePreviousPose)
{
  msg.header.frame_id = "map";
  EXPECT_EQ("FRAME_MISMATCH", guard.observe(msg, now));
  msg.header.frame_id = "slam_world";
  msg.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ("INVALID_POSE", guard.observe(msg, now));
  msg.pose.position.x = 1;
  msg.pose.orientation.w = 0;
  EXPECT_EQ("INVALID_POSE", guard.observe(msg, now));
  msg.pose.orientation.w = 1;
  EXPECT_EQ("JUMP", guard.observe(msg, now));
}

TEST_F(PoseTest, TimeoutOnceThenRestartWithNewClock)
{
  EXPECT_FALSE(guard.check_timeout(now + 999ms));
  msg.header.frame_id.clear();
  EXPECT_EQ("FRAME_MISMATCH", guard.observe(msg, now + 999ms));
  EXPECT_TRUE(guard.check_timeout(now + 1s));
  EXPECT_FALSE(guard.check_timeout(now + 2s));
  msg.header.frame_id = "slam_world";
  msg.header.stamp.sec = 0;
  msg.pose.position.x = 10;
  EXPECT_EQ("OK", guard.observe(msg, now + 2s));
}

TEST(Parameters, RejectInvalidLimits)
{
  EXPECT_THROW(Guard("", 1, 1), std::invalid_argument);
  EXPECT_THROW(Guard("map", -1, 1), std::invalid_argument);
  EXPECT_THROW(Guard("map", 1, std::numeric_limits<double>::infinity()), std::invalid_argument);
}
