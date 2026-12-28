// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// slack（ボールより先に着ける余裕）の現在の定義を固定する。
// slack = ボール到達時刻 − ロボット到達時刻 + slack_time_offset。正ならロボットが先に着く。

#include <gtest/gtest.h>

#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_physics/slack_time_config.hpp>
#include <crane_physics/travel_time.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
namespace
{
auto makeRobot(uint8_t id, double x, double y) -> crane_msgs::msg::RobotInfo
{
  crane_msgs::msg::RobotInfo robot;
  robot.id = id;
  robot.available_vision = true;
  robot.pose.x = x;
  robot.pose.y = y;
  return robot;
}

auto makeWorldModel(double ball_speed) -> crane_msgs::msg::WorldModel
{
  crane_msgs::msg::WorldModel msg;
  msg.field_info.x = 12.0;
  msg.field_info.y = 9.0;
  msg.penalty_area_size.x = 1.8;
  msg.penalty_area_size.y = 3.6;
  msg.goal_size.x = 0.18;
  msg.goal_size.y = 1.8;
  msg.ball_info.detected = true;
  msg.ball_info.position.x = 0.0;
  msg.ball_info.position.y = 0.0;
  msg.ball_info.velocity.x = ball_speed;
  msg.ball_info.state =
    ball_speed > 0.0 ? crane_msgs::msg::BallInfo::ROLLING : crane_msgs::msg::BallInfo::STOPPED;
  return msg;
}

class SlackTimeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_slack_time");
    world_model = std::make_shared<WorldModelWrapper>(*node, false);
  }

  auto update(const crane_msgs::msg::WorldModel & msg) -> void { world_model->update(msg); }

  auto ourRobots() { return world_model->ours().robotsWhere().available().get(); }

  rclcpp::Node::SharedPtr node;
  std::shared_ptr<WorldModelWrapper> world_model;
  SlackTimeConfig config;
};

TEST_F(SlackTimeTest, DefaultConfigIsWhatSkillsActuallyUse)
{
  // launch の slack.* は world_model_publisher にしか届かない。
  // スキルと分析は、この構造体の既定値で動いている。
  EXPECT_DOUBLE_EQ(world_model->getSlackConfig().robot_max_acceleration, 2.5);
  EXPECT_DOUBLE_EQ(world_model->getSlackConfig().robot_max_velocity, 5.0);
  EXPECT_DOUBLE_EQ(world_model->getSlackConfig().slack_time_offset, 0.5);
}

TEST_F(SlackTimeTest, SlackIsBallTimeMinusRobotTimePlusOffset)
{
  auto msg = makeWorldModel(2.0);
  msg.robot_info_ours.push_back(makeRobot(0, 1.5, 1.0));
  update(msg);

  const auto slacks = world_model->getSlackInterceptPointAndSlackTimeArray(ourRobots(), config);
  ASSERT_GE(slacks.size(), 20u);

  const auto & ball = world_model->ball();
  for (size_t i = 0; i < slacks.size(); ++i) {
    const double ball_time = config.time_step * static_cast<double>(i);
    const Point expected_point = ball.getPredictedPosition(ball_time);
    EXPECT_NEAR((slacks[i].intercept_point - expected_point).norm(), 0.0, 1e-9) << "i=" << i;

    // ボールが機体の横を通り過ぎた後の点では、機体は後ろから追う形になる。
    // そのぶんの回り込みの時間を含めて比べる。
    const double robot_time = getTravelTimeWithApproachPenalty(
      Point(1.5, 1.0), Vector2::Zero(), expected_point, ball.getPredictedVelocity(ball_time),
      config.robot_max_acceleration, config.robot_max_velocity, config.circling_radius);
    EXPECT_NEAR(slacks[i].slack_time, ball_time - robot_time + config.slack_time_offset, 1e-9)
      << "i=" << i;
    EXPECT_NEAR(slacks[i].ball_time, ball_time, 1e-9) << "i=" << i;
    EXPECT_NEAR(slacks[i].robot_time, robot_time, 1e-9) << "i=" << i;
    EXPECT_DOUBLE_EQ(slacks[i].margin, config.slack_time_offset) << "i=" << i;
  }
}

TEST_F(SlackTimeTest, MinIsFirstReachablePointAndMaxIsLargestSlack)
{
  auto msg = makeWorldModel(2.0);
  msg.robot_info_ours.push_back(makeRobot(0, 1.5, 1.0));
  update(msg);

  const auto slacks = world_model->getSlackInterceptPointAndSlackTimeArray(ourRobots(), config);
  const auto [min_slack, max_slack] =
    world_model->getMinMaxSlackInterceptPointAndSlackTime(ourRobots(), config);
  ASSERT_TRUE(min_slack.has_value());
  ASSERT_TRUE(max_slack.has_value());

  double largest = slacks.front().slack_time;
  bool found_first_positive = false;
  for (const auto & slack : slacks) {
    largest = std::max(largest, slack.slack_time);
    if (!found_first_positive && slack.slack_time > 0.0) {
      found_first_positive = true;
      EXPECT_NEAR((min_slack->intercept_point - slack.intercept_point).norm(), 0.0, 1e-9);
    }
  }
  EXPECT_TRUE(found_first_positive);
  EXPECT_DOUBLE_EQ(max_slack->slack_time, largest);
}

// 止まっているボールは、現在位置の 1 点だけを評価する。
TEST_F(SlackTimeTest, StoppedBallYieldsSinglePointAtBall)
{
  auto msg = makeWorldModel(0.0);
  msg.robot_info_ours.push_back(makeRobot(0, 1.0, 0.0));
  update(msg);

  const auto slacks = world_model->getSlackInterceptPointAndSlackTimeArray(ourRobots(), config);
  ASSERT_EQ(slacks.size(), 1u);
  EXPECT_NEAR(slacks.front().intercept_point.norm(), 0.0, 1e-9);

  const double robot_time = getTravelTimeTrapezoidal(
    Point(1.0, 0.0), Vector2::Zero(), Point(0.0, 0.0), config.robot_max_acceleration,
    config.robot_max_velocity);
  EXPECT_NEAR(slacks.front().slack_time, -robot_time + config.slack_time_offset, 1e-9);
}

// ボールの後ろから追う機体には、前へ回り込む時間が足される。
// 回り込みの半径を大きくすると、そのぶん slack が小さくなる。
TEST_F(SlackTimeTest, CirclingRadiusReducesSlackWhenChasingFromBehind)
{
  auto msg = makeWorldModel(2.0);
  msg.robot_info_ours.push_back(makeRobot(0, -1.0, 0.0));
  update(msg);

  SlackTimeConfig wide = config;
  wide.circling_radius = 1.0;
  const auto narrow_slacks =
    world_model->getSlackInterceptPointAndSlackTimeArray(ourRobots(), config);
  const auto wide_slacks = world_model->getSlackInterceptPointAndSlackTimeArray(ourRobots(), wide);

  ASSERT_EQ(narrow_slacks.size(), wide_slacks.size());
  ASSERT_FALSE(narrow_slacks.empty());
  bool any_reduced = false;
  for (size_t i = 0; i < narrow_slacks.size(); ++i) {
    EXPECT_LE(wide_slacks[i].slack_time, narrow_slacks[i].slack_time + 1e-9) << "i=" << i;
    any_reduced = any_reduced || wide_slacks[i].slack_time < narrow_slacks[i].slack_time - 1e-6;
  }
  EXPECT_TRUE(any_reduced);
}

// ボールの前で待つ機体には、回り込みの時間は足されない。
TEST_F(SlackTimeTest, CirclingRadiusHasNoEffectWhenWaitingAhead)
{
  auto msg = makeWorldModel(2.0);
  msg.robot_info_ours.push_back(makeRobot(0, 4.0, 0.0));
  update(msg);

  SlackTimeConfig wide = config;
  wide.circling_radius = 1.0;
  const auto narrow_slacks =
    world_model->getSlackInterceptPointAndSlackTimeArray(ourRobots(), config);
  const auto wide_slacks = world_model->getSlackInterceptPointAndSlackTimeArray(ourRobots(), wide);

  ASSERT_EQ(narrow_slacks.size(), wide_slacks.size());
  ASSERT_FALSE(narrow_slacks.empty());
  // ボールが機体を通り過ぎる前の点だけを比べる
  for (size_t i = 0; i < narrow_slacks.size(); ++i) {
    if (narrow_slacks[i].intercept_point.x() < 4.0) {
      EXPECT_DOUBLE_EQ(narrow_slacks[i].slack_time, wide_slacks[i].slack_time) << "i=" << i;
    }
  }
}

// 敵が 0.2 m 以内にいる点より先は評価しない。
TEST_F(SlackTimeTest, StopsAtPointOccupiedByEnemy)
{
  auto msg = makeWorldModel(2.0);
  msg.robot_info_ours.push_back(makeRobot(0, 1.5, 1.0));
  update(msg);
  const auto open_slacks =
    world_model->getSlackInterceptPointAndSlackTimeArray(ourRobots(), config);

  const Point blocked_point = world_model->ball().getPredictedPosition(1.0);
  msg.robot_info_theirs.push_back(makeRobot(0, blocked_point.x(), blocked_point.y()));
  update(msg);
  const auto blocked_slacks =
    world_model->getSlackInterceptPointAndSlackTimeArray(ourRobots(), config);

  ASSERT_LT(blocked_slacks.size(), open_slacks.size());
  for (const auto & slack : blocked_slacks) {
    EXPECT_GT((slack.intercept_point - blocked_point).norm(), 0.2);
    EXPECT_LT(slack.intercept_point.x(), blocked_point.x());
  }
}
}  // namespace
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
