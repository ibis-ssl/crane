// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_skills/sub_attacker.hpp>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
class SubAttackerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_sub_attacker");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.goal_size.y = 1.8;
    msg.ball_info.detected = true;
    crane_msgs::msg::RobotInfo robot;
    robot.id = 0;
    robot.available_vision = true;
    msg.robot_info_ours.push_back(robot);
    wm->update(msg);
  }

  /// 機体は原点。ボールを ball から velocity で転がす
  auto run(const Point & ball, const Vector2 & velocity) -> crane_msgs::msg::RobotCommand
  {
    msg.ball_info.position.x = ball.x();
    msg.ball_info.position.y = ball.y();
    msg.ball_info.velocity.x = velocity.x();
    msg.ball_info.velocity.y = velocity.y();
    msg.ball_info.state = velocity.norm() < 1e-6 ? crane_msgs::msg::BallInfo::STOPPED
                                                 : crane_msgs::msg::BallInfo::ROLLING;
    wm->update(msg);
    if (!skill) {
      skill = std::make_shared<skills::SubAttacker>(0, wm);
    }
    skill->run();
    return skill->getRobotCommand();
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::shared_ptr<skills::SubAttacker> skill;
};

// 向かってくるボールは、進路の最も近い点の近くで受け、決めた速さで蹴り返す
TEST_F(SubAttackerTest, RedirectsIncomingBallNearby)
{
  const double side = wm->getAttackGoalCenter().x() > 0.0 ? 1.0 : -1.0;
  const auto command = run(Point(3.0 * side, 0.4), Vector2(-3.0 * side, 0.0));
  const auto & target = command.position_target_mode.front();
  EXPECT_LT((Point(target.target_x, target.target_y) - Point(0.0, 0.4)).norm(), 0.5 + 0.13);
  EXPECT_TRUE(command.local_planner_config.kick_power_override);
  EXPECT_FLOAT_EQ(command.local_planner_config.target_kick_ball_speed, 5.5f);
  EXPECT_TRUE(command.local_planner_config.disable_ball_avoidance);
}

// 遅いボールでも、早く触れようとして遠くまで出ていかない
TEST_F(SubAttackerTest, DoesNotChaseBallAlongTrajectory)
{
  const double side = wm->getAttackGoalCenter().x() > 0.0 ? 1.0 : -1.0;
  for (double x = 3.0; x > 1.0; x -= 0.02) {
    const auto command = run(Point(x * side, 0.0), Vector2(-2.0 * side, 0.0));
    const auto & target = command.position_target_mode.front();
    ASSERT_TRUE(command.local_planner_config.disable_ball_avoidance) << x;
    ASSERT_LT(std::abs(target.target_x), 0.5 + 0.13) << x;
    // 機体が前へ出ても、範囲の基準は動かない
    msg.robot_info_ours.front().pose.x = target.target_x;
  }
}

// 自分へ向かわないボールでは、蹴り返しに入らない
TEST_F(SubAttackerTest, WaitsWhenBallIsStopped)
{
  const auto command = run(Point(3.0, 0.4), Vector2::Zero());
  EXPECT_FALSE(command.local_planner_config.disable_ball_avoidance);
  EXPECT_FLOAT_EQ(command.local_planner_config.target_kick_ball_speed, 5.5f);
}

// ボールが来ない間は、渡された待ち位置へ動く。なければその場で待つ
TEST_F(SubAttackerTest, MovesToGivenWaitPosition)
{
  run(Point(3.0, 0.4), Vector2::Zero());
  skill->setWaitPosition(Point(2.0, 1.5));
  const auto command = run(Point(3.0, 0.4), Vector2::Zero());
  EXPECT_FLOAT_EQ(command.position_target_mode.front().target_x, 2.0f);
  EXPECT_FLOAT_EQ(command.position_target_mode.front().target_y, 1.5f);

  skill->setWaitPosition(std::nullopt);
  const auto stay = run(Point(3.0, 0.4), Vector2::Zero());
  EXPECT_FLOAT_EQ(stay.position_target_mode.front().target_x, 0.0f);
  EXPECT_FLOAT_EQ(stay.position_target_mode.front().target_y, 0.0f);
}

// 受け手へ向かうパスを、横から蹴り返さない
TEST_F(SubAttackerTest, DoesNotRedirectCommittedPass)
{
  const double side = wm->getAttackGoalCenter().x() > 0.0 ? 1.0 : -1.0;
  const Point ball(3.0 * side, 0.4);
  wm->pass_line = Segment{ball, Point(-1.0 * side, 0.4)};
  const auto command = run(ball, Vector2(-3.0 * side, 0.0));
  EXPECT_FALSE(command.local_planner_config.disable_ball_avoidance);
}
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
