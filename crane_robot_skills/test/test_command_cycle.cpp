// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// スキルの指令が、周期をまたいで残らないこと・親子の間では引き継がれることを確かめる。

#include <gtest/gtest.h>

#include <cmath>
#include <crane_robot_skills/kick_old.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
namespace
{
// 子: 自分の速度上限だけを足す
class Child : public skills::SkillBase
{
public:
  explicit Child(std::shared_ptr<PositionCommandWrapper> & command) : SkillBase("child", command) {}
  skills::Status update() override
  {
    command->setMaxVelocity("child", 3.0);
    return skills::Status::RUNNING;
  }
};

// 親: active の周期だけ、上限・回避の無効化・キックを設定してから子を呼ぶ
class Parent : public skills::SkillBase
{
public:
  Parent(uint8_t id, const WorldModelWrapper::SharedPtr & wm)
  : SkillBase("parent", id, wm), child(command)
  {
  }
  skills::Status update() override
  {
    if (active) {
      command->setMaxVelocity("parent", 1.5);
      command->disableCollisionAvoidance().disableBallAvoidance();
      command->setKickStraightTargetSpeed(6.0);
    }
    return child.run();
  }
  bool active = true;
  Child child;
};
}  // namespace

class CommandCycleTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_command_cycle");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.ball_info.detected = true;
    crane_msgs::msg::RobotInfo robot;
    robot.id = 0;
    robot.available_vision = true;
    msg.robot_info_ours.push_back(robot);
    wm->update(msg);
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
};

TEST_F(CommandCycleTest, ChildKeepsWhatParentSetInTheSameCycle)
{
  Parent parent(0, wm);
  parent.run();
  const auto config = parent.getRobotCommand().local_planner_config;
  ASSERT_EQ(config.max_velocity_factors.size(), 2u);
  EXPECT_EQ(config.max_velocity_factors[0].name, "parent");
  EXPECT_EQ(config.max_velocity_factors[1].name, "child");
  EXPECT_TRUE(config.disable_collision_avoidance);
  EXPECT_TRUE(config.kick_power_override);
}

TEST_F(CommandCycleTest, NothingRemainsInTheNextCycle)
{
  Parent parent(0, wm);
  parent.run();
  parent.active = false;
  parent.run();
  const auto config = parent.getRobotCommand().local_planner_config;
  EXPECT_EQ(config.max_velocity_factors.size(), 1u);
  EXPECT_FALSE(config.disable_collision_avoidance);
  EXPECT_FALSE(config.disable_ball_avoidance);
  // 残ると、local_planner が目標の球速からキック力を計算して蹴ってしまう
  EXPECT_FALSE(config.kick_power_override);
}

TEST_F(CommandCycleTest, KickOldRestoresAvoidanceAndKickWhenBallGoesFar)
{
  skills::KickOld skill(0, wm);
  skill.setParameter("target", Point(5.0, 0.0));
  skill.setParameter("use_target_kick_speed", true);
  const auto runAt = [&](double x) {
    msg.robot_info_ours.front().pose.x = x;
    wm->update(msg);
    skill.run();
    return skill.getRobotCommand().local_planner_config;
  };
  const auto near = runAt(-0.2);
  EXPECT_TRUE(near.disable_collision_avoidance);
  EXPECT_TRUE(near.kick_power_override);
  const auto far = runAt(-2.0);
  EXPECT_FALSE(far.disable_collision_avoidance);
  EXPECT_FALSE(far.disable_ball_avoidance);
  EXPECT_FALSE(far.kick_power_override);
}

TEST_F(CommandCycleTest, KickOldWeakensKickWhenBallIsPushedForward)
{
  skills::KickOld skill(0, wm);
  skill.setParameter("target", Point(5.0, 0.0));
  skill.setParameter("use_target_kick_speed", true);
  skill.setParameter("target_kick_speed", 6.0);
  const auto kickSpeed = [&](double robot_vx, double ball_vx) {
    auto & robot = msg.robot_info_ours.front();
    robot.pose.x = -0.1;
    robot.pose.theta = 0.0;
    robot.velocity.x = robot_vx;
    msg.ball_info.velocity.x = ball_vx;
    wm->update(msg);
    skill.run();
    return skill.getRobotCommand().local_planner_config.target_kick_ball_speed;
  };
  EXPECT_NEAR(kickSpeed(0.0, 0.0), 5.9, 1e-3);
  EXPECT_NEAR(kickSpeed(1.2, 0.0), 4.7, 1e-3);
  EXPECT_NEAR(kickSpeed(0.5, 1.2), 4.7, 1e-3);
  EXPECT_NEAR(kickSpeed(-1.0, 0.0), 5.9, 1e-3);
}

// ゴールの脇の球の後ろへ回るとき、ゴールの中まで下がるとポストに引っかかって止まる
TEST_F(CommandCycleTest, KickOldStaysOutOfGoalWhenBallIsBesidePost)
{
  msg.field_info.x = 9;
  msg.field_info.y = 6;
  msg.goal_size.x = 0.18;
  msg.goal_size.y = 1.0;
  skills::KickOld skill(0, wm);
  skill.setParameter("target", Point(4.5, 0.0));
  const auto targetX = [&](const Point & robot, const Point & ball) {
    msg.robot_info_ours.front().pose.x = robot.x();
    msg.robot_info_ours.front().pose.y = robot.y();
    msg.ball_info.position.x = ball.x();
    msg.ball_info.position.y = ball.y();
    wm->update(msg);
    skill.run();
    return skill.getRobotCommand().position_target_mode.front().target_x;
  };
  const Point beside_post(-4.3, 0.55);
  EXPECT_NEAR(targetX(Point(-4.2, -0.6), beside_post), -4.41, 1e-5);   // 遠いとき
  EXPECT_NEAR(targetX(Point(-4.54, 0.41), beside_post), -4.41, 1e-5);  // 近いとき
  // 球がゴールの正面か、ゴールから離れていれば、ラインの外へ下がってよい
  EXPECT_LT(targetX(Point(-4.2, -0.6), Point(-4.3, 0.0)), -4.5);
  EXPECT_LT(targetX(Point(-4.2, 1.2), Point(-4.3, 2.0)), -4.5);
}

TEST_F(CommandCycleTest, KickOldAimsAgainstLateralBallVelocity)
{
  skills::KickOld skill(0, wm);
  skill.setParameter("target", Point(5.0, 0.0));
  skill.setParameter("use_target_kick_speed", true);
  skill.setParameter("target_kick_speed", 6.0);
  const auto theta = [&](double ball_vy) {
    msg.robot_info_ours.front().pose.x = -0.1;
    msg.ball_info.velocity.y = ball_vy;
    wm->update(msg);
    skill.run();
    return skill.getRobotCommand().target_theta;
  };
  EXPECT_NEAR(theta(0.0), 0.0, 1e-3);
  EXPECT_NEAR(theta(0.6), -std::asin(0.6 / 5.9), 1e-3);
  EXPECT_NEAR(theta(-0.6), std::asin(0.6 / 5.9), 1e-3);
  EXPECT_NEAR(theta(3.0), -15. * M_PI / 180., 1e-3);  // ずらす量には上限がある
  // 前進の分だけキックを弱めたら（5.9 - 1.9 = 4.0 m/s）、ずらす量もその速さで決める
  msg.robot_info_ours.front().velocity.x = 1.9;
  EXPECT_NEAR(theta(0.8), -std::asin(0.2), 1e-3);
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
