// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <chrono>
#include <crane_robot_skills/attacker.hpp>
#include <crane_robot_skills/goal_kick.hpp>
#include <crane_robot_skills/kick_old.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>

namespace crane
{
// ボールの真後ろで、機体の向きだけが左右にずれているとき、押し込む量は左右で同じになる。
// 向きが合っていないうちは、合っているときより控えめに進む。
TEST(KickOldTest, AdvanceIsSymmetricForHeadingError)
{
  auto node = std::make_shared<rclcpp::Node>("test_kick_old");
  auto wm = std::make_shared<WorldModelWrapper>(*node, false);
  crane_msgs::msg::WorldModel msg;
  msg.field_info.x = 12;
  msg.field_info.y = 9;
  msg.ball_info.detected = true;
  crane_msgs::msg::RobotInfo robot;
  robot.id = 0;
  robot.available_vision = true;
  robot.pose.x = -0.2;
  msg.robot_info_ours.push_back(robot);
  wm->update(msg);
  skills::KickOld skill(0, wm);
  skill.setParameter("target", Point(5.0, 0.0));

  const auto targetX = [&](double theta) {
    msg.robot_info_ours.front().pose.theta = theta;
    wm->update(msg);
    skill.run();
    return skill.getRobotCommand().position_target_mode.front().target_x;
  };
  const auto aligned = targetX(0.0);
  EXPECT_NEAR(targetX(0.5), targetX(-0.5), 1e-6);
  EXPECT_LT(targetX(0.5), aligned - 0.1);
  EXPECT_LT(targetX(-0.5), aligned - 0.1);
}

class KickOldDirectionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_kick_old_direction");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.ball_info.detected = true;
    crane_msgs::msg::RobotInfo robot;
    robot.id = 0;
    robot.available_vision = true;
    robot.pose.x = -0.11;
    msg.robot_info_ours.push_back(robot);
    wm->update(msg);
    skill = std::make_unique<skills::KickOld>(0, wm);
    skill->setParameter("target", Point(5.0, 0.0));
    skill->setParameter("use_target_kick_speed", true);
    skill->setParameter("target_kick_speed", 6.0);
    skill->setParameter("max_direction_error_deg", 4.0);
  }

  auto kicks(double theta_deg, double ball_vy = 0.0) -> bool
  {
    msg.robot_info_ours.front().pose.theta = theta_deg * M_PI / 180.;
    msg.ball_info.velocity.y = ball_vy;
    wm->update(msg);
    skill->run();
    return skill->getRobotCommand().local_planner_config.kick_power_override;
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::unique_ptr<skills::KickOld> skill;
};

TEST_F(KickOldDirectionTest, HoldsKickUntilBallWouldFlyToTarget)
{
  EXPECT_FALSE(kicks(8.0));
  EXPECT_FALSE(kicks(-8.0));
  EXPECT_TRUE(kicks(2.0));
  // 向きは合っていても、横へ動く球は流れて外れる（atan(0.8 / 6.0) = 7.6°）
  EXPECT_FALSE(kicks(0.0, 0.8));
  EXPECT_FALSE(kicks(0.0, -0.8));
  // 流れる分だけ逆を向いていれば当たる
  EXPECT_TRUE(kicks(-7.7, 0.8));
  EXPECT_TRUE(kicks(7.7, -0.8));
}

// 前へ転がる球を追って蹴るとき、横速度を打ち消す向きになっていれば待たない
TEST_F(KickOldDirectionTest, KicksRollingBallWhenAimIsCompensated)
{
  msg.ball_info.velocity.x = 2.0;
  EXPECT_TRUE(kicks(-9.0, 0.66));
  EXPECT_FALSE(kicks(0.0, 0.66));
}

// SimpleKickOff は待つ間に押した球も蹴ったとみなすので、有効にするのは Attacker のシュートだけ
TEST_F(KickOldDirectionTest, IsEnabledOnlyForAttackerShots)
{
  constexpr auto NAME = "max_direction_error_deg";
  skills::GoalKick goal_kick(0, wm);
  EXPECT_EQ(goal_kick.kick_skill.getParameter<double>(NAME), 0.0);
  skills::Attacker attacker(0, wm);
  EXPECT_EQ(attacker.goal_kick_skill.kick_skill.getParameter<double>(NAME), 4.0);
  EXPECT_EQ(attacker.kick_skill.getParameter<double>(NAME), 0.0);
}

TEST_F(KickOldDirectionTest, KicksRegardlessOfDirectionByDefault)
{
  skill->setParameter("max_direction_error_deg", 0.0);
  EXPECT_TRUE(kicks(15.0));
}

TEST_F(KickOldDirectionTest, KicksWhenEnemyIsAtBall)
{
  EXPECT_FALSE(kicks(8.0));
  crane_msgs::msg::RobotInfo enemy;
  enemy.id = 1;
  enemy.available_vision = true;
  enemy.pose.x = 0.12;
  msg.robot_info_theirs.push_back(enemy);
  EXPECT_TRUE(kicks(8.0));
}

TEST_F(KickOldDirectionTest, KicksAfterHoldingTooLong)
{
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(350)) {
    kicks(8.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(kicks(8.0));
  EXPECT_TRUE(kicks(8.0));  // 球が離れるまでは、待ち直さない
  msg.robot_info_ours.front().pose.x = -0.3;
  EXPECT_FALSE(kicks(8.0));
  msg.robot_info_ours.front().pose.x = -0.11;
  EXPECT_FALSE(kicks(8.0));
}

// 待っている途中でほかの動きに移り、球に触れたまま戻ってきたら、待ち時間を数え直す
TEST_F(KickOldDirectionTest, RestartsHoldAfterSkillWasNotRunning)
{
  const auto runFor = [&](int milliseconds) {
    for (int elapsed = 0; elapsed < milliseconds; elapsed += 20) {
      EXPECT_FALSE(kicks(8.0));
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  };
  runFor(200);
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  runFor(200);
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
