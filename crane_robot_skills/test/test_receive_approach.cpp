// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_skills/receive.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
class ReceiveApproachTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_receive_approach");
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

  auto run(double ball_x, double ball_vx) -> crane_msgs::msg::RobotCommand
  {
    msg.ball_info.position.x = ball_x;
    msg.ball_info.velocity.x = ball_vx;
    msg.ball_info.state =
      ball_vx == 0.0 ? crane_msgs::msg::BallInfo::STOPPED : crane_msgs::msg::BallInfo::ROLLING;
    wm->update(msg);
    skill = std::make_shared<skills::Receive>(0, wm);
    skill->setParameter("policy", std::string("approach"));
    skill->run();
    return skill->getRobotCommand();
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::shared_ptr<skills::Receive> skill;
};

TEST_F(ReceiveApproachTest, MovingBallIsMetWithoutKicking)
{
  const auto command = run(-3.0, 2.0);
  const auto & target = command.position_target_mode.front();
  EXPECT_GT(target.target_x, -3.0);
  EXPECT_NEAR(target.target_y, 0.0, 1e-3);
  EXPECT_NEAR(std::abs(command.target_theta), M_PI, 1e-3);
  EXPECT_TRUE(command.local_planner_config.disable_ball_avoidance);
  EXPECT_FLOAT_EQ(command.kick_power, 0.0f);
}

// 既存の slack 系の policy と違い、止まったボールでも目標を返す
TEST_F(ReceiveApproachTest, StoppedBallHasTarget)
{
  const auto command = run(-3.0, 0.0);
  EXPECT_NEAR(command.position_target_mode.front().target_x, -3.0 + 0.1115, 1e-3);
}

// 触れてよい点がなければ、その場で止まる
TEST_F(ReceiveApproachTest, StaysWhenNoPointIsAllowed)
{
  const auto command = run(-20.0, 0.0);
  EXPECT_NEAR(command.position_target_mode.front().target_x, 0.0, 1e-6);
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
