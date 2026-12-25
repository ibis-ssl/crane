// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 受け手が、止めたボールから離れないことと、受け取りの設定を次の動作へ残さないことを確かめる。

#include <gtest/gtest.h>

#include <crane_sessions/pass_receiver_session.hpp>
#include <memory>
#include <vector>

namespace crane
{
class PassReceiverSessionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_pass_receiver_session");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    session = std::make_shared<PassReceiverSession>(wm, *node);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.ball_info.detected = true;
    crane_msgs::msg::RobotInfo robot;
    robot.id = 1;
    robot.available_vision = true;
    msg.robot_info_ours.push_back(robot);
  }

  crane_msgs::msg::RobotCommand calculate(double ball_x, double ball_vx)
  {
    msg.ball_info.position.x = ball_x;
    msg.ball_info.velocity.x = ball_vx;
    msg.ball_info.state =
      ball_vx == 0.0 ? crane_msgs::msg::BallInfo::STOPPED : crane_msgs::msg::BallInfo::ROLLING;
    wm->update(msg);
    return session->calculatePositionCommand({{true, 1}}).second.front();
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::shared_ptr<PassReceiverSession> session;
};

TEST_F(PassReceiverSessionTest, HoldsTrappedBall)
{
  calculate(1.0, -2.0);  // 向かってくるボールを受ける
  const auto trapped = calculate(0.11, 0.0);
  EXPECT_TRUE(trapped.local_planner_config.disable_ball_avoidance);
  EXPECT_GT(trapped.dribble_power, 0.0f);
}

TEST_F(PassReceiverSessionTest, ReceivingSettingsDoNotRemainWhenWaiting)
{
  // 受け取り中は、ボールまでの距離に応じた速度の上限が付く
  EXPECT_FALSE(calculate(1.0, -2.0).local_planner_config.max_velocity_factors.empty());
  const auto waiting = calculate(3.0, 0.0);
  EXPECT_TRUE(waiting.local_planner_config.max_velocity_factors.empty());
  EXPECT_FLOAT_EQ(waiting.dribble_power, 0.0f);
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
