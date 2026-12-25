// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_msg_wrappers/robot_command_wrapper.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <memory>

namespace crane
{
class RobotCommandLookaheadTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_robot_command_lookahead");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    crane_msgs::msg::WorldModel msg;
    crane_msgs::msg::RobotInfo robot;
    robot.id = 0;
    robot.available_vision = true;
    msg.robot_info_ours.push_back(robot);
    wm->update(msg);
    command = std::make_shared<RobotCommandWrapper>("test", 0, wm);

    command->setTargetPosition(Point(1.0, 0.0));
    auto & target = command->getEditableMsg().position_target_mode.front();
    target.path_vertex_x = {2.0f};
    target.path_vertex_y = {0.0f};
    target.path_vertex_tolerance = {0.1f};
  }

  void expectNoLookahead()
  {
    const auto & target = command->getMsg().position_target_mode.front();
    EXPECT_FALSE(target.path_valid);
    EXPECT_TRUE(target.path_vertex_x.empty());
    EXPECT_TRUE(target.path_vertex_y.empty());
    EXPECT_TRUE(target.path_vertex_tolerance.empty());
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  std::shared_ptr<RobotCommandWrapper> command;
};

TEST_F(RobotCommandLookaheadTest, NewTargetDiscardsOldLookahead)
{
  command->setTargetPosition(Point(0.0, 1.0));
  expectNoLookahead();
}

TEST_F(RobotCommandLookaheadTest, StopHereDiscardsOldLookahead)
{
  command->stopHere();
  expectNoLookahead();
}

TEST_F(RobotCommandLookaheadTest, BeginCycleKeepsOnlyTargetPose)
{
  command->setTargetPosition(Point(1.0, 2.0), 0.05).setTargetTheta(0.5);
  command->disableAnyAreaAvoidance().disableCollisionAvoidance();
  command->setMaxVelocity("test", 1.0).setMaxAcceleration("test", 1.0);
  command->setTerminalVelocity(1.0).setSpeedLimitAtTarget(1.0).setOmegaLimit(0.0);
  command->setKickStraightTargetSpeed(6.0).withDribble(0.5).stopEmergency();
  command->addPlanningFactor("test", "1");

  command->beginCycle();

  const auto & msg = command->getMsg();
  const auto & target = msg.position_target_mode.front();
  EXPECT_FLOAT_EQ(target.target_x, 1.0f);
  EXPECT_FLOAT_EQ(target.target_y, 2.0f);
  EXPECT_FLOAT_EQ(target.position_tolerance, 0.05f);
  EXPECT_FLOAT_EQ(msg.target_theta, 0.5f);
  EXPECT_EQ(msg.robot_id, 0);
  EXPECT_EQ(msg.control_mode, crane_msgs::msg::RobotCommand::POSITION_TARGET_MODE);

  // 残りは新しい指令と同じになる
  RobotCommandWrapper fresh("test", 0, wm);
  fresh.setTargetPosition(Point(1.0, 2.0), 0.05).setTargetTheta(0.5);
  EXPECT_EQ(msg, fresh.getMsg());
}
}  // namespace crane

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
