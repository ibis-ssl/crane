// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <chrono>
#include <crane_msgs/msg/robot_command.hpp>
#include <crane_msgs/msg/robot_commands.hpp>
#include <crane_sessions/robot_test_session.hpp>
#include <memory>
#include <thread>
#include <vector>

namespace crane
{
class RobotTestSessionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_robot_test_session");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    session = std::make_shared<RobotTestSession>(wm, *node);
    pub = node->create_publisher<crane_msgs::msg::RobotCommands>("/robot_commands", 10);
  }

  void spin()
  {
    for (int i = 0; i < 20; ++i) {
      rclcpp::spin_some(node);
    }
  }

  // 外部（実機同定の速度指令など）が /robot_commands へ送る指令。CommandSource は付かない
  void publishExternalCommand(uint8_t robot_id)
  {
    crane_msgs::msg::RobotCommands msg;
    crane_msgs::msg::RobotCommand command;
    command.robot_id = robot_id;
    command.control_mode = crane_msgs::msg::RobotCommand::POLAR_VELOCITY_TARGET_MODE;
    msg.robot_commands.push_back(command);
    pub->publish(msg);
    spin();
  }

  auto calculate(uint8_t robot_id) { return session->calculatePositionCommand({{true, robot_id}}); }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  std::shared_ptr<RobotTestSession> session;
  rclcpp::Publisher<crane_msgs::msg::RobotCommands>::SharedPtr pub;
};

// 目標を受け取る前は、その場で停止する（従来どおり）
TEST_F(RobotTestSessionTest, HoldsPositionWithoutTarget)
{
  const auto [status, commands] = calculate(8);
  EXPECT_EQ(status, SessionBase::Status::RUNNING);
  ASSERT_EQ(commands.size(), 1u);
  EXPECT_EQ(commands[0].robot_id, 8);
}

// 外部から同じ機体へ指令が入っている間は、停止指令を出さず指令を譲る
TEST_F(RobotTestSessionTest, YieldsWhileExternalCommandIsPresent)
{
  publishExternalCommand(8);
  const auto [status, commands] = calculate(8);
  EXPECT_EQ(status, SessionBase::Status::RUNNING);
  EXPECT_TRUE(commands.empty());
}

// 別の機体への外部指令では譲らない
TEST_F(RobotTestSessionTest, DoesNotYieldForOtherRobot)
{
  publishExternalCommand(3);
  const auto [status, commands] = calculate(8);
  EXPECT_EQ(commands.size(), 1u);
}

// 外部指令が止まれば、停止指令に戻る
TEST_F(RobotTestSessionTest, ResumesAfterExternalCommandStops)
{
  publishExternalCommand(8);
  ASSERT_TRUE(calculate(8).second.empty());
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  EXPECT_EQ(calculate(8).second.size(), 1u);
}
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
