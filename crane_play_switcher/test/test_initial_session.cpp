// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <chrono>
#include <crane_play_switcher/play_switcher.hpp>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>

namespace crane
{
using crane_msgs::msg::PlaySituation;
using robocup_ssl_msgs::msg::Referee;
using robocup_ssl_msgs::msg::RefereeCommand;
using std::chrono_literals::operator""ms;

class InitialRobotTest : public ::testing::Test
{
protected:
  void start(const std::string & initial_session)
  {
    rclcpp::NodeOptions options;
    // 稼働中の crane と混ざらないよう、使うトピックをすべてテスト専用の名前へ付け替える
    options.arguments(
      {"--ros-args", "-r", "/referee:=/test_initial_session/referee", "-r",
       "/play_situation:=/test_initial_session/play_situation", "-r",
       "/session_injection:=/test_initial_session/session_injection", "-r",
       "/world_model:=/test_initial_session/world_model"});
    options.parameter_overrides({{"initial_session", initial_session}});
    switcher = std::make_shared<PlaySwitcher>(options);
    io = std::make_shared<rclcpp::Node>("test_initial_session_io");
    referee_pub = io->create_publisher<Referee>("/test_initial_session/referee", 10);
    injection_pub =
      io->create_publisher<std_msgs::msg::String>("/test_initial_session/session_injection", 1);
    situation_sub = io->create_subscription<PlaySituation>(
      "/test_initial_session/play_situation", 10,
      [this](const PlaySituation & msg) { situation = msg.command.value; });
    executor.add_node(switcher);
    executor.add_node(io);
    spin(300ms);
  }

  void spin(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some();
      rclcpp::sleep_for(5ms);
    }
  }

  void referee(uint32_t command, uint32_t counter)
  {
    Referee msg;
    msg.command.value = command;
    msg.command_counter = counter;
    referee_pub->publish(msg);
    spin(100ms);
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<PlaySwitcher> switcher;
  rclcpp::Node::SharedPtr io;
  rclcpp::Publisher<Referee>::SharedPtr referee_pub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr injection_pub;
  rclcpp::Subscription<PlaySituation>::SharedPtr situation_sub;
  std::optional<uint32_t> situation;
};

TEST_F(InitialRobotTest, DefaultPublishesNothingWithoutReferee)
{
  start("HALT");
  spin(1800ms);
  EXPECT_FALSE(situation.has_value());
}

TEST_F(InitialRobotTest, StaysWithoutReferee)
{
  start("ROBOT_TEST");
  // 受信途絶の判定（1 秒）を超えても STOP にならない
  spin(1800ms);
  EXPECT_EQ(situation, PlaySituation::INJECTION);
}

TEST_F(InitialRobotTest, StandingHaltDoesNotReleaseButNewHaltDoes)
{
  start("ROBOT_TEST");
  referee(RefereeCommand::HALT, 7);
  referee(RefereeCommand::HALT, 7);
  spin(600ms);
  EXPECT_EQ(situation, PlaySituation::INJECTION);

  referee(RefereeCommand::STOP, 8);
  referee(RefereeCommand::FORCE_START, 9);
  spin(600ms);
  EXPECT_EQ(situation, PlaySituation::INJECTION);

  referee(RefereeCommand::HALT, 10);
  EXPECT_EQ(situation, PlaySituation::HALT);
  referee(RefereeCommand::STOP, 11);
  EXPECT_EQ(situation, PlaySituation::STOP);
}

TEST_F(InitialRobotTest, ReissuedHaltReleases)
{
  start("ROBOT_TEST");
  referee(RefereeCommand::HALT, 7);
  referee(RefereeCommand::HALT, 8);
  EXPECT_EQ(situation, PlaySituation::HALT);
}

TEST_F(InitialRobotTest, OtherInjectionReleases)
{
  start("ROBOT_TEST");
  std_msgs::msg::String msg;
  msg.data = "TEST";
  injection_pub->publish(msg);
  spin(100ms);
  referee(RefereeCommand::HALT, 7);
  referee(RefereeCommand::STOP, 8);
  EXPECT_EQ(situation, PlaySituation::STOP);
}
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
