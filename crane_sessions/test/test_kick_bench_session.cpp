// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <chrono>
#include <crane_sessions/kick_bench_session.hpp>
#include <crane_utils/package.hpp>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>

namespace crane
{
class KickBenchSessionTest : public ::testing::Test
{
protected:
  // 開始位置から始まり、キックできる向きと位置にいる条件（キック指令が出る場面）
  void start(const std::string & skill, const std::string & params = "{}")
  {
    const auto path = std::filesystem::temp_directory_path() / "test_kick_bench.yaml";
    std::ofstream(path) << "robot_id: 8\n"
                           "trial_sets:\n"
                           "  a:\n"
                           "    - {label: t, ball: [0.3, 0.2], kick_deg: 0, robot: [0.1, 0.2], "
                           "duration_sec: 0.3}\n"
                           "scenarios:\n"
                           "  s: {skill: "
                        << skill << ", params: " << params
                        << ", trials: a, repeat: 1, max_velocity: 1.5, max_acceleration: 3.0}\n";
    setenv("CRANE_KICK_BENCH_CONFIG", path.c_str(), 1);
    node = std::make_shared<rclcpp::Node>("test_kick_bench");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    session = std::make_shared<KickBenchSession>(wm, *node);
    place(0.1, 0.2, 0.0);
    auto pub = node->create_publisher<std_msgs::msg::String>("/kick_bench/scenario", 1);
    for (int i = 0; i < 100 && session->phase() == KickBenchSession::Phase::IDLE; ++i) {
      pub->publish(std_msgs::msg::String().set__data("s"));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      rclcpp::spin_some(node);
    }
    ASSERT_EQ(session->phase(), KickBenchSession::Phase::MOVE);
  }

  void place(double x, double y, double theta)
  {
    crane_msgs::msg::WorldModel msg;
    msg.field_info.x = 2.29;
    msg.field_info.y = 1.63;
    msg.ball_info.detected = true;
    msg.ball_info.position.x = 0.3;
    msg.ball_info.position.y = 0.2;
    crane_msgs::msg::RobotInfo robot;
    robot.id = 8;
    robot.available_vision = true;
    robot.available_feedback = true;
    robot.pose.x = x;
    robot.pose.y = y;
    robot.pose.theta = theta;
    msg.robot_info_ours.push_back(robot);
    wm->update(msg);
  }

  // phase に入るまで進める。その間の全指令で、キッカーとドリブラーの停止も確かめる
  auto runUntil(KickBenchSession::Phase phase) -> bool
  {
    for (int i = 0; i < 400; ++i) {
      const auto commands = session->calculatePositionCommand({{true, 8}}).second;
      EXPECT_EQ(commands.size(), 1u);
      last = commands.at(0);
      EXPECT_EQ(last.kick_power, 0.0f);
      EXPECT_EQ(last.dribble_power, 0.0f);
      EXPECT_FALSE(last.chip_enable);
      EXPECT_FALSE(last.local_planner_config.kick_power_override);
      if (session->phase() == phase) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  std::shared_ptr<KickBenchSession> session;
  crane_msgs::msg::RobotCommand last;
};

TEST_F(KickBenchSessionTest, NeverKicksEvenWhenSkillWantsTo)
{
  for (const std::string skill : {"kick", "kick_old", "line_kick"}) {
    for (const std::string params :
         {"{with_dribble: true}", "{use_target_kick_speed: true}",
          "{chip_kick: true, use_target_chip_distance: true}"}) {
      start(skill, params);
      EXPECT_TRUE(runUntil(KickBenchSession::Phase::RUN));
      EXPECT_TRUE(runUntil(KickBenchSession::Phase::FINISHED));
    }
  }
}

TEST_F(KickBenchSessionTest, StopsWhenRobotLeavesBounds)
{
  start("kick_old");
  ASSERT_TRUE(runUntil(KickBenchSession::Phase::RUN));
  place(0.1, 0.75, 0.0);
  session->calculatePositionCommand({{true, 8}});
  EXPECT_EQ(session->phase(), KickBenchSession::Phase::FINISHED);
  EXPECT_TRUE(runUntil(KickBenchSession::Phase::FINISHED));
  EXPECT_FLOAT_EQ(last.position_target_mode.at(0).target_y, 0.75f);  // その場で停止
}

// 通信の途切れで割り当てが外れると、セッションは作り直される
TEST_F(KickBenchSessionTest, ResumesAfterSessionIsRecreated)
{
  start("kick_old");
  ASSERT_TRUE(runUntil(KickBenchSession::Phase::RUN));
  session = std::make_shared<KickBenchSession>(wm, *node);
  EXPECT_EQ(session->phase(), KickBenchSession::Phase::MOVE);
  EXPECT_TRUE(runUntil(KickBenchSession::Phase::FINISHED));
  session = std::make_shared<KickBenchSession>(wm, *node);
  EXPECT_EQ(session->phase(), KickBenchSession::Phase::IDLE);
}

TEST_F(KickBenchSessionTest, UnknownParameterStopsBeforeRunning)
{
  start("kick", "{no_such_parameter: 1.0}");
  EXPECT_TRUE(runUntil(KickBenchSession::Phase::FINISHED));
}

TEST(KickBenchConfig, SharedConfigIsValid)
{
  const auto config =
    loadKickBenchConfig(resolve_package_path("crane_sessions", "kick_bench.yaml").string());
  EXPECT_FALSE(config.scenarios.empty());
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
