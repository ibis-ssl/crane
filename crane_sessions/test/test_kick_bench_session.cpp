// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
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
    ASSERT_EQ(session->phase(), start_expected);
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
  KickBenchSession::Phase start_expected = KickBenchSession::Phase::MOVE;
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

// 実ボールでは、向きの延長が決めた線分を通るときだけ、上限以下の速さで蹴る
class KickBenchRealBallTest : public KickBenchSessionTest
{
protected:
  void startReal(double kick_deg)
  {
    const auto path = std::filesystem::temp_directory_path() / "test_kick_bench_real.yaml";
    std::ofstream(path)
      << "robot_id: 8\n"
         "bounds: {min: [-0.22, -0.72], max: [1.02, 0.72]}\n"
         "placement_bounds: {min: [-0.3, -0.95], max: [1.34, 0.95]}\n"
         "kick_exit: {x: 1.145, half_y: 0.6}\n"
         "trial_sets:\n"
         "  a:\n"
         "    - {label: t, ball: [0.3, 0.2], kick_deg: "
      << kick_deg << ", robot: [" << 0.3 - 0.25 * std::cos(kick_deg * M_PI / 180.0) << ", "
      << 0.2 - 0.25 * std::sin(kick_deg * M_PI / 180.0)
      << "], duration_sec: 0.5}\n"
         "scenarios:\n"
         "  s: {skill: kick_old, params: {use_target_kick_speed: true, target_kick_speed: 6.0}, "
         "trials: a, repeat: 1, max_velocity: 1.0, max_acceleration: 3.0, real_ball: true, "
         "max_target_kick_speed: 2.0}\n";
    setenv("CRANE_KICK_BENCH_CONFIG", path.c_str(), 1);
    node = std::make_shared<rclcpp::Node>("test_kick_bench_real");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    session = std::make_shared<KickBenchSession>(wm, *node);
    const double theta = kick_deg * M_PI / 180.0;
    place(0.3 - 0.25 * std::cos(theta), 0.2 - 0.25 * std::sin(theta), theta);
    select();
  }

  void select()
  {
    auto pub = node->create_publisher<std_msgs::msg::String>("/kick_bench/scenario", 1);
    for (int i = 0; i < 100 && session->phase() == KickBenchSession::Phase::IDLE; ++i) {
      pub->publish(std_msgs::msg::String().set__data("s"));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      rclcpp::spin_some(node);
    }
  }

  // FINISHED まで進め、出たキックの速さの最大値を返す
  auto maxKickSpeed() -> float
  {
    float speed = 0.0f;
    for (int i = 0; i < 400 && session->phase() != KickBenchSession::Phase::FINISHED; ++i) {
      last = session->calculatePositionCommand({{true, 8}}).second.at(0);
      EXPECT_EQ(last.kick_power, 0.0f);
      EXPECT_FALSE(last.chip_enable);
      if (last.local_planner_config.kick_power_override) {
        EXPECT_EQ(session->phase(), KickBenchSession::Phase::RUN);
        speed = std::max(speed, last.local_planner_config.target_kick_ball_speed);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_EQ(session->phase(), KickBenchSession::Phase::FINISHED);
    return speed;
  }
};

TEST_F(KickBenchRealBallTest, KicksOnlyTowardExitAndBelowLimit)
{
  startReal(0.0);
  EXPECT_FLOAT_EQ(maxKickSpeed(), 2.0f);
  startReal(180.0);
  EXPECT_FLOAT_EQ(maxKickSpeed(), 0.0f);
  startReal(60.0);
  EXPECT_FLOAT_EQ(maxKickSpeed(), 0.0f);
}

// 蹴りに行く途中で球が見えなくなったら、古い座標のまま動いたり蹴ったりしない
TEST_F(KickBenchRealBallTest, StopsRunWhenBallDisappears)
{
  startReal(0.0);
  for (int i = 0; i < 400 && session->phase() != KickBenchSession::Phase::RUN; ++i) {
    session->calculatePositionCommand({{true, 8}});
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(session->phase(), KickBenchSession::Phase::RUN);
  auto msg = wm->getMsg();
  msg.ball_info.detected = false;
  wm->update(msg);
  for (int i = 0; i < 40 && session->phase() == KickBenchSession::Phase::RUN; ++i) {
    session->calculatePositionCommand({{true, 8}});
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_NE(session->phase(), KickBenchSession::Phase::RUN);
  last = session->calculatePositionCommand({{true, 8}}).second.at(0);
  EXPECT_FALSE(last.local_planner_config.kick_power_override);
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
// 球を見失って止まったら、人が球を置き直しても、launch をやり直すまで動かない。
// 止まった状態はプロセスに残るので、このテストはファイルの最後に置く
TEST_F(KickBenchRealBallTest, StaysStoppedAfterBallIsLost)
{
  startReal(0.0);
  ASSERT_EQ(session->phase(), KickBenchSession::Phase::PLACE);
  auto msg = wm->getMsg();
  msg.ball_info.position.x = 2.0;  // 範囲の外
  wm->update(msg);
  // 跳ね返って戻るかもしれないので、しばらくはその場で待つ
  const auto waiting = session->calculatePositionCommand({{true, 8}}).second.at(0);
  EXPECT_EQ(session->phase(), KickBenchSession::Phase::PLACE);
  EXPECT_FLOAT_EQ(waiting.position_target_mode.at(0).target_x, 0.05f);
  EXPECT_EQ(waiting.dribble_power, 0.0f);
  for (int i = 0; i < 800 && session->phase() == KickBenchSession::Phase::PLACE; ++i) {
    session->calculatePositionCommand({{true, 8}});
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(session->phase(), KickBenchSession::Phase::FINISHED);
  startReal(0.0);
  EXPECT_EQ(session->phase(), KickBenchSession::Phase::FINISHED);
  EXPECT_FLOAT_EQ(maxKickSpeed(), 0.0f);

  // 止めている間に、planner の回避で動かないこと
  const auto stopped = session->calculatePositionCommand({{true, 8}}).second.at(0);
  const auto & config = stopped.local_planner_config;
  EXPECT_TRUE(config.disable_ball_avoidance);
  EXPECT_TRUE(config.disable_goal_area_avoidance);
  EXPECT_TRUE(config.disable_placement_avoidance);
  EXPECT_TRUE(config.disable_collision_avoidance);
  EXPECT_TRUE(config.disable_field_boundary);

  start_expected = KickBenchSession::Phase::FINISHED;
  start("kick_old");  // 仮想ボールのシナリオでも動かない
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
