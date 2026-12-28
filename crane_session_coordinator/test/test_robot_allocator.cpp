// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <crane_session_coordinator/robot_allocator.hpp>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <thread>

namespace crane
{
// waiter の適性は robot->id そのもの（小さいほど良い）なので、
// 候補 ID の組み合わせだけで適性差を決められる。
class RobotAllocatorHysteresis : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_robot_allocator");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    crane_msgs::msg::WorldModel msg;
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.goal_size.y = 1.8;
    msg.our_max_allowed_bots = 6;
    for (uint8_t id = 0; id < 6; ++id) {
      crane_msgs::msg::RobotInfo robot;
      robot.id = id;
      robot.available_vision = true;
      robot.available_feedback = true;
      robot.pose.x = -2;
      robot.pose.y = id * 0.5;
      msg.robot_info_ours.push_back(robot);
    }
    wm->update(msg);

    const auto config_path =
      std::filesystem::path(::testing::TempDir()) / "robot_allocator_hysteresis.yaml";
    std::ofstream(config_path) << "situations:\n"
                                  "  WAIT:\n"
                                  "    description: waiter only\n"
                                  "    sessions:\n"
                                  "      - name: waiter\n"
                                  "        max_robots: 1\n";
    allocator = std::make_unique<RobotAllocator>(
      std::make_shared<ConfigurationManager>(config_path), std::make_shared<SessionRegistry>(),
      node->get_logger());
  }

  auto allocateWaiter(std::vector<uint8_t> selectable) -> std::vector<uint8_t>
  {
    const auto results =
      allocator->allocate("WAIT", std::move(selectable), wm, *node, play_situation);
    EXPECT_EQ(results.results.size(), 1u);
    return results.results.empty() ? std::vector<uint8_t>{}
                                   : results.results.front().selected_robots;
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::PlaySituation play_situation;
  std::unique_ptr<RobotAllocator> allocator;
};

TEST_F(RobotAllocatorHysteresis, KeepsPreviousRobotWhenSuitabilityGapIsSmall)
{
  ASSERT_EQ(allocateWaiter({1, 2}), std::vector<uint8_t>({1}));
  // 0 の方が適性は 1 良いが、継続ボーナス分に届かないので 1 のまま。
  EXPECT_EQ(allocateWaiter({0, 1}), std::vector<uint8_t>({1}));
}

TEST_F(RobotAllocatorHysteresis, SwitchesRobotWhenSuitabilityGapExceedsBonus)
{
  ASSERT_EQ(allocateWaiter({2, 5}), std::vector<uint8_t>({2}));
  // 適性差 2 は継続ボーナスを上回るので 0 へ切り替わる。
  EXPECT_EQ(allocateWaiter({0, 2}), std::vector<uint8_t>({0}));
}

// 1 台で試験中に、その機体が一瞬見えなくなって戻る状況
class TestSessionRobotLoss : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto dir = std::filesystem::path(::testing::TempDir());
    const auto scenario_path = dir / "robot_loss_test_planner.yaml";
    std::ofstream(scenario_path) << "robot_id: 0\n"
                                    "defaults: {waypoint_timeout_sec: 0.005, "
                                    "abort_on_waypoint_timeout: true}\n"
                                    "scenarios:\n"
                                    "  trial:\n"
                                    "    waypoints:\n"
                                    "      - {position: [1.0, 0.0]}\n";
    ASSERT_EQ(::setenv("CRANE_TEST_PLANNER_CONFIG", scenario_path.c_str(), 1), 0);
    const auto config_path = dir / "robot_loss_session_config.yaml";
    std::ofstream(config_path) << "situations:\n"
                                  "  TEST:\n"
                                  "    description: test\n"
                                  "    sessions:\n"
                                  "      - name: test\n"
                                  "        max_robots: 1\n"
                                  "      - name: waiter\n"
                                  "        max_robots: 20\n"
                                  "  WAIT:\n"
                                  "    description: waiter only\n"
                                  "    sessions:\n"
                                  "      - name: waiter\n"
                                  "        max_robots: 20\n";
    node = std::make_shared<rclcpp::Node>("test_robot_loss");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    wm->getOurRobot(0)->pose.pos = Point(0.0, 0.0);
    registry = std::make_shared<SessionRegistry>();
    allocator = std::make_unique<RobotAllocator>(
      std::make_shared<ConfigurationManager>(config_path), registry, node->get_logger());
  }

  void TearDown() override { ::unsetenv("CRANE_TEST_PLANNER_CONFIG"); }

  // 使える機体は、本番と同じく world_model と割当の引数で一致させる
  void allocate(const std::string & situation, std::vector<uint8_t> robots)
  {
    for (uint8_t id = 0; id < 2; ++id) {
      const auto robot = wm->getOurRobot(id);
      robot->available_hardware = true;
      robot->available_vision = std::ranges::find(robots, id) != robots.end();
    }
    allocator->allocate(situation, std::move(robots), wm, *node, play_situation);
  }

  // 機体 0 の目標の x。シナリオの走行中は 1、停止中は現在位置の 0
  auto targetX() -> double
  {
    for (const auto & session : registry->getAllPlanners()) {
      for (const auto & command : session->getPositionCommands().robot_commands) {
        if (session->name == "test" && !command.position_target_mode.empty()) {
          return command.position_target_mode.front().target_x;
        }
      }
    }
    ADD_FAILURE() << "test セッションの指令がありません";
    return -1.0;
  }

  void abortByTimeout()
  {
    allocate("TEST", {0});
    ASSERT_NEAR(targetX(), 1.0, 1e-6);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    ASSERT_NEAR(targetX(), 0.0, 1e-6);
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  std::shared_ptr<SessionRegistry> registry;
  crane_msgs::msg::PlaySituation play_situation;
  std::unique_ptr<RobotAllocator> allocator;
};

TEST_F(TestSessionRobotLoss, AbortedScenarioStaysStoppedAfterRobotReturns)
{
  abortByTimeout();

  // 見えない間も割当は繰り返し呼ばれる。機体への指令は出さない。
  for (int i = 0; i < 3; ++i) {
    allocate("TEST", {});
    EXPECT_TRUE(allocator->getAssignedRobotIds().empty());
    EXPECT_FALSE(allocator->detectRobotChange({}));
    for (const auto & session : registry->getAllPlanners()) {
      EXPECT_TRUE(session->getPositionCommands().robot_commands.empty());
    }
  }

  EXPECT_TRUE(allocator->detectRobotChange({0}));
  allocate("TEST", {0});
  EXPECT_NEAR(targetX(), 0.0, 1e-6);
}

TEST_F(TestSessionRobotLoss, OtherRobotDoesNotTakeOverWhileTargetIsLost)
{
  const auto robotsOf = [this](const std::string & name) {
    std::vector<uint8_t> ids;
    for (const auto & session : registry->getAllPlanners()) {
      if (session->name == name) {
        for (const auto & robot : session->getRobots()) {
          ids.push_back(robot.id);
        }
      }
    }
    return ids;
  };
  wm->getOurRobot(1)->pose.pos = Point(-1.0, 0.0);

  allocate("TEST", {0, 1});
  ASSERT_EQ(robotsOf("test"), std::vector<uint8_t>({0}));
  ASSERT_NEAR(targetX(), 1.0, 1e-6);

  for (int i = 0; i < 3; ++i) {
    allocate("TEST", {1});
    EXPECT_TRUE(robotsOf("test").empty());
    EXPECT_EQ(robotsOf("waiter"), std::vector<uint8_t>({1}));
    EXPECT_FALSE(allocator->detectRobotChange({1}));
  }

  allocate("TEST", {0, 1});
  EXPECT_EQ(robotsOf("test"), std::vector<uint8_t>({0}));
  EXPECT_EQ(robotsOf("waiter"), std::vector<uint8_t>({1}));
}

TEST_F(TestSessionRobotLoss, LeavingTestSituationStillDiscardsState)
{
  abortByTimeout();
  allocate("WAIT", {});
  EXPECT_TRUE(registry->getAllPlanners().empty());
  allocate("TEST", {0});
  EXPECT_NEAR(targetX(), 1.0, 1e-6);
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
