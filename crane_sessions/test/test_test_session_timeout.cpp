// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <crane_sessions/test_session.hpp>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace crane
{
namespace
{
auto hasFactor(const crane_msgs::msg::RobotCommand & command, const char * name, const char * value)
  -> bool
{
  return std::any_of(
    command.planning_factors.begin(), command.planning_factors.end(),
    [&](const auto & factor) { return factor.name == name && factor.value == value; });
}

class TestSessionTimeoutTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (const char * old = std::getenv("CRANE_TEST_PLANNER_CONFIG")) {
      old_config = old;
    }
    char dir[] = "/tmp/crane-session-timeout-XXXXXX";
    ASSERT_NE(::mkdtemp(dir), nullptr);
    path = std::filesystem::path(dir) / "config.yaml";
    ASSERT_EQ(::setenv("CRANE_TEST_PLANNER_CONFIG", path.c_str(), 1), 0);
    const auto suffix =
      path.parent_path().filename().string().substr(sizeof("crane-session-timeout-") - 1);
    const std::string node_name = "test_session_timeout_" + suffix;
    rclcpp::NodeOptions options;
    options.use_global_arguments(false).arguments(
      {"--ros-args", "-r", "/test_planner/reload:=/" + node_name + "/reload", "-r",
       "/test_planner/scenario:=/" + node_name + "/scenario"});
    node = std::make_shared<rclcpp::Node>(node_name, options);
    world = std::make_shared<WorldModelWrapper>(*node, false);
  }

  void TearDown() override
  {
    if (old_config) {
      ::setenv("CRANE_TEST_PLANNER_CONFIG", old_config->c_str(), 1);
    } else {
      ::unsetenv("CRANE_TEST_PLANNER_CONFIG");
    }
    if (!path.empty()) {
      std::filesystem::remove(path);
      std::filesystem::remove(path.parent_path());
    }
  }

  void start(bool abort)
  {
    std::ofstream out(path);
    out << "robot_id: 8\ndefaults: {waypoint_timeout_sec: 0.005, lookahead_waypoints: 1, "
           "sleep_sec: 0, terminal_velocity: 0.6, arrival_radius: 0.15";
    if (abort) {
      out << ", abort_on_waypoint_timeout: true";
    }
    out << "}\nscenarios:\n  trial:\n    waypoints:\n"
           "      - {position: [0.58, 0]}\n      - {position: [-0.58, 0]}\n";
    out.close();
    ASSERT_TRUE(out.good());
    session = std::make_unique<TestSession>(world, *node);
    world->getOurRobot(8)->pose.pos = Point(0.42, 0.0);
  }

  auto tick() { return session->calculatePositionCommand({{true, 8}}).second; }

  template <typename Message>
  void checkRestart(const char * topic, const Message & request)
  {
    auto pub = node->create_publisher<Message>(topic, 1);
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (pub->get_subscription_count() == 0 && std::chrono::steady_clock::now() < until) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_GT(pub->get_subscription_count(), 0u);
    pub->publish(request);
    do {
      rclcpp::spin_some(node);
      const auto cmds = tick();
      ASSERT_EQ(cmds.size(), 1u);
      const auto & cmd = cmds.front();
      if (cmd.local_planner_config.terminal_velocity > 0.0) {
        ASSERT_EQ(cmd.position_target_mode.size(), 1u);
        EXPECT_NEAR(cmd.position_target_mode.front().target_x, 0.58, 1e-6);
        EXPECT_FALSE(hasFactor(cmd, "CommandAction", "STOP_HERE"));
        EXPECT_TRUE(hasFactor(cmd, "CommandSource", "test_tactic"));
        return;
      }
      EXPECT_TRUE(hasFactor(cmd, "CommandAction", "STOP_HERE"));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < until);
    FAIL() << "再開指令を受信できませんでした";
  }

  std::filesystem::path path;
  std::optional<std::string> old_config;
  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr world;
  std::unique_ptr<TestSession> session;
};

TEST_F(TestSessionTimeoutTest, AbortSendsCleanStopImmediatelyAndIgnoresLateArrival)
{
  start(true);
  auto before = tick();
  ASSERT_EQ(before.size(), 1u);
  ASSERT_EQ(before[0].position_target_mode.size(), 1u);
  EXPECT_FALSE(before[0].position_target_mode[0].path_vertex_x.empty());
  EXPECT_GT(before[0].local_planner_config.terminal_velocity, 0.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(15));
  for (double x : {0.42, 0.58}) {
    world->getOurRobot(8)->pose.pos = Point(x, 0.0);
    const auto cmds = tick();
    ASSERT_EQ(cmds.size(), 1u);
    ASSERT_EQ(cmds[0].position_target_mode.size(), 1u);
    const auto & target = cmds[0].position_target_mode.front();
    EXPECT_NEAR(target.target_x, x, 1e-6);
    EXPECT_NEAR(target.target_y, 0.0, 1e-6);
    EXPECT_TRUE(target.path_vertex_x.empty());
    EXPECT_TRUE(target.path_vertex_y.empty());
    EXPECT_TRUE(target.path_vertex_tolerance.empty());
    EXPECT_FALSE(target.path_valid);
    EXPECT_EQ(cmds[0].local_planner_config.terminal_velocity, 0.0);
    EXPECT_EQ(cmds[0].omega_limit, 0.0);
  }
}

TEST_F(TestSessionTimeoutTest, ExplicitRestartDropsOnlyStopReason)
{
  start(true);
  ASSERT_EQ(tick().size(), 1u);
  std_msgs::msg::String select;
  select.data = "trial";
  for (bool reload : {false, true}) {
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    const auto cmds = tick();
    ASSERT_EQ(cmds.size(), 1u);
    ASSERT_TRUE(hasFactor(cmds.front(), "CommandAction", "STOP_HERE"));
    if (reload) {
      checkRestart("~/reload", std_msgs::msg::Empty{});
    } else {
      checkRestart("~/scenario", select);
    }
  }
}

TEST_F(TestSessionTimeoutTest, TimeWithoutRobotDoesNotCountAsArrivalHold)
{
  std::ofstream(path) << "robot_id: 8\ndefaults: {arrival_hold_sec: 0.05, arrival_radius: 0.15}\n"
                         "scenarios:\n  trial:\n    waypoints:\n      - {position: [0.58, 0]}\n";
  session = std::make_unique<TestSession>(world, *node);
  world->getOurRobot(8)->pose.pos = Point(0.5, 0.0);
  const auto arrived = [this] {
    const auto cmds = tick();
    return cmds.size() == 1u && hasFactor(cmds.front(), "CommandAction", "STOP_HERE");
  };
  ASSERT_FALSE(arrived());
  EXPECT_TRUE(session->calculatePositionCommand({}).second.empty());
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_FALSE(arrived());
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_TRUE(arrived());
}

// 対象の機体を 8 から 3 へ替えるシナリオ切替を、機体がいるときといないときの両方で受け付ける
TEST_F(TestSessionTimeoutTest, SwitchingTargetRobotStopsPreviousRobotAndRequestsReallocation)
{
  std::ofstream(path) << "robot_id: 8\nactive_scenario: trial\n"
                         "defaults: {terminal_velocity: 0.6}\nscenarios:\n"
                         "  trial:\n    waypoints:\n      - {position: [0.58, 0]}\n"
                         "  other:\n    robot_id: 3\n    waypoints:\n"
                         "      - {position: [-0.58, 0]}\n";
  for (uint8_t id : {3, 8}) {
    world->getOurRobot(id)->available_vision = true;
    world->getOurRobot(id)->available_hardware = true;
  }
  std_msgs::msg::String select;
  select.data = "other";
  auto pub = node->create_publisher<std_msgs::msg::String>("~/scenario", 1);
  for (bool has_robot : {true, false}) {
    session = std::make_unique<TestSession>(world, *node);
    if (has_robot) {
      session->setAllocatedRobots({8});
      ASSERT_FALSE(session->needsReallocation());
      ASSERT_GT(tick().at(0).local_planner_config.terminal_velocity, 0.0);
    } else {
      world->getOurRobot(8)->available_vision = false;
      ASSERT_EQ(session->getDesiredRobotNumber(1), 0);
      ASSERT_FALSE(session->needsReallocation());
    }

    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!session->needsReallocation() && std::chrono::steady_clock::now() < until) {
      pub->publish(select);
      rclcpp::spin_some(node);
      session->getPositionCommands();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(session->needsReallocation());
    EXPECT_EQ(session->getDesiredRobotNumber(1), 1);
    if (has_robot) {
      const auto cmds = tick();
      ASSERT_EQ(cmds.size(), 1u);
      EXPECT_TRUE(hasFactor(cmds[0], "CommandAction", "STOP_HERE"));
      EXPECT_EQ(cmds[0].local_planner_config.terminal_velocity, 0.0);
    }
    session->setAllocatedRobots({3});
    EXPECT_FALSE(session->needsReallocation());
    const auto cmds = session->getPositionCommands().robot_commands;
    ASSERT_EQ(cmds.size(), 1u);
    EXPECT_EQ(cmds[0].robot_id, 3);
    EXPECT_NEAR(cmds[0].position_target_mode.at(0).target_x, -0.58, 1e-6);
  }
}

TEST_F(TestSessionTimeoutTest, OutOfRangeTargetRobotIsTreatedAsUnavailable)
{
  std::ofstream(path) << "robot_id: 99\nscenarios:\n  trial:\n    waypoints:\n"
                         "      - {position: [0.58, 0]}\n";
  session = std::make_unique<TestSession>(world, *node);
  EXPECT_EQ(session->getDesiredRobotNumber(1), 0);
  EXPECT_FALSE(session->needsReallocation());
}

TEST_F(TestSessionTimeoutTest, DefaultTimeoutStillSkipsToNextBenchmarkTarget)
{
  start(false);
  ASSERT_EQ(tick().size(), 1u);
  std::this_thread::sleep_for(std::chrono::milliseconds(15));
  const auto cmds = tick();
  ASSERT_EQ(cmds.size(), 1u);
  ASSERT_EQ(cmds[0].position_target_mode.size(), 1u);
  EXPECT_NEAR(cmds[0].position_target_mode.front().target_x, -0.58, 1e-6);
}

}  // namespace
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
