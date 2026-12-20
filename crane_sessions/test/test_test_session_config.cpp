// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_sessions/test_session.hpp>
#include <filesystem>
#include <fstream>
#include <string>

namespace crane
{
namespace
{
class TempYamlFile
{
public:
  explicit TempYamlFile(const std::string & content)
  {
    const auto dir = std::filesystem::temp_directory_path();
    static int counter = 0;
    path_ = dir / ("test_planner_unit_" + std::to_string(++counter) + ".yaml");
    std::ofstream ofs(path_);
    ofs << content;
  }

  ~TempYamlFile() { std::filesystem::remove(path_); }

  auto path() const -> std::string { return path_.string(); }

private:
  std::filesystem::path path_;
};

TEST(TestSessionConfigTest, LoadScenarioSchema)
{
  TempYamlFile file(R"(
robot_id: 8
active_scenario: pass_through
defaults:
  max_velocity: 1.5
  max_acceleration: 3.0
  sleep_sec: 2.0
  terminal_velocity: 0.0
  position_tolerance: 0.01
  arrival_radius: 0.05
  arrival_speed_threshold: 0.1
  arrival_hold_sec: 0.3
avoidance:
  disable_ball_avoidance: true
scenarios:
  pa_corner:
    description: "corner"
    loop: false
    robot_id: 3
    avoidance:
      disable_goal_area_avoidance: true
    waypoints:
      - position: [0.4, -0.65, 90.0]
        dwell_sec: 1.5
      - position: [1.0, 0.65]
  pass_through:
    defaults:
      sleep_sec: 0.0
      terminal_velocity: 0.5
      arrival_radius: 0.15
    waypoints:
      - position: [0.4, -0.65]
      - position: [1.0, 0.65]
        dwell_sec: 2.0
        terminal_velocity: 0.0
        pass_through: false
)");

  TestPlannerConfig cfg;
  std::string err;
  ASSERT_TRUE(loadTestPlannerConfigFromFile(file.path(), cfg, &err)) << err;
  EXPECT_EQ(cfg.robot_id, 8);
  EXPECT_EQ(cfg.active_scenario, "pass_through");
  ASSERT_EQ(cfg.scenarios.size(), 2u);

  const auto & corner = cfg.scenarios.at("pa_corner");
  EXPECT_FALSE(corner.loop);
  ASSERT_TRUE(corner.robot_id.has_value());
  EXPECT_EQ(*corner.robot_id, 3);
  EXPECT_TRUE(corner.avoidance.disable_ball_avoidance);
  EXPECT_TRUE(corner.avoidance.disable_goal_area_avoidance);
  ASSERT_EQ(corner.waypoints.size(), 2u);
  ASSERT_TRUE(corner.waypoints[0].theta.has_value());
  EXPECT_NEAR(*corner.waypoints[0].theta, M_PI / 2.0, 1e-6);

  const auto corner_wp0 = resolveTestWaypoint(corner, corner.waypoints[0]);
  EXPECT_DOUBLE_EQ(corner_wp0.dwell_sec, 1.5);
  EXPECT_FALSE(corner_wp0.pass_through);

  const auto & pt = cfg.scenarios.at("pass_through");
  const auto pt_wp0 = resolveTestWaypoint(pt, pt.waypoints[0]);
  EXPECT_TRUE(pt_wp0.pass_through);
  EXPECT_DOUBLE_EQ(pt_wp0.dwell_sec, 0.0);
  EXPECT_DOUBLE_EQ(pt_wp0.terminal_velocity, 0.5);
  EXPECT_DOUBLE_EQ(pt_wp0.arrival_radius, 0.15);

  const auto pt_wp1 = resolveTestWaypoint(pt, pt.waypoints[1]);
  EXPECT_FALSE(pt_wp1.pass_through);
  EXPECT_DOUBLE_EQ(pt_wp1.dwell_sec, 2.0);
  EXPECT_DOUBLE_EQ(pt_wp1.terminal_velocity, 0.0);
}

TEST(TestSessionConfigTest, RejectMissingScenarios)
{
  TempYamlFile file(R"(
robot_id: 5
waypoints:
  - position: [0.1, 0.2]
  - position: [0.3, 0.4]
)");

  TestPlannerConfig cfg;
  std::string err;
  EXPECT_FALSE(loadTestPlannerConfigFromFile(file.path(), cfg, &err));
  EXPECT_NE(err.find("scenarios"), std::string::npos);
}

TEST(TestSessionConfigTest, RejectUnknownActiveScenarioAndInvalidYaml)
{
  TempYamlFile bad_active(R"(
active_scenario: missing
scenarios:
  a:
    waypoints:
      - position: [0.0, 0.0]
)");
  TestPlannerConfig cfg;
  std::string err;
  EXPECT_FALSE(loadTestPlannerConfigFromFile(bad_active.path(), cfg, &err));
  EXPECT_NE(err.find("missing"), std::string::npos);

  TempYamlFile broken(R"(
scenarios: [invalid
)");
  err.clear();
  EXPECT_FALSE(loadTestPlannerConfigFromFile(broken.path(), cfg, &err));
  EXPECT_FALSE(err.empty());
}

TEST(TestSessionArrivalTrackerTest, StopModeRequiresContinuousHold)
{
  TestArrivalTracker tracker;
  ResolvedWaypoint wp;
  wp.arrival_radius = 0.05;
  wp.dwell_sec = 2.0;
  wp.pass_through = false;

  EXPECT_FALSE(tracker.update(0.0, 0.04, 0.05, wp, 0.1, 0.3));
  EXPECT_FALSE(tracker.update(0.2, 0.04, 0.05, wp, 0.1, 0.3));
  // 条件から外れたらリセット
  EXPECT_FALSE(tracker.update(0.25, 0.04, 0.2, wp, 0.1, 0.3));
  // 再度入り直すので 0.3 秒必要
  EXPECT_FALSE(tracker.update(0.3, 0.04, 0.05, wp, 0.1, 0.3));
  EXPECT_FALSE(tracker.update(0.55, 0.04, 0.05, wp, 0.1, 0.3));
  EXPECT_TRUE(tracker.update(0.61, 0.04, 0.05, wp, 0.1, 0.3));
}

TEST(TestSessionArrivalTrackerTest, PassThroughTriggersByDistanceOnly)
{
  TestArrivalTracker tracker;
  ResolvedWaypoint wp;
  wp.arrival_radius = 0.15;
  wp.dwell_sec = 0.0;
  wp.pass_through = true;

  EXPECT_FALSE(tracker.update(0.0, 0.20, 1.5, wp, 0.1, 0.3));
  EXPECT_TRUE(tracker.update(0.05, 0.14, 1.5, wp, 0.1, 0.3));
}
}  // namespace
}  // namespace crane
