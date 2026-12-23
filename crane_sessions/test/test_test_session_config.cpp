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
#include <utility>
#include <vector>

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
TEST(TestSessionConfigTest, LoadsCornerAndTimeoutOptionsWithSafeDefaults)
{
  TempYamlFile file(R"(
robot_id: 8
active_scenario: s
scenarios:
  s:
    defaults:
      arrival_latency_sec: 0.125
      passed_radius: 0.3
      waypoint_timeout_sec: 5.0
      lookahead_waypoints: 2
      auto_pass_speed: true
    waypoints:
      - position: [0.0, 0.0]
  plain:
    waypoints:
      - position: [0.0, 0.0]
)");
  TestPlannerConfig config;
  std::string error;
  ASSERT_TRUE(loadTestPlannerConfigFromFile(file.path(), config, &error)) << error;
  const auto & d = config.scenarios.at("s").defaults;
  EXPECT_DOUBLE_EQ(d.arrival_latency_sec, 0.125);
  EXPECT_DOUBLE_EQ(d.passed_radius, 0.3);
  EXPECT_DOUBLE_EQ(d.waypoint_timeout_sec, 5.0);
  EXPECT_EQ(d.lookahead_waypoints, 2);
  EXPECT_TRUE(d.auto_pass_speed);
  // 指定しないシナリオは従来どおり（補償なし・先読みなし・タイムアウトなし）
  const auto & p = config.scenarios.at("plain").defaults;
  EXPECT_DOUBLE_EQ(p.arrival_latency_sec, 0.0);
  EXPECT_DOUBLE_EQ(p.passed_radius, 0.0);
  EXPECT_DOUBLE_EQ(p.waypoint_timeout_sec, 0.0);
  EXPECT_FALSE(p.abort_on_waypoint_timeout);
  EXPECT_EQ(p.lookahead_waypoints, 0);
  EXPECT_FALSE(p.auto_pass_speed);
}

namespace
{
auto makeScenario(bool loop, const std::vector<std::pair<Point, bool>> & points)
  -> TestScenarioConfig
{
  TestScenarioConfig scenario;
  scenario.loop = loop;
  for (const auto & [pos, pass_through] : points) {
    TestWaypoint wp;
    wp.pos = pos;
    wp.pass_through = pass_through;
    scenario.waypoints.push_back(wp);
  }
  return scenario;
}
}  // namespace

TEST(TestSessionConfigTest, RejectsAbortWithoutPositiveFiniteDeadline)
{
  for (const auto * seconds : {"0", "-1", ".inf", ".nan"}) {
    TempYamlFile file(
      std::string(
        "defaults: {abort_on_waypoint_timeout: true}\nscenarios:\n  trial:\n"
        "    defaults: {waypoint_timeout_sec: ") +
      seconds + "}\n");
    TestPlannerConfig config;
    std::string error;
    EXPECT_FALSE(loadTestPlannerConfigFromFile(file.path(), config, &error));
    EXPECT_NE(error.find("waypoint_timeout_sec"), std::string::npos);
  }
}

TEST(TestSessionLookaheadTest, CollectsFollowingWaypointsAndWrapsWhenLooping)
{
  const auto loop =
    makeScenario(true, {{Point(0, 0), true}, {Point(1, 0), true}, {Point(1, 1), true}});
  const auto ahead = collectLookaheadWaypoints(loop, 1, 2);
  ASSERT_EQ(ahead.size(), 2U);
  EXPECT_NEAR(ahead[0].y(), 1.0, 1e-9);  // (1,1)
  EXPECT_NEAR(ahead[1].x(), 0.0, 1e-9);  // 先頭へ戻る (0,0)

  // 先読み 0 個なら空
  EXPECT_TRUE(collectLookaheadWaypoints(loop, 1, 0).empty());

  // loop でなければ末尾で打ち切る
  const auto once = makeScenario(false, {{Point(0, 0), true}, {Point(1, 0), true}});
  EXPECT_EQ(collectLookaheadWaypoints(once, 0, 3).size(), 1U);
  EXPECT_TRUE(collectLookaheadWaypoints(once, 1, 3).empty());
}

TEST(TestSessionLookaheadTest, StopsAfterNonPassThroughWaypoint)
{
  const auto scenario =
    makeScenario(true, {{Point(0, 0), true}, {Point(1, 0), false}, {Point(2, 0), true}});
  // 停止する経由点は含めるが、それより先は経路に含めない
  const auto ahead = collectLookaheadWaypoints(scenario, 0, 3);
  ASSERT_EQ(ahead.size(), 1U);
  EXPECT_NEAR(ahead[0].x(), 1.0, 1e-9);
}

TEST(TestSessionPassSpeedTest, AutoPassSpeedTargetsOnlyStopWaypointOrMaxVelocity)
{
  // 0:通過 1:通過 2:停止（終端速度 0.2） 3:通過。既定の終端速度 0.6、最大速度 2.0。
  auto scenario = makeScenario(
    true, {{Point(0, 0), true}, {Point(1, 0), true}, {Point(1, 1), false}, {Point(0, 1), true}});
  scenario.defaults.terminal_velocity = 0.6;
  scenario.defaults.max_velocity = 2.0;
  scenario.waypoints.at(2).terminal_velocity = 0.2;
  scenario.defaults.lookahead_waypoints = 3;
  const auto at = [&](size_t i) {
    return resolvePassThroughTerminalVelocity(
      scenario, i, resolveTestWaypoint(scenario, scenario.waypoints.at(i)));
  };

  // 無効（既定）なら経由点の終端速度のまま
  EXPECT_DOUBLE_EQ(at(0), 0.6);

  scenario.defaults.auto_pass_speed = true;
  // 先読みが停止する経由点（2）で終わるので、その終端速度を目標にする
  EXPECT_DOUBLE_EQ(at(0), 0.2);
  EXPECT_DOUBLE_EQ(at(1), 0.2);
  // 停止する経由点そのものは従来どおり
  EXPECT_DOUBLE_EQ(at(2), 0.2);

  // 先読みの個数で打ち切られたら最大速度（その先は planner と CM4 が決める）
  scenario.defaults.lookahead_waypoints = 1;
  EXPECT_DOUBLE_EQ(at(0), 2.0);
  // 先読み 0 個なら効かない
  scenario.defaults.lookahead_waypoints = 0;
  EXPECT_DOUBLE_EQ(at(0), 0.6);

  // loop でないシナリオの末尾は最終の終点なので、その終端速度を目標にする
  auto once = makeScenario(false, {{Point(0, 0), true}, {Point(1, 0), true}});
  once.defaults.terminal_velocity = 0.6;
  once.defaults.max_velocity = 2.0;
  once.defaults.lookahead_waypoints = 5;
  once.defaults.auto_pass_speed = true;
  EXPECT_DOUBLE_EQ(
    resolvePassThroughTerminalVelocity(once, 0, resolveTestWaypoint(once, once.waypoints.at(0))),
    0.6);
}

TEST(TestSessionPassedWaypointTest, RequiresOvershootAlongIncomingDirectionWithinRadius)
{
  const Point prev(0.0, 0.0);
  const Point wp(1.0, 0.0);
  // 無効（半径 0）
  EXPECT_FALSE(hasPassedWaypoint(Point(1.1, 0.0), wp, prev, 0.0));
  // 頂点の手前（まだ越えていない）
  EXPECT_FALSE(hasPassedWaypoint(Point(0.9, 0.0), wp, prev, 0.3));
  // 頂点を越えた（進入方向へ 0.1 m）
  EXPECT_TRUE(hasPassedWaypoint(Point(1.1, 0.05), wp, prev, 0.3));
  // 越えていても半径の外なら通過扱いにしない
  EXPECT_FALSE(hasPassedWaypoint(Point(1.5, 0.0), wp, prev, 0.3));
  // 進入方向が定まらない（前の点と同じ）
  EXPECT_FALSE(hasPassedWaypoint(Point(1.1, 0.0), wp, wp, 0.3));
}

}  // namespace
}  // namespace crane
