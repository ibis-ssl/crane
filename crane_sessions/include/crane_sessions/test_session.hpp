// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SESSIONS__TEST_SESSION_HPP_
#define CRANE_SESSIONS__TEST_SESSION_HPP_

#include <crane_geometry/boost_geometry.hpp>
#include <crane_msg_wrappers/position_command_wrapper.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_sessions/session_base.hpp>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <utility>
#include <vector>

#include "visibility_control.h"

namespace crane
{
struct TestAvoidanceConfig
{
  bool disable_collision_avoidance = false;
  bool disable_goal_area_avoidance = false;
  bool disable_ball_avoidance = false;
  bool disable_placement_avoidance = false;
  bool disable_field_boundary = false;
};

struct TestDefaultsConfig
{
  double max_velocity = 1.5;
  double max_acceleration = 3.0;
  double sleep_sec = 2.0;
  double terminal_velocity = 0.0;
  double position_tolerance = 0.01;
  double arrival_radius = 0.05;
  double arrival_speed_threshold = 0.1;
  double arrival_hold_sec = 0.3;
};

struct TestWaypoint
{
  Point pos{0.0, 0.0};
  std::optional<double> theta;  // 目標角度（ラジアン）
  std::optional<double> max_velocity;
  std::optional<double> max_acceleration;
  std::optional<double> dwell_sec;  // 未指定なら defaults.sleep_sec、0以下で待機なし
  std::optional<double> terminal_velocity;
  std::optional<double> position_tolerance;
  std::optional<double> arrival_radius;
  std::optional<bool> pass_through;  // true なら速度 0 を待たず距離進入で次点へ遷移
};

struct ResolvedWaypoint
{
  double max_velocity = 1.5;
  double max_acceleration = 3.0;
  double dwell_sec = 2.0;
  double terminal_velocity = 0.0;
  double position_tolerance = 0.01;
  double arrival_radius = 0.05;
  bool pass_through = false;
};

struct TestScenarioConfig
{
  std::string name;
  std::string description;
  std::optional<uint8_t> robot_id;
  bool loop = true;
  TestDefaultsConfig defaults;
  TestAvoidanceConfig avoidance;
  std::vector<TestWaypoint> waypoints;
};

struct TestPlannerConfig
{
  uint8_t robot_id = 0;
  std::string active_scenario;
  std::map<std::string, TestScenarioConfig> scenarios;
};

// 経由点にシナリオ既定値を適用した実効設定を返す
COMPOSITION_PUBLIC auto resolveTestWaypoint(
  const TestScenarioConfig & scenario, const TestWaypoint & wp) -> ResolvedWaypoint;

// YAML ファイルを読み込む
COMPOSITION_PUBLIC auto loadTestPlannerConfigFromFile(
  const std::string & path, TestPlannerConfig & out, std::string * error_out = nullptr) -> bool;

// 停止モード（連続滞留）と通過モードの到着判定器
class COMPOSITION_PUBLIC TestArrivalTracker
{
public:
  auto reset() -> void { hold_start_sec_.reset(); }

  // 到達したら true を返す
  auto update(
    double now_sec, double distance, double speed, const ResolvedWaypoint & wp,
    double speed_threshold, double hold_sec) -> bool;

private:
  std::optional<double> hold_start_sec_;
};

class TestSession : public SessionBase
{
public:
  COMPOSITION_PUBLIC explicit TestSession(
    WorldModelWrapper::SharedPtr & world_model, rclcpp::Node & node);

  auto getRobotSuitabilityFunc() const
    -> std::function<double(const std::shared_ptr<RobotInfo> &)> override
  {
    uint8_t target_id = target_robot_id;
    return [target_id](const std::shared_ptr<RobotInfo> & robot) {
      if (robot->id == target_id) {
        return 0.0;
      }
      return 1000.0;
    };
  }

  std::pair<Status, std::vector<crane_msgs::msg::RobotCommand>> calculatePositionCommand(
    const std::vector<RobotIdentifier> & robots) override;

private:
  TestPlannerConfig config_;
  std::string active_scenario_name_;
  const TestScenarioConfig * active_scenario_ = nullptr;
  uint8_t target_robot_id = 0;

  std::shared_ptr<crane::PositionCommandWrapper> command = nullptr;

  size_t current_index = 0;
  bool finished_ = false;
  std::optional<rclcpp::Time> sleep_until = std::nullopt;
  std::optional<rclcpp::Time> last_sleep_log_time_ = std::nullopt;
  TestArrivalTracker arrival_tracker_;

  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_interface = nullptr;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reload_sub = nullptr;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr scenario_sub = nullptr;
  std::string config_file_path;
  bool reload_requested = false;
  std::optional<std::string> requested_scenario_;

  auto loadConfigFromFile(const std::string & path, bool preserve_scenario) -> bool;
  auto selectScenario(const std::string & name) -> bool;
  auto resetProgress() -> void;
  auto logCurrentWaypoint(const char * prefix) const -> void;
  auto advanceWaypoint(const rclcpp::Time & now) -> void;
  static auto applyWaypointCommand(
    crane::PositionCommandWrapper & cmd, const TestScenarioConfig & scenario,
    const TestWaypoint & wp, const ResolvedWaypoint & resolved) -> void;
};

}  // namespace crane
#endif  // CRANE_SESSIONS__TEST_SESSION_HPP_
