// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SESSIONS__TEST_SESSION_HPP_
#define CRANE_SESSIONS__TEST_SESSION_HPP_

#include <algorithm>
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
  // 到着判定に使う位置を、速度 × この秒数だけ先へ外挿する（ビジョン遅れの補償。0 で補償なし）
  double arrival_latency_sec = 0.0;
  // pass_through の頂点を「越えた」とみなす最大距離 [m]。頂点から進入方向へ越え、
  // かつこの距離以内なら通過済みにする（0 で無効）。
  // corner_tolerance で角を内側に切ると到着半径に入らないことがあるため
  double passed_radius = 0.0;
  // 1 つの経由点に留まれる最大秒数。超えたら未到達を記録する（0 で無効）
  double waypoint_timeout_sec = 0.0;
  // true は未到達でシナリオを中断、false は既存ベンチどおり経由点を飛ばす。
  bool abort_on_waypoint_timeout = false;
  // pass_through の目標に、後続の経由点を何個まで先読みとして添えるか（0 で添えない）
  int lookahead_waypoints = 0;
  // pass_through の経由点の終端速度を目標にしない（true のとき）。
  // 先読みが停止する経由点で終わるならその経由点の terminal_velocity を、
  // 先読みの個数で打ち切られたなら max_velocity を、経路の終点の速度として planner に渡す。
  // 途中の経由点の通過速度は、planner の経路の窓の端の計算と CM4 の経路追従
  // （横加速度・減速度による角の速度上限）が機体性能から決める。
  // lookahead_waypoints が 0 なら効かない。
  bool auto_pass_speed = false;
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

// 現在の経由点の次以降の経由点（先読み頂点）を返す。loop なら末尾から先頭へ続く。
// 停止する経由点（pass_through でない）を含めたところで打ち切る。
COMPOSITION_PUBLIC auto collectLookaheadWaypoints(
  const TestScenarioConfig & scenario, size_t current_index, size_t count) -> std::vector<Point>;

// current_index の経由点を目標にするとき、planner に渡す終端速度。
// auto_pass_speed が無効、経由点が pass_through でない、または lookahead_waypoints が 0 なら
// resolved.terminal_velocity のまま。有効なら、先読みの経由点を collectLookaheadWaypoints と
// 同じ順にたどり、停止する経由点（または loop でないシナリオの末尾）に着いたら
// その terminal_velocity、個数で打ち切られたら resolved.max_velocity を返す。
COMPOSITION_PUBLIC auto resolvePassThroughTerminalVelocity(
  const TestScenarioConfig & scenario, size_t current_index, const ResolvedWaypoint & resolved)
  -> double;

// pass_through の頂点 wp を、prev_wp からの進入方向へ越えたか（頂点から passed_radius 以内）
COMPOSITION_PUBLIC auto hasPassedWaypoint(
  const Point & pos, const Point & wp, const Point & prev_wp, double passed_radius) -> bool;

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

  // 対象の機体が使えない間は 1 台も要求しない。ほかの機体に試験を引き継がせると、
  // 走らせるつもりのない機体が動き出す
  int getDesiredRobotNumber(int max_robots) const override
  {
    return isTargetAvailable() ? std::min(max_robots, 1) : 0;
  }

  // シナリオの切替や設定の再読込で対象の機体が変わったら、すぐ割り当て直す
  bool needsReallocation() const override
  {
    return robots.empty() ? isTargetAvailable() : robots.front().id != target_robot_id;
  }

  // 対象の機体が一瞬見えなくなると割当が 0 台になる。作り直されると、中断・完了や
  // 選択中のシナリオを忘れ、機体が戻った瞬間に設定ファイルの既定シナリオで走り出してしまう。
  bool keepsStateWithoutRobots() const override { return true; }

  std::pair<Status, std::vector<crane_msgs::msg::RobotCommand>> calculatePositionCommand(
    const std::vector<RobotIdentifier> & robots) override;

private:
  auto isTargetAvailable() const -> bool
  {
    const auto ids = world_model->ours().robotsWhere().available().getIds();
    return std::ranges::find(ids, target_robot_id) != ids.end();
  }

  TestPlannerConfig config_;
  std::string active_scenario_name_;
  const TestScenarioConfig * active_scenario_ = nullptr;
  uint8_t target_robot_id = 0;

  std::shared_ptr<crane::PositionCommandWrapper> command = nullptr;

  size_t current_index = 0;
  enum class Progress { Running, Finished, TimedOut };
  Progress progress_ = Progress::Running;
  std::optional<rclcpp::Time> sleep_until = std::nullopt;
  std::optional<rclcpp::Time> last_sleep_log_time_ = std::nullopt;
  std::optional<rclcpp::Time> waypoint_started_at_ = std::nullopt;
  std::optional<rclcpp::Time> last_no_target_log_time_ = std::nullopt;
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
    const TestWaypoint & wp, const ResolvedWaypoint & resolved,
    const std::vector<Point> & lookahead = {}) -> void;
};

}  // namespace crane
#endif  // CRANE_SESSIONS__TEST_SESSION_HPP_
