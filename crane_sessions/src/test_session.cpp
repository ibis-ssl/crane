// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_sessions/test_session.hpp>
#include <crane_utils/package.hpp>
#include <crane_utils/time.hpp>
#include <cstdlib>
#include <string>

namespace crane
{
namespace
{
auto logger() -> rclcpp::Logger { return rclcpp::get_logger("TestSession"); }

// 通常の走行指令の回転の上限 [rad/s]。crane_robot_skills の SkillBase と同じ値。
constexpr double kDefaultOmegaLimit = 10.0;

auto parseDefaults(const YAML::Node & node, TestDefaultsConfig & defaults) -> void
{
  if (!node || !node.IsMap()) {
    return;
  }
  if (node["max_velocity"]) {
    defaults.max_velocity = node["max_velocity"].as<double>();
  }
  if (node["max_acceleration"]) {
    defaults.max_acceleration = node["max_acceleration"].as<double>();
  }
  if (node["sleep_sec"]) {
    defaults.sleep_sec = node["sleep_sec"].as<double>();
  }
  if (node["terminal_velocity"]) {
    defaults.terminal_velocity = node["terminal_velocity"].as<double>();
  }
  if (node["position_tolerance"]) {
    defaults.position_tolerance = node["position_tolerance"].as<double>();
  }
  if (node["arrival_radius"]) {
    defaults.arrival_radius = node["arrival_radius"].as<double>();
  }
  if (node["arrival_speed_threshold"]) {
    defaults.arrival_speed_threshold = node["arrival_speed_threshold"].as<double>();
  }
  if (node["arrival_hold_sec"]) {
    defaults.arrival_hold_sec = node["arrival_hold_sec"].as<double>();
  }
  if (node["arrival_latency_sec"]) {
    defaults.arrival_latency_sec = node["arrival_latency_sec"].as<double>();
  }
  if (node["passed_radius"]) {
    defaults.passed_radius = node["passed_radius"].as<double>();
  }
  if (node["waypoint_timeout_sec"]) {
    defaults.waypoint_timeout_sec = node["waypoint_timeout_sec"].as<double>();
  }
  if (node["abort_on_waypoint_timeout"]) {
    defaults.abort_on_waypoint_timeout = node["abort_on_waypoint_timeout"].as<bool>();
  }
  if (node["lookahead_waypoints"]) {
    defaults.lookahead_waypoints = std::max(0, node["lookahead_waypoints"].as<int>());
  }
  if (node["auto_pass_speed"]) {
    defaults.auto_pass_speed = node["auto_pass_speed"].as<bool>();
  }
}

auto parseAvoidance(const YAML::Node & node, TestAvoidanceConfig & avoidance) -> void
{
  if (!node || !node.IsMap()) {
    return;
  }
  if (node["disable_collision_avoidance"]) {
    avoidance.disable_collision_avoidance = node["disable_collision_avoidance"].as<bool>();
  }
  if (node["disable_goal_area_avoidance"]) {
    avoidance.disable_goal_area_avoidance = node["disable_goal_area_avoidance"].as<bool>();
  }
  if (node["disable_ball_avoidance"]) {
    avoidance.disable_ball_avoidance = node["disable_ball_avoidance"].as<bool>();
  }
  if (node["disable_placement_avoidance"]) {
    avoidance.disable_placement_avoidance = node["disable_placement_avoidance"].as<bool>();
  }
  if (node["disable_field_boundary"]) {
    avoidance.disable_field_boundary = node["disable_field_boundary"].as<bool>();
  }
}

auto parseWaypoints(const YAML::Node & waypoints_node, std::vector<TestWaypoint> & waypoints)
  -> void
{
  waypoints.clear();
  if (!waypoints_node || !waypoints_node.IsSequence()) {
    return;
  }
  for (const auto & w : waypoints_node) {
    if (!w.IsMap()) {
      continue;
    }
    const auto & pos_node = w["position"];
    if (!pos_node || !pos_node.IsSequence() || pos_node.size() < 2) {
      RCLCPP_WARN(logger(), "position が無い経由点をスキップしました");
      continue;
    }
    TestWaypoint wp;
    wp.pos.x() = pos_node[0].as<double>();
    wp.pos.y() = pos_node[1].as<double>();
    if (pos_node.size() >= 3) {
      wp.theta = deg2rad(pos_node[2].as<double>());
    }
    if (w["max_velocity"]) {
      wp.max_velocity = w["max_velocity"].as<double>();
    }
    if (w["max_acceleration"]) {
      wp.max_acceleration = w["max_acceleration"].as<double>();
    }
    if (w["dwell_sec"]) {
      wp.dwell_sec = w["dwell_sec"].as<double>();
    }
    if (w["terminal_velocity"]) {
      wp.terminal_velocity = w["terminal_velocity"].as<double>();
    }
    if (w["position_tolerance"]) {
      wp.position_tolerance = w["position_tolerance"].as<double>();
    }
    if (w["arrival_radius"]) {
      wp.arrival_radius = w["arrival_radius"].as<double>();
    }
    if (w["pass_through"]) {
      wp.pass_through = w["pass_through"].as<bool>();
    }
    waypoints.push_back(wp);
  }
}
}  // namespace

auto resolveTestWaypoint(const TestScenarioConfig & scenario, const TestWaypoint & wp)
  -> ResolvedWaypoint
{
  const auto & d = scenario.defaults;
  ResolvedWaypoint resolved;
  resolved.max_velocity = wp.max_velocity.value_or(d.max_velocity);
  resolved.max_acceleration = wp.max_acceleration.value_or(d.max_acceleration);
  resolved.dwell_sec = std::max(0.0, wp.dwell_sec.value_or(d.sleep_sec));
  resolved.terminal_velocity = std::max(0.0, wp.terminal_velocity.value_or(d.terminal_velocity));
  resolved.position_tolerance = std::max(0.0, wp.position_tolerance.value_or(d.position_tolerance));
  resolved.arrival_radius = std::max(0.0, wp.arrival_radius.value_or(d.arrival_radius));
  resolved.pass_through = wp.pass_through.value_or(resolved.dwell_sec <= 0.0);
  return resolved;
}

auto collectLookaheadWaypoints(
  const TestScenarioConfig & scenario, size_t current_index, size_t count) -> std::vector<Point>
{
  std::vector<Point> result;
  const size_t n = scenario.waypoints.size();
  if (count == 0 || n < 2 || current_index >= n) {
    return result;
  }
  size_t index = current_index;
  for (size_t k = 0; k < count; ++k) {
    if (index + 1 >= n) {
      if (!scenario.loop) {
        break;
      }
      index = 0;
    } else {
      ++index;
    }
    const auto & wp = scenario.waypoints.at(index);
    result.push_back(wp.pos);
    if (!resolveTestWaypoint(scenario, wp).pass_through) {
      break;  // 停止する経由点より先は経路に含めない
    }
  }
  return result;
}

auto resolvePassThroughTerminalVelocity(
  const TestScenarioConfig & scenario, size_t current_index, const ResolvedWaypoint & resolved)
  -> double
{
  const auto & d = scenario.defaults;
  const size_t n = scenario.waypoints.size();
  if (
    !d.auto_pass_speed || !resolved.pass_through || d.lookahead_waypoints <= 0 ||
    current_index >= n) {
    return resolved.terminal_velocity;
  }
  size_t index = current_index;
  for (int k = 0; k < d.lookahead_waypoints; ++k) {
    if (index + 1 >= n) {
      if (!scenario.loop) {
        // シナリオの末尾が最終の終点。その経由点の終端速度を目標にする
        return resolveTestWaypoint(scenario, scenario.waypoints.at(index)).terminal_velocity;
      }
      index = 0;
    } else {
      ++index;
    }
    const auto next = resolveTestWaypoint(scenario, scenario.waypoints.at(index));
    if (!next.pass_through) {
      return next.terminal_velocity;
    }
  }
  // 先読みの個数で打ち切った。その先の速度は planner と CM4 が経路の形と機体性能から決める
  return resolved.max_velocity;
}

auto hasPassedWaypoint(
  const Point & pos, const Point & wp, const Point & prev_wp, double passed_radius) -> bool
{
  if (passed_radius <= 0.0) {
    return false;
  }
  const Vector2 incoming = wp - prev_wp;
  const double incoming_norm = incoming.norm();
  if (incoming_norm < 1e-6) {
    return false;
  }
  const Vector2 offset = pos - wp;
  return offset.norm() < passed_radius && offset.dot(incoming / incoming_norm) > 0.0;
}

auto loadTestPlannerConfigFromFile(
  const std::string & path, TestPlannerConfig & out, std::string * error_out) -> bool
{
  try {
    YAML::Node root = YAML::LoadFile(path);
    if (!root || !root.IsMap()) {
      if (error_out) {
        *error_out = "設定ファイルのルートがマップではありません";
      }
      return false;
    }

    TestPlannerConfig parsed;
    if (root["robot_id"]) {
      parsed.robot_id = root["robot_id"].as<uint8_t>();
    }

    TestDefaultsConfig global_defaults;
    parseDefaults(root["defaults"], global_defaults);

    TestAvoidanceConfig global_avoidance;
    parseAvoidance(root["avoidance"], global_avoidance);

    const auto & scenarios_node = root["scenarios"];
    if (!scenarios_node || !scenarios_node.IsMap() || scenarios_node.size() == 0) {
      if (error_out) {
        *error_out = "設定に scenarios がありません";
      }
      return false;
    }

    for (const auto & entry : scenarios_node) {
      const std::string name = entry.first.as<std::string>();
      const YAML::Node & s = entry.second;
      if (!s || !s.IsMap()) {
        if (error_out) {
          *error_out = "シナリオ '" + name + "' の定義がマップではありません";
        }
        return false;
      }
      TestScenarioConfig scenario;
      scenario.name = name;
      scenario.defaults = global_defaults;
      scenario.avoidance = global_avoidance;
      if (s["description"]) {
        scenario.description = s["description"].as<std::string>();
      }
      if (s["robot_id"]) {
        scenario.robot_id = s["robot_id"].as<uint8_t>();
      }
      if (s["loop"]) {
        scenario.loop = s["loop"].as<bool>();
      }
      parseDefaults(s["defaults"], scenario.defaults);
      if (
        scenario.defaults.abort_on_waypoint_timeout &&
        !(std::isfinite(scenario.defaults.waypoint_timeout_sec) &&
          scenario.defaults.waypoint_timeout_sec > 0.0)) {
        if (error_out) {
          *error_out =
            name + ": abort_on_waypoint_timeout には正の有限の waypoint_timeout_sec が必要です";
        }
        return false;
      }
      parseAvoidance(s["avoidance"], scenario.avoidance);
      parseWaypoints(s["waypoints"], scenario.waypoints);
      parsed.scenarios.emplace(name, std::move(scenario));
    }

    if (root["active_scenario"]) {
      const std::string requested = root["active_scenario"].as<std::string>();
      if (parsed.scenarios.contains(requested)) {
        parsed.active_scenario = requested;
      } else {
        if (error_out) {
          *error_out = "active_scenario '" + requested + "' が scenarios に存在しません";
        }
        return false;
      }
    } else {
      parsed.active_scenario = parsed.scenarios.begin()->first;
    }

    out = std::move(parsed);
    return true;
  } catch (const YAML::Exception & e) {
    if (error_out) {
      *error_out = std::string("YAML エラー: ") + e.what();
    }
    return false;
  }
}

auto TestArrivalTracker::update(
  double now_sec, double distance, double speed, const ResolvedWaypoint & wp,
  double speed_threshold, double hold_sec) -> bool
{
  if (wp.pass_through) {
    hold_start_sec_.reset();
    return distance < wp.arrival_radius;
  }

  if (distance < wp.arrival_radius && speed < speed_threshold) {
    if (!hold_start_sec_.has_value()) {
      hold_start_sec_ = now_sec;
    }
    if (hold_sec <= 0.0 || (now_sec - *hold_start_sec_) >= hold_sec) {
      hold_start_sec_.reset();
      return true;
    }
    return false;
  }

  hold_start_sec_.reset();
  return false;
}

TestSession::TestSession(WorldModelWrapper::SharedPtr & world_model, rclcpp::Node & node)
: SessionBase("test", world_model), topics_interface(node.get_node_topics_interface())
{
  // 環境変数 CRANE_TEST_PLANNER_CONFIG があれば、共有の test_planner.yaml の代わりに
  // そのファイルを読む（走行ベンチ用の別設定。reload もこのファイルを読み直す）。
  if (
    const char * override_path = std::getenv("CRANE_TEST_PLANNER_CONFIG");
    override_path && override_path[0] != '\0') {
    config_file_path = override_path;
  } else {
    config_file_path = crane::resolve_package_path("crane_sessions", "test_planner.yaml").string();
  }
  if (!loadConfigFromFile(config_file_path, false)) {
    RCLCPP_WARN(logger(), "設定の読込に失敗: %s", config_file_path.c_str());
  }
  reload_sub = rclcpp::create_subscription<std_msgs::msg::Empty>(
    topics_interface, "/test_planner/reload", rclcpp::QoS(1),
    [this](std_msgs::msg::Empty::ConstSharedPtr) { reload_requested = true; });
  scenario_sub = rclcpp::create_subscription<std_msgs::msg::String>(
    topics_interface, "/test_planner/scenario", rclcpp::QoS(1),
    [this](std_msgs::msg::String::ConstSharedPtr msg) { requested_scenario_ = msg->data; });
}

auto TestSession::resetProgress() -> void
{
  if (progress_ == Progress::TimedOut && command) {
    // 再利用する指令から中断時の停止理由だけを消し、他の計画理由は引き継ぐ。
    std::erase_if(command->getEditableMsg().planning_factors, [](const auto & factor) {
      return factor.name == "CommandAction" && factor.value == "STOP_HERE";
    });
  }
  current_index = 0;
  progress_ = Progress::Running;
  sleep_until.reset();
  last_sleep_log_time_.reset();
  arrival_tracker_.reset();
  waypoint_started_at_.reset();
}

auto TestSession::selectScenario(const std::string & name) -> bool
{
  const auto it = config_.scenarios.find(name);
  if (it == config_.scenarios.end()) {
    RCLCPP_WARN(logger(), "未知のシナリオ名です: '%s'", name.c_str());
    return false;
  }
  active_scenario_name_ = name;
  active_scenario_ = &it->second;
  target_robot_id = active_scenario_->robot_id.value_or(config_.robot_id);
  resetProgress();

  RCLCPP_INFO(
    logger(), "シナリオ切替: name='%s' (%s), robot_id=%u, waypoints=%zu, loop=%s",
    active_scenario_name_.c_str(), active_scenario_->description.c_str(), target_robot_id,
    active_scenario_->waypoints.size(), active_scenario_->loop ? "true" : "false");
  if (active_scenario_->waypoints.empty()) {
    RCLCPP_WARN(logger(), "シナリオ '%s' に経由点がありません", active_scenario_name_.c_str());
  } else {
    logCurrentWaypoint("Start");
  }
  return true;
}

auto TestSession::loadConfigFromFile(const std::string & path, bool preserve_scenario) -> bool
{
  TestPlannerConfig loaded;
  std::string error;
  if (!loadTestPlannerConfigFromFile(path, loaded, &error)) {
    RCLCPP_ERROR(logger(), "設定読込失敗 (%s): %s", path.c_str(), error.c_str());
    return false;
  }
  const std::string prev_name = active_scenario_name_;
  config_ = std::move(loaded);

  const std::string next_name =
    (preserve_scenario && !prev_name.empty() && config_.scenarios.contains(prev_name))
      ? prev_name
      : config_.active_scenario;
  return selectScenario(next_name);
}

auto TestSession::logCurrentWaypoint(const char * prefix) const -> void
{
  if (!active_scenario_ || current_index >= active_scenario_->waypoints.size()) {
    return;
  }
  const auto & wp = active_scenario_->waypoints.at(current_index);
  const auto resolved = resolveTestWaypoint(*active_scenario_, wp);
  RCLCPP_INFO(
    logger(),
    "%s [%s] wp[%zu/%zu]: pos=(%.2f, %.2f), mode=%s, v_max=%.2f, a_max=%.2f, v_term=%.2f, "
    "tol=%.3f, r_arr=%.3f, dwell=%.2f",
    prefix, active_scenario_name_.c_str(), current_index, active_scenario_->waypoints.size(),
    wp.pos.x(), wp.pos.y(), resolved.pass_through ? "pass" : "stop", resolved.max_velocity,
    resolved.max_acceleration, resolved.terminal_velocity, resolved.position_tolerance,
    resolved.arrival_radius, resolved.dwell_sec);
}

auto TestSession::advanceWaypoint(const rclcpp::Time &) -> void
{
  if (!active_scenario_ || active_scenario_->waypoints.empty()) {
    return;
  }
  const size_t next_index = current_index + 1;
  if (next_index >= active_scenario_->waypoints.size()) {
    if (!active_scenario_->loop) {
      progress_ = Progress::Finished;
      RCLCPP_INFO(
        logger(), "シナリオ '%s' の最終経由点を処理しました。停止を維持します。",
        active_scenario_name_.c_str());
      return;
    }
    current_index = 0;
  } else {
    current_index = next_index;
  }
  arrival_tracker_.reset();
  waypoint_started_at_.reset();
  logCurrentWaypoint("Next");
}

auto TestSession::applyWaypointCommand(
  crane::PositionCommandWrapper & cmd, const TestScenarioConfig & scenario, const TestWaypoint & wp,
  const ResolvedWaypoint & resolved, const std::vector<Point> & lookahead) -> void
{
  auto & msg = cmd.getEditableMsg();
  msg.local_planner_config.disable_collision_avoidance =
    scenario.avoidance.disable_collision_avoidance;
  msg.local_planner_config.disable_goal_area_avoidance =
    scenario.avoidance.disable_goal_area_avoidance;
  msg.local_planner_config.disable_ball_avoidance = scenario.avoidance.disable_ball_avoidance;
  msg.local_planner_config.disable_placement_avoidance =
    scenario.avoidance.disable_placement_avoidance;
  msg.local_planner_config.disable_field_boundary = scenario.avoidance.disable_field_boundary;

  cmd.clearMaxVelocityFactors()
    .clearMaxAccelerationFactors()
    .setMaxVelocity("TestSession::applyWaypointCommand", resolved.max_velocity)
    .setMaxAcceleration("TestSession::applyWaypointCommand", resolved.max_acceleration)
    .setTerminalVelocity(resolved.terminal_velocity)
    .setTargetPosition(wp.pos, resolved.position_tolerance)
    // command は周期をまたいで使い回される。stopHere() が setOmegaLimit(0) するので、戻さないと
    // 最初の停止以降は回転の上限が 0 のままになり、向きの保持が効かず走行のたびに向きがずれていく
    .setOmegaLimit(kDefaultOmegaLimit);
  // 先読み頂点は入力側の path_vertex_x/y（path_valid=false）に載せる。planner が経路の延長に使う。
  // msg の形を変えないのは、既存の bag を読めるままにするため
  if (!msg.position_target_mode.empty()) {
    auto & pm = msg.position_target_mode.front();
    pm.path_valid = false;
    pm.path_vertex_x.clear();
    pm.path_vertex_y.clear();
    pm.path_vertex_tolerance.clear();
    for (const auto & p : lookahead) {
      pm.path_vertex_x.push_back(static_cast<float>(p.x()));
      pm.path_vertex_y.push_back(static_cast<float>(p.y()));
    }
  }
  if (wp.theta.has_value()) {
    cmd.setTargetTheta(*wp.theta);
  }
}

std::pair<SessionBase::Status, std::vector<crane_msgs::msg::RobotCommand>>
TestSession::calculatePositionCommand(const std::vector<RobotIdentifier> & robots)
{
  std::vector<crane_msgs::msg::RobotCommand> robot_commands;
  // 切替・再読込は機体がいなくても受け付ける。対象の番号を直せば試験に戻れるようにするため
  // リロード要求に対応
  if (reload_requested) {
    loadConfigFromFile(config_file_path, true);
    reload_requested = false;
  }

  // シナリオ切替要求に対応
  if (requested_scenario_.has_value()) {
    selectScenario(*requested_scenario_);
    requested_scenario_.reset();
  }

  if (robots.empty()) {
    // 機体が見えていない時間を、到着後の連続滞留に数えない
    arrival_tracker_.reset();
    const auto now = rclcpp::Clock().now();
    if (!last_no_target_log_time_ || crane::isTimeout(*last_no_target_log_time_, 1.0, now)) {
      RCLCPP_WARN(
        logger(), "対象の機体 %u が使えないため、試験を待機しています（ほかの機体は走らせません）",
        target_robot_id);
      last_no_target_log_time_ = now;
    }
    return {SessionBase::Status::RUNNING, robot_commands};
  }

  const auto robot_id = robots[0];
  if (!command || command->getMsg().robot_id != robot_id.id) {
    command =
      std::make_shared<crane::PositionCommandWrapper>("test_tactic", robot_id.id, world_model);
  }

  // 先読み頂点は毎周期作り直す。stopHere() の指令に古い先読みが残らないようにする
  if (!command->getMsg().position_target_mode.empty()) {
    auto & pm = command->getEditableMsg().position_target_mode.front();
    pm.path_vertex_x.clear();
    pm.path_vertex_y.clear();
    pm.path_vertex_tolerance.clear();
  }

  // 対象が切り替わった直後は、割り当て直されるまで前の機体を止める
  if (robot_id.id != target_robot_id) {
    command->setTerminalVelocity(0.0);
    command->stopHere();
    robot_commands.emplace_back(command->getMsg());
    return {SessionBase::Status::RUNNING, robot_commands};
  }

  // 有効なシナリオ・経由点が無い場合、または非ループ完了時は安全に停止維持
  if (!active_scenario_ || active_scenario_->waypoints.empty() || progress_ != Progress::Running) {
    if (progress_ == Progress::TimedOut) {
      command->setTerminalVelocity(0.0);
    }
    command->stopHere();
    robot_commands.emplace_back(command->getMsg());
    return {SessionBase::Status::RUNNING, robot_commands};
  }

  const auto robot = world_model->getOurRobot(robot_id.id);
  if (!robot) {
    command->stopHere();
    robot_commands.emplace_back(command->getMsg());
    return {SessionBase::Status::RUNNING, robot_commands};
  }

  const auto now = rclcpp::Clock().now();

  // 待機時間経過後、次のウェイポイントに遷移
  if (sleep_until.has_value()) {
    const double remaining_sec = crane::getElapsedSec(now, *sleep_until);
    if (remaining_sec > 0.1) {
      if (!last_sleep_log_time_.has_value() || crane::isTimeout(*last_sleep_log_time_, 1.0, now)) {
        RCLCPP_INFO(logger(), "Sleeping... remaining: %.1f sec", remaining_sec);
        last_sleep_log_time_ = now;
      }
    }

    if (now >= *sleep_until) {
      sleep_until.reset();
      last_sleep_log_time_.reset();
      advanceWaypoint(now);
      if (progress_ == Progress::Finished) {
        command->stopHere();
        robot_commands.emplace_back(command->getMsg());
        return {SessionBase::Status::RUNNING, robot_commands};
      }
    } else {
      // 待機中は厳密に速度0（現在位置を目標にして停止）を送る。
      // 目標付近で微小な速度指令が残ると Atlas の操舵巻き戻しが働かない。
      command->stopHere();
      robot_commands.emplace_back(command->getMsg());
      return {SessionBase::Status::RUNNING, robot_commands};
    }
  }

  const auto & defaults = active_scenario_->defaults;
  const auto lookaheadFor = [&](size_t index, const ResolvedWaypoint & r) {
    return r.pass_through
             ? collectLookaheadWaypoints(
                 *active_scenario_, index, static_cast<size_t>(defaults.lookahead_waypoints))
             : std::vector<Point>{};
  };

  const auto & wp = active_scenario_->waypoints.at(current_index);
  auto resolved = resolveTestWaypoint(*active_scenario_, wp);
  resolved.terminal_velocity =
    resolvePassThroughTerminalVelocity(*active_scenario_, current_index, resolved);

  // 到着判定は、ビジョンの遅れぶんだけ先へ外挿した位置で行う
  const Point robot_pos = robot->pose.pos;
  const Point judged_pos(
    robot_pos.x() + robot->vel.linear.x() * defaults.arrival_latency_sec,
    robot_pos.y() + robot->vel.linear.y() * defaults.arrival_latency_sec);
  const double distance = (wp.pos - judged_pos).norm();
  const double current_speed = robot->vel.linear.norm();

  // pass_through の頂点を越えた場合も通過済みにする（角を内側に切って到着半径に入らない場合）
  const size_t prev_index =
    current_index == 0 ? active_scenario_->waypoints.size() - 1 : current_index - 1;
  const bool passed =
    resolved.pass_through &&
    hasPassedWaypoint(
      judged_pos, wp.pos, active_scenario_->waypoints.at(prev_index).pos, defaults.passed_radius);

  if (!waypoint_started_at_.has_value()) {
    waypoint_started_at_ = now;
  }
  const bool reached = arrival_tracker_.update(
                         now.seconds(), distance, current_speed, resolved,
                         defaults.arrival_speed_threshold, defaults.arrival_hold_sec) ||
                       passed;
  const bool timed_out =
    !reached && defaults.waypoint_timeout_sec > 0.0 &&
    crane::getElapsedSec(*waypoint_started_at_, now) > defaults.waypoint_timeout_sec;
  if (timed_out) {
    RCLCPP_WARN(
      logger(), "[%s] waypoint[%zu] 未到達: 距離 %.3f m, 速度 %.2f m/s, 期限 %.1f s。%s",
      active_scenario_name_.c_str(), current_index, distance, current_speed,
      defaults.waypoint_timeout_sec,
      defaults.abort_on_waypoint_timeout ? "中断し停止を維持します" : "スキップします");
    if (defaults.abort_on_waypoint_timeout) {
      progress_ = Progress::TimedOut;
      // 周期冒頭で先読みを消去済み。次の走行指令を組み立てず、最初の停止指令から終端速度を消す。
      command->setTerminalVelocity(0.0).stopHere();
      robot_commands.emplace_back(command->getMsg());
      return {SessionBase::Status::RUNNING, robot_commands};
    }
  }

  applyWaypointCommand(
    *command, *active_scenario_, wp, resolved, lookaheadFor(current_index, resolved));

  if (reached || timed_out) {
    if (resolved.pass_through) {
      if (reached) {
        RCLCPP_INFO(
          logger(), "Passed waypoint[%zu] (dist=%.3f m, speed=%.2f m/s)", current_index, distance,
          current_speed);
      }
      advanceWaypoint(now);
      if (progress_ == Progress::Finished) {
        command->stopHere();
      } else {
        const auto & next_wp = active_scenario_->waypoints.at(current_index);
        const auto next_resolved = resolveTestWaypoint(*active_scenario_, next_wp);
        applyWaypointCommand(
          *command, *active_scenario_, next_wp, next_resolved,
          lookaheadFor(current_index, next_resolved));
      }
    } else {
      if (reached) {
        RCLCPP_INFO(
          logger(), "Arrived at waypoint[%zu], sleeping for %.2f sec", current_index,
          resolved.dwell_sec);
      }
      sleep_until = now + rclcpp::Duration::from_seconds(resolved.dwell_sec);
      last_sleep_log_time_.reset();
      command->stopHere();
    }
  }

  robot_commands.emplace_back(command->getMsg());
  return {SessionBase::Status::RUNNING, robot_commands};
}
}  // namespace crane
