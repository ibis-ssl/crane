// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "crane_local_planner/visibility_graph_planner.hpp"

#include <algorithm>
#include <cmath>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_msg_wrappers/command_wrapper_base.hpp>
#include <crane_msg_wrappers/play_situation_wrapper.hpp>
#include <crane_msgs/msg/play_situation.hpp>
#include <crane_utils/parameter.hpp>
#include <optional>
#include <robocup_ssl_msgs/msg/referee.hpp>
#include <string>

namespace crane
{
namespace
{
// 先読み頂点を経路へ足すときの最小区間長 [m]（経路パケットの 5 cm 未満の区間は無効になる）
constexpr double kMinLookaheadSegment = 0.05;

auto expandedPenaltyAreaForAvoidance(const Box & source, const Point & goal_center, double offset)
  -> Box
{
  constexpr double FAR = 20.0;
  Box result = source;
  result.min_corner().y() -= offset;
  result.max_corner().y() += offset;
  if (goal_center.x() < 0.0) {
    // 負側のゴール: フィールド外側（ゴール裏）は -x 方向。
    // ゴール裏側を -FAR まで拡張し、ゴールの後ろを通り抜ける迂回経路を塞ぐ。
    result.min_corner().x() = -FAR;
    result.max_corner().x() += offset;
  } else {
    // 正側のゴール: フィールド外側（ゴール裏）は +x 方向。
    result.min_corner().x() -= offset;
    result.max_corner().x() = FAR;
  }
  return result;
}
}  // namespace

VisibilityGraphPlanner::VisibilityGraphPlanner(rclcpp::Node & node)
: LocalPlannerBase("visibility_graph_planner", node)
{
  crane::get_or_declare_parameter(node, "max_vel", max_velocity_);
  crane::get_or_declare_parameter(node, "stop_state_max_velocity", stop_state_max_velocity_);
  crane::get_or_declare_parameter(node, "field_boundary_offset", field_boundary_offset_);
  crane::get_or_declare_parameter(node, "penalty_area_offset", penalty_area_offset_);
  crane::get_or_declare_parameter(node, "penalty_area_offset_stop", penalty_area_offset_stop_);
  crane::get_or_declare_parameter(node, "penalty_area_reaction_time", penalty_area_reaction_time_);

  crane::get_or_declare_parameter(node, "crash_speed_limit", crash_avoidance_.speed_limit);
  crane::get_or_declare_parameter(node, "crash_safety_margin", crash_avoidance_.safety_margin);
  crane::get_or_declare_parameter(node, "crash_avoidance_distance", crash_avoidance_.distance);
  crane::get_or_declare_parameter(
    node, "crash_avoidance_decel_distance", crash_avoidance_.decel_distance);
  if (crash_avoidance_.distance <= crash_avoidance_.decel_distance) {
    RCLCPP_ERROR(
      node.get_logger(),
      "crash_avoidance_distance (%.2f) は crash_avoidance_decel_distance (%.2f) より"
      "大きくしてください。既定値に戻します",
      crash_avoidance_.distance, crash_avoidance_.decel_distance);
    const visibility_graph::CrashAvoidanceConfig defaults;
    crash_avoidance_.distance = defaults.distance;
    crash_avoidance_.decel_distance = defaults.decel_distance;
  }

  crane::get_or_declare_parameter(node, "visibility_graph.prediction_horizon", prediction_horizon_);
  crane::get_or_declare_parameter(node, "visibility_graph.safety_margin", safety_margin_);
  crane::get_or_declare_parameter(node, "visibility_graph.lookahead_distance", lookahead_distance_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.min_subgoal_distance", min_subgoal_distance_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.escape_release_margin", escape_release_margin_);
  crane::get_or_declare_parameter(node, "visibility_graph.escape_clearance", escape_clearance_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.replan_cross_track_distance", replan_cross_track_distance_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.route_switch_improvement_ratio", route_switch_improvement_ratio_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.goal_change_threshold", goal_change_threshold_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.full_replan_interval", full_replan_interval_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.latency_compensation_time", latency_compensation_time_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.lateral_acceleration", lateral_acceleration_);
  crane::get_or_declare_parameter(node, "visibility_graph.corner_tolerance", corner_tolerance_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.enable_corner_speed_limit", enable_corner_speed_limit_);
  crane::get_or_declare_parameter(
    node, "visibility_graph.enable_path_packets", enable_path_packets_);

  int circle_samples = crane::get_or_declare_parameter(node, "visibility_graph.circle_samples", 12);
  int capsule_end_samples =
    crane::get_or_declare_parameter(node, "visibility_graph.capsule_end_samples", 6);
  visibility_graph_.configure({circle_samples, capsule_end_samples, 1e-3});
}

auto VisibilityGraphPlanner::buildObstacles(
  uint8_t robot_id, const crane_msgs::msg::RobotCommand & command) const
  -> std::vector<visibility_graph::Obstacle>
{
  // 味方と敵のロボットの障害物設定 移動速度に応じて
  std::vector<visibility_graph::Obstacle> obstacles;
  const auto ego = world_model->getOurRobot(robot_id);
  const Vector2 ego_velocity(command.current_velocity.x, command.current_velocity.y);
  if (!command.local_planner_config.disable_collision_avoidance) {
    auto append_robot = [&](const auto & robot) {
      if (!robot->available() || robot == ego) {
        return;
      }
      obstacles.push_back(
        visibility_graph::makePredictedRobotObstacle(
          ego_velocity, ego->geometry().radius, robot->pose.pos, robot->vel.linear,
          robot->geometry().radius, prediction_horizon_, safety_margin_));
    };
    for (const auto & robot : world_model->ours().robots) {
      append_robot(robot);
    }
    for (const auto & robot : world_model->theirs().robots) {
      append_robot(robot);
    }
  }

  for (const auto & area : penaltyAreasToAvoid(command)) {
    obstacles.push_back(visibility_graph::Obstacle::makeBox(area));
  }

  // シチュエーションに応じたボールの障害物設定
  if (!command.local_planner_config.disable_ball_avoidance) {
    double radius = 0.2;
    switch (world_model->getMsg().play_situation.command.value) {
      case crane_msgs::msg::PlaySituation::THEIR_DIRECT_FREE:
        radius = 0.7;
        break;
      case crane_msgs::msg::PlaySituation::STOP:
      case crane_msgs::msg::PlaySituation::STOP_PRE_OUR_KICKOFF_PREPARATION:
      case crane_msgs::msg::PlaySituation::STOP_PRE_THEIR_KICKOFF_PREPARATION:
      case crane_msgs::msg::PlaySituation::STOP_PRE_OUR_PENALTY_PREPARATION:
      case crane_msgs::msg::PlaySituation::STOP_PRE_THEIR_PENALTY_PREPARATION:
      case crane_msgs::msg::PlaySituation::STOP_PRE_OUR_DIRECT_FREE:
      case crane_msgs::msg::PlaySituation::STOP_PRE_THEIR_DIRECT_FREE:
      case crane_msgs::msg::PlaySituation::STOP_PRE_FORCE_START:
      case crane_msgs::msg::PlaySituation::OUR_KICKOFF_PREPARATION:
      case crane_msgs::msg::PlaySituation::THEIR_KICKOFF_PREPARATION:
        radius = 0.5;
        break;
      default:
        break;
    }
    obstacles.push_back(visibility_graph::Obstacle::makeCircle(world_model->ball().pos, radius));
  }

  // ボールと、配置先の間の障害物設定（ボール配置時のみ）
  if (
    !command.local_planner_config.disable_placement_avoidance &&
    world_model->getBallPlacementTarget().has_value()) {
    if (const auto placement = world_model->getBallPlacementArea(); placement.has_value()) {
      obstacles.push_back(visibility_graph::Obstacle::makeCapsule(*placement));
    }
  }

  // フィールドの外を障害物として設定
  if (!command.local_planner_config.disable_field_boundary) {
    const double half_width = world_model->fieldSize().x() / 2.0 + field_boundary_offset_;
    const double half_height = world_model->fieldSize().y() / 2.0 + field_boundary_offset_;
    constexpr double FAR = 20.0;
    obstacles.push_back(
      visibility_graph::Obstacle::makeBox(Box(Point(-FAR, half_height), Point(FAR, FAR))));
    obstacles.push_back(
      visibility_graph::Obstacle::makeBox(Box(Point(-FAR, -FAR), Point(FAR, -half_height))));
    obstacles.push_back(
      visibility_graph::Obstacle::makeBox(Box(Point(half_width, -FAR), Point(FAR, FAR))));
    obstacles.push_back(
      visibility_graph::Obstacle::makeBox(Box(Point(-FAR, -FAR), Point(-half_width, FAR))));
  }
  return obstacles;
}

auto VisibilityGraphPlanner::selectPath(
  uint8_t robot_id, const Point & current, const Point & planning_pos, const Point & goal,
  const std::vector<visibility_graph::Obstacle> & obstacles) -> std::vector<Point>
{
  // 移動ロボットの障害物回避を最優先。
  // 退避中は境界から escape_release_margin_ だけ外側へ出るまで退避を続け、
  // 境界すれすれで「退避→復帰→退避」を毎周期繰り返さないようにする
  auto & state = path_states_.at(robot_id);
  const double inside_margin = state.escaping ? escape_release_margin_ : 0.0;
  if (
    const auto escape = visibility_graph_.nearestDynamicEscape(
      current, obstacles, inside_margin, escape_clearance_)) {
    state.escaping = true;
    state.path = {current, *escape};
    state.goal = goal;
    state.valid = false;
    state.leading_projection = false;
    return state.path;
  }
  state.escaping = false;
  state.leading_projection = false;

  // 保持経路を保存する。射影点（頂点 1）は、削っても始点から次の頂点まで見通せる場合に限り削る。
  // 射影点経由でしか障害物を避けられない経路から射影点を削ると、次周期に迂回区間を失う。
  // leading_projection は「保持経路の頂点 1 が射影点か」を表し、保存経路から削ったかとは独立
  auto storeRetained = [&](const std::vector<Point> & kept) {
    const auto without_projection = visibility_graph::removeProjectionPoint(kept, state.path);
    const bool has_projection = without_projection.size() != kept.size();
    state.leading_projection = has_projection;
    state.path = (has_projection && !visibility_graph_.isPathVisible(
                                      {without_projection[0], without_projection[1]}, obstacles))
                   ? kept
                   : without_projection;
  };

  std::vector<Point> retained;
  if (state.valid && (goal - state.goal).norm() <= goal_change_threshold_) {
    const double cross_track_distance = visibility_graph::distanceToPath(current, state.path);
    // 経路の刈り込み・通過済み頂点除去は遅延外挿位置で行う
    // （ただし始点は実位置 current に戻し可視性を検証する）
    retained = visibility_graph::trimPathFromCurrent(planning_pos, state.path);
    if (!retained.empty()) {
      retained.front() = current;
      retained.back() = goal;
    }

    if (
      retained.size() < 2 || cross_track_distance > replan_cross_track_distance_ ||
      !visibility_graph_.isPathVisible(retained, obstacles)) {
      retained.clear();
    }
  }

  // 保持経路が安全な間は高コストな全グラフ再計算を周期的に限定する。ただし、
  // 障害物が直線経路から退いた場合は即座に最短の直線へ戻す。

  const std::vector<Point> direct_path{current, goal};
  // 目標が現在位置と同じ（その場で停止）でも、禁止域の中なら外へ出す経路を探す
  const bool inside_static = visibility_graph::isInsideStaticObstacle(current, obstacles);
  if (inside_static) {
    retained.clear();
  }
  const bool direct_path_visible =
    !inside_static && visibility_graph_.isPathVisible(direct_path, obstacles);
  const auto now = std::chrono::steady_clock::now();
  const bool full_replan_due = now >= state.next_full_replan;
  const auto action =
    visibility_graph::decideReplanAction(!retained.empty(), direct_path_visible, full_replan_due);

  if (action == visibility_graph::ReplanAction::USE_DIRECT_PATH) {
    state.path = direct_path;
    state.goal = goal;
    state.valid = true;
    return state.path;
  }

  if (action == visibility_graph::ReplanAction::REUSE_RETAINED_PATH) {
    storeRetained(retained);
    state.goal = goal;
    state.valid = true;
    return retained;
  }

  const auto new_path = visibility_graph_.plan(current, goal, obstacles);
  const double stagger = 0.02 * static_cast<double>(robot_id);
  state.next_full_replan =
    now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(std::max(0.0, full_replan_interval_) + stagger));

  std::vector<Point> selected;
  bool selected_retained = false;
  if (!retained.empty() && new_path.has_value()) {
    // 経路の切り替えは、保持経路よりも新しい経路が十分に短い場合のみ行う。
    const double retained_length = visibility_graph::pathLength(retained);
    const double new_length = visibility_graph::pathLength(*new_path);
    selected_retained = !(new_length < retained_length * (1.0 - route_switch_improvement_ratio_));
    selected = selected_retained ? retained : *new_path;
  } else if (!retained.empty()) {
    selected = retained;
    selected_retained = true;
  } else if (new_path.has_value()) {
    selected = *new_path;
  } else {
    selected = {current, current};
  }

  if (selected_retained) {
    storeRetained(selected);
  } else {
    state.path = selected;
  }
  state.goal = goal;
  state.valid = selected.size() >= 2;
  return selected;
}

auto VisibilityGraphPlanner::penaltyAreasToAvoid(
  const crane_msgs::msg::RobotCommand & command) const -> std::vector<Box>
{
  // 自陣側は STOP のときだけ余白を広げる。相手側は、ボールが動き出すまで 0.2 m 以上離れる
  // 規則（SSL Rule 5.2.4）があるので、STOP に加えてセットプレー中も広げる。
  if (
    command.local_planner_config.disable_goal_area_avoidance ||
    world_model->getMsg().play_situation.command.value == crane_msgs::msg::PlaySituation::HALT) {
    return {};
  }
  const bool stop = world_model->getMsg().play_situation.referee_raw.command.value ==
                    robocup_ssl_msgs::msg::RefereeCommand::STOP;
  const bool set_play =
    needsExpandedPenaltyAreaOffset(world_model->getMsg().play_situation.command.value);
  const double our_offset = stop ? penalty_area_offset_stop_ : penalty_area_offset_;
  const double their_offset = (stop || set_play) ? penalty_area_offset_stop_ : penalty_area_offset_;
  return {
    expandedPenaltyAreaForAvoidance(
      world_model->getOurPenaltyArea(), world_model->getOurGoalCenter(), our_offset),
    expandedPenaltyAreaForAvoidance(
      world_model->getTheirPenaltyArea(), world_model->getTheirGoalCenter(), their_offset)};
}

auto VisibilityGraphPlanner::addPenaltyAreaApproachFactor(
  crane_msgs::msg::RobotCommand & command, const Point & current, double deceleration) const -> void
{
  if (penalty_area_reaction_time_ <= 0.0) {
    return;
  }
  const Vector2 velocity(command.current_velocity.x, command.current_velocity.y);
  double limit = max_velocity_;
  for (const auto & area : penaltyAreasToAvoid(command)) {
    limit = visibility_graph::boxApproachSpeedLimit(
      current, velocity, area, deceleration, penalty_area_reaction_time_, limit);
  }
  if (limit < max_velocity_) {
    addMaxVelocityFactor(command, "VisibilityGraphPlanner ペナルティエリアへの接近速度制限", limit);
  }
}

auto VisibilityGraphPlanner::addCrashAvoidanceFactor(
  crane_msgs::msg::RobotCommand & command, const Point & current, const Vector2 & direction,
  double max_velocity) const -> void
{
  if (command.local_planner_config.disable_crash_avoidance) {
    return;
  }
  double limit = max_velocity;
  std::optional<uint8_t> nearest_enemy;
  for (const auto & enemy : world_model->theirs().robotsWhere().available().get()) {
    const double candidate = visibility_graph::crashAvoidanceSpeedLimit(
      current, direction, enemy->pose.pos, enemy->vel.linear, max_velocity, crash_avoidance_);
    if (candidate < limit) {
      limit = candidate;
      nearest_enemy = enemy->id;
    }
  }
  if (nearest_enemy) {
    addMaxVelocityFactor(command, "VisibilityGraphPlanner 敵への接近速度制限", limit);
    addOrUpdatePlanningFactor(
      command, "CrashAvoidance",
      "robot" + std::to_string(*nearest_enemy) + ":" + formatPlanningDouble(limit));
  }
}

auto VisibilityGraphPlanner::planSingleRobot(const crane_msgs::msg::RobotCommand & command)
  -> crane_msgs::msg::RobotCommand
{
  crane_msgs::msg::RobotCommand result = command;
  result.control_mode = crane_msgs::msg::RobotCommand::POSITION_TARGET_MODE;
  if (result.position_target_mode.empty()) {
    result.position_target_mode.emplace_back();
  }
  if (command.position_target_mode.empty() || command.robot_id >= path_states_.size()) {
    auto & output = result.position_target_mode.front();
    output.target_x = command.current_pose.x;
    output.target_y = command.current_pose.y;
    output.terminal_velocity_x = 0.0;
    output.terminal_velocity_y = 0.0;
    output.speed_limit_at_target = 0.0;
    return result;
  }

  const Point current(command.current_pose.x, command.current_pose.y);
  const auto & input = command.position_target_mode.front();
  Point goal(input.target_x, input.target_y);
  if (!current.allFinite()) {
    // 現在位置が分からないと、止まる位置も経路も決められない。車輪を止める
    result.stop_flag = true;
    auto & output = result.position_target_mode.front();
    output.target_x = 0.0;
    output.target_y = 0.0;
    output.terminal_velocity_x = 0.0;
    output.terminal_velocity_y = 0.0;
    output.speed_limit_at_target = 0.0;
    output.path_valid = false;
    path_states_.at(command.robot_id).valid = false;
    addOrUpdatePlanningFactor(result, "VisibilityGraphStatus", "NAN_CURRENT");
    return result;
  }
  const bool goal_is_finite = goal.allFinite();
  if (!goal_is_finite) {
    goal = current;
  }
  if (!command.local_planner_config.disable_field_boundary) {
    const double half_width = world_model->fieldSize().x() / 2.0 + field_boundary_offset_;
    const double half_height = world_model->fieldSize().y() / 2.0 + field_boundary_offset_;
    goal = visibility_graph::clampInsideFieldBoundary(goal, half_width, half_height);
  }
  auto obstacles = buildObstacles(command.robot_id, command);
  Point planning_pos = current;
  if (
    latency_compensation_time_ > 0.0 && std::isfinite(command.current_velocity.x) &&
    std::isfinite(command.current_velocity.y)) {
    const Point extrapolated =
      current +
      Vector2(command.current_velocity.x, command.current_velocity.y) * latency_compensation_time_;
    if (!visibility_graph_.nearestDynamicEscape(extrapolated, obstacles, 0.0, 0.0).has_value()) {
      planning_pos = extrapolated;
    }
  }
  auto base_path = selectPath(command.robot_id, current, planning_pos, goal, obstacles);
  // 経路追従パケットを送るときだけ、目標の後に続く頂点（先読み）を経路の末尾に足す。
  // 入力側の path_vertex_x/y（path_valid=false）が先読み頂点。足すのは selectPath の戻り値の
  // コピーだけで、path_states_ に保持された経路には連結しない（毎周期二重に連結されるのを避ける）
  if (enable_path_packets_ && !input.path_valid) {
    const size_t count = std::min(input.path_vertex_x.size(), input.path_vertex_y.size());
    std::vector<Point> lookahead;
    for (size_t i = 0; i < count; ++i) {
      Point next(input.path_vertex_x[i], input.path_vertex_y[i]);
      if (!next.allFinite()) {
        break;
      }
      if (!command.local_planner_config.disable_field_boundary) {
        next = visibility_graph::clampInsideFieldBoundary(
          next, world_model->fieldSize().x() / 2.0 + field_boundary_offset_,
          world_model->fieldSize().y() / 2.0 + field_boundary_offset_);
      }
      lookahead.push_back(next);
    }
    visibility_graph::appendLookaheadVertices(
      visibility_graph_, base_path, lookahead, obstacles, kMinLookaheadSegment);
  }
  const auto path = std::move(base_path);
  const double remaining_distance = visibility_graph::pathLength(path);

  // 頂点切替・先読み用の経路は遅延外挿位置で刈り込んだものを使う
  std::vector<Point> lookahead_path = path;
  if ((planning_pos - current).norm() > 1e-4 && path.size() >= 2) {
    auto trimmed = visibility_graph::trimPathFromCurrent(planning_pos, path);
    if (trimmed.size() >= 2 && visibility_graph_.isPathVisible({current, trimmed[1]}, obstacles)) {
      lookahead_path = std::move(trimmed);
    }
  }
  const auto subgoal_choice = visibility_graph::selectSubgoal(
    visibility_graph_, lookahead_path.front(), lookahead_path, obstacles, lookahead_distance_,
    min_subgoal_distance_);
  const Point subgoal = subgoal_choice.point;
  // 元の経路（実位置 current 起点）における subgoal までの概算弧長
  const double subgoal_arc_length =
    std::min(remaining_distance, (planning_pos - current).norm() + subgoal_choice.arc_length);

  const bool final_target = (subgoal - path.back()).norm() < 1e-4;

  addMaxVelocityFactor(result, "VisibilityGraphPlanner::max_vel", max_velocity_);
  if (isStopSpeedLimited()) {
    addMaxVelocityFactor(result, "VisibilityGraphPlanner STOP制限", stop_state_max_velocity_);
  }
  // 保持経路の頂点 1 は射影点（経路への垂線の足）のことがあり、進行方向を表さない。
  // 接近の向きには、機体に実際に送るサブゴールの方向を使う
  addCrashAvoidanceFactor(
    result, current, subgoal - current, resolveMaxVelocityFactors(result, max_velocity_));
  const double max_acceleration = resolveMaxAccelerationFactors(result, planning_acceleration);
  const double deceleration =
    visibility_graph::achievableDeceleration(planning_deceleration, max_acceleration);
  addPenaltyAreaApproachFactor(result, current, deceleration);
  const double max_velocity = resolveMaxVelocityFactors(result, max_velocity_);

  auto & output = result.position_target_mode.front();
  output.target_x = subgoal.x();
  output.target_y = subgoal.y();

  // スキルが宣言した「最終目標に到達した瞬間の速度」。
  // 指定経路が 2 つある: setSpeedLimitAtTarget() は position_target_mode に、
  // setTerminalVelocity() は local_planner_config に書く。
  // どちらも既定 0（= 目標で止まる）なので、大きい方を採って両方を活かす。
  const double goal_terminal_speed = std::max(
    {0.0, static_cast<double>(input.speed_limit_at_target),
     static_cast<double>(command.local_planner_config.terminal_velocity)});

  // subgoal を通過してよい速度は「subgoal から先に残っている距離」で決まる。
  // 全残距離で計算すると、subgoal が最終目標のすぐ手前にあるときに過大な通過速度を
  // 許してしまい、final_target に切り替わった瞬間に終端速度が goal_terminal_speed へ
  // 段差で落ちる。lookahead_distance 付近で指令速度が数倍跳ぶのはこれが原因で、
  // 機体は急制動したまま目標手前で止まる。ここを連続にしておくこと。
  const double distance_after_subgoal =
    final_target ? 0.0 : std::max(0.0, remaining_distance - subgoal_arc_length);
  double terminal_speed = std::min(
    max_velocity,
    std::sqrt(
      goal_terminal_speed * goal_terminal_speed + 2.0 * deceleration * distance_after_subgoal));
  double corner_limited_speed = max_velocity;
  if (enable_corner_speed_limit_ && !final_target) {
    corner_limited_speed = visibility_graph::computeCornerLimitedSpeed(
      path, subgoal_arc_length, deceleration, lateral_acceleration_, corner_tolerance_,
      max_velocity);
    terminal_speed = std::min(terminal_speed, corner_limited_speed);
  }
  const double current_speed = std::hypot(command.current_velocity.x, command.current_velocity.y);
  if (
    subgoal_choice.mode != visibility_graph::SubgoalMode::LOOKAHEAD &&
    std::isfinite(current_speed)) {
    // 近い中継点では「現在速度から弧長内で到達できる速度」を上限にする。中継点が現在位置の
    // すぐ先にあるとき、そこで 1 m/s 超の終端速度を要求すると位置制御器には純粋な
    // フィードフォワードとして効き、機体が物理的に追えない指令になる。
    // current_velocity が NaN のフレームでは上限を掛けず、NaN を終端速度へ伝播させない。
    terminal_speed = std::min(
      terminal_speed, std::sqrt(
                        current_speed * current_speed +
                        2.0 * std::max(0.0, max_acceleration) * subgoal_arc_length));
  }

  // 終端速度ベクトルの向き: 中継点では次の経路区間、最終目標では現在位置からの接近方向。
  Vector2 direction = subgoal - current;
  for (size_t i = 1; i + 1 < path.size(); ++i) {
    if ((subgoal - path[i]).norm() < 1e-4) {
      direction = path[i + 1] - path[i];
      break;
    }
  }
  if (direction.norm() > 1e-6) {
    direction.normalize();
  } else {
    direction.setZero();
  }

  output.position_tolerance =
    final_target ? input.position_tolerance : std::min(input.position_tolerance, 0.02f);
  output.speed_limit_at_target = terminal_speed;
  output.terminal_velocity_x = direction.x() * terminal_speed;
  output.terminal_velocity_y = direction.y() * terminal_speed;

  // 経路パケット（byte 38..60）用の頂点・世代番号・終端速度を設定
  output.path_valid = false;
  output.path_generation = 0;
  output.path_end_speed = 0.0f;
  output.path_vertex_x.clear();
  output.path_vertex_y.clear();
  output.path_vertex_tolerance.clear();
  if (enable_path_packets_ && path.size() >= 2) {
    // 射影点や近接した第2点を除いたうえで可視性が保てる場合は除去し、区間1以降の縮退を防ぐ
    std::vector<Point> tx_path = path;
    // 保持経路の射影点は機体と一緒に毎周期動く。送ると世代番号が毎周期進むので、
    // 可視性が保てるなら除く（仕様「射影点を送信経路から除く」）
    bool vertex1_is_projection = path_states_.at(command.robot_id).leading_projection;
    if (
      vertex1_is_projection && tx_path.size() >= 3 &&
      visibility_graph_.isPathVisible({tx_path[0], tx_path[2]}, obstacles)) {
      tx_path.erase(tx_path.begin() + 1);
      vertex1_is_projection = false;
    }
    // 機体の背後に残った射影点（頂点 1 が頂点 2 とは逆向きに突き出す）も同様に除く
    while (tx_path.size() >= 3 &&
           ((tx_path[1] - tx_path[0]).norm() < 0.05 || visibility_graph::isLeadingStub(tx_path)) &&
           visibility_graph_.isPathVisible({tx_path[0], tx_path[2]}, obstacles)) {
      tx_path.erase(tx_path.begin() + 1);
      vertex1_is_projection = false;
    }
    // 区間 1 以降で 5 cm 未満の区間があれば間引く（終点は残す）
    for (size_t i = 1; i + 1 < tx_path.size();) {
      if ((tx_path[i + 1] - tx_path[i]).norm() < 0.05 && i + 2 < tx_path.size()) {
        tx_path.erase(tx_path.begin() + static_cast<std::ptrdiff_t>(i + 1));
      } else {
        ++i;
      }
    }

    const bool truncated = tx_path.size() > 4;
    if (truncated) {
      tx_path.resize(4);
    }

    // 頂点1以降の区間長がすべて 5 cm 以上であることを確認（区間 0 は機体位置なので除外）
    bool segments_valid = tx_path.size() >= 2;
    for (size_t i = 2; i < tx_path.size(); ++i) {
      if ((tx_path[i] - tx_path[i - 1]).norm() < 0.05) {
        segments_valid = false;
        break;
      }
    }

    if (segments_valid) {
      // 世代判定は、見通しの都合で送信経路に残った射影点・機体近傍点を除いた本物の頂点で行う
      const auto intermediate =
        visibility_graph::generationVertices(tx_path, vertex1_is_projection);
      auto & state = path_states_.at(command.robot_id);
      if (
        visibility_graph::shouldAdvanceGeneration(
          intermediate, state.last_sent_intermediate_vertices)) {
        state.path_generation = static_cast<uint8_t>((state.path_generation + 1) & 0x1F);
      }
      state.last_sent_intermediate_vertices = intermediate;

      // 速度上限を超える終端速度は CM4 が経路ごと拒否するので、上限で抑える
      double path_end_speed = std::min(max_velocity, goal_terminal_speed);
      if (truncated) {
        const double tx_arc = visibility_graph::pathLength(tx_path);
        const double dist_after_tx = std::max(0.0, remaining_distance - tx_arc);
        path_end_speed = std::min(
          max_velocity,
          std::sqrt(
            goal_terminal_speed * goal_terminal_speed + 2.0 * deceleration * dist_after_tx));
        const double corner_at_end = visibility_graph::computeCornerLimitedSpeed(
          path, tx_arc, deceleration, lateral_acceleration_, corner_tolerance_, max_velocity);
        path_end_speed = std::min(path_end_speed, corner_at_end);
      }

      output.path_valid = true;
      output.path_generation = state.path_generation;
      output.path_end_speed = static_cast<float>(path_end_speed);
      for (size_t i = 0; i < tx_path.size(); ++i) {
        output.path_vertex_x.push_back(static_cast<float>(tx_path[i].x()));
        output.path_vertex_y.push_back(static_cast<float>(tx_path[i].y()));
        const bool is_intermediate = (i > 0 && i + 1 < tx_path.size());
        output.path_vertex_tolerance.push_back(
          is_intermediate ? static_cast<float>(corner_tolerance_) : 0.0f);
      }
    }
  }

  addOrUpdatePlanningFactor(
    result, "VisibilityGraphStatus",
    !goal_is_finite ? "NAN_TARGET" : (remaining_distance < 1e-6 ? "HOLD" : "OK"));
  addOrUpdatePlanningFactor(
    result, "VisibilityGraphPathLength", formatPlanningDouble(remaining_distance));
  addOrUpdatePlanningFactor(result, "VisibilityGraphNodes", std::to_string(path.size()));
  // 「残距離いくつのとき終端速度をいくつで指令したか」を bag だけで追えるようにする。
  // これが無いと、機体が目標手前で止まったとき指令が原因か機体側が原因か切り分けられない。
  addOrUpdatePlanningFactor(result, "VisibilityGraphFinalTarget", final_target ? "1" : "0");
  addOrUpdatePlanningFactor(
    result, "VisibilityGraphSubgoalArc", formatPlanningDouble(subgoal_arc_length));
  addOrUpdatePlanningFactor(
    result, "VisibilityGraphSubgoalMode", visibility_graph::toString(subgoal_choice.mode));
  addOrUpdatePlanningFactor(
    result, "VisibilityGraphEscape", path_states_.at(command.robot_id).escaping ? "1" : "0");
  addOrUpdatePlanningFactor(
    result, "VisibilityGraphTerminalSpeed", formatPlanningDouble(terminal_speed));
  addOrUpdatePlanningFactor(
    result, "VisibilityGraphCornerSpeedLimit", formatPlanningDouble(corner_limited_speed));
  addOrUpdatePlanningFactor(
    result, "VisibilityGraphGoalTerminalSpeed", formatPlanningDouble(goal_terminal_speed));

  for (const auto & obstacle : obstacles) {
    if (obstacle.type == visibility_graph::Obstacle::Type::CAPSULE && obstacle.is_dynamic_robot) {
      visualizer->drawLine(
        obstacle.capsule.segment.first, obstacle.capsule.segment.second, "red", 12, 0.35);
      visualizer->drawCircle(
        obstacle.capsule.segment.first, obstacle.capsule.radius, "red", 6, 0.15);
      visualizer->drawCircle(
        obstacle.capsule.segment.second, obstacle.capsule.radius, "red", 6, 0.15);
      // 退避判定用の形状（相手自身の予測のみ）。経路計画用と一致するときは重なって見える
      visualizer->drawCircle(
        obstacle.escape_capsule.segment.second, obstacle.escape_capsule.radius, "magenta", 4, 0.15);
    }
  }
  visualizer->drawPolyline(path, "cyan", 0.8, 12.0);
  visualizer->drawFilledCircle(subgoal, 0.04, "orange", 0.8);
  return result;
}

auto VisibilityGraphPlanner::calculateRobotCommand(
  const crane_msgs::msg::RobotCommands & msg, double theta_offset) -> crane_msgs::msg::RobotCommands
{
  crane_msgs::msg::RobotCommands result;
  result.header = msg.header;
  result.on_positive_half = msg.on_positive_half;
  result.is_yellow = msg.is_yellow;
  result.robot_commands.reserve(msg.robot_commands.size());
  for (const auto & command : msg.robot_commands) {
    result.robot_commands.push_back(planSingleRobot(command));
  }
  return result;
}

}  // namespace crane
