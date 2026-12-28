// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <array>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_robot_skills/marker.hpp>

namespace crane::skills
{
namespace
{
/// 自陣ペナルティエリアから守備ラインまでの距離 [m]
constexpr double LINE_OFFSET = 0.2;

auto getLineOffset(const WorldModelWrapper & world_model) -> double
{
  // 局所経路計画の余白より内側に目標を置くと、狙った位置からずらされる
  return std::max(LINE_OFFSET, getPenaltyAreaMargin(world_model.getMsg().play_situation).ours);
}

/// マークする役割が立つ、自陣ペナルティエリアを囲む線
auto getDefenseLine(const WorldModelWrapper & world_model) -> std::array<Segment, 3>
{
  const double offset = getLineOffset(world_model);
  const auto [p1, p2, p3, p4] = world_model.getPenaltyAreaCorners(offset, offset);
  return {Segment{p1, p2}, Segment{p2, p3}, Segment{p3, p4}};
}

/// 敵とゴールを結ぶ線が、守備ラインと交わる点
auto getPointOnDefenseLine(const Point & enemy, const WorldModelWrapper & world_model)
  -> std::optional<Point>
{
  const Point goal = world_model.getOurGoalCenter();
  Segment enemy_to_goal{enemy, goal};
  if (getLineOffset(world_model) > LINE_OFFSET) {
    // ラインを広げたことで内側に入った敵には、その前のライン上に立つ
    enemy_to_goal.first += (enemy - goal).normalized();
  }
  for (const auto & segment : getDefenseLine(world_model)) {
    if (
      const auto intersections = getIntersections(segment, enemy_to_goal); !intersections.empty()) {
      return intersections.front();
    }
  }
  return std::nullopt;
}
}  // namespace

void Marker::initialize()
{
  setParameter("marking_robot_id", 0);
  setParameter("mark_mode", std::string("save_goal"));
}

auto Marker::getPlacement(
  const Point & enemy, const std::string & mode, const WorldModelWrapper & world_model)
  -> MarkPlacement
{
  constexpr double MARK_DISTANCE = 0.5;
  constexpr double MAX_MARK_DISTANCE = 1.5;
  constexpr double BOUNDARY_CLEARANCE = 0.05;

  if (mode != "penalty_area" && mode != "save_goal" && mode != "intercept_pass") {
    throw std::runtime_error("unknown mark mode");
  }
  const auto point_on_line = getPointOnDefenseLine(enemy, world_model);
  if (mode == "penalty_area" && point_on_line) {
    return {.segment = {*point_on_line, *point_on_line}, .is_on_defense_line = true};
  }

  // 守備ラインと交わらないときは、敵の近くでゴールを守る
  const Point reference =
    mode == "intercept_pass" ? world_model.ball().pos : world_model.getOurGoalCenter();
  const Vector2 direction = (reference - enemy).normalized();
  double near_distance = MARK_DISTANCE;
  double far_distance = MAX_MARK_DISTANCE;

  // 線分がペナルティエリアの中に入らないようにする
  const double offset =
    std::max(0.15, getPenaltyAreaMargin(world_model.getMsg().play_situation).ours);
  if (
    mode != "intercept_pass" && point_on_line &&
    world_model.point_checker.isFriendPenaltyArea(enemy, offset)) {
    // 敵が境界の内側にいて、間に立てない
    return {.segment = {*point_on_line, *point_on_line}, .is_on_defense_line = true};
  }
  if (
    const auto boundary =
      world_model.getIntersectionOurPenaltyArea(Segment{enemy, reference}, offset, offset)) {
    const double limit = std::max(0.0, (*boundary - enemy).norm() - BOUNDARY_CLEARANCE);
    if (limit < MARK_DISTANCE && point_on_line) {
      // 敵が境界に近く、間に立てない
      return {.segment = {*point_on_line, *point_on_line}, .is_on_defense_line = true};
    }
    near_distance = std::min(near_distance, limit);
    far_distance = std::min(far_distance, limit);
  }
  return {
    .segment = {enemy + direction * near_distance, enemy + direction * far_distance},
    .is_on_defense_line = false};
}

Status Marker::update()
{
  const auto defense_line = getDefenseLine(*world_model());
  const auto marked_robot = world_model()->getTheirRobot(getParameter<int>("marking_robot_id"));
  if (!marked_robot->available()) {
    // マーク対象が存在しないためペナルティエリア正面中央（守備ライン上）で待機
    command->setTargetPosition((defense_line[1].first + defense_line[1].second) / 2.0, 0.1)
      .lookAtBall();
    return Status::RUNNING;
  }

  const auto placement =
    getPlacement(marked_robot->pose.pos, getParameter<std::string>("mark_mode"), *world_model());

  // 守備ライン上に立つときは、まず線に乗り、線に沿って動く
  auto closest = getClosestPointAndDistance(robot()->pose.pos, placement.segment);
  if (placement.is_on_defense_line) {
    closest = getClosestPointAndDistance(robot()->pose.pos, defense_line.front());
    for (const auto & segment : defense_line) {
      if (
        const auto candidate = getClosestPointAndDistance(robot()->pose.pos, segment);
        candidate.distance < closest.distance) {
        closest = candidate;
      }
    }
  }

  // 離れているときは最も近い点、近いときは最も守りたい位置を優先する
  const double pull_ratio = std::clamp(1.0 - closest.distance * 2.0, 0.0, 1.0);
  const Point target =
    closest.closest_point * (1.0 - pull_ratio) + placement.segment.first * pull_ratio;
  command->setTargetPosition(target, 0.1).lookAtBall();
  return Status::RUNNING;
}
}  // namespace crane::skills
