// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <crane_sessions/marker_functions.hpp>
#include <crane_sessions/marker_session.hpp>
#include <limits>
#include <range/v3/range/conversion.hpp>
#include <range/v3/view/transform.hpp>
#include <utility>

namespace crane
{
auto MarkerSession::selectMarkMode() const -> std::string
{
  // ボール停止中＋敵がボール近くにいる＝相手セットプレイ → save_goalモードでゴール前を守る
  // それ以外は守備ライン上に配置するpenalty_areaモードを使用
  if (!world_model->ball().isMoving(0.5)) {
    const auto their_robots = world_model->theirs().robotsWhere().available().get();
    if (std::ranges::any_of(their_robots, [&](const auto & r) {
          return r->getDistance(world_model->ball().pos) < 1.0;
        })) {
      return "save_goal";
    }
  }
  return "penalty_area";
}

void MarkerSession::prepareAllocation(int max_robots)
{
  visualizer->layer = "skill/marker";
  decided_at_ = clock_->now();
  mark_mode_ = selectMarkMode();
  enemy_ids_ = getDangerEnemies(world_model, visualizer);
  int count = static_cast<int>(enemy_ids_.size());
  // ボールが高速移動中はマーキング需要を下げてパスカット要員を確保
  if (world_model->ball().isMoving(1.0)) {
    count -= 2;
  }
  enemy_ids_.resize(std::clamp(count, 0, std::max(0, max_robots)));
}

void MarkerSession::refreshWithoutAllocation()
{
  // 試合中の割当は 0.1 秒ごとに来るので、ここでは選び直さない。/session_injection だけで
  // 動かすと、割当は一度しか来ない
  constexpr double MAX_AGE = 0.3;  // [s]
  const auto now = clock_->now();
  if (decided_at_ && now >= *decided_at_ && (now - *decided_at_).seconds() < MAX_AGE) {
    return;
  }
  decided_at_ = now;
  mark_mode_ = selectMarkMode();

  auto enemy_ids = getDangerEnemies(world_model, visualizer);
  // 機体の数は変えられない。敵が足りなければ前の敵で埋め、全機に指令を出す
  for (const uint8_t id : enemy_ids_) {
    if (std::ranges::find(enemy_ids, id) == enemy_ids.end()) {
      enemy_ids.push_back(id);
    }
  }
  enemy_ids.resize(enemy_ids_.size());
  enemy_ids_ = std::move(enemy_ids);
}

auto MarkerSession::getRobotSuitabilityFunc() const
  -> std::function<double(const std::shared_ptr<RobotInfo> &)>
{
  const auto segments =
    enemy_ids_ | ranges::views::transform([&](uint8_t id) {
      return skills::Marker::getPlacement(
               world_model->getTheirRobot(id)->pose.pos, mark_mode_, *world_model)
        .segment;
    }) |
    ranges::to<std::vector>();
  return [segments](const std::shared_ptr<RobotInfo> & robot) {
    // どの敵を受け持つかは指令のときに決めるので、最も近いマーク位置までの距離で選ぶ
    double distance = std::numeric_limits<double>::max();
    for (const auto & segment : segments) {
      distance = std::min(distance, getClosestPointAndDistance(robot->pose.pos, segment).distance);
    }
    return distance;
  };
}

std::pair<SessionBase::Status, std::vector<crane_msgs::msg::RobotCommand>>
MarkerSession::calculatePositionCommand(const std::vector<RobotIdentifier> & robots)
{
  const auto robot_ids = robots |
                         ranges::views::transform([](const auto & robot) { return robot.id; }) |
                         ranges::to<std::vector>();
  visualizer->layer = "skill/marker";
  refreshWithoutAllocation();
  auto result = assignMarkersToEnemies(
    robot_ids, enemy_ids_, world_model, visualizer, mark_mode_, prev_assignments_);
  prev_assignments_ = std::move(result.enemy_to_marker);

  std::vector<crane_msgs::msg::RobotCommand> robot_commands;
  for (const auto & skill : result.markers) {
    skill->run();
    robot_commands.emplace_back(skill->getRobotCommand());
  }
  return {SessionBase::Status::RUNNING, robot_commands};
}
}  // namespace crane
