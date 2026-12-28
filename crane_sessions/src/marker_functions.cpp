// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <boost/math/constants/constants.hpp>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_sessions/marker_functions.hpp>
#include <range/v3/algorithm/find_if.hpp>
#include <range/v3/algorithm/min.hpp>
#include <range/v3/functional/comparisons.hpp>
#include <range/v3/range/conversion.hpp>
#include <range/v3/view/filter.hpp>
#include <range/v3/view/transform.hpp>
#include <ranges>

namespace crane
{
auto getDangerEnemies(
  const WorldModelWrapper::SharedPtr & world_model,
  const VisualizerMessageBuilder::SharedPtr & visualizer) -> std::vector<uint8_t>
{
  RobotList defense_robots;
  defense_robots.emplace_back(world_model->getOurRobot(world_model->getOurGoalieId()));

  const auto their_robots = world_model->theirs().robotsWhere().available().get();
  auto robots_and_scores =
    their_robots | ranges::views::filter([&](const auto & robot) {
      if (not world_model->point_checker.isInOurHalf(robot->pose.pos)) {
        // 相手コートにいる敵ロボットはマークしない
        return false;
      } else if (robot->getDistance(world_model->ball().pos) < 1.0) {
        // ボールに近い敵ロボットはマークしない
        return false;
      } else {
        return true;
      }
    }) |
    ranges::views::transform([&](const auto & robot) {
      auto [_, angle_width] = world_model->getLargestGoalAngleRangeFromPoint(
        robot->pose.pos, world_model->getOurGoalPosts(), defense_robots);
      double x_diff = std::abs(world_model->getOurGoalCenter().x() - robot->pose.pos.x());
      double score = [&]() {
        double angle_deg_width = angle_width * boost::math::constants::radian<double>();
        if (angle_deg_width > 15.0) {
          return angle_deg_width;
        } else {
          return angle_deg_width + 10.0 - std::clamp(x_diff * 2.0, 1.0, 10.0);
        }
      }();
      return std::make_pair(robot, score);
    }) |
    ranges::to<std::vector>();

  // 高スコアが前
  std::ranges::sort(robots_and_scores, [](auto & a, auto & b) { return a.second > b.second; });
  std::vector<uint8_t> enemy_ids;
  for (const auto & [robot, score] : robots_and_scores) {
    visualizer->drawDebugLabel(
      robot->pose.pos + Point(0., 0.2), "MarkerScore: " + std::to_string(score));
    enemy_ids.push_back(robot->id);
  }
  return enemy_ids;
}

auto assignMarkersToEnemies(
  const std::vector<uint8_t> & available_robot_ids, const std::vector<uint8_t> & enemy_ids,
  const WorldModelWrapper::SharedPtr & world_model,
  const VisualizerMessageBuilder::SharedPtr & visualizer, const std::string & mark_mode,
  const std::unordered_map<uint8_t, uint8_t> & prev_assignments) -> MarkingResult
{
  MarkingResult result;

  RobotList remaining_robots =
    available_robot_ids |
    ranges::views::transform([&](const auto & id) { return world_model->getOurRobot(id); }) |
    ranges::to<std::vector>();

  for (const uint8_t enemy_id : enemy_ids) {
    if (remaining_robots.empty()) {
      break;
    }
    const Point enemy = world_model->getTheirRobot(enemy_id)->pose.pos;
    const Segment segment = skills::Marker::getPlacement(enemy, mark_mode, *world_model).segment;

    const auto best_robot = ranges::min(remaining_robots, ranges::less{}, [&](const auto & robot) {
      double dist = getClosestPointAndDistance(robot->pose.pos, segment).distance;
      // ヒステリシス: 前フレームで同じ敵をマークしていたロボットにボーナス
      // (Sumatra DesiredDefendersCalcUtil 参考)
      constexpr double MARKER_HYSTERESIS_BONUS = 0.5;  // 前フレーム割り当て継続ボーナス [m]
      auto it = prev_assignments.find(enemy_id);
      if (it != prev_assignments.end() && it->second == robot->id) {
        dist -= MARKER_HYSTERESIS_BONUS;
      }
      return dist;
    });

    result.enemy_to_marker[enemy_id] = best_robot->id;
    result.selected_robot_ids.push_back(best_robot->id);
    remaining_robots.erase(ranges::find_if(remaining_robots, [&](const auto & robot) {
      return robot->id == best_robot->id;
    }));

    auto marker =
      std::make_shared<skills::Marker>(static_cast<uint8_t>(best_robot->id), world_model);
    marker->setParameter("marking_robot_id", static_cast<int>(enemy_id));
    marker->setParameter("mark_mode", mark_mode);
    result.markers.push_back(marker);

    visualizer->drawCircle(enemy, 0.3, "black", 10);
    visualizer->drawLine(segment.first, segment.second, "green", 10);
    visualizer->drawLine(best_robot->pose.pos, enemy, "black", 20);
  }
  return result;
}

}  // namespace crane
