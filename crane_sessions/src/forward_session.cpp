// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <cmath>
#include <crane_geometry/ddps.hpp>
#include <crane_msg_wrappers/pass_planner.hpp>
#include <crane_msg_wrappers/pass_rating.hpp>
#include <crane_physics/ball_physics_model.hpp>
#include <crane_physics/pass_kick.hpp>
#include <crane_physics/position_assignments.hpp>
#include <crane_sessions/forward_session.hpp>
#include <limits>
#include <numeric>
#include <range/v3/range/conversion.hpp>
#include <range/v3/view/enumerate.hpp>
#include <range/v3/view/transform.hpp>

namespace crane
{

auto ForwardSession::computeCandidatePoints() const -> std::vector<Point>
{
  const double goal_line_x = world_model->fieldSize().x() * 0.5;
  const double field_half_width = world_model->fieldSize().y() * 0.5;
  const double PA_MARGIN =
    std::max(0.3, getPenaltyAreaMargin(world_model->getMsg().play_situation).theirs);
  constexpr double FIELD_MARGIN = 0.2;
  constexpr double ATTACK_HALFLINE_THRESHOLD = 0.3;
  constexpr double GRID_STEP = 0.5;

  const double side_sign = world_model->getAttackSideSign();
  const double x_near = side_sign * 0.5;
  const double x_far = side_sign * (goal_line_x - 1.0);
  const double x_min = std::min(x_near, x_far);
  const double x_max = std::max(x_near, x_far);
  const double center_x = (x_min + x_max) * 0.5;

  const int nx = static_cast<int>(std::ceil((x_max - x_min) / GRID_STEP));
  const int ny = static_cast<int>(std::ceil(2.0 * field_half_width / GRID_STEP));

  std::vector<Point> raw = getPoints(
    Point(center_x, 0.0), static_cast<float>(GRID_STEP), static_cast<float>(GRID_STEP), nx, ny);

  std::vector<Point> candidates;
  candidates.reserve(raw.size());
  for (const auto & p : raw) {
    if (!world_model->point_checker.isFieldInside(p, FIELD_MARGIN)) continue;
    if (world_model->point_checker.isPenaltyArea(p, PA_MARGIN)) continue;
    if (side_sign * p.x() < ATTACK_HALFLINE_THRESHOLD) continue;
    candidates.push_back(p);
  }
  return candidates;
}

auto ForwardSession::getPassOpenness(const Point & p) const -> double
{
  // パスの計画と同じ球速と敵の動きで見積もる。違う見方をすると、計画がパスを出せない場所で待つ
  const auto & feasibility = PassPlannerConfig().feasibility;
  const Point & ball_pos = world_model->ball().pos;
  const double deceleration = world_model->ball().getPhysicsModel()->getDeceleration();
  const auto pass = planStraightPass(
    (p - ball_pos).norm(), feasibility.desired_arrival_speed, deceleration,
    feasibility.min_initial_speed, feasibility.max_initial_speed);
  PassRatingConfig config;
  config.straight_flight = StraightPassFlight{pass.initial_speed, deceleration};
  // 対戦の記録では、蹴った時点の敵の余裕が 0.2 秒未満のパスは 1 割台、0.4 秒以上なら 6〜7 割が
  // 通り、0.7 秒を超えてもほとんど増えなかった
  constexpr double ENOUGH_SLACK = 0.6;  // [s]
  // 全部の点が塞がっていても、ほかの項で優劣が付くように残す
  constexpr double MIN_OPENNESS = 0.1;
  config.slack_scale = ENOUGH_SLACK;
  const auto rating = ratePassCandidate(world_model.get(), ball_pos, p, config);
  return std::max(rating.intercept_score * rating.shadow_score, MIN_OPENNESS);
}

auto ForwardSession::scorePoint(
  const Point & p, const Point & robot_pos, const std::vector<Point> & forward_positions,
  const RobotList & available_enemies, double pass_openness) const -> double
{
  double score = 1.0;
  const auto & ball = world_model->ball();
  const auto their_goal_center = world_model->getAttackGoalCenter();

  // 1. パスの通りやすさ
  score *= pass_openness;

  // 2. ボール距離（近すぎ/遠すぎ回避）
  const double dist_to_ball = (p - ball.pos).norm();
  constexpr double MIN_PASS_DIST = 1.5;
  constexpr double MAX_PASS_DIST = 9.0;
  if (dist_to_ball < MIN_PASS_DIST) {
    score *= dist_to_ball / MIN_PASS_DIST;
  }
  score *= (std::clamp(1.0 - dist_to_ball / MAX_PASS_DIST, 0.0, 1.0) * 0.5 + 0.5);

  // 3. ゴール可視角
  score *=
    (std::clamp(
       world_model->getLargestAttackGoalAngleRangeFromPoint(p).angle_width / 0.6, 0.0, 1.0) *
       0.5 +
     0.5);

  // 4. ボール後方回避（ゴール方向の後ろ側を減点）
  const double dot = (their_goal_center - ball.pos).normalized().dot((p - ball.pos).normalized());
  score *= std::max((dot + 0.5), 0.0);

  // 5&6. 斥力（味方スペーシング）+ 近似ボロノイ（縄張り評価）を1ループで計算
  constexpr double MIN_TEAM_SPACING = 1.8;
  const double own_dist = (p - robot_pos).norm() + 1e-6;
  double others_min = std::numeric_limits<double>::max();
  for (const auto & fwd_pos : forward_positions) {
    if ((fwd_pos - robot_pos).norm() < 0.01) continue;
    const double d = (p - fwd_pos).norm();
    if (d < MIN_TEAM_SPACING) score *= d / MIN_TEAM_SPACING;
    others_min = std::min(others_min, d);
  }
  for (const auto & enemy : available_enemies) {
    others_min = std::min(others_min, (p - enemy->pose.pos).norm());
  }
  if (others_min < std::numeric_limits<double>::max()) {
    // own_dist < others_min → 自分が最近傍 → factor > 1（最大1.5倍）
    // own_dist > others_min → 他ロボットが近い → factor < 1（最小0.2）
    score *= std::clamp(others_min / own_dist, 0.2, 1.5);
  }

  return score;
}

auto ForwardSession::calculatePositionCommand(const std::vector<RobotIdentifier> & robots)
  -> std::pair<Status, std::vector<crane_msgs::msg::RobotCommand>>
{
  if (robots.empty()) {
    forward_skills.clear();
    return {SessionBase::Status::RUNNING, {}};
  }

  // 割り当てが変わると onRobotsChanged がスキルを空にするので、空なら作り直す
  if (forward_skills.empty()) {
    visualizer->layer = "skill/forward";
    for (const auto & robot_id : robots) {
      auto skill = std::make_shared<skills::Forward>(robot_id.id, world_model);
      skill->setParameter("max_vel", 1.5);
      skill->planner_visualizer = visualizer;
      forward_skills.emplace_back(skill);
    }
  }

  const auto candidates = computeCandidatePoints();
  if (candidates.empty()) {
    std::vector<crane_msgs::msg::RobotCommand> robot_commands;
    for (auto & skill : forward_skills) {
      skill->run();
      robot_commands.emplace_back(skill->getRobotCommand());
    }
    return {SessionBase::Status::RUNNING, robot_commands};
  }

  const size_t n_robots = robots.size();
  const size_t n_cands = candidates.size();

  std::vector<Point> forward_positions =
    robots | ranges::views::transform([this](const RobotIdentifier & id) -> Point {
      return world_model->getRobot(id)->pose.pos;
    }) |
    ranges::to<std::vector>;

  const auto available_enemies = world_model->theirs().robotsWhere().available().get();

  // ---- パス1: 全候補点の生スコアを計算 ----
  // 確定したパスを邪魔する点は BLOCKED_SCORE のままにする
  constexpr double BLOCKED_SCORE = -1.0;
  const auto pass_openness =
    candidates | ranges::views::transform([this](const Point & p) { return getPassOpenness(p); }) |
    ranges::to<std::vector>;
  std::vector<std::vector<double>> raw_scores(
    n_robots, std::vector<double>(n_cands, BLOCKED_SCORE));
  for (size_t ri = 0; ri < n_robots; ++ri) {
    for (size_t ci = 0; ci < n_cands; ++ci) {
      if (world_model->isClearOfPass(forward_positions[ri], candidates[ci])) {
        raw_scores[ri][ci] = scorePoint(
          candidates[ci], forward_positions[ri], forward_positions, available_enemies,
          pass_openness[ci]);
      }
    }
  }

  // ---- 上位K点に絞ってハンガリアン行列を縮小 ----
  // ロボット間でmax取りしてK点を選ぶことで全ロボットの選好を担保する
  constexpr size_t MIN_TOP_K = 20;
  const size_t top_k = std::min(n_cands, std::max(MIN_TOP_K, 4 * n_robots));

  std::vector<size_t> top_indices(n_cands);
  std::iota(top_indices.begin(), top_indices.end(), 0u);
  if (n_cands > top_k) {
    std::partial_sort(
      top_indices.begin(), top_indices.begin() + static_cast<ptrdiff_t>(top_k), top_indices.end(),
      [&](size_t a, size_t b) {
        double max_a = 0.0, max_b = 0.0;
        for (size_t ri = 0; ri < n_robots; ++ri) {
          max_a = std::max(max_a, raw_scores[ri][a]);
          max_b = std::max(max_b, raw_scores[ri][b]);
        }
        return max_a > max_b;
      });
    top_indices.resize(top_k);
  }
  if (world_model->pass_line) {
    // 上位がパスの線の片側に偏っても、全員が別々の点へ行けるように、使える点を台数分ずつ足す
    for (const auto & scores : raw_scores) {
      std::vector<size_t> usable;
      for (size_t ci = 0; ci < n_cands; ++ci) {
        if (scores[ci] != BLOCKED_SCORE) {
          usable.push_back(ci);
        }
      }
      const size_t count = std::min(n_robots, usable.size());
      std::ranges::partial_sort(
        usable, usable.begin() + static_cast<ptrdiff_t>(count), std::ranges::greater{},
        [&scores](size_t ci) { return scores[ci]; });
      for (size_t i = 0; i < count; ++i) {
        if (std::ranges::find(top_indices, usable[i]) == top_indices.end()) {
          top_indices.push_back(usable[i]);
        }
      }
    }
  }

  // ---- パス2: 上位K点にヒステリシスボーナスを適用してスコア行列を構築 ----
  const size_t n_top = top_indices.size();
  std::vector<std::vector<double>> score_matrix(n_robots, std::vector<double>(n_top));

  for (size_t ri = 0; ri < n_robots; ++ri) {
    const uint8_t robot_id = robots[ri].id;
    const auto last_it = last_targets_.find(robot_id);

    for (size_t ki = 0; ki < n_top; ++ki) {
      const size_t ci = top_indices[ki];
      double s = raw_scores[ri][ci];

      // ヒステリシス引力: BONUS * exp(-dist²/(2σ²)) で前回目標付近を優遇
      if (last_it != last_targets_.end()) {
        const double dist = (candidates[ci] - last_it->second.point).norm();
        constexpr double HYSTERESIS_BONUS = 0.3;
        constexpr double HYSTERESIS_SIGMA = 1.0;
        s *= 1.0 + HYSTERESIS_BONUS *
                     std::exp(-dist * dist / (2.0 * HYSTERESIS_SIGMA * HYSTERESIS_SIGMA));
      }
      score_matrix[ri][ki] = s;

      if (ri == 0 && visualizer) {
        visualizer->drawCircle(candidates[ci], std::max(s, 0.0) * 0.2, "lime", 3, 0.4);
      }
    }
  }

  double global_max = 1e-9;
  for (const auto & row : score_matrix) {
    for (double v : row) global_max = std::max(global_max, v);
  }

  auto solution = getOptimalAssignmentsWithCost(n_robots, n_top, [&](int ri, int ki) {
    // 使える点のコストは 1 以下。台数より大きくして、ほかの全員が損をしても使わせない
    return raw_scores[ri][top_indices[ki]] == BLOCKED_SCORE
             ? static_cast<double>(n_robots + 1)
             : 1.0 - score_matrix[ri][ki] / global_max;
  });

  // ---- 目標点の適用とヒステリシス更新 ----
  for (size_t i = 0; i < n_robots; ++i) {
    const int ki = solution[i];
    const uint8_t robot_id = robots[i].id;

    if (ki < 0 || static_cast<size_t>(ki) >= n_top) {
      RCLCPP_WARN(
        rclcpp::get_logger("ForwardSession"),
        "Invalid assignment index (%d) for robot %d. Skipping.", ki, robot_id);
      continue;
    }

    const size_t ci = top_indices[ki];
    // 使える点がなければ、線を横切らず、自分の側で待つ
    const bool is_blocked = raw_scores[i][ci] == BLOCKED_SCORE;
    const Point target =
      is_blocked ? world_model->getWaitPointOffPass(forward_positions[i]) : candidates[ci];

    // ヒステリシス: 生スコアで15%以上改善しない限り目標を切り替えない
    bool should_update = true;
    auto last_it = last_targets_.find(robot_id);
    if (
      last_it != last_targets_.end() &&
      world_model->isClearOfPass(forward_positions[i], last_it->second.point)) {
      constexpr double MIN_IMPROVEMENT = 0.15;
      // 選んだ時点のスコアと比べると、後で塞がった場所に居続けるので、採点し直す。
      // 使える点が戻ったら、待つだけの点には残らない
      const auto keeps_target = [&]() {
        const double old_raw_score = scorePoint(
          last_it->second.point, forward_positions[i], forward_positions, available_enemies,
          getPassOpenness(last_it->second.point));
        return raw_scores[i][ci] < old_raw_score * (1.0 + MIN_IMPROVEMENT);
      };
      if (is_blocked || (!last_it->second.is_waiting && keeps_target())) {
        should_update = false;
      }
    }

    Point final_target = target;
    if (!should_update) {
      final_target =
        last_it->second.point;  // last_it有効: should_update=falseはlast_it!=end()の場合のみ
    }

    if (should_update) {
      last_targets_[robot_id] = {target, is_blocked};
    }

    forward_skills[i]->setParameter("front_point", final_target);
    forward_skills[i]->setParameter("back_point", final_target);

    if (visualizer) {
      visualizer->drawCircle(final_target, 0.25, "magenta", 8, 0.9);
      if (!should_update) {
        visualizer->drawLine(final_target, target, "orange", 3);
      }
    }
  }

  std::vector<crane_msgs::msg::RobotCommand> robot_commands;
  for (auto & skill : forward_skills) {
    skill->run();
    robot_commands.emplace_back(skill->getRobotCommand());
  }
  return {SessionBase::Status::RUNNING, robot_commands};
}
}  // namespace crane
