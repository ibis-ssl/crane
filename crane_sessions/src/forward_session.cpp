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
#include <crane_sessions/forward_session.hpp>
#include <limits>
#include <optional>
#include <range/v3/range/conversion.hpp>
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
    // offset は正で外側へ広げるので、負を渡して内側へ狭める
    if (!world_model->point_checker.isFieldInside(p, -FIELD_MARGIN)) continue;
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
  const auto rating =
    ratePassCandidate(world_model.get(), ball_pos, p, {pass.initial_speed, deceleration});
  // 対戦の記録では、蹴った時点の敵の余裕が 0.2 秒未満のパスは 1 割台、0.4 秒以上なら 6〜7 割が
  // 通り、0.7 秒を超えてもほとんど増えなかった
  constexpr double ENOUGH_SLACK = 0.6;  // [s]
  // 全部の点が塞がっていても、ほかの項で優劣が付くように残す
  constexpr double MIN_OPENNESS = 0.1;
  // intercept_score は、敵の余裕の秒数を 0〜1 に収めたもの
  const double slack_score = std::min(rating.intercept_score / ENOUGH_SLACK, 1.0);
  return std::max(slack_score * rating.shadow_score, MIN_OPENNESS);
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
  const auto candidates = computeCandidatePoints();
  const auto positions = robots |
                         ranges::views::transform([this](const RobotIdentifier & id) -> Point {
                           return world_model->getRobot(id)->pose.pos;
                         }) |
                         ranges::to<std::vector>;
  const auto available_enemies = world_model->theirs().robotsWhere().available().get();

  const auto pass_openness =
    candidates | ranges::views::transform([this](const Point & p) { return getPassOpenness(p); }) |
    ranges::to<std::vector>;

  // 確定したパスを邪魔する点は使わない
  constexpr double UNUSABLE = -1.0;
  // 点数の近い点の間で目標が揺れないよう、前回の目標を優遇する
  constexpr double KEEP_TARGET_RATIO = 1.15;
  std::vector<std::vector<double>> scores(
    robots.size(), std::vector<double>(candidates.size(), UNUSABLE));
  for (size_t ri = 0; ri < robots.size(); ++ri) {
    const auto last = last_targets_.find(robots[ri].id);
    for (size_t ci = 0; ci < candidates.size(); ++ci) {
      if (!world_model->isClearOfPass(positions[ri], candidates[ci])) {
        continue;
      }
      scores[ri][ci] =
        scorePoint(candidates[ci], positions[ri], positions, available_enemies, pass_openness[ci]);
      if (last != last_targets_.end() && (last->second - candidates[ci]).norm() < 1e-3) {
        scores[ri][ci] *= KEEP_TARGET_RATIO;
      }
    }
  }

  // 点数の高い組から 1 台ずつ決める。決めた点はほかの機体に使わせないので、目標は重ならない
  std::vector<std::optional<Point>> targets(robots.size());
  for (size_t n = 0; n < robots.size(); ++n) {
    double best_score = UNUSABLE;
    size_t best_ri = 0;
    size_t best_ci = 0;
    for (size_t ri = 0; ri < robots.size(); ++ri) {
      for (size_t ci = 0; !targets[ri] && ci < candidates.size(); ++ci) {
        if (scores[ri][ci] > best_score) {
          best_score = scores[ri][ci];
          best_ri = ri;
          best_ci = ci;
        }
      }
    }
    if (best_score == UNUSABLE) {
      break;
    }
    targets[best_ri] = candidates[best_ci];
    for (auto & row : scores) {
      row[best_ci] = UNUSABLE;
    }
  }

  visualizer->layer = "skill/forward";
  std::vector<crane_msgs::msg::RobotCommand> robot_commands;
  for (size_t ri = 0; ri < robots.size(); ++ri) {
    const uint8_t id = robots[ri].id;
    if (!targets[ri]) {
      // 使える点がなければ、線を横切らず、自分の側で待つ。計測の揺れで離れる向きが
      // 変わらないよう、前回の目標が線を邪魔せず、ほかの機体に取られない間は変えない
      const auto last = last_targets_.find(id);
      const bool keeps_last = last != last_targets_.end() &&
                              world_model->isClearOfPass(positions[ri], last->second) &&
                              std::ranges::none_of(targets, [&](const auto & target) {
                                return target && (*target - last->second).norm() < 1e-3;
                              });
      targets[ri] = keeps_last ? last->second : world_model->getWaitPointOffPass(positions[ri]);
    }
    last_targets_[id] = *targets[ri];

    PositionCommandWrapper command("forward", id, world_model);
    command.setTargetPosition(*targets[ri])
      .lookAtBall()
      .setMaxVelocity("ForwardSession::max_vel", 1.5);
    command.addPlanningFactor("forward", "RUNNING");
    robot_commands.push_back(command.getMsg());
    visualizer->drawCircle(*targets[ri], 0.25, "magenta", 8, 0.9);
  }
  return {SessionBase::Status::RUNNING, robot_commands};
}
}  // namespace crane
