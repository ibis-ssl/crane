// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <crane_geometry/ddps.hpp>
#include <crane_msg_wrappers/sub_attacker_evaluation.hpp>
#include <crane_robot_skills/ball_approach_input.hpp>
#include <crane_robot_skills/sub_attacker.hpp>
#include <range/v3/range/conversion.hpp>
#include <range/v3/view/filter.hpp>

namespace crane::skills
{
void SubAttacker::initialize()
{
  setParameter("ball_vel_threshold", 0.2);
  // ゴールへ蹴る初速 [m/s]。来たボールの勢いが足されても、上限の 6.5 m/s を超えにくい値にする
  setParameter("kick_speed", 6.0);
}

Status SubAttacker::update()
{
  // モード判断
  //  こちらへ向かう速度成分
  float ball_vel =
    world_model()->ball().vel.dot((robot()->pose.pos - world_model()->ball().pos).normalized());
  if (
    ball_vel > getParameter<double>("ball_vel_threshold") &&
    ball_vel / world_model()->ball().vel.norm() > 0.7) {
    // 後ろからきたボールは一旦避ける
    Segment short_ball_line = world_model()->ball().getTrajectorySegmentByTime(3.0);
    auto result = getClosestPointAndDistance(robot()->pose.pos, short_ball_line);
    // ボールが攻撃対象ゴールに向かっているか
    double dot_dir = (world_model()->getAttackGoalCenter() - world_model()->ball().pos)
                       .dot(world_model()->ball().vel);
    // ボールがロボットを追い越そうとしているか
    double dot_inter = (result.closest_point - short_ball_line.first)
                         .dot(result.closest_point - short_ball_line.second);

    if (result.distance < 0.3 && dot_dir > 0. && dot_inter < 0.) {
      // ボールラインから一旦遠ざかる
      command->setTargetPosition(
        result.closest_point + (robot()->pose.pos - result.closest_point).normalized() * 0.5);
      command->enableBallAvoidance();
      visualizer->drawDebugLabel(robot()->pose.pos, "ボールラインから一旦遠ざかる");
      redirect_anchor_ = std::nullopt;
      prev_contact_ = std::nullopt;
      return Status::RUNNING;
    }
    // 確定したパスは受け手が受ける。横から蹴り返さない
    if (!world_model()->pass_line && redirectToGoal()) {
      return Status::RUNNING;
    }
  }

  redirect_anchor_ = std::nullopt;
  prev_contact_ = std::nullopt;
  moveToBestPosition();
  return Status::RUNNING;
}

bool SubAttacker::redirectToGoal()
{
  // 最も近い点から、軌道に沿ってどこまで動くか [m]
  constexpr double REDIRECT_RANGE = 0.5;
  // 軌道がこれより離れたら、別のボールとみなす [m]
  constexpr double SAME_TRAJECTORY_DISTANCE = 0.3;
  const auto & ball = world_model()->ball();
  const Segment trajectory = ball.getTrajectorySegmentByTime(5.0);
  if (
    !redirect_anchor_ ||
    getClosestPointAndDistance(*redirect_anchor_, trajectory).distance > SAME_TRAJECTORY_DISTANCE) {
    redirect_anchor_ = getClosestPointAndDistance(robot()->pose.pos, trajectory).closest_point;
    prev_contact_ = std::nullopt;
  }

  auto input = makeBallApproachInput(world_model(), *robot());
  input.previous_contact = prev_contact_;
  const auto [goal_angle, width] =
    world_model()->getLargestAttackGoalAngleRangeFromPoint(*redirect_anchor_);
  input.redirect_target = *redirect_anchor_ + getNormVec(goal_angle) * 10.0;
  input.redirect_speed = getParameter<double>("kick_speed");
  input.is_allowed = [is_allowed = input.is_allowed, anchor = *redirect_anchor_](const Point & p) {
    return is_allowed(p) && (p - anchor).norm() < REDIRECT_RANGE;
  };

  const auto plan = planBallTrap(input, makeBallApproachConfig(*world_model()));
  if (!plan) {
    return false;
  }
  prev_contact_ = plan->contact;

  visualizer->drawDebugLabel(robot()->pose.pos, "ボールの進路上に移動");
  command->setTargetTheta(plan->target_theta)
    .setTargetPosition(plan->target)
    .setTerminalVelocity(plan->terminal_speed)
    .setKickStraightTargetSpeed(input.redirect_speed);
  if (!plan->needs_ball_avoidance) {
    command->disableBallAvoidance();
  }
  command->addPlanningFactor("SubAttacker::redirect", plan->reachable ? "REACHABLE" : "LATE");
  return true;
}

void SubAttacker::moveToBestPosition()
{
  auto points = getDPPSPoints(world_model()->ball().pos, 0.25, 10., 64);
  auto dpps_points = points | ranges::views::filter([&](const Point & p) {
                       return world_model()->point_checker.isFieldInside(p) &&
                              not world_model()->point_checker.isPenaltyArea(p) &&
                              world_model()->isClearOfPass(robot()->pose.pos, p);
                     }) |
                     ranges::to<std::vector>();
  visualizer->drawDebugLabel(robot()->pose.pos, "ベストポジションへ移動");
  Point best_position = world_model()->getWaitPointOffPass(robot()->pose.pos);
  double best_score = 0.0;
  for (const auto & dpps_point : dpps_points) {
    double score = getPointScore(dpps_point, world_model()->ball().pos, world_model());

    if (score > best_score) {
      best_score = score;
      best_position = dpps_point;
    }
  }
  command->setTargetPosition(best_position);
  // ゴールとボールの中間方向を向く
  auto [goal_angle, width] = world_model()->getLargestAttackGoalAngleRangeFromPoint(best_position);
  auto to_goal = getNormVec(goal_angle);
  auto to_ball = (world_model()->ball().pos - best_position).normalized();
  command->setTargetTheta(getAngle(to_goal + to_ball));
  command->setKickStraightTargetSpeed(getParameter<double>("kick_speed"));
}

double SubAttacker::getPointScore(
  const Point & p, [[maybe_unused]] const Point & next_target,
  const WorldModelWrapper::SharedPtr & world_model)
{
  return crane::evaluateSubAttackerPosition(p, *world_model);
}
}  // namespace crane::skills
