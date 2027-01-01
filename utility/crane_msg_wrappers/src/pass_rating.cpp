// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <crane_msg_wrappers/pass_rating.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_physics/pass_evaluation.hpp>
#include <crane_physics/pass_interception.hpp>
#include <crane_physics/travel_time.hpp>

namespace crane
{
auto ratePassCandidate(
  WorldModelWrapper * wm, const Point & pass_origin, const Point & target,
  const StraightPassFlight & flight) -> PassRating
{
  const double pass_distance = (target - pass_origin).norm();

  // 敵ゴール見通し / 自ゴール危険度の角度幅
  const double their_goal_angle_width = wm->getLargestGoalAngleRangeFromPoint(target).angle_width;
  const double own_goal_angle_width =
    wm->getLargestGoalAngleRangeFromPoint(target, wm->getOurGoalPosts(), {}).angle_width;

  // 敵ゴールへの正規化距離
  const double normed_distance_to_their_goal =
    ((target - wm->getTheirGoalCenter()).norm() - (wm->fieldSize().x() * 0.5)) /
    (wm->fieldSize().x() * 0.5);

  const auto enemies = wm->theirs().robotsWhere().available().get();
  // 受領点の先から寄せる敵も含めて、経路上で最も余裕の小さい敵を見る
  const auto & enemy_motion = motion_profiles::ENEMY_INTERCEPT;
  double worst_slack = 1.0;
  for (const auto & enemy : enemies) {
    worst_slack = std::min(
      worst_slack, straightPassInterceptionSlack(
                     pass_origin, target, flight, enemy->pose.pos, enemy->vel.linear,
                     enemy_motion.max_acceleration, enemy_motion.max_velocity));
  }
  const double shadow_score = evaluatePassShadow(pass_origin, target, enemies);

  PassScoreTerms terms;
  terms.pass_distance = pass_distance;
  terms.their_goal_angle_width = their_goal_angle_width;
  terms.own_goal_angle_width = own_goal_angle_width;
  terms.normed_distance_to_their_goal = normed_distance_to_their_goal;
  terms.worst_enemy_slack = worst_slack;
  terms.shadow_score = shadow_score;
  terms.in_penalty_area = wm->point_checker.isPenaltyArea(target);

  return combinePassScore(terms);
}
}  // namespace crane
