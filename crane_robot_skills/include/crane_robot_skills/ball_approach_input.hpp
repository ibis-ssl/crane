// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__BALL_APPROACH_INPUT_HPP_
#define CRANE_ROBOT_SKILLS__BALL_APPROACH_INPUT_HPP_

#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_robot_skills/ball_approach.hpp>
#include <memory>

namespace crane::skills
{
inline auto makeBallApproachConfig(const WorldModelWrapper & world_model) -> BallApproachConfig
{
  const auto & slack_config = world_model.getSlackConfig();
  BallApproachConfig config;
  config.profile.max_acceleration = slack_config.robot_max_acceleration;
  config.profile.max_velocity = slack_config.robot_max_velocity;
  config.circling_radius = slack_config.circling_radius;
  return config;
}

/// @brief 今のボールと機体の状態から、planBallTrap の入力を作る
///
/// 触れてよい点はフィールドの中のペナルティエリアの外、軌道は敵に当たるところまでとする。
/// previous_contact と蹴り返しの設定は、呼び出し元で入れる。
inline auto makeBallApproachInput(
  const WorldModelWrapper::SharedPtr & world_model, const RobotInfo & robot) -> BallApproachInput
{
  const auto ball = world_model->ball();
  BallApproachInput input;
  input.ball_position = [ball](double t) { return ball.getPredictedPosition(t); };
  input.ball_velocity = [ball](double t) { return Vector2(ball.getPredictedVelocity(t)); };
  input.ball_stop_time =
    ball.isMoving(world_model->getSlackConfig().velocity_epsilon) ? ball.getStopTime() : 0.0;
  input.robot_position = robot.pose.pos;
  input.robot_velocity = robot.vel.linear;
  input.is_allowed = [world_model](const Point & p) {
    return world_model->point_checker.isFieldInside(p) &&
           !world_model->point_checker.isPenaltyArea(p);
  };
  input.is_blocked = [world_model, enemies = world_model->theirs().robotsWhere().available().get()](
                       const Point & p) {
    constexpr double BLOCKING_DISTANCE = 0.2;
    const auto nearest = world_model->getNearestRobotWithDistanceFromPoint(p, enemies);
    return nearest.has_value() && nearest->distance < BLOCKING_DISTANCE;
  };
  return input;
}
}  // namespace crane::skills

#endif  // CRANE_ROBOT_SKILLS__BALL_APPROACH_INPUT_HPP_
