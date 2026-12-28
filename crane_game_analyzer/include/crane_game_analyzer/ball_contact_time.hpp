// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_GAME_ANALYZER__BALL_CONTACT_TIME_HPP_
#define CRANE_GAME_ANALYZER__BALL_CONTACT_TIME_HPP_

#include <algorithm>
#include <crane_physics/ball_info.hpp>
#include <crane_physics/intercept.hpp>
#include <crane_physics/slack_time_config.hpp>
#include <functional>

namespace crane
{
/// どこでもボールに触れないロボットの、触れるまでの時間の下限 [s]
constexpr double UNREACHABLE_CONTACT_TIME = 20.0;

/// @brief ロボットがボールに最も早く触れるまでの時間 [s]
///
/// ボールの軌道上で先に着ける最初の点を通る時刻。なければ、止まったボールに着く時刻。
/// どちらもなければ UNREACHABLE_CONTACT_TIME 以上を返す。
/// @param is_allowed ボールに触れてよい点か（フィールドの中、ペナルティエリアの外など）
inline auto estimateBallContactTime(
  const Ball & ball, const Point & robot_position, const Vector2 & robot_velocity,
  const SlackTimeConfig & config, const std::function<bool(const Point &)> & is_allowed) -> double
{
  // 触れるだけなら、触れる点で止まらなくてよい。止まる時間を入れると、ボールへ向かって
  // 加速しているロボットほど「行き過ぎて戻る」分だけ遅く見え、途中で担当から外れる
  constexpr double NO_BRAKING = 50.0;  // [m/s^2]
  const RobotMotionProfile profile{
    config.robot_max_acceleration, config.robot_max_velocity, NO_BRAKING};
  const auto robot_time = [&](const Point & point, double time, const Vector2 & ball_velocity) {
    return evaluateIntercept(
             point, time, robot_position, robot_velocity, profile,
             {.ball_velocity = ball_velocity, .circling_radius = config.circling_radius})
      .robot_time;
  };

  const double stop_time = ball.isMoving(config.velocity_epsilon) ? ball.getStopTime() : 0.0;
  double least_delay = UNREACHABLE_CONTACT_TIME;
  for (double t = 0.0; t < stop_time; t += config.time_step) {
    const Point point = ball.getPredictedPosition(t);
    if (!is_allowed(point)) {
      continue;
    }
    const double delay = robot_time(point, t, ball.getPredictedVelocity(t)) - t;
    if (delay <= 0.0) {
      return t;
    }
    least_delay = std::min(least_delay, delay);
  }
  // 転がっている間には追いつけない。触れてよい場所で止まるなら、止まった後に触れる
  if (const Point point = ball.getPredictedPosition(stop_time); is_allowed(point)) {
    return std::max(stop_time, robot_time(point, stop_time, Vector2::Zero()));
  }
  // どこでも触れない。触れるロボットより必ず後にし、その中では遅れの小さい順に並べる
  return UNREACHABLE_CONTACT_TIME + least_delay;
}
}  // namespace crane

#endif  // CRANE_GAME_ANALYZER__BALL_CONTACT_TIME_HPP_
