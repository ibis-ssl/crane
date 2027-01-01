// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__BALL_ORBIT_HPP_
#define CRANE_ROBOT_SKILLS__BALL_ORBIT_HPP_

#include <algorithm>
#include <cmath>
#include <crane_geometry/boost_geometry.hpp>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_robot_skills/bench_env.hpp>

namespace crane::skills
{
struct BallOrbitConfig
{
  double radius = benchValue("r", 0.11);       // 機体中心と球の中心の距離 [m]。球がドリブラーに触れる距離
  double max_speed = benchValue("v", 0.5);     // 球のまわりを回る速さの上限 [m/s]
  double deceleration = benchValue("dec", 1.5);  // 回り終わりに見込む減速 [m/s^2]
  double lookahead_angle = deg2rad(benchValue("la", 40.0));  // 位置の目標を、どれだけ先に置くか [rad]
  // 指令が動きに出るまでの時間。向きのほうが位置より速く出るので、向きは控えめに先へ出す
  double position_delay = benchValue("pd", 0.1);  // [s]
  double theta_delay = benchValue("td", 0.15);    // [s]
};

struct BallOrbitInput
{
  Point robot_position = Point::Zero();
  Vector2 robot_velocity = Vector2::Zero();
  Point ball_position = Point::Zero();
  Vector2 ball_velocity = Vector2::Zero();
  double kick_angle = 0.0;  // 蹴る向き [rad]
};

struct BallOrbitPlan
{
  Point target;           // 機体中心の目標
  double target_theta;    // 機体の向き [rad]
  double max_speed;       // 速さの上限 [m/s]
  double terminal_speed;  // 目標を通り抜ける速さ [m/s]
};

/// @brief 球を正面に保ったまま、球を中心に蹴る向きまで回る、1 周期分の目標を決める
///
/// 蹴る向きをいきなり目標にすると、機体は球を横切って動き、球を押し出す。位置の目標は、
/// 球を囲む円の接線の上に置く。向きは、機体が実際に動いた分だけ変える。蹴る向きを目標に
/// すると、位置より先に向きが変わり、球が正面から横へ外れる。
inline auto planBallOrbit(const BallOrbitInput & in, const BallOrbitConfig & config)
  -> BallOrbitPlan
{
  const Vector2 relative_velocity = in.robot_velocity - in.ball_velocity;
  const Point ball = in.ball_position + in.ball_velocity * config.position_delay;
  const Point robot = in.robot_position + in.robot_velocity * config.position_delay;

  const double angle = getAngle(ball - robot);
  const double remaining = getAngleDiff(in.kick_angle, angle);
  const double lead = std::clamp(remaining, -config.lookahead_angle, config.lookahead_angle);
  const double speed = std::min(
    config.max_speed, std::sqrt(2.0 * config.deceleration * config.radius * std::abs(remaining)));

  BallOrbitPlan plan;
  plan.target = ball - getNormVec(angle + lead) * (config.radius / std::cos(lead));
  // 球が正面から見て左へ回る（角度が増える）とき、機体は右へ動く
  const Vector2 orbit_velocity = getNormVec(angle - M_PI_2) * std::copysign(speed, remaining);
  plan.terminal_speed = (orbit_velocity + in.ball_velocity).norm();
  plan.max_speed = plan.terminal_speed + 0.05;

  const Vector2 to_ball = in.ball_position - in.robot_position;
  const double current_angle = getAngle(to_ball);
  const double current_remaining = getAngleDiff(in.kick_angle, current_angle);
  const double angular_velocity = relative_velocity.dot(getNormVec(current_angle - M_PI_2)) /
                                  std::max(to_ball.norm(), config.radius);
  plan.target_theta = normalizeAngle(
    current_angle + std::clamp(
                      angular_velocity * config.theta_delay, -std::abs(current_remaining),
                      std::abs(current_remaining)));
  return plan;
}
}  // namespace crane::skills

#endif  // CRANE_ROBOT_SKILLS__BALL_ORBIT_HPP_
