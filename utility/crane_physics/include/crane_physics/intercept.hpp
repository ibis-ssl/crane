// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_PHYSICS__INTERCEPT_HPP_
#define CRANE_PHYSICS__INTERCEPT_HPP_

#include <crane_geometry/boost_geometry.hpp>
#include <crane_physics/robot_motion_profile.hpp>
#include <crane_physics/travel_time.hpp>

namespace crane
{

/// ボールへの寄り方の条件。
///
/// ボールの進行方向の後ろから寄るロボットは、ボールを追い越して前へ回り込む必要がある。
/// ball_velocity と circling_radius を与えると、その回り込みのぶんを到達時間に足す。
/// 既定（速度 0）では回り込みを考えず、直線で到達する時間になる。
/// 触れるだけでよい相手（パスを遮る敵など）には既定を使う。
struct InterceptApproach
{
  Vector2 ball_velocity = Vector2::Zero();
  double circling_radius = 0.0;
};

/// ボールの軌道上の 1 点で、ボールとロボットのどちらが先に着くかを表す。
struct InterceptCandidate
{
  Point point;
  /// ボールがこの点に着くまでの時間 [s]
  double ball_time;
  /// ロボットがこの点に着くまでの時間 [s]
  double robot_time;

  /// 先着の余裕 [s]。ボール到達時刻 − ロボット到達時刻。
  /// 正ならロボットが先に着く。負ならボールが先に通り過ぎる。
  ///
  /// 符号の向きはここで 1 つに決める。「敵が間に合わない余裕」のように逆向きで
  /// 見たい呼び出し元は、この値の符号を反転して使う。
  [[nodiscard]] auto slack() const -> double { return ball_time - robot_time; }

  /// margin [s] の余裕を見込んだうえで、ロボットが先に着けるか。
  [[nodiscard]] auto isReachable(double margin = 0.0) const -> bool
  {
    return slack() + margin > 0.0;
  }
};

/// @brief ボールが ball_time 秒後に通る点 point へ、ロボットが先に着けるかを見積もる
///
/// インターセプトと slack の見積もりは、すべてこの関数を通す。
/// ボールがその点にいつ着くか（等減速、仮のパスなど）は呼び出し元が決める。
inline auto evaluateIntercept(
  const Point & point, double ball_time, const Point & robot_pos, const Vector2 & robot_vel,
  const RobotMotionProfile & profile, const InterceptApproach & approach = {}) -> InterceptCandidate
{
  return {
    .point = point,
    .ball_time = ball_time,
    .robot_time = getTravelTimeWithApproachPenalty(
      robot_pos, robot_vel, point, approach.ball_velocity, profile.max_acceleration,
      profile.max_velocity, approach.circling_radius, profile.max_deceleration)};
}

}  // namespace crane
#endif  // CRANE_PHYSICS__INTERCEPT_HPP_
