// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_PHYSICS__ROBOT_MOTION_PROFILE_HPP_
#define CRANE_PHYSICS__ROBOT_MOTION_PROFILE_HPP_

namespace crane
{

/**
 * @brief ロボットの到達時間を見積もるときに仮定する運動の上限
 *
 * 判断（間に合うか、どちらが先に着くか）のための見積もりに使う。
 * 経路計画や制御の上限（local planner の planning_acceleration など）とは別物。
 */
struct RobotMotionProfile
{
  /// 加速の上限 [m/s^2]
  double max_acceleration;
  /// 最高速度 [m/s]
  double max_velocity;
  /// 減速の上限 [m/s^2]。0 以下のときは加速の上限と同じ値を使う。
  double max_deceleration = 0.0;
};

/**
 * @brief 用途ごとの運動プロファイル
 *
 * 値は用途ごとにばらばらだった直書きの定数を、そのまま名前付きで集めたもの。
 * 値そのものは実測に基づいていない。見直すときは、ここを起点に呼び出し元を追うこと。
 */
namespace motion_profiles
{
/// 味方がボールに先着できるか（slack）の見積もり。SlackTimeConfig の既定。
inline constexpr RobotMotionProfile FRIEND_INTERCEPT{2.5, 5.0};

/// 味方が指令の上限で動いたときの見積もり。パスの線を横切る味方の判定に使う。
/// local planner が INPLAY 中に解決する上限（planning_acceleration 5.0、max_vel 5.0）に揃えている。
inline constexpr RobotMotionProfile PASS_RECEIVER{5.0, 5.0};

/// 敵がパスを迎撃できるかの見積もり。味方より高めに置き、安全側に倒している。
inline constexpr RobotMotionProfile ENEMY_INTERCEPT{3.0, 5.5};

/// 敵が短時間でどこまで動くかの見積もり（脅威度、シュートコースの遮蔽予測）。
inline constexpr RobotMotionProfile ENEMY_SHORT_MOVE{3.0, 2.0};

/// キーパーが前進守備の位置へ出るときの見積もり。控えめに置いている。
inline constexpr RobotMotionProfile GOALIE_ADVANCE{0.5, 2.0};
}  // namespace motion_profiles

}  // namespace crane
#endif  // CRANE_PHYSICS__ROBOT_MOTION_PROFILE_HPP_
