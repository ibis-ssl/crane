// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_LOCAL_PLANNER__BRAKING_VELOCITY_HPP_
#define CRANE_LOCAL_PLANNER__BRAKING_VELOCITY_HPP_

#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace crane
{

/// 目標までの位置差から、減速して止まれる希望速度を計算する。
///
/// 軸ごとの制動則（x, y を別々に sqrt(2·a·|d|) とする）は、0 付近で勾配が無限大になる。
/// 横ずれが数 cm あるだけで、残り距離より大きな速度成分になり、目標付近で方向が暴れる。
/// 距離のノルムで速さを決め、方向は位置差の向きにすると、速度成分は位置差の成分に比例する。
///
/// @param position_diff 目標位置 - 現在位置 [m]
/// @param deceleration 減速度 [m/s^2]
/// @param final_approach_gain 目標付近の速さを gain·距離 [m/s] 以下にする係数 [1/s]。
///        sqrt 則は距離 0 付近で急すぎ、実機の指令応答の遅れ（約 0.2 s）と組み合わさって振動する。
///        0 以下なら使わない
inline auto computeBrakingVelocityNorm(
  const Eigen::Vector2d & position_diff, double deceleration, double final_approach_gain)
  -> Eigen::Vector2d
{
  const double distance = position_diff.norm();
  if (!(distance > 1e-9)) {
    return Eigen::Vector2d::Zero();
  }
  double speed = std::sqrt(2.0 * deceleration * distance);
  if (final_approach_gain > 0.0) {
    speed = std::min(speed, final_approach_gain * distance);
  }
  return position_diff / distance * speed;
}

}  // namespace crane

#endif  // CRANE_LOCAL_PLANNER__BRAKING_VELOCITY_HPP_
