// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_local_planner/braking_velocity.hpp>

namespace crane
{
namespace
{
constexpr double kDecel = 8.0;

// 従来の軸ごとの制動則（比較用）
Eigen::Vector2d perAxis(const Eigen::Vector2d & d)
{
  auto f = [](double v) {
    return std::abs(v) > 1e-9 ? std::copysign(std::sqrt(2.0 * kDecel * std::abs(v)), v) : 0.0;
  };
  return {f(d.x()), f(d.y())};
}
}  // namespace

TEST(BrakingVelocityNorm, ZeroDistanceGivesZero)
{
  const auto v = computeBrakingVelocityNorm({0.0, 0.0}, kDecel, 0.0);
  EXPECT_DOUBLE_EQ(0.0, v.norm());
}

TEST(BrakingVelocityNorm, PointsTowardTargetWithSqrtSpeed)
{
  const Eigen::Vector2d d(0.3, 0.4);  // 距離 0.5
  const auto v = computeBrakingVelocityNorm(d, kDecel, 0.0);
  EXPECT_NEAR(std::sqrt(2.0 * kDecel * 0.5), v.norm(), 1e-9);
  EXPECT_NEAR(0.0, v.x() * d.y() - v.y() * d.x(), 1e-9);  // 方向は位置差と平行
  EXPECT_GT(v.dot(d), 0.0);
}

TEST(BrakingVelocityNorm, SmallCrossTrackErrorDoesNotDominate)
{
  // 目標まで y に 5 cm、x に 2.6 cm ずれている場合。従来は x 成分が 0.64 m/s と大きく、
  // 方向が目標の向きから大きくずれた。ノルム基準では、成分比は位置差の成分比と同じになる
  const Eigen::Vector2d d(-0.026, 0.05);
  const auto old_v = perAxis(d);
  const auto new_v = computeBrakingVelocityNorm(d, kDecel, 0.0);
  EXPECT_NEAR(d.x() / d.y(), new_v.x() / new_v.y(), 1e-9);
  EXPECT_GT(std::abs(old_v.x() / old_v.y()), std::abs(d.x() / d.y()) * 1.3);
}

TEST(BrakingVelocityNorm, ContinuousAcrossOvershootNoDirectionNoise)
{
  // 目標を行き過ぎて符号が反転しても、速さは連続（距離が小さいほど小さい）
  const auto before = computeBrakingVelocityNorm({0.0, 0.01}, kDecel, 5.0);
  const auto after = computeBrakingVelocityNorm({0.0, -0.01}, kDecel, 5.0);
  EXPECT_NEAR(before.norm(), after.norm(), 1e-12);
  EXPECT_LT(before.norm(), 0.06);  // gain 5 → 0.05 m/s。距離 1 cm で小さい
}

TEST(BrakingVelocityNorm, FinalApproachGainCapsSpeedNearTarget)
{
  const double gain = 5.0;
  // 近い: 線形側（gain·距離）が小さい
  EXPECT_NEAR(gain * 0.1, computeBrakingVelocityNorm({0.0, 0.1}, kDecel, gain).norm(), 1e-9);
  // 遠い: sqrt 側が小さい（交点は 2·a/gain² = 0.64 m）
  EXPECT_NEAR(
    std::sqrt(2.0 * kDecel * 2.0), computeBrakingVelocityNorm({0.0, 2.0}, kDecel, gain).norm(),
    1e-9);
  // gain 0 以下は無効（sqrt のみ）
  EXPECT_NEAR(
    std::sqrt(2.0 * kDecel * 0.1), computeBrakingVelocityNorm({0.0, 0.1}, kDecel, 0.0).norm(),
    1e-9);
}

TEST(BrakingVelocityNorm, NeverExceedsBrakingCapability)
{
  // どの距離でも、速さ² ≤ 2·a·距離（その減速度で止まれる）
  for (double dist : {0.001, 0.01, 0.05, 0.3, 1.0, 3.0}) {
    for (double gain : {0.0, 3.0, 5.0, 10.0}) {
      const double v = computeBrakingVelocityNorm({0.0, dist}, kDecel, gain).norm();
      EXPECT_LE(v * v, 2.0 * kDecel * dist + 1e-9);
    }
  }
}

}  // namespace crane
