// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// Atlas 用の位置指令 → 極座標速度変換（CM4 の位置制御と経路追従の移植）を ROS なしで固定する。

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "crane_sender/atlas_position_control.hpp"

using namespace crane::atlas_position_control;  // NOLINT

namespace
{
Input baseInput()
{
  Input in;
  in.position = {0.0, 0.0};
  in.target = {1.0, 0.0};
  in.linear_velocity_limit = 3.0;
  return in;
}

Path straightPath(double end_speed = 0.0)
{
  Path p;
  p.valid = true;
  p.vertices = {{0.0, 0.0}, {2.0, 0.0}};
  p.tolerances = {0.0, 0.0};
  p.end_speed = end_speed;
  return p;
}

// 0,0 → 1,0 → 1,1（直角）
Path cornerPath()
{
  Path p;
  p.valid = true;
  p.vertices = {{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}};
  p.tolerances = {0.0, 0.1, 0.0};
  p.end_speed = 0.0;
  return p;
}
}  // namespace

TEST(AtlasPositionControl, MovesTowardTargetWithKp)
{
  Controller c;
  Config cfg;
  auto in = baseInput();
  in.target = {0.2, 0.0};  // kp·e = 0.4、制動エンベロープ sqrt(2·3·0.2)=1.09 より小さい
  const auto out = c.compute(in, cfg);
  ASSERT_TRUE(out.valid);
  EXPECT_NEAR(0.4, out.velocity_r, 1e-9);
  EXPECT_NEAR(0.0, out.velocity_theta, 1e-9);
}

TEST(AtlasPositionControl, DirectionFollowsFieldFrame)
{
  Controller c;
  auto in = baseInput();
  in.target = {0.0, 0.2};
  const auto out = c.compute(in, Config{});
  EXPECT_NEAR(M_PI / 2.0, out.velocity_theta, 1e-9);
}

TEST(AtlasPositionControl, BrakingEnvelopeAndLimitCapSpeed)
{
  Controller c;
  Config cfg;
  auto in = baseInput();
  in.target = {10.0, 0.0};
  in.linear_velocity_limit = 2.0;
  EXPECT_NEAR(2.0, c.compute(in, cfg).velocity_r, 1e-9);  // 上限で頭打ち
  in.linear_velocity_limit = 5.0;
  in.target = {0.5, 0.0};  // kp·e = 1.0、エンベロープ sqrt(2·3·0.5)=1.732
  EXPECT_NEAR(1.0, c.compute(in, cfg).velocity_r, 1e-9);
  cfg.kp = 20.0;  // kp·e=10 > エンベロープ
  EXPECT_NEAR(std::sqrt(2.0 * 3.0 * 0.5), c.compute(in, cfg).velocity_r, 1e-9);
}

TEST(AtlasPositionControl, TerminalVelocityIsAddedAsFeedforward)
{
  Controller c;
  auto in = baseInput();
  in.target = {0.2, 0.0};
  in.terminal_velocity = {0.5, 0.0};
  const auto out = c.compute(in, Config{});
  EXPECT_NEAR(0.9, out.velocity_r, 1e-9);  // 0.4 + 0.5（エンベロープ sqrt(0.25+1.2)=1.2）
}

TEST(AtlasPositionControl, StopsInsideToleranceWithoutFeedforward)
{
  Controller c;
  auto in = baseInput();
  in.target = {0.005, 0.0};
  const auto out = c.compute(in, Config{});
  EXPECT_TRUE(out.valid);
  EXPECT_TRUE(out.at_target);
  EXPECT_DOUBLE_EQ(0.0, out.velocity_r);
}

TEST(AtlasPositionControl, NonFiniteOrUnsetInputGivesInvalidZero)
{
  Controller c;
  auto in = baseInput();
  in.position.x = std::numeric_limits<double>::quiet_NaN();
  auto out = c.compute(in, Config{});
  EXPECT_FALSE(out.valid);
  EXPECT_DOUBLE_EQ(0.0, out.velocity_r);

  in = baseInput();
  in.target = {-32.767, 0.0};  // ゼロ埋めの未設定値
  EXPECT_FALSE(c.compute(in, Config{}).valid);

  in = baseInput();
  in.terminal_velocity = {-32.767, -32.767};  // 未設定の終端速度は 0 として P 制御を続ける
  in.target = {0.2, 0.0};
  out = c.compute(in, Config{});
  EXPECT_TRUE(out.valid);
  EXPECT_NEAR(0.4, out.velocity_r, 1e-9);
}

TEST(AtlasPositionControl, ZeroVelocityLimitStops)
{
  Controller c;
  auto in = baseInput();
  in.linear_velocity_limit = 0.0;
  EXPECT_DOUBLE_EQ(0.0, c.compute(in, Config{}).velocity_r);
}

TEST(AtlasPositionControl, StraightPathUsesLookaheadAndStopsAtEnd)
{
  Controller c;
  Config cfg;
  auto in = baseInput();
  in.target = {0.3, 0.0};  // 基本指令（経路があればこちらは使われない）
  in.path = straightPath();
  in.position = {1.0, 0.0};
  const auto out = c.compute(in, cfg);
  EXPECT_TRUE(out.used_path);
  // 目標は 0.3 m 先（1.3）。終点まで 1.0 m なので上限は sqrt(2·1.2·1.0)=1.549
  EXPECT_NEAR(1.549, out.speed_limit, 1e-3);
  EXPECT_NEAR(0.0, out.velocity_theta, 1e-9);
  EXPECT_GT(out.velocity_r, 0.0);
  EXPECT_LE(out.velocity_r, out.speed_limit + 1e-9);
}

TEST(AtlasPositionControl, TargetDoesNotPassFinalVertex)
{
  Controller c;
  auto in = baseInput();
  in.path = straightPath();
  in.position = {1.9, 0.0};
  const auto out = c.compute(in, Config{});
  EXPECT_TRUE(out.used_path);
  EXPECT_NEAR(0.1, out.remaining, 1e-9);  // 目標は終点（2.0）で止まる
}

TEST(AtlasPositionControl, CornerLimitsSpeedBeforeVertex)
{
  Controller c;
  Config cfg;
  auto in = baseInput();
  in.path = cornerPath();
  in.position = {0.5, 0.0};
  in.linear_velocity_limit = 3.0;
  const auto out = c.compute(in, cfg);
  EXPECT_TRUE(out.used_path);
  // 直角: R=min(0.1·cos45/(1-cos45), 1/(2·tan45)) = 0.2414、v=sqrt(1.3·0.2414)=0.560
  // 頂点まで 0.5 m: sqrt(0.560²+2·1.2·0.5)=1.2304
  EXPECT_NEAR(1.2304, out.speed_limit, 2e-3);
}

TEST(AtlasPositionControl, SegmentDoesNotGoBackwards)
{
  Controller c;
  Config cfg;
  auto in = baseInput();
  in.path = cornerPath();
  // 頂点 1 を越えて区間 1 へ（許容 0.1 m 以内で通過済み）
  in.position = {0.95, 0.05};
  auto out = c.compute(in, cfg);
  EXPECT_TRUE(out.used_path);
  // その後、頂点付近へ戻る向きにずれても、区間 1（+y 向き）のまま
  in.position = {0.97, 0.01};
  out = c.compute(in, cfg);
  EXPECT_TRUE(out.used_path);
  EXPECT_GT(out.velocity_theta, 0.0);  // +y 側へ向かう
}

TEST(AtlasPositionControl, InvalidPathFallsBackToSubgoal)
{
  Controller c;
  auto in = baseInput();
  in.target = {0.2, 0.0};
  in.path = straightPath();
  in.path.vertices = {{0.0, 0.0}, {1.0, 0.0}, {1.01, 0.0}};  // 区間 2 が 5 cm 未満
  in.path.tolerances = {0, 0, 0};
  auto out = c.compute(in, Config{});
  EXPECT_FALSE(out.used_path);
  EXPECT_NEAR(0.4, out.velocity_r, 1e-9);

  in.path = straightPath(10.0);  // 終点速度が上限超え
  EXPECT_FALSE(c.compute(in, Config{}).used_path);

  in.path = straightPath();
  in.path.vertices[1].x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(c.compute(in, Config{}).used_path);
}

TEST(AtlasPositionControl, UsePathFalseIgnoresPath)
{
  Controller c;
  Config cfg;
  cfg.use_path = false;
  auto in = baseInput();
  in.target = {0.2, 0.0};
  in.path = straightPath();
  const auto out = c.compute(in, cfg);
  EXPECT_FALSE(out.used_path);
  EXPECT_NEAR(0.4, out.velocity_r, 1e-9);
}

TEST(AtlasPositionControl, OvershootingStopEndpointStillReturns)
{
  Controller c;
  auto in = baseInput();
  in.path = straightPath();
  in.position = {2.03, 0.0};  // 終点を 3 cm 行き過ぎ
  const auto out = c.compute(in, Config{});
  EXPECT_TRUE(out.used_path);
  EXPECT_FALSE(out.at_target);
  EXPECT_GT(out.velocity_r, 0.0);
  EXPECT_NEAR(M_PI, std::fabs(out.velocity_theta), 1e-9);  // -x（終点）へ戻る
}

TEST(AtlasPositionControl, ReplanWithSameVertexCountRestartsFromFirstSegment)
{
  Controller c;
  Config cfg;
  auto in = baseInput();
  in.path = cornerPath();
  in.position = {0.95, 0.05};  // 頂点 1 を通過して区間 1 へ
  (void)c.compute(in, cfg);
  // 世代が変わり、同じ頂点数で別の経路（最初に +y の回避頂点）へ再計画
  in.path.generation = 1;
  in.path.vertices = {{0.95, 0.05}, {0.95, 0.5}, {2.0, 0.5}};
  const auto out = c.compute(in, cfg);
  EXPECT_TRUE(out.used_path);
  EXPECT_NEAR(M_PI / 2.0, out.velocity_theta, 1e-6);  // 新経路の区間 0（+y）から追従する
}

TEST(AtlasPositionControl, PathFarFromPositionIsRejected)
{
  Controller c;
  auto in = baseInput();
  in.target = {0.2, 0.0};
  in.path = straightPath();
  in.position = {1.0, 0.6};  // 折れ線から 0.6 m（CM4 は 0.5 m 超で使わない）
  EXPECT_FALSE(c.compute(in, Config{}).used_path);
  in.position = {1.0, 0.4};
  EXPECT_TRUE(c.compute(in, Config{}).used_path);
}

namespace
{
// 0,0 → 1,0（停止点、許容誤差 0）→ 1,1
Path stopPointPath()
{
  Path p = cornerPath();
  p.tolerances = {0.0, 0.0, 0.0};
  return p;
}
}  // namespace

TEST(AtlasPositionControl, StopPointIsNotPassedUntilStoppedThenProceeds)
{
  Controller c;
  Config cfg;
  auto in = baseInput();
  in.path = stopPointPath();
  double t = 0.0;
  // 停止点の手前（5 cm 超）では、速度上限 0 のまま区間 0 にとどまる
  in.position = {0.9, 0.0};
  in.now_s = t;
  auto out = c.compute(in, cfg);
  EXPECT_TRUE(out.used_path);
  EXPECT_NEAR(0.0, out.velocity_theta, 1e-9);
  // 停止点の上に静止し、到着が成立した周期の次の周期で通過済みになり、区間 1（+y）へ進む
  in.position = {1.0, 0.0};
  for (int i = 0; i < 6; ++i) {
    t += 0.02;
    in.now_s = t;
    out = c.compute(in, cfg);
  }
  EXPECT_TRUE(out.used_path);
  EXPECT_GT(out.velocity_theta, 0.0);  // +y（π/2）へ向かう
}

TEST(AtlasPositionControl, StopPointNearTimeoutAlsoPasses)
{
  Controller c;
  Config cfg;
  auto in = baseInput();
  in.path = stopPointPath();
  in.position = {0.97, 0.0};  // 停止点の 3 cm 手前で止まる（到着許容 1 cm の外）
  double t = 0.0;
  Output out;
  for (int i = 0; i < 40; ++i) {  // 0.8 秒
    in.now_s = t;
    out = c.compute(in, cfg);
    t += 0.02;
  }
  EXPECT_TRUE(out.used_path);
  EXPECT_GT(out.velocity_theta, 0.0);  // 近傍に 0.5 秒留まったので通過済み → 区間 1
}
