// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_skills/around_ball_path.hpp>

namespace crane::skills
{
constexpr double TOUCH = 0.09 + 0.0215;
const AroundBallPathConfig CONFIG;

// 静止したボールの周りのどこから始めても、押し込む前の区間はボールに触れない
TEST(AroundBallPath, KeepsClearOfBallFromEveryDirection)
{
  const Point ball(0.3, -0.2);
  for (int kick_deg = 0; kick_deg < 360; kick_deg += 45) {
    const Vector2 kick = getNormVec(deg2rad(static_cast<double>(kick_deg)));
    for (int deg = 0; deg < 360; deg += 5) {
      const Point robot = ball + getNormVec(deg2rad(static_cast<double>(deg))) * 0.5;
      const auto path = planAroundBall(robot, ball, {0.0, 0.0}, kick, 1.0, CONFIG);
      ASSERT_GE(path.vertices.size(), 1u);
      ASSERT_LE(path.vertices.size(), 3u);  // 機体の位置を足して、経路パケットの上限 4 頂点に収まる
      Point from = robot;
      const size_t clear_count = path.vertices.size() - (path.pushing ? 1 : 0);
      for (size_t i = 0; i < clear_count; ++i) {
        const Segment segment{from, path.vertices[i]};
        EXPECT_GT(getClosestPointAndDistance(ball, segment).distance, TOUCH)
          << "kick=" << kick_deg << " robot=" << deg << " segment=" << i;
        from = path.vertices[i];
      }
      // 最後はキック方向へ押し込む
      if (path.pushing) {
        EXPECT_GT((path.vertices.back() - from).normalized().dot(kick), 0.95);
      }
    }
  }
}

TEST(AroundBallPath, KeepsSideWhenDirectlyInFront)
{
  const Vector2 kick(1.0, 0.0);
  for (const double side : {-1.0, 1.0}) {
    for (const double noise : {-0.01, 0.01}) {
      const auto path = planAroundBall({0.5, noise}, {0.0, 0.0}, {0.0, 0.0}, kick, side, CONFIG);
      EXPECT_EQ(path.side, side);
      EXPECT_GT(path.vertices.front().y() * side, 0.0);
    }
  }
}

// 押し込む点は、今の位置ではなく触れる時刻のボールに合わせる
TEST(AroundBallPath, LeadsMovingBall)
{
  const Vector2 kick(1.0, 0.0);
  const auto still = planAroundBall({-0.5, 0.0}, {0.0, 0.0}, {0.0, 0.0}, kick, 1.0, CONFIG);
  const auto moving = planAroundBall({-0.5, 0.0}, {0.0, 0.0}, {0.3, 0.0}, kick, 1.0, CONFIG);
  const double lead = moving.vertices.back().x() - still.vertices.back().x();
  EXPECT_GT(lead, 0.3 * (CONFIG.response_delay + (0.5 - TOUCH) / CONFIG.average_speed));
  EXPECT_LT(lead, 0.3);
}

// 横切るボールの後ろ側を通るとき、まだ手前にいるボールからも間隔を取る
TEST(AroundBallPath, KeepsSideOffsetFromBallThatHasNotMovedYet)
{
  const Vector2 kick(0.0, 1.0);
  const Point robot(0.0, 0.25);
  const auto path = planAroundBall(robot, {0.0, 0.0}, {-0.3, 0.0}, kick, -1.0, CONFIG);
  ASSERT_GE(path.vertices.size(), 2u);
  EXPECT_EQ(path.side, -1.0);  // キック方向に対して右（+x）が、ボールの後ろ側
  const double pass_time = (path.vertices.front() - robot).norm() / CONFIG.average_speed;
  EXPECT_GE(path.vertices.front().x() + 0.3 * pass_time, CONFIG.side_offset - 0.01);
}

TEST(AroundBallPath, AimsBeyondLineToRemoveLateralError)
{
  const auto path = planAroundBall({-0.3, 0.01}, {0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, 1.0, CONFIG);
  ASSERT_EQ(path.vertices.size(), 1u);
  EXPECT_LT(path.vertices.front().y(), 0.0);
}

// 斜め前から始めるとき、直進するとボールの脇すれすれを抜けるなら、始めから横の点を通る
TEST(AroundBallPath, UsesSidePointEarlyWhenAheadOfBall)
{
  AroundBallPathConfig config;
  config.side_offset = 0.234;
  config.behind_offset = 0.261;
  config.clearance = 0.127;
  const Point robot(0.35, -0.35);
  const auto direct = planAroundBall(robot, {0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, 1.0, config);
  EXPECT_LT(direct.vertices.front().x(), -0.2);
  config.ahead_clearance = 0.16;
  const auto wide = planAroundBall(robot, {0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, 1.0, config);
  EXPECT_NEAR(wide.vertices.front().x(), 0.0, 1e-6);
  EXPECT_NEAR(wide.vertices.front().y(), -config.side_offset, 1e-6);
}

// 逃げるボールの横を回るとき、先へ動いたボールだけでなく、今のボールからも間隔を取る
TEST(AroundBallPath, KeepsClearOfCurrentBallWhenBallMovesAway)
{
  AroundBallPathConfig config;
  config.side_offset = 0.234;
  config.behind_offset = 0.261;
  config.clearance = 0.127;
  config.ahead_clearance = 0.16;
  const Point ball(0.0, 0.0);
  const Vector2 ball_vel(0.18, 0.17);
  const Vector2 kick(1.0, 0.0);
  const auto near = planAroundBall({0.31, -0.29}, ball, ball_vel, kick, -1.0, config);
  EXPECT_GT(near.vertices.front().y(), -config.side_offset + 0.01);
  config.relative_clearance = true;
  const auto far = planAroundBall({0.31, -0.29}, ball, ball_vel, kick, -1.0, config);
  EXPECT_LE(far.vertices.front().y(), -config.side_offset + 1e-6);

  // 横を過ぎた後は、前へ戻らずに外へ離れる
  const auto passed = planAroundBall({-0.05, -0.12}, ball, ball_vel, kick, -1.0, config);
  EXPECT_LT(passed.vertices.front().y(), -0.12);
  EXPECT_LE(passed.vertices.front().x(), -0.05 + 1e-6 + ball_vel.x() * 0.5);
}

TEST(AroundBallPath, KeepsSideUntilClearlyOnOtherSide)
{
  AroundBallPathConfig config;
  config.side_switch = 0.12;
  const Vector2 kick(1.0, 0.0);
  EXPECT_EQ(planAroundBall({0.4, -0.10}, {0.0, 0.0}, {0.0, 0.0}, kick, 1.0, config).side, 1.0);
  EXPECT_EQ(planAroundBall({0.4, -0.14}, {0.0, 0.0}, {0.0, 0.0}, kick, 1.0, config).side, -1.0);
}

// 線に入る幅と出る幅が違うので、境目の横ずれで回り込みと行き来しない
TEST(KickLineFollower, KeepsFollowingUntilExitLateral)
{
  const KickLineConfig config;
  const Vector2 kick(1.0, 0.0);
  const double between = (config.enter_lateral + config.exit_lateral) / 2;
  KickLineFollower follower;
  const auto update = [&](double back, double lateral) {
    return follower.update(
      {-back, lateral}, {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}, kick, 0.016, config);
  };
  EXPECT_FALSE(update(0.2, between));
  EXPECT_TRUE(update(0.2, config.enter_lateral - 0.01));
  EXPECT_TRUE(update(0.2, between));
  EXPECT_FALSE(update(0.2, config.exit_lateral + 0.01));
  EXPECT_FALSE(update(0.2, between));
  EXPECT_FALSE(update(-0.2, 0.0));  // ボールの前にいるときは追わない
}

// 横ずれが残っている間は、ボールに触れない位置で待つ
TEST(KickLineFollower, WaitsBehindBallUntilAligned)
{
  const KickLineConfig config;
  KickLineFollower follower;
  const auto wait =
    follower.update({-0.2, 0.03}, {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, 0.016, config);
  ASSERT_TRUE(wait);
  EXPECT_FALSE(wait->pushing);
  EXPECT_LT(wait->target.x(), -TOUCH);
  const auto push =
    follower.update({-0.12, 0.0}, {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, 0.016, config);
  ASSERT_TRUE(push);
  EXPECT_TRUE(push->pushing);
  EXPECT_GT(push->target.x(), -TOUCH);
}

// 線へ近づく途中では補正をためず、横へ動いている間は押し込まない
TEST(KickLineFollower, DoesNotOvershootLine)
{
  KickLineConfig config;
  config.integral_zone = 0.025;
  config.push_lateral_speed = 0.12;
  KickLineFollower follower;
  std::optional<KickLineFollower::Output> out;
  for (int i = 0; i < 20; ++i) {
    out = follower.update({-0.2, 0.04}, {0, 0}, {0, 0}, {0, 0}, {1, 0}, 0.016, config);
  }
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->target.y(), 0.0, 1e-9);
  out = follower.update({-0.15, 0.0}, {0.1, -0.3}, {0, 0}, {0, 0}, {1, 0}, 0.016, config);
  EXPECT_FALSE(out->pushing);
  out = follower.update({-0.15, 0.0}, {0.1, -0.05}, {0, 0}, {0, 0}, {1, 0}, 0.016, config);
  EXPECT_TRUE(out->pushing);
}

// 残り続ける横ずれの分だけ目標を反対側へ動かす。量には上限がある
TEST(KickLineFollower, IntegratesRemainingLateralErrorWithinLimit)
{
  const KickLineConfig config;
  KickLineFollower follower;
  std::optional<KickLineFollower::Output> out;
  for (int i = 0; i < 1000; ++i) {
    out =
      follower.update({-0.2, 0.02}, {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, 0.016, config);
  }
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->target.y(), -config.integral_limit, 1e-9);
}
}  // namespace crane::skills
