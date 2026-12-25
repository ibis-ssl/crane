// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_skills/line_kick_path.hpp>

namespace crane::skills
{
constexpr double TOUCH = KICK_TOUCH_DISTANCE;
const AroundBallPathConfig CONFIG;

// 静止したボールの周りのどこから始めても、ボールに触れずにキック線上の後方へ着く
TEST(AroundBallPath, KeepsClearOfBallFromEveryDirection)
{
  const Point ball(0.3, -0.2);
  for (int kick_deg = 0; kick_deg < 360; kick_deg += 45) {
    const Vector2 kick = getNormVec(deg2rad(static_cast<double>(kick_deg)));
    for (int deg = 0; deg < 360; deg += 5) {
      const Point robot = ball + getNormVec(deg2rad(static_cast<double>(deg))) * 0.5;
      const auto path = planAroundBall(robot, ball, {0.0, 0.0}, kick, 1.0, CONFIG);
      ASSERT_GE(path.vertices.size(), 1u);
      ASSERT_LE(path.vertices.size(), 2u);
      Point from = robot;
      for (const auto & vertex : path.vertices) {
        EXPECT_GT(getClosestPointAndDistance(ball, Segment{from, vertex}).distance, TOUCH)
          << "kick=" << kick_deg << " robot=" << deg;
        from = vertex;
      }
      EXPECT_LT((from - (ball - kick * CONFIG.behind_offset)).norm(), 1e-6);
    }
  }
}

// 後方の点は、今の位置ではなくそこへ着く時刻のボールに合わせる
TEST(AroundBallPath, LeadsMovingBall)
{
  const Vector2 kick(1.0, 0.0);
  const auto path = planAroundBall({-0.5, 0.0}, {0.0, 0.0}, {0.3, 0.0}, kick, 1.0, CONFIG);
  const double lead = path.vertices.back().x() + CONFIG.behind_offset;
  EXPECT_GT(lead, 0.3 * CONFIG.response_delay);
  EXPECT_LT(lead, 0.3);
}

// 追いつけない速さで逃げるボールでも、狙う位置が際限なく遠くならない
TEST(AroundBallPath, LimitsPredictionForFastBall)
{
  const auto path = planAroundBall({-1.0, 0.5}, {0.0, 0.0}, {4.0, 0.0}, {1.0, 0.0}, 1.0, CONFIG);
  EXPECT_LE(path.vertices.back().x(), 4.0 * CONFIG.max_prediction);
}

// 逃げるボールの横を回るとき、先へ動いたボールだけでなく、今のボールからも間隔を取る
TEST(AroundBallPath, KeepsClearOfCurrentBallWhenBallMovesAway)
{
  const Vector2 ball_vel(0.18, 0.17);
  const Vector2 kick(1.0, 0.0);
  const auto ahead = planAroundBall({0.31, -0.29}, {0.0, 0.0}, ball_vel, kick, -1.0, CONFIG);
  ASSERT_EQ(ahead.vertices.size(), 2u);
  EXPECT_LE(ahead.vertices.front().y(), -CONFIG.side_offset + 1e-6);

  // 横を過ぎた後は、前へ戻らずに外へ離れる
  const auto passed = planAroundBall({-0.05, -0.12}, {0.0, 0.0}, ball_vel, kick, -1.0, CONFIG);
  ASSERT_EQ(passed.vertices.size(), 2u);
  EXPECT_LT(passed.vertices.front().y(), -0.12);
  EXPECT_LE(passed.vertices.front().x(), -0.05 + ball_vel.x() * 0.5);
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

TEST(AroundBallPath, KeepsSideUntilClearlyOnOtherSide)
{
  const Vector2 kick(1.0, 0.0);
  EXPECT_EQ(planAroundBall({0.4, -0.10}, {0.0, 0.0}, {0.0, 0.0}, kick, 1.0, CONFIG).side, 1.0);
  EXPECT_EQ(planAroundBall({0.4, -0.14}, {0.0, 0.0}, {0.0, 0.0}, kick, 1.0, CONFIG).side, -1.0);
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
  const KickLineConfig config;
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
