// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_game_analyzer/ball_contact_time.hpp>

namespace crane
{
namespace
{
auto makeBall(const Point & position, const Vector2 & velocity) -> Ball
{
  Ball ball;
  ball.pos = position;
  ball.vel = velocity;
  ball.state = velocity.norm() > 0.0 ? Ball::State::ROLLING : Ball::State::STOPPED;
  return ball;
}

const auto anywhere = [](const Point &) { return true; };
}  // namespace

// 向かってくるボールへ加速しているロボットを、止まっているロボットより遅いとみなさない
TEST(BallContactTimeTest, ClosingInOnTheBallIsNeverSlower)
{
  const SlackTimeConfig config;
  const auto ball = makeBall(Point(0.0, 0.0), Vector2(1.2, 0.0));
  for (const double distance : {0.4, 0.8, 1.2, 2.0}) {
    const Point robot(distance, 0.0);
    const double standing = estimateBallContactTime(ball, robot, Vector2::Zero(), config, anywhere);
    const double closing =
      estimateBallContactTime(ball, robot, Vector2(-2.0, 0.0), config, anywhere);
    EXPECT_LE(closing, standing) << distance;
  }
}

// 予測期間（time_horizon）より後でも、転がっている間に追いつけるなら、その時刻を返す
TEST(BallContactTimeTest, ContactAfterTheHorizonIsFound)
{
  SlackTimeConfig config;
  config.time_horizon = 0.5;
  const auto ball = makeBall(Point(0.0, 0.0), Vector2(2.0, 0.0));
  const double time =
    estimateBallContactTime(ball, Point(3.0, 2.0), Vector2::Zero(), config, anywhere);
  EXPECT_GT(time, config.time_horizon);
  EXPECT_LT(time, ball.getStopTime() - 1.0);
}

TEST(BallContactTimeTest, StoppedBallIsTouchedAfterTravel)
{
  const SlackTimeConfig config;
  const auto ball = makeBall(Point(0.0, 0.0), Vector2::Zero());
  const double near =
    estimateBallContactTime(ball, Point(0.5, 0.0), Vector2::Zero(), config, anywhere);
  const double far =
    estimateBallContactTime(ball, Point(2.0, 0.0), Vector2::Zero(), config, anywhere);
  EXPECT_GT(near, 0.0);
  EXPECT_LT(near, far);
}

// 触れてよい場所を通らないボールでも、遅れの小さい順は保つ
TEST(BallContactTimeTest, UnreachableIsLaterThanAnyReachable)
{
  const SlackTimeConfig config;
  const auto ball = makeBall(Point(0.0, 0.0), Vector2(6.0, 0.0));
  const auto only_near = [](const Point & p) { return p.x() < 1.0; };
  const double close =
    estimateBallContactTime(ball, Point(0.5, 2.0), Vector2::Zero(), config, only_near);
  const double far =
    estimateBallContactTime(ball, Point(0.5, 4.0), Vector2::Zero(), config, only_near);
  EXPECT_GE(close, UNREACHABLE_CONTACT_TIME);
  EXPECT_LT(close, far);
}
}  // namespace crane
