// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 転がるボールの予測を、等減速の閉形式と突き合わせて固定する。
// 予測の入口が複数あるので、入口どうしが同じ値を返すことも確かめる。

#include <gtest/gtest.h>

#include <cmath>
#include <crane_physics/ball_info.hpp>
#include <crane_physics/ball_physics_model.hpp>
#include <crane_physics/pass_kick.hpp>

namespace crane
{
namespace
{
constexpr double INITIAL_SPEED = 2.0;
constexpr double TOLERANCE = 1e-9;

auto makeRollingBall() -> Ball
{
  Ball ball;
  ball.pos = Point(0.0, 0.0);
  ball.vel = Point(INITIAL_SPEED, 0.0);
  ball.pos_z = 0.0;
  ball.vel_z = 0.0;
  ball.detected = true;
  ball.state = Ball::State::ROLLING;
  return ball;
}

TEST(BallRollingPrediction, DefaultDecelerationMatchesPassKick)
{
  const Ball ball = makeRollingBall();
  EXPECT_DOUBLE_EQ(ball.getPhysicsModel()->getDeceleration(), pass_kick::kDefaultDeceleration);
}

TEST(BallRollingPrediction, StopTimeAndMaxDistanceFollowConstantDeceleration)
{
  const Ball ball = makeRollingBall();
  const double decel = ball.getPhysicsModel()->getDeceleration();

  EXPECT_NEAR(ball.getStopTime(), INITIAL_SPEED / decel, TOLERANCE);
  EXPECT_NEAR(ball.getMaxDistance(), INITIAL_SPEED * INITIAL_SPEED / (2.0 * decel), TOLERANCE);
}

TEST(BallRollingPrediction, PositionAndVelocityFollowConstantDeceleration)
{
  const Ball ball = makeRollingBall();
  const double decel = ball.getPhysicsModel()->getDeceleration();

  for (const double t : {0.0, 0.5, 1.0, 3.0}) {
    EXPECT_NEAR(ball.getPredictedPosition(t).x(), INITIAL_SPEED * t - 0.5 * decel * t * t, 1e-6)
      << "t=" << t;
    EXPECT_NEAR(ball.getPredictedPosition(t).y(), 0.0, TOLERANCE);
    EXPECT_NEAR(ball.getPredictedVelocity(t).x(), INITIAL_SPEED - decel * t, 1e-6) << "t=" << t;
  }
}

TEST(BallRollingPrediction, StaysAtStopPointAfterStopTime)
{
  const Ball ball = makeRollingBall();
  const double after_stop = ball.getStopTime() + 5.0;

  EXPECT_NEAR(ball.getPredictedPosition(after_stop).x(), ball.getMaxDistance(), 1e-6);
  EXPECT_NEAR(ball.getPredictedVelocity(after_stop).norm(), 0.0, 1e-6);
}

// 同じ到達時間を Ball と pass_kick が別々に実装している。
// Ball 側の公開の入口は、軌道上の最近点までの時間を返す。
TEST(BallRollingPrediction, TimeToReachDistanceMatchesPassKick)
{
  const Ball ball = makeRollingBall();
  const double decel = ball.getPhysicsModel()->getDeceleration();

  for (const double distance : {0.5, 2.0, 5.0}) {
    const auto time = ball.getTimeToReachClosestPointFrom(Point(distance, 0.0));
    ASSERT_TRUE(time.has_value()) << "distance=" << distance;
    EXPECT_NEAR(*time, rollingTravelTime(distance, INITIAL_SPEED, decel), 1e-9)
      << "distance=" << distance;
    EXPECT_NEAR(ball.getPredictedPosition(*time).x(), distance, 1e-6) << "distance=" << distance;
  }
}

// 停止点ちょうどは届く。到達時間は停止時刻になる。
TEST(BallRollingPrediction, StopPointIsReachedAtStopTime)
{
  const Ball ball = makeRollingBall();

  const auto time = ball.getTimeToReachClosestPointFrom(Point(ball.getMaxDistance(), 0.0));
  ASSERT_TRUE(time.has_value());
  EXPECT_NEAR(*time, ball.getStopTime(), 1e-6);
}

// 軌道の線分は、ボールが止まる位置で切れる。守備のシュート判定がこれを使う。
TEST(BallRollingPrediction, TrajectorySegmentEndsAtStopPoint)
{
  const Ball ball = makeRollingBall();

  const Segment far = ball.getTrajectorySegmentByDistance(20.0);
  EXPECT_NEAR((far.second - far.first).norm(), ball.getMaxDistance(), 1e-6);

  const double near_distance = 0.5 * ball.getMaxDistance();
  const Segment near = ball.getTrajectorySegmentByDistance(near_distance);
  EXPECT_NEAR((near.second - near.first).norm(), near_distance, 1e-6);
}

// 届かない距離の表し方は実装ごとに違う。Ball は空、pass_kick は無限大を返す。
TEST(BallRollingPrediction, UnreachableDistanceIsReportedDifferently)
{
  const Ball ball = makeRollingBall();
  const double decel = ball.getPhysicsModel()->getDeceleration();
  const double beyond = ball.getMaxDistance() + 0.5;

  EXPECT_FALSE(ball.getTimeToReachClosestPointFrom(Point(beyond, 0.0)).has_value());
  EXPECT_TRUE(std::isinf(rollingTravelTime(beyond, INITIAL_SPEED, decel)));
}

TEST(BallRollingPrediction, SequenceAndSegmentUseTheSamePrediction)
{
  const Ball ball = makeRollingBall();

  const auto sequence = ball.getBallSequence(3.0, 0.1);
  ASSERT_EQ(sequence.size(), 31u);
  for (const auto & [point, time] : sequence) {
    EXPECT_NEAR((point - ball.getPredictedPosition(time)).norm(), 0.0, TOLERANCE) << "t=" << time;
  }

  const Segment segment = ball.getTrajectorySegmentByTime(1.0);
  EXPECT_NEAR((segment.first - ball.pos).norm(), 0.0, TOLERANCE);
  EXPECT_NEAR((segment.second - ball.getPredictedPosition(1.0)).norm(), 0.0, TOLERANCE);
}

// 予測は state で分岐する。速度があっても STOPPED なら動かないものとして扱う。
TEST(BallRollingPrediction, StoppedStateIgnoresVelocity)
{
  Ball ball = makeRollingBall();
  ball.state = Ball::State::STOPPED;

  EXPECT_NEAR((ball.getPredictedPosition(1.0) - ball.pos).norm(), 0.0, TOLERANCE);
  EXPECT_DOUBLE_EQ(ball.getStopTime(), 0.0);
  EXPECT_DOUBLE_EQ(ball.getMaxDistance(), 0.0);
}
}  // namespace
}  // namespace crane

TEST(ParabolicLandingTime, DescendingRootIsLandingTime)
{
  // 高さ 1 m から初速 0 で落ちる: t = sqrt(2 / 9.81)
  const auto fall = crane::parabolicLandingTime(1.0, 0.0, -9.81);
  ASSERT_TRUE(fall.has_value());
  EXPECT_NEAR(*fall, std::sqrt(2.0 / 9.81), 1e-9);

  // 地面から上向き 2 m/s: 上がって戻るまで 2 * 2 / 9.81
  const auto hop = crane::parabolicLandingTime(0.0, 2.0, -9.81);
  ASSERT_TRUE(hop.has_value());
  EXPECT_NEAR(*hop, 4.0 / 9.81, 1e-9);
}

TEST(ParabolicLandingTime, AlreadyLandedIsZeroAndUnreachableIsEmpty)
{
  // 地面で下向き: すでに着地している
  const auto landed = crane::parabolicLandingTime(0.0, -1.0, -9.81);
  ASSERT_TRUE(landed.has_value());
  EXPECT_DOUBLE_EQ(*landed, 0.0);

  // 地面より 1 m 下から上向き 2 m/s: 最高点は 0.2 m しか上がらず、地面に届かない
  EXPECT_FALSE(crane::parabolicLandingTime(-1.0, 2.0, -9.81).has_value());
}

TEST(BallRollingPrediction, FlyingSequenceKeepsRollingAfterLanding)
{
  crane::Ball ball;
  ball.pos = crane::Point(0.0, 0.0);
  ball.vel = crane::Point(2.0, 0.0);
  ball.pos_z = 0.5;
  ball.vel_z = 0.0;
  ball.state = crane::Ball::State::FLYING;

  const double landing_time = std::sqrt(2.0 * 0.5 / 9.81);
  const auto sequence = ball.getBallSequence(2.0, 0.1);
  ASSERT_FALSE(sequence.empty());
  for (const auto & [point, time] : sequence) {
    EXPECT_NEAR((point - ball.getPredictedPosition(time)).norm(), 0.0, 1e-9) << "t=" << time;
  }
  // 着地後も着地点に留まらず、転がって先へ進む
  EXPECT_GT(sequence.back().first.x(), 2.0 * landing_time + 0.5);
}
