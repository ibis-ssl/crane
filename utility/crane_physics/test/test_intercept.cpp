// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_physics/intercept.hpp>
#include <crane_physics/pass_interception.hpp>
#include <crane_physics/travel_time.hpp>

namespace crane
{
namespace
{
constexpr RobotMotionProfile PROFILE{2.0, 3.0};
}  // namespace

// slack はボール到達時刻 − ロボット到達時刻。正ならロボットが先に着く。
TEST(InterceptTest, SlackIsBallTimeMinusRobotTime)
{
  const Point point(1.0, 0.0);
  const Point robot_pos(0.0, 0.0);
  const Vector2 robot_vel(0.0, 0.0);
  const double robot_time = getTravelTime(robot_pos, robot_vel, point, PROFILE);

  const auto early = evaluateIntercept(point, robot_time + 0.4, robot_pos, robot_vel, PROFILE);
  EXPECT_DOUBLE_EQ(early.robot_time, robot_time);
  EXPECT_NEAR(early.slack(), 0.4, 1e-12);
  EXPECT_TRUE(early.isReachable());

  const auto late = evaluateIntercept(point, robot_time - 0.4, robot_pos, robot_vel, PROFILE);
  EXPECT_NEAR(late.slack(), -0.4, 1e-12);
  EXPECT_FALSE(late.isReachable());
  // 余裕を見込めば届く扱いになる
  EXPECT_TRUE(late.isReachable(0.5));
}

// 同着は「先に着ける」に含めない。
TEST(InterceptTest, TieIsNotReachable)
{
  const Point point(1.0, 0.0);
  const Point robot_pos(0.0, 0.0);
  const Vector2 robot_vel(0.0, 0.0);
  const double robot_time = getTravelTime(robot_pos, robot_vel, point, PROFILE);

  EXPECT_FALSE(evaluateIntercept(point, robot_time, robot_pos, robot_vel, PROFILE).isReachable());
}

// 寄り方を指定しなければ、直線で到達する時間になる。
TEST(InterceptTest, DefaultApproachIsStraightTravel)
{
  const Point point(3.0, 0.0);
  const Point robot_pos(0.0, 0.0);
  const Vector2 robot_vel(0.3, -0.1);

  const auto candidate = evaluateIntercept(point, 1.0, robot_pos, robot_vel, PROFILE);
  EXPECT_DOUBLE_EQ(
    candidate.robot_time, getTravelTimeTrapezoidal(robot_pos, robot_vel, point, 2.0, 3.0));
}

// ボールの後ろから寄るときは、回り込みのぶん到達時間が延びる。
TEST(InterceptTest, ApproachFromBehindAddsCirclingTime)
{
  const Point point(3.0, 0.0);
  const Point robot_pos(0.0, 0.0);
  const Vector2 robot_vel(0.0, 0.0);
  const InterceptApproach from_behind{.ball_velocity = Vector2(1.0, 0.0), .circling_radius = 0.15};

  const auto straight = evaluateIntercept(point, 1.0, robot_pos, robot_vel, PROFILE);
  const auto circling = evaluateIntercept(point, 1.0, robot_pos, robot_vel, PROFILE, from_behind);
  EXPECT_GT(circling.robot_time, straight.robot_time);
  EXPECT_DOUBLE_EQ(
    circling.robot_time, getTravelTimeWithApproachPenalty(
                           robot_pos, robot_vel, point, Vector2(1.0, 0.0), 2.0, 3.0, 0.15));
}

// 減速の上限を別に指定すると、到達時間に反映される。
TEST(InterceptTest, SeparateDecelerationIsUsed)
{
  const Point point(1.0, 0.0);
  const Point robot_pos(0.0, 0.0);
  const Vector2 robot_vel(0.0, 0.0);

  const auto symmetric =
    evaluateIntercept(point, 1.0, robot_pos, robot_vel, RobotMotionProfile{2.0, 10.0});
  const auto hard_brake =
    evaluateIntercept(point, 1.0, robot_pos, robot_vel, RobotMotionProfile{2.0, 10.0, 8.0});
  EXPECT_LT(hard_brake.robot_time, symmetric.robot_time);
}

// パスの迎撃評価は逆向きの符号（敵の到達時間 − ボール到達時間）を返す。
// 共通の見積もりに寄せても、その値は変わらない。
TEST(InterceptTest, PassInterceptionKeepsEnemyMinusBallSign)
{
  const Point origin(0.0, 0.0);
  const Point target(4.0, 0.0);
  const StraightPassFlight flight{.initial_speed = 4.0, .deceleration = 0.36};
  const Point enemy_pos(2.0, 3.0);
  const Vector2 enemy_vel(0.0, 0.0);

  // 経路の 1 点だけを評価させる
  const PassPathRange range{.along_min = 2.0, .along_max = 2.0 + 1e-9};
  const double result = straightPassInterceptionSlack(
    origin, target, flight, enemy_pos, enemy_vel, PROFILE.max_acceleration, PROFILE.max_velocity,
    range);

  const double enemy_time = getTravelTime(enemy_pos, enemy_vel, Point(2.0, 0.0), PROFILE);
  const double ball_time = rollingTravelTime(2.0, 4.0, 0.36);
  EXPECT_NEAR(result, enemy_time - ball_time, 1e-6);
  EXPECT_GT(result, 0.0);  // 敵は間に合わない
}

}  // namespace crane
