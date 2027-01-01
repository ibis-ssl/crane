// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_skills/ball_orbit.hpp>
#include <deque>

namespace crane::skills
{
namespace
{
struct OrbitResult
{
  double time = 0.0;
  double min_distance = 1.0;
  double max_distance = 0.0;
  double max_lateral = 0.0;
  bool aligned = false;
};

/// 指令が遅れて届き、加速に限界のある機体で、回り終わるまでを追う。
/// 遅れと加速は、対戦のシミュレータでの実測に合わせた（向きは位置より速く動く）。
/// 遅れを入れないと、向きだけが先に回って球が横へ外れる失敗を見つけられない。
auto simulate(double turn, const Vector2 & ball_velocity, double initial_distance) -> OrbitResult
{
  constexpr double DT = 0.01;
  constexpr double ACCELERATION = 3.0;
  constexpr double ANGULAR_ACCELERATION = 45.0;
  constexpr int POSITION_DELAY = 10;
  constexpr int THETA_DELAY = 8;

  OrbitResult result;
  Point ball = Point::Zero();
  Point position(-initial_distance, 0.0);
  Vector2 velocity = ball_velocity;
  double theta = 0.0;
  double omega = 0.0;
  std::deque<BallOrbitPlan> commands;
  for (int i = 0; i < 250; ++i) {
    commands.push_front(planBallOrbit(
      {.robot_position = position,
       .robot_velocity = velocity,
       .ball_position = ball,
       .ball_velocity = ball_velocity,
       .kick_angle = turn},
      BallOrbitConfig{}));
    const int count = static_cast<int>(commands.size());
    if (count > POSITION_DELAY) {
      const auto & plan = commands[POSITION_DELAY];
      const Vector2 to_target = plan.target - position;
      const double speed = std::min(
        plan.max_speed,
        std::sqrt(
          plan.terminal_speed * plan.terminal_speed + 2.0 * ACCELERATION * to_target.norm()));
      const Vector2 change = to_target.normalized() * speed - velocity;
      velocity += change * std::min(1.0, ACCELERATION * DT / std::max(change.norm(), 1e-9));
    }
    if (count > THETA_DELAY) {
      const double error = getAngleDiff(commands[THETA_DELAY].target_theta, theta);
      const double target_omega = std::copysign(
        std::min({10.0 * std::abs(error), std::sqrt(ANGULAR_ACCELERATION * std::abs(error)), 10.0}),
        error);
      omega +=
        std::clamp(target_omega - omega, -ANGULAR_ACCELERATION * DT, ANGULAR_ACCELERATION * DT);
    }
    position += velocity * DT;
    ball += ball_velocity * DT;
    theta = normalizeAngle(theta + omega * DT);

    const Vector2 to_ball = ball - position;
    result.time += DT;
    result.min_distance = std::min(result.min_distance, to_ball.norm());
    result.max_distance = std::max(result.max_distance, to_ball.norm());
    result.max_lateral =
      std::max(result.max_lateral, std::abs(to_ball.dot(getNormVec(theta + M_PI_2))));
    if (
      std::abs(getAngleDiff(turn, theta)) < deg2rad(3.0) &&
      std::abs(getAngleDiff(turn, getAngle(to_ball))) < deg2rad(8.0)) {
      result.aligned = true;
      break;
    }
  }
  return result;
}
}  // namespace

TEST(BallOrbitTest, KeepsBallInFrontWhileTurning)
{
  for (const double turn_deg : {-170.0, -90.0, -45.0, 45.0, 90.0, 170.0}) {
    for (const Vector2 & ball_velocity : {Vector2(0.0, 0.0), Vector2(-0.3, 0.0)}) {
      const auto result = simulate(deg2rad(turn_deg), ball_velocity, 0.11);
      SCOPED_TRACE(
        "turn " + std::to_string(turn_deg) + " ball " + std::to_string(ball_velocity.x()));
      EXPECT_TRUE(result.aligned);
      EXPECT_GT(result.min_distance, 0.085);
      EXPECT_LT(result.max_distance, 0.15);
      EXPECT_LT(result.max_lateral, 0.05);  // 球が機体の口の幅に収まっている
    }
  }
}

// 球へ速く近づいている間も、先読みした位置が球を通り越して、目標が反対側へ移ることはない
TEST(BallOrbitTest, StaysOnNearSideWhileApproachingFast)
{
  const auto plan = planBallOrbit(
    {.robot_position = Point(-0.11, 0.0),
     .robot_velocity = Vector2(0.9, 0.0),
     .kick_angle = M_PI_2},
    BallOrbitConfig{});
  EXPECT_LT(plan.target.x(), -0.05);
  EXPECT_LT(plan.target.y(), 0.0);  // 上へ蹴るので、球の下へ回る
}

// 指定した向きへ動く球には、先回りして付いていかない。離れた球に追いつく速さは残す
TEST(BallOrbitTest, DoesNotFollowBallTowardBlockedDirection)
{
  BallOrbitInput input{
    .robot_position = Point(0.0, -0.11),
    .robot_velocity = Vector2(0.0, 0.5),
    .ball_velocity = Vector2(0.0, 0.5),
    .kick_angle = M_PI_2};
  const auto follow = planBallOrbit(input, BallOrbitConfig{});
  input.no_follow_direction = Vector2(0.0, 1.0);
  const auto hold = planBallOrbit(input, BallOrbitConfig{});
  EXPECT_GT(follow.target.y(), -0.05);
  EXPECT_NEAR(hold.target.y(), -0.11, 1e-6);
  EXPECT_NEAR(hold.terminal_speed, 0.0, 1e-6);
  EXPECT_GT(hold.max_speed, 0.5);

  // 反対向き（内側）へ動く球には、これまでどおり付いていく
  input.robot_velocity = input.ball_velocity = Vector2(0.0, -0.5);
  const auto inward = planBallOrbit(input, BallOrbitConfig{});
  EXPECT_LT(inward.target.y(), -0.15);
  EXPECT_NEAR(inward.terminal_speed, 0.5, 1e-6);
}

// 球から離れていても、球を横切らずに、近づきながら回る
TEST(BallOrbitTest, SpiralsInWithoutCrossingBall)
{
  const auto result = simulate(deg2rad(170.0), Vector2(0.0, 0.0), 0.25);
  EXPECT_TRUE(result.aligned);
  EXPECT_GT(result.min_distance, 0.085);
}
}  // namespace crane::skills
