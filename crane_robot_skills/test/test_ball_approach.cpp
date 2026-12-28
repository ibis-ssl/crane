// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_robot_skills/ball_approach.hpp>
#include <limits>

namespace crane::skills
{
namespace
{
constexpr double DECELERATION = 0.36;

// 一定の減速度で転がるボール
struct RollingBall
{
  Point position;
  Vector2 velocity;

  auto stopTime() const -> double { return velocity.norm() / DECELERATION; }
  auto positionAt(double t) const -> Point
  {
    if (velocity.norm() < 1e-9) return position;
    t = std::min(t, stopTime());
    return position + velocity.normalized() * (velocity.norm() * t - 0.5 * DECELERATION * t * t);
  }
  auto velocityAt(double t) const -> Vector2
  {
    if (velocity.norm() < 1e-9 || t >= stopTime()) return Vector2::Zero();
    return velocity.normalized() * (velocity.norm() - DECELERATION * t);
  }
};

auto makeInput(const RollingBall & ball, const Point & robot) -> BallApproachInput
{
  BallApproachInput in;
  in.ball_position = [ball](double t) { return ball.positionAt(t); };
  in.ball_velocity = [ball](double t) { return ball.velocityAt(t); };
  in.ball_stop_time = ball.stopTime();
  in.robot_position = robot;
  return in;
}
}  // namespace

// 向かってくるボール: 軌道上で、ボールに正対して待つ
TEST(BallApproachTest, HeadOnBallIsMetFacingIt)
{
  const RollingBall ball{Point(0.0, 0.0), Vector2(2.0, 0.0)};
  const auto plan = planBallTrap(makeInput(ball, Point(3.0, 0.3)), {});
  ASSERT_TRUE(plan);
  EXPECT_TRUE(plan->reachable);
  EXPECT_NEAR(plan->contact.y(), 0.0, 1e-9);
  EXPECT_NEAR(std::abs(getAngleDiff(plan->target_theta, M_PI)), 0.0, 1e-9);
  EXPECT_NEAR(plan->target.x(), plan->contact.x() + 0.1115, 1e-9);
  EXPECT_FALSE(plan->needs_ball_avoidance);
  EXPECT_DOUBLE_EQ(plan->terminal_speed, 0.0);
}

// 横切るボール: 余裕がちょうど margin になる、最も早い点を選ぶ
TEST(BallApproachTest, CrossingBallIsMetAtTheEarliestPointInTime)
{
  const RollingBall ball{Point(-2.0, 0.0), Vector2(2.0, 0.0)};
  const BallApproachConfig config;
  const auto plan = planBallTrap(makeInput(ball, Point(0.0, 1.5)), config);
  ASSERT_TRUE(plan);
  EXPECT_TRUE(plan->reachable);
  EXPECT_NEAR(plan->slack(), config.margin, 0.01);
}

// 離れていくボール: 追いつけるのは止まった後。前に回らず、着いた側から向き合う
TEST(BallApproachTest, BallRunningAwayIsMetWhereItStops)
{
  const RollingBall ball{Point(0.0, 0.0), Vector2(1.5, 0.0)};
  BallApproachConfig config;
  config.profile = {2.5, 0.6};
  const auto plan = planBallTrap(makeInput(ball, Point(-1.0, 0.0)), config);
  ASSERT_TRUE(plan);
  EXPECT_TRUE(plan->reachable);
  EXPECT_NEAR((plan->contact - ball.positionAt(ball.stopTime())).norm(), 0.0, 1e-3);
  EXPECT_NEAR(plan->target_theta, 0.0, 1e-9);
}

// 前へ回り込めるボール: 今のボールをよけて通る
TEST(BallApproachTest, OvertakingRobotKeepsBallAvoidance)
{
  const RollingBall ball{Point(0.0, 0.0), Vector2(0.6, 0.0)};
  const auto plan = planBallTrap(makeInput(ball, Point(-0.4, 0.02)), {});
  ASSERT_TRUE(plan);
  ASSERT_GT(plan->target.x(), plan->contact.x());
  EXPECT_TRUE(plan->needs_ball_avoidance);
}

// 間に合わないうえ、止まる前に外へ出るボール: 最も遅れの小さい点へ向かう
TEST(BallApproachTest, UnreachableBallGivesTheLeastLatePoint)
{
  const RollingBall ball{Point(0.0, 0.0), Vector2(5.0, 0.0)};
  auto in = makeInput(ball, Point(1.0, 4.0));
  in.is_allowed = [](const Point & p) { return p.x() < 3.0; };
  const auto plan = planBallTrap(in, {});
  ASSERT_TRUE(plan);
  EXPECT_FALSE(plan->reachable);
  EXPECT_LT(plan->contact.x(), 3.0);
  EXPECT_GT(plan->contact.x(), 2.5);
}

TEST(BallApproachTest, StoppedBallIsApproachedFromTheRobotSide)
{
  const RollingBall ball{Point(1.0, 1.0), Vector2::Zero()};
  const auto plan = planBallTrap(makeInput(ball, Point(1.0, 0.0)), {});
  ASSERT_TRUE(plan);
  EXPECT_TRUE(plan->reachable);
  EXPECT_NEAR((plan->target - Point(1.0, 1.0 - 0.1115)).norm(), 0.0, 1e-9);
  EXPECT_NEAR(plan->target_theta, M_PI_2, 1e-9);
}

// ボールが予測からずれて止まっても、古い予測の点に留まらず、今のボールへ寄る
TEST(BallApproachTest, StaleContactIsNotKeptWhenBallStopsElsewhere)
{
  auto in = makeInput({Point(0.56, 0.0), Vector2::Zero()}, Point(0.40, 0.0));
  in.previous_contact = Point(0.512, 0.0);
  const auto plan = planBallTrap(in, {});
  ASSERT_TRUE(plan);
  EXPECT_NEAR((plan->contact - Point(0.56, 0.0)).norm(), 0.0, 1e-9);
  EXPECT_NEAR(plan->target.x(), 0.56 - 0.1115, 1e-9);
}

// 敵に遮られる先と、触れてはいけない場所は選ばない
TEST(BallApproachTest, BlockedAndForbiddenPointsAreNotChosen)
{
  const RollingBall ball{Point(0.0, 0.0), Vector2(2.0, 0.0)};
  auto in = makeInput(ball, Point(3.0, 1.0));
  in.is_blocked = [](const Point & p) { return p.x() > 1.0; };
  auto plan = planBallTrap(in, {});
  ASSERT_TRUE(plan);
  EXPECT_LE(plan->contact.x(), 1.0);

  in.is_allowed = [](const Point &) { return false; };
  EXPECT_FALSE(planBallTrap(in, {}));
}

TEST(BallApproachTest, NanBallGivesNoPlan)
{
  auto in = makeInput({Point(0.0, 0.0), Vector2(1.0, 0.0)}, Point(1.0, 0.0));
  in.ball_position = [](double) { return Point(std::numeric_limits<double>::quiet_NaN(), 0.0); };
  EXPECT_FALSE(planBallTrap(in, {}));
}

// 蹴り返しでは、横方向に残るボールの速度を足すと、ちょうど狙う向きになる角度を向く
TEST(BallApproachTest, RedirectSendsBallToTarget)
{
  for (const double from_deg : {-60.0, -30.0, 0.0, 30.0, 43.0, 120.0}) {
    for (const double speed : {0.5, 1.6, 4.0, 6.0}) {
      constexpr double KICK_SPEED = 3.9;
      constexpr double OUT_ANGLE = 2.9;  // ±180 度をまたぐ
      const Vector2 velocity = -getNormVec(OUT_ANGLE + deg2rad(from_deg)) * speed;
      const double theta = getRedirectAngle(velocity, OUT_ANGLE, KICK_SPEED);
      const Vector2 front = getNormVec(theta);
      const Vector2 lateral = velocity - front * velocity.dot(front);
      EXPECT_NEAR(getAngleDiff(getAngle(front * KICK_SPEED + lateral), OUT_ANGLE), 0.0, 1e-3)
        << from_deg << " deg, " << speed << " m/s";
    }
  }
}

// 横から来るボールでは、狙う先とボールの来る側の間を向く。止まったボールでは、狙う先を向く
TEST(BallApproachTest, RedirectFacesBetweenTargetAndBall)
{
  auto in = makeInput({Point(0.0, 0.0), Vector2(2.0, 0.0)}, Point(2.0, 0.0));
  auto plan = planBallTrap(in, {});
  in.redirect_target = Point(plan->contact.x(), 100.0);
  plan = planBallTrap(in, {});
  ASSERT_TRUE(plan);
  EXPECT_GT(plan->target_theta, deg2rad(95.0));
  EXPECT_LT(plan->target_theta, deg2rad(135.0));

  // 機体から見て、ボールが横へ流れていく側へ 12 mm ずれて待つ
  const Vector2 front = getNormVec(plan->target_theta);
  const Vector2 left(-front.y(), front.x());
  const Vector2 to_robot = plan->target - plan->contact;
  EXPECT_NEAR(to_robot.dot(front), -0.1115, 1e-9);
  EXPECT_NEAR(std::abs(to_robot.dot(left)), 0.012, 1e-9);
  EXPECT_GT(to_robot.dot(left) * in.ball_velocity(plan->ball_time).dot(left), 0.0);

  in = makeInput({Point(0.0, 0.0), Vector2::Zero()}, Point(-1.0, 0.5));
  in.redirect_target = Point(3.0, 0.0);
  plan = planBallTrap(in, {});
  ASSERT_TRUE(plan);
  EXPECT_NEAR(plan->target_theta, 0.0, 1e-9);
}

// 仮定した運動の上限どおりに動く機体で毎周期計画し直すと、触れる点が動き回らず、
// ボールが来る前に着いて、触れる直前に同じ向きへ下がり始める
TEST(BallApproachTest, ReplanningConvergesAndCushions)
{
  for (const auto & start :
       {Point(3.0, 0.8), Point(1.0, -1.2), Point(2.0, 0.0), Point(0.5, 0.6), Point(-1.5, 0.8)}) {
    RollingBall ball{Point(-1.0, 0.0), Vector2(2.0, 0.0)};
    const BallApproachConfig config;
    Point robot = start;
    Vector2 velocity = Vector2::Zero();
    std::optional<Point> previous;
    int switches = 0;
    bool cushioned = false;
    constexpr double DT = 1.0 / 60.0;
    for (int i = 0; i < 300 && !cushioned; ++i) {
      auto in = makeInput(ball, robot);
      in.robot_velocity = velocity;
      in.previous_contact = previous;
      const auto plan = planBallTrap(in, config);
      ASSERT_TRUE(plan);
      if (previous && (plan->contact - *previous).norm() > 0.02) {
        ++switches;
      }
      previous = plan->contact;
      cushioned = plan->terminal_speed > 0.0;
      if (cushioned) {
        // ボールはまだ触れていない
        EXPECT_GT((ball.position - robot).norm(), config.contact_distance);
        EXPECT_GT(plan->target.x(), robot.x());
      }
      // 残りの距離で止まれる速さを目指し、加速の上限の範囲で速度を変える
      const Vector2 to_target = plan->target - robot;
      const double limit = config.profile.max_acceleration;
      const Vector2 desired =
        to_target.norm() > 1e-6
          ? Vector2(to_target.normalized() * std::sqrt(2.0 * 0.9 * limit * to_target.norm()))
          : Vector2::Zero();
      velocity += clampNorm(desired - velocity, limit * DT);
      robot += velocity * DT;
      const Point ball_next = ball.positionAt(DT);
      ball.velocity = ball.velocityAt(DT);
      ball.position = ball_next;
    }
    EXPECT_TRUE(cushioned) << start.transpose();
    // 後ろから追うときは、並走しながらその場で受けられると分かって、点が近くなることがある
    const bool from_behind = start.x() < -1.0;
    EXPECT_LE(switches, from_behind ? 1 : 0) << start.transpose();
  }
}
}  // namespace crane::skills
