// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <crane_robot_skills/kick_old.hpp>
#include <magic_enum/magic_enum.hpp>

namespace crane::skills
{
namespace
{
constexpr double PIVOT_START_ANGLE = deg2rad(20.0);
constexpr double PIVOT_END_ANGLE = deg2rad(8.0);
constexpr double PIVOT_LOOKAHEAD = deg2rad(40.0);  // 旋回の目標を、どれだけ先に置くか
constexpr std::chrono::duration<double> PIVOT_TIMEOUT{1.5};
}  // namespace

std::string KickOld::getStateName(int s)
{
  return std::string(magic_enum::enum_name(static_cast<KickOldState>(s)));
}

void KickOld::initialize()
{
  using S = KickOldState;
  auto s = [](S state) { return static_cast<int>(state); };

  setParameter("target", Point(0, 0));
  setParameter("kick_power", 0.7f);
  setParameter("use_target_kick_speed", false);
  setParameter("target_kick_speed", 2.0);
  setParameter("use_target_chip_distance", false);
  setParameter("target_chip_distance", 2.0);
  setParameter("chip_kick", false);
  setParameter("with_dribble", false);
  setParameter("dribble_power", 0.3f);
  setParameter("angle_threshold_deg", 15.0f);
  setParameter("around_interval", 0.15f);
  setParameter("go_around_ball", true);
  setParameter("moving_speed_threshold", 0.2);
  setParameter("kicked_speed_threshold", 1.5);
  setParameter("enable_pivot_turn", false);
  setParameter("pivot_dribble_power", 0.5);

  addStateFunction(s(S::ENTRY_POINT), [this]() {
    visualizer->text()
      .position(robot()->pose.pos.x() - 0.5, robot()->pose.pos.y() + 0.5)
      .text("KickOld::ENTRY_POINT")
      .fill("white")
      .fontSize(100)
      .build();
    return Status::RUNNING;
  });

  addTransition(s(S::ENTRY_POINT), s(S::AROUND_BALL_AND_KICK), [this]() { return true; });

  addStateFunction(s(S::AROUND_BALL_AND_KICK), [this]() {
    auto target = getParameter<Point>("target");
    Point ball_pos = world_model()->ball().pos;
    visualizer->line()
      .start(ball_pos)
      .end(ball_pos + (target - ball_pos).normalized() * 1.0)
      .stroke("blue")
      .strokeWidth(10)
      .build();

    constexpr double SWITCH_DISTANCE = 0.5;
    visualizer->circle()
      .center(ball_pos)
      .radius(SWITCH_DISTANCE)
      .stroke("yellow")
      .strokeWidth(10)
      .build();

    if (robot()->getDistance(ball_pos) > SWITCH_DISTANCE) {
      visualizer->text()
        .position(robot()->pose.pos.x() - 0.5, robot()->pose.pos.y() + 0.5)
        .text("KickOld::AROUND_BALL(遠い)")
        .fill("white")
        .fontSize(100)
        .build();
      // 遠距離フェーズ: ボール後方の固定点へ向かいつつ角度を合わせる
      command
        ->setTargetPosition(
          keepOutOfGoalPost(ball_pos + (ball_pos - target).normalized() * 0.3, ball_pos))
        .lookAtFrom(target, ball_pos);
      return Status::RUNNING;
    } else {
      visualizer->text()
        .position(robot()->pose.pos.x() - 0.5, robot()->pose.pos.y() + 0.5)
        .text("KickOld::AROUND_BALL（近い）")
        .fill("white")
        .fontSize(100)
        .build();

      // 近距離フェーズ: ロボット相対の move_direction ベクトルで回り込む
      using boost::math::constants::degree;
      constexpr double ratio = 1.7;

      double move_direction = getAngle(target - robot()->pose.pos) +
                              (getAngleDiff(
                                getAngle(world_model()->ball().pos - robot()->pose.pos),
                                getAngle(target - robot()->pose.pos))) *
                                ratio;
      Vector2 move_vec = getNormVec(move_direction);

      // 蹴る前の球の横速度はキックの後も残るので、その分だけ狙う向きを逆へずらす
      double kick_theta = getAngle(target - ball_pos);
      if (getParameter<bool>("use_target_kick_speed") && !getParameter<bool>("chip_kick")) {
        constexpr double MAX_CORRECTION = 15. * degree<double>();
        const Vector2 left = getNormVec(kick_theta + M_PI_2);
        const double lateral_ratio = world_model()->ball().vel.dot(left) / straightKickSpeed();
        kick_theta -= std::clamp(
          std::asin(std::clamp(lateral_ratio, -1., 1.)), -MAX_CORRECTION, MAX_CORRECTION);
      }

      const double position_angle_error =
        std::abs(getAngleDiff(getAngle(target - ball_pos), getAngle(ball_pos - robot()->pose.pos)));
      // 回り込みの途中で遠くを狙うと、横へ動いたまま球に着く。向きと位置の両方がそろってから押し込む
      const double move_vec_gain =
        std::abs(getAngleDiff(kick_theta, robot()->pose.theta)) < 2.5 * degree<double>() &&
            position_angle_error < 20. * degree<double>()
          ? 0.4
          : 0.25;

      // キック方向に対して横の、球との相対速度を打ち消す
      const Vector2 kick_dir = (target - ball_pos).normalized();
      const Vector2 relative_vel = robot()->vel.linear - world_model()->ball().vel;
      const Vector2 lateral_vel = relative_vel - kick_dir * relative_vel.dot(kick_dir);

      const Point kicker_target =
        robot()->pose.pos + move_vec * move_vec_gain +
        (world_model()->ball().getPredictedPosition(0.35) - world_model()->ball().pos) -
        lateral_vel * 0.05;
      command->setTargetTheta(kick_theta)
        .setTargetPosition(keepOutOfGoalPost(
          kicker_target - getNormVec(kick_theta) * robot()->getDribblerDistance(), ball_pos))
        .disableCollisionAvoidance()
        .disableBallAvoidance();

      if (position_angle_error < 20. * degree<double>()) {
        if (getParameter<bool>("chip_kick")) {
          kickWithChip();
        } else {
          kickStraight();
        }
      } else {
        command->kickStraight(0.0);
      }

      if (getParameter<bool>("with_dribble")) {
        command->withDribble(getParameter<double>("dribble_power"));
      } else {
        command->withDribble(0.0);
      }
      return Status::RUNNING;
    }
  });

  // 受け止めた球が前にあれば、離れて回り込まずに、その場で向きを変える
  addTransition(s(S::AROUND_BALL_AND_KICK), s(S::PIVOT_TURN), [this]() {
    constexpr double MAX_BALL_SPEED = 1.0;  // これより速い球は、まだ止まっていない [m/s]
    return getParameter<bool>("enable_pivot_turn") && isBallInFront(0.16, 0.04) &&
           world_model()->ball().vel.norm() < MAX_BALL_SPEED &&
           std::abs(getTurnAngle()) > PIVOT_START_ANGLE;
  });

  addStateFunction(s(S::PIVOT_TURN), [this]() {
    if (!pivot_started_at_) {
      pivot_started_at_ = std::chrono::steady_clock::now();
    }
    // 蹴る向きをいきなり目標にすると、機体は球を横切ってまっすぐ動き、球を押し出す。
    // 少し先の向きを目標にし続け、位置は今いる所から円に引いた接線の上に置いて、
    // 球との距離を保ったまま回る
    const double lead = std::clamp(getTurnAngle(), -PIVOT_LOOKAHEAD, PIVOT_LOOKAHEAD);
    const double theta = robot()->pose.theta + lead;
    const double distance = robot()->getDribblerDistance() / std::cos(lead);
    command->setTargetTheta(theta)
      .setTargetPosition(
        world_model()->ball().getPredictedPosition(0.1) - getNormVec(theta) * distance)
      .disableCollisionAvoidance()
      .disableBallAvoidance()
      .kickStraight(0.0)
      .withDribble(getParameter<double>("pivot_dribble_power"));
    command->addPlanningFactor("KickOld", "PIVOT_TURN");
    return Status::RUNNING;
  });

  // 向きがそろったか、球が離れたか、時間がかかりすぎたら、これまでの蹴り方に任せる
  addTransition(s(S::PIVOT_TURN), s(S::AROUND_BALL_AND_KICK), [this]() {
    const bool is_finished =
      std::abs(getTurnAngle()) < PIVOT_END_ANGLE || !isBallInFront(0.20, 0.08) ||
      (pivot_started_at_ && std::chrono::steady_clock::now() - *pivot_started_at_ > PIVOT_TIMEOUT);
    if (is_finished) {
      pivot_started_at_.reset();
    }
    return is_finished;
  });

  addTransition(s(S::AROUND_BALL_AND_KICK), s(S::ENTRY_POINT), [this]() {
    return world_model()->ball().isMoving(getParameter<double>("kicked_speed_threshold")) &&
           world_model()->ball().isMovingAwayFrom(robot()->pose.pos, 30.);
  });
}

auto KickOld::keepOutOfGoalPost(const Point & position, const Point & ball_pos) const -> Point
{
  constexpr double ROBOT_RADIUS = 0.09;
  constexpr double BALL_RADIUS = 0.0215;
  const double limit_x = world_model()->fieldSize().x() * 0.5 - ROBOT_RADIUS;
  const double goal_half_width = world_model()->goalSize().y() * 0.5;
  // 球がゴールの口の正面にあれば、ゴールに入っても、まっすぐ出てこられる
  const bool is_ball_beside_goal = std::abs(ball_pos.y()) > goal_half_width - ROBOT_RADIUS;
  const bool is_near_goal = std::min(std::abs(ball_pos.y()), std::abs(robot()->pose.pos.y())) <
                            goal_half_width + ROBOT_RADIUS;
  // 球がラインに近すぎると、手前に抑えたままでは後ろに回れない
  const bool has_space_behind_ball = std::abs(ball_pos.x()) < limit_x - BALL_RADIUS;
  if (!is_ball_beside_goal || !is_near_goal || !has_space_behind_ball) {
    return position;
  }
  return Point(std::clamp(position.x(), -limit_x, limit_x), position.y());
}

auto KickOld::isBallInFront(double max_forward, double max_lateral) const -> bool
{
  const Vector2 to_ball = world_model()->ball().pos - robot()->pose.pos;
  const Vector2 front = getNormVec(robot()->pose.theta);
  return to_ball.dot(front) > 0.0 && to_ball.dot(front) < max_forward &&
         std::abs(to_ball.dot(getVerticalVec(front))) < max_lateral;
}

auto KickOld::getTurnAngle() -> double
{
  const double kick_angle = getAngle(getParameter<Point>("target") - world_model()->ball().pos);
  return getAngleDiff(kick_angle, robot()->pose.theta);
}

auto KickOld::kickWithChip() -> void
{
  if (getParameter<bool>("use_target_chip_distance")) {
    command->setKickWithChipTargetDistance(getParameter<double>("target_chip_distance"));
  } else {
    command->kickWithChip(getParameter<double>("kick_power"));
  }
}

auto KickOld::straightKickSpeed() -> double
{
  // 蹴った後の球速は、蹴る前の球速にキックの速さが足されたものになる。
  // 前進して球を押しながら蹴ると、審判の上限（6.5 m/s）を超えるので、前進の分だけ弱める
  constexpr double MAX_BALL_SPEED = 6.2;
  constexpr double MIN_KICK_SPEED = 2.0;
  const Vector2 forward_dir = getNormVec(robot()->pose.theta);
  const double forward_speed = std::max(
    {0.0, robot()->vel.linear.dot(forward_dir), world_model()->ball().vel.dot(forward_dir)});
  return std::min(
    std::max(getParameter<double>("target_kick_speed"), 0.1),
    std::max(MIN_KICK_SPEED, MAX_BALL_SPEED - forward_speed));
}

auto KickOld::kickStraight() -> void
{
  if (getParameter<bool>("use_target_kick_speed")) {
    command->setKickStraightTargetSpeed(straightKickSpeed());
  } else {
    command->kickStraight(getParameter<double>("kick_power"));
  }
}
}  // namespace crane::skills
