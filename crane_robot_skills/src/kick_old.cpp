// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <crane_robot_skills/kick_old.hpp>
#include <magic_enum/magic_enum.hpp>
#include <rclcpp/rclcpp.hpp>

namespace crane::skills
{
namespace
{
// 球が、蹴る向きからこの角度以内の前方にあれば蹴ってよい
constexpr double KICK_POSITION_ANGLE = deg2rad(20.0);
constexpr double PIVOT_START_ANGLE = deg2rad(20.0);
constexpr double PIVOT_END_ANGLE = deg2rad(3.0);   // 終えるとすぐ蹴るので、狙いの精度になる
constexpr double PIVOT_LOOKAHEAD = deg2rad(40.0);  // 旋回の目標を、どれだけ先に置くか
// 球のまわりを回る速さの上限 [m/s]。速すぎると、加速が足りずに円の外へふくらむ
constexpr double PIVOT_MAX_SPEED = 0.5;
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

  // 先に旋回を調べる。後にすると、最初の周期に旋回前の向きで蹴ることがある
  addTransition(s(S::ENTRY_POINT), s(S::PIVOT_TURN), [this]() { return shouldStartPivot(); });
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

      const double position_angle_error = getPositionAngleError();
      // 回り込みの途中で遠くを狙うと、横へ動いたまま球に着く。向きと位置の両方がそろってから押し込む
      const double move_vec_gain =
        std::abs(getAngleDiff(kick_theta, robot()->pose.theta)) < 2.5 * degree<double>() &&
            position_angle_error < KICK_POSITION_ANGLE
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

      if (position_angle_error < KICK_POSITION_ANGLE) {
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

  addTransition(
    s(S::AROUND_BALL_AND_KICK), s(S::PIVOT_TURN), [this]() { return shouldStartPivot(); });

  addStateFunction(s(S::PIVOT_TURN), [this]() {
    if (!pivot_started_at_) {
      pivot_started_at_ = std::chrono::steady_clock::now();
    }
    // 蹴る向きをいきなり目標にすると、機体は球を横切ってまっすぐ動き、球を押し出す。
    // 位置の目標は、今いる所から円に引いた接線の上に置き、球との距離を保ったまま回る
    const Point ball_pos = world_model()->ball().getPredictedPosition(0.1);
    const Point robot_pos = robot()->pose.pos;
    const double position_angle = getAngle(world_model()->ball().pos - robot_pos);
    const double kick_angle = getAngle(getParameter<Point>("target") - world_model()->ball().pos);
    const double lead =
      std::clamp(getAngleDiff(kick_angle, position_angle), -PIVOT_LOOKAHEAD, PIVOT_LOOKAHEAD);
    const double distance = robot()->getDribblerDistance() / std::cos(lead);
    // 向きは、機体が動いた分だけ変える。蹴る向きを目標にすると、位置より先に向きが変わり、
    // 球が正面から横へ外れる。指令の遅れの分だけ、先の位置から見た球へ向ける
    constexpr double THETA_DELAY = 0.05;  // [s]
    const Vector2 relative_vel = robot()->vel.linear - world_model()->ball().vel;
    const double theta =
      getAngle(world_model()->ball().pos - (robot_pos + relative_vel * THETA_DELAY));
    command->setTargetTheta(theta)
      .setTargetPosition(keepOutOfGoalPost(
        ball_pos - getNormVec(position_angle + lead) * distance, world_model()->ball().pos))
      .setMaxVelocity("KickOld::PIVOT_TURN", PIVOT_MAX_SPEED + world_model()->ball().vel.norm())
      .disableCollisionAvoidance()
      .disableBallAvoidance()
      .kickStraight(0.0)
      .withDribble(getParameter<double>("pivot_dribble_power"));
    command->addPlanningFactor("KickOld", "PIVOT_TURN");
    return Status::RUNNING;
  });

  // 蹴れる位置と向きになったか、球が離れたか、時間がかかりすぎたら、これまでの蹴り方に任せる
  addTransition(s(S::PIVOT_TURN), s(S::AROUND_BALL_AND_KICK), [this]() {
    const bool is_aligned =
      std::abs(getTurnAngle()) < PIVOT_END_ANGLE && getPositionAngleError() < PIVOT_END_ANGLE * 2.0;
    const bool is_timeout =
      pivot_started_at_ && std::chrono::steady_clock::now() - *pivot_started_at_ > PIVOT_TIMEOUT;
    if (!is_aligned && !is_timeout && isBallInFront(0.20, 0.08)) {
      return false;
    }
    if (pivot_started_at_) {
      const std::chrono::duration<double> elapsed =
        std::chrono::steady_clock::now() - *pivot_started_at_;
      RCLCPP_INFO(
        rclcpp::get_logger("KickOld"), "旋回終了: robot=%d %s %.2f秒",
        static_cast<int>(robot()->id),
        is_aligned   ? "完了"
        : is_timeout ? "時間切れ"
                     : "球が離れた",
        elapsed.count());
    }
    pivot_started_at_.reset();
    is_pivot_blocked_ = is_timeout;
    return true;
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

auto KickOld::shouldStartPivot() -> bool
{
  constexpr double MAX_BALL_SPEED = 1.0;  // これより速い球は、まだ止まっていない [m/s]
  if (!isBallInFront(0.16, 0.04)) {
    is_pivot_blocked_ = false;
    return false;
  }
  return getParameter<bool>("enable_pivot_turn") && !is_pivot_blocked_ &&
         world_model()->ball().vel.norm() < MAX_BALL_SPEED &&
         std::abs(getTurnAngle()) > PIVOT_START_ANGLE;
}

auto KickOld::getPositionAngleError() -> double
{
  const Point ball_pos = world_model()->ball().pos;
  return std::abs(getAngleDiff(
    getAngle(getParameter<Point>("target") - ball_pos), getAngle(ball_pos - robot()->pose.pos)));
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
