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
  // 球のすぐそばを、ドリブラーを回しながら回り込む
  setParameter("orbit_ball", false);
  setParameter("orbit_dribble_power", 0.5);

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
      orbit_started_at_.reset();
      is_orbit_blocked_ = false;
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

      if (!getParameter<bool>("orbit_ball")) {
        orbit_started_at_.reset();
        is_orbit_blocked_ = false;
      } else if (orbitBall(kick_theta)) {
        return Status::RUNNING;
      }

      const bool is_behind_ball = isBehindBall();
      // 回り込みの途中で遠くを狙うと、横へ動いたまま球に着く。向きと位置の両方がそろってから押し込む
      const double move_vec_gain =
        std::abs(getAngleDiff(kick_theta, robot()->pose.theta)) < 2.5 * degree<double>() &&
            is_behind_ball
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

      if (is_behind_ball && !is_orbit_blocked_) {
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

  addTransition(s(S::AROUND_BALL_AND_KICK), s(S::ENTRY_POINT), [this]() {
    return world_model()->ball().isMoving(getParameter<double>("kicked_speed_threshold")) &&
           world_model()->ball().isMovingAwayFrom(robot()->pose.pos, 30.);
  });
}

auto KickOld::isBehindBall() -> bool
{
  const Point ball_pos = world_model()->ball().pos;
  const double error = getAngleDiff(
    getAngle(getParameter<Point>("target") - ball_pos), getAngle(ball_pos - robot()->pose.pos));
  return std::abs(error) < deg2rad(20.0);
}

auto KickOld::orbitBall(double kick_theta) -> bool
{
  constexpr double START_ANGLE = deg2rad(20.0);
  // 球に触れたまま回るので、終えるとすぐ蹴る。ここでのずれが、そのまま狙いのずれになる
  constexpr double END_HEADING_ERROR = deg2rad(3.0);
  constexpr double END_POSITION_ERROR = deg2rad(8.0);
  // 時間切れの後は、向きがこの範囲に入るまで蹴らない
  constexpr double MAX_KICK_HEADING_ERROR = deg2rad(10.0);
  constexpr double MAX_RECEDING_SPEED = 1.5;  // [m/s]
  // タッチラインからこの距離以内では、外へ向かう球に付いていかない。対戦では、球の内側で敵と
  // 競ったまま、線の 1〜2 m 手前から球を押し出していた
  constexpr double TOUCH_LINE_DISTANCE = 2.0;  // [m]
  constexpr std::chrono::duration<double> TIMEOUT{2.0};

  const auto & ball = world_model()->ball();
  const double heading_error = std::abs(getAngleDiff(kick_theta, robot()->pose.theta));
  const double position_error =
    std::abs(getAngleDiff(kick_theta, getAngle(ball.pos - robot()->pose.pos)));
  // 球の横速度で補正した向きにそろっても、蹴ってよい位置に入っていなければ、続けて回る
  const bool is_aligned =
    heading_error < END_HEADING_ERROR && position_error < END_POSITION_ERROR && isBehindBall();
  const auto now = std::chrono::steady_clock::now();
  // 間にほかの動きが入っていたら、前の回り込みの時間を引き継がない
  constexpr std::chrono::duration<double> MAX_INTERRUPTION{0.2};
  if (orbit_updated_at_ && now - *orbit_updated_at_ > MAX_INTERRUPTION) {
    orbit_started_at_.reset();
    is_orbit_blocked_ = false;
  }
  orbit_updated_at_ = now;

  // 球が弾かれて離れていくなら、追いかけて回り続けない。転がってくる球は除かない。
  // 受け止めるまで待つと、1 台の試験で、蹴るまでの時間が縮まらなくなった
  const double receding_speed =
    (ball.vel - robot()->vel.linear).dot(getNormVec(getAngle(ball.pos - robot()->pose.pos)));
  if (receding_speed > MAX_RECEDING_SPEED) {
    orbit_started_at_.reset();
    return false;
  }

  if (!orbit_started_at_) {
    is_orbit_blocked_ &= !isBehindBall() || heading_error > MAX_KICK_HEADING_ERROR;
    if (is_orbit_blocked_ || position_error <= START_ANGLE) {
      return false;
    }
    orbit_started_at_ = now;
  }
  const std::chrono::duration<double> elapsed = now - *orbit_started_at_;
  if (is_aligned || elapsed > TIMEOUT) {
    RCLCPP_INFO(
      rclcpp::get_logger("KickOld"), "回り込み終了: robot=%d %s %.2f秒",
      static_cast<int>(robot()->id), is_aligned ? "完了" : "時間切れ", elapsed.count());
    orbit_started_at_.reset();
    is_orbit_blocked_ = !is_aligned;
    return false;
  }

  const bool is_near_touch_line =
    std::abs(ball.pos.y()) > world_model()->fieldSize().y() * 0.5 - TOUCH_LINE_DISTANCE;
  const Vector2 no_follow_direction =
    is_near_touch_line ? Vector2(0.0, std::copysign(1.0, ball.pos.y())) : Vector2(0.0, 0.0);
  const auto plan = planBallOrbit(
    {.robot_position = robot()->pose.pos,
     .robot_velocity = robot()->vel.linear,
     .ball_position = ball.pos,
     .ball_velocity = ball.vel,
     .kick_angle = kick_theta,
     .no_follow_direction = no_follow_direction},
    BallOrbitConfig{});
  command->setTargetTheta(plan.target_theta)
    .setTargetPosition(keepOutOfGoalPost(plan.target, ball.pos))
    .setMaxVelocity("KickOld::orbitBall", plan.max_speed)
    .setTerminalVelocity(plan.terminal_speed)
    .disableCollisionAvoidance()
    .disableBallAvoidance()
    .kickStraight(0.0)
    .withDribble(getParameter<double>("orbit_dribble_power"));
  command->addPlanningFactor("KickOld", "ORBIT");
  return true;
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
  // 同じ条件でも球速は標準偏差で約 0.5 m/s ばらつくので、上限より低く抑える
  constexpr double MAX_BALL_SPEED = 5.9;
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
