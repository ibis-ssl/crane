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
std::string KickOld::getStateName(int s)
{
  return std::string(magic_enum::enum_name(static_cast<KickOldState>(s)));
}

void KickOld::initialize()
{
  using S = KickOldState;
  auto s = [](S state) { return static_cast<int>(state); };

  command->usePositionMode();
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
      command->setTargetPosition(ball_pos + (ball_pos - target).normalized() * 0.3)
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
      auto calculateRatio =
        [](const double distance, const double min_distance, const double max_distance) {
          return (distance - min_distance) / (max_distance - min_distance);
        };

      using boost::math::constants::degree;
      double ratio =
        1.5 +
        std::clamp(
          -calculateRatio(robot()->getDistance(world_model()->ball().pos), 0.2, 1.5), -0.5, 0.);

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
        const double kick_speed = std::max(getParameter<double>("target_kick_speed"), 2.0);
        const double lateral_ratio = world_model()->ball().vel.dot(left) / kick_speed;
        kick_theta -= std::clamp(
          std::asin(std::clamp(lateral_ratio, -1., 1.)), -MAX_CORRECTION, MAX_CORRECTION);
      }

      double move_vec_gain = [&]() {
        if (std::abs(getAngleDiff(kick_theta, robot()->pose.theta)) < 2.5 * degree<double>()) {
          return 0.4;
        } else {
          return 0.2;
        }
      }();

      Vector2 ball_away_vec = (robot()->pose.pos - world_model()->ball().pos).normalized();
      double ball_away_gain = 0.0;

      // setDribblerTargetPosition は設定済みの向きから機体の位置を決めるので、向きを先に設定する
      command->setTargetTheta(kick_theta)
        .setDribblerTargetPosition(
          robot()->pose.pos + move_vec * move_vec_gain + world_model()->ball().vel * 0.5 +
          ball_away_vec * ball_away_gain)
        .disableCollisionAvoidance()
        .disableBallAvoidance();

      if (
        std::abs(
          getAngleDiff(getAngle(target - ball_pos), getAngle(ball_pos - robot()->pose.pos))) <
        20. * degree<double>()) {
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

auto KickOld::kickWithChip() -> void
{
  if (getParameter<bool>("use_target_chip_distance")) {
    command->setKickWithChipTargetDistance(getParameter<double>("target_chip_distance"));
  } else {
    command->kickWithChip(getParameter<double>("kick_power"));
  }
}

auto KickOld::kickStraight() -> void
{
  if (getParameter<bool>("use_target_kick_speed")) {
    // 蹴った後の球速は、蹴る前の球速にキックの速さが足されたものになる。
    // 前進して球を押しながら蹴ると、審判の上限（6.5 m/s）を超えるので、前進の分だけ弱める
    constexpr double MAX_BALL_SPEED = 6.2;
    constexpr double MIN_KICK_SPEED = 2.0;
    const Vector2 forward_dir = getNormVec(robot()->pose.theta);
    const double forward_speed = std::max(
      {0.0, robot()->vel.linear.dot(forward_dir), world_model()->ball().vel.dot(forward_dir)});
    command->setKickStraightTargetSpeed(
      std::min(
        getParameter<double>("target_kick_speed"),
        std::max(MIN_KICK_SPEED, MAX_BALL_SPEED - forward_speed)));
  } else {
    command->kickStraight(getParameter<double>("kick_power"));
  }
}
}  // namespace crane::skills
