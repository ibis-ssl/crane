// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <crane_robot_skills/line_kick.hpp>
#include <vector>

namespace crane::skills
{
void LineKick::initialize()
{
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
}

auto LineKick::update() -> Status
{
  constexpr double OBSERVATION_LEAD = 0.132;  // 観測が古いぶん、機体とボールを先へ進める時間 [s]
  constexpr double BEHIND_SPEED = 0.138;      // 後方の点に着くときの速さ [m/s]
  constexpr double PUSH_SPEED = 0.213;        // ボールに対する押し込みの速さ [m/s]
  constexpr double WAIT_SPEED = 0.02;         // 押し込む前に待つ点での、ボールに対する速さ [m/s]
  // ボールにこれより近ければ、押し込むときにキックの指令を出す [m]
  constexpr double PUSH_DISTANCE = 0.3;
  // ボールにこれより近ければ、衝突回避を切る。
  // 相手がボールのそばにいると、回避が働いて後方の点に入れない [m]
  constexpr double NO_AVOIDANCE_DISTANCE = 0.5;

  auto & planner_config = command->getEditableMsg().local_planner_config;
  if (!world_model()->getMsg().ball_info.detected) {
    // 見失った位置へ押し込まない
    line_follower_.reset();
    planner_config.disable_collision_avoidance = false;
    command->stopHere().kickStraight(0.0).withDribble(0.0);
    return Status::RUNNING;
  }

  const auto now = std::chrono::steady_clock::now();
  const double elapsed = std::chrono::duration<double>(now - last_update_).count();
  last_update_ = now;
  AroundBallPathConfig path_config;
  if (elapsed > 0.2) {  // 間が空いたら、前の回り込みの続きとみなさない
    line_follower_.reset();
    path_config.side_switch = 0.03;
  }

  const Point ball_pos = world_model()->ball().pos;
  const Vector2 ball_vel = world_model()->ball().vel;
  const Vector2 to_target = getParameter<Point>("target") - ball_pos;
  const Vector2 kick_dir =
    to_target.norm() > 1e-6 ? Vector2(to_target.normalized()) : getNormVec(robot()->pose.theta);
  const Point robot_pos = robot()->pose.pos + robot()->vel.linear * OBSERVATION_LEAD;
  const Vector2 rel = robot_pos - (ball_pos + ball_vel * OBSERVATION_LEAD);

  std::vector<Point> vertices;
  double end_speed = BEHIND_SPEED;
  const auto line = line_follower_.update(
    rel, robot()->vel.linear - ball_vel, ball_pos, ball_vel, kick_dir, std::min(elapsed, 0.05),
    KickLineConfig());
  if (line) {
    vertices = {line->target};
    // 経路の終わりの速さは最後の区間の向きにしか効かないので、キック方向の成分だけを足す
    end_speed = std::max(0.0, ball_vel.dot(kick_dir)) + (line->pushing ? PUSH_SPEED : WAIT_SPEED);
  } else {
    const auto path = planAroundBall(
      robot_pos, ball_pos + ball_vel * OBSERVATION_LEAD, ball_vel, kick_dir, around_side_,
      path_config);
    around_side_ = path.side;
    vertices = path.vertices;
  }
  const bool pushing = line && line->pushing && rel.norm() < PUSH_DISTANCE;

  command->disableBallAvoidance();
  // command は使い回されるので、切った衝突回避は明示的に戻す
  planner_config.disable_collision_avoidance = rel.norm() < NO_AVOIDANCE_DISTANCE;
  command->setTargetTheta(getAngle(kick_dir))
    .setTargetPosition(vertices.front())
    .setTerminalVelocity(end_speed);
  // 2 点目は先読み頂点として渡し、角の速度は CM4 の経路追従に決めさせる
  auto & target = command->getEditableMsg().position_target_mode.front();
  for (size_t i = 1; i < vertices.size(); ++i) {
    target.path_vertex_x.push_back(static_cast<float>(vertices[i].x()));
    target.path_vertex_y.push_back(static_cast<float>(vertices[i].y()));
  }

  const double heading_error = std::abs(getAngleDiff(getAngle(kick_dir), robot()->pose.theta));
  if (pushing && heading_error < deg2rad(getParameter<double>("angle_threshold_deg"))) {
    kick();
  } else {
    command->kickStraight(0.0);
  }
  if (getParameter<bool>("with_dribble")) {
    command->withDribble(getParameter<double>("dribble_power"));
  } else {
    command->withDribble(rel.norm() < PUSH_DISTANCE ? 0.3 : 0.0);
  }
  return Status::RUNNING;
}

void LineKick::kick()
{
  const double power = getParameter<double>("kick_power");
  if (getParameter<bool>("chip_kick")) {
    if (getParameter<bool>("use_target_chip_distance")) {
      command->setKickWithChipTargetDistance(getParameter<double>("target_chip_distance"));
    } else {
      command->kickWithChip(power);
    }
  } else if (getParameter<bool>("use_target_kick_speed")) {
    command->setKickStraightTargetSpeed(getParameter<double>("target_kick_speed"));
  } else {
    command->kickStraight(power);
  }
}
}  // namespace crane::skills
