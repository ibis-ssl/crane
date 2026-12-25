// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <crane_geometry/geometry_operations.hpp>
#include <crane_robot_skills/kick.hpp>
#include <magic_enum/magic_enum.hpp>

#include "../include/crane_robot_skills/single_ball_placement.hpp"

namespace crane::skills
{
std::string Kick::getStateName(int s)
{
  return std::string(magic_enum::enum_name(static_cast<KickState>(s)));
}

void Kick::initialize()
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
  setParameter("around_interval", 0.15f);
  setParameter("go_around_ball", true);
  setParameter("kicked_speed_threshold", 1.5);
  // 回り込みを、ボールの横と後方を通る経路で行う。false なら 1 点の目標を毎周期置き直す
  setParameter("use_path", false);
  const AroundBallPathConfig path_config;
  setParameter("path_side_offset", path_config.side_offset);
  setParameter("path_ahead_clearance", path_config.ahead_clearance);
  setParameter("path_side_switch", path_config.side_switch);
  setParameter("path_relative_clearance", path_config.relative_clearance);
  setParameter("path_behind_offset", path_config.behind_offset);
  setParameter("path_clearance", path_config.clearance);
  setParameter("path_push_distance", path_config.push_distance);
  setParameter("path_line_width", path_config.line_width);
  setParameter("path_push_lateral", path_config.push_lateral);
  setParameter("path_lateral_gain", path_config.lateral_gain);
  setParameter("path_average_speed", path_config.average_speed);
  setParameter("path_response_delay", path_config.response_delay);
  // 観測の遅れぶん古い機体とボールの位置を、経路を作るときだけ、この秒数だけ先へ進める
  setParameter("path_observation_lead", 0.105);
  setParameter("path_end_speed", 0.25);        // 押し込む点での速さ [m/s]
  setParameter("path_behind_speed", 0.02);     // 後方の点で経路が終わるときの速さ [m/s]
  setParameter("path_behind_tolerance", 0.0);  // 後方の点の許容誤差 [m]。0 ならプランナの既定
  // use_path のとき、後方に着いたらキック線を追う（調整中。既定は無効）
  const KickLineConfig line_config;
  setParameter("use_line", false);
  setParameter("line_enter", line_config.enter_lateral);
  setParameter("line_exit", line_config.exit_lateral);
  setParameter("line_ok", line_config.push_lateral);
  setParameter("line_carrot", line_config.carrot);
  setParameter("line_margin", line_config.margin);
  setParameter("line_cone", line_config.cone);
  setParameter("line_lead", line_config.lead);
  setParameter("line_integral", line_config.integral);
  setParameter("line_integral_zone", line_config.integral_zone);
  setParameter("line_push_lateral_speed", line_config.push_lateral_speed);
  setParameter("line_push_speed", 0.213);  // ボールに対する押し込みの速さ [m/s]
  setParameter("enable_pivot_turn", false);
  setParameter("pivot_dribble_power", 0.6);
  setParameter("pivot_omega_limit", 3.0);
  setParameter("pivot_max_velocity", 1.0);
  setParameter("pivot_ball_lost_distance", 0.20);
  setParameter("pivot_exit_angle_deg", 5.0f);
  setParameter("pivot_turn_timeout", 3.0);

  addStateFunction(static_cast<int>(KickState::ENTRY_POINT), [this]() {
    visualizer->drawDebugLabel(robot()->pose.pos, "Kick::ENTRY_POINT");
    return Status::RUNNING;
  });

  addTransitions(
    static_cast<int>(KickState::ENTRY_POINT),
    {
      {static_cast<int>(KickState::PIVOT_CAPTURE),
       [this]() {
         if (!getParameter<bool>("enable_pivot_turn")) return false;
         return (world_model()->ball().pos - robot()->pose.pos).norm() < 0.20;
       }},
      {static_cast<int>(KickState::AROUND_BALL_AND_KICK), [this]() { return true; }},
    });

  addStateFunction(static_cast<int>(KickState::AROUND_BALL_AND_KICK), [this]() {
    pivot_turn_entry_time_.reset();
    if (getParameter<bool>("use_path")) {
      return goAroundByPath();
    }

    Point ball_vel;
    ball_vel << 0, 0;
    if (world_model()->ball().vel.norm() > 0.1) {
      ball_vel = world_model()->ball().vel;
    }

    Point ball_pos = world_model()->ball().pos + ball_vel * [&]() {
      if (
        world_model()->ball().vel.norm() > 0.5 &&
        world_model()->ball().vel.normalized().dot(
          (robot()->pose.pos - world_model()->ball().pos).normalized()) > 0.7) {
        return 0.5;
      } else {
        return 0.5 + 0.5 * std::clamp(world_model()->ball().vel.norm(), 0.0, 2.0);
      }
    }();

    const double interval = std::max(getParameter<double>("around_interval"), 0.01);
    const bool go_around_ball = getParameter<bool>("go_around_ball");
    const Vector2 kick_vec = computeKickVec();
    Point safe_target = ball_pos + kick_vec;

    // 視認性の高いキック方向の可視化: 太い矢印 + 角度しきい値の扇
    drawKickDirectionVisualization(ball_pos, kick_vec);
    visualizer->drawDebugLabel(robot()->pose.pos, "Kick::AROUND_BALL");
    Point approach = [&]() -> Point {
      if (!go_around_ball) {
        return ball_pos - kick_vec * interval;
      }
      // 改良回り込み: ロボット->目標線分に対するボール最近傍方向へ回り込み
      double max_interval = interval * 2.0;
      return computeAroundBallApproachTargetDynamic(
        ball_pos, safe_target, robot()->pose.pos, interval, max_interval);
    }();
    approach += (approach - robot()->pose.pos) * 0.5;

    command->disableBallAvoidance();
    using boost::math::constants::degree;
    const double angle_threshold = getParameter<double>("angle_threshold_deg") * degree<double>();
    const bool angle_ok =
      std::abs(getAngleDiff(getAngle(kick_vec), getAngle(ball_pos - robot()->pose.pos))) <
      angle_threshold;

    double kick_vec_gain = [&]() {
      Segment ball_kick_zone{ball_pos, ball_pos - kick_vec * interval};
      // 角度が合っている場合のみキックゾーンに入ったと判断し、ボールに向かって押し込む
      if (angle_ok && bg::distance(ball_kick_zone, robot()->pose.pos) < 0.15) {
        command->disableCollisionAvoidance();
        return 0.3;
      } else {
        return 0.0;
      }
    }();

    command->lookAtFrom(safe_target, ball_pos)
      .setDribblerTargetPosition(approach + kick_vec * kick_vec_gain);
    if (angle_ok) {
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
      // ボール近傍では予防的にドリブラーを弱く起動し、接触時の弾きを防止
      double ball_dist = (ball_pos - robot()->pose.pos).norm();
      if (ball_dist < 0.3) {
        command->withDribble(0.3);
      } else {
        command->withDribble(0.0);
      }
    }
    return Status::RUNNING;
  });

  addTransition(
    static_cast<int>(KickState::AROUND_BALL_AND_KICK), static_cast<int>(KickState::ENTRY_POINT),
    [this]() {
      // 素早く遠ざかっていったら終了
      return world_model()->ball().isMoving(getParameter<double>("kicked_speed_threshold")) &&
             world_model()->ball().isMovingAwayFrom(robot()->pose.pos, 30.);
    });

  addStateFunction(static_cast<int>(KickState::PIVOT_CAPTURE), [this]() {
    pivot_turn_entry_time_.reset();
    Point ball_pos = world_model()->ball().pos;
    const Vector2 kick_vec = computeKickVec();
    Point safe_target = ball_pos + kick_vec;

    visualizer->drawDebugLabel(robot()->pose.pos, "Kick::PIVOT_CAPTURE");

    // ドリブラーをボールに当てながら、最終的なキック方向を向く
    command->disableBallAvoidance();
    command->disableCollisionAvoidance();
    command->setMaxVelocity("Kick::PIVOT_CAPTURE", getParameter<double>("pivot_max_velocity"));
    command->lookAtFrom(safe_target, ball_pos).setDribblerTargetPosition(ball_pos);
    command->withDribble(getParameter<double>("pivot_dribble_power"));
    command->kickStraight(0.0);

    return Status::RUNNING;
  });

  // ボールセンサー反応 → PIVOT_TURNへ
  addTransition(
    static_cast<int>(KickState::PIVOT_CAPTURE), static_cast<int>(KickState::PIVOT_TURN),
    [this]() { return robot()->ball_contact.findPastContact(0.05); });

  // ボールが遠ざかった（捕捉失敗）→ AROUND_BALL_AND_KICKにフォールバック
  addTransition(
    static_cast<int>(KickState::PIVOT_CAPTURE), static_cast<int>(KickState::AROUND_BALL_AND_KICK),
    [this]() {
      return (world_model()->ball().pos - robot()->pose.pos).norm() >
               getParameter<double>("pivot_ball_lost_distance") &&
             !world_model()->ball().isMoving(getParameter<double>("kicked_speed_threshold"));
    });

  addStateFunction(static_cast<int>(KickState::PIVOT_TURN), [this]() {
    if (!pivot_turn_entry_time_) {
      pivot_turn_entry_time_ = std::chrono::steady_clock::now();
    }
    Point ball_pos = world_model()->ball().pos;
    const Vector2 kick_vec = computeKickVec();
    Point safe_target = ball_pos + kick_vec;

    drawKickDirectionVisualization(ball_pos, kick_vec);
    visualizer->drawDebugLabel(robot()->pose.pos, "Kick::PIVOT_TURN");

    command->disableBallAvoidance();
    command->disableCollisionAvoidance();
    command->setOmegaLimit(getParameter<double>("pivot_omega_limit"));
    command->setMaxVelocity("Kick::PIVOT_TURN", getParameter<double>("pivot_max_velocity"));

    // lookAtFromが先（target_thetaを設定）、setDribblerTargetPositionが後（theta依存）
    command->lookAtFrom(safe_target, ball_pos).setDribblerTargetPosition(ball_pos);
    command->withDribble(getParameter<double>("pivot_dribble_power"));
    command->kickStraight(0.0);

    return Status::RUNNING;
  });

  // 角度が揃ったら AROUND_BALL_AND_KICK へ渡してキックを担当させる
  // ボールセンサー反応状態（PIVOT_CAPTURE確認済み）ではボールはキッカー前にあるため、
  // 幾何学的角度より robot()->pose.theta を使う方が位置誤差の影響を受けにくい
  addTransition(
    static_cast<int>(KickState::PIVOT_TURN), static_cast<int>(KickState::AROUND_BALL_AND_KICK),
    [this]() {
      const Vector2 kick_vec = computeKickVec();
      using boost::math::constants::degree;
      const double threshold = getParameter<double>("pivot_exit_angle_deg") * degree<double>();
      return std::abs(getAngleDiff(getAngle(kick_vec), robot()->pose.theta)) < threshold;
    });

  // ボール保持失敗（ボールが低速で離脱）→ AROUND_BALL_AND_KICKにフォールバック
  addTransition(
    static_cast<int>(KickState::PIVOT_TURN), static_cast<int>(KickState::AROUND_BALL_AND_KICK),
    [this]() {
      double ball_dist = (world_model()->ball().pos - robot()->kicker_center()).norm();
      return ball_dist > getParameter<double>("pivot_ball_lost_distance") &&
             !world_model()->ball().isMoving(getParameter<double>("kicked_speed_threshold"));
    });

  // タイムアウト → AROUND_BALL_AND_KICKにフォールバック（デッドロック防止）
  addTransition(
    static_cast<int>(KickState::PIVOT_TURN), static_cast<int>(KickState::AROUND_BALL_AND_KICK),
    [this]() {
      if (!pivot_turn_entry_time_) return false;
      auto elapsed = std::chrono::steady_clock::now() - *pivot_turn_entry_time_;
      return std::chrono::duration<double>(elapsed).count() >
             getParameter<double>("pivot_turn_timeout");
    });
}

auto Kick::goAroundByPath() -> Status
{
  AroundBallPathConfig config;
  config.side_offset = getParameter<double>("path_side_offset");
  config.behind_offset = getParameter<double>("path_behind_offset");
  config.clearance = getParameter<double>("path_clearance");
  config.ahead_clearance = getParameter<double>("path_ahead_clearance");
  config.relative_clearance = getParameter<bool>("path_relative_clearance");
  config.push_distance = getParameter<double>("path_push_distance");
  config.line_width = getParameter<double>("path_line_width");
  config.push_lateral = getParameter<double>("path_push_lateral");
  config.lateral_gain = getParameter<double>("path_lateral_gain");
  config.average_speed = getParameter<double>("path_average_speed");
  config.response_delay = getParameter<double>("path_response_delay");

  const auto now = std::chrono::steady_clock::now();
  const double elapsed = std::chrono::duration<double>(now - last_path_update_).count();
  last_path_update_ = now;
  const bool resumed = elapsed > 0.2;  // 間が空いたら、前の回り込みの続きとみなさない
  if (!resumed) config.side_switch = getParameter<double>("path_side_switch");

  const Point ball_pos = world_model()->ball().pos;
  const Vector2 kick_vec = computeKickVec();
  const double lead = getParameter<double>("path_observation_lead");
  const Vector2 ball_vel = world_model()->ball().vel;
  auto path = planAroundBall(
    robot()->pose.pos + robot()->vel.linear * lead, ball_pos + ball_vel * lead, ball_vel, kick_vec,
    around_side_, config);
  around_side_ = path.side;
  double end_speed = getParameter<double>(path.pushing ? "path_end_speed" : "path_behind_speed");
  if (getParameter<bool>("use_line")) {
    KickLineConfig line_config;
    line_config.enter_lateral = getParameter<double>("line_enter");
    line_config.exit_lateral = getParameter<double>("line_exit");
    line_config.push_lateral = getParameter<double>("line_ok");
    line_config.carrot = getParameter<double>("line_carrot");
    line_config.push_distance = config.push_distance;
    line_config.margin = getParameter<double>("line_margin");
    line_config.cone = getParameter<double>("line_cone");
    line_config.lead = getParameter<double>("line_lead");
    line_config.integral = getParameter<double>("line_integral");
    line_config.integral_zone = getParameter<double>("line_integral_zone");
    line_config.push_lateral_speed = getParameter<double>("line_push_lateral_speed");
    if (resumed) line_follower_.reset();
    const Vector2 rel_velocity = robot()->vel.linear - ball_vel;
    const Vector2 rel = robot()->pose.pos + rel_velocity * lead - ball_pos;
    if (
      const auto line = line_follower_.update(
        rel, rel_velocity, ball_pos, ball_vel, kick_vec, std::min(elapsed, 0.05), line_config)) {
      path.vertices = {line->target};
      path.pushing = line->pushing;
      // 経路の終わりの速さは最後の区間の向きにしか効かないので、キック方向の成分だけを足す
      end_speed = std::max(0.0, ball_vel.dot(kick_vec)) +
                  (path.pushing ? getParameter<double>("line_push_speed") : 0.02);
    }
  }

  drawKickDirectionVisualization(ball_pos, kick_vec);
  visualizer->drawDebugLabel(robot()->pose.pos, "Kick::AROUND_BALL");

  command->disableBallAvoidance();
  if (path.pushing && path.vertices.size() == 1) command->disableCollisionAvoidance();
  command->setTargetTheta(getAngle(kick_vec))
    .setTargetPosition(path.vertices.front())
    .setTerminalVelocity(end_speed);
  // 2 点目以降は先読み頂点として渡し、角の速度は CM4 の経路追従に決めさせる
  auto & target = command->getEditableMsg().position_target_mode.front();
  target.path_valid = false;
  target.path_vertex_x.clear();
  target.path_vertex_y.clear();
  target.path_vertex_tolerance.clear();
  const float behind_tolerance = getParameter<double>("path_behind_tolerance");
  for (size_t i = 0; i < path.vertices.size(); ++i) {  // 先頭は目標の分
    const bool is_behind = path.pushing && i + 2 == path.vertices.size();
    target.path_vertex_tolerance.push_back(is_behind ? behind_tolerance : 0.0f);
  }
  for (size_t i = 1; i < path.vertices.size(); ++i) {
    target.path_vertex_x.push_back(static_cast<float>(path.vertices[i].x()));
    target.path_vertex_y.push_back(static_cast<float>(path.vertices[i].y()));
  }

  using boost::math::constants::degree;
  const double threshold = getParameter<double>("angle_threshold_deg") * degree<double>();
  const bool angle_ok =
    std::abs(getAngleDiff(getAngle(kick_vec), getAngle(ball_pos - robot()->pose.pos))) < threshold;
  if (!angle_ok) {
    command->kickStraight(0.0);
  } else if (getParameter<bool>("chip_kick")) {
    kickWithChip();
  } else {
    kickStraight();
  }
  if (getParameter<bool>("with_dribble")) {
    command->withDribble(getParameter<double>("dribble_power"));
  } else {
    command->withDribble((ball_pos - robot()->pose.pos).norm() < 0.3 ? 0.3 : 0.0);
  }
  return Status::RUNNING;
}

auto Kick::kickWithChip() -> void
{
  if (getParameter<bool>("use_target_chip_distance")) {
    command->setKickWithChipTargetDistance(getParameter<double>("target_chip_distance"));
  } else {
    command->kickWithChip(getParameter<double>("kick_power"));
  }
}

auto Kick::kickStraight() -> void
{
  if (getParameter<bool>("use_target_kick_speed")) {
    command->setKickStraightTargetSpeed(getParameter<double>("target_kick_speed"));
  } else {
    command->kickStraight(getParameter<double>("kick_power"));
  }
}

Vector2 Kick::computeKickVec() const
{
  auto target = getParameter<Point>("target");
  Point ball_pos = world_model()->ball().pos;
  Vector2 v = target - ball_pos;
  if (v.norm() > 1e-6) return v.normalized();
  v = robot()->pose.pos - ball_pos;
  if (v.norm() > 1e-6) return v.normalized();
  return Vector2(1.0, 0.0);
}

void Kick::drawKickDirectionVisualization(const Point & ball_pos, const Vector2 & kick_vec)
{
  double arrow_len = world_model()->fieldSize().x() * 0.5 + 0.5;
  visualizer->arrow(ball_pos, kick_vec, arrow_len, "lime", 20, 0.35, 0.20);
  using boost::math::constants::degree;
  double half_angle = getParameter<double>("angle_threshold_deg") * degree<double>();
  double base_theta = getAngle(kick_vec);
  constexpr double arc_radius = 0.9;
  auto dir_left = Vector2(std::cos(base_theta + half_angle), std::sin(base_theta + half_angle));
  auto dir_right = Vector2(std::cos(base_theta - half_angle), std::sin(base_theta - half_angle));
  visualizer->drawLine(ball_pos, ball_pos + dir_left * arc_radius, "white", 10, 0.6);
  visualizer->drawLine(ball_pos, ball_pos + dir_right * arc_radius, "white", 10, 0.6);
  visualizer->arc(
    ball_pos, arc_radius, base_theta - half_angle, base_theta + half_angle, "white", 10, 16);
}
}  // namespace crane::skills
