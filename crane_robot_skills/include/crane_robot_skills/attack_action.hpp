// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__ATTACK_ACTION_HPP_
#define CRANE_ROBOT_SKILLS__ATTACK_ACTION_HPP_

#include <crane_geometry/boost_geometry.hpp>
#include <crane_geometry/geometry_operations.hpp>

namespace crane::skills
{
// 名前は「KICK分岐」のログにそのまま出る。検証の集計が参照するので、変えるときは合わせること
enum class AttackActionType {
  GOAL_KICK,                   // ゴールが開いているのでシュート
  STANDARD_PASS,               // 味方へ直進パス
  LOW_CHANCE_GOAL_KICK,        // わずかに開いたゴールへシュート
  MOVE_BALL_TO_OPPONENT_HALF,  // 自陣からチップで前へ運ぶ
  FINAL_GUARD,                 // ゴール方向へ強く蹴ってクリア
};

/// ボールを持ったロボットが何をするか
struct AttackAction
{
  AttackActionType type = AttackActionType::FINAL_GUARD;
  // STANDARD_PASS のときだけ使う
  Point pass_target = Point::Zero();
  double pass_speed = 0.0;
};

constexpr double GOAL_KICK_ANGLE = deg2rad(3.0);
/// 一度シュートを選んだら、ここまで狭まるまで変えない
constexpr double KEEP_GOAL_KICK_ANGLE = deg2rad(1.5);
constexpr double LOW_CHANCE_GOAL_KICK_ANGLE = deg2rad(0.5);
/// これより広ければ、パスを探さずにシュートする。対戦の記録では、これより狭い隙間への
/// シュートはほとんど入らなかった
constexpr double WIDE_GOAL_KICK_ANGLE = deg2rad(10.0);
constexpr double KEEP_WIDE_GOAL_KICK_ANGLE = deg2rad(7.0);
/// ロボットがボールを扱えるとみなす距離 [m]
constexpr double BALL_CONTROL_DISTANCE = 1.0;
// 自陣ペナルティエリアからこの距離以内のボールは、GK に任せる [m]
constexpr double OUR_PENALTY_AREA_MARGIN = 0.15;

[[nodiscard]] constexpr auto shouldShoot(double goal_angle_width, AttackActionType current) -> bool
{
  return goal_angle_width >
         (current == AttackActionType::GOAL_KICK ? KEEP_GOAL_KICK_ANGLE : GOAL_KICK_ANGLE);
}

/// @brief パスを探さずに、すぐシュートするか
/// @param is_shooting_wide 前の周期も、この判定でシュートを選んだか
[[nodiscard]] constexpr auto shouldShootBeforePass(double goal_angle_width, bool is_shooting_wide)
  -> bool
{
  return goal_angle_width > (is_shooting_wide ? KEEP_WIDE_GOAL_KICK_ANGLE : WIDE_GOAL_KICK_ANGLE);
}

/// @brief シュートもパスもできないときの行動を決める
/// @param goal_distance_x ボールから相手ゴールラインまでの距離 [m]
[[nodiscard]] constexpr auto chooseFallbackAction(
  double goal_angle_width, double ball_distance, double goal_distance_x, double field_length)
  -> AttackActionType
{
  if (goal_angle_width > LOW_CHANCE_GOAL_KICK_ANGLE) {
    return AttackActionType::LOW_CHANCE_GOAL_KICK;
  }
  if (ball_distance < BALL_CONTROL_DISTANCE && goal_distance_x >= field_length * 0.5) {
    return AttackActionType::MOVE_BALL_TO_OPPONENT_HALF;
  }
  // チップはGKを越えて直接ゴールに入ると反則になるので、直進で蹴る
  return AttackActionType::FINAL_GUARD;
}
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__ATTACK_ACTION_HPP_
