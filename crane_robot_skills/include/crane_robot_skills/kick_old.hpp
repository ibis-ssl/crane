// Copyright (c) 2023 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__KICK_OLD_HPP_
#define CRANE_ROBOT_SKILLS__KICK_OLD_HPP_

#include <chrono>
#include <crane_geometry/vector2d_adapter.hpp>
#include <crane_robot_skills/ball_orbit.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <memory>
#include <optional>

namespace crane::skills
{
// 983f026a（2025-09-14）以前の回り込みアルゴリズム（move_direction ベース 2 フェーズ）
enum class KickOldState {
  ENTRY_POINT,
  AROUND_BALL_AND_KICK,
};

class KickOld : public SkillBaseWithState
{
private:
  static std::string getStateName(int s);

public:
  template <typename... Args>
  explicit KickOld(Args &&... args)
  : SkillBaseWithState(
      static_cast<int>(KickOldState::ENTRY_POINT), &KickOld::getStateName, "kick_old",
      std::forward<Args>(args)...)
  {
    initialize();
  }

private:
  void initialize();

  /// 蹴る向きに対して、球の後ろの蹴ってよい位置にいるか
  auto isBehindBall() -> bool;

  /// 球のすぐそばを回って、蹴る向きへ向く。
  /// 向きがそろうか、回れなければ false を返し、押し込みに任せる
  auto orbitBall(double kick_theta) -> bool;

  std::optional<std::chrono::steady_clock::time_point> orbit_started_at_;
  std::optional<std::chrono::steady_clock::time_point> orbit_updated_at_;
  /// 回れずに時間切れになった。位置と向きがそろうか球から離れるまで、回り直さず、蹴りもしない
  bool is_orbit_blocked_ = false;

  void kickWithChip();

  void kickStraight();

  // 直進キックで指令する速さ [m/s]（use_target_kick_speed のとき）
  auto straightKickSpeed() -> double;

  // 球がゴールの脇にあるとき、ゴールの中へ下がってポストに引っかからないよう、目標を手前に抑える
  auto keepOutOfGoalPost(const Point & position, const Point & ball_pos) const -> Point;
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__KICK_OLD_HPP_
