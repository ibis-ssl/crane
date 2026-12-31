// Copyright (c) 2023 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__KICK_OLD_HPP_
#define CRANE_ROBOT_SKILLS__KICK_OLD_HPP_

#include <chrono>
#include <crane_geometry/vector2d_adapter.hpp>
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

  void kickWithChip();

  void kickStraight();

  // 直進キックで指令する速さ [m/s]（use_target_kick_speed のとき）
  auto straightKickSpeed() -> double;

  // 今蹴ると狙いから外れるので、向きが合うまで蹴らずに待つか（max_direction_error_deg のとき）
  auto shouldHoldKick(double aim_angle) -> bool;

  void finishHold(const char * reason);

  // 球がゴールの脇にあるとき、ゴールの中へ下がってポストに引っかからないよう、目標を手前に抑える
  auto keepOutOfGoalPost(const Point & position, const Point & ball_pos) const -> Point;

  // 最後に待つかを判断した時刻。間が空いたら、待ちの状態は古いので捨てる
  std::optional<std::chrono::steady_clock::time_point> last_hold_check_;
  // 球に触れたまま、蹴らずに待ち始めた時刻
  std::optional<std::chrono::steady_clock::time_point> hold_started_;
  // 待ちきれずに蹴ることにした。球が離れるまで続ける
  bool is_hold_expired_ = false;
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__KICK_OLD_HPP_
