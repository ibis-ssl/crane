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
  PIVOT_TURN,  // 球を前に付けたまま、球を中心に回って蹴る向きへ向く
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

  auto getCurrentState() const -> KickOldState
  {
    return static_cast<KickOldState>(SkillBaseWithState::getCurrentState());
  }

private:
  void initialize();

  /// 球が機体の正面のすぐ前にあるか。max_forward と max_lateral は機体から見た球の位置の上限 [m]
  auto isBallInFront(double max_forward, double max_lateral) const -> bool;

  /// 今の向きから、target へ蹴る向きまでの角度 [rad]
  auto getTurnAngle() -> double;

  /// 球の位置から見た、蹴る向きと、機体から球への向きの差 [rad]
  auto getPositionAngleError() -> double;

  /// 受け止めた球が前にあり、離れて回り込まずに、その場で向きを変えるべきか
  auto shouldStartPivot() -> bool;

  std::optional<std::chrono::steady_clock::time_point> pivot_started_at_;
  /// 時間切れになった。球が一度離れるまで、旋回をやり直さない
  bool is_pivot_blocked_ = false;

  void kickWithChip();

  void kickStraight();

  // 直進キックで指令する速さ [m/s]（use_target_kick_speed のとき）
  auto straightKickSpeed() -> double;

  // 球がゴールの脇にあるとき、ゴールの中へ下がってポストに引っかからないよう、目標を手前に抑える
  auto keepOutOfGoalPost(const Point & position, const Point & ball_pos) const -> Point;
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__KICK_OLD_HPP_
