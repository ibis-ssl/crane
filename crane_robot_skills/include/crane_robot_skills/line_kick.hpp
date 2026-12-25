// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__LINE_KICK_HPP_
#define CRANE_ROBOT_SKILLS__LINE_KICK_HPP_

#include <chrono>
#include <crane_robot_skills/line_kick_path.hpp>
#include <crane_robot_skills/skill_base.hpp>

namespace crane::skills
{
/// @brief ボールの後方へ回り込み、ボールと一緒に動くキック線を追って、横ずれが収まってから蹴る
///
/// 試合ではまだ使っていない。実機の結果と、使う前に直す点は
/// docs/logs/2026-12-25_orion8-kick-around.md を参照
class LineKick : public SkillBase
{
public:
  template <typename... Args>
  explicit LineKick(Args &&... args) : SkillBase("line_kick", std::forward<Args>(args)...)
  {
    initialize();
  }

  Status update() override;

private:
  void initialize();

  void kick();

  /// @brief 回り込む側（キック方向に対して左が +1）
  double around_side_ = 1.0;
  KickLineFollower line_follower_;
  std::chrono::steady_clock::time_point last_update_{};
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__LINE_KICK_HPP_
