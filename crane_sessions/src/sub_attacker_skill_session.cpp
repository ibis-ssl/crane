// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <crane_msg_wrappers/sub_attacker_evaluation.hpp>
#include <crane_sessions/sub_attacker_skill_session.hpp>

namespace crane
{
void SubAttackerSkillSession::prepareAllocation([[maybe_unused]] int max_robots)
{
  constexpr double SEARCH_INTERVAL = 0.3;  // [s]
  // 前の位置より、これだけの割合を超えて良くならなければ動かない。ボールの左右に同じくらい
  // 良い位置があるとき、わずかなボールの動きで反対側へ跳ばないようにする
  constexpr double MIN_IMPROVEMENT = 0.15;

  const auto now = clock_->now();
  if (searched_at_ && now >= *searched_at_ && (now - *searched_at_).seconds() < SEARCH_INTERVAL) {
    return;
  }
  searched_at_ = now;

  const auto position = findSubAttackerPosition(*world_model);
  if (
    position && wait_position_ &&
    evaluateSubAttackerPosition(*position, *world_model) <=
      evaluateSubAttackerPosition(*wait_position_, *world_model) * (1.0 + MIN_IMPROVEMENT)) {
    return;
  }
  wait_position_ = position;
}
}  // namespace crane
