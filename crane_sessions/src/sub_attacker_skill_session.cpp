// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <crane_msg_wrappers/sub_attacker_evaluation.hpp>
#include <crane_sessions/sub_attacker_skill_session.hpp>

namespace crane
{
void SubAttackerSkillSession::updateWaitPosition()
{
  constexpr double SEARCH_INTERVAL = 0.3;  // [s]
  // 前の位置より、これだけの割合を超えて良くならなければ動かない。ボールの左右に同じくらい
  // 良い位置があるとき、わずかなボールの動きで反対側へ跳ばないようにする
  constexpr double MIN_IMPROVEMENT = 0.15;

  const auto from = getRobotPosition();
  // 待ち位置が確定したパスを邪魔するなら、間隔や改善の幅によらず選び直す
  const bool blocks_pass =
    wait_position_ && !world_model->isClearOfPass(from.value_or(*wait_position_), *wait_position_);

  const auto now = clock_->now();
  if (
    !blocks_pass && searched_at_ && now >= *searched_at_ &&
    (now - *searched_at_).seconds() < SEARCH_INTERVAL) {
    return;
  }
  searched_at_ = now;

  const auto position = findSubAttackerPosition(*world_model, from);
  if (
    !blocks_pass && position && wait_position_ &&
    evaluateSubAttackerPosition(*position, *world_model) <=
      evaluateSubAttackerPosition(*wait_position_, *world_model) * (1.0 + MIN_IMPROVEMENT)) {
    return;
  }
  wait_position_ = position;
}

void SubAttackerSkillSession::configureSkill(skills::SubAttacker & skill)
{
  // 割当の後にパスが確定することも、割当が定期的に来ないこともある
  updateWaitPosition();

  // 線のそばから遠い待ち位置へ直接向かうと、線に沿って動いて長く邪魔になる。先に線の外へ出る。
  // 行ける待ち位置がないときも、線の外で待つ
  const Point from = *getRobotPosition();
  const Point off_pass = world_model->getWaitPointOffPass(from);
  const auto & checker = world_model->point_checker;
  const bool can_leave = checker.isFieldInside(off_pass) && !checker.isPenaltyArea(off_pass);
  const bool leaves_first = off_pass != from && can_leave;
  skill.setWaitPosition(leaves_first ? off_pass : wait_position_.value_or(off_pass));
}

auto SubAttackerSkillSession::getRobotPosition() const -> std::optional<Point>
{
  if (robots.empty()) {
    return std::nullopt;
  }
  return world_model->getOurRobot(robots.front().id)->pose.pos;
}
}  // namespace crane
