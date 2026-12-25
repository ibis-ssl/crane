// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__PENALTY_KICK_HPP_
#define CRANE_ROBOT_SKILLS__PENALTY_KICK_HPP_

#include <crane_geometry/interval.hpp>
#include <crane_geometry/vector2d_adapter.hpp>
#include <crane_robot_skills/line_kick.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <memory>
#include <utility>

namespace crane::skills
{
enum class PenaltyKickState {
  PREPARE,
  KICK,
  DONE,
};

class PenaltyKick : public SkillBaseWithState
{
private:
  static std::string getStateName(int s);

public:
  template <typename... Args>
  explicit PenaltyKick(Args &&... args)
  : SkillBaseWithState(
      static_cast<int>(PenaltyKickState::PREPARE), &PenaltyKick::getStateName, "PenaltyKick",
      std::forward<Args>(args)...),
    kick_skill(command)
  {
    initialize();
  }

  void initialize();

  PenaltyKickState getCurrentState() const
  {
    return static_cast<PenaltyKickState>(SkillBaseWithState::getCurrentState());
  }

  LineKick kick_skill;

  std::optional<Point> start_ball_point = std::nullopt;
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__PENALTY_KICK_HPP_
