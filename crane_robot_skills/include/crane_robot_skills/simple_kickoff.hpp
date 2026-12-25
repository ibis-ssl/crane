// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__SIMPLE_KICKOFF_HPP_
#define CRANE_ROBOT_SKILLS__SIMPLE_KICKOFF_HPP_

#include <algorithm>
#include <crane_geometry/vector2d_adapter.hpp>
#include <crane_robot_skills/goal_kick.hpp>
#include <crane_robot_skills/line_kick.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <memory>
#include <utility>

namespace crane::skills
{
class SimpleKickOff : public SkillBase
{
public:
  template <typename... Args>
  explicit SimpleKickOff(Args &&... args)
  : SkillBase("simple_kickoff", std::forward<Args>(args)...),
    kick_skill(command),
    goal_kick_skill(command)
  {
  }

  Status update() override;

  LineKick kick_skill;
  GoalKick goal_kick_skill;

private:
  bool kicked = false;
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__SIMPLE_KICKOFF_HPP_
