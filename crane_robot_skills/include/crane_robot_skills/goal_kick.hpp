// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__GOAL_KICK_HPP_
#define CRANE_ROBOT_SKILLS__GOAL_KICK_HPP_

#include <crane_geometry/vector2d_adapter.hpp>
#include <crane_robot_skills/line_kick.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <memory>

namespace crane::skills
{
class GoalKick : public SkillBase
{
public:
  template <typename... Args>
  explicit GoalKick(Args &&... args)
  : SkillBase("goal_kick", std::forward<Args>(args)...), kick_skill(command)
  {
    initialize();
  }

  Status update() override;

  LineKick kick_skill;

  static double getBestAngleToShootFromPoint(
    double minimum_angle_accuracy, const Point from_point,
    const WorldModelWrapper::SharedPtr & world_model,
    const VisualizerMessageBuilder::SharedPtr & visualizer);

private:
  void initialize();
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__GOAL_KICK_HPP_
