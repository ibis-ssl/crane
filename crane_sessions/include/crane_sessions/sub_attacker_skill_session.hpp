// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SESSIONS__SUB_ATTACKER_SKILL_SESSION_HPP_
#define CRANE_SESSIONS__SUB_ATTACKER_SKILL_SESSION_HPP_

#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_robot_skills/sub_attacker.hpp>
#include <crane_sessions/single_skill_session.hpp>
#include <functional>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>

#include "visibility_control.h"

namespace crane
{
class SubAttackerSkillSession : public SingleSkillSession<skills::SubAttacker>
{
public:
  COMPOSITION_PUBLIC explicit SubAttackerSkillSession(
    WorldModelWrapper::SharedPtr & world_model, rclcpp::Node & node)
  : SingleSkillSession("sub_attacker_skill", world_model), clock_(node.get_clock())
  {
  }

  /// 待ち位置を決める。機体選びとスキルの目標は、どちらもこの位置を使う
  void prepareAllocation(int /* max_robots */) override { updateWaitPosition(); }

  auto getRobotSuitabilityFunc() const
    -> std::function<double(const std::shared_ptr<RobotInfo> &)> override
  {
    return [position = wait_position_](const std::shared_ptr<RobotInfo> & robot) {
      return position ? robot->getDistance(*position) : NO_SUITABLE_POSITION_COST;
    };
  }

protected:
  auto createSkill(uint8_t robot_id) -> std::shared_ptr<skills::SubAttacker> override
  {
    return std::make_shared<skills::SubAttacker>(robot_id, world_model);
  }

  void configureSkill(skills::SubAttacker & skill) override;

private:
  void updateWaitPosition();

  /// 割り当てられた機体の位置。まだ割り当てられていなければ nullopt
  auto getRobotPosition() const -> std::optional<Point>;

  std::optional<Point> wait_position_;

  std::optional<rclcpp::Time> searched_at_;

  rclcpp::Clock::SharedPtr clock_;
};
}  // namespace crane
#endif  // CRANE_SESSIONS__SUB_ATTACKER_SKILL_SESSION_HPP_
