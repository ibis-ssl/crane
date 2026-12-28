// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SESSIONS__ROBOT_TEST_SESSION_HPP_
#define CRANE_SESSIONS__ROBOT_TEST_SESSION_HPP_

#include <array>
#include <crane_geometry/boost_geometry.hpp>
#include <crane_msg_wrappers/position_command_wrapper.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_msgs/msg/robot_command.hpp>
#include <crane_msgs/msg/robot_commands.hpp>
#include <crane_sessions/session_base.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <utility>
#include <vector>

#include "visibility_control.h"

namespace crane
{
class RobotTestSession : public SessionBase
{
public:
  COMPOSITION_PUBLIC explicit RobotTestSession(
    WorldModelWrapper::SharedPtr & world_model, rclcpp::Node & node);

  auto getRobotSuitabilityFunc() const
    -> std::function<double(const std::shared_ptr<RobotInfo> &)> override
  {
    std::lock_guard<std::mutex> lock(target_mutex_);
    uint8_t target_id = target_robot_id_;
    bool has_target = has_target_robot_id_;
    return [target_id, has_target](const std::shared_ptr<RobotInfo> & robot) {
      if (!has_target) {
        return 0.0;
      }
      return (robot->id == target_id) ? 0.0 : 1000.0;
    };
  }

  std::pair<Status, std::vector<crane_msgs::msg::RobotCommand>> calculatePositionCommand(
    const std::vector<RobotIdentifier> & robots) override;

private:
  // 自分以外（実機同定の速度指令など）が /robot_commands へ同じ機体の指令を出している間は、
  // この秒数だけ「その場で停止」などの自分の指令を出さず、指令を譲る。
  static constexpr double EXTERNAL_COMMAND_HOLD_SEC = 0.5;
  // 通常時の角速度の上限 [rad/s]（TestSession と同じ値）
  static constexpr double NORMAL_OMEGA_LIMIT = 10.0;

  auto hasRecentExternalCommand(uint8_t robot_id) const -> bool;

  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_interface_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<crane_msgs::msg::RobotCommands>::SharedPtr commands_sub_;
  mutable std::mutex external_mutex_;
  std::array<rclcpp::Time, 20> last_external_command_time_;
  rclcpp::Subscription<crane_msgs::msg::RobotCommand>::SharedPtr target_sub_;

  mutable std::mutex target_mutex_;
  crane_msgs::msg::RobotCommand::SharedPtr latest_target_;

  bool has_target_robot_id_ = false;
  uint8_t target_robot_id_ = 0;
  double max_velocity_ = 2.0;
  double max_acceleration_ = 2.5;

  std::shared_ptr<crane::PositionCommandWrapper> command_ = nullptr;
};

}  // namespace crane
#endif  // CRANE_SESSIONS__ROBOT_TEST_SESSION_HPP_
