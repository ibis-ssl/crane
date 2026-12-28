// Copyright (c) 2023 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SESSIONS__MARKER_SESSION_HPP_
#define CRANE_SESSIONS__MARKER_SESSION_HPP_

#include <crane_msg_wrappers/position_command_wrapper.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_sessions/marker_functions.hpp>
#include <crane_sessions/session_base.hpp>
#include <functional>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "visibility_control.h"

namespace crane
{
class MarkerSession : public SessionBase
{
public:
  COMPOSITION_PUBLIC
  explicit MarkerSession(WorldModelWrapper::SharedPtr & world_model, rclcpp::Node &)
  : SessionBase("marker", world_model)
  {
  }

  std::pair<Status, std::vector<crane_msgs::msg::RobotCommand>> calculatePositionCommand(
    const std::vector<RobotIdentifier> & robots) override;

  /// マークする敵と立ち方を決める。台数・機体選び・指令は、次の割当までこれを使う
  void prepareAllocation(int max_robots) override;

  auto getRobotSuitabilityFunc() const
    -> std::function<double(const std::shared_ptr<RobotInfo> &)> override;

  int getDesiredRobotNumber(int /* max_robots */) const override
  {
    return static_cast<int>(enemy_ids_.size());
  }

private:
  std::vector<uint8_t> enemy_ids_;

  std::string mark_mode_ = "penalty_area";

  // 前フレームのマーカー割り当て（ヒステリシス用: enemy_id -> our_robot_id）
  std::unordered_map<uint8_t, uint8_t> prev_assignments_;
};

}  // namespace crane
#endif  // CRANE_SESSIONS__MARKER_SESSION_HPP_
