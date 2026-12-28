// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <crane_sessions/robot_test_session.hpp>

namespace crane
{
RobotTestSession::RobotTestSession(WorldModelWrapper::SharedPtr & world_model, rclcpp::Node & node)
: SessionBase("robot_test_session", world_model),
  topics_interface_(node.get_node_topics_interface()),
  clock_(node.get_clock())
{
  last_external_command_time_.fill(rclcpp::Time(0, 0, clock_->get_clock_type()));
  commands_sub_ = rclcpp::create_subscription<crane_msgs::msg::RobotCommands>(
    topics_interface_, "/robot_commands", rclcpp::QoS(10),
    [this](crane_msgs::msg::RobotCommands::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(external_mutex_);
      for (const auto & command : msg->robot_commands) {
        if (command.robot_id >= last_external_command_time_.size()) {
          continue;
        }
        // コマンドラッパーが付ける CommandSource（planner 名）が自分でないものは、外部の指令
        bool own = false;
        for (const auto & factor : command.planning_factors) {
          if (factor.name == "CommandSource" && factor.value == "robot_test_session") {
            own = true;
          }
        }
        if (!own) {
          last_external_command_time_[command.robot_id] = clock_->now();
        }
      }
    });

  target_sub_ = rclcpp::create_subscription<crane_msgs::msg::RobotCommand>(
    topics_interface_, "/robot_test/target", rclcpp::QoS(1),
    [this](crane_msgs::msg::RobotCommand::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(target_mutex_);
      latest_target_ = std::make_shared<crane_msgs::msg::RobotCommand>(*msg);
      target_robot_id_ = msg->robot_id;
      has_target_robot_id_ = true;

      // max_velocity / max_acceleration をキャッシュ
      for (const auto & factor : msg->local_planner_config.max_velocity_factors) {
        if (factor.name == "robot_test") {
          max_velocity_ = factor.value;
        }
      }
      for (const auto & factor : msg->local_planner_config.max_acceleration_factors) {
        if (factor.name == "robot_test") {
          max_acceleration_ = factor.value;
        }
      }
    });
}

auto RobotTestSession::hasRecentExternalCommand(uint8_t robot_id) const -> bool
{
  std::lock_guard<std::mutex> lock(external_mutex_);
  if (robot_id >= last_external_command_time_.size()) {
    return false;
  }
  const auto & t = last_external_command_time_[robot_id];
  return t.nanoseconds() != 0 && (clock_->now() - t).seconds() < EXTERNAL_COMMAND_HOLD_SEC;
}

std::pair<SessionBase::Status, std::vector<crane_msgs::msg::RobotCommand>>
RobotTestSession::calculatePositionCommand(const std::vector<RobotIdentifier> & robots)
{
  std::vector<crane_msgs::msg::RobotCommand> robot_commands;
  if (robots.empty()) {
    return {SessionBase::Status::RUNNING, robot_commands};
  }

  uint8_t target_id = 0;
  bool has_target = false;
  crane_msgs::msg::RobotCommand::SharedPtr target;
  double max_vel, max_acc;
  {
    std::lock_guard<std::mutex> lock(target_mutex_);
    target = latest_target_;
    max_vel = max_velocity_;
    max_acc = max_acceleration_;
    target_id = target_robot_id_;
    has_target = has_target_robot_id_;
  }

  uint8_t actual_id = robots[0].id;
  if (has_target) {
    for (const auto & r : robots) {
      if (r.id == target_id) {
        actual_id = r.id;
        break;
      }
    }
  }

  // 外部から同じ機体へ指令が入っている間は、ターゲット未受信の停止も含めて自分の指令を出さない
  if (hasRecentExternalCommand(actual_id)) {
    return {SessionBase::Status::RUNNING, robot_commands};
  }

  if (!command_ || command_->getMsg().robot_id != actual_id) {
    command_ =
      std::make_shared<crane::PositionCommandWrapper>("robot_test_session", actual_id, world_model);
    // 自分の指令が /robot_commands から戻ったとき、外部の指令と区別するための印。
    // stopHere() も付けるが、目標を受信済みで機体が替わると通らないので、作った時点で付ける
    command_->addPlanningFactor("CommandSource", command_->name);
  }

  if (!target || target->position_target_mode.empty()) {
    // ターゲット未受信時は現在位置で停止
    command_->stopHere();
  } else {
    const auto & pos_target = target->position_target_mode[0];
    command_->clearMaxVelocityFactors()
      .clearMaxAccelerationFactors()
      .setMaxVelocity("robot_test_session", max_vel)
      .setMaxAcceleration("robot_test_session", max_acc)
      .setTargetPosition(pos_target.target_x, pos_target.target_y)
      .setTargetTheta(target->target_theta)
      .setOmegaLimit(NORMAL_OMEGA_LIMIT);  // stopHere() が 0 にするので戻す
  }

  robot_commands.emplace_back(command_->getMsg());
  return {SessionBase::Status::RUNNING, robot_commands};
}

}  // namespace crane
