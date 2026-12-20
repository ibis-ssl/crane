// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_RECEIVER__DIAGNOSTIC_PUBLISHER_HPP_
#define CRANE_ROBOT_RECEIVER__DIAGNOSTIC_PUBLISHER_HPP_

#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_msgs/msg/ping_status_array.hpp>
#include <crane_msgs/msg/robot_feedback_array.hpp>
#include <crane_msgs/msg/robot_status_array.hpp>
#include <crane_robot_receiver/robot_errors.hpp>
#include <crane_visualization_interfaces/crane_visualizer_wrapper.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace crane
{
class RobotData
{
public:
  explicit RobotData(const uint8_t & id) : robot_id(id) {}

  auto initializeDiagnostics(
    rclcpp::Node * node, WorldModelWrapper * world_model, bool sim_mode,
    crane_msgs::msg::PingStatusArray * latest_ping_msg,
    crane_msgs::msg::RobotFeedbackArray * latest_feedback_msg,
    crane_msgs::msg::RobotStatusArray * latest_status_msg = nullptr) -> void;

  auto updateErrorMap(
    const std::string & error_type, const std::string & message, int level,
    const rclcpp::Time & timestamp) -> bool;

  auto removeError(const std::string & error_type) -> bool;

  // ロボットがVision/Trackerで検出されているか確認
  auto isRobotDetected(const WorldModelWrapper & world_model, bool require_feedback = false) const
    -> bool;

  uint8_t robot_id;

  std::unique_ptr<diagnostic_updater::Updater> updater;

  // エラー情報を保存するマップ (エラータイプ => エラー情報)
  std::map<std::string, ErrorInfo> error_map;

private:
  // 共通状態を渡されない呼び出し用の空配列
  crane_msgs::msg::RobotStatusArray empty_status_;

  auto communicationDiagnosticCallback(
    diagnostic_updater::DiagnosticStatusWrapper & stat,
    const crane_msgs::msg::PingStatusArray & ping_msg,
    const crane_msgs::msg::RobotFeedbackArray & feedback_msg,
    const crane_msgs::msg::RobotStatusArray & status_msg, const rclcpp::Time & now_time,
    bool sim_mode) -> void;

  auto batteryDiagnosticCallback(
    diagnostic_updater::DiagnosticStatusWrapper & stat,
    const crane_msgs::msg::RobotFeedbackArray & feedback_msg,
    const crane_msgs::msg::RobotStatusArray & status_msg, const rclcpp::Time & now_time,
    bool sim_mode) -> void;

  auto robotErrorDiagnosticCallback(
    diagnostic_updater::DiagnosticStatusWrapper & stat,
    const crane_msgs::msg::RobotFeedbackArray & feedback_msg,
    const crane_msgs::msg::RobotStatusArray & status_msg, const rclcpp::Time & now_time,
    bool sim_mode) -> void;
};

class DiagnosticPublisherNode : public rclcpp::Node
{
public:
  DiagnosticPublisherNode();

private:
  auto initializeRobots(int max_robot_id) -> void;

  auto visualizeRobotErrors() -> void;

  auto pingMessageCallback(const crane_msgs::msg::PingStatusArray & msg) -> void;
  auto feedbackMessageCallback(const crane_msgs::msg::RobotFeedbackArray & msg) -> void;
  auto statusMessageCallback(const crane_msgs::msg::RobotStatusArray & msg) -> void;

  WorldModelWrapper::UniquePtr world_model;
  std::vector<std::shared_ptr<RobotData>> robots_data;

  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::TimerBase::SharedPtr visualization_timer;

  rclcpp::Subscription<crane_msgs::msg::PingStatusArray>::SharedPtr ping_subscription;
  crane_msgs::msg::PingStatusArray latest_ping_msg;

  rclcpp::Subscription<crane_msgs::msg::RobotFeedbackArray>::SharedPtr feedback_subscription;
  crane_msgs::msg::RobotFeedbackArray latest_feedback_msg;

  rclcpp::Subscription<crane_msgs::msg::RobotStatusArray>::SharedPtr status_subscription;
  crane_msgs::msg::RobotStatusArray latest_status_msg;

  std::shared_ptr<VisualizerMessageBuilder> visualizer_error;

  bool sim_mode_;
};
}  // namespace crane
#endif  // CRANE_ROBOT_RECEIVER__DIAGNOSTIC_PUBLISHER_HPP_
