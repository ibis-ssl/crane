// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <fmt/format.h>

#include <algorithm>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_msgs/msg/ping_status_array.hpp>
#include <crane_msgs/msg/robot_feedback_array.hpp>
#include <crane_msgs/msg/robot_status_array.hpp>
#include <crane_robot_receiver/diagnostic_publisher.hpp>
#include <crane_utils/parameter.hpp>
#include <crane_utils/time.hpp>
#include <crane_visualization_interfaces/crane_visualizer_wrapper.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <functional>
#include <map>
#include <range/v3/algorithm/find_if.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace crane
{
namespace
{
auto findOwnFeedback(const crane_msgs::msg::RobotFeedbackArray & feedback_msg, uint8_t robot_id)
  -> const crane_msgs::msg::RobotFeedback *
{
  auto feedback = ranges::find_if(
    feedback_msg.feedback,
    [robot_id](const crane_msgs::msg::RobotFeedback & msg) { return msg.robot_id == robot_id; });
  return feedback == feedback_msg.feedback.end() ? nullptr : &*feedback;
}

// 共通状態（/robot_status）の自機分。配信側が 100 ms 未満のものだけを流すが、
// 受信が止まった後に最後の配列が残るので、ここでも status_age_ms ではなく
// 到着時刻（received_stamp）から鮮度を確かめる。
constexpr double STATUS_MAX_AGE_MS = 100.0;
auto findOwnStatus(
  const crane_msgs::msg::RobotStatusArray & status_msg, uint8_t robot_id, const rclcpp::Time & now)
  -> const crane_msgs::msg::RobotStatus *
{
  auto status = ranges::find_if(
    status_msg.status,
    [robot_id](const crane_msgs::msg::RobotStatus & msg) { return msg.robot_id == robot_id; });
  if (status == status_msg.status.end()) {
    return nullptr;
  }
  const auto age_ms =
    (now - rclcpp::Time(status->received_stamp, now.get_clock_type())).seconds() * 1e3;
  return age_ms < STATUS_MAX_AGE_MS ? &*status : nullptr;
}

// 温度 0 は未取得・非搭載を含むので除いて最高値を返す。1 つも無ければ 0
auto maxReportedTemperature(const crane_msgs::msg::RobotStatus & status) -> int
{
  int result = 0;
  for (const auto t : status.drive_motor_temp) result = std::max<int>(result, t);
  for (const auto t : status.steering_motor_temp) result = std::max<int>(result, t);
  for (const auto t : status.coil_temp) result = std::max<int>(result, t);
  return std::max<int>(result, status.fet_temp);
}

// フィードバックが無いときの summary。シミュレーションでは OK、実機では WARN
// （フィードバックなしでもVision/Trackerで制御可能）。どちらもエラーとしては記録しない
auto summarizeMissingFeedback(
  diagnostic_updater::DiagnosticStatusWrapper & stat, bool sim_mode, const std::string & data_name)
  -> void
{
  if (sim_mode) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::OK,
      fmt::format("Simulation mode (no {} data)", data_name));
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "No robot feedback received");
  }
}
}  // namespace

auto RobotData::updateErrorMap(
  const std::string & error_type, const std::string & message, int level,
  const rclcpp::Time & timestamp) -> bool
{
  bool is_new = !error_map.contains(error_type) || (error_map[error_type].level != level) ||
                (error_map[error_type].message != message);

  if (is_new) {
    error_map[error_type] = {error_type, message, level, timestamp};
    return true;
  }
  return false;
}

auto RobotData::removeError(const std::string & error_type) -> bool
{
  if (error_map.contains(error_type)) {
    error_map.erase(error_type);
    return true;
  }
  return false;
}

auto RobotData::isRobotDetected(const WorldModelWrapper & world_model, bool require_feedback) const
  -> bool
{
  for (const auto & robot_info : world_model.getMsg().robot_info_ours) {
    if (robot_info.id == robot_id) {
      return require_feedback ? (robot_info.available_vision || robot_info.available_feedback ||
                                 robot_info.available_tracker)
                              : (robot_info.available_vision || robot_info.available_tracker);
    }
  }
  return false;
}

auto RobotData::initializeDiagnostics(
  rclcpp::Node * node, WorldModelWrapper * world_model, bool sim_mode,
  crane_msgs::msg::PingStatusArray * latest_ping_msg,
  crane_msgs::msg::RobotFeedbackArray * latest_feedback_msg,
  crane_msgs::msg::RobotStatusArray * latest_status_msg) -> void
{
  // 共通状態を使わない呼び出し（テスト等）では空の配列を指す
  if (latest_status_msg == nullptr) {
    latest_status_msg = &empty_status_;
  }
  updater = std::make_unique<diagnostic_updater::Updater>(node);
  updater->setHardwareID(fmt::format("robot_{:02d}", robot_id));

  // 診断名のプレフィックス（aggregatorでのグループ化用）
  std::string diagnostic_prefix = fmt::format("robot_{:02d}/", robot_id);

  // ロボットが検出されていなければ OK「Robot not detected」にしてエラーを消し、検出されていれば
  // callback に任せる診断を登録する。
  // 【循環参照回避】available_vision/feedback/trackerは診断結果に依存しないため安全
  auto add = [this, world_model, &diagnostic_prefix](
               const std::string & name, bool require_feedback,
               std::function<void(diagnostic_updater::DiagnosticStatusWrapper &)> callback) {
    updater->add(
      diagnostic_prefix + name, [this, world_model, name, require_feedback,
                                 callback](diagnostic_updater::DiagnosticStatusWrapper & stat) {
        if (!isRobotDetected(*world_model, require_feedback)) {
          stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Robot not detected");
          removeError(name);
          return;
        }
        callback(stat);
      });
  };

  add(
    "communication", false,
    [this, node, sim_mode, latest_ping_msg, latest_feedback_msg,
     latest_status_msg](diagnostic_updater::DiagnosticStatusWrapper & stat) {
      communicationDiagnosticCallback(
        stat, *latest_ping_msg, *latest_feedback_msg, *latest_status_msg, node->now(), sim_mode);
    });
  add(
    "battery", true,
    [this, node, sim_mode, latest_feedback_msg,
     latest_status_msg](diagnostic_updater::DiagnosticStatusWrapper & stat) {
      batteryDiagnosticCallback(
        stat, *latest_feedback_msg, *latest_status_msg, node->now(), sim_mode);
    });
  add(
    "robot_error", true,
    [this, node, sim_mode, latest_feedback_msg,
     latest_status_msg](diagnostic_updater::DiagnosticStatusWrapper & stat) {
      robotErrorDiagnosticCallback(
        stat, *latest_feedback_msg, *latest_status_msg, node->now(), sim_mode);
    });
}

auto RobotData::communicationDiagnosticCallback(
  diagnostic_updater::DiagnosticStatusWrapper & stat,
  const crane_msgs::msg::PingStatusArray & ping_msg,
  const crane_msgs::msg::RobotFeedbackArray & feedback_msg,
  const crane_msgs::msg::RobotStatusArray & status_msg, const rclcpp::Time & now_time,
  bool sim_mode) -> void
{
  auto ping = ranges::find_if(ping_msg.ping, [this](const crane_msgs::msg::PingStatus & msg) {
    return msg.robot_id == robot_id;
  });
  const auto * feedback = findOwnFeedback(feedback_msg, robot_id);
  // 共通状態の有無は表示だけに使う。判定は従来どおり生フィードバック基準で、
  // 共通状態が無い（CM4 が未配信）ことを通信断とは扱わない
  const auto * status = findOwnStatus(status_msg, robot_id, now_time);
  const auto add_status_stats = [status](diagnostic_updater::DiagnosticStatusWrapper & stat) {
    if (status) {
      stat.add("status_age_ms", status->status_age_ms);
    }
  };

  constexpr double FEEDBACK_WARN_AGE_MS = 100.0;
  constexpr double FEEDBACK_ERROR_AGE_MS = 250.0;
  constexpr double FEEDBACK_WARN_RATE_HZ = 20.0;
  constexpr double FEEDBACK_ERROR_RATE_HZ = 5.0;

  if (feedback) {
    std::string message = "Robot feedback healthy";
    int level = diagnostic_msgs::msg::DiagnosticStatus::OK;

    if (
      feedback->feedback_age_ms > FEEDBACK_ERROR_AGE_MS ||
      feedback->packet_frequency_hz < FEEDBACK_ERROR_RATE_HZ) {
      message = "Robot feedback degraded";
      level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    } else if (
      feedback->feedback_age_ms > FEEDBACK_WARN_AGE_MS ||
      feedback->packet_frequency_hz < FEEDBACK_WARN_RATE_HZ) {
      message = "Robot feedback warning";
      level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    }

    stat.summary(level, message);
    stat.add("feedback_age_ms", feedback->feedback_age_ms);
    stat.add("feedback_packet_frequency_hz", feedback->packet_frequency_hz);
    stat.add("feedback_valid_packet_count", feedback->valid_packet_count);
    stat.add("feedback_invalid_packet_count", feedback->invalid_packet_count);
    stat.add("feedback_sync_error_count", feedback->sync_error_count);
    stat.add("feedback_size_mismatch_count", feedback->size_mismatch_count);
    stat.add("feedback_counter_jump_count", feedback->counter_jump_count);
    if (ping != ping_msg.ping.end()) {
      stat.add("ping_ms", ping->ping_ms);
    }
    add_status_stats(stat);

    if (level > 0) {
      updateErrorMap("communication", message, level, now_time);
    } else {
      removeError("communication");
    }
    return;
  }

  if (ping != ping_msg.ping.end()) {
    std::string message = "Ping available, robot feedback missing";
    int level = diagnostic_msgs::msg::DiagnosticStatus::WARN;

    stat.summary(level, message);
    stat.add("ping_ms", ping->ping_ms);
    updateErrorMap("communication", message, level, now_time);
  } else {
    if (sim_mode) {
      std::string message = "Simulation mode (no ping data)";
      int level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      stat.summary(level, message);
      removeError("communication");
    } else {
      std::string message = "No robot telemetry received";
      int level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      stat.summary(level, message);
      updateErrorMap("communication", message, level, now_time);
    }
  }
}

auto RobotData::batteryDiagnosticCallback(
  diagnostic_updater::DiagnosticStatusWrapper & stat,
  const crane_msgs::msg::RobotFeedbackArray & feedback_msg,
  const crane_msgs::msg::RobotStatusArray & status_msg, const rclcpp::Time & now_time,
  bool sim_mode) -> void
{
  const auto * feedback = findOwnFeedback(feedback_msg, robot_id);
  // 共通状態があればそちらの電圧を優先し、無ければ従来どおり生フィードバックを使う
  const auto * status = findOwnStatus(status_msg, robot_id, now_time);
  if (!feedback && !status) {
    summarizeMissingFeedback(stat, sim_mode, "battery");
    removeError("battery");
    return;
  }

  std::string message;
  int level;

  const double voltage = status ? status->battery_voltage : feedback->voltage[0];

  if (voltage < 22.0) {
    message = "Low battery voltage";
    level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  } else if (voltage < 23.0) {
    message = "Battery voltage medium";
    level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  } else {
    message = "Battery voltage high";
    level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  }

  stat.summary(level, message);
  stat.add("voltage", voltage);
  if (status) {
    stat.add("capacitor_voltage", status->capacitor_voltage);
    stat.add("max_temperature", maxReportedTemperature(*status));
  }

  if (level > 0) {
    updateErrorMap("battery", message, level, now_time);
  } else {
    removeError("battery");
  }
}

auto RobotData::robotErrorDiagnosticCallback(
  diagnostic_updater::DiagnosticStatusWrapper & stat,
  const crane_msgs::msg::RobotFeedbackArray & feedback_msg,
  const crane_msgs::msg::RobotStatusArray & status_msg, const rclcpp::Time & now_time,
  bool sim_mode) -> void
{
  const auto * feedback = findOwnFeedback(feedback_msg, robot_id);
  const auto * status = findOwnStatus(status_msg, robot_id, now_time);
  if (!feedback && !status) {
    summarizeMissingFeedback(stat, sim_mode, "robot error");
    removeError("robot_error");
    return;
  }

  const uint16_t error_id = status ? status->error_id : feedback->error_id;
  const uint16_t error_info = status ? status->error_info : feedback->error_info;
  const float error_value = status ? status->error_value : feedback->error_value;

  if (error_id != 0 || error_info != 0) {
    std::string error_str = utils::convertErrorDataToStr(error_id, error_info);
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, error_str);

    stat.add("error_id", error_id);
    stat.add("error_info", error_info);
    stat.add("error_value", error_value);
    stat.add("error_description", error_str);

    updateErrorMap(
      "robot_error", error_str, diagnostic_msgs::msg::DiagnosticStatus::ERROR, now_time);
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "No error");
    removeError("robot_error");
  }
}

DiagnosticPublisherNode::DiagnosticPublisherNode() : Node("diagnostic_publisher_node")
{
  sim_mode_ = crane::get_or_declare_parameter(this, "sim_mode", true);
  int max_robot_id = crane::get_or_declare_parameter(this, "max_robot_id", 12);

  CraneVisualizerBuffer::activate(*this);
  visualizer_error = std::make_shared<VisualizerMessageBuilder>("receiver/diagnostic");

  // WorldModelの設定（ロボットデータ初期化より先に必要）
  world_model = std::make_unique<WorldModelWrapper>(*this);

  initializeRobots(max_robot_id);

  ping_subscription = create_subscription<crane_msgs::msg::PingStatusArray>(
    "/ping", 10,
    [this](const crane_msgs::msg::PingStatusArray & msg) { pingMessageCallback(msg); });

  feedback_subscription = create_subscription<crane_msgs::msg::RobotFeedbackArray>(
    "/robot_feedback", 10,
    [this](const crane_msgs::msg::RobotFeedbackArray & msg) { feedbackMessageCallback(msg); });

  status_subscription = create_subscription<crane_msgs::msg::RobotStatusArray>(
    "/robot_status", 10,
    [this](const crane_msgs::msg::RobotStatusArray & msg) { statusMessageCallback(msg); });

  timer = this->create_wall_timer(std::chrono::seconds(1), [this]() {
    for (auto & robot_data : robots_data) {
      if (robot_data->updater) {
        robot_data->updater->force_update();
      }
    }
  });

  visualization_timer =
    this->create_wall_timer(std::chrono::milliseconds(100), [this]() { visualizeRobotErrors(); });
}

auto DiagnosticPublisherNode::initializeRobots(int max_robot_id) -> void
{
  for (int i = 0; i <= max_robot_id; ++i) {
    robots_data.emplace_back(std::make_shared<RobotData>(i));
    robots_data.back()->initializeDiagnostics(
      this, world_model.get(), sim_mode_, &latest_ping_msg, &latest_feedback_msg,
      &latest_status_msg);
  }
}

auto DiagnosticPublisherNode::pingMessageCallback(const crane_msgs::msg::PingStatusArray & msg)
  -> void
{
  latest_ping_msg = msg;
}

auto DiagnosticPublisherNode::feedbackMessageCallback(
  const crane_msgs::msg::RobotFeedbackArray & msg) -> void
{
  latest_feedback_msg = msg;
}

auto DiagnosticPublisherNode::statusMessageCallback(const crane_msgs::msg::RobotStatusArray & msg)
  -> void
{
  latest_status_msg = msg;
}

auto DiagnosticPublisherNode::visualizeRobotErrors() -> void
{
  visualizer_error->clear();

  rclcpp::Time now = this->now();
  constexpr double ERROR_DISPLAY_TIMEOUT = 10.0;  // 10秒以上経過したエラーは表示しない
  constexpr double ERROR_MARKER_RADIUS = 0.15;    // ロボット周囲の円の半径
  constexpr double ERROR_TEXT_OFFSET = 0.15;      // エラーテキストの初期オフセット
  constexpr double ERROR_TEXT_INCREMENT = 0.08;   // 複数エラー時の増分

  // 描くのは world_model で available なロボットだけ（id の昇順）
  for (const auto & robot : world_model->ours().robotsWhere().available().get()) {
    if (robot->id >= robots_data.size()) {
      continue;
    }
    const auto & robot_data = robots_data[robot->id];
    const Point position = robot->pose.pos;

    double text_offset = 0.0;

    for (const auto & [error_type, error_info] : robot_data->error_map) {
      // エラーと警告のみを表示 (0: OK, 1: WARN, 2: ERROR, 3: STALE)
      if (error_info.level <= 0) {
        continue;
      }

      if (crane::isTimeout(error_info.timestamp, ERROR_DISPLAY_TIMEOUT, now)) {
        continue;
      }

      if (text_offset == 0.0) {
        std::string color = utils::getColorForErrorLevel(error_info.level);
        constexpr double opacity = 0.8;

        visualizer_error->circle()
          .center(position.x(), position.y())
          .radius(ERROR_MARKER_RADIUS)
          .stroke(color, opacity)
          .strokeWidth(2.0)
          .fill("none")
          .build();
      }

      std::string color = utils::getColorForErrorLevel(error_info.level);

      visualizer_error->drawCenteredLabel(
        Point(position.x(), position.y() + text_offset + ERROR_TEXT_OFFSET), error_info.message,
        color, 50.0);

      text_offset += ERROR_TEXT_INCREMENT;
    }
  }

  visualizer_error->flush();
  CraneVisualizerBuffer::publish();
}

}  // namespace crane
