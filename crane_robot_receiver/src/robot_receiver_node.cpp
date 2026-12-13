// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <boost/asio.hpp>
#include <cmath>
#include <crane_comm/unicast.hpp>
#include <crane_msgs/msg/robot_feedback.hpp>
#include <crane_msgs/msg/robot_feedback_array.hpp>
#include <crane_robot_receiver/robot_feedback_aggregation.hpp>
#include <crane_utils/parameter.hpp>
#include <deque>
#include <format>
#include <limits>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <thread>

namespace asio = boost::asio;
using crane::robot_receiver::RobotFeedback;
namespace protocol = crane::robot_receiver::protocol;

class RobotFeedbackReceiver
{
public:
  // robot_id は呼び出し側から明示的に受け取る。
  // 以前は port - 50100 と直書きしており、port_base パラメータを変更すると
  // robot_id が丸ごとずれていた（port_base=50800 なら robot_id が 700 台になる）。
  RobotFeedbackReceiver(
    asio::io_context & io_ctx, const std::string & host, const int port,
    const int drive_status_port, const int robot_id)
  : robot_id(robot_id),
    async_receiver_(
      std::make_unique<crane::AsyncUdpReceiver>(io_ctx, host, port, protocol::BUFFER_SIZE)),
    drive_status_receiver_(
      std::make_unique<crane::AsyncUdpReceiver>(
        io_ctx, host, drive_status_port, protocol::BUFFER_SIZE)),
    clock(RCL_ROS_TIME)
  {
    async_receiver_->startReceive(
      [this](const std::vector<char> & buf, size_t size) { onReceive(buf, size); });
    drive_status_receiver_->startReceive(
      [this](const std::vector<char> & buf, size_t size) { onDriveStatusReceive(buf, size); });
  }

  // asioスレッドから呼ばれる
  void onReceive(const std::vector<char> & buf, size_t size)
  {
    auto stamp = clock.now();
    std::lock_guard<std::mutex> lock(mutex_);
    // 検証条件は protocol::validatePacket に一本化する。
    // ここに独自の検証を足すと、ヘッダ側の定義と乖離したまま両方が生き残る。
    const auto validation = protocol::validatePacket(buf, size);
    if (!validation.size_valid) {
      ++size_mismatch_count_;
      ++invalid_packet_count_;
      return;
    }
    if (!validation.sync_valid) {
      ++sync_error_count_;
      ++invalid_packet_count_;
      return;
    }
    if (!validation.crc_valid) {
      ++crc_error_count_;
      ++invalid_packet_count_;
      return;
    }

    if (machine_ != validation.machine) {
      machine_ = validation.machine;
      packet_queue_.clear();
      last_output_.reset();
      receive_timestamps_.clear();
      has_last_counter_ = false;
      drive_status_matcher_.reset();
      RCLCPP_INFO(
        rclcpp::get_logger("robot_receiver_node"), "Robot %d feedback: %s", robot_id,
        machine_ == protocol::MachineType::Atlas ? "4WS" : "Orion");
    }
    RobotFeedback new_packet = protocol::decodePacket(buf, stamp);
    // 駆動状態通知の照合は姿勢・位置の欠測(NaN)に影響されない（specs/common/drive_status.md）
    drive_status_matcher_.onFeedback(
      validation.machine, new_packet.tx_cycle_count, new_packet.counter, stamp);
    updateCounterStatsLocked(new_packet.counter);
    ++valid_packet_count_;
    receive_timestamps_.push_back(stamp);
    pruneTimestampsLocked();
    // J13で未取得の姿勢・位置はNaN。通信統計には含め、制御用の平均には渡さない。
    if (
      machine_ == protocol::MachineType::Atlas &&
      (!std::isfinite(new_packet.yaw_angle) || !std::isfinite(new_packet.odom[0]) ||
       !std::isfinite(new_packet.odom[1]))) {
      packet_queue_.clear();
      last_output_.reset();
      return;
    }
    packet_queue_.push_back(new_packet);
  }

  // Atlas 駆動状態通知（8B、224.5.20.(100+N):(50400+N)）の受信ハンドラ
  void onDriveStatusReceive(const std::vector<char> & buf, size_t size)
  {
    auto stamp = clock.now();
    std::lock_guard<std::mutex> lock(mutex_);
    const auto validation = protocol::drive_status::validatePacket(buf, size);
    if (!validation.valid()) {
      return;
    }
    drive_status_matcher_.onDriveStatus(protocol::drive_status::decodePacket(buf, stamp));
  }

  auto getDriveStatus(rclcpp::Time now) -> protocol::drive_status::DriveStatusEvaluation
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return drive_status_matcher_.evaluate(now);
  }

  // ROS2タイマーから呼ばれる
  auto getLatestFeedback() -> std::optional<RobotFeedback>
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (last_output_) {
      applyPacketStatsLocked(*last_output_);
    }
    if (packet_queue_.empty()) {
      return last_output_;
    }

    auto result = crane::robot_receiver::aggregateFeedback(packet_queue_);
    packet_queue_.clear();
    if (result) {
      applyPacketStatsLocked(*result);
      last_output_ = std::move(result);
    }
    return last_output_;
  }

  struct IntervalStats
  {
    float mean_ms = 0.f;
    float min_ms = 0.f;
    float max_ms = 0.f;
    float stddev_ms = 0.f;
  };

  struct ReceiverStats
  {
    float packet_frequency_hz = 0.f;
    IntervalStats interval;
    uint32_t valid_packet_count = 0;
    uint32_t invalid_packet_count = 0;
    uint32_t sync_error_count = 0;
    uint32_t crc_error_count = 0;
    uint32_t size_mismatch_count = 0;
    uint32_t counter_jump_count = 0;
  };

  // 周波数と受信間隔統計を1回のロックでまとめて取得する
  auto getStats() -> ReceiverStats
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pruneTimestampsLocked();
    ReceiverStats result;
    result.packet_frequency_hz = static_cast<float>(receive_timestamps_.size());
    if (receive_timestamps_.size() >= 2) {
      result.interval = computeIntervalStatsLocked();
    }
    result.valid_packet_count = valid_packet_count_;
    result.invalid_packet_count = invalid_packet_count_;
    result.sync_error_count = sync_error_count_;
    result.crc_error_count = crc_error_count_;
    result.size_mismatch_count = size_mismatch_count_;
    result.counter_jump_count = counter_jump_count_;
    return result;
  }

  const int robot_id;

private:
  void updateCounterStatsLocked(uint8_t counter)
  {
    if (has_last_counter_) {
      const auto expected = static_cast<uint8_t>(last_counter_ + 1);
      if (counter != expected) {
        ++counter_jump_count_;
      }
    }
    has_last_counter_ = true;
    last_counter_ = counter;
  }

  void applyPacketStatsLocked(RobotFeedback & feedback) const
  {
    feedback.valid_packet_count = valid_packet_count_;
    feedback.invalid_packet_count = invalid_packet_count_;
    feedback.sync_error_count = sync_error_count_;
    feedback.crc_error_count = crc_error_count_;
    feedback.size_mismatch_count = size_mismatch_count_;
    feedback.counter_jump_count = counter_jump_count_;
  }

  // mutex_ を保持した状態で呼ぶこと
  void pruneTimestampsLocked()
  {
    using std::chrono::operator""ms;
    auto now = clock.now();
    while (!receive_timestamps_.empty() && (now - receive_timestamps_.front()) > 1000ms) {
      receive_timestamps_.pop_front();
    }
  }

  // mutex_ を保持した状態で呼ぶこと。サイズが2以上であることを確認してから呼ぶ
  auto computeIntervalStatsLocked() -> IntervalStats
  {
    const size_t n = receive_timestamps_.size() - 1;
    float sum = 0.f;
    float min_val = std::numeric_limits<float>::max();
    float max_val = std::numeric_limits<float>::lowest();
    for (size_t i = 1; i <= n; ++i) {
      float dt = static_cast<float>(
        (receive_timestamps_[i] - receive_timestamps_[i - 1]).nanoseconds() * 1e-6);
      sum += dt;
      if (dt < min_val) min_val = dt;
      if (dt > max_val) max_val = dt;
    }
    float mean = sum / static_cast<float>(n);
    float var = 0.f;
    for (size_t i = 1; i <= n; ++i) {
      float dt = static_cast<float>(
        (receive_timestamps_[i] - receive_timestamps_[i - 1]).nanoseconds() * 1e-6);
      float d = dt - mean;
      var += d * d;
    }
    return {mean, min_val, max_val, std::sqrt(var / static_cast<float>(n))};
  }

  std::unique_ptr<crane::AsyncUdpReceiver> async_receiver_;
  std::unique_ptr<crane::AsyncUdpReceiver> drive_status_receiver_;
  protocol::MachineType machine_ = protocol::MachineType::Unknown;
  protocol::drive_status::DriveStatusMatcher drive_status_matcher_;
  std::mutex mutex_;
  std::vector<RobotFeedback> packet_queue_;
  std::optional<RobotFeedback> last_output_;
  std::deque<rclcpp::Time> receive_timestamps_;
  uint32_t valid_packet_count_ = 0;
  uint32_t invalid_packet_count_ = 0;
  uint32_t sync_error_count_ = 0;
  uint32_t crc_error_count_ = 0;
  uint32_t size_mismatch_count_ = 0;
  uint32_t counter_jump_count_ = 0;
  bool has_last_counter_ = false;
  uint8_t last_counter_ = 0;
  rclcpp::Clock clock;
};

class RobotReceiverNode : public rclcpp::Node
{
  // receivers のソケットより後に破棄されるよう、receivers より先に宣言する
  crane::AsioContext asio_ctx_;

public:
  explicit RobotReceiverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("robot_receiver_node", options), clock(RCL_ROS_TIME)
  {
    int max_robot_id = crane::get_or_declare_parameter(this, "max_robot_id", 15);
    std::string ip_base = crane::get_or_declare_parameter(this, "multicast_ip_base", "224.5.20");
    int port_base = crane::get_or_declare_parameter(this, "port_base", 50100);
    int drive_status_port_base = crane::get_or_declare_parameter(
      this, "drive_status_port_base", protocol::drive_status::DRIVE_STATUS_PORT_BASE);
    int ip_offset = crane::get_or_declare_parameter(this, "ip_octet_offset", 100);

    publisher = create_publisher<crane_msgs::msg::RobotFeedbackArray>("/robot_feedback", 10);
    RCLCPP_INFO(get_logger(), "Listening for robot feedbacks (max_robot_id: %d)", max_robot_id);

    for (int i = 0; i <= max_robot_id; i++) {
      std::string ip = std::format("{}.{}", ip_base, i + ip_offset);
      int port = port_base + i;
      int drive_status_port = drive_status_port_base + i;
      try {
        receivers.push_back(
          std::make_shared<RobotFeedbackReceiver>(
            asio_ctx_.io_context, ip, port, drive_status_port, i));
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          get_logger(), "Failed to listen on %s:%d (drive_status:%d) for robot %d: %s", ip.c_str(),
          port, drive_status_port, i, e.what());
      }
    }

    asio_ctx_.start();

    using std::chrono::operator""ms;

    timer = rclcpp::create_timer(this, get_clock(), 10ms, [&]() {
      crane_msgs::msg::RobotFeedbackArray msg;

      auto now = clock.now();
      for (auto & receiver : receivers) {
        auto robot_feedback = receiver->getLatestFeedback();
        if (!robot_feedback) continue;

        // 古いデータは入れない(100msより古いデータはVisionより価値が薄い可能性が高い)
        if ((now - robot_feedback->received_stamp) >= 100ms) continue;

        crane_msgs::msg::RobotFeedback robot_feedback_msg;
        robot_feedback_msg.received_stamp = robot_feedback->received_stamp;
        robot_feedback_msg.robot_id = receiver->robot_id;
        robot_feedback_msg.machine_type = static_cast<uint8_t>(robot_feedback->machine_type);
        {
          auto s = receiver->getStats();
          robot_feedback_msg.packet_frequency_hz = s.packet_frequency_hz;
          robot_feedback_msg.receive_interval_mean_ms = s.interval.mean_ms;
          robot_feedback_msg.receive_interval_min_ms = s.interval.min_ms;
          robot_feedback_msg.receive_interval_max_ms = s.interval.max_ms;
          robot_feedback_msg.receive_interval_stddev_ms = s.interval.stddev_ms;
          robot_feedback_msg.valid_packet_count = s.valid_packet_count;
          robot_feedback_msg.invalid_packet_count = s.invalid_packet_count;
          robot_feedback_msg.sync_error_count = s.sync_error_count;
          robot_feedback_msg.crc_error_count = s.crc_error_count;
          robot_feedback_msg.size_mismatch_count = s.size_mismatch_count;
          robot_feedback_msg.counter_jump_count = s.counter_jump_count;
        }
        robot_feedback_msg.feedback_age_ms =
          static_cast<float>((now - robot_feedback->received_stamp).nanoseconds() * 1e-6);
        robot_feedback_msg.counter = robot_feedback->counter;
        robot_feedback_msg.kick_state = robot_feedback->kick_state;
        robot_feedback_msg.temperatures.assign(
          std::begin(robot_feedback->temperature), std::end(robot_feedback->temperature));

        robot_feedback_msg.error_id = robot_feedback->error_id;
        robot_feedback_msg.error_info = robot_feedback->error_info;
        robot_feedback_msg.error_value = robot_feedback->error_value;

        robot_feedback_msg.motor_current.assign(
          std::begin(robot_feedback->motor_current), std::end(robot_feedback->motor_current));
        robot_feedback_msg.ball_detection.assign(
          std::begin(robot_feedback->ball_detection), std::end(robot_feedback->ball_detection));
        robot_feedback_msg.ball_sensor = (robot_feedback_msg.ball_detection[0] == 1);
        robot_feedback_msg.yaw_angle = robot_feedback->yaw_angle;
        robot_feedback_msg.diff_angle = robot_feedback->diff_angle;
        robot_feedback_msg.odom.assign(robot_feedback->odom.begin(), robot_feedback->odom.end());
        robot_feedback_msg.odom_speed.assign(
          robot_feedback->odom_speed.begin(), robot_feedback->odom_speed.end());
        robot_feedback_msg.mouse_odom.assign(
          robot_feedback->mouse_odom.begin(), robot_feedback->mouse_odom.end());
        robot_feedback_msg.mouse_vel.assign(
          robot_feedback->mouse_vel.begin(), robot_feedback->mouse_vel.end());
        robot_feedback_msg.voltage.assign(
          robot_feedback->voltage.begin(), robot_feedback->voltage.end());
        robot_feedback_msg.values = robot_feedback->values;
        robot_feedback_msg.steering_angles.assign(
          robot_feedback->steering_angle.begin(), robot_feedback->steering_angle.end());
        robot_feedback_msg.steering_motor_temperatures.assign(
          robot_feedback->steering_motor_temperature.begin(),
          robot_feedback->steering_motor_temperature.end());
        const auto drive_status = receiver->getDriveStatus(now);
        robot_feedback_msg.drive_status_valid = drive_status.valid;
        robot_feedback_msg.ai_drive_allowed = drive_status.ai_drive_allowed;
        msg.feedback.push_back(robot_feedback_msg);
      }
      publisher->publish(msg);
    });
  }

  // asio_ctx_ は receivers より後に破棄されるので、その前に io スレッドを止める。
  // 止めないと、破棄中の receivers の受信ハンドラが io スレッドで走りうる
  ~RobotReceiverNode()
  {
    asio_ctx_.work_guard.reset();
    asio_ctx_.io_context.stop();
    if (asio_ctx_.thread.joinable()) asio_ctx_.thread.join();
  }

  std::vector<std::shared_ptr<RobotFeedbackReceiver>> receivers;

  rclcpp::Publisher<crane_msgs::msg::RobotFeedbackArray>::SharedPtr publisher;

private:
  rclcpp::TimerBase::SharedPtr timer;

  rclcpp::Clock clock;
};

auto main(int argc, char * argv[]) -> int
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotReceiverNode>());
  rclcpp::shutdown();
  return 0;
}
