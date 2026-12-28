// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <boost/asio.hpp>
#include <chrono>
#include <cmath>
#include <crane_comm/unicast.hpp>
#include <crane_msgs/msg/cm4_diagnostics.hpp>
#include <crane_msgs/msg/robot_feedback.hpp>
#include <crane_msgs/msg/robot_feedback_array.hpp>
#include <crane_msgs/msg/robot_status_array.hpp>
#include <crane_robot_receiver/cm4_diagnostics_protocol.hpp>
#include <crane_robot_receiver/cm4_status_protocol.hpp>
#include <crane_robot_receiver/feedback_subscription.hpp>
#include <crane_robot_receiver/robot_feedback_aggregation.hpp>
#include <crane_utils/parameter.hpp>
#include <deque>
#include <format>
#include <limits>
#include <map>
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
  // feedback_host は unicast の bind 先（通常 0.0.0.0）。
  // status_host は駆動状態の multicast グループ。
  RobotFeedbackReceiver(
    asio::io_context & io_ctx, const std::string & feedback_host, const std::string & status_host,
    const int port, const int drive_status_port, const int robot_id)
  : robot_id(robot_id),
    async_receiver_(
      std::make_unique<crane::AsyncUdpReceiver>(
        io_ctx, feedback_host, port, protocol::BUFFER_SIZE)),
    drive_status_receiver_(
      std::make_unique<crane::AsyncUdpReceiver>(
        io_ctx, status_host, drive_status_port, protocol::BUFFER_SIZE)),
    clock(RCL_ROS_TIME)
  {
    async_receiver_->startReceive(
      [this](const std::vector<char> & buf, size_t size) { onReceive(buf, size); });
    drive_status_receiver_->startReceive(
      [this](const std::vector<char> & buf, size_t size) { onDriveStatusReceive(buf, size); });
  }

  // CM4 へ feedback 購読パケットを送る。受信ソケットと同じソケットから送るので、
  // 送信元ポート（= feedback の受信ポート）がそのまま返送先になる。
  // ttl_s=0 は購読解除。
  void subscribe(const std::string & cm4_host, int cm4_port, uint8_t ttl_s)
  {
    const auto packet = crane::robot_receiver::feedback_subscription::encode(ttl_s);
    async_receiver_->sendTo(cm4_host, cm4_port, packet.data(), packet.size());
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
    // Atlasで未取得の姿勢（specs/common/feedback_packet.md）はNaN。通信統計には含め、制御用の平均には渡さない。
    // 位置・オドメトリ速度は現行のAtlasでは常にNaN（specs/common/feedback_packet.md）なので
    // 除外の条件にしない。条件にすると Atlas の帰還が一切配信されず、機体種別や駆動状態も届かない。
    // 位置のNaNは集約後もNaNのまま配信し、消費側が有限判定で扱う。
    if (!protocol::isUsableAtlasFeedback(machine_, new_packet)) {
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

// CM4 診断パケット（224.5.20.(100+N):(50300+N)、100B）の受信。制御には使わない。
// 受信したパケットは復号して溜め、ROS タイマーから取り出して /cm4_diagnostics に出す。
class Cm4DiagnosticsReceiver
{
public:
  Cm4DiagnosticsReceiver(
    asio::io_context & io_ctx, const std::string & host, const int port, const int robot_id)
  : robot_id(robot_id),
    receiver_(std::make_unique<crane::AsyncUdpReceiver>(io_ctx, host, port, protocol::BUFFER_SIZE)),
    clock_(RCL_ROS_TIME)
  {
    receiver_->startReceive(
      [this](const std::vector<char> & buf, size_t size) { onReceive(buf, size); });
  }

  // asio スレッドから呼ばれる
  void onReceive(const std::vector<char> & buf, size_t size)
  {
    namespace diag = crane::robot_receiver::cm4_diagnostics;
    const auto stamp = clock_.now();
    std::lock_guard<std::mutex> lock(mutex_);
    switch (diag::validate(buf, size)) {
      case diag::Validation::WrongSize:
        ++size_mismatch_count_;
        return;
      case diag::Validation::UnsupportedVersion:
        ++unsupported_version_count_;
        return;
      case diag::Validation::Ok:
        break;
    }
    // 溜め込みすぎないよう、古いものから捨てる（タイマーは 10ms 周期で空にする）
    if (queue_.size() >= MAX_QUEUE) {
      queue_.pop_front();
    }
    queue_.emplace_back(stamp, diag::decode(buf));
  }

  auto takeAll()
    -> std::vector<std::pair<rclcpp::Time, crane::robot_receiver::cm4_diagnostics::Packet>>
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::pair<rclcpp::Time, crane::robot_receiver::cm4_diagnostics::Packet>> result(
      queue_.begin(), queue_.end());
    queue_.clear();
    return result;
  }

  auto discardedCount() -> uint32_t
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return size_mismatch_count_ + unsupported_version_count_;
  }

  const int robot_id;

private:
  static constexpr size_t MAX_QUEUE = 64;
  std::unique_ptr<crane::AsyncUdpReceiver> receiver_;
  std::mutex mutex_;
  std::deque<std::pair<rclcpp::Time, crane::robot_receiver::cm4_diagnostics::Packet>> queue_;
  uint32_t size_mismatch_count_ = 0;
  uint32_t unsupported_version_count_ = 0;
  rclcpp::Clock clock_;
};

// CM4 共通状態パケット（224.5.20.(100+N):(50200+N)、55B）の受信。
// 最新の1件だけ保持し、到着時刻で鮮度を判定する（古い値を新しい値として繰り返さない）。
class Cm4StatusReceiver
{
public:
  Cm4StatusReceiver(
    asio::io_context & io_ctx, const std::string & host, const int port, const int robot_id)
  : robot_id(robot_id),
    receiver_(std::make_unique<crane::AsyncUdpReceiver>(io_ctx, host, port, protocol::BUFFER_SIZE)),
    clock_(RCL_ROS_TIME)
  {
    receiver_->startReceive(
      [this](const std::vector<char> & buf, size_t size) { onReceive(buf, size); });
  }

  // asio スレッドから呼ばれる
  void onReceive(const std::vector<char> & buf, size_t size)
  {
    namespace status = crane::robot_receiver::cm4_status;
    const auto stamp = clock_.now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (status::validate(buf, size) != status::Validation::Ok) {
      ++discarded_count_;
      return;
    }
    latest_ = std::make_pair(stamp, status::decode(buf));
  }

  auto latest() -> std::optional<std::pair<rclcpp::Time, crane::robot_receiver::cm4_status::Packet>>
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_;
  }

  auto discardedCount() -> uint32_t
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return discarded_count_;
  }

  const int robot_id;

private:
  std::unique_ptr<crane::AsyncUdpReceiver> receiver_;
  std::mutex mutex_;
  std::optional<std::pair<rclcpp::Time, crane::robot_receiver::cm4_status::Packet>> latest_;
  uint32_t discarded_count_ = 0;
  rclcpp::Clock clock_;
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
    // feedback は CM4 への購読 + unicast（specs/common/feedback_subscription.md）。
    // 受信ポートは port_base + id。sim は同一ホストの cm4_sim（50100+id）と
    // 衝突するので 50900 へずらす。
    int port_base = crane::get_or_declare_parameter(this, "port_base", 50100);
    const std::string feedback_bind_address =
      crane::get_or_declare_parameter(this, "feedback_bind_address", "0.0.0.0");
    // 購読先。空なら <cm4_ip_base>.(ip_octet_offset + id)、実機は全機 12360 固定。
    // sim は cm4_sim が 1 プロセスで複数機を担当するので、
    // host=127.0.0.1・stride=1（12360+id）にする。
    const std::string cm4_ip_base =
      crane::get_or_declare_parameter(this, "cm4_ip_base", "192.168.20");
    const std::string subscribe_host = crane::get_or_declare_parameter(this, "subscribe_host", "");
    const int subscribe_port = crane::get_or_declare_parameter(
      this, "subscribe_port", crane::robot_receiver::feedback_subscription::DEFAULT_PORT);
    const int subscribe_port_stride =
      crane::get_or_declare_parameter(this, "subscribe_port_stride", 0);
    const int subscribe_interval_ms =
      crane::get_or_declare_parameter(this, "subscribe_interval_ms", 1000);
    subscribe_ttl_s_ = static_cast<uint8_t>(std::clamp(
      crane::get_or_declare_parameter(this, "subscribe_ttl_s", 5), 1,
      static_cast<int>(crane::robot_receiver::feedback_subscription::MAX_TTL_S)));
    int drive_status_port_base = crane::get_or_declare_parameter(
      this, "drive_status_port_base", protocol::drive_status::DRIVE_STATUS_PORT_BASE);
    int ip_offset = crane::get_or_declare_parameter(this, "ip_octet_offset", 100);
    int cm4_diagnostics_port_base = crane::get_or_declare_parameter(
      this, "cm4_diagnostics_port_base", crane::robot_receiver::cm4_diagnostics::PORT_BASE);

    int cm4_status_port_base = crane::get_or_declare_parameter(
      this, "cm4_status_port_base", crane::robot_receiver::cm4_status::PORT_BASE);

    publisher = create_publisher<crane_msgs::msg::RobotFeedbackArray>("/robot_feedback", 10);
    status_publisher = create_publisher<crane_msgs::msg::RobotStatusArray>("/robot_status", 10);
    cm4_diagnostics_publisher =
      create_publisher<crane_msgs::msg::Cm4Diagnostics>("/cm4_diagnostics", 100);
    RCLCPP_INFO(get_logger(), "Listening for robot feedbacks (max_robot_id: %d)", max_robot_id);

    for (int i = 0; i <= max_robot_id; i++) {
      std::string ip = std::format("{}.{}", ip_base, i + ip_offset);
      int port = port_base + i;
      int drive_status_port = drive_status_port_base + i;
      try {
        // feedback は unicast の購読。bind するのはワイルドカード。駆動状態は従来どおり multicast
        auto receiver = std::make_shared<RobotFeedbackReceiver>(
          asio_ctx_.io_context, feedback_bind_address, ip, port, drive_status_port, i);
        receivers.push_back(receiver);
        subscriptions_.push_back(
          {receiver,
           subscribe_host.empty() ? std::format("{}.{}", cm4_ip_base, i + ip_offset)
                                  : subscribe_host,
           subscribe_port + subscribe_port_stride * i});
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          get_logger(), "Failed to listen on %s:%d (drive_status:%d) for robot %d: %s",
          feedback_bind_address.c_str(), port, drive_status_port, i, e.what());
      }
    }

    for (int i = 0; i <= max_robot_id; i++) {
      std::string ip = std::format("{}.{}", ip_base, i + ip_offset);
      int port = cm4_diagnostics_port_base + i;
      try {
        cm4_diagnostics_receivers.push_back(
          std::make_shared<Cm4DiagnosticsReceiver>(asio_ctx_.io_context, ip, port, i));
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          get_logger(), "Failed to listen on %s:%d (cm4 diagnostics) for robot %d: %s", ip.c_str(),
          port, i, e.what());
      }
    }

    for (int i = 0; i <= max_robot_id; i++) {
      std::string ip = std::format("{}.{}", ip_base, i + ip_offset);
      int port = cm4_status_port_base + i;
      try {
        cm4_status_receivers.push_back(
          std::make_shared<Cm4StatusReceiver>(asio_ctx_.io_context, ip, port, i));
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          get_logger(), "Failed to listen on %s:%d (cm4 status) for robot %d: %s", ip.c_str(), port,
          i, e.what());
      }
    }

    asio_ctx_.start();

    using std::chrono::operator""ms;

    // 購読は TTL 付きのリース。受信者が止まれば CM4 側が自動で配信を止める。
    // 1 s 周期で更新する（ttl_s の 1/3 以下）。初回はすぐ送る
    sendSubscriptions(subscribe_ttl_s_);
    subscribe_timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(subscribe_interval_ms),
      [this]() { sendSubscriptions(subscribe_ttl_s_); });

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
        robot_feedback_msg.drive_state = drive_status.state;
        msg.feedback.push_back(robot_feedback_msg);
      }
      publisher->publish(msg);
      publishCm4Diagnostics();
      publishRobotStatus(now);
    });
  }

  // asio_ctx_ は receivers より後に破棄されるので、その前に io スレッドを止める。
  // 止めないと、破棄中の receivers の受信ハンドラが io スレッドで走りうる
  ~RobotReceiverNode()
  {
    // 購読を即時解除して CM4 が TTL 切れまで送り続けないようにする（best effort）
    sendSubscriptions(0);
    std::this_thread::sleep_for(
      std::chrono::milliseconds(50));  // post した送信を io スレッドに流させる
    asio_ctx_.work_guard.reset();
    asio_ctx_.io_context.stop();
    if (asio_ctx_.thread.joinable()) asio_ctx_.thread.join();
  }

  std::vector<std::shared_ptr<RobotFeedbackReceiver>> receivers;
  std::vector<std::shared_ptr<Cm4DiagnosticsReceiver>> cm4_diagnostics_receivers;
  rclcpp::Publisher<crane_msgs::msg::Cm4Diagnostics>::SharedPtr cm4_diagnostics_publisher;
  std::vector<std::shared_ptr<Cm4StatusReceiver>> cm4_status_receivers;
  rclcpp::Publisher<crane_msgs::msg::RobotStatusArray>::SharedPtr status_publisher;

  rclcpp::Publisher<crane_msgs::msg::RobotFeedbackArray>::SharedPtr publisher;

private:
  struct Subscription
  {
    std::shared_ptr<RobotFeedbackReceiver> receiver;
    std::string host;
    int port;
  };

  void sendSubscriptions(uint8_t ttl_s)
  {
    for (const auto & s : subscriptions_) s.receiver->subscribe(s.host, s.port, ttl_s);
  }

  std::vector<Subscription> subscriptions_;
  uint8_t subscribe_ttl_s_ = 5;
  rclcpp::TimerBase::SharedPtr subscribe_timer_;

  // 破棄は累計で数えているので、前回の警告以降に増えた分だけを機体ごとに通知する。
  // 累計をそのまま警告すると復旧後も出続け、他の機体の新しい異常を隠す
  void warnNewDiscards(Cm4DiagnosticsReceiver & receiver)
  {
    using std::chrono_literals::operator""s;
    const auto discarded = receiver.discardedCount();
    auto & state = cm4_diagnostics_discard_state_[receiver.robot_id];
    if (discarded == state.reported) {
      return;
    }
    const auto now = clock.now();
    // 同じ機体の警告は 10 秒に 1 回まで。間引いた分は次の警告にまとめて入る
    if (state.reported != 0 && (now - state.last_warn) < 10s) {
      return;
    }
    RCLCPP_WARN(
      get_logger(),
      "robot %d: CM4 診断パケットを %u 件破棄しました（長さが 100B でない、または version が 1 "
      "でない。累計 %u）",
      receiver.robot_id, discarded - state.reported, discarded);
    state.reported = discarded;
    state.last_warn = now;
  }

  struct DiscardWarnState
  {
    uint32_t reported = 0;
    rclcpp::Time last_warn{0, 0, RCL_ROS_TIME};
  };
  std::map<int, DiscardWarnState> cm4_diagnostics_discard_state_;

  void publishCm4Diagnostics()
  {
    for (auto & receiver : cm4_diagnostics_receivers) {
      for (const auto & [stamp, p] : receiver->takeAll()) {
        crane_msgs::msg::Cm4Diagnostics m;
        m.header.stamp = stamp;
        m.robot_id = receiver->robot_id;
        m.version = p.version;
        m.reason = p.reason;
        m.flags = p.flags;
        m.control_mode = p.control_mode;
        m.uptime_ms = p.uptime_ms;
        m.build_id = p.build_id;
        m.command_check_counter = p.command_check_counter;
        m.tx_check_counter = p.tx_check_counter;
        m.feedback_check_counter = p.feedback_check_counter;
        m.path_header = p.path_header;
        m.command_sequence = p.command_sequence;
        m.command_age_ms = p.command_age_ms;
        m.command_interval_max_ms = p.command_interval_max_ms;
        m.feedback_age_ms = p.feedback_age_ms;
        m.command_count = p.command_count;
        m.command_lost_count = p.command_lost_count;
        m.command_discard_count = p.command_discard_count;
        m.feedback_discard_count = p.feedback_discard_count;
        m.config_accept_count = p.config_accept_count;
        m.config_reject_count = p.config_reject_count;
        m.output_velocity_r = p.output_velocity_r;
        m.output_velocity_theta = p.output_velocity_theta;
        m.position_x = p.position_x;
        m.position_y = p.position_y;
        m.target_x = p.target_x;
        m.target_y = p.target_y;
        m.target_speed = p.target_speed;
        m.path_remaining = p.path_remaining;
        m.position_gain = p.position_gain;
        m.integral_gain = p.integral_gain;
        m.derivative_gain = p.derivative_gain;
        m.deceleration = p.deceleration;
        m.position_tolerance = p.position_tolerance;
        m.lateral_acceleration = p.lateral_acceleration;
        m.path_deceleration = p.path_deceleration;
        m.lookahead_distance = p.lookahead_distance;
        cm4_diagnostics_publisher->publish(m);
      }
      warnNewDiscards(*receiver);
    }
  }

  // 到着から 100 ms 未満の最新状態だけを配信する（/robot_feedback と同じ鮮度規則）
  void publishRobotStatus(const rclcpp::Time & now)
  {
    using std::chrono::operator""ms;
    crane_msgs::msg::RobotStatusArray array;
    for (auto & receiver : cm4_status_receivers) {
      warnNewStatusDiscards(*receiver, now);
      const auto latest = receiver->latest();
      if (!latest) continue;
      const auto & [stamp, p] = *latest;
      if ((now - stamp) >= 100ms) continue;

      crane_msgs::msg::RobotStatus m;
      m.received_stamp = stamp;
      m.robot_id = receiver->robot_id;
      m.version = p.version;
      m.machine_type = p.machine_type;
      m.hardware_flags = p.hardware_flags;
      m.has_local_camera =
        (p.hardware_flags & crane::robot_receiver::cm4_status::HARDWARE_FLAG_LOCAL_CAMERA) != 0;
      m.position_x = p.position_x;
      m.position_y = p.position_y;
      m.velocity_x = p.velocity_x;
      m.velocity_y = p.velocity_y;
      m.yaw = p.yaw;
      m.ball_detect = p.ball_detect != 0;
      m.error_id = p.error_id;
      m.error_info = p.error_info;
      m.error_value = p.error_value;
      m.battery_voltage = p.battery_voltage;
      m.capacitor_voltage = p.capacitor_voltage;
      m.drive_motor_temp = p.drive_motor_temp;
      m.steering_motor_temp = p.steering_motor_temp;
      m.fet_temp = p.fet_temp;
      m.coil_temp = p.coil_temp;
      m.drive_motor_current = p.drive_motor_current;
      m.status_age_ms = static_cast<float>((now - stamp).nanoseconds() * 1e-6);
      array.status.push_back(m);
    }
    status_publisher->publish(array);
  }

  // 前回の警告以降に増えた破棄だけを、機体ごとに 10 秒に 1 回まで通知する
  void warnNewStatusDiscards(Cm4StatusReceiver & receiver, const rclcpp::Time & now)
  {
    using std::chrono_literals::operator""s;
    const auto discarded = receiver.discardedCount();
    auto & state = cm4_status_discard_state_[receiver.robot_id];
    if (discarded == state.reported) return;
    if (state.reported != 0 && (now - state.last_warn) < 10s) return;
    RCLCPP_WARN(
      get_logger(),
      "robot %d: CM4 共通状態パケットを %u 件破棄しました（長さが 55B でない、version が 1 でない、"
      "機種が未定義、または数値が有限でない。累計 %u）",
      receiver.robot_id, discarded - state.reported, discarded);
    state.reported = discarded;
    state.last_warn = now;
  }
  std::map<int, DiscardWarnState> cm4_status_discard_state_;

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
