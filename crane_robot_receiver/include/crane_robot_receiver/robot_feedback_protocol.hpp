// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_RECEIVER__ROBOT_FEEDBACK_PROTOCOL_HPP_
#define CRANE_ROBOT_RECEIVER__ROBOT_FEEDBACK_PROTOCOL_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <rclcpp/time.hpp>
#include <vector>

namespace crane::robot_receiver
{

// ロボットフィードバックプロトコル定数
namespace protocol
{
// パケットサイズ
constexpr size_t PACKET_SIZE = 128;

// 受信バッファサイズ
constexpr size_t BUFFER_SIZE = 2048;

// バイトオフセット定義。正本は ibis-ssl/specs の common/feedback_packet.md。
namespace offset
{
constexpr int SYNC_0 = 0;
constexpr int SYNC_1 = 1;
constexpr int CRC = 2;  // CRC-8/ATM。対象は byte 3..127
constexpr int COUNTER = 3;

// コア機能
constexpr int TX_CYCLE_COUNT = 4;
constexpr int ERROR_ID = 5;
constexpr int ERROR_INFO = 7;
constexpr int ERROR_VALUE = 9;

// メイン基板
constexpr int YAW_ANGLE = 13;  // imu_yaw_deg
constexpr int BALL_DETECTION_0 = 17;
constexpr int BALL_DETECTION_1 = 18;
constexpr int BALL_DETECTION_2 = 19;  // ball_detection_extra
constexpr int DIFF_ANGLE = 20;

// 電源基板
constexpr int VOLTAGE_0 = 24;  // battery_voltage
constexpr int KICK_STATE = 28;
constexpr int TEMP_FET = 29;
constexpr int TEMP_COIL_0 = 30;
constexpr int TEMP_COIL_1 = 31;
constexpr int VOLTAGE_1 = 32;  // capacitor_boost_voltage
constexpr int MOUSE_ODOM_X = 36;
constexpr int MOUSE_ODOM_Y = 40;
constexpr int MOUSE_VEL_X = 44;
constexpr int MOUSE_VEL_Y = 48;
constexpr int MOUSE_QUALITY = 52;

// モーター基板
constexpr int MOTOR_CURRENT_0 = 56;
constexpr int TEMP_MOTOR_0 = 60;
constexpr int OUTPUT_VEL_X = 64;
constexpr int OUTPUT_VEL_Y = 68;
constexpr int MOTOR_FEEDBACK_0 = 72;
constexpr int LOCAL_ODOM_SPEED_MVF_X = 88;
constexpr int LOCAL_ODOM_SPEED_MVF_Y = 92;
constexpr int LOCAL_ODOM_SPEED_MVF_W = 96;
constexpr int STEERING_ANGLE_0 = 100;  // 各 2 バイト、上位バイト先行、±10π rad（0xFFFF は無効）
constexpr int TEMP_STEERING_MOTOR_0 = 108;  // 各 1 バイト、ステアモーター温度 [°C]

// 制御
constexpr int ODOM_X = 112;  // vision_based_position_x
constexpr int ODOM_Y = 116;
constexpr int ODOM_SPEED_X = 120;  // global_odom_speed_x
constexpr int ODOM_SPEED_Y = 124;
}  // namespace offset

// 定数値
constexpr float MOTOR_CURRENT_SCALE = 10.0f;
constexpr int KICK_STATE_SCALE = 10;
constexpr int FLOAT_SIZE = 4;
constexpr uint8_t SYNC_0_VALUE = 0xAB;
constexpr uint8_t SYNC_1_VALUE = 0xEA;
constexpr uint8_t SYNC_1_4WS = 0xEB;
constexpr float STEERING_ANGLE_RANGE = 10.0f * static_cast<float>(M_PI);
constexpr uint16_t STEERING_ANGLE_INVALID = 0xFFFF;

// 機種識別（specs/common/feedback_packet.md の byte 1 同期値、
// 番号は common/cm4_status_packet.md と統一）
enum class MachineType : uint8_t {
  Unknown = 0,
  Orion = 1,
  Atlas = 2,
};

inline auto detectMachineType(uint8_t sync_1) -> MachineType
{
  if (sync_1 == SYNC_1_VALUE) {
    return MachineType::Orion;
  }
  if (sync_1 == SYNC_1_4WS) {
    return MachineType::Atlas;
  }
  return MachineType::Unknown;
}

// ステア現在角度の 2 バイト復号（上位バイト先行、±10π rad、0x7FFF が 0 rad、0xFFFF は無効 → NaN）
inline auto decodeSteeringAngle(uint8_t byte_high, uint8_t byte_low) -> float
{
  const uint16_t raw = static_cast<uint16_t>((static_cast<uint16_t>(byte_high) << 8) | byte_low);
  if (raw == STEERING_ANGLE_INVALID) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  return (static_cast<float>(raw) - 32767.0f) * STEERING_ANGLE_RANGE / 32767.0f;
}

// CRC-8/ATM（多項式 0x07、初期値 0、入出力反転なし、最終 XOR 0）。"123456789" → 0xF4
template <typename BufferT>
inline auto crc8(const BufferT & buffer, size_t begin, size_t end) -> uint8_t
{
  uint8_t crc = 0;
  for (size_t i = begin; i < end; ++i) {
    crc ^= static_cast<uint8_t>(buffer[i]);
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<uint8_t>((crc & 0x80) ? ((crc << 1) ^ 0x07) : (crc << 1));
    }
  }
  return crc;
}

struct PacketValidationResult
{
  MachineType machine = MachineType::Unknown;
  bool size_valid = false;
  bool sync_valid = false;
  bool crc_valid = false;

  [[nodiscard]] auto valid() const -> bool { return size_valid && sync_valid && crc_valid; }
};

template <typename BufferT>
inline auto readRawByte(const BufferT & buffer, size_t offset) -> uint8_t
{
  return static_cast<uint8_t>(buffer[offset]);
}

template <typename BufferT>
inline auto readFloat(const BufferT & buffer, int offset) -> float
{
  float value;
  std::memcpy(&value, &buffer[offset], sizeof(float));
  return value;
}

// received_size は今回の受信で実際に届いたバイト数。
// buffer は使い回しの受信バッファで BUFFER_SIZE (2048) 長のまま渡されるため、
// buffer.size() をパケット長と見なしてはならない。
template <typename BufferT>
inline auto validatePacket(const BufferT & buffer, size_t received_size) -> PacketValidationResult
{
  PacketValidationResult result;
  result.size_valid = received_size == PACKET_SIZE && buffer.size() >= PACKET_SIZE;
  if (!result.size_valid) {
    return result;
  }

  if (readRawByte(buffer, offset::SYNC_0) == SYNC_0_VALUE) {
    result.machine = detectMachineType(readRawByte(buffer, offset::SYNC_1));
  }
  result.sync_valid = result.machine != MachineType::Unknown;
  result.crc_valid = crc8(buffer, offset::COUNTER, PACKET_SIZE) == readRawByte(buffer, offset::CRC);
  return result;
}

// バッファ読み取りヘルパー関数 (std::memcpyを使用)
inline auto readUint16(const std::vector<char> & buffer, int offset) -> uint16_t
{
  uint16_t value;
  std::memcpy(&value, &buffer[offset], sizeof(uint16_t));
  return value;
}

inline auto readByte(const std::vector<char> & buffer, int offset) -> uint8_t
{
  return static_cast<uint8_t>(buffer[offset]);
}
}  // namespace protocol

struct RobotFeedback
{
  rclcpp::Time received_stamp;

  protocol::MachineType machine_type = protocol::MachineType::Unknown;

  uint8_t counter = 0;

  uint8_t tx_cycle_count = 0;

  uint8_t kick_state = 0;

  uint8_t temperature[7] = {};

  uint16_t error_id = 0;

  uint16_t error_info = 0;

  float error_value = 0.0f;

  float motor_current[4] = {};

  // 2 つのセンサーと追加センサーの 3 要素。[3] は常に 0。
  uint8_t ball_detection[4] = {};

  bool ball_sensor = false;

  float yaw_angle = 0.0f;

  float diff_angle = 0.0f;

  std::array<float, 2> odom = {0.0f, 0.0f};

  std::array<float, 2> odom_speed = {0.0f, 0.0f};

  std::array<float, 2> mouse_odom = {0.0f, 0.0f};

  std::array<float, 2> mouse_vel = {0.0f, 0.0f};

  std::array<float, 2> voltage = {0.0f, 0.0f};

  float feedback_age_ms = 0.0f;

  uint32_t valid_packet_count = 0;

  uint32_t invalid_packet_count = 0;

  uint32_t sync_error_count = 0;

  uint32_t crc_error_count = 0;

  uint32_t size_mismatch_count = 0;

  uint32_t counter_jump_count = 0;

  std::array<float, 4> steering_angle = {0.0f, 0.0f, 0.0f, 0.0f};

  std::array<uint8_t, 4> steering_motor_temperature = {};

  std::vector<float> values;
};

namespace protocol
{
inline auto decodeCommonPacket(const std::vector<char> & buf, rclcpp::Time stamp) -> RobotFeedback
{
  RobotFeedback feedback;
  feedback.received_stamp = stamp;

  // 基本情報
  feedback.machine_type = detectMachineType(readByte(buf, offset::SYNC_1));
  feedback.counter = readByte(buf, offset::COUNTER);
  feedback.tx_cycle_count = readByte(buf, offset::TX_CYCLE_COUNT);
  feedback.yaw_angle = readFloat(buf, offset::YAW_ANGLE);
  feedback.voltage[0] = readFloat(buf, offset::VOLTAGE_0);

  // ボール検出
  feedback.ball_detection[0] = readByte(buf, offset::BALL_DETECTION_0);
  feedback.ball_detection[1] = readByte(buf, offset::BALL_DETECTION_1);
  feedback.ball_detection[2] = readByte(buf, offset::BALL_DETECTION_2);
  feedback.kick_state = readByte(buf, offset::KICK_STATE) * KICK_STATE_SCALE;

  // エラー情報
  feedback.error_id = readUint16(buf, offset::ERROR_ID);
  feedback.error_info = readUint16(buf, offset::ERROR_INFO);
  feedback.error_value = readFloat(buf, offset::ERROR_VALUE);

  // モーター電流
  for (int i = 0; i < 4; ++i) {
    feedback.motor_current[i] = readByte(buf, offset::MOTOR_CURRENT_0 + i) / MOTOR_CURRENT_SCALE;
  }

  // 温度
  // RobotFeedback.msg の TEMP_* の並び（モーター 4、FET、コイル 2）に合わせる
  for (int i = 0; i < 4; ++i) {
    feedback.temperature[i] = readByte(buf, offset::TEMP_MOTOR_0 + i);
  }
  feedback.temperature[4] = readByte(buf, offset::TEMP_FET);
  feedback.temperature[5] = readByte(buf, offset::TEMP_COIL_0);
  feedback.temperature[6] = readByte(buf, offset::TEMP_COIL_1);

  // 角度と電圧
  feedback.diff_angle = readFloat(buf, offset::DIFF_ANGLE);
  feedback.voltage[1] = readFloat(buf, offset::VOLTAGE_1);

  // オドメトリ
  feedback.odom[0] = readFloat(buf, offset::ODOM_X);
  feedback.odom[1] = readFloat(buf, offset::ODOM_Y);
  feedback.odom_speed[0] = readFloat(buf, offset::ODOM_SPEED_X);
  feedback.odom_speed[1] = readFloat(buf, offset::ODOM_SPEED_Y);

  // マウスセンサー
  feedback.mouse_odom[0] = readFloat(buf, offset::MOUSE_ODOM_X);
  feedback.mouse_odom[1] = readFloat(buf, offset::MOUSE_ODOM_Y);
  feedback.mouse_vel[0] = readFloat(buf, offset::MOUSE_VEL_X);
  feedback.mouse_vel[1] = readFloat(buf, offset::MOUSE_VEL_Y);

  // ステア現在角度（上位バイト先行、±10π rad、0xFFFF は NaN）とステアモーター温度
  for (int i = 0; i < 4; ++i) {
    feedback.steering_angle[i] = decodeSteeringAngle(
      readByte(buf, offset::STEERING_ANGLE_0 + 2 * i),
      readByte(buf, offset::STEERING_ANGLE_0 + 2 * i + 1));
    feedback.steering_motor_temperature[i] = readByte(buf, offset::TEMP_STEERING_MOTOR_0 + i);
  }

  // RobotFeedback.msg の VALUES_* の並び
  const std::array<int, 14> values_offsets = {
    offset::MOUSE_ODOM_X,
    offset::MOUSE_ODOM_Y,
    offset::MOUSE_VEL_X,
    offset::MOUSE_VEL_Y,
    offset::OUTPUT_VEL_X,
    offset::OUTPUT_VEL_Y,
    offset::MOTOR_FEEDBACK_0,
    offset::MOTOR_FEEDBACK_0 + FLOAT_SIZE,
    offset::MOTOR_FEEDBACK_0 + 2 * FLOAT_SIZE,
    offset::MOTOR_FEEDBACK_0 + 3 * FLOAT_SIZE,
    offset::LOCAL_ODOM_SPEED_MVF_X,
    offset::LOCAL_ODOM_SPEED_MVF_Y,
    offset::LOCAL_ODOM_SPEED_MVF_W,
    offset::MOUSE_QUALITY,
  };
  feedback.values.reserve(values_offsets.size());
  for (const int values_offset : values_offsets) {
    feedback.values.push_back(readFloat(buf, values_offset));
  }

  return feedback;
}

// Atlas の帰還を制御用の集計へ渡してよいか。姿勢（yaw）が有限であることだけを求める。
// 位置・オドメトリ速度は現行のAtlasでは常にNaNなので条件にしない。Orion は常に渡す。
inline bool isUsableAtlasFeedback(MachineType machine, const RobotFeedback & feedback)
{
  return machine != MachineType::Atlas || std::isfinite(feedback.yaw_angle);
}

// validatePacket が受理したパケットに対して使用する。
inline auto decodePacket(const std::vector<char> & buf, rclcpp::Time stamp) -> RobotFeedback
{
  return decodeCommonPacket(buf, stamp);
}

// Atlas 駆動状態通知（8 バイト、specs/common/drive_status.md）
namespace drive_status
{
constexpr size_t DRIVE_STATUS_PACKET_SIZE = 8;
constexpr uint8_t DRIVE_STATUS_SYNC_0 = 0xAB;
constexpr uint8_t DRIVE_STATUS_SYNC_1 = 0xEC;
constexpr uint8_t DRIVE_STATUS_VERSION = 1;
constexpr uint8_t DRIVE_STATUS_MACHINE_ATLAS = 0xEB;
constexpr uint8_t DRIVE_STATUS_STATE_AI_ALLOWED = 0x80;
constexpr int DRIVE_STATUS_PORT_BASE = 50400;
constexpr int64_t DRIVE_STATUS_TIMEOUT_NS = 100LL * 1000LL * 1000LL;  // 100 ms

namespace field_offset
{
constexpr size_t DS_SYNC_0 = 0;
constexpr size_t DS_SYNC_1 = 1;
constexpr size_t DS_CRC = 2;
constexpr size_t DS_VERSION = 3;
constexpr size_t DS_MACHINE = 4;
constexpr size_t DS_TX_CYCLE_COUNT = 5;
constexpr size_t DS_STATE = 6;
constexpr size_t DS_CHECK_COUNTER = 7;
}  // namespace field_offset

inline auto isValidState(uint8_t state) -> bool
{
  return state <= 7 || state == DRIVE_STATUS_STATE_AI_ALLOWED;
}

struct DriveStatusValidationResult
{
  bool size_valid = false;
  bool sync_valid = false;
  bool crc_valid = false;
  bool version_valid = false;
  bool machine_valid = false;
  bool state_valid = false;

  [[nodiscard]] auto valid() const -> bool
  {
    return size_valid && sync_valid && crc_valid && version_valid && machine_valid && state_valid;
  }
};

template <typename BufferT>
inline auto validatePacket(const BufferT & buffer, size_t received_size)
  -> DriveStatusValidationResult
{
  DriveStatusValidationResult result;
  result.size_valid =
    received_size == DRIVE_STATUS_PACKET_SIZE && buffer.size() >= DRIVE_STATUS_PACKET_SIZE;
  if (!result.size_valid) {
    return result;
  }
  result.sync_valid = readRawByte(buffer, field_offset::DS_SYNC_0) == DRIVE_STATUS_SYNC_0 &&
                      readRawByte(buffer, field_offset::DS_SYNC_1) == DRIVE_STATUS_SYNC_1;
  result.crc_valid = crc8(buffer, field_offset::DS_VERSION, DRIVE_STATUS_PACKET_SIZE) ==
                     readRawByte(buffer, field_offset::DS_CRC);
  result.version_valid = readRawByte(buffer, field_offset::DS_VERSION) == DRIVE_STATUS_VERSION;
  result.machine_valid =
    readRawByte(buffer, field_offset::DS_MACHINE) == DRIVE_STATUS_MACHINE_ATLAS;
  result.state_valid = isValidState(readRawByte(buffer, field_offset::DS_STATE));
  return result;
}

struct DriveStatusPacket
{
  rclcpp::Time received_stamp;
  uint8_t tx_cycle_count = 0;
  uint8_t state = 0;
  uint8_t check_counter = 0;
};

template <typename BufferT>
inline auto decodePacket(const BufferT & buffer, rclcpp::Time stamp) -> DriveStatusPacket
{
  DriveStatusPacket packet;
  packet.received_stamp = stamp;
  packet.tx_cycle_count = readRawByte(buffer, field_offset::DS_TX_CYCLE_COUNT);
  packet.state = readRawByte(buffer, field_offset::DS_STATE);
  packet.check_counter = readRawByte(buffer, field_offset::DS_CHECK_COUNTER);
  return packet;
}

struct DriveStatusEvaluation
{
  bool valid = false;
  bool ai_drive_allowed = false;
  // 照合済みの駆動状態の生値（byte 6、specs common/drive_status.md）。valid が false のときは 0。
  // 0 は有効値「待機」と区別できないので、必ず valid と併せて読むこと。
  uint8_t state = 0;
};

// 共通帰還（128B）と Atlas 駆動状態通知（8B）を周期番号・指令エコーで照合する。
// 到着順は問わず、双方の受信から 100ms 未満かつ周期番号の進みが 1..127 (mod 256) の組のみ採用。
class DriveStatusMatcher
{
public:
  void onFeedback(
    MachineType machine, uint8_t tx_cycle_count, uint8_t check_counter, rclcpp::Time stamp)
  {
    if (machine != MachineType::Atlas) {
      reset();
      return;
    }
    latest_feedback_ = FeedbackKey{stamp, tx_cycle_count, check_counter};
    tryMatch(stamp);
  }

  void onDriveStatus(const DriveStatusPacket & status)
  {
    latest_status_ = status;
    tryMatch(status.received_stamp);
  }

  [[nodiscard]] auto evaluate(rclcpp::Time now) const -> DriveStatusEvaluation
  {
    if (!matched_ || !isFresh(matched_->status_stamp, now)) {
      return {};
    }
    return {true, matched_->state == DRIVE_STATUS_STATE_AI_ALLOWED, matched_->state};
  }

  void reset()
  {
    latest_feedback_.reset();
    latest_status_.reset();
    matched_.reset();
  }

private:
  struct FeedbackKey
  {
    rclcpp::Time stamp;
    uint8_t tx_cycle_count = 0;
    uint8_t check_counter = 0;
  };

  struct MatchedState
  {
    rclcpp::Time status_stamp;
    uint8_t tx_cycle_count = 0;
    uint8_t state = 0;
  };

  static auto isFresh(rclcpp::Time stamp, rclcpp::Time now) -> bool
  {
    const auto age_ns = (now - stamp).nanoseconds();
    return age_ns >= 0 && age_ns < DRIVE_STATUS_TIMEOUT_NS;
  }

  void tryMatch(rclcpp::Time now)
  {
    if (!latest_feedback_ || !latest_status_) {
      return;
    }
    if (
      latest_feedback_->tx_cycle_count != latest_status_->tx_cycle_count ||
      latest_feedback_->check_counter != latest_status_->check_counter) {
      return;
    }
    if (!isFresh(latest_feedback_->stamp, now) || !isFresh(latest_status_->received_stamp, now)) {
      return;
    }
    if (matched_ && isFresh(matched_->status_stamp, now)) {
      const uint8_t diff =
        static_cast<uint8_t>(latest_status_->tx_cycle_count - matched_->tx_cycle_count);
      if (diff == 0 || diff >= 128) {
        return;
      }
    }
    matched_ = MatchedState{
      latest_status_->received_stamp, latest_status_->tx_cycle_count, latest_status_->state};
  }

  std::optional<FeedbackKey> latest_feedback_;
  std::optional<DriveStatusPacket> latest_status_;
  std::optional<MatchedState> matched_;
};
}  // namespace drive_status
}  // namespace protocol

}  // namespace crane::robot_receiver

#endif  // CRANE_ROBOT_RECEIVER__ROBOT_FEEDBACK_PROTOCOL_HPP_
