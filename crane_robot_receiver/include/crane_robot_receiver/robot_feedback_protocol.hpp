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
#include <rclcpp/time.hpp>
#include <stdexcept>
#include <string_view>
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

// 制御
constexpr int ODOM_X = 112;  // vision_based_position_x
constexpr int ODOM_Y = 116;
constexpr int ODOM_SPEED_X = 120;  // global_odom_speed_x
constexpr int ODOM_SPEED_Y = 124;
}  // namespace offset

// 旧 Simulator の ibisBuildFeedbackPacket と旧 CM4 sim の中継形式。
// Crane #1597 の親コミットと同じ配置。byte 14 は送信周期カウンター。
namespace legacy_offset
{
constexpr int YAW_ANGLE = 4;
constexpr int VOLTAGE_0 = 8;
constexpr int BALL_DETECTION_0 = 12;
constexpr int BALL_DETECTION_1 = 13;
constexpr int KICK_STATE = 15;
constexpr int ERROR_ID = 16;
constexpr int ERROR_INFO = 18;
constexpr int ERROR_VALUE = 20;
constexpr int MOTOR_CURRENT_0 = 24;
constexpr int BALL_DETECTION_EXTRA = 28;
constexpr int TEMPERATURE_0 = 29;
constexpr int DIFF_ANGLE = 36;
constexpr int VOLTAGE_1 = 40;
constexpr int ODOM_X = 44;
constexpr int ODOM_Y = 48;
constexpr int ODOM_SPEED_X = 52;
constexpr int ODOM_SPEED_Y = 56;
constexpr int VALUES_START = 64;
constexpr int VALUES_COUNT = 14;
}  // namespace legacy_offset

enum class FeedbackFormat { Common, Legacy };

// Reserve a relay port range distinct from the common receiver's default.
constexpr int LEGACY_PORT_BASE = 50800;

inline auto feedbackFormatForMode(std::string_view format, bool sim_mode) -> FeedbackFormat
{
  if (format == "common") {
    return FeedbackFormat::Common;
  }
  if (format == "legacy" && sim_mode) {
    return FeedbackFormat::Legacy;
  }
  throw std::invalid_argument("feedback_format must be common, or legacy with sim_mode=true");
}

// 定数値
constexpr float MOTOR_CURRENT_SCALE = 10.0f;
constexpr int KICK_STATE_SCALE = 10;
constexpr int FLOAT_SIZE = 4;
constexpr uint8_t SYNC_0_VALUE = 0xAB;
constexpr uint8_t SYNC_1_VALUE = 0xEA;
constexpr uint8_t LEGACY_CHECKSUM_PLACEHOLDER = 10;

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
  bool size_valid = false;
  bool sync_valid = false;
  bool crc_valid = false;
  bool legacy_valid = false;
  bool kick_state_valid = false;

  [[nodiscard]] auto valid() const -> bool
  {
    return size_valid && sync_valid && kick_state_valid && (crc_valid || legacy_valid);
  }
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

template <typename BufferT>
inline auto validateLegacyPayload(const BufferT & buffer) -> bool
{
  if (readRawByte(buffer, offset::CRC) != LEGACY_CHECKSUM_PLACEHOLDER) {
    return false;
  }

  // シミュレーションの座標や速度の範囲は制限せず、非有限値だけを拒否する。
  namespace legacy = legacy_offset;
  constexpr std::array scalar_offsets{
    legacy::YAW_ANGLE,  legacy::VOLTAGE_0,    legacy::ERROR_VALUE,
    legacy::DIFF_ANGLE, legacy::VOLTAGE_1,    legacy::ODOM_X,
    legacy::ODOM_Y,     legacy::ODOM_SPEED_X, legacy::ODOM_SPEED_Y,
  };
  for (const int field : scalar_offsets) {
    if (!std::isfinite(readFloat(buffer, field))) {
      return false;
    }
  }
  for (int i = 0; i < legacy::VALUES_COUNT; ++i) {
    if (!std::isfinite(readFloat(buffer, legacy::VALUES_START + i * FLOAT_SIZE))) {
      return false;
    }
  }
  return true;
}

// received_size は今回の受信で実際に届いたバイト数。
// buffer は使い回しの受信バッファで BUFFER_SIZE (2048) 長のまま渡されるため、
// buffer.size() をパケット長と見なしてはならない。
template <typename BufferT>
inline auto validatePacket(
  const BufferT & buffer, size_t received_size, FeedbackFormat format = FeedbackFormat::Common)
  -> PacketValidationResult
{
  PacketValidationResult result;
  result.size_valid = received_size == PACKET_SIZE && buffer.size() >= PACKET_SIZE;
  if (!result.size_valid) {
    return result;
  }

  result.sync_valid = readRawByte(buffer, offset::SYNC_0) == SYNC_0_VALUE &&
                      readRawByte(buffer, offset::SYNC_1) == SYNC_1_VALUE;
  const int kick_state_offset =
    format == FeedbackFormat::Legacy ? legacy_offset::KICK_STATE : offset::KICK_STATE;
  result.kick_state_valid = readRawByte(buffer, kick_state_offset) <=
                            std::numeric_limits<uint8_t>::max() / KICK_STATE_SCALE;
  if (format == FeedbackFormat::Legacy) {
    result.legacy_valid = result.sync_valid && validateLegacyPayload(buffer);
    return result;
  }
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

  uint8_t counter = 0;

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

  std::vector<float> values;
};

namespace protocol
{
inline auto decodeCommonPacket(const std::vector<char> & buf, rclcpp::Time stamp) -> RobotFeedback
{
  RobotFeedback feedback;
  feedback.received_stamp = stamp;

  // 基本情報
  feedback.counter = readByte(buf, offset::COUNTER);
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

inline auto decodeLegacyPacket(const std::vector<char> & buf, rclcpp::Time stamp) -> RobotFeedback
{
  namespace legacy = legacy_offset;
  RobotFeedback feedback;
  feedback.received_stamp = stamp;
  feedback.counter = readByte(buf, offset::COUNTER);
  feedback.yaw_angle = readFloat(buf, legacy::YAW_ANGLE);
  feedback.voltage = {readFloat(buf, legacy::VOLTAGE_0), readFloat(buf, legacy::VOLTAGE_1)};
  feedback.ball_detection[0] = readByte(buf, legacy::BALL_DETECTION_0);
  feedback.ball_detection[1] = readByte(buf, legacy::BALL_DETECTION_1);
  feedback.ball_detection[2] = readByte(buf, legacy::BALL_DETECTION_EXTRA);
  feedback.kick_state = readByte(buf, legacy::KICK_STATE) * KICK_STATE_SCALE;
  feedback.error_id = readUint16(buf, legacy::ERROR_ID);
  feedback.error_info = readUint16(buf, legacy::ERROR_INFO);
  feedback.error_value = readFloat(buf, legacy::ERROR_VALUE);
  for (int i = 0; i < 4; ++i) {
    feedback.motor_current[i] = readByte(buf, legacy::MOTOR_CURRENT_0 + i) / MOTOR_CURRENT_SCALE;
  }
  for (int i = 0; i < 7; ++i) {
    feedback.temperature[i] = readByte(buf, legacy::TEMPERATURE_0 + i);
  }
  feedback.diff_angle = readFloat(buf, legacy::DIFF_ANGLE);
  feedback.odom = {readFloat(buf, legacy::ODOM_X), readFloat(buf, legacy::ODOM_Y)};
  feedback.odom_speed = {
    readFloat(buf, legacy::ODOM_SPEED_X), readFloat(buf, legacy::ODOM_SPEED_Y)};

  // 旧 tx_value_array と現行 RobotFeedback.msg の VALUES_* は同じ順序。
  feedback.values.reserve(legacy::VALUES_COUNT);
  for (int i = 0; i < legacy::VALUES_COUNT; ++i) {
    feedback.values.push_back(readFloat(buf, legacy::VALUES_START + i * FLOAT_SIZE));
  }
  feedback.mouse_odom = {feedback.values[0], feedback.values[1]};
  feedback.mouse_vel = {feedback.values[2], feedback.values[3]};
  return feedback;
}

// validatePacket が受理したパケットに対して使用する。
inline auto decodePacket(
  const std::vector<char> & buf, rclcpp::Time stamp, FeedbackFormat format = FeedbackFormat::Common)
  -> RobotFeedback
{
  if (format == FeedbackFormat::Legacy) {
    return decodeLegacyPacket(buf, stamp);
  }
  return decodeCommonPacket(buf, stamp);
}
}  // namespace protocol

}  // namespace crane::robot_receiver

#endif  // CRANE_ROBOT_RECEIVER__ROBOT_FEEDBACK_PROTOCOL_HPP_
