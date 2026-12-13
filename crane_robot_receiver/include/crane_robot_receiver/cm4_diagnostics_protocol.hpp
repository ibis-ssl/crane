// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_RECEIVER__CM4_DIAGNOSTICS_PROTOCOL_HPP_
#define CRANE_ROBOT_RECEIVER__CM4_DIAGNOSTICS_PROTOCOL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace crane::robot_receiver::cm4_diagnostics
{

// CM4 診断パケット。正本は ibis-ssl/specs の common/motion_control_packets.md。
// 整数・浮動小数点とも little endian（IEEE 754 binary32）。
constexpr size_t PACKET_SIZE = 100;
constexpr uint8_t SUPPORTED_VERSION = 1;
constexpr int PORT_BASE = 50300;

struct Packet
{
  uint8_t version = 0;
  uint8_t reason = 0;
  uint8_t flags = 0;
  uint8_t control_mode = 0;
  uint32_t uptime_ms = 0;
  std::array<uint8_t, 4> build_id{};
  uint8_t command_check_counter = 0;
  uint8_t tx_check_counter = 0;
  uint8_t feedback_check_counter = 0;
  uint8_t path_header = 0;
  uint16_t command_sequence = 0;
  uint16_t command_age_ms = 0;
  uint16_t command_interval_max_ms = 0;
  uint16_t feedback_age_ms = 0;
  uint16_t command_count = 0;
  uint16_t command_lost_count = 0;
  uint16_t command_discard_count = 0;
  uint16_t feedback_discard_count = 0;
  uint16_t config_accept_count = 0;
  uint16_t config_reject_count = 0;
  // byte 36..99 の float32 が 16 個。順序は仕様の配置表のとおり
  float output_velocity_r = 0.f;
  float output_velocity_theta = 0.f;
  float position_x = 0.f;
  float position_y = 0.f;
  float target_x = 0.f;
  float target_y = 0.f;
  float target_speed = 0.f;
  float path_remaining = 0.f;
  float position_gain = 0.f;
  float integral_gain = 0.f;
  float derivative_gain = 0.f;
  float deceleration = 0.f;
  float position_tolerance = 0.f;
  float lateral_acceleration = 0.f;
  float path_deceleration = 0.f;
  float lookahead_distance = 0.f;
};

enum class Validation { Ok, WrongSize, UnsupportedVersion };

// received_size は今回の受信で届いたバイト数（受信バッファは使い回しで長い）。
// 長さが 100 でなければ version を見ない。
template <typename BufferT>
inline auto validate(const BufferT & buffer, size_t received_size) -> Validation
{
  if (received_size != PACKET_SIZE || buffer.size() < PACKET_SIZE) {
    return Validation::WrongSize;
  }
  if (static_cast<uint8_t>(buffer[0]) != SUPPORTED_VERSION) {
    return Validation::UnsupportedVersion;
  }
  return Validation::Ok;
}

namespace detail
{
template <typename T, typename BufferT>
inline auto read(const BufferT & buffer, size_t offset) -> T
{
  // バイトを little endian として組み立てる（ホストのエンディアンに依存しない）
  if constexpr (std::is_same_v<T, float>) {
    uint32_t bits = 0;
    for (size_t i = 0; i < 4; ++i) {
      bits |= static_cast<uint32_t>(static_cast<uint8_t>(buffer[offset + i])) << (8 * i);
    }
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
  } else {
    T value = 0;
    for (size_t i = 0; i < sizeof(T); ++i) {
      value |= static_cast<T>(static_cast<T>(static_cast<uint8_t>(buffer[offset + i])) << (8 * i));
    }
    return value;
  }
}
}  // namespace detail

// validate が Ok のときだけ呼ぶこと
template <typename BufferT>
inline auto decode(const BufferT & buffer) -> Packet
{
  using detail::read;
  Packet p;
  p.version = read<uint8_t>(buffer, 0);
  p.reason = read<uint8_t>(buffer, 1);
  p.flags = read<uint8_t>(buffer, 2);
  p.control_mode = read<uint8_t>(buffer, 3);
  p.uptime_ms = read<uint32_t>(buffer, 4);
  for (size_t i = 0; i < 4; ++i) {
    p.build_id[i] = read<uint8_t>(buffer, 8 + i);
  }
  p.command_check_counter = read<uint8_t>(buffer, 12);
  p.tx_check_counter = read<uint8_t>(buffer, 13);
  p.feedback_check_counter = read<uint8_t>(buffer, 14);
  p.path_header = read<uint8_t>(buffer, 15);
  p.command_sequence = read<uint16_t>(buffer, 16);
  p.command_age_ms = read<uint16_t>(buffer, 18);
  p.command_interval_max_ms = read<uint16_t>(buffer, 20);
  p.feedback_age_ms = read<uint16_t>(buffer, 22);
  p.command_count = read<uint16_t>(buffer, 24);
  p.command_lost_count = read<uint16_t>(buffer, 26);
  p.command_discard_count = read<uint16_t>(buffer, 28);
  p.feedback_discard_count = read<uint16_t>(buffer, 30);
  p.config_accept_count = read<uint16_t>(buffer, 32);
  p.config_reject_count = read<uint16_t>(buffer, 34);
  p.output_velocity_r = read<float>(buffer, 36);
  p.output_velocity_theta = read<float>(buffer, 40);
  p.position_x = read<float>(buffer, 44);
  p.position_y = read<float>(buffer, 48);
  p.target_x = read<float>(buffer, 52);
  p.target_y = read<float>(buffer, 56);
  p.target_speed = read<float>(buffer, 60);
  p.path_remaining = read<float>(buffer, 64);
  p.position_gain = read<float>(buffer, 68);
  p.integral_gain = read<float>(buffer, 72);
  p.derivative_gain = read<float>(buffer, 76);
  p.deceleration = read<float>(buffer, 80);
  p.position_tolerance = read<float>(buffer, 84);
  p.lateral_acceleration = read<float>(buffer, 88);
  p.path_deceleration = read<float>(buffer, 92);
  p.lookahead_distance = read<float>(buffer, 96);
  return p;
}

// 16 ビット累計値の差分（巻き戻りを含む）。受信側の欠落計算に使う
inline auto counterDelta(uint16_t current, uint16_t previous) -> uint16_t
{
  return static_cast<uint16_t>(current - previous);
}

}  // namespace crane::robot_receiver::cm4_diagnostics

#endif  // CRANE_ROBOT_RECEIVER__CM4_DIAGNOSTICS_PROTOCOL_HPP_
