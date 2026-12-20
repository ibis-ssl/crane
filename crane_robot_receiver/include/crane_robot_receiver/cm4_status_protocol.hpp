// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_RECEIVER__CM4_STATUS_PROTOCOL_HPP_
#define CRANE_ROBOT_RECEIVER__CM4_STATUS_PROTOCOL_HPP_

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace crane::robot_receiver::cm4_status
{

// CM4 共通状態パケット。正本は ibis-ssl/specs の common/cm4_status_packet.md。
// 整数・浮動小数点とも little endian（IEEE 754 binary32）。
constexpr size_t PACKET_SIZE = 55;
constexpr uint8_t SUPPORTED_VERSION = 1;
constexpr int PORT_BASE = 50200;
constexpr uint8_t MACHINE_ORION = 1;
constexpr uint8_t MACHINE_4WS = 2;
constexpr uint8_t HARDWARE_FLAG_LOCAL_CAMERA = 0x01;
constexpr float CURRENT_LSB_A = 0.1f;

struct Packet
{
  uint8_t version = 0;
  uint8_t machine_type = 0;
  uint8_t hardware_flags = 0;  // 未定義ビットは 0 にして保持する
  float position_x = 0.f;
  float position_y = 0.f;
  float velocity_x = 0.f;
  float velocity_y = 0.f;
  float yaw = 0.f;
  uint8_t ball_detect = 0;
  uint16_t error_id = 0;
  uint16_t error_info = 0;
  float error_value = 0.f;
  float battery_voltage = 0.f;
  float capacitor_voltage = 0.f;
  std::array<uint8_t, 4> drive_motor_temp{};
  std::array<uint8_t, 4> steering_motor_temp{};
  uint8_t fet_temp = 0;
  std::array<uint8_t, 2> coil_temp{};
  std::array<float, 4> drive_motor_current{};  // [A]
};

enum class Validation { Ok, WrongSize, UnsupportedVersion, UnknownMachineType, NonFinite };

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

// received_size は今回の受信で届いたバイト数（受信バッファは使い回しで長い）。
// 検証順は 長さ → version → 機種 → 数値の有限性。
template <typename BufferT>
inline auto validate(const BufferT & buffer, size_t received_size) -> Validation
{
  using detail::read;
  if (received_size != PACKET_SIZE || buffer.size() < PACKET_SIZE) {
    return Validation::WrongSize;
  }
  if (read<uint8_t>(buffer, 0) != SUPPORTED_VERSION) {
    return Validation::UnsupportedVersion;
  }
  const auto machine = read<uint8_t>(buffer, 1);
  if (machine != MACHINE_ORION && machine != MACHINE_4WS) {
    return Validation::UnknownMachineType;
  }
  // 位置・速度・yaw・電圧・エラー測定値。電圧と error_value も有限でなければ監視に使えない
  for (const size_t offset : {3, 7, 11, 15, 19, 28, 32, 36}) {
    if (!std::isfinite(read<float>(buffer, static_cast<size_t>(offset)))) {
      return Validation::NonFinite;
    }
  }
  return Validation::Ok;
}

// validate が Ok のときだけ呼ぶこと
template <typename BufferT>
inline auto decode(const BufferT & buffer) -> Packet
{
  using detail::read;
  Packet p;
  p.version = read<uint8_t>(buffer, 0);
  p.machine_type = read<uint8_t>(buffer, 1);
  p.hardware_flags = read<uint8_t>(buffer, 2) & HARDWARE_FLAG_LOCAL_CAMERA;
  p.position_x = read<float>(buffer, 3);
  p.position_y = read<float>(buffer, 7);
  p.velocity_x = read<float>(buffer, 11);
  p.velocity_y = read<float>(buffer, 15);
  p.yaw = read<float>(buffer, 19);
  p.ball_detect = read<uint8_t>(buffer, 23) != 0 ? 1 : 0;
  p.error_id = read<uint16_t>(buffer, 24);
  p.error_info = read<uint16_t>(buffer, 26);
  p.error_value = read<float>(buffer, 28);
  p.battery_voltage = read<float>(buffer, 32);
  p.capacitor_voltage = read<float>(buffer, 36);
  for (size_t i = 0; i < 4; ++i) {
    p.drive_motor_temp[i] = read<uint8_t>(buffer, 40 + i);
    p.steering_motor_temp[i] = read<uint8_t>(buffer, 44 + i);
    p.drive_motor_current[i] = static_cast<float>(read<uint8_t>(buffer, 51 + i)) * CURRENT_LSB_A;
  }
  p.fet_temp = read<uint8_t>(buffer, 48);
  p.coil_temp[0] = read<uint8_t>(buffer, 49);
  p.coil_temp[1] = read<uint8_t>(buffer, 50);
  return p;
}

}  // namespace crane::robot_receiver::cm4_status

#endif  // CRANE_ROBOT_RECEIVER__CM4_STATUS_PROTOCOL_HPP_
