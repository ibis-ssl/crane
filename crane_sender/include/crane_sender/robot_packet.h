// Copyright (c) 2023 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SENDER__ROBOT_PACKET_H_
#define CRANE_SENDER__ROBOT_PACKET_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include <iostream>
#include <ostream>

// NOLINTBEGIN(readability/casting)

typedef struct
{
  uint8_t high;
  uint8_t low;
} TwoByte;

inline TwoByte convertFloatToTwoByte(float val, float range)
{
  if (val > range) {
    val = range;
    std::cout << "Warning: value is out of range(overflow)" << std::endl;
  } else if (val < -range) {
    val = -range;
    std::cout << "Warning: value is out of range(underflow)" << std::endl;
  }
  TwoByte result;
  uint16_t uint16 = (uint16_t)(32767.f * (float)(val / range) + 32767.f);
  result.high = (uint16 & 0xFF00) >> 8;
  result.low = uint16 & 0x00FF;
  return result;
}

inline float convertTwoByteToFloat(uint8_t byte_high, uint8_t byte_low, float range)
{
  uint16_t two_byte = (byte_high << 8) | byte_low;
  return (float)(two_byte - 32767.f) / 32767.f * range;
}

inline TwoByte convertUInt16ToTwoByte(uint16_t val)
{
  TwoByte result;
  result.high = (val & 0xFF00) >> 8;
  result.low = val & 0x00FF;
  return result;
}

inline uint16_t convertTwoByteToUInt16(uint8_t byte_high, uint8_t byte_low)
{
  return (byte_high << 8) | byte_low;
}

inline void forward(uint8_t * arg1, uint8_t * arg2, float val, float range)
{
  TwoByte two_byte = convertFloatToTwoByte(val, range);
  *arg1 = two_byte.high;
  *arg2 = two_byte.low;
}

#define MODE_ARGS_SIZE (8)

typedef struct
{
  float target_global_velocity_r;
  float target_global_velocity_theta;
} PolarVelocityModeArgs;

inline void PolarVelocityModeArgs_init(PolarVelocityModeArgs * args, const uint8_t * data)
{
  args->target_global_velocity_r = convertTwoByteToFloat(data[0], data[1], 32.767);
  args->target_global_velocity_theta = convertTwoByteToFloat(data[2], data[3], 32.767);
}

inline void PolarVelocityModeArgs_serialize(const PolarVelocityModeArgs * args, uint8_t * data)
{
  forward(&data[0], &data[1], args->target_global_velocity_r, 32.767);
  forward(&data[2], &data[3], args->target_global_velocity_theta, 32.767);
}

// Atlas 極座標 A1（specs common/control_modes.md「Atlas極座標 A1」）。
// byte 24..27 は mode 3 と同じ速度・方向。byte 28..31 は形式 'A' '1'・機動性・方位優先度、
// byte 32..43 は操舵の基準角・方式・反転許可速度・先読みで、MODE_ARGS_SIZE（8 バイト）を超える。
// 超える部分は RobotCommandSerializedV2_serialize が mode 5 のときだけ書く。
typedef struct
{
  PolarVelocityModeArgs polar;     // 必ず先頭（mode 3 と同じ byte 24..27）
  uint8_t agility;                 // 機動性 0..255 = 0..1
  uint8_t yaw_priority;            // 方位優先度 0..255 = 0..1
  uint16_t steering_angle_raw[4];  // G0..G3 の絶対操舵角。32767 + mrad（時計回り正）。65535 は無効
  uint8_t steering_method;         // 0: Main が候補選択、1: SBC が基準角を計算、2・3: 個別角指定
  uint16_t reversal_speed_limit_mm_s;  // 駆動反転許可速度の上限 0..500 mm/s
  uint8_t lookahead_ms;                // 並進方向の先読み 0..80 ms
} FourWheelSteeringA1Args;

typedef struct
{
  float terminal_velocity_x;
  float terminal_velocity_y;
} PositionTargetModeArgs;

inline void PositionTargetModeArgs_init(PositionTargetModeArgs * args, const uint8_t * data)
{
  args->terminal_velocity_x = convertTwoByteToFloat(data[0], data[1], 32.767);
  args->terminal_velocity_y = convertTwoByteToFloat(data[2], data[3], 32.767);
}

inline void PositionTargetModeArgs_serialize(const PositionTargetModeArgs * args, uint8_t * data)
{
  forward(&data[0], &data[1], args->terminal_velocity_x, 32.767);
  forward(&data[2], &data[3], args->terminal_velocity_y, 32.767);
}

// FOUR_WHEEL_STEERING_TARGET_MODE は Atlas（4WS）専用で、PAD_POLAR=1 の極座標 A1 だけを扱う
// （specs common/control_modes.md）。各輪の通信試験形式（PAD_POLAR=0）は対象外。
// gen_layout.py は enum の中のコメントを取り除かないので、コメントは enum の外に置く。
typedef enum {
  POLAR_VELOCITY_TARGET_MODE = 3,
  POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE = 4,
  FOUR_WHEEL_STEERING_TARGET_MODE = 5,
} ControlMode;

typedef struct
{
  uint8_t header;
  uint8_t check_counter;

  float vision_global_pos[2];
  float vision_global_theta;
  bool is_vision_available;
  float target_global_theta;
  float kick_power;
  float dribble_power;
  bool enable_chip;
  bool stop_emergency;
  // Atlas（4WS）のネットワーク手動操作（FLAGS bit 5、specs common/control_packet.md
  // 「Atlasの極座標手動操作」）。Mode 3 / 5 のときだけ true にする。
  // Orion と通常の AI 走行では false。
  // true の指令では is_vision_available / field_yaw / stop_emergency 以外のフラグ、
  // キック、ドリブルを使わない。
  bool pad_polar;
  bool field_yaw = false;  // Atlas の PAD_POLAR 専用。方向と目標方位がフィールド基準。
  float acceleration_limit;
  float linear_velocity_limit;
  float angular_velocity_limit;
  uint16_t latency_time_ms;
  uint16_t elapsed_time_ms_since_last_vision;
  ControlMode control_mode;

  union {
    PolarVelocityModeArgs polar_velocity;
    PositionTargetModeArgs position_target;
    FourWheelSteeringA1Args four_wheel_steering_a1;
  } mode_args;

  float target_global_pos[2];
  float terminal_velocity;

  // 機体ごとの送信連番（specs common/motion_control_packets.md「送信連番」）。
  // sequence_valid が false のとき byte 61..62 は 0 のまま、FLAGS の SEQUENCE_VALID も 0。
  bool sequence_valid;
  uint16_t tx_sequence;
  bool path_valid;
  uint8_t path_vertex_count;
  uint8_t path_generation;
  float path_end_speed;
  float path_vertex_x[4];
  float path_vertex_y[4];
  float path_vertex_tolerance[4];
} RobotCommandV2;

typedef struct
{
  uint8_t data[64];
} RobotCommandSerializedV2;

// byte 38..60 は mode 4 では経路領域（未使用時は 0）、byte 61..62 は送信連番（経路と独立）。
// gen_layout.py は enum の中のコメントを取り除かないので、コメントは enum の外に置く。
enum Address {
  HEADER,
  CHECK_COUNTER,
  VISION_GLOBAL_X_HIGH,
  VISION_GLOBAL_X_LOW,
  VISION_GLOBAL_Y_HIGH,
  VISION_GLOBAL_Y_LOW,
  VISION_GLOBAL_THETA_HIGH,
  VISION_GLOBAL_THETA_LOW,
  TARGET_GLOBAL_THETA_HIGH,
  TARGET_GLOBAL_THETA_LOW,
  KICK_POWER,
  DRIBBLE_POWER,
  ACCELERATION_LIMIT_HIGH,
  ACCELERATION_LIMIT_LOW,
  LINEAR_VELOCITY_LIMIT_HIGH,
  LINEAR_VELOCITY_LIMIT_LOW,
  ANGULAR_VELOCITY_LIMIT_HIGH,
  ANGULAR_VELOCITY_LIMIT_LOW,
  LATENCY_TIME_MS_HIGH,
  LATENCY_TIME_MS_LOW,
  ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH,
  ELAPSED_TIME_MS_SINCE_LAST_VISION_LOW,
  FLAGS,
  CONTROL_MODE,
  CONTROL_MODE_ARGS,
  TARGET_GLOBAL_POS_X_HIGH = CONTROL_MODE_ARGS + MODE_ARGS_SIZE,
  TARGET_GLOBAL_POS_X_LOW,
  TARGET_GLOBAL_POS_Y_HIGH,
  TARGET_GLOBAL_POS_Y_LOW,
  TERMINAL_VELOCITY_HIGH,
  TERMINAL_VELOCITY_LOW,
  PATH_HEADER = 38,
  PATH_END_SPEED_HIGH = 39,
  PATH_END_SPEED_LOW = 40,
  PATH_VERTEX_0_X_HIGH = 41,
  TX_SEQUENCE_HIGH = 61,
  TX_SEQUENCE_LOW = 62,
  RESERVED_63 = 63,
};

// Mode 5 A1 の byte 位置（指令本体、specs common/control_modes.md）。
// gen_layout.py が読む enum には入れない。
constexpr size_t A1_FORMAT_0 = 28;  // 'A'
constexpr size_t A1_FORMAT_1 = 29;  // '1'
constexpr size_t A1_AGILITY = 30;
constexpr size_t A1_YAW_PRIORITY = 31;
constexpr size_t A1_STEERING_ANGLE_0 = 32;  // 各 2 バイト・上位先行、G0..G3 で 32..39
constexpr size_t A1_STEERING_METHOD = 40;
constexpr size_t A1_REVERSAL_SPEED_HIGH = 41;
constexpr size_t A1_REVERSAL_SPEED_LOW = 42;
constexpr size_t A1_LOOKAHEAD_MS = 43;
constexpr size_t A1_REWIND_REQUEST = 44;  // 上位からは 0

enum FlagAddress {
  IS_VISION_AVAILABLE = 0,
  ENABLE_CHIP = 1,
  FIELD_YAW = 2,
  STOP_EMERGENCY = 3,
  STEER_INIT = 4,
  PAD_POLAR = 5,
  PATH_VALID = 6,
  SEQUENCE_VALID = 7,
};

inline void RobotCommandSerializedV2_serialize(
  RobotCommandSerializedV2 * serialized, const RobotCommandV2 * command)
{
  serialized->data[HEADER] = command->header;
  serialized->data[CHECK_COUNTER] = command->check_counter;
  forward(
    &serialized->data[VISION_GLOBAL_X_HIGH], &serialized->data[VISION_GLOBAL_X_LOW],
    command->vision_global_pos[0], 32.767);
  forward(
    &serialized->data[VISION_GLOBAL_Y_HIGH], &serialized->data[VISION_GLOBAL_Y_LOW],
    command->vision_global_pos[1], 32.767);
  forward(
    &serialized->data[VISION_GLOBAL_THETA_HIGH], &serialized->data[VISION_GLOBAL_THETA_LOW],
    command->vision_global_theta, M_PI);
  forward(
    &serialized->data[TARGET_GLOBAL_THETA_HIGH], &serialized->data[TARGET_GLOBAL_THETA_LOW],
    command->target_global_theta, M_PI);
  serialized->data[KICK_POWER] = command->kick_power * 20;
  serialized->data[DRIBBLE_POWER] = command->dribble_power * 20;
  forward(
    &serialized->data[ACCELERATION_LIMIT_HIGH], &serialized->data[ACCELERATION_LIMIT_LOW],
    command->acceleration_limit, 32.767);
  forward(
    &serialized->data[LINEAR_VELOCITY_LIMIT_HIGH], &serialized->data[LINEAR_VELOCITY_LIMIT_LOW],
    command->linear_velocity_limit, 32.767);
  forward(
    &serialized->data[ANGULAR_VELOCITY_LIMIT_HIGH], &serialized->data[ANGULAR_VELOCITY_LIMIT_LOW],
    command->angular_velocity_limit, 32.767);
  TwoByte latency_time = convertUInt16ToTwoByte(command->latency_time_ms);
  serialized->data[LATENCY_TIME_MS_HIGH] = latency_time.high;
  serialized->data[LATENCY_TIME_MS_LOW] = latency_time.low;
  TwoByte elapsed_time = convertUInt16ToTwoByte(command->elapsed_time_ms_since_last_vision);
  serialized->data[ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH] = elapsed_time.high;
  serialized->data[ELAPSED_TIME_MS_SINCE_LAST_VISION_LOW] = elapsed_time.low;
  uint8_t flags = 0x00;
  flags |= (command->is_vision_available << IS_VISION_AVAILABLE);
  flags |= (command->enable_chip << ENABLE_CHIP);
  flags |= (command->stop_emergency << STOP_EMERGENCY);
  flags |= (command->pad_polar << PAD_POLAR);
  flags |= ((command->pad_polar && command->field_yaw) << FIELD_YAW);
  flags |= (command->path_valid << PATH_VALID);
  flags |= (command->sequence_valid << SEQUENCE_VALID);
  serialized->data[FLAGS] = flags;
  serialized->data[CONTROL_MODE] = (uint8_t)command->control_mode;
  switch (command->control_mode) {
    case POLAR_VELOCITY_TARGET_MODE:
      PolarVelocityModeArgs_serialize(
        &command->mode_args.polar_velocity, &serialized->data[CONTROL_MODE_ARGS]);
      break;
    case POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE:
      PositionTargetModeArgs_serialize(
        &command->mode_args.position_target, &serialized->data[CONTROL_MODE_ARGS]);
      break;
    case FOUR_WHEEL_STEERING_TARGET_MODE:
      PolarVelocityModeArgs_serialize(
        &command->mode_args.four_wheel_steering_a1.polar, &serialized->data[CONTROL_MODE_ARGS]);
      break;
  }
  forward(
    &serialized->data[TARGET_GLOBAL_POS_X_HIGH], &serialized->data[TARGET_GLOBAL_POS_X_LOW],
    command->target_global_pos[0], 32.767);
  forward(
    &serialized->data[TARGET_GLOBAL_POS_Y_HIGH], &serialized->data[TARGET_GLOBAL_POS_Y_LOW],
    command->target_global_pos[1], 32.767);
  forward(
    &serialized->data[TERMINAL_VELOCITY_HIGH], &serialized->data[TERMINAL_VELOCITY_LOW],
    command->terminal_velocity, 32.767);
  if (
    command->path_valid && command->control_mode == POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE &&
    command->path_vertex_count >= 2 && command->path_vertex_count <= 4) {
    serialized->data[PATH_HEADER] =
      (command->path_vertex_count & 0x07) | ((command->path_generation & 0x1F) << 3);
    forward(
      &serialized->data[PATH_END_SPEED_HIGH], &serialized->data[PATH_END_SPEED_LOW],
      command->path_end_speed, 32.767);
    for (uint8_t i = 0; i < 4; ++i) {
      const size_t base = PATH_VERTEX_0_X_HIGH + static_cast<size_t>(i) * 5;
      if (i < command->path_vertex_count) {
        forward(
          &serialized->data[base], &serialized->data[base + 1], command->path_vertex_x[i], 32.767);
        forward(
          &serialized->data[base + 2], &serialized->data[base + 3], command->path_vertex_y[i],
          32.767);
        const float tol_mm = command->path_vertex_tolerance[i] * 200.0f;  // 5mm/LSB -> *200
        const int tol_q = static_cast<int>(tol_mm + 0.5f);
        serialized->data[base + 4] =
          static_cast<uint8_t>(tol_q < 0 ? 0 : (tol_q > 255 ? 255 : tol_q));
      } else {
        for (size_t k = 0; k < 5; ++k) {
          serialized->data[base + k] = 0;
        }
      }
    }
  } else {
    for (size_t i = PATH_HEADER; i < TX_SEQUENCE_HIGH; ++i) {
      serialized->data[i] = 0;
    }
  }
  if (command->control_mode == FOUR_WHEEL_STEERING_TARGET_MODE) {
    // mode 5 A1 は byte 28..60 を mode 3・4 とは別の意味で使う。上のゼロ埋めと
    // target_global_pos の書き込みを上書きし、予約は 0 にする。
    const FourWheelSteeringA1Args & a1 = command->mode_args.four_wheel_steering_a1;
    for (size_t i = A1_FORMAT_0; i < TX_SEQUENCE_HIGH; ++i) {
      serialized->data[i] = 0;
    }
    serialized->data[A1_FORMAT_0] = 'A';
    serialized->data[A1_FORMAT_1] = '1';
    serialized->data[A1_AGILITY] = a1.agility;
    serialized->data[A1_YAW_PRIORITY] = a1.yaw_priority;
    for (size_t i = 0; i < 4; ++i) {
      serialized->data[A1_STEERING_ANGLE_0 + 2 * i] = (a1.steering_angle_raw[i] >> 8) & 0xFF;
      serialized->data[A1_STEERING_ANGLE_0 + 2 * i + 1] = a1.steering_angle_raw[i] & 0xFF;
    }
    serialized->data[A1_STEERING_METHOD] = a1.steering_method;
    serialized->data[A1_REVERSAL_SPEED_HIGH] = (a1.reversal_speed_limit_mm_s >> 8) & 0xFF;
    serialized->data[A1_REVERSAL_SPEED_LOW] = a1.reversal_speed_limit_mm_s & 0xFF;
    serialized->data[A1_LOOKAHEAD_MS] = a1.lookahead_ms;
  }
  // 連番は uint16 の生値（上位バイトが先）。無効時は 0。byte 63 は予約で 0。
  const uint16_t tx_sequence = command->sequence_valid ? command->tx_sequence : 0;
  serialized->data[TX_SEQUENCE_HIGH] = (tx_sequence >> 8) & 0xFF;
  serialized->data[TX_SEQUENCE_LOW] = tx_sequence & 0xFF;
  serialized->data[RESERVED_63] = 0;
}

inline RobotCommandV2 RobotCommandSerializedV2_deserialize(
  const RobotCommandSerializedV2 * serialized)
{
  RobotCommandV2 command;
  command.header = serialized->data[HEADER];
  command.check_counter = serialized->data[CHECK_COUNTER];
  command.vision_global_pos[0] = convertTwoByteToFloat(
    serialized->data[VISION_GLOBAL_X_HIGH], serialized->data[VISION_GLOBAL_X_LOW], 32.767);
  command.vision_global_pos[1] = convertTwoByteToFloat(
    serialized->data[VISION_GLOBAL_Y_HIGH], serialized->data[VISION_GLOBAL_Y_LOW], 32.767);
  command.vision_global_theta = convertTwoByteToFloat(
    serialized->data[VISION_GLOBAL_THETA_HIGH], serialized->data[VISION_GLOBAL_THETA_LOW], M_PI);
  command.target_global_theta = convertTwoByteToFloat(
    serialized->data[TARGET_GLOBAL_THETA_HIGH], serialized->data[TARGET_GLOBAL_THETA_LOW], M_PI);
  command.kick_power = serialized->data[KICK_POWER] / 20.;
  command.dribble_power = serialized->data[DRIBBLE_POWER] / 20.;
  command.acceleration_limit = convertTwoByteToFloat(
    serialized->data[ACCELERATION_LIMIT_HIGH], serialized->data[ACCELERATION_LIMIT_LOW], 32.767);
  command.linear_velocity_limit = convertTwoByteToFloat(
    serialized->data[LINEAR_VELOCITY_LIMIT_HIGH], serialized->data[LINEAR_VELOCITY_LIMIT_LOW],
    32.767);
  command.angular_velocity_limit = convertTwoByteToFloat(
    serialized->data[ANGULAR_VELOCITY_LIMIT_HIGH], serialized->data[ANGULAR_VELOCITY_LIMIT_LOW],
    32.767);
  command.latency_time_ms = convertTwoByteToUInt16(
    serialized->data[LATENCY_TIME_MS_HIGH], serialized->data[LATENCY_TIME_MS_LOW]);
  command.elapsed_time_ms_since_last_vision = convertTwoByteToUInt16(
    serialized->data[ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH],
    serialized->data[ELAPSED_TIME_MS_SINCE_LAST_VISION_LOW]);
  uint8_t flags = serialized->data[FLAGS];
  command.is_vision_available = (flags >> IS_VISION_AVAILABLE) & 0x01;
  command.enable_chip = (flags >> ENABLE_CHIP) & 0x01;
  command.stop_emergency = (flags >> STOP_EMERGENCY) & 0x01;
  command.field_yaw = (flags >> FIELD_YAW) & 0x01;
  command.pad_polar = (flags >> PAD_POLAR) & 0x01;
  command.path_valid = (flags >> PATH_VALID) & 0x01;
  command.sequence_valid = (flags >> SEQUENCE_VALID) & 0x01;
  command.control_mode = (ControlMode)serialized->data[CONTROL_MODE];
  switch (command.control_mode) {
    case POLAR_VELOCITY_TARGET_MODE:
      PolarVelocityModeArgs_init(
        &command.mode_args.polar_velocity, &serialized->data[CONTROL_MODE_ARGS]);
      break;
    case POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE:
      PositionTargetModeArgs_init(
        &command.mode_args.position_target, &serialized->data[CONTROL_MODE_ARGS]);
      break;
    case FOUR_WHEEL_STEERING_TARGET_MODE: {
      FourWheelSteeringA1Args & a1 = command.mode_args.four_wheel_steering_a1;
      PolarVelocityModeArgs_init(&a1.polar, &serialized->data[CONTROL_MODE_ARGS]);
      a1.agility = serialized->data[A1_AGILITY];
      a1.yaw_priority = serialized->data[A1_YAW_PRIORITY];
      for (size_t i = 0; i < 4; ++i) {
        a1.steering_angle_raw[i] = static_cast<uint16_t>(
          (serialized->data[A1_STEERING_ANGLE_0 + 2 * i] << 8) |
          serialized->data[A1_STEERING_ANGLE_0 + 2 * i + 1]);
      }
      a1.steering_method = serialized->data[A1_STEERING_METHOD];
      a1.reversal_speed_limit_mm_s = static_cast<uint16_t>(
        (serialized->data[A1_REVERSAL_SPEED_HIGH] << 8) | serialized->data[A1_REVERSAL_SPEED_LOW]);
      a1.lookahead_ms = serialized->data[A1_LOOKAHEAD_MS];
      break;
    }
  }
  command.target_global_pos[0] = convertTwoByteToFloat(
    serialized->data[TARGET_GLOBAL_POS_X_HIGH], serialized->data[TARGET_GLOBAL_POS_X_LOW], 32.767);
  command.target_global_pos[1] = convertTwoByteToFloat(
    serialized->data[TARGET_GLOBAL_POS_Y_HIGH], serialized->data[TARGET_GLOBAL_POS_Y_LOW], 32.767);
  command.terminal_velocity = convertTwoByteToFloat(
    serialized->data[TERMINAL_VELOCITY_HIGH], serialized->data[TERMINAL_VELOCITY_LOW], 32.767);
  if (command.control_mode == FOUR_WHEEL_STEERING_TARGET_MODE) {
    // byte 32..37 は A1 の基準角と方式で、位置目標・終端速度ではない
    command.target_global_pos[0] = 0.0f;
    command.target_global_pos[1] = 0.0f;
    command.terminal_velocity = 0.0f;
  }
  if (command.path_valid) {
    command.path_vertex_count = serialized->data[PATH_HEADER] & 0x07;
    command.path_generation = (serialized->data[PATH_HEADER] >> 3) & 0x1F;
    command.path_end_speed = convertTwoByteToFloat(
      serialized->data[PATH_END_SPEED_HIGH], serialized->data[PATH_END_SPEED_LOW], 32.767);
    for (uint8_t i = 0; i < 4; ++i) {
      const size_t base = PATH_VERTEX_0_X_HIGH + static_cast<size_t>(i) * 5;
      command.path_vertex_x[i] =
        convertTwoByteToFloat(serialized->data[base], serialized->data[base + 1], 32.767);
      command.path_vertex_y[i] =
        convertTwoByteToFloat(serialized->data[base + 2], serialized->data[base + 3], 32.767);
      command.path_vertex_tolerance[i] = static_cast<float>(serialized->data[base + 4]) * 0.005f;
    }
  } else {
    command.path_vertex_count = 0;
    command.path_generation = 0;
    command.path_end_speed = 0.0f;
    for (uint8_t i = 0; i < 4; ++i) {
      command.path_vertex_x[i] = 0.0f;
      command.path_vertex_y[i] = 0.0f;
      command.path_vertex_tolerance[i] = 0.0f;
    }
  }
  command.tx_sequence = command.sequence_valid
                          ? convertTwoByteToUInt16(
                              serialized->data[TX_SEQUENCE_HIGH], serialized->data[TX_SEQUENCE_LOW])
                          : 0;
  return command;
}

// NOLINTEND

#endif  // CRANE_SENDER__ROBOT_PACKET_H_
