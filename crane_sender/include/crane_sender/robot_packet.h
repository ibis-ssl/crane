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

typedef enum {
  POLAR_VELOCITY_TARGET_MODE = 3,
  POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE = 4,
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
  float acceleration_limit;
  float linear_velocity_limit;
  float angular_velocity_limit;
  uint16_t latency_time_ms;
  uint16_t elapsed_time_ms_since_last_vision;
  ControlMode control_mode;

  union {
    PolarVelocityModeArgs polar_velocity;
    PositionTargetModeArgs position_target;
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

enum FlagAddress {
  IS_VISION_AVAILABLE = 0,
  ENABLE_CHIP = 1,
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
  }
  command.target_global_pos[0] = convertTwoByteToFloat(
    serialized->data[TARGET_GLOBAL_POS_X_HIGH], serialized->data[TARGET_GLOBAL_POS_X_LOW], 32.767);
  command.target_global_pos[1] = convertTwoByteToFloat(
    serialized->data[TARGET_GLOBAL_POS_Y_HIGH], serialized->data[TARGET_GLOBAL_POS_Y_LOW], 32.767);
  command.terminal_velocity = convertTwoByteToFloat(
    serialized->data[TERMINAL_VELOCITY_HIGH], serialized->data[TERMINAL_VELOCITY_LOW], 32.767);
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
