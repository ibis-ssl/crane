// Copyright (c) 2023 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <crane_sender/robot_packet.h>
#include <gtest/gtest.h>

#include <cmath>
#include <crane_sender/latency_time.hpp>
#include <random>
#include <utility>

TEST(RobotPacket, EncodeDecode)
{
  std::mt19937 gen;
  std::uniform_real_distribution<float> dist_32(-32, 32);
  std::uniform_real_distribution<float> dist_pi(-M_PI, M_PI);
  std::uniform_real_distribution<float> dist_0_1(0.0, 1.0);
  std::uniform_int_distribution<int> dist_0_1_int(0, 1);
  std::uniform_int_distribution<uint16_t> dist_uint16(0, 65535);

  const float MAX_ERROR_32 = 32.0 * 2.0 / 32767.0;
  const float MAX_ERROR_PI = M_PI * 2.0 / 32767.0;
  const float MAX_ERROR_0_1 = 1.0 / 20.0;

  RobotCommandV2 packet{};
  packet.header = 4;
  packet.check_counter = 179;
  packet.vision_global_pos[0] = dist_32(gen);
  packet.vision_global_pos[1] = dist_32(gen);
  packet.vision_global_theta = dist_pi(gen);
  packet.is_vision_available = static_cast<bool>(dist_0_1_int(gen));
  packet.target_global_theta = dist_pi(gen);
  packet.kick_power = dist_0_1(gen);
  packet.dribble_power = dist_0_1(gen);
  packet.enable_chip = static_cast<bool>(dist_0_1_int(gen));
  packet.stop_emergency = static_cast<bool>(dist_0_1_int(gen));
  packet.acceleration_limit = dist_32(gen);
  packet.linear_velocity_limit = dist_32(gen);
  packet.angular_velocity_limit = dist_32(gen);
  packet.latency_time_ms = dist_uint16(gen);
  packet.elapsed_time_ms_since_last_vision = dist_uint16(gen);

  {
    packet.target_global_pos[0] = dist_32(gen);
    packet.target_global_pos[1] = dist_32(gen);
    packet.terminal_velocity = dist_32(gen);

    packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
    packet.mode_args.polar_velocity.target_global_velocity_r = dist_32(gen);
    packet.mode_args.polar_velocity.target_global_velocity_theta = dist_32(gen);

    RobotCommandSerializedV2 serialized_packet;
    RobotCommandSerializedV2_serialize(&serialized_packet, &packet);

    RobotCommandV2 deserialized_packet = RobotCommandSerializedV2_deserialize(&serialized_packet);
    EXPECT_EQ(packet.header, deserialized_packet.header);
    EXPECT_EQ(packet.check_counter, deserialized_packet.check_counter);
    EXPECT_NEAR(
      packet.vision_global_pos[0], deserialized_packet.vision_global_pos[0], MAX_ERROR_32);
    EXPECT_NEAR(
      packet.vision_global_pos[1], deserialized_packet.vision_global_pos[1], MAX_ERROR_32);
    EXPECT_NEAR(packet.vision_global_theta, deserialized_packet.vision_global_theta, MAX_ERROR_PI);
    EXPECT_EQ(packet.is_vision_available, deserialized_packet.is_vision_available);
    EXPECT_NEAR(packet.target_global_theta, deserialized_packet.target_global_theta, MAX_ERROR_PI);
    EXPECT_NEAR(packet.kick_power, deserialized_packet.kick_power, MAX_ERROR_0_1);
    EXPECT_NEAR(packet.dribble_power, deserialized_packet.dribble_power, MAX_ERROR_0_1);
    EXPECT_EQ(packet.enable_chip, deserialized_packet.enable_chip);
    EXPECT_EQ(packet.stop_emergency, deserialized_packet.stop_emergency);
    EXPECT_NEAR(packet.acceleration_limit, deserialized_packet.acceleration_limit, MAX_ERROR_32);
    EXPECT_NEAR(
      packet.linear_velocity_limit, deserialized_packet.linear_velocity_limit, MAX_ERROR_32);
    EXPECT_NEAR(
      packet.angular_velocity_limit, deserialized_packet.angular_velocity_limit, MAX_ERROR_32);
    EXPECT_EQ(packet.latency_time_ms, deserialized_packet.latency_time_ms);
    EXPECT_EQ(
      packet.elapsed_time_ms_since_last_vision,
      deserialized_packet.elapsed_time_ms_since_last_vision);
    EXPECT_EQ(packet.control_mode, deserialized_packet.control_mode);
    EXPECT_NEAR(
      packet.mode_args.polar_velocity.target_global_velocity_r,
      deserialized_packet.mode_args.polar_velocity.target_global_velocity_r, MAX_ERROR_32);
    EXPECT_NEAR(
      packet.mode_args.polar_velocity.target_global_velocity_theta,
      deserialized_packet.mode_args.polar_velocity.target_global_velocity_theta, MAX_ERROR_32);
    EXPECT_NEAR(
      packet.target_global_pos[0], deserialized_packet.target_global_pos[0], MAX_ERROR_32);
    EXPECT_NEAR(
      packet.target_global_pos[1], deserialized_packet.target_global_pos[1], MAX_ERROR_32);
    EXPECT_NEAR(packet.terminal_velocity, deserialized_packet.terminal_velocity, MAX_ERROR_32);
  }

  {
    packet.target_global_pos[0] = dist_32(gen);
    packet.target_global_pos[1] = dist_32(gen);
    packet.terminal_velocity = dist_32(gen);

    packet.control_mode = POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE;
    packet.mode_args.position_target.terminal_velocity_x = dist_32(gen);
    packet.mode_args.position_target.terminal_velocity_y = dist_32(gen);

    RobotCommandSerializedV2 serialized_packet;
    RobotCommandSerializedV2_serialize(&serialized_packet, &packet);

    RobotCommandV2 deserialized_packet = RobotCommandSerializedV2_deserialize(&serialized_packet);
    EXPECT_EQ(packet.control_mode, deserialized_packet.control_mode);
    EXPECT_NEAR(
      packet.mode_args.position_target.terminal_velocity_x,
      deserialized_packet.mode_args.position_target.terminal_velocity_x, MAX_ERROR_32);
    EXPECT_NEAR(
      packet.mode_args.position_target.terminal_velocity_y,
      deserialized_packet.mode_args.position_target.terminal_velocity_y, MAX_ERROR_32);
    EXPECT_NEAR(
      packet.target_global_pos[0], deserialized_packet.target_global_pos[0], MAX_ERROR_32);
    EXPECT_NEAR(
      packet.target_global_pos[1], deserialized_packet.target_global_pos[1], MAX_ERROR_32);
    EXPECT_NEAR(packet.terminal_velocity, deserialized_packet.terminal_velocity, MAX_ERROR_32);
  }
}

// mode 4 のバイト境界を固定するテスト。
//
// 上の EncodeDecode は serialize -> deserialize の「対称性」しか見ていないため、
// 両者が同じ誤ったオフセットを使っていても通ってしまう。robot_packet.h は
// crane / G474_Orion_main / framework の 3 リポジトリで共有される正本であり、
// 守るべきは絶対オフセットそのものなので、ここで直接固定する。
TEST(RobotPacket, Mode4ByteLayout)
{
  const float MAX_ERROR_32 = 32.0 * 2.0 / 32767.0;

  // オフセット自体を固定する（enum の並び替えや項目追加による無言のズレを検出する）
  EXPECT_EQ(23, static_cast<int>(CONTROL_MODE));
  EXPECT_EQ(24, static_cast<int>(CONTROL_MODE_ARGS));
  EXPECT_EQ(32, static_cast<int>(TARGET_GLOBAL_POS_X_HIGH));
  EXPECT_EQ(34, static_cast<int>(TARGET_GLOBAL_POS_Y_HIGH));
  EXPECT_EQ(36, static_cast<int>(TERMINAL_VELOCITY_HIGH));

  RobotCommandV2 packet{};
  packet.header = 0x00;
  packet.check_counter = 1;
  packet.control_mode = POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE;
  packet.mode_args.position_target.terminal_velocity_x = 1.25;
  packet.mode_args.position_target.terminal_velocity_y = -0.75;
  packet.target_global_pos[0] = 2.5;
  packet.target_global_pos[1] = -1.5;
  packet.terminal_velocity = 0.5;

  RobotCommandSerializedV2 serialized;
  RobotCommandSerializedV2_serialize(&serialized, &packet);

  // byte 23 == 4
  EXPECT_EQ(POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, serialized.data[23]);

  // byte 24..27 = terminal_velocity_x / y（mode 4 の ARGS）
  EXPECT_NEAR(
    1.25, convertTwoByteToFloat(serialized.data[24], serialized.data[25], 32.767), MAX_ERROR_32);
  EXPECT_NEAR(
    -0.75, convertTwoByteToFloat(serialized.data[26], serialized.data[27], 32.767), MAX_ERROR_32);

  // byte 32..37 = TARGET_GLOBAL_POS_X / Y, TERMINAL_VELOCITY（mode に依存しない固定フィールド）
  EXPECT_NEAR(
    2.5, convertTwoByteToFloat(serialized.data[32], serialized.data[33], 32.767), MAX_ERROR_32);
  EXPECT_NEAR(
    -1.5, convertTwoByteToFloat(serialized.data[34], serialized.data[35], 32.767), MAX_ERROR_32);
  EXPECT_NEAR(
    0.5, convertTwoByteToFloat(serialized.data[36], serialized.data[37], 32.767), MAX_ERROR_32);
}

// mode 3 も同じく byte 23 と ARGS の位置を固定する。
TEST(RobotPacket, Mode3ByteLayout)
{
  const float MAX_ERROR_32 = 32.0 * 2.0 / 32767.0;

  RobotCommandV2 packet{};
  packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
  packet.mode_args.polar_velocity.target_global_velocity_r = 1.25;
  packet.mode_args.polar_velocity.target_global_velocity_theta = -0.75;

  RobotCommandSerializedV2 serialized;
  RobotCommandSerializedV2_serialize(&serialized, &packet);

  EXPECT_EQ(POLAR_VELOCITY_TARGET_MODE, serialized.data[23]);
  EXPECT_NEAR(
    1.25, convertTwoByteToFloat(serialized.data[24], serialized.data[25], 32.767), MAX_ERROR_32);
  EXPECT_NEAR(
    -0.75, convertTwoByteToFloat(serialized.data[26], serialized.data[27], 32.767), MAX_ERROR_32);
}

// CONTROL_MODE_ARGS(24..31) は mode によって意味が変わる union である。
//
// このテストは「mode を見ずに復号すると何が起きるか」を実行可能な形で固定する。
// mode 4 のバイト列を mode 3 として読むと、terminal_velocity_x/y が
// そのまま r/theta として解釈される。値としては壊れていないため
// 受信側はチェックサムでもレンジチェックでも誤りに気づけない。
// すなわち CONTROL_MODE を先に見る以外にこの取り違えを防ぐ手段はない。
TEST(RobotPacket, ModeArgsUnionMustNotBeDecodedWithoutControlMode)
{
  const float MAX_ERROR_32 = 32.0 * 2.0 / 32767.0;

  RobotCommandV2 packet{};
  packet.control_mode = POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE;
  packet.mode_args.position_target.terminal_velocity_x = 1.25;
  packet.mode_args.position_target.terminal_velocity_y = -0.75;

  RobotCommandSerializedV2 serialized;
  RobotCommandSerializedV2_serialize(&serialized, &packet);

  // CONTROL_MODE だけを mode 3 に偽装する（= mode を見ない受信側と同じ状況）
  RobotCommandSerializedV2 spoofed = serialized;
  spoofed.data[CONTROL_MODE] = POLAR_VELOCITY_TARGET_MODE;

  const RobotCommandV2 misread = RobotCommandSerializedV2_deserialize(&spoofed);

  EXPECT_EQ(POLAR_VELOCITY_TARGET_MODE, misread.control_mode);
  // 終端速度ベクトルが「極座標の r / theta」として無言で読まれてしまう
  EXPECT_NEAR(1.25, misread.mode_args.polar_velocity.target_global_velocity_r, MAX_ERROR_32);
  EXPECT_NEAR(-0.75, misread.mode_args.polar_velocity.target_global_velocity_theta, MAX_ERROR_32);
}

// latency_ms から送信バイトまで。255 を超える値が 8bit に切り詰められないこと
TEST(RobotPacket, LatencyTimeBytes)
{
  const auto serialize_latency = [](float latency_ms) {
    RobotCommandV2 packet{};
    packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
    packet.latency_time_ms = crane::toLatencyTimeMs(latency_ms);
    RobotCommandSerializedV2 serialized{};
    RobotCommandSerializedV2_serialize(&serialized, &packet);
    return std::make_pair(
      serialized.data[LATENCY_TIME_MS_HIGH], serialized.data[LATENCY_TIME_MS_LOW]);
  };

  EXPECT_EQ(serialize_latency(300.0f), std::make_pair(uint8_t{0x01}, uint8_t{0x2C}));
  EXPECT_EQ(serialize_latency(65535.0f), std::make_pair(uint8_t{0xFF}, uint8_t{0xFF}));
  EXPECT_EQ(serialize_latency(70000.0f), std::make_pair(uint8_t{0xFF}, uint8_t{0xFF}));
  EXPECT_EQ(serialize_latency(-1.0f), std::make_pair(uint8_t{0x00}, uint8_t{0x00}));
  EXPECT_EQ(serialize_latency(NAN), std::make_pair(uint8_t{0x00}, uint8_t{0x00}));
}

// FLAGS のビット位置を specs/common/control_packet.md と一致させて固定する
TEST(RobotPacket, FlagAddressBitPositions)
{
  EXPECT_EQ(0, static_cast<int>(IS_VISION_AVAILABLE));
  EXPECT_EQ(1, static_cast<int>(ENABLE_CHIP));
  EXPECT_EQ(3, static_cast<int>(STOP_EMERGENCY));
  EXPECT_EQ(4, static_cast<int>(STEER_INIT));
  EXPECT_EQ(5, static_cast<int>(PAD_POLAR));
  EXPECT_EQ(6, static_cast<int>(PATH_VALID));
  EXPECT_EQ(7, static_cast<int>(SEQUENCE_VALID));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST(RobotPacket, TxSequenceLayoutAndFlag)
{
  EXPECT_EQ(61, static_cast<int>(TX_SEQUENCE_HIGH));
  EXPECT_EQ(62, static_cast<int>(TX_SEQUENCE_LOW));
  EXPECT_EQ(6, static_cast<int>(PATH_VALID));
  EXPECT_EQ(7, static_cast<int>(SEQUENCE_VALID));

  RobotCommandV2 packet{};
  packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
  packet.sequence_valid = true;
  packet.tx_sequence = 0xABCD;

  RobotCommandSerializedV2 serialized;
  RobotCommandSerializedV2_serialize(&serialized, &packet);

  // 上位バイトが先、FLAGS bit 7 が立つ。PATH_VALID（bit 6）は経路なしなので 0
  EXPECT_EQ(0xAB, serialized.data[TX_SEQUENCE_HIGH]);
  EXPECT_EQ(0xCD, serialized.data[TX_SEQUENCE_LOW]);
  EXPECT_EQ(0, serialized.data[RESERVED_63]);
  EXPECT_EQ(0x80, serialized.data[FLAGS] & 0xC0);

  const RobotCommandV2 decoded = RobotCommandSerializedV2_deserialize(&serialized);
  EXPECT_TRUE(decoded.sequence_valid);
  EXPECT_EQ(0xABCD, decoded.tx_sequence);
}

TEST(RobotPacket, TxSequenceInvalidLeavesBytesZero)
{
  RobotCommandV2 packet{};
  packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
  packet.sequence_valid = false;
  packet.tx_sequence = 1234;  // 無効なら載せない

  RobotCommandSerializedV2 serialized{};
  RobotCommandSerializedV2_serialize(&serialized, &packet);
  EXPECT_EQ(0, serialized.data[TX_SEQUENCE_HIGH]);
  EXPECT_EQ(0, serialized.data[TX_SEQUENCE_LOW]);
  EXPECT_EQ(0, serialized.data[FLAGS] & 0xC0);
  EXPECT_FALSE(RobotCommandSerializedV2_deserialize(&serialized).sequence_valid);
}

TEST(RobotPacket, TxSequenceBoundaryValues)
{
  for (const uint16_t value :
       {uint16_t{0}, uint16_t{1}, uint16_t{255}, uint16_t{256}, uint16_t{65535}}) {
    RobotCommandV2 packet{};
    packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
    packet.sequence_valid = true;
    packet.tx_sequence = value;
    RobotCommandSerializedV2 serialized{};
    RobotCommandSerializedV2_serialize(&serialized, &packet);
    EXPECT_EQ(value, RobotCommandSerializedV2_deserialize(&serialized).tx_sequence);
  }
}

// PAD_POLAR（FLAGS bit 5）は Atlas の手動操作専用。他のフラグを巻き込まずに往復できること
TEST(RobotPacket, PadPolarFlagBit)
{
  RobotCommandV2 packet{};
  packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
  packet.pad_polar = true;
  packet.stop_emergency = true;

  RobotCommandSerializedV2 serialized{};
  RobotCommandSerializedV2_serialize(&serialized, &packet);

  // bit 5（PAD_POLAR）と bit 3（STOP_EMERGENCY）だけが立つ = 0x28
  EXPECT_EQ(0x28, serialized.data[FLAGS]);

  const RobotCommandV2 decoded = RobotCommandSerializedV2_deserialize(&serialized);
  EXPECT_TRUE(decoded.pad_polar);
  EXPECT_TRUE(decoded.stop_emergency);
  EXPECT_FALSE(decoded.is_vision_available);
  EXPECT_FALSE(decoded.enable_chip);
  EXPECT_FALSE(decoded.path_valid);
  EXPECT_FALSE(decoded.sequence_valid);
}

// 既定（false）では FLAGS bit 5 を立てない。通常の AI 指令・Orion への影響がないことを固定する
TEST(RobotPacket, PadPolarDefaultsToZero)
{
  RobotCommandV2 packet{};
  packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
  packet.is_vision_available = true;
  packet.enable_chip = true;
  packet.stop_emergency = true;
  packet.sequence_valid = true;

  RobotCommandSerializedV2 serialized{};
  RobotCommandSerializedV2_serialize(&serialized, &packet);
  EXPECT_EQ(0, serialized.data[FLAGS] & (1 << PAD_POLAR));
  EXPECT_EQ(0, serialized.data[FLAGS] & (1 << STEER_INIT));
  EXPECT_FALSE(RobotCommandSerializedV2_deserialize(&serialized).pad_polar);
}

// Mode 5 A1（specs common/control_modes.md）のバイト配置。byte 32..43 は mode 3・4 とは別の意味
TEST(RobotPacket, Mode5A1ByteLayoutAndRoundTrip)
{
  RobotCommandV2 packet{};
  packet.control_mode = FOUR_WHEEL_STEERING_TARGET_MODE;
  packet.pad_polar = true;
  packet.field_yaw = true;
  // mode 3・4 用の値が A1 の領域へ漏れないことも確かめるため、わざと非ゼロにする
  packet.target_global_pos[0] = 5.0f;
  packet.target_global_pos[1] = -5.0f;
  packet.terminal_velocity = 3.0f;
  auto & a1 = packet.mode_args.four_wheel_steering_a1;
  a1.polar.target_global_velocity_r = 1.5f;
  a1.polar.target_global_velocity_theta = -0.5f;
  a1.agility = 255;
  a1.yaw_priority = 153;
  a1.steering_angle_raw[0] = 32767;
  a1.steering_angle_raw[1] = 0x1234;
  a1.steering_angle_raw[2] = 0xABCD;
  a1.steering_angle_raw[3] = 65535;
  a1.steering_method = 1;
  a1.reversal_speed_limit_mm_s = 500;
  a1.lookahead_ms = 80;

  RobotCommandSerializedV2 serialized{};
  RobotCommandSerializedV2_serialize(&serialized, &packet);
  const auto & d = serialized.data;
  EXPECT_EQ(5, d[CONTROL_MODE]);
  EXPECT_EQ((1u << PAD_POLAR) | (1u << FIELD_YAW), d[FLAGS]);
  // byte 24..27: mode 3 と同じ速度・方向
  EXPECT_EQ(convertFloatToTwoByte(1.5f, 32.767).high, d[24]);
  EXPECT_EQ(convertFloatToTwoByte(1.5f, 32.767).low, d[25]);
  EXPECT_EQ(convertFloatToTwoByte(-0.5f, 32.767).high, d[26]);
  EXPECT_EQ(convertFloatToTwoByte(-0.5f, 32.767).low, d[27]);
  EXPECT_EQ('A', d[28]);
  EXPECT_EQ('1', d[29]);
  EXPECT_EQ(255, d[30]);
  EXPECT_EQ(153, d[31]);
  EXPECT_EQ(0x7F, d[32]);
  EXPECT_EQ(0xFF, d[33]);
  EXPECT_EQ(0x12, d[34]);
  EXPECT_EQ(0x34, d[35]);
  EXPECT_EQ(0xAB, d[36]);
  EXPECT_EQ(0xCD, d[37]);
  EXPECT_EQ(0xFF, d[38]);
  EXPECT_EQ(0xFF, d[39]);
  EXPECT_EQ(1, d[40]);
  EXPECT_EQ(0x01, d[41]);  // 500 = 0x01F4
  EXPECT_EQ(0xF4, d[42]);
  EXPECT_EQ(80, d[43]);
  for (size_t i = 44; i < 64; ++i) {
    EXPECT_EQ(0, d[i]) << "byte " << i;  // 予約・連番領域
  }

  const RobotCommandV2 decoded = RobotCommandSerializedV2_deserialize(&serialized);
  EXPECT_EQ(FOUR_WHEEL_STEERING_TARGET_MODE, decoded.control_mode);
  EXPECT_TRUE(decoded.pad_polar);
  const auto & b = decoded.mode_args.four_wheel_steering_a1;
  EXPECT_NEAR(1.5f, b.polar.target_global_velocity_r, 0.01);
  EXPECT_NEAR(-0.5f, b.polar.target_global_velocity_theta, 0.01);
  EXPECT_EQ(255, b.agility);
  EXPECT_EQ(153, b.yaw_priority);
  EXPECT_EQ(0x1234, b.steering_angle_raw[1]);
  EXPECT_EQ(0xABCD, b.steering_angle_raw[2]);
  EXPECT_EQ(65535, b.steering_angle_raw[3]);
  EXPECT_EQ(1, b.steering_method);
  EXPECT_EQ(500, b.reversal_speed_limit_mm_s);
  EXPECT_EQ(80, b.lookahead_ms);
  // byte 32..37 は位置目標ではないので、位置・終端速度としては読まない
  EXPECT_FLOAT_EQ(0.0f, decoded.target_global_pos[0]);
  EXPECT_FLOAT_EQ(0.0f, decoded.terminal_velocity);
}

// mode 3 の配置は mode 5 の追加で変わらない（byte 28 以降が全部 0 のまま）
TEST(RobotPacket, Mode3LayoutUnchangedByMode5Support)
{
  RobotCommandV2 packet{};
  packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
  packet.mode_args.polar_velocity.target_global_velocity_r = 1.0f;
  RobotCommandSerializedV2 serialized{};
  RobotCommandSerializedV2_serialize(&serialized, &packet);
  EXPECT_EQ(3, serialized.data[CONTROL_MODE]);
  EXPECT_NE('A', serialized.data[28]);
  for (size_t i = 38; i < 64; ++i) {
    EXPECT_EQ(0, serialized.data[i]) << "byte " << i;
  }
}
