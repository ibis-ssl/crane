// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "crane_robot_receiver/robot_feedback_aggregation.hpp"

namespace protocol = crane::robot_receiver::protocol;

namespace
{
// 全ペイロードの確定後に byte 2 を書く
void finalizeCrc(std::array<uint8_t, protocol::PACKET_SIZE> & packet)
{
  packet[protocol::offset::CRC] =
    protocol::crc8(packet, protocol::offset::COUNTER, protocol::PACKET_SIZE);
}

auto makeValidPacket(uint8_t sync_1 = protocol::SYNC_1_VALUE)
  -> std::array<uint8_t, protocol::PACKET_SIZE>
{
  std::array<uint8_t, protocol::PACKET_SIZE> packet{};
  packet[protocol::offset::SYNC_0] = protocol::SYNC_0_VALUE;
  packet[protocol::offset::SYNC_1] = sync_1;
  packet[protocol::offset::COUNTER] = 42;
  packet[protocol::offset::MOTOR_CURRENT_0] = 12;
  for (int i = 0; i < 4; ++i) {
    // 0 rad の符号化値 0x7FFF（上位バイト先行）
    packet[protocol::offset::STEERING_ANGLE_0 + 2 * i] = 0x7F;
    packet[protocol::offset::STEERING_ANGLE_0 + 2 * i + 1] = 0xFF;
  }
  finalizeCrc(packet);
  return packet;
}
}  // namespace

TEST(RobotFeedbackProtocolTest, ValidPacketPassesValidation)
{
  const auto packet = makeValidPacket();
  const auto result = protocol::validatePacket(packet, packet.size());

  EXPECT_TRUE(result.size_valid);
  EXPECT_TRUE(result.sync_valid);
  EXPECT_EQ(result.machine, protocol::MachineType::Orion);
  EXPECT_TRUE(result.valid());
}

TEST(RobotFeedbackProtocolTest, FourWheelSteeringSyncPassesValidation)
{
  const auto packet = makeValidPacket(protocol::SYNC_1_4WS);
  const auto result = protocol::validatePacket(packet, packet.size());

  EXPECT_TRUE(result.size_valid);
  EXPECT_TRUE(result.sync_valid);
  EXPECT_TRUE(result.crc_valid);
  EXPECT_TRUE(result.valid());
  EXPECT_EQ(result.machine, protocol::MachineType::Atlas);
}

TEST(RobotFeedbackProtocolTest, InvalidSyncIsRejected)
{
  auto packet = makeValidPacket();
  packet[protocol::offset::SYNC_0] = 0x00;

  const auto result = protocol::validatePacket(packet, packet.size());

  EXPECT_TRUE(result.size_valid);
  EXPECT_FALSE(result.sync_valid);
  EXPECT_FALSE(result.valid());
}

TEST(RobotFeedbackProtocolTest, InvalidSizeIsRejected)
{
  const auto packet = makeValidPacket();

  const auto result = protocol::validatePacket(packet, protocol::PACKET_SIZE - 1);

  EXPECT_FALSE(result.size_valid);
  EXPECT_FALSE(result.valid());
}

// 実際の受信経路では BUFFER_SIZE (2048) の使い回しバッファに 128 バイトが届く。
// buffer.size() をパケット長として見ると、この形が常に size_valid=false になる。
TEST(RobotFeedbackProtocolTest, ReceiveBufferLargerThanPacketIsAccepted)
{
  std::vector<char> buffer(protocol::BUFFER_SIZE, 0);
  const auto packet = makeValidPacket();
  for (size_t i = 0; i < packet.size(); ++i) {
    buffer[i] = static_cast<char>(packet[i]);
  }

  const auto result = protocol::validatePacket(buffer, protocol::PACKET_SIZE);

  EXPECT_TRUE(result.size_valid);
  EXPECT_TRUE(result.sync_valid);
  EXPECT_EQ(result.machine, protocol::MachineType::Orion);
  EXPECT_TRUE(result.valid());
}

TEST(RobotFeedbackProtocolTest, Crc8MatchesStandardCheckValue)
{
  const std::string check = "123456789";
  EXPECT_EQ(protocol::crc8(check, 0, check.size()), 0xF4);
}

TEST(RobotFeedbackProtocolTest, CorruptedPayloadIsRejectedByCrc)
{
  auto packet = makeValidPacket();
  packet[protocol::offset::MOTOR_CURRENT_0] ^= 0x01;

  const auto result = protocol::validatePacket(packet, packet.size());

  EXPECT_TRUE(result.size_valid);
  EXPECT_TRUE(result.sync_valid);
  EXPECT_FALSE(result.crc_valid);
  EXPECT_FALSE(result.valid());
}

// 同期バイトは CRC の対象外。同期バイトだけが違うパケットは sync で弾かれ、CRC は有効のまま。
TEST(RobotFeedbackProtocolTest, SyncBytesAreOutsideCrcCoverage)
{
  auto packet = makeValidPacket();
  packet[protocol::offset::SYNC_1] = 0xEB;
  const auto atlas = protocol::validatePacket(packet, packet.size());
  EXPECT_TRUE(atlas.valid());
  EXPECT_EQ(atlas.machine, protocol::MachineType::Atlas);

  packet[protocol::offset::SYNC_1] = 0xEC;

  const auto result = protocol::validatePacket(packet, packet.size());

  EXPECT_FALSE(result.sync_valid);
  EXPECT_EQ(result.machine, protocol::MachineType::Unknown);
  EXPECT_TRUE(result.crc_valid);
}

TEST(RobotFeedbackProtocolTest, DecodesSteeringAnglesAndTemperatures)
{
  auto packet = makeValidPacket(protocol::SYNC_1_4WS);
  // 軸 0: 0x7FFF -> 0.0 rad
  packet[protocol::offset::STEERING_ANGLE_0] = 0x7F;
  packet[protocol::offset::STEERING_ANGLE_0 + 1] = 0xFF;
  // 軸 1: 0xFFFF -> 未校正・未取得 (NaN)
  packet[protocol::offset::STEERING_ANGLE_0 + 2] = 0xFF;
  packet[protocol::offset::STEERING_ANGLE_0 + 3] = 0xFF;
  // 軸 2: 0xFFFE -> +10π rad
  packet[protocol::offset::STEERING_ANGLE_0 + 4] = 0xFF;
  packet[protocol::offset::STEERING_ANGLE_0 + 5] = 0xFE;
  // 軸 3: 0x0000 -> -10π rad
  packet[protocol::offset::STEERING_ANGLE_0 + 6] = 0x00;
  packet[protocol::offset::STEERING_ANGLE_0 + 7] = 0x00;
  // ステアモーター温度
  packet[protocol::offset::TEMP_STEERING_MOTOR_0] = 35;
  packet[protocol::offset::TEMP_STEERING_MOTOR_0 + 1] = 40;
  packet[protocol::offset::TEMP_STEERING_MOTOR_0 + 2] = 45;
  packet[protocol::offset::TEMP_STEERING_MOTOR_0 + 3] = 50;
  finalizeCrc(packet);

  ASSERT_TRUE(protocol::validatePacket(packet, packet.size()).valid());

  std::vector<char> buf(packet.size());
  for (size_t i = 0; i < packet.size(); ++i) {
    buf[i] = static_cast<char>(packet[i]);
  }
  const auto decoded = protocol::decodePacket(buf, rclcpp::Time(0, 0, RCL_ROS_TIME));

  EXPECT_EQ(decoded.machine_type, protocol::MachineType::Atlas);
  EXPECT_FLOAT_EQ(decoded.steering_angle[0], 0.0f);
  EXPECT_TRUE(std::isnan(decoded.steering_angle[1]));
  EXPECT_NEAR(decoded.steering_angle[2], protocol::STEERING_ANGLE_RANGE, 1e-4f);
  EXPECT_NEAR(decoded.steering_angle[3], -protocol::STEERING_ANGLE_RANGE, 1e-4f);
  EXPECT_EQ(decoded.steering_motor_temperature, (std::array<uint8_t, 4>{35, 40, 45, 50}));
}

TEST(RobotFeedbackAggregationTest, FiniteExtremesStayFiniteWhenAveraged)
{
  crane::robot_receiver::RobotFeedback packet;
  const float maximum = std::numeric_limits<float>::max();
  packet.odom = {maximum, -maximum};
  packet.odom_speed = packet.mouse_odom = packet.mouse_vel = packet.voltage = packet.odom;
  std::array packets{packet, packet};
  packets[0].yaw_angle = 179.0f;
  packets[1].yaw_angle = -179.0f;

  const auto result = crane::robot_receiver::aggregateFeedback(packets);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->odom, packet.odom);
  EXPECT_EQ(result->odom_speed, packet.odom_speed);
  EXPECT_EQ(result->mouse_odom, packet.mouse_odom);
  EXPECT_EQ(result->mouse_vel, packet.mouse_vel);
  EXPECT_EQ(result->voltage, packet.voltage);
  EXPECT_FLOAT_EQ(std::abs(result->yaw_angle), 180.0f);
}

TEST(RobotFeedbackAggregationTest, NonFiniteValuesAreFilteredAndPreservedWhenAllInvalid)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  crane::robot_receiver::RobotFeedback p0;
  p0.machine_type = protocol::MachineType::Atlas;
  p0.odom = {1.0f, nan};
  p0.yaw_angle = nan;
  p0.steering_angle = {0.5f, nan, -0.5f, nan};

  crane::robot_receiver::RobotFeedback p1;
  p1.machine_type = protocol::MachineType::Atlas;
  p1.odom = {3.0f, nan};
  p1.yaw_angle = 45.0f;
  p1.steering_angle = {1.5f, nan, nan, 2.0f};
  p1.steering_motor_temperature = {31, 32, 33, 34};

  const std::array packets{p0, p1};
  const auto result = crane::robot_receiver::aggregateFeedback(packets);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->machine_type, protocol::MachineType::Atlas);
  EXPECT_FLOAT_EQ(result->odom[0], 2.0f);
  EXPECT_TRUE(std::isnan(result->odom[1]));
  EXPECT_NEAR(result->yaw_angle, 45.0f, 1e-4f);
  EXPECT_FLOAT_EQ(result->steering_angle[0], 1.0f);
  EXPECT_TRUE(std::isnan(result->steering_angle[1]));
  EXPECT_FLOAT_EQ(result->steering_angle[2], -0.5f);
  EXPECT_FLOAT_EQ(result->steering_angle[3], 2.0f);
  EXPECT_EQ(result->steering_motor_temperature, (std::array<uint8_t, 4>{31, 32, 33, 34}));
}
