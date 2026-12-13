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

auto makeValidPacket() -> std::array<uint8_t, protocol::PACKET_SIZE>
{
  std::array<uint8_t, protocol::PACKET_SIZE> packet{};
  packet[protocol::offset::SYNC_0] = protocol::SYNC_0_VALUE;
  packet[protocol::offset::SYNC_1] = protocol::SYNC_1_VALUE;
  packet[protocol::offset::COUNTER] = 42;
  packet[protocol::offset::MOTOR_CURRENT_0] = 12;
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
  EXPECT_TRUE(result.crc_valid);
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
