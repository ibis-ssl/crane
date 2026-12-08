// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <array>
#include <cstring>
#include <limits>
#include <string>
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

  const auto result = protocol::validatePacket(packet, packet.size());

  EXPECT_FALSE(result.sync_valid);
  EXPECT_TRUE(result.crc_valid);
}

namespace
{
template <typename T>
void writeField(std::vector<char> & packet, size_t offset, T value)
{
  std::memcpy(packet.data() + offset, &value, sizeof(value));
}

auto makeLegacyPacket() -> std::vector<char>
{
  std::vector<char> packet(protocol::BUFFER_SIZE);
  // 旧 Simulator の送信配置を固定オフセットで記述する。
  packet[0] = static_cast<char>(0xAB);
  packet[1] = static_cast<char>(0xEA);
  packet[2] = 10;
  packet[3] = 42;
  writeField(packet, 4, -90.0f);
  writeField(packet, 8, 24.0f);
  packet[12] = 1;
  packet[13] = 1;
  packet[14] = static_cast<char>(255);  // 送信周期カウンター
  writeField(packet, 40, 200.0f);
  writeField(packet, 44, -3.5f);
  writeField(packet, 48, 2.25f);
  writeField(packet, 52, 1.5f);
  writeField(packet, 56, -0.5f);
  return packet;
}
}  // namespace

TEST(RobotFeedbackProtocolTest, LegacyRequiresExplicitSelection)
{
  const auto packet = makeLegacyPacket();
  const auto common = protocol::validatePacket(packet, 128);
  EXPECT_TRUE(common.size_valid);
  EXPECT_TRUE(common.sync_valid);
  EXPECT_FALSE(common.crc_valid);
  EXPECT_FALSE(common.valid());

  const auto legacy = protocol::validatePacket(packet, 128, protocol::FeedbackFormat::Legacy);
  EXPECT_TRUE(legacy.valid());
  EXPECT_FALSE(legacy.crc_valid);
}

TEST(RobotFeedbackProtocolTest, LegacyRejectsMalformedPacket)
{
  const auto format = protocol::FeedbackFormat::Legacy;
  auto packet = makeLegacyPacket();
  EXPECT_FALSE(protocol::validatePacket(packet, 127, format).size_valid);
  EXPECT_FALSE(protocol::validatePacket(packet, 129, format).size_valid);
  const std::vector<char> short_buffer(127);
  EXPECT_FALSE(protocol::validatePacket(short_buffer, 128, format).size_valid);

  packet[1] = 0;
  EXPECT_FALSE(protocol::validatePacket(packet, 128, format).sync_valid);
  EXPECT_FALSE(protocol::validatePacket(packet, 128, format).valid());
  packet = makeLegacyPacket();
  packet[2] = 11;
  EXPECT_FALSE(protocol::validatePacket(packet, 128, format).valid());

  packet = makeLegacyPacket();
  writeField(packet, 44, std::numeric_limits<float>::quiet_NaN());
  EXPECT_FALSE(protocol::validatePacket(packet, 128, format).valid());
  packet = makeLegacyPacket();
  writeField(packet, 116, std::numeric_limits<float>::infinity());
  EXPECT_FALSE(protocol::validatePacket(packet, 128, format).valid());
}

TEST(RobotFeedbackProtocolTest, LegacyAndCommonDecodeToTheSameFeedbackFields)
{
  auto legacy = makeLegacyPacket();
  // 旧 Simulator では 0 の診断・センサー値にも識別可能な値を置き、#1597 親の配置を確認。
  legacy[15] = 2;
  writeField(legacy, 16, uint16_t{100});
  writeField(legacy, 18, uint16_t{0x1204});
  writeField(legacy, 20, -2.5f);
  legacy[24] = 12;
  legacy[28] = 1;
  legacy[33] = 28;
  writeField(legacy, 64, -1.25f);
  writeField(legacy, 76, 0.75f);
  writeField(legacy, 116, 80.0f);

  std::vector<char> common(128);
  common[0] = legacy[0];
  common[1] = legacy[1];
  common[3] = 42;
  writeField(common, 5, uint16_t{100});
  writeField(common, 7, uint16_t{0x1204});
  writeField(common, 9, -2.5f);
  writeField(common, 13, -90.0f);
  common[17] = 1;
  common[18] = 1;
  common[19] = 1;
  writeField(common, 24, 24.0f);
  common[28] = 2;
  common[29] = 28;
  writeField(common, 32, 200.0f);
  writeField(common, 36, -1.25f);
  writeField(common, 48, 0.75f);
  writeField(common, 52, 80.0f);
  common[56] = 12;
  writeField(common, 112, -3.5f);
  writeField(common, 116, 2.25f);
  writeField(common, 120, 1.5f);
  writeField(common, 124, -0.5f);
  common[2] = static_cast<char>(protocol::crc8(common, 3, 128));

  ASSERT_TRUE(protocol::validatePacket(common, 128).valid());
  ASSERT_TRUE(protocol::validatePacket(legacy, 128, protocol::FeedbackFormat::Legacy).valid());
  const auto a = protocol::decodePacket(common, rclcpp::Time{});
  const auto b = protocol::decodePacket(legacy, rclcpp::Time{}, protocol::FeedbackFormat::Legacy);

  EXPECT_EQ(b.odom, (std::array{-3.5f, 2.25f}));
  EXPECT_EQ(b.odom_speed, (std::array{1.5f, -0.5f}));
  EXPECT_EQ(b.voltage, (std::array{24.0f, 200.0f}));
  EXPECT_EQ(b.error_id, 100);
  EXPECT_EQ(b.error_info, 0x1204);
  EXPECT_FLOAT_EQ(b.error_value, -2.5f);
  EXPECT_EQ(a.odom, b.odom);
  EXPECT_EQ(a.odom_speed, b.odom_speed);
  EXPECT_EQ(a.voltage, b.voltage);
  EXPECT_EQ(a.error_id, b.error_id);
  EXPECT_EQ(a.error_info, b.error_info);
  EXPECT_FLOAT_EQ(a.error_value, b.error_value);
  EXPECT_EQ(b.counter, 42);
  EXPECT_FLOAT_EQ(b.yaw_angle, -90.0f);
  EXPECT_EQ(a.yaw_angle, b.yaw_angle);
  EXPECT_EQ(b.kick_state, 20);
  EXPECT_FLOAT_EQ(b.motor_current[0], 1.2f);
  EXPECT_EQ(b.temperature[4], 28);
  EXPECT_EQ(b.ball_detection[0], 1);
  EXPECT_EQ(b.ball_detection[1], 1);
  EXPECT_EQ(b.ball_detection[2], 1);
  EXPECT_EQ(b.ball_detection[3], 0);
  EXPECT_EQ(a.mouse_odom, b.mouse_odom);
  EXPECT_EQ(a.mouse_vel, b.mouse_vel);
  ASSERT_EQ(b.values.size(), 14U);
  EXPECT_EQ(a.values, b.values);
}

TEST(RobotFeedbackProtocolTest, LegacyFeedbackRequiresSimulation)
{
  using protocol::FeedbackFormat;
  EXPECT_EQ(protocol::feedbackFormatForMode("common", false), FeedbackFormat::Common);
  EXPECT_EQ(protocol::feedbackFormatForMode("common", true), FeedbackFormat::Common);
  EXPECT_THROW(protocol::feedbackFormatForMode("legacy", false), std::invalid_argument);
  EXPECT_EQ(protocol::feedbackFormatForMode("legacy", true), FeedbackFormat::Legacy);
}

TEST(RobotFeedbackProtocolTest, LegacyKickStateMustFitAfterScaling)
{
  auto common = makeValidPacket();
  auto legacy = makeLegacyPacket();

  common[protocol::offset::KICK_STATE] = 25;
  legacy[protocol::legacy_offset::KICK_STATE] = 25;
  finalizeCrc(common);
  ASSERT_TRUE(protocol::validatePacket(common, common.size()).valid());
  ASSERT_TRUE(
    protocol::validatePacket(legacy, protocol::PACKET_SIZE, protocol::FeedbackFormat::Legacy)
      .valid());

  common[protocol::offset::KICK_STATE] = 26;
  legacy[protocol::legacy_offset::KICK_STATE] = 26;
  finalizeCrc(common);
  const auto common_result = protocol::validatePacket(common, common.size());
  EXPECT_TRUE(common_result.crc_valid);
  EXPECT_TRUE(common_result.valid());
  EXPECT_FALSE(
    protocol::validatePacket(legacy, protocol::PACKET_SIZE, protocol::FeedbackFormat::Legacy)
      .valid());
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

  const auto result =
    crane::robot_receiver::aggregateFeedback(packets, protocol::FeedbackFormat::Legacy);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->odom, packet.odom);
  EXPECT_EQ(result->odom_speed, packet.odom_speed);
  EXPECT_EQ(result->mouse_odom, packet.mouse_odom);
  EXPECT_EQ(result->mouse_vel, packet.mouse_vel);
  EXPECT_EQ(result->voltage, packet.voltage);
  EXPECT_FLOAT_EQ(std::abs(result->yaw_angle), 180.0f);
}

TEST(RobotFeedbackAggregationTest, OnlyLegacyRejectsNonFiniteOutput)
{
  std::array<crane::robot_receiver::RobotFeedback, 1> packets;
  ASSERT_TRUE(crane::robot_receiver::aggregateFeedback(packets, protocol::FeedbackFormat::Legacy));
  auto & packet = packets.front();
  packet.voltage[0] = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(crane::robot_receiver::aggregateFeedback(packets, protocol::FeedbackFormat::Legacy));

  packet.voltage[0] = 0.0f;
  packet.values = {std::numeric_limits<float>::quiet_NaN()};
  packet.odom = {1.0f, 2.0f};
  packet.voltage = {24.0f, 200.0f};
  EXPECT_FALSE(crane::robot_receiver::aggregateFeedback(packets, protocol::FeedbackFormat::Legacy));

  const auto common =
    crane::robot_receiver::aggregateFeedback(packets, protocol::FeedbackFormat::Common);
  ASSERT_TRUE(common);
  EXPECT_TRUE(std::isnan(common->values.front()));
  EXPECT_EQ(common->odom, packet.odom);
  EXPECT_EQ(common->voltage, packet.voltage);
}
