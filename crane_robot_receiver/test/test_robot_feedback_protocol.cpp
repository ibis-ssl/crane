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

namespace
{
namespace ds = protocol::drive_status;

auto makeDriveStatusPacket(uint8_t tx_cycle_count, uint8_t state, uint8_t check_counter)
  -> std::array<uint8_t, ds::DRIVE_STATUS_PACKET_SIZE>
{
  std::array<uint8_t, ds::DRIVE_STATUS_PACKET_SIZE> pkt{};
  pkt[ds::field_offset::DS_SYNC_0] = ds::DRIVE_STATUS_SYNC_0;
  pkt[ds::field_offset::DS_SYNC_1] = ds::DRIVE_STATUS_SYNC_1;
  pkt[ds::field_offset::DS_VERSION] = ds::DRIVE_STATUS_VERSION;
  pkt[ds::field_offset::DS_MACHINE] = ds::DRIVE_STATUS_MACHINE_ATLAS;
  pkt[ds::field_offset::DS_TX_CYCLE_COUNT] = tx_cycle_count;
  pkt[ds::field_offset::DS_STATE] = state;
  pkt[ds::field_offset::DS_CHECK_COUNTER] = check_counter;
  pkt[ds::field_offset::DS_CRC] =
    protocol::crc8(pkt, ds::field_offset::DS_VERSION, ds::DRIVE_STATUS_PACKET_SIZE);
  return pkt;
}

auto msTime(int64_t ms) -> rclcpp::Time { return rclcpp::Time(ms * 1000LL * 1000LL, RCL_ROS_TIME); }
}  // namespace

TEST(AtlasDriveStatusTest, ValidatesPacketAndStateSet)
{
  for (const uint8_t valid_state :
       std::array<uint8_t, 9>{0, 1, 2, 3, 4, 5, 6, 7, ds::DRIVE_STATUS_STATE_AI_ALLOWED}) {
    const auto pkt = makeDriveStatusPacket(10, valid_state, 42);
    const auto res = ds::validatePacket(pkt, pkt.size());
    EXPECT_TRUE(res.valid()) << "state=" << static_cast<int>(valid_state);
  }

  // 無効な状態値（8, 0x81 など）は拒否される
  for (const uint8_t invalid_state : std::array<uint8_t, 3>{8, 0x7F, 0x81}) {
    const auto pkt = makeDriveStatusPacket(10, invalid_state, 42);
    const auto res = ds::validatePacket(pkt, pkt.size());
    EXPECT_FALSE(res.state_valid);
    EXPECT_FALSE(res.valid());
  }

  // サイズ・CRC・版番号・機種の異常は拒否される
  auto bad_crc = makeDriveStatusPacket(10, 0, 42);
  bad_crc[ds::field_offset::DS_STATE] = 1;
  EXPECT_FALSE(ds::validatePacket(bad_crc, bad_crc.size()).crc_valid);
  EXPECT_FALSE(ds::validatePacket(bad_crc, bad_crc.size() - 1).size_valid);
}

TEST(AtlasDriveStatusTest, MatchesRegardlessOfArrivalOrderAndEnforcesFreshnessAndOrdering)
{
  ds::DriveStatusMatcher matcher;

  // 1. 共通帰還 → 駆動状態通知の順で到着（状態 1 = 手動準備完了 → 許可は false）
  matcher.onFeedback(protocol::MachineType::Atlas, 10, 42, msTime(1000));
  auto pkt1 = makeDriveStatusPacket(10, 1, 42);
  matcher.onDriveStatus(ds::decodePacket(pkt1, msTime(1002)));
  auto eval = matcher.evaluate(msTime(1050));
  EXPECT_TRUE(eval.valid);
  EXPECT_FALSE(eval.ai_drive_allowed);
  EXPECT_EQ(1, eval.state);  // 手動準備完了の生値が取れる

  // 2. 重複周期番号(10)や逆順(9)では期限が延長されない
  matcher.onFeedback(protocol::MachineType::Atlas, 10, 42, msTime(1080));
  matcher.onDriveStatus(ds::decodePacket(pkt1, msTime(1080)));
  eval = matcher.evaluate(msTime(1102));
  EXPECT_FALSE(eval.valid);  // 1002 + 100ms で期限切れ
  EXPECT_EQ(0, eval.state);  // 無効なときは 0（valid と併せて読む）

  // 3. 期限切れ後は新しい通知 → 共通帰還の逆順到着でも再照合できる（0x80 = AI 駆動許可）
  auto pkt2 = makeDriveStatusPacket(255, ds::DRIVE_STATUS_STATE_AI_ALLOWED, 50);
  matcher.onDriveStatus(ds::decodePacket(pkt2, msTime(1200)));
  matcher.onFeedback(protocol::MachineType::Atlas, 255, 50, msTime(1205));
  eval = matcher.evaluate(msTime(1250));
  EXPECT_TRUE(eval.valid);
  EXPECT_TRUE(eval.ai_drive_allowed);
  EXPECT_EQ(ds::DRIVE_STATUS_STATE_AI_ALLOWED, eval.state);

  // 4. 255 -> 0 の wrap-around（diff = 1）は進みとして受理される
  matcher.onFeedback(protocol::MachineType::Atlas, 0, 51, msTime(1260));
  auto pkt3 = makeDriveStatusPacket(0, 0, 51);
  matcher.onDriveStatus(ds::decodePacket(pkt3, msTime(1261)));
  eval = matcher.evaluate(msTime(1320));
  EXPECT_TRUE(eval.valid);
  EXPECT_FALSE(eval.ai_drive_allowed);
  EXPECT_EQ(0, eval.state);  // 有効な「待機」。valid=true と併せて初めて待機と読める

  // 5. Orion 帰還を受信すると未対応機種として不明に戻る
  matcher.onFeedback(protocol::MachineType::Orion, 1, 52, msTime(1330));
  eval = matcher.evaluate(msTime(1335));
  EXPECT_FALSE(eval.valid);
  EXPECT_FALSE(eval.ai_drive_allowed);
  EXPECT_EQ(0, eval.state);
}

// 現行の Atlas は位置・オドメトリ速度が常に NaN（specs/common/feedback_packet.md）。
// それを理由に帰還を捨てると、機体種別と駆動状態が /robot_feedback に出ない
TEST(RobotFeedbackAggregationTest, AtlasWithNanOdomButFiniteYawIsUsable)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  crane::robot_receiver::RobotFeedback p;
  p.machine_type = protocol::MachineType::Atlas;
  p.yaw_angle = 90.0f;
  p.odom = {nan, nan};
  p.odom_speed = {nan, nan};
  EXPECT_TRUE(protocol::isUsableAtlasFeedback(protocol::MachineType::Atlas, p));

  // 集約しても位置は NaN のまま
  const std::vector<crane::robot_receiver::RobotFeedback> packets{p, p};
  const auto result = crane::robot_receiver::aggregateFeedback(packets);
  ASSERT_TRUE(result.has_value());
  EXPECT_TRUE(std::isnan(result->odom[0]));
  EXPECT_FLOAT_EQ(90.0f, result->yaw_angle);
}

TEST(RobotFeedbackAggregationTest, AtlasWithNanYawIsNotUsableButOrionAlwaysIs)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  crane::robot_receiver::RobotFeedback p;
  p.yaw_angle = nan;
  EXPECT_FALSE(protocol::isUsableAtlasFeedback(protocol::MachineType::Atlas, p));
  EXPECT_TRUE(protocol::isUsableAtlasFeedback(protocol::MachineType::Orion, p));
}
