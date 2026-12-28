// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_robot_receiver/cm4_status_protocol.hpp>
#include <cstring>
#include <limits>
#include <vector>

namespace status = crane::robot_receiver::cm4_status;

namespace
{
void putU16(std::vector<char> & b, size_t o, uint16_t v)
{
  b[o] = static_cast<char>(v & 0xFF);
  b[o + 1] = static_cast<char>(v >> 8);
}
void putF(std::vector<char> & b, size_t o, float v)
{
  uint32_t bits;
  std::memcpy(&bits, &v, 4);
  for (size_t i = 0; i < 4; ++i) b[o + i] = static_cast<char>((bits >> (8 * i)) & 0xFF);
}

// 受信バッファは使い回しで 2048B 長。先頭 55B が今回のパケット
std::vector<char> makePacket()
{
  std::vector<char> b(2048, 0);
  b[0] = 1;
  b[1] = 2;
  b[2] = static_cast<char>(0xFF);  // 未定義ビットが立っていても無視される
  putF(b, 3, 1.5f);
  putF(b, 7, -2.5f);
  putF(b, 11, 0.25f);
  putF(b, 15, -0.75f);
  putF(b, 19, 3.0f);
  b[23] = 1;
  putU16(b, 24, 100);
  putU16(b, 26, 0x0102);
  putF(b, 28, 4.5f);
  putF(b, 32, 24.0f);
  putF(b, 36, 60.0f);
  for (int i = 0; i < 4; ++i) {
    b[40 + i] = static_cast<char>(30 + i);
    b[44 + i] = static_cast<char>(40 + i);
    b[51 + i] = static_cast<char>(10 * (i + 1));
  }
  b[48] = 50;
  b[49] = 51;
  b[50] = 52;
  return b;
}
}  // namespace

TEST(Cm4StatusProtocol, ValidAndDecode)
{
  const auto b = makePacket();
  ASSERT_EQ(status::validate(b, 55), status::Validation::Ok);
  const auto p = status::decode(b);
  EXPECT_EQ(p.version, 1);
  EXPECT_EQ(p.machine_type, status::MACHINE_4WS);
  EXPECT_EQ(p.hardware_flags, 1);
  EXPECT_FLOAT_EQ(p.position_x, 1.5f);
  EXPECT_FLOAT_EQ(p.position_y, -2.5f);
  EXPECT_FLOAT_EQ(p.velocity_x, 0.25f);
  EXPECT_FLOAT_EQ(p.velocity_y, -0.75f);
  EXPECT_FLOAT_EQ(p.yaw, 3.0f);
  EXPECT_EQ(p.ball_detect, 1);
  EXPECT_EQ(p.error_id, 100);
  EXPECT_EQ(p.error_info, 0x0102);
  EXPECT_FLOAT_EQ(p.error_value, 4.5f);
  EXPECT_FLOAT_EQ(p.battery_voltage, 24.0f);
  EXPECT_FLOAT_EQ(p.capacitor_voltage, 60.0f);
  EXPECT_EQ(p.drive_motor_temp[3], 33);
  EXPECT_EQ(p.steering_motor_temp[0], 40);
  EXPECT_EQ(p.fet_temp, 50);
  EXPECT_EQ(p.coil_temp[0], 51);
  EXPECT_EQ(p.coil_temp[1], 52);
  EXPECT_FLOAT_EQ(p.drive_motor_current[0], 1.0f);
  EXPECT_FLOAT_EQ(p.drive_motor_current[3], 4.0f);
}

TEST(Cm4StatusProtocol, HardwareFlagCameraBit)
{
  auto b = makePacket();
  b[2] = 0;
  EXPECT_EQ(status::decode(b).hardware_flags, 0);
  b[2] = static_cast<char>(0xFE);
  EXPECT_EQ(status::decode(b).hardware_flags, 0);
}

TEST(Cm4StatusProtocol, WrongSize)
{
  const auto b = makePacket();
  EXPECT_EQ(status::validate(b, 54), status::Validation::WrongSize);
  EXPECT_EQ(status::validate(b, 56), status::Validation::WrongSize);
  EXPECT_EQ(status::validate(b, 0), status::Validation::WrongSize);
  // 受信長 55 でもバッファ自体が足りなければ読まない
  const std::vector<char> shortbuf(54, 0);
  EXPECT_EQ(status::validate(shortbuf, 55), status::Validation::WrongSize);
}

TEST(Cm4StatusProtocol, UnsupportedVersion)
{
  auto b = makePacket();
  b[0] = 2;
  EXPECT_EQ(status::validate(b, 55), status::Validation::UnsupportedVersion);
  b[0] = 0;
  EXPECT_EQ(status::validate(b, 55), status::Validation::UnsupportedVersion);
}

TEST(Cm4StatusProtocol, UnknownMachineType)
{
  auto b = makePacket();
  for (const int m : {0, 3, 255}) {
    b[1] = static_cast<char>(m);
    EXPECT_EQ(status::validate(b, 55), status::Validation::UnknownMachineType) << m;
  }
  b[1] = 1;
  EXPECT_EQ(status::validate(b, 55), status::Validation::Ok);
}

TEST(Cm4StatusProtocol, NonFiniteFloats)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  for (const size_t offset : {3, 7, 11, 15, 19, 28, 32, 36}) {
    auto b = makePacket();
    putF(b, offset, nan);
    EXPECT_EQ(status::validate(b, 55), status::Validation::NonFinite) << offset;
    putF(b, offset, -inf);
    EXPECT_EQ(status::validate(b, 55), status::Validation::NonFinite) << offset;
  }
}
