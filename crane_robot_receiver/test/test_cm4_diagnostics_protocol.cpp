// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_receiver/cm4_diagnostics_protocol.hpp>
#include <cstring>
#include <vector>

namespace diag = crane::robot_receiver::cm4_diagnostics;

namespace
{
void putU16(std::vector<char> & b, size_t o, uint16_t v)
{
  b[o] = static_cast<char>(v & 0xFF);
  b[o + 1] = static_cast<char>(v >> 8);
}
void putU32(std::vector<char> & b, size_t o, uint32_t v)
{
  for (size_t i = 0; i < 4; ++i) b[o + i] = static_cast<char>((v >> (8 * i)) & 0xFF);
}
void putF(std::vector<char> & b, size_t o, float v)
{
  uint32_t bits;
  std::memcpy(&bits, &v, 4);
  putU32(b, o, bits);
}

// 受信バッファは使い回しで 2048B 長。先頭 100B が今回のパケット
std::vector<char> makePacket()
{
  std::vector<char> b(2048, 0);
  b[0] = 1;
  b[1] = 6;
  b[2] = 0x42;
  b[3] = 4;
  putU32(b, 4, 0x01020304);
  b[8] = static_cast<char>(0xDE);
  b[9] = static_cast<char>(0xAD);
  b[10] = static_cast<char>(0xBE);
  b[11] = static_cast<char>(0xEF);
  b[12] = 12;
  b[13] = 13;
  b[14] = 14;
  b[15] = 0x2B;
  putU16(b, 16, 0xABCD);
  putU16(b, 18, 65535);
  putU16(b, 20, 21);
  putU16(b, 22, 22);
  putU16(b, 24, 100);
  putU16(b, 26, 3);
  putU16(b, 28, 4);
  putU16(b, 30, 5);
  putU16(b, 32, 6);
  putU16(b, 34, 7);
  for (int i = 0; i < 16; ++i) putF(b, 36 + 4 * i, 1.5f + static_cast<float>(i));
  return b;
}
}  // namespace

TEST(Cm4Diagnostics, DecodesEveryField)
{
  const auto buf = makePacket();
  ASSERT_EQ(diag::validate(buf, 100), diag::Validation::Ok);
  const auto p = diag::decode(buf);
  EXPECT_EQ(p.version, 1);
  EXPECT_EQ(p.reason, 6);
  EXPECT_EQ(p.flags, 0x42);
  EXPECT_EQ(p.control_mode, 4);
  EXPECT_EQ(p.uptime_ms, 0x01020304u);
  EXPECT_EQ(p.build_id[0], 0xDE);
  EXPECT_EQ(p.build_id[3], 0xEF);
  EXPECT_EQ(p.command_check_counter, 12);
  EXPECT_EQ(p.tx_check_counter, 13);
  EXPECT_EQ(p.feedback_check_counter, 14);
  EXPECT_EQ(p.path_header, 0x2B);
  // 診断パケットの整数は little endian（指令の連番とは逆）
  EXPECT_EQ(p.command_sequence, 0xABCD);
  EXPECT_EQ(p.command_age_ms, 65535);
  EXPECT_EQ(p.command_interval_max_ms, 21);
  EXPECT_EQ(p.feedback_age_ms, 22);
  EXPECT_EQ(p.command_count, 100);
  EXPECT_EQ(p.command_lost_count, 3);
  EXPECT_EQ(p.command_discard_count, 4);
  EXPECT_EQ(p.feedback_discard_count, 5);
  EXPECT_EQ(p.config_accept_count, 6);
  EXPECT_EQ(p.config_reject_count, 7);
  EXPECT_FLOAT_EQ(p.output_velocity_r, 1.5f);
  EXPECT_FLOAT_EQ(p.position_x, 3.5f);
  EXPECT_FLOAT_EQ(p.target_speed, 7.5f);
  EXPECT_FLOAT_EQ(p.path_remaining, 8.5f);
  EXPECT_FLOAT_EQ(p.position_gain, 9.5f);
  EXPECT_FLOAT_EQ(p.deceleration, 12.5f);
  EXPECT_FLOAT_EQ(p.path_deceleration, 15.5f);
  EXPECT_FLOAT_EQ(p.lookahead_distance, 16.5f);
}

TEST(Cm4Diagnostics, RejectsWrongLength)
{
  const auto buf = makePacket();
  for (const size_t size : {size_t{0}, size_t{99}, size_t{101}, size_t{128}}) {
    EXPECT_EQ(diag::validate(buf, size), diag::Validation::WrongSize) << size;
  }
  // 受信長は合っていても、バッファ自体が短ければ読まない
  const std::vector<char> shortBuf(99, 1);
  EXPECT_EQ(diag::validate(shortBuf, 100), diag::Validation::WrongSize);
}

TEST(Cm4Diagnostics, RejectsUnsupportedVersion)
{
  for (const int version : {0, 2, 255}) {
    auto buf = makePacket();
    buf[0] = static_cast<char>(version);
    EXPECT_EQ(diag::validate(buf, 100), diag::Validation::UnsupportedVersion);
  }
}

TEST(Cm4Diagnostics, CounterDeltaHandlesWraparound)
{
  EXPECT_EQ(diag::counterDelta(5, 3), 2);
  EXPECT_EQ(diag::counterDelta(2, 65534), 4);
  EXPECT_EQ(diag::counterDelta(7, 7), 0);
}
