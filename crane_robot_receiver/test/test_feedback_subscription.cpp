// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_receiver/feedback_subscription.hpp>

namespace sub = crane::robot_receiver::feedback_subscription;

TEST(FeedbackSubscription, LayoutMatchesSpec)
{
  const auto p = sub::encode(5);
  EXPECT_EQ(static_cast<uint8_t>(p[0]), 0xAB);
  EXPECT_EQ(static_cast<uint8_t>(p[1]), 0x5B);
  EXPECT_EQ(static_cast<uint8_t>(p[3]), 1);  // version
  EXPECT_EQ(static_cast<uint8_t>(p[4]), 5);  // ttl_s
  EXPECT_EQ(static_cast<uint8_t>(p[5]), 0);  // flags
}

TEST(FeedbackSubscription, CrcCoversBytes3To5)
{
  const auto p = sub::encode(5);
  // CM4 側 (feedback_subscribers.h) と同じ CRC-8/ATM。byte 3..5 = {1, 5, 0}
  uint8_t crc = 0;
  for (uint8_t v : {1, 5, 0}) {
    crc ^= v;
    for (int i = 0; i < 8; ++i) crc = (crc & 0x80) ? ((crc << 1) ^ 0x07) : (crc << 1);
  }
  EXPECT_EQ(static_cast<uint8_t>(p[2]), crc);
}

TEST(FeedbackSubscription, TtlZeroUnsubscribesAndLargeTtlIsClamped)
{
  EXPECT_EQ(static_cast<uint8_t>(sub::encode(0)[4]), 0);
  EXPECT_EQ(static_cast<uint8_t>(sub::encode(200)[4]), sub::MAX_TTL_S);
}
