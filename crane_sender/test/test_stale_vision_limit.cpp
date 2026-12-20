// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_sender/stale_vision_limit.hpp>
#include <limits>

namespace crane::stale_vision_limit
{
namespace
{
const Config ENABLED{.start_ms = 100.0, .full_ms = 300.0, .min_speed = 0.4};
}

TEST(StaleVisionLimit, DisabledByDefault)
{
  const Config off{};
  EXPECT_DOUBLE_EQ(1.0, scale(0.0, 3.0, off));
  EXPECT_DOUBLE_EQ(1.0, scale(10000.0, 3.0, off));
  EXPECT_DOUBLE_EQ(3.0, limit(10000.0, 3.0, off));
}

TEST(StaleVisionLimit, NoReductionUpToStart)
{
  EXPECT_DOUBLE_EQ(3.0, limit(0.0, 3.0, ENABLED));
  EXPECT_DOUBLE_EQ(3.0, limit(100.0, 3.0, ENABLED));
}

TEST(StaleVisionLimit, LinearBetweenStartAndFull)
{
  // 中点 200 ms で上限と下限の中間: (3.0 + 0.4) / 2 = 1.7
  EXPECT_NEAR(1.7, limit(200.0, 3.0, ENABLED), 1e-9);
  // 単調に減る
  EXPECT_GT(limit(150.0, 3.0, ENABLED), limit(250.0, 3.0, ENABLED));
}

TEST(StaleVisionLimit, FloorAtAndBeyondFull)
{
  EXPECT_NEAR(0.4, limit(300.0, 3.0, ENABLED), 1e-9);
  EXPECT_NEAR(0.4, limit(65535.0, 3.0, ENABLED), 1e-9);
}

TEST(StaleVisionLimit, NeverRaisesLimitAboveBase)
{
  // 元の上限が下限速度より小さいときは、元の上限のまま（引き上げない）
  EXPECT_DOUBLE_EQ(0.2, limit(0.0, 0.2, ENABLED));
  EXPECT_DOUBLE_EQ(0.2, limit(1000.0, 0.2, ENABLED));
}

TEST(StaleVisionLimit, FullBelowStartDropsAtOnce)
{
  const Config c{.start_ms = 100.0, .full_ms = 50.0, .min_speed = 0.5};
  EXPECT_DOUBLE_EQ(2.0, limit(100.0, 2.0, c));
  EXPECT_DOUBLE_EQ(0.5, limit(101.0, 2.0, c));
}

TEST(StaleVisionLimit, NegativeMinSpeedTreatedAsZero)
{
  const Config c{.start_ms = 100.0, .full_ms = 200.0, .min_speed = -1.0};
  EXPECT_DOUBLE_EQ(0.0, limit(500.0, 2.0, c));
}

TEST(StaleVisionLimit, NonFiniteInputs)
{
  const double nan = std::nan("");
  // 経過が不明なら安全側（下限）
  EXPECT_NEAR(0.4, limit(nan, 3.0, ENABLED), 1e-9);
  EXPECT_NEAR(0.4, limit(std::numeric_limits<double>::infinity(), 3.0, ENABLED), 1e-9);
  // 元の上限が不正なら何もしない
  EXPECT_DOUBLE_EQ(1.0, scale(500.0, 0.0, ENABLED));
  EXPECT_DOUBLE_EQ(1.0, scale(500.0, nan, ENABLED));
}
}  // namespace crane::stale_vision_limit
