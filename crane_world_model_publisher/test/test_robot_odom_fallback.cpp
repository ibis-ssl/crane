// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_world_model_publisher/robot_odom_fallback.hpp>
#include <limits>

namespace crane
{
namespace
{
constexpr double FALLBACK_SEC = 0.5;

// 4WS で、ビジョンが 0.3 秒途切れ、feedback が新しく、odom が有効な基本ケース。
auto baseInput() -> RobotOdomFallbackInput
{
  RobotOdomFallbackInput in;
  in.is_4ws = true;
  in.vision_age_sec = 0.3;
  in.feedback_age_ms = 5.0;
  in.feedback_stale_timeout_ms = 100.0;
  in.odom_x = 0.5;
  in.odom_y = -0.05;
  return in;
}
}  // namespace

TEST(RobotOdomFallback, DisabledByDefaultKeepsExistingBehavior)
{
  EXPECT_FALSE(canUseOdomFallback(baseInput(), 0.0));
  EXPECT_FALSE(canUseOdomFallback(baseInput(), -1.0));
}

TEST(RobotOdomFallback, UsesOdomWithinFallbackWindowFor4ws)
{
  auto in = baseInput();
  in.vision_age_sec = 0.16;
  EXPECT_TRUE(canUseOdomFallback(in, FALLBACK_SEC));
  in.vision_age_sec = FALLBACK_SEC;
  EXPECT_TRUE(canUseOdomFallback(in, FALLBACK_SEC));
}

TEST(RobotOdomFallback, StopsAfterFallbackWindow)
{
  auto in = baseInput();
  in.vision_age_sec = FALLBACK_SEC + 0.01;
  EXPECT_FALSE(canUseOdomFallback(in, FALLBACK_SEC));
}

TEST(RobotOdomFallback, RejectsNegativeVisionAge)
{
  auto in = baseInput();
  in.vision_age_sec = -0.01;
  EXPECT_FALSE(canUseOdomFallback(in, FALLBACK_SEC));
}

TEST(RobotOdomFallback, RejectsNonFiniteOdom)
{
  auto in = baseInput();
  in.odom_x = std::nan("");
  EXPECT_FALSE(canUseOdomFallback(in, FALLBACK_SEC));
  in = baseInput();
  in.odom_y = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(canUseOdomFallback(in, FALLBACK_SEC));
  // odom が未設定（既定値 NaN）のままでも使わない。
  EXPECT_FALSE(canUseOdomFallback(RobotOdomFallbackInput{.is_4ws = true}, FALLBACK_SEC));
}

TEST(RobotOdomFallback, NeverSwitchesForNon4ws)
{
  auto in = baseInput();
  in.is_4ws = false;
  EXPECT_FALSE(canUseOdomFallback(in, FALLBACK_SEC));
}

TEST(RobotOdomFallback, RejectsStaleFeedback)
{
  auto in = baseInput();
  in.feedback_age_ms = 100.1;
  EXPECT_FALSE(canUseOdomFallback(in, FALLBACK_SEC));
  in.feedback_age_ms = 100.0;
  EXPECT_TRUE(canUseOdomFallback(in, FALLBACK_SEC));
  in.feedback_age_ms = -1.0;
  EXPECT_FALSE(canUseOdomFallback(in, FALLBACK_SEC));
}
}  // namespace crane
