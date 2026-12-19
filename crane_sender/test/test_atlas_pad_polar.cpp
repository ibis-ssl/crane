// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// Atlas の PAD_POLAR 経路の状態機械と座標変換を、ROS なしで固定する。

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

#include "crane_sender/atlas_pad_polar.hpp"

using namespace crane::atlas_pad_polar;  // NOLINT

namespace
{
constexpr float kPi = std::numbers::pi_v<float>;

Input makeInput(double now_s)
{
  Input in;
  in.enabled = true;
  in.feedback.is_atlas = true;
  in.feedback.drive_status_valid = true;
  in.feedback.drive_state = 0;  // 待機
  in.now_s = now_s;
  in.velocity_mode = true;
  in.velocity_r = 1.0f;
  in.velocity_theta = 0.5f;
  in.target_theta = 0.2f;
  in.linear_velocity_limit = 2.0f;
  in.acceleration_limit = 3.0f;
  in.angular_velocity_limit = 4.0f;
  in.yaw_valid = true;
  in.yaw = 1.0f;
  return in;
}

void setState(Input & in, uint8_t state, bool valid = true)
{
  in.feedback.drive_status_valid = valid;
  in.feedback.drive_state = state;
}
}  // namespace

TEST(AtlasPadPolar, DisabledOrNotAtlasUsesNormalPath)
{
  Controller c;
  auto in = makeInput(0.0);
  in.enabled = false;
  auto out = c.update(in);
  EXPECT_FALSE(out.use_pad_polar);
  EXPECT_EQ(Phase::kOff, out.phase);

  in = makeInput(0.02);
  in.feedback.is_atlas = false;  // 機種不明・Orion
  out = c.update(in);
  EXPECT_FALSE(out.use_pad_polar);
  EXPECT_EQ(Phase::kOff, out.phase);
}

TEST(AtlasPadPolar, StartsWithStopEmergencyPrepare)
{
  Controller c;
  const auto out = c.update(makeInput(0.0));
  EXPECT_TRUE(out.use_pad_polar);
  EXPECT_EQ(Phase::kPrepare, out.phase);
  EXPECT_TRUE(out.stop_emergency);
  EXPECT_FLOAT_EQ(0.0f, out.velocity_r);
}

TEST(AtlasPadPolar, StaysInPrepareUntilReady)
{
  Controller c;
  for (const uint8_t state : {0, 3, 5, 7}) {
    auto in = makeInput(0.0);
    setState(in, state);
    const auto out = c.update(in);
    EXPECT_EQ(Phase::kPrepare, out.phase) << "state=" << static_cast<int>(state);
    EXPECT_TRUE(out.stop_emergency);
  }
  // 駆動状態が無効（期限切れ・未受信）なら、state の値に関わらず準備のまま
  auto in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_READY, false);
  EXPECT_EQ(Phase::kPrepare, c.update(in).phase);
}

TEST(AtlasPadPolar, ReadyMovesToEnablingWithZeroVelocityAndRecordsYaw0)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  in.yaw = 1.25f;
  const auto out = c.update(in);
  EXPECT_EQ(Phase::kEnabling, out.phase);
  EXPECT_FALSE(out.stop_emergency);       // 非停止にして操作中へ進ませる
  EXPECT_FLOAT_EQ(0.0f, out.velocity_r);  // ただし速度は 0
  EXPECT_FLOAT_EQ(1.25f, out.yaw0);
}

TEST(AtlasPadPolar, ReadyWithoutValidYawDoesNotEnable)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  in.yaw_valid = false;
  EXPECT_EQ(Phase::kPrepare, c.update(in).phase);

  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_READY);
  in.yaw = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(Phase::kPrepare, c.update(in).phase);
}

TEST(AtlasPadPolar, ActiveConvertsFieldFrameToYaw0Frame)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  in.yaw = 1.0f;
  (void)c.update(in);  // Enabling、yaw0 = 1.0

  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  in.yaw = 1.3f;  // 許可後の機体向きは変換に使わない（yaw0 のみ）
  in.velocity_r = 1.5f;
  in.velocity_theta = 0.5f;
  in.target_theta = 0.2f;
  const auto out = c.update(in);
  EXPECT_EQ(Phase::kActive, out.phase);
  EXPECT_FALSE(out.stop_emergency);
  EXPECT_FLOAT_EQ(1.5f, out.velocity_r);
  EXPECT_NEAR(0.5f - 1.0f, out.velocity_theta, 1e-6);
  EXPECT_NEAR(0.2f - 1.0f, out.target_theta, 1e-6);
}

TEST(AtlasPadPolar, ActiveWrapsAnglesIntoPlusMinusPi)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  in.yaw = 3.0f;
  (void)c.update(in);

  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  in.velocity_theta = -3.0f;  // -3.0 - 3.0 = -6.0 → 2π - 6.0
  in.target_theta = 3.1f;
  const auto out = c.update(in);
  EXPECT_NEAR(2.0f * kPi - 6.0f, out.velocity_theta, 1e-5);
  EXPECT_NEAR(0.1f, out.target_theta, 1e-5);
  EXPECT_LE(std::fabs(out.velocity_theta), kPi);
}

TEST(AtlasPadPolar, VelocityIsClampedToLinearLimit)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);
  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  in.velocity_r = 9.0f;
  in.linear_velocity_limit = 2.0f;
  EXPECT_FLOAT_EQ(2.0f, c.update(in).velocity_r);

  in = makeInput(0.04);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  in.velocity_r = -1.0f;  // 速度は 0 以上
  EXPECT_FLOAT_EQ(0.0f, c.update(in).velocity_r);
}

TEST(AtlasPadPolar, LeavingActiveStateGoesBackToPrepare)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);
  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  ASSERT_EQ(Phase::kActive, c.update(in).phase);

  // Main が停止した（待機に戻った）→ 停止付きで準備し直す
  in = makeInput(0.04);
  setState(in, 0);
  auto out = c.update(in);
  EXPECT_EQ(Phase::kPrepare, out.phase);
  EXPECT_TRUE(out.stop_emergency);
  EXPECT_FLOAT_EQ(0.0f, out.velocity_r);

  // 駆動状態の期限切れでも同じ
  in = makeInput(0.06);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);
  in = makeInput(0.08);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  ASSERT_EQ(Phase::kActive, c.update(in).phase);
  // 通知が無効のままなら、猶予（ACTIVE_STATUS_INVALID_GRACE_S）のあとで準備へ戻る
  in = makeInput(0.10);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE, false);
  EXPECT_EQ(Phase::kActive, c.update(in).phase);
  in = makeInput(0.10 + ACTIVE_STATUS_INVALID_GRACE_S + 0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE, false);
  EXPECT_EQ(Phase::kPrepare, c.update(in).phase);
}

TEST(AtlasPadPolar, BriefInvalidDriveStatusDoesNotStopActive)
{
  // 駆動状態の通知は1周期の照合ずれで一瞬無効になる。そのたびに STOP_EMERGENCY を送ると、
  // Main の状態が正常でも自分の停止指令で待機に落ちるので、短い無効は操作中のまま続ける
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);
  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  ASSERT_EQ(Phase::kActive, c.update(in).phase);

  in = makeInput(0.04);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE, false);  // 一瞬だけ無効
  auto out = c.update(in);
  EXPECT_EQ(Phase::kActive, out.phase);
  EXPECT_FALSE(out.stop_emergency);
  EXPECT_GT(out.velocity_r, 0.0f);  // 走行指令をそのまま送り続ける

  in = makeInput(0.05);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);  // 有効に戻る
  EXPECT_EQ(Phase::kActive, c.update(in).phase);

  // 猶予の起点は有効に戻ったときにリセットされる（無効が離れて何度か起きても累積しない）
  // （更新の間隔は COMMAND_GAP_RESET_S=0.15 s 未満に保つ）
  for (int i = 0; i < 5; ++i) {
    in = makeInput(0.06 + 0.1 * i);
    setState(in, DRIVE_STATE_MANUAL_ACTIVE, false);
    EXPECT_EQ(Phase::kActive, c.update(in).phase);
    in = makeInput(0.07 + 0.1 * i);
    setState(in, DRIVE_STATE_MANUAL_ACTIVE);
    EXPECT_EQ(Phase::kActive, c.update(in).phase);
  }
}

TEST(AtlasPadPolar, ValidNonActiveStatusStopsActiveWithoutGrace)
{
  // Main が実際に待機へ移ったことが有効な通知で分かる場合は、猶予せず準備へ戻す
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);
  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  ASSERT_EQ(Phase::kActive, c.update(in).phase);

  in = makeInput(0.03);
  setState(in, DRIVE_STATE_MANUAL_READY);
  EXPECT_EQ(Phase::kPrepare, c.update(in).phase);
}

TEST(AtlasPadPolar, StopRequestAndNonVelocityCommandsForceStop)
{
  for (const bool stop_case : {true, false}) {
    Controller c;
    auto in = makeInput(0.0);
    setState(in, DRIVE_STATE_MANUAL_READY);
    (void)c.update(in);
    in = makeInput(0.02);
    setState(in, DRIVE_STATE_MANUAL_ACTIVE);
    ASSERT_EQ(Phase::kActive, c.update(in).phase);

    in = makeInput(0.04);
    setState(in, DRIVE_STATE_MANUAL_ACTIVE);
    if (stop_case) {
      in.stop_requested = true;
    } else {
      in.velocity_mode = false;  // 位置指令（mode 4）は Atlas では速度に変換できない
    }
    const auto out = c.update(in);
    EXPECT_EQ(Phase::kPrepare, out.phase) << stop_case;
    EXPECT_TRUE(out.stop_emergency) << stop_case;
    EXPECT_FLOAT_EQ(0.0f, out.velocity_r) << stop_case;
  }
}

TEST(AtlasPadPolar, NonFiniteCommandForcesStop)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);
  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  in.velocity_theta = std::numeric_limits<float>::infinity();
  const auto out = c.update(in);
  EXPECT_EQ(Phase::kPrepare, out.phase);
  EXPECT_TRUE(out.stop_emergency);
}

TEST(AtlasPadPolar, CommandGapRestartsFromPrepare)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);
  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  ASSERT_EQ(Phase::kActive, c.update(in).phase);

  // 0.3 秒の途絶。駆動状態が操作中のままでも、Main は停止している可能性があるので準備から
  in = makeInput(0.32);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  const auto out = c.update(in);
  EXPECT_EQ(Phase::kPrepare, out.phase);
  EXPECT_TRUE(out.stop_emergency);
}

TEST(AtlasPadPolar, EnablingTimesOutBackToPrepare)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  ASSERT_EQ(Phase::kEnabling, c.update(in).phase);

  // 操作中にならないまま 0.5 秒を超えたら、停止付きの準備へ戻る（0.02 秒周期で送り続ける）
  Phase last = Phase::kEnabling;
  for (double t = 0.02; t < 0.7; t += 0.02) {
    in = makeInput(t);
    setState(in, DRIVE_STATE_MANUAL_READY);
    last = c.update(in).phase;
    if (last == Phase::kPrepare) {
      EXPECT_GT(t, 0.5);
      break;
    }
  }
  EXPECT_EQ(Phase::kPrepare, last);
}

TEST(AtlasPadPolar, LimitsAreClampedIntoAcceptedRange)
{
  Controller c;
  auto in = makeInput(0.0);
  in.linear_velocity_limit = 0.0f;  // 0 は範囲外で、指令ごと拒否される
  in.acceleration_limit = 0.0f;
  in.angular_velocity_limit = 0.0f;
  auto out = c.update(in);
  EXPECT_FLOAT_EQ(LINEAR_VELOCITY_LIMIT_MIN, out.linear_velocity_limit);
  EXPECT_FLOAT_EQ(ACCELERATION_LIMIT_MIN, out.acceleration_limit);
  EXPECT_FLOAT_EQ(ANGULAR_VELOCITY_LIMIT_MIN, out.angular_velocity_limit);

  in = makeInput(0.02);
  in.linear_velocity_limit = 100.0f;
  in.acceleration_limit = 100.0f;
  in.angular_velocity_limit = 100.0f;
  out = c.update(in);
  EXPECT_FLOAT_EQ(LINEAR_VELOCITY_LIMIT_MAX, out.linear_velocity_limit);
  EXPECT_FLOAT_EQ(ACCELERATION_LIMIT_MAX, out.acceleration_limit);
  EXPECT_FLOAT_EQ(ANGULAR_VELOCITY_LIMIT_MAX, out.angular_velocity_limit);

  // 非有限値は上限ではなく下限へ倒す
  in = makeInput(0.04);
  in.linear_velocity_limit = std::numeric_limits<float>::quiet_NaN();
  out = c.update(in);
  EXPECT_FLOAT_EQ(LINEAR_VELOCITY_LIMIT_MIN, out.linear_velocity_limit);
}

TEST(AtlasPadPolar, LosingAtlasIdentityResetsState)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  ASSERT_EQ(Phase::kEnabling, c.update(in).phase);

  in = makeInput(0.02);
  in.feedback.is_atlas = false;
  EXPECT_FALSE(c.update(in).use_pad_polar);

  // Atlas に戻ったら、必ず準備から（以前の yaw0 や段階を引き継がない）
  in = makeInput(0.04);
  setState(in, 0);
  EXPECT_EQ(Phase::kPrepare, c.update(in).phase);
}
