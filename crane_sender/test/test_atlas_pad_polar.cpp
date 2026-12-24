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
  EXPECT_NEAR(1.25f, out.target_theta, 1e-6);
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

// HALT や no_movement では角速度の上限が 0 で届く。目標方位へ回り続けず、その時点の向きで止まる
TEST(AtlasPadPolar, ZeroAngularLimitHoldsHeadingAtThatMoment)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);  // yaw0 = 1.0
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);

  in.now_s = 0.02;
  in.yaw = 1.3f;
  in.target_theta = 2.5f;
  EXPECT_NEAR(2.5f, c.update(in).target_theta, 1e-6);  // 旋回中

  in.now_s = 0.04;
  in.angular_velocity_limit = 0.0f;
  EXPECT_NEAR(1.3f, c.update(in).target_theta, 1e-6);  // 今の向き
  in.now_s = 0.06;
  in.yaw = 1.35f;
  in.target_theta = -2.0f;
  EXPECT_NEAR(1.3f, c.update(in).target_theta, 1e-6);  // 惰性や指令の変化には付いていかない

  in.now_s = 0.08;
  in.angular_velocity_limit = 4.0f;
  EXPECT_NEAR(-2.0f, c.update(in).target_theta, 1e-6);  // 上限が戻れば指令に従う

  in.now_s = 0.10;
  in.angular_velocity_limit = 0.0f;
  in.yaw_valid = false;
  EXPECT_NEAR(-2.0f, c.update(in).target_theta, 1e-6);  // 向きが無効なら最後に送った値
}

TEST(AtlasPadPolar, ZeroLinearLimitSendsZeroVelocity)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  in.now_s = 0.02;
  in.linear_velocity_limit = 0.0f;
  const auto out = c.update(in);
  EXPECT_EQ(Phase::kActive, out.phase);
  EXPECT_FLOAT_EQ(0.0f, out.velocity_r);
}

// 操作中に入ってから一度も向きの指令が無いまま上限 0 になっても、フィールド座標の 0 へ回らない
TEST(AtlasPadPolar, ZeroAngularLimitWithoutYawHoldsHeadingAtEnabling)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);  // yaw0 = 1.0
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  in.now_s = 0.02;
  in.angular_velocity_limit = 0.0f;
  in.yaw_valid = false;
  EXPECT_NEAR(1.0f, c.update(in).target_theta, 1e-6);
}

TEST(AtlasPadPolar, ActiveKeepsFieldFrame)
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  in.yaw = 1.0f;
  (void)c.update(in);  // Enabling、yaw0 = 1.0

  in = makeInput(0.02);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  in.yaw = 1.3f;  // 許可後の機体向きは変換に使わない
  in.velocity_r = 1.5f;
  in.velocity_theta = 0.5f;
  in.target_theta = 0.2f;
  const auto out = c.update(in);
  EXPECT_EQ(Phase::kActive, out.phase);
  EXPECT_FALSE(out.stop_emergency);
  EXPECT_FLOAT_EQ(1.5f, out.velocity_r);
  EXPECT_NEAR(0.5f, out.velocity_theta, 1e-6);
  EXPECT_NEAR(0.2f, out.target_theta, 1e-6);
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
  in.velocity_theta = 2.0f * kPi - 3.0f;
  in.target_theta = 3.1f;
  const auto out = c.update(in);
  EXPECT_NEAR(-3.0f, out.velocity_theta, 1e-5);
  EXPECT_NEAR(3.1f, out.target_theta, 1e-5);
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

// ---- 操作中の停滞（指令があるのに動かない）の検出と復帰 ----

namespace
{
constexpr double kDt = 0.02;  // 50 Hz。指令の途絶リセット（0.15 s）に掛からない周期

// 準備 → 有効化待ち → 操作中まで進め、操作中に入った時刻（0.02 s）の出力を返す
Controller makeActiveController()
{
  Controller c;
  auto in = makeInput(0.0);
  setState(in, DRIVE_STATE_MANUAL_READY);
  (void)c.update(in);
  in = makeInput(kDt);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  const auto out = c.update(in);
  EXPECT_EQ(Phase::kActive, out.phase);
  return c;
}

// 操作中のまま、指令速度 command_r・実測速度 measured で t0 から t1 まで 50 Hz で更新する。
// 停滞の復帰が起きたら、その時刻を返す（なければ -1）
double runActive(
  Controller & c, double t0, double t1, float command_r, float measured, bool measured_valid = true)
{
  for (double t = t0; t < t1; t += kDt) {
    auto in = makeInput(t);
    setState(in, DRIVE_STATE_MANUAL_ACTIVE);
    in.velocity_r = command_r;
    in.measured_speed = measured;
    in.measured_speed_valid = measured_valid;
    const auto out = c.update(in);
    if (out.stall_recovery) {
      return t;
    }
  }
  return -1.0;
}
}  // namespace

TEST(AtlasPadPolarStall, StalledActiveReturnsToPrepareAfterSettleAndDetectWindow)
{
  auto c = makeActiveController();
  const double t = runActive(c, 2 * kDt, 3.0, 1.0f, 0.0f);
  // 操作中に入った時刻（0.02）から STALL_SETTLE_S の後に数え始め、STALL_DETECT_S 超で復帰する
  ASSERT_GT(t, 0.0);
  EXPECT_GT(t, kDt + STALL_SETTLE_S + STALL_DETECT_S);
  EXPECT_LT(t, kDt + STALL_SETTLE_S + STALL_DETECT_S + 0.1);
  EXPECT_EQ(Phase::kPrepare, c.phase());
}

TEST(AtlasPadPolarStall, RecoveryCycleSendsStopEmergencyAndCountsOnce)
{
  auto c = makeActiveController();
  const double t = runActive(c, 2 * kDt, 3.0, 1.0f, 0.0f);
  ASSERT_GT(t, 0.0);

  // 復帰の周期の次も準備（停止付き指令）のまま、Main が準備完了になるまで待つ
  auto in = makeInput(t + kDt);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);  // Main はまだ操作中のまま
  in.measured_speed = 0.0f;
  in.measured_speed_valid = true;
  const auto out = c.update(in);
  EXPECT_EQ(Phase::kPrepare, out.phase);
  EXPECT_TRUE(out.stop_emergency);
  EXPECT_FLOAT_EQ(0.0f, out.velocity_r);
  EXPECT_FALSE(out.stall_recovery);
  EXPECT_EQ(1u, out.stall_count);
}

TEST(AtlasPadPolarStall, RecoversThroughPrepareEnablingActiveAndNeedsSettleAgain)
{
  auto c = makeActiveController();
  double t = runActive(c, 2 * kDt, 3.0, 1.0f, 0.0f);
  ASSERT_GT(t, 0.0);

  // Main が準備完了 → 非停止・速度 0 → 操作中の順に進める
  t += kDt;
  auto in = makeInput(t);
  setState(in, DRIVE_STATE_MANUAL_READY);
  ASSERT_EQ(Phase::kEnabling, c.update(in).phase);
  t += kDt;
  in = makeInput(t);
  setState(in, DRIVE_STATE_MANUAL_ACTIVE);
  ASSERT_EQ(Phase::kActive, c.update(in).phase);

  // 入り直した直後は数えない。まだ動かなくても、設定時間より前には復帰しない
  EXPECT_LT(runActive(c, t + kDt, t + STALL_SETTLE_S + STALL_DETECT_S - 0.05, 1.0f, 0.0f), 0.0);
  // 動かないままなら、再び復帰する（回数は 2）
  const double t2 = runActive(c, t + STALL_SETTLE_S, t + 3.0, 1.0f, 0.0f);
  EXPECT_GT(t2, 0.0);
  auto in2 = makeInput(t2 + kDt);
  setState(in2, DRIVE_STATE_MANUAL_ACTIVE);
  EXPECT_EQ(2u, c.update(in2).stall_count);
}

TEST(AtlasPadPolarStall, MovingRobotIsNeverStalled)
{
  auto c = makeActiveController();
  EXPECT_LT(runActive(c, 2 * kDt, 5.0, 1.0f, 0.5f), 0.0);
  EXPECT_EQ(Phase::kActive, c.phase());
}

TEST(AtlasPadPolarStall, SmallCommandIsNotStall)
{
  auto c = makeActiveController();
  // 速度指令が小さい（止まる指令・到着付近）ときは、動かなくて当然
  EXPECT_LT(runActive(c, 2 * kDt, 5.0, 0.2f, 0.0f), 0.0);
  EXPECT_EQ(Phase::kActive, c.phase());
}

TEST(AtlasPadPolarStall, CommandIsJudgedAfterLinearLimit)
{
  auto c = makeActiveController();
  // 上位の指令が大きくても、制限（0.2 m/s）後の指令が小さければ停滞とみなさない
  for (double t = 2 * kDt; t < 4.0; t += kDt) {
    auto in = makeInput(t);
    setState(in, DRIVE_STATE_MANUAL_ACTIVE);
    in.velocity_r = 3.0f;
    in.linear_velocity_limit = 0.2f;
    in.measured_speed = 0.0f;
    in.measured_speed_valid = true;
    EXPECT_FALSE(c.update(in).stall_recovery);
  }
}

TEST(AtlasPadPolarStall, UnknownMeasuredSpeedNeverTriggers)
{
  auto c = makeActiveController();
  // Vision が無効・非有限値のときは、停滞と決めつけない
  EXPECT_LT(runActive(c, 2 * kDt, 4.0, 1.0f, 0.0f, false), 0.0);
  EXPECT_LT(runActive(c, 4.0, 6.0, 1.0f, std::numeric_limits<float>::quiet_NaN(), true), 0.0);
  EXPECT_EQ(Phase::kActive, c.phase());
}

TEST(AtlasPadPolarStall, ShortMotionResetsTheDetectionWindow)
{
  auto c = makeActiveController();
  const double start = kDt + STALL_SETTLE_S;  // ここから数え始める
  // 窓の 8 割だけ止まり、一瞬動いたら、数え直す（復帰しない）
  EXPECT_LT(runActive(c, 2 * kDt, start + 0.8 * STALL_DETECT_S, 1.0f, 0.0f), 0.0);
  EXPECT_LT(
    runActive(c, start + 0.8 * STALL_DETECT_S, start + 0.8 * STALL_DETECT_S + kDt, 1.0f, 0.2f),
    0.0);
  EXPECT_LT(
    runActive(c, start + 0.8 * STALL_DETECT_S + kDt, start + 1.6 * STALL_DETECT_S, 1.0f, 0.0f),
    0.0);
  EXPECT_EQ(Phase::kActive, c.phase());
}

TEST(AtlasPadPolarStall, NoDetectionOutsideActive)
{
  Controller c;
  // 準備・有効化待ちでは、実測が 0 でも停滞とは扱わない（停止指令を送っている）
  for (double t = 0.0; t < 2.0; t += kDt) {
    auto in = makeInput(t);
    setState(in, 0);
    in.measured_speed = 0.0f;
    in.measured_speed_valid = true;
    const auto out = c.update(in);
    EXPECT_FALSE(out.stall_recovery);
    EXPECT_EQ(Phase::kPrepare, out.phase);
  }
}
