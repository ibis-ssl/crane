// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_world_model_publisher/tracker_frame_gate.hpp>

namespace crane
{
namespace
{
constexpr double T0 = 1'797'750'505.0;  // 実機の試験の基準 unix 秒

auto ns(double unix_sec) -> int64_t { return static_cast<int64_t>(unix_sec * 1e9); }

// フレームの時刻 frame_ts を、受信時刻 recv に受信したサンプル。
auto sample(uint32_t n, double frame_ts, double recv) -> TrackerFrameSample
{
  return {true, n, frame_ts, ns(recv)};
}

TrackerFrameGateConfig age_only(double max_age) { return {.max_frame_age_sec = max_age}; }
TrackerFrameGateConfig full() { return {0.4, 0.5, 3}; }

TEST(TrackerFrameGate, DisabledNeverRejects)
{
  TrackerFrameGate gate(TrackerFrameGateConfig{});
  EXPECT_FALSE(gate.update(sample(1, T0 + 78.729, T0 + 82.694)).reject);
  EXPECT_FALSE(gate.update(sample(2, T0 + 10.0, T0 + 99.0)).reject);
}

TEST(TrackerFrameGate, RejectsFrame54068WithDelay397s)
{
  TrackerFrameGate gate(age_only(0.4));
  EXPECT_FALSE(gate.update(sample(54067, T0 + 78.710, T0 + 78.710)).reject);
  const auto d = gate.update(sample(54068, T0 + 78.729, T0 + 82.694));
  EXPECT_TRUE(d.reject);
  EXPECT_EQ(d.reason, TrackerFrameReject::TOO_OLD);
  EXPECT_NEAR(d.age_sec, 3.965, 1e-3);
}

TEST(TrackerFrameGate, SmallDelayIsAcceptedWithoutResumeRule)
{
  TrackerFrameGate gate(age_only(0.4));
  EXPECT_FALSE(gate.update(sample(54069, T0 + 83.408, T0 + 83.538)).reject);  // 0.13 s
}

TEST(TrackerFrameGate, ExactThresholdIsAccepted)
{
  TrackerFrameGate gate(age_only(0.5));
  EXPECT_FALSE(gate.update(sample(1, T0, T0 + 0.5)).reject);
  EXPECT_TRUE(gate.update(sample(2, T0, T0 + 0.5 + 1e-6)).reject);
}

TEST(TrackerFrameGate, UnsetTimestampIsNeverRejectedByAge)
{
  TrackerFrameGate gate(age_only(0.4));
  const auto d = gate.update({true, 5, 0.0, ns(T0 + 100.0)});
  EXPECT_FALSE(d.reject);
  EXPECT_FALSE(d.has_age);
}

TEST(TrackerFrameGate, FutureTimestampIsNotRejectedButReported)
{
  TrackerFrameGate gate(age_only(0.4));
  const auto d = gate.update(sample(1, T0 + 10.0, T0));
  EXPECT_FALSE(d.reject);
  EXPECT_TRUE(d.has_age);
  EXPECT_NEAR(d.age_sec, -10.0, 1e-3);
}

TEST(TrackerFrameGate, ResumeRejectsFirstNFramesThenRecovers)
{
  TrackerFrameGate gate(TrackerFrameGateConfig{0.0, 0.5, 3});
  EXPECT_FALSE(gate.update(sample(1, T0, T0)).reject);
  // 0.84 s の途絶のあと、遅れは 0.13 s（閾値未満）でも最初の 3 フレームを棄却する。
  double t = T0 + 0.84;
  for (uint32_t n = 2; n <= 4; ++n, t += 0.01) {
    const auto d = gate.update(sample(n, t - 0.13, t));
    EXPECT_TRUE(d.reject) << n;
    EXPECT_EQ(d.reason, TrackerFrameReject::RESUME);
  }
  EXPECT_FALSE(gate.update(sample(5, t, t)).reject);
  EXPECT_FALSE(gate.update(sample(6, t + 0.01, t + 0.01)).reject);
}

TEST(TrackerFrameGate, ShortGapDoesNotTriggerResume)
{
  TrackerFrameGate gate(TrackerFrameGateConfig{0.0, 0.5, 3});
  EXPECT_FALSE(gate.update(sample(1, T0, T0)).reject);
  EXPECT_FALSE(gate.update(sample(2, T0 + 0.3, T0 + 0.3)).reject);  // 0.3 s < 0.5 s
  EXPECT_FALSE(gate.update(sample(3, T0 + 0.49, T0 + 0.49)).reject);
}

TEST(TrackerFrameGate, DuplicatePacketsFollowFirstDecisionAndDoNotConsumeHold)
{
  TrackerFrameGate gate(TrackerFrameGateConfig{0.0, 0.5, 2});
  EXPECT_FALSE(gate.update(sample(1, T0, T0)).reject);
  double t = T0 + 1.0;
  // フレーム 2 を 8 パケット重複して受信。すべて棄却で、保留数は 1 しか消費しない。
  for (int i = 0; i < 8; ++i) {
    const auto d = gate.update(sample(2, t, t + 0.0005 * i));
    EXPECT_TRUE(d.reject);
    EXPECT_EQ(d.duplicate, i > 0);
  }
  EXPECT_TRUE(gate.update(sample(3, t + 0.01, t + 0.01)).reject);   // 2 個目
  EXPECT_FALSE(gate.update(sample(4, t + 0.02, t + 0.02)).reject);  // 復帰
}

TEST(TrackerFrameGate, Reproduces54068To54070)
{
  // 54068 → 54069 → 54070 の再現（受信は連続して届く）。
  TrackerFrameGate gate(full());
  EXPECT_FALSE(gate.update(sample(54067, T0 + 78.72, T0 + 78.72)).reject);
  const auto a = gate.update(sample(54068, T0 + 78.729, T0 + 82.694));
  EXPECT_EQ(a.reason, TrackerFrameReject::TOO_OLD);
  const auto b = gate.update(sample(54069, T0 + 83.408, T0 + 83.538));  // 0.84 s 空いた
  EXPECT_TRUE(b.reject);
  const auto c = gate.update(sample(54070, T0 + 83.55, T0 + 83.55));
  EXPECT_TRUE(c.reject);
  // 54069 で再び 0.5 s 以上の途絶（0.84 s）があったため、
  // 保留は 54069 からやり直し（54069〜54071）。
  EXPECT_TRUE(gate.update(sample(54071, T0 + 83.56, T0 + 83.56)).reject);
  EXPECT_FALSE(gate.update(sample(54072, T0 + 83.57, T0 + 83.57)).reject);
}

TEST(TrackerFrameGate, MultiRobotFrameIsDecidedOnce)
{
  // 1 フレームに全ロボットが入る。ゲートはフレーム単位なので、ロボットごとの呼び出しは無く、
  // 重複パケットは同じ判定になる（ロボット別の食い違いが起きない）。
  TrackerFrameGate gate(age_only(0.4));
  const auto first = gate.update(sample(7, T0, T0 + 3.0));
  const auto again = gate.update(sample(7, T0, T0 + 3.0));
  EXPECT_TRUE(first.reject);
  EXPECT_TRUE(again.reject);
  EXPECT_TRUE(again.duplicate);
}

TEST(TrackerFrameGate, NormalDuckAndErForceFramesAreNotRejected)
{
  for (const double max_age : {0.3, 0.5}) {
    TrackerFrameGate er(full());
    TrackerFrameGate duck(TrackerFrameGateConfig{max_age, 0.5, 3});
    TrackerFrameGate er_age(age_only(max_age));
    // ER-Force: 100 Hz、遅れ ≈ 1 ms。
    for (uint32_t i = 0; i < 1000; ++i) {
      const double t = T0 + 0.01 * i;
      EXPECT_FALSE(er_age.update(sample(i, t, t + 0.001)).reject);
    }
    // Duck: 約 40 Hz、遅れ 20〜150 ms（p99）。
    for (uint32_t i = 0; i < 1000; ++i) {
      const double t = T0 + 0.025 * i;
      const double delay = (i % 100 == 0) ? 0.15 : 0.02;
      EXPECT_FALSE(duck.update(sample(i, t, t + delay)).reject) << i;
    }
  }
}
}  // namespace
}  // namespace crane
