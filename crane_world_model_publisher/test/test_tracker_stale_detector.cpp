// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_world_model_publisher/tracker_stale_detector.hpp>

namespace crane
{
namespace
{
constexpr int64_t FRAME_NS = 10'000'000;  // 100 Hz

// 新規フレームを 1 つずつ作る。位置は速度で積分し、frame_number・時刻を進める。
struct Feeder
{
  TrackerStaleDetector detector;
  uint32_t frame = 100;
  int64_t t_ns = 1'000'000'000;
  double x = 0.0;

  explicit Feeder(int stale_frames = 4, double min_speed = 0.3, int resume_hold = 2)
  {
    detector.setConfig(
      TrackerStaleConfig{
        .stale_frames = stale_frames, .min_speed = min_speed, .resume_hold_frames = resume_hold});
  }

  auto sample(double vx, double vy = 0.0) -> TrackerStaleSample
  {
    TrackerStaleSample s;
    s.has_frame_id = true;
    s.frame_number = frame;
    s.frame_timestamp = static_cast<double>(t_ns) * 1e-9;
    s.recv_time_ns = t_ns;
    s.x = x;
    s.vx = vx;
    s.vy = vy;
    return s;
  }

  // 新規フレームとして入力し、次フレームへ進む。
  auto feed(double vx, double vy = 0.0) -> TrackerStaleResult
  {
    const auto r = detector.update(sample(vx, vy));
    ++frame;
    t_ns += FRAME_NS;
    x += vx * 0.01;
    return r;
  }
};
}  // namespace

TEST(TrackerStaleDetector, DetectsAtNIdenticalVelocityFramesWhileMoving)
{
  Feeder f(4);
  EXPECT_FALSE(f.feed(1.0).stale);  // 1 フレーム目（run=1）
  EXPECT_FALSE(f.feed(1.0).stale);  // 2
  EXPECT_FALSE(f.feed(1.0).stale);  // 3 = N-1
  const auto r = f.feed(1.0);       // 4 = N
  EXPECT_TRUE(r.stale);
  EXPECT_EQ(TrackerStaleEvent::STARTED, r.event);
  EXPECT_EQ(4, r.run_length);
}

TEST(TrackerStaleDetector, LastGoodIsTheFirstFrameOfTheRepeatedVelocity)
{
  Feeder f(4);
  f.feed(0.5);                       // 別の速度
  const auto start = f.sample(1.0);  // 速度が変わる最初のフレーム = 外挿の始まり
  f.feed(1.0);
  f.feed(1.0);
  f.feed(1.0);
  const auto r = f.feed(1.0);
  ASSERT_TRUE(r.stale);
  EXPECT_EQ(start.recv_time_ns, r.last_good.recv_time_ns);
  EXPECT_DOUBLE_EQ(start.x, r.last_good.x);
}

TEST(TrackerStaleDetector, NormalTwoFrameRepeatsAreNotStale)
{
  Feeder f(4);
  // 正常時は検出ごとに速度が変わり、2 フレームずつ同じ値になる。
  for (int i = 0; i < 50; ++i) {
    const double v = 1.0 + 0.01 * i;
    EXPECT_FALSE(f.feed(v).stale);
    EXPECT_FALSE(f.feed(v).stale);
  }
}

TEST(TrackerStaleDetector, StationaryRobotIsNeverStale)
{
  Feeder f(4, 0.3);
  for (int i = 0; i < 200; ++i) EXPECT_FALSE(f.feed(0.0).stale);
  // 低速（閾値以下）も対象外。
  Feeder g(4, 0.3);
  for (int i = 0; i < 50; ++i) EXPECT_FALSE(g.feed(0.2).stale);
}

TEST(TrackerStaleDetector, DuplicateFramesAreNotCounted)
{
  Feeder f(4);
  f.feed(1.0);
  // 同じ frame_number・timestamp の再受信を 8 重に受けても、1 フレームとしてしか数えない。
  const auto dup = f.sample(1.0);
  TrackerStaleSample same = dup;
  const auto first = f.detector.update(same);  // 新規（run=2）
  EXPECT_FALSE(first.duplicate);
  for (int i = 0; i < 8; ++i) {
    const auto r = f.detector.update(same);
    EXPECT_TRUE(r.duplicate);
    EXPECT_FALSE(r.stale);
    EXPECT_EQ(2, r.run_length);
  }
}

TEST(TrackerStaleDetector, RecoversWhenVelocityChanges)
{
  Feeder f(4, 0.3, /*resume_hold=*/2);
  for (int i = 0; i < 6; ++i) f.feed(1.0);
  ASSERT_TRUE(f.detector.isStale());
  // 検出が戻って速度が変化。位置が飛ぶので、変化したフレームを含め 2 フレームは保留する。
  EXPECT_TRUE(f.feed(0.4).stale);
  EXPECT_TRUE(f.feed(0.4).stale);
  const auto r = f.feed(0.4);
  EXPECT_FALSE(r.stale);
  EXPECT_EQ(TrackerStaleEvent::RECOVERED, r.event);
}

TEST(TrackerStaleDetector, RecoversImmediatelyWithoutResumeHold)
{
  Feeder f(4, 0.3, /*resume_hold=*/0);
  for (int i = 0; i < 6; ++i) f.feed(1.0);
  const auto r = f.feed(0.4);
  EXPECT_FALSE(r.stale);
  EXPECT_EQ(TrackerStaleEvent::RECOVERED, r.event);
}

TEST(TrackerStaleDetector, ReentersStaleDuringResumeHold)
{
  Feeder f(4, 0.3, 2);
  for (int i = 0; i < 6; ++i) f.feed(1.0);
  const auto start = f.sample(0.7);  // 新しい速度の最初のフレーム
  EXPECT_TRUE(f.feed(0.7).stale);    // 復帰の保留中
  f.feed(0.7);
  f.feed(0.7);
  const auto r = f.feed(0.7);  // 新しい速度でまた 4 フレーム同一
  EXPECT_TRUE(r.stale);
  EXPECT_EQ(start.recv_time_ns, r.last_good.recv_time_ns);
}

TEST(TrackerStaleDetector, DisabledWhenStaleFramesIsZero)
{
  Feeder f(0);
  for (int i = 0; i < 100; ++i) {
    const auto r = f.feed(1.0);
    EXPECT_FALSE(r.stale);
    EXPECT_EQ(TrackerStaleEvent::NONE, r.event);
  }
}

TEST(TrackerStaleDetector, LongGapResetsState)
{
  Feeder f(4);
  for (int i = 0; i < 6; ++i) f.feed(1.0);
  ASSERT_TRUE(f.detector.isStale());
  f.t_ns += 2'000'000'000;          // 2 秒フレームなし
  EXPECT_FALSE(f.feed(1.0).stale);  // 状態を捨てて数え直し
}
}  // namespace crane
