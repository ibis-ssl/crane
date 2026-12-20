// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_sender/vision_observation.hpp>
#include <functional>
#include <limits>
#include <utility>

namespace crane::vision_observation
{
TEST(VisionObservation, NormalOperationKeepsCommandPose)
{
  // 通常は pose == vision.pose。指令の current_pose をそのまま送る。
  const auto [x, y] = selectObservationXY(1.0, 2.0, 1.5, 2.5, 1.5, 2.5, true);
  EXPECT_DOUBLE_EQ(1.0, x);
  EXPECT_DOUBLE_EQ(2.0, y);
}

TEST(VisionObservation, SubstitutionSendsLastGoodObservation)
{
  // pose が odom、vision.pose が最後の正常な観測のとき、観測を送る。
  const auto [x, y] = selectObservationXY(3.0, 0.0, 3.0, 0.0, 2.0, 0.1, true);
  EXPECT_DOUBLE_EQ(2.0, x);
  EXPECT_DOUBLE_EQ(0.1, y);
}

TEST(VisionObservation, IgnoresUnsetOrNonFiniteVision)
{
  EXPECT_FALSE(isOdomSubstituted(1.0, 1.0, 0.0, 0.0, false));  // stamp 未設定
  EXPECT_FALSE(isOdomSubstituted(1.0, 1.0, std::nan(""), 0.0, true));
  EXPECT_FALSE(isOdomSubstituted(std::numeric_limits<double>::infinity(), 1.0, 0.0, 0.0, true));
  EXPECT_FALSE(isOdomSubstituted(1.0, 1.0, 1.0 + 1e-6, 1.0, true));  // 同一視できる差
}

namespace
{
// Radxa(AtlasOdometry)の模型: 受け取った観測位置と経過時間から、
// 「観測 + 観測後の移動量」を odom として返す。移動量は一定速度 v で近似する。
// Main は観測の経過時間を受信後も数え続けるので、時刻 t の odom は P + v*(e + (t - 受信時刻))。
struct RadxaModel
{
  double v{0.0};
  double obs{0.0};           // 最後に受け取った観測位置
  double elapsed{0.0};       // その観測の、送信時点の経過時間 [s]
  double arrival_time{0.0};  // 受信時刻 [s]
  [[nodiscard]] auto odom(double t) const -> double
  {
    return obs + v * (elapsed + t - arrival_time);
  }
};

// 送信側の方式。観測 (P, 経過時間) を返す。
struct Cycle
{
  double t_send;           // 送信時刻
  double odom;             // crane が持つ最新の feedback の odom
  double t_feedback_recv;  // その feedback を crane が受信した時刻
};
using Scheme =
  std::function<std::pair<double, double>(const Cycle &, double good_obs, double good_t)>;

// 最後の正常観測 (位置 0、時刻 0) から odom 代用を続けたときの、時刻 T での odom の真値との差。
// フィードバックは Radxa→crane に d_fb、指令は crane→Radxa に d_tx かかる。
auto simulate(double v, double T, const Scheme & scheme) -> double
{
  constexpr double CYCLE = 0.016, D_FB = 0.010, D_TX = 0.005;
  RadxaModel radxa{.v = v, .obs = 0.0, .elapsed = 0.0, .arrival_time = 0.0};
  struct Pending
  {
    double arrival;
    double obs;
    double elapsed;
  };
  Pending pending{-1.0, 0.0, 0.0};
  for (double t = CYCLE; t <= T + 1e-9; t += CYCLE) {
    // 到着済みの指令を Radxa に反映
    if (pending.arrival >= 0.0 && pending.arrival <= t) {
      radxa.obs = pending.obs;
      radxa.elapsed = pending.elapsed;
      radxa.arrival_time = pending.arrival;
      pending.arrival = -1.0;
    }
    // crane が受信済みの最新の feedback（Radxa が t - D_FB 以前に出したもの）
    const double t_fb_gen = std::floor((t - D_FB) / CYCLE) * CYCLE;
    const Cycle c{t, radxa.odom(t_fb_gen), t_fb_gen + D_FB};
    const auto [p, e] = scheme(c, 0.0, 0.0);
    pending = {t + D_TX, p, e};
  }
  return radxa.odom(T) - v * T;
}
}  // namespace

TEST(VisionObservation, HeldObservationDoesNotDiverge)
{
  // 採用する方式: 代用中は最後の正常な観測 (0) と、その時刻からの本当の経過時間を送る。
  const Scheme held = [](const Cycle & c, double good_obs, double good_t) {
    const auto [x, y] =
      selectObservationXY(c.odom, 0.0, c.odom, 0.0, good_obs, 0.0, /*vision_stamp_valid=*/true);
    return std::pair{x, c.t_send - good_t};
  };
  for (const double v : {0.0, 0.5, 1.0, 2.0}) {
    // 0.3 秒の代用でも、10 秒続けても、誤差は送信遅延分(5 ms × v)で頭打ち。
    const double short_err = simulate(v, 0.3, held);
    const double long_err = simulate(v, 10.0, held);
    EXPECT_NEAR(0.0, short_err, v * 0.005 + 1e-9) << "v=" << v;
    EXPECT_NEAR(short_err, long_err, 1e-9) << "v=" << v;
  }
}

TEST(VisionObservation, SendingOdomWithGrowingElapsedRunsAway)
{
  // 修正前の挙動（再発防止の記録）: odom を観測として、観測時刻からの経過時間と一緒に送る。
  const Scheme old_bug = [](const Cycle & c, double, double good_t) {
    return std::pair{c.odom, c.t_send - good_t};
  };
  // 1 m/s、0.3 秒で数 m 発散する。
  EXPECT_GT(std::abs(simulate(1.0, 0.3, old_bug)), 1.0);
}

TEST(VisionObservation, RefreshingStampWithOdomLagsAndDrifts)
{
  // 選ばなかった案: odom を観測として、feedback の受信時刻からの経過時間と送る。
  // フィードバック・送信の遅れ分が 1 周期ごとに失われ、誤差が時間に比例して増える。
  const Scheme refresh = [](const Cycle & c, double, double) {
    return std::pair{c.odom, c.t_send - c.t_feedback_recv};
  };
  const double e_short = std::abs(simulate(1.0, 0.15, refresh));
  const double e_300 = std::abs(simulate(1.0, 0.3, refresh));
  EXPECT_GT(e_300, 0.05);
  EXPECT_GT(e_300, 1.5 * e_short);
}
}  // namespace crane::vision_observation
