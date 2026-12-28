// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_world_model_publisher/yaw_response_lag_estimator.hpp>
#include <deque>
#include <functional>
#include <utility>

namespace crane
{
namespace
{
using Series = std::deque<std::pair<double, double>>;

constexpr double MAX_LAG_MS = 500.0;
constexpr double RESAMPLE_DT_MS = 10.0;
constexpr double MIN_CORRELATION = 0.3;
constexpr double MIN_CMD_STDDEV = 0.05;

// 周期を持たない信号（チャープ）。周期信号だと ±500 ms の中に相関のピークが複数でき、
// 遅延が一意に決まらない
double chirp(double t) { return 0.8 * std::sin(1.5 * t + 0.6 * t * t); }

// 10 ms 刻みで [0, count) 個の点を並べる
Series sample(const std::function<double(double)> & f, int count)
{
  Series s;
  for (int i = 0; i < count; ++i) {
    const double t = i * 0.01;
    s.emplace_back(t, f(t));
  }
  return s;
}

YawResponseLagEstimator::LagEstimate estimate(
  const Series & cmd, const Series & obs, double min_correlation = MIN_CORRELATION)
{
  return YawResponseLagEstimator::estimateLagMs(
    cmd, obs, MAX_LAG_MS, RESAMPLE_DT_MS, min_correlation, MIN_CMD_STDDEV);
}
}  // namespace

TEST(EstimateLagMs, ObservationDelayedBy100msGivesPositive100ms)
{
  const auto cmd = sample(chirp, 500);
  const auto obs = sample([](double t) { return chirp(t - 0.1); }, 500);
  const auto r = estimate(cmd, obs);
  EXPECT_DOUBLE_EQ(r.lag_ms, 100.0);
  EXPECT_GT(r.correlation, 0.99);
  EXPECT_LE(r.correlation, 1.0 + 1e-12);
}

TEST(EstimateLagMs, ReturnsStddevOfResampledCommand)
{
  const auto cmd = sample(chirp, 500);
  const auto obs = sample([](double t) { return chirp(t - 0.1); }, 500);
  const auto r = estimate(cmd, obs);

  // 期待値は estimateLagMs と同じ 10 ms 刻みの再サンプル点から求める
  // （点数 N は切り捨てなので末尾の点は入らない）
  const int n = static_cast<int>((cmd.back().first - cmd.front().first) / 0.01);
  double mean = 0.0;
  for (int i = 0; i < n; ++i) mean += chirp(i * 0.01);
  mean /= n;
  double var = 0.0;
  for (int i = 0; i < n; ++i) var += std::pow(chirp(i * 0.01) - mean, 2);
  EXPECT_NEAR(r.cmd_stddev, std::sqrt(var / n), 1e-6);
}

TEST(EstimateLagMs, IdenticalSignalsGiveZeroLag)
{
  const auto cmd = sample(chirp, 500);
  const auto r = estimate(cmd, cmd);
  EXPECT_DOUBLE_EQ(r.lag_ms, 0.0);
  EXPECT_GT(r.correlation, 0.99);
  EXPECT_LE(r.correlation, 1.0 + 1e-12);
}

TEST(EstimateLagMs, FewerThan10SamplesIsNotEstimated)
{
  const auto cmd = sample(chirp, 9);
  const auto obs = sample(chirp, 500);
  const auto r = estimate(cmd, obs);
  EXPECT_TRUE(std::isnan(r.lag_ms));
  EXPECT_EQ(r.correlation, 0.0);
  EXPECT_TRUE(std::isnan(r.cmd_stddev));
}

TEST(EstimateLagMs, OverlapShorterThan20ResampledPointsIsNotEstimated)
{
  // 15 点 = 140 ms の重なりは、10 ms 刻みで 20 点に満たない
  const auto cmd = sample(chirp, 15);
  const auto obs = sample(chirp, 500);
  const auto r = estimate(cmd, obs);
  EXPECT_TRUE(std::isnan(r.lag_ms));
  EXPECT_EQ(r.correlation, 0.0);
  EXPECT_TRUE(std::isnan(r.cmd_stddev));
}

TEST(EstimateLagMs, ConstantCommandIsNotEstimated)
{
  const auto cmd = sample([](double) { return 0.3; }, 500);
  const auto obs = sample(chirp, 500);
  const auto r = estimate(cmd, obs);
  EXPECT_TRUE(std::isnan(r.lag_ms));
  EXPECT_EQ(r.correlation, 0.0);
  EXPECT_NEAR(r.cmd_stddev, 0.0, 1e-9);
}

TEST(EstimateLagMs, CorrelationBelowThresholdReturnsNaNLagButKeepsCorrelation)
{
  const auto cmd = sample(chirp, 500);
  const auto obs = sample([](double t) { return chirp(t - 0.1); }, 500);
  // 相関は 1 を超えないので、閾値 1.5 は必ず下回る
  const auto r = estimate(cmd, obs, 1.5);
  EXPECT_TRUE(std::isnan(r.lag_ms));
  EXPECT_GT(r.correlation, 0.99);
}

TEST(EstimateLagMs, WrappedAnglesGiveSameResultAsUnwrapped)
{
  // π を中心に振れるので、±π を何度もまたぐ
  const auto wrap = [](double a) { return std::remainder(a, 2.0 * M_PI); };
  const auto cmd = sample([&](double t) { return wrap(M_PI + chirp(t)); }, 500);
  const auto obs = sample([&](double t) { return wrap(M_PI + chirp(t - 0.1)); }, 500);
  const auto r = estimate(cmd, obs);
  const auto expected =
    estimate(sample(chirp, 500), sample([](double t) { return chirp(t - 0.1); }, 500));
  EXPECT_DOUBLE_EQ(r.lag_ms, 100.0);
  EXPECT_NEAR(r.correlation, expected.correlation, 1e-6);
  EXPECT_NEAR(r.cmd_stddev, expected.cmd_stddev, 1e-6);
}

TEST(EstimateLagMs, ConstantCommandNearPiIsNotEstimated)
{
  // 一定の向きが +π と −π の間で揺れても、動いた指令とはみなさない
  const auto cmd =
    sample([](double t) { return std::sin(100.0 * t) > 0.0 ? M_PI - 0.001 : -M_PI + 0.001; }, 500);
  const auto r = estimate(cmd, sample(chirp, 500));
  EXPECT_TRUE(std::isnan(r.lag_ms));
  EXPECT_LT(r.cmd_stddev, 0.01);
}

TEST(EstimateLagMs, ConstantRateTurnIsNotEstimated)
{
  // 等角速度で回り続けると ±π をまたぐ。折り返しを外した直線同士では、遅れが一意に決まらない
  const auto wrap = [](double a) { return std::remainder(a, 2.0 * M_PI); };
  const auto cmd = sample([&](double t) { return wrap(3.0 * t); }, 500);
  const auto obs = sample([&](double t) { return wrap(3.0 * (t - 0.1)); }, 500);
  EXPECT_TRUE(std::isnan(estimate(cmd, obs).lag_ms));
}

}  // namespace crane
