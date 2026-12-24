// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SENDER__STALE_VISION_LIMIT_HPP_
#define CRANE_SENDER__STALE_VISION_LIMIT_HPP_

// 古い位置のまま高速に走らないための、速度上限の段階的な引き下げ。ROS に依存しない純関数。
//
// 背景: ビジョンの撮影フレームが 0.3〜0.8 s 途切れることがある。この間、機体は最後の正常な観測
// （または odom 代用）の位置を基準に指令を受け続ける。位置の誤差は「速度 × 古さ」で増え、
// 2 m/s で 0.3 s なら 0.6 m になる。そこで、最後の正常観測からの経過が長いほど速度上限を下げる。
//
// 経過 e [ms] に対し、start 以下は上限そのまま、full 以上は min_speed、その間は線形に補間する。
// 下限をゼロにしないのは、ゼロだと Main が停止を要求して待機に落ち、復帰に時間がかかるため。
// start_ms が 0 以下なら無効（上限をそのまま返す）。

#include <algorithm>
#include <cmath>

namespace crane::stale_vision_limit
{
struct Config
{
  // 引き下げを始める経過 [ms]。0 以下で無効。
  double start_ms{0.0};
  // 下限速度に達する経過 [ms]。start_ms 以下なら start_ms で一気に下限へ落とす。
  double full_ms{0.0};
  // 下限速度 [m/s]。元の上限より大きいときは元の上限を使う（引き上げはしない）。
  double min_speed{0.0};
};

// 速度上限に掛ける倍率（0..1）。無効なときは 1.0。経過が非有限なら安全側の下限。
inline auto scale(double elapsed_ms, double base_limit, const Config & config) -> double
{
  if (!(config.start_ms > 0.0)) return 1.0;
  if (!(base_limit > 0.0) || !std::isfinite(base_limit)) return 1.0;
  const double floor_speed = std::min(std::max(config.min_speed, 0.0), base_limit);
  const double floor_scale = floor_speed / base_limit;
  // 経過が不明（非有限）なら安全側（下限）に倒す
  if (!std::isfinite(elapsed_ms)) return floor_scale;
  if (elapsed_ms <= config.start_ms) return 1.0;
  if (!(config.full_ms > config.start_ms) || elapsed_ms >= config.full_ms) return floor_scale;
  const double t = (elapsed_ms - config.start_ms) / (config.full_ms - config.start_ms);
  return 1.0 + (floor_scale - 1.0) * t;
}

// 引き下げ後の速度上限 [m/s]。
inline auto limit(double elapsed_ms, double base_limit, const Config & config) -> double
{
  return base_limit * scale(elapsed_ms, base_limit, config);
}
}  // namespace crane::stale_vision_limit

#endif  // CRANE_SENDER__STALE_VISION_LIMIT_HPP_
