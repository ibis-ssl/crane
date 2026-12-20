// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_WORLD_MODEL_PUBLISHER__ROBOT_ODOM_FALLBACK_HPP_
#define CRANE_WORLD_MODEL_PUBLISHER__ROBOT_ODOM_FALLBACK_HPP_

#include <cmath>

namespace crane
{
// ビジョンが途切れたロボットの位置を、feedback の odom で代用してよいかの判定入力。
// ROS に依存しないので、判定だけを単体テストできる。
struct RobotOdomFallbackInput
{
  // 機体が 4WS（Atlas）か。Radxa(Orion_CM4) が odom を出すのは 4WS のみ。
  bool is_4ws{false};
  // ビジョンの最終更新からの経過 [s]。
  double vision_age_sec{0.0};
  // feedback を受信してからの経過と、その鮮度の上限 [ms]（available_feedback の判定と同じ値）。
  double feedback_age_ms{0.0};
  double feedback_stale_timeout_ms{0.0};
  // feedback の odom 位置 [m]（フィールド座標）。無効なとき Radxa は NaN を送る。
  double odom_x{std::nan("")};
  double odom_y{std::nan("")};
};

// ビジョンの保持時間（robot_vision_hold_sec）を超えて途切れたロボットに対し、
// 位置を odom で置き換えて利用可能のままにしてよいか。
// - fallback_sec が 0 以下なら無効（既存の挙動のまま）
// - 4WS 以外、feedback が古い、odom が非有限、経過が負または fallback_sec 超過のときは使わない
inline auto canUseOdomFallback(const RobotOdomFallbackInput & in, double fallback_sec) -> bool
{
  if (!(fallback_sec > 0.0)) return false;
  if (!in.is_4ws) return false;
  if (!(in.feedback_age_ms >= 0.0) || in.feedback_age_ms > in.feedback_stale_timeout_ms) {
    return false;
  }
  if (!std::isfinite(in.odom_x) || !std::isfinite(in.odom_y)) return false;
  return in.vision_age_sec >= 0.0 && in.vision_age_sec <= fallback_sec;
}
}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__ROBOT_ODOM_FALLBACK_HPP_
