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
  // 機体が 4WS（Atlas）か。機種別の有効項目は specs/common/feedback_packet.md を参照。
  bool is_4ws{false};
  // ビジョンの最終更新からの経過 [s]。
  double vision_age_sec{0.0};
  // feedback を受信してからの経過と、その鮮度の上限 [ms]（available_feedback の判定と同じ値）。
  double feedback_age_ms{0.0};
  double feedback_stale_timeout_ms{0.0};
  // feedback の odom 位置 [m]（フィールド座標）。無効なとき Radxa は NaN を送る。
  double odom_x{std::nan("")};
  double odom_y{std::nan("")};
  // 最後の正常なビジョン位置 [m]（外挿の据え置き位置を含む）。代用開始の検証に使う。
  double last_good_x{std::nan("")};
  double last_good_y{std::nan("")};
  // すでに代用中か。代用中は odom が最後の正常位置から走行分だけ離れるのが正常なので、検証しない。
  bool fallback_active{false};
};

// ビジョンの保持時間（robot_vision_hold_sec）を超えて途切れたロボットに対し、
// 位置を odom で置き換えて利用可能のままにしてよいか。
// - fallback_sec が 0 以下なら無効（既存の挙動のまま）
// - 4WS 以外、feedback が古い、odom が非有限、経過が負または fallback_sec 超過のときは使わない
// - max_jump_m が 0 より大きいとき、代用の開始時（fallback_active でない）に、
//   odom と最後の正常位置の距離が max_jump_m を超えるなら使わない（odom が壊れている疑い）。
//   0 以下で検証なし（既定）。
//   上限の目安は「最大速度 × 代用開始までの経過」: Radxa の odom は最後の観測 + 経過時間分の移動量
//   なので、正常なら距離はその走行距離に収まる。例: 2.5 m/s × 0.15 s（保持時間）= 0.38 m。
//   小さすぎると、正常な高速走行でも代用が止まる。この検証は odom の大きな破損を弾くための保険で、
//   数 cm〜20 cm の起点のずれは検知できない。外挿フレームを採った直後に odom の起点が壊れる問題は、
//   TrackerStaleDetector が外挿フレームを据え置き、起点が最後の正常観測になることで防ぐ。
//   最後の正常位置が非有限なら検証できないので使わない。
inline auto canUseOdomFallback(
  const RobotOdomFallbackInput & in, double fallback_sec, double max_jump_m = 0.0) -> bool
{
  if (!(fallback_sec > 0.0)) return false;
  if (!in.is_4ws) return false;
  if (!(in.feedback_age_ms >= 0.0) || in.feedback_age_ms > in.feedback_stale_timeout_ms) {
    return false;
  }
  if (!std::isfinite(in.odom_x) || !std::isfinite(in.odom_y)) return false;
  if (!(in.vision_age_sec >= 0.0 && in.vision_age_sec <= fallback_sec)) return false;
  if (max_jump_m > 0.0 && !in.fallback_active) {
    if (!std::isfinite(in.last_good_x) || !std::isfinite(in.last_good_y)) return false;
    if (std::hypot(in.odom_x - in.last_good_x, in.odom_y - in.last_good_y) > max_jump_m) {
      return false;
    }
  }
  return true;
}
}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__ROBOT_ODOM_FALLBACK_HPP_
