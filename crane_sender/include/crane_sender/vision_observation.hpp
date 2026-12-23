// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SENDER__VISION_OBSERVATION_HPP_
#define CRANE_SENDER__VISION_OBSERVATION_HPP_

// Radxa(Orion_CM4 の AtlasOdometry)へ送る「Vision 観測位置」の選択。ROS に依存しない。
//
// Radxa は「受け取った観測位置 + 観測後の移動量（経過時間分）」を odom として返す。
// world_model_publisher が odom 代用（robot_odom_fallback_sec > 0）で制御用の pose を odom に
// 置き換えている間、その pose を観測として送ると、
//   - 観測が odom なのに経過時間も足される（移動量の二重加算）
//   - 送り返した odom がフィードバックの遅れ分だけ古く、1 周期ごとにその分の移動が失われる
// という閉ループになり、位置が発散する。そこで代用中は、world model が残している
// 最後の正常な観測（vision.pose / vision.stamp）をそのまま送る。経過時間は vision.stamp から
// 計算されるので、観測と経過時間の組は常に整合する。
//
// 代用中かどうかは world model の既存フィールドで判定する。通常は pose と vision.pose が
// 同じ値（トラッカー由来）だが、代用中だけ pose が odom になり vision.pose と食い違う。

#include <cmath>
#include <utility>

namespace crane::vision_observation
{
// 最後の Vision の検出からこの時間を超えたら止まる [ms]。CM4・G474 の停止判定と同じ値
constexpr int VISION_AGE_LIMIT_MS = 500;

// 代用中とみなす pose と vision.pose の最小の食い違い [m]。通常は完全に一致する。
constexpr double SUBSTITUTION_MIN_DIFF_M = 1e-4;

inline auto isOdomSubstituted(
  double pose_x, double pose_y, double vision_x, double vision_y, bool vision_stamp_valid) -> bool
{
  if (!vision_stamp_valid) return false;
  if (
    !std::isfinite(pose_x) || !std::isfinite(pose_y) || !std::isfinite(vision_x) ||
    !std::isfinite(vision_y)) {
    return false;
  }
  return std::hypot(pose_x - vision_x, pose_y - vision_y) > SUBSTITUTION_MIN_DIFF_M;
}

// Radxa へ送る観測位置 (x, y)。代用中は最後の正常な観測、それ以外は指令の current_pose。
inline auto selectObservationXY(
  double command_x, double command_y, double pose_x, double pose_y, double vision_x,
  double vision_y, bool vision_stamp_valid) -> std::pair<double, double>
{
  if (isOdomSubstituted(pose_x, pose_y, vision_x, vision_y, vision_stamp_valid)) {
    return {vision_x, vision_y};
  }
  return {command_x, command_y};
}
}  // namespace crane::vision_observation

#endif  // CRANE_SENDER__VISION_OBSERVATION_HPP_
