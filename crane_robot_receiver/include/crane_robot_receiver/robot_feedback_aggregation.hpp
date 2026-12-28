// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_RECEIVER__ROBOT_FEEDBACK_AGGREGATION_HPP_
#define CRANE_ROBOT_RECEIVER__ROBOT_FEEDBACK_AGGREGATION_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <span>

#include "crane_robot_receiver/robot_feedback_protocol.hpp"

namespace crane::robot_receiver
{
namespace detail
{
template <typename Getter>
inline auto averageFinite(std::span<const RobotFeedback> packets, Getter && getter) -> float
{
  double sum = 0.0;
  size_t count = 0;
  for (const auto & p : packets) {
    const float value = getter(p);
    if (std::isfinite(value)) {
      sum += static_cast<double>(value);
      ++count;
    }
  }
  if (count == 0) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  return static_cast<float>(sum / static_cast<double>(count));
}

template <typename Getter>
inline auto averageCircularDegreesFinite(std::span<const RobotFeedback> packets, Getter && getter)
  -> float
{
  double sum_sin = 0.0;
  double sum_cos = 0.0;
  size_t count = 0;
  for (const auto & p : packets) {
    const float deg = getter(p);
    if (std::isfinite(deg)) {
      const double rad = static_cast<double>(deg) * M_PI / 180.0;
      sum_sin += std::sin(rad);
      sum_cos += std::cos(rad);
      ++count;
    }
  }
  if (count == 0) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  // 全ベクトルが打ち消し合う縮退時は atan2(0, 0) = 0 になるが、
  // 単一ロボットの短い窓ではばらつきが小さいため実運用では起きない。
  return static_cast<float>(std::atan2(sum_sin, sum_cos) * 180.0 / M_PI);
}
}  // namespace detail

inline auto aggregateFeedback(std::span<const RobotFeedback> packets)
  -> std::optional<RobotFeedback>
{
  if (packets.empty()) {
    return std::nullopt;
  }

  const auto & latest = packets.back();
  RobotFeedback result;

  // 離散値: 最新パケットの値を採用
  result.received_stamp = latest.received_stamp;
  result.machine_type = latest.machine_type;
  result.counter = latest.counter;
  result.kick_state = latest.kick_state;
  result.error_id = latest.error_id;
  result.error_info = latest.error_info;
  result.error_value = latest.error_value;
  result.ball_sensor = latest.ball_sensor;
  result.values = latest.values;
  result.steering_motor_temperature = latest.steering_motor_temperature;
  std::copy(
    std::begin(latest.ball_detection), std::end(latest.ball_detection),
    std::begin(result.ball_detection));
  std::copy(
    std::begin(latest.temperature), std::end(latest.temperature), std::begin(result.temperature));

  // 連続値: 有限値のみを集計し、全パケットで非有限（未取得 NaN 等）の項目・軸は NaN を維持する。
  // 角度は算術平均してはならない。実機の yaw_deg は ICM20602_normAngle() で
  // [-180, 180) に折り返されて送られてくるため、179.9 と -179.9 の算術平均は
  // 0 になるが、正しい平均は 180 である（真値と 180 度ずれる）。
  // 単位ベクトルの平均から atan2 で戻す円周平均を使う。
  // diff_angle も実機側で yaw_deg - vision_theta の生の差として送られ、
  // 折り返しの影響を受けるため同様に扱う。
  result.yaw_angle = detail::averageCircularDegreesFinite(
    packets, [](const RobotFeedback & p) { return p.yaw_angle; });
  result.diff_angle = detail::averageCircularDegreesFinite(
    packets, [](const RobotFeedback & p) { return p.diff_angle; });
  for (int i = 0; i < 4; ++i) {
    result.motor_current[i] =
      detail::averageFinite(packets, [i](const RobotFeedback & p) { return p.motor_current[i]; });
    // steering_angle は ±10π rad の多回転角（0xFFFF の未校正軸は NaN）のため算術平均を使う
    result.steering_angle[i] =
      detail::averageFinite(packets, [i](const RobotFeedback & p) { return p.steering_angle[i]; });
  }
  for (int i = 0; i < 2; ++i) {
    result.odom[i] =
      detail::averageFinite(packets, [i](const RobotFeedback & p) { return p.odom[i]; });
    result.odom_speed[i] =
      detail::averageFinite(packets, [i](const RobotFeedback & p) { return p.odom_speed[i]; });
    result.mouse_odom[i] =
      detail::averageFinite(packets, [i](const RobotFeedback & p) { return p.mouse_odom[i]; });
    result.mouse_vel[i] =
      detail::averageFinite(packets, [i](const RobotFeedback & p) { return p.mouse_vel[i]; });
    result.voltage[i] =
      detail::averageFinite(packets, [i](const RobotFeedback & p) { return p.voltage[i]; });
  }

  return result;
}
}  // namespace crane::robot_receiver

#endif  // CRANE_ROBOT_RECEIVER__ROBOT_FEEDBACK_AGGREGATION_HPP_
