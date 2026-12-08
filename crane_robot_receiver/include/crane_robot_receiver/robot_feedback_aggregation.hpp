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
#include <optional>
#include <span>

#include "crane_robot_receiver/robot_feedback_protocol.hpp"

namespace crane::robot_receiver
{
inline auto aggregateFeedback(
  std::span<const RobotFeedback> packets, protocol::FeedbackFormat format)
  -> std::optional<RobotFeedback>
{
  if (packets.empty()) {
    return std::nullopt;
  }

  const auto & latest = packets.back();
  RobotFeedback result;

  // 離散値: 最新パケットの値を採用
  result.received_stamp = latest.received_stamp;
  result.counter = latest.counter;
  result.kick_state = latest.kick_state;
  result.error_id = latest.error_id;
  result.error_info = latest.error_info;
  result.error_value = latest.error_value;
  result.ball_sensor = latest.ball_sensor;
  result.values = latest.values;
  std::copy(
    std::begin(latest.ball_detection), std::end(latest.ball_detection),
    std::begin(result.ball_detection));
  std::copy(
    std::begin(latest.temperature), std::end(latest.temperature), std::begin(result.temperature));

  // 連続値: 算術平均
  const double n = static_cast<double>(packets.size());
  // 角度は算術平均してはならない。実機の yaw_deg は ICM20602_normAngle() で
  // [-180, 180) に折り返されて送られてくるため、179.9 と -179.9 の算術平均は
  // 0 になるが、正しい平均は 180 である（真値と 180 度ずれる）。
  // 単位ベクトルの平均から atan2 で戻す円周平均を使う。
  // diff_angle も実機側で yaw_deg - vision_theta の生の差として送られ、
  // 折り返しの影響を受けるため同様に扱う。
  double sum_yaw_sin = 0.0, sum_yaw_cos = 0.0;
  double sum_diff_sin = 0.0, sum_diff_cos = 0.0;
  double sum_motor[4] = {};
  std::array<double, 2> sum_odom = {}, sum_odom_speed = {}, sum_mouse_odom = {}, sum_mouse_vel = {},
                        sum_voltage = {};
  for (const auto & p : packets) {
    const double yaw_rad = p.yaw_angle * M_PI / 180.0;
    sum_yaw_sin += std::sin(yaw_rad);
    sum_yaw_cos += std::cos(yaw_rad);
    const double diff_rad = p.diff_angle * M_PI / 180.0;
    sum_diff_sin += std::sin(diff_rad);
    sum_diff_cos += std::cos(diff_rad);
    for (int i = 0; i < 4; ++i) sum_motor[i] += p.motor_current[i];
    for (int i = 0; i < 2; ++i) {
      sum_odom[i] += p.odom[i];
      sum_odom_speed[i] += p.odom_speed[i];
      sum_mouse_odom[i] += p.mouse_odom[i];
      sum_mouse_vel[i] += p.mouse_vel[i];
      sum_voltage[i] += p.voltage[i];
    }
  }
  // 全ベクトルが打ち消し合う縮退時は atan2(0, 0) = 0 になるが、
  // 単一ロボットの短い窓ではばらつきが小さいため実運用では起きない。
  result.yaw_angle = static_cast<float>(std::atan2(sum_yaw_sin, sum_yaw_cos) * 180.0 / M_PI);
  result.diff_angle = static_cast<float>(std::atan2(sum_diff_sin, sum_diff_cos) * 180.0 / M_PI);
  for (int i = 0; i < 4; ++i) result.motor_current[i] = sum_motor[i] / n;
  for (int i = 0; i < 2; ++i) {
    result.odom[i] = sum_odom[i] / n;
    result.odom_speed[i] = sum_odom_speed[i] / n;
    result.mouse_odom[i] = sum_mouse_odom[i] / n;
    result.mouse_vel[i] = sum_mouse_vel[i] / n;
    result.voltage[i] = sum_voltage[i] / n;
  }

  if (format == protocol::FeedbackFormat::Legacy) {
    const auto is_finite = [](float value) { return std::isfinite(value); };
    if (
      !is_finite(result.yaw_angle) || !is_finite(result.diff_angle) ||
      !is_finite(result.error_value) || !std::ranges::all_of(result.values, is_finite) ||
      !std::ranges::all_of(result.motor_current, is_finite) ||
      !std::ranges::all_of(result.odom, is_finite) ||
      !std::ranges::all_of(result.odom_speed, is_finite) ||
      !std::ranges::all_of(result.mouse_odom, is_finite) ||
      !std::ranges::all_of(result.mouse_vel, is_finite) ||
      !std::ranges::all_of(result.voltage, is_finite)) {
      return std::nullopt;
    }
  }
  return result;
}
}  // namespace crane::robot_receiver

#endif  // CRANE_ROBOT_RECEIVER__ROBOT_FEEDBACK_AGGREGATION_HPP_
