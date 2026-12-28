// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SENDER__VISION_OBSERVATION_HPP_
#define CRANE_SENDER__VISION_OBSERVATION_HPP_

// 機体へ送る「Vision 観測」の選択。ノードに依存しない。
//
// RobotInfo は 2 つの位置を持つ。pose は計画・制御に使う推定、vision は最後の正常な観測。
// 機体（Main・Radxa）は「受け取った観測 + 観測後の移動量（経過時間分）」で現在位置を求めるので、
// 観測でない値を観測として送ると移動量が二重に足される。odom 代用中に pose を送ると、
//   - 観測が odom なのに経過時間も足される（移動量の二重加算）
//   - 送り返した odom がフィードバックの遅れ分だけ古く、1 周期ごとにその分の移動が失われる
// という閉ループになり、位置が発散する。そこで pose がトラッカーの値でないときは vision を送る。
// 経過時間は vision.stamp から計算されるので、観測と経過時間の組は常に整合する。

#include <cmath>
#include <crane_msgs/msg/robot_command.hpp>
#include <crane_msgs/msg/robot_info.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <numbers>

namespace crane::vision_observation
{
// 最後の Vision の検出からこの時間を超えたら止まる [ms]。CM4・G474 の停止判定と同じ値
constexpr int VISION_AGE_LIMIT_MS = 500;

inline auto hasObservation(const crane_msgs::msg::RobotInfo & robot) -> bool
{
  return (robot.vision.stamp.sec != 0 || robot.vision.stamp.nanosec != 0) &&
         std::isfinite(robot.vision.pose.x) && std::isfinite(robot.vision.pose.y) &&
         std::isfinite(robot.vision.pose.theta);
}

// 観測が古くても走り続けてよい odom 代用中か。代用の期限は world model が管理する。
// ほかの出どころ（据え置き・予測など）は位置の根拠が増えていないので、ここに含めない。
inline auto isOdomSubstituted(const crane_msgs::msg::RobotInfo & robot) -> bool
{
  return robot.pose_source == crane_msgs::msg::RobotInfo::POSE_SOURCE_ODOM_FALLBACK &&
         hasObservation(robot);
}

// 機体へ送る観測。pose がトラッカーの値なら指令の current_pose、それ以外は最後の正常な観測。
// 指令の向きは、半面練習モードで目標の向きと一緒に field_coordinate_theta_offset だけ
// 回してある。観測の向きも同じだけ回し、目標と同じ座標で送る。
inline auto selectObservation(
  const crane_msgs::msg::RobotCommand & command, const crane_msgs::msg::RobotInfo & robot)
  -> geometry_msgs::msg::Pose2D
{
  if (
    robot.pose_source == crane_msgs::msg::RobotInfo::POSE_SOURCE_TRACKER ||
    !hasObservation(robot)) {
    return command.current_pose;
  }
  auto observation = robot.vision.pose;
  // vision.pose.theta はトラッカーの値のままで、送信形式の範囲（±π）に収まるとは限らない
  observation.theta = std::remainder(
    observation.theta + command.field_coordinate_theta_offset, 2.0 * std::numbers::pi);
  return observation;
}
}  // namespace crane::vision_observation

#endif  // CRANE_SENDER__VISION_OBSERVATION_HPP_
