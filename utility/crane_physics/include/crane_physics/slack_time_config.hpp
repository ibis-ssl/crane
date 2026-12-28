// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_PHYSICS__SLACK_TIME_CONFIG_HPP_
#define CRANE_PHYSICS__SLACK_TIME_CONFIG_HPP_

#include <crane_msgs/msg/slack_time_config.hpp>
#include <crane_physics/robot_motion_profile.hpp>
#include <crane_utils/parameter.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace crane
{

/**
 * @brief slack時間計算の設定を一元管理する構造体
 *
 * この構造体は、ロボットがボールに到達できるか（slack時間）を計算する際に
 * 使用される全てのパラメータを保持します。
 *
 * slack時間の定義:
 *   slack時間 = ボールがある地点に到達する時間 - ロボットがその地点に到達する時間
 *   - 正の値: ロボットが間に合う（余裕がある）
 *   - 負の値: ロボットが間に合わない
 */
struct SlackTimeConfig
{
  // ===== ロボット物理パラメータ =====

  /// @brief ロボットの最大加速度 [m/s^2]
  /// @details slack時間計算で仮定する台形速度プロファイルの加速度
  double robot_max_acceleration = motion_profiles::FRIEND_INTERCEPT.max_acceleration;

  /// @brief ロボットの最大速度 [m/s]
  /// @details slack時間計算で仮定する台形速度プロファイルの最大速度
  double robot_max_velocity = motion_profiles::FRIEND_INTERCEPT.max_velocity;

  // ===== slack時間計算パラメータ =====

  /// @brief 予測時間範囲 [s]
  /// @details ボール軌道をどこまで先まで予測するか
  double time_horizon = 3.0;

  /// @brief 時間刻み [s]
  /// @details ボール軌道をサンプリングする時間間隔
  double time_step = 0.1;

  /// @brief slack時間オフセット [s]
  /// @details 計算されたslack時間に加算する安全マージン
  /// 正の値を設定すると、より早めに動き始める
  double slack_time_offset = 0.5;

  /// @brief 距離ホライズン [m]
  /// @details この距離以内のボール軌道のみを評価対象とする
  /// SSLフィールドサイズ（約12m×9m）を考慮した現実的な値
  double distance_horizon = 15.0;

  /// @brief 速度判定閾値 [m/s]
  /// @details ボール速度がこの値以下の場合、静止していると判定
  double velocity_epsilon = 0.2;

  /// @brief 追い越し迂回半径 [m]
  /// @details ボール後方からアプローチ時の迂回経路のオフセット基準半径
  /// alignment=1（真後ろ）の場合にこの値のオフセットが最大になる
  double circling_radius = 0.15;

  /**
   * @brief ROS2ノードからパラメータを読み込む
   *
   * @param node ROS2ノード
   * @param prefix パラメータ名のプレフィックス（例: "slack."）
   * @return SlackTimeConfig 読み込んだ設定
   *
   * @details パラメータが存在しない場合はデフォルト値を使用します。
   */
  static SlackTimeConfig fromNode(rclcpp::Node & node, const std::string & prefix = "slack.")
  {
    SlackTimeConfig config;

    crane::get_or_declare_parameter(
      node, prefix + "robot_max_acceleration", config.robot_max_acceleration);
    crane::get_or_declare_parameter(node, prefix + "robot_max_velocity", config.robot_max_velocity);
    crane::get_or_declare_parameter(node, prefix + "time_horizon", config.time_horizon);
    crane::get_or_declare_parameter(node, prefix + "time_step", config.time_step);
    crane::get_or_declare_parameter(node, prefix + "slack_time_offset", config.slack_time_offset);
    crane::get_or_declare_parameter(node, prefix + "distance_horizon", config.distance_horizon);
    crane::get_or_declare_parameter(node, prefix + "velocity_epsilon", config.velocity_epsilon);
    crane::get_or_declare_parameter(node, prefix + "circling_radius", config.circling_radius);

    return config;
  }

  [[nodiscard]] auto toMsg() const -> crane_msgs::msg::SlackTimeConfig
  {
    crane_msgs::msg::SlackTimeConfig msg;
    msg.robot_max_acceleration = robot_max_acceleration;
    msg.robot_max_velocity = robot_max_velocity;
    msg.time_horizon = time_horizon;
    msg.time_step = time_step;
    msg.slack_time_offset = slack_time_offset;
    msg.distance_horizon = distance_horizon;
    msg.velocity_epsilon = velocity_epsilon;
    msg.circling_radius = circling_radius;
    return msg;
  }

  /**
   * @brief メッセージの値で上書きする
   *
   * @return 上書きしたら true。未設定のメッセージ（ゼロ初期化）なら何もせず false
   *
   * @details 加速度・最高速度・時間刻みが 0 以下だと到達時間や軌道の評価が成り立たないので、
   *          未設定とみなして手元の値を保つ。
   */
  auto updateFromMsg(const crane_msgs::msg::SlackTimeConfig & msg) -> bool
  {
    if (
      msg.robot_max_acceleration <= 0.0 || msg.robot_max_velocity <= 0.0 || msg.time_step <= 0.0) {
      return false;
    }
    robot_max_acceleration = msg.robot_max_acceleration;
    robot_max_velocity = msg.robot_max_velocity;
    time_horizon = msg.time_horizon;
    time_step = msg.time_step;
    slack_time_offset = msg.slack_time_offset;
    distance_horizon = msg.distance_horizon;
    velocity_epsilon = msg.velocity_epsilon;
    circling_radius = msg.circling_radius;
    return true;
  }
};

}  // namespace crane

#endif  // CRANE_PHYSICS__SLACK_TIME_CONFIG_HPP_
