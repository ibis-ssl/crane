// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_WORLD_MODEL_PUBLISHER__YAW_RESPONSE_LAG_ESTIMATOR_HPP_
#define CRANE_WORLD_MODEL_PUBLISHER__YAW_RESPONSE_LAG_ESTIMATOR_HPP_

#include <crane_msgs/msg/latency_estimation_array.hpp>
#include <crane_msgs/msg/robot_commands.hpp>
#include <crane_msgs/msg/robot_feedback_array.hpp>
#include <crane_msgs/msg/world_model.hpp>
#include <deque>
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <unordered_map>
#include <utility>

namespace crane
{

// 指令した向き（target_theta）と実際の向きの相互相関から、旋回応答の遅れを推定する診断用ノード。
// 値には機体が旋回で追いつくまでの時間が入るので、通信や観測の遅れではない。
// LatencyConfig の設定や制御には使わないこと。
class YawResponseLagEstimator : public rclcpp::Node
{
public:
  explicit YawResponseLagEstimator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  struct LagEstimate
  {
    double lag_ms;  // NaN = 推定できなかった
    double correlation;
    double cmd_stddev;  // 再サンプル後の cmd の標準偏差。点数不足で計算前に打ち切ったときは NaN
  };

  // ノードの状態に依存しない純関数。テストから直接呼ぶために public にしている
  static double interpolate(const std::deque<std::pair<double, double>> & data, double t);
  // 隣り合う点の差が ±π に収まるよう、角度の折り返しを外す
  static std::deque<std::pair<double, double>> unwrap(
    const std::deque<std::pair<double, double>> & data);
  // cmd・obs は角度 [rad]。±π で折り返していてよい
  static LagEstimate estimateLagMs(
    const std::deque<std::pair<double, double>> & cmd,
    const std::deque<std::pair<double, double>> & obs, double max_lag_ms, double resample_dt_ms,
    double min_correlation, double min_cmd_stddev);

private:
  struct RobotBuffer
  {
    std::deque<std::pair<double, double>> cmd;        // (t_sec, target_theta)
    std::deque<std::pair<double, double>> obs_world;  // (t_sec, pose.theta from world_model)
    std::deque<std::pair<double, double>> obs_fb;     // (t_sec, yaw_angle from robot_feedback)
    double ema_world_ms{std::numeric_limits<double>::quiet_NaN()};
    double ema_fb_ms{std::numeric_limits<double>::quiet_NaN()};
  };

  void onRobotCommands(const crane_msgs::msg::RobotCommands::SharedPtr msg);
  void onWorldModel(const crane_msgs::msg::WorldModel::SharedPtr msg);
  void onRobotFeedback(const crane_msgs::msg::RobotFeedbackArray::SharedPtr msg);
  void onEstimationTimer();

  void trimBuffer(std::deque<std::pair<double, double>> & buf, double oldest_t);
  double applyEma(double prev, double next) const;

  rclcpp::Subscription<crane_msgs::msg::RobotCommands>::SharedPtr sub_commands_;
  rclcpp::Subscription<crane_msgs::msg::WorldModel>::SharedPtr sub_world_model_;
  rclcpp::Subscription<crane_msgs::msg::RobotFeedbackArray>::SharedPtr sub_feedback_;
  rclcpp::Publisher<crane_msgs::msg::LatencyEstimationArray>::SharedPtr pub_estimation_;
  rclcpp::TimerBase::SharedPtr estimation_timer_;

  std::unordered_map<uint8_t, RobotBuffer> buffers_;

  double buffer_seconds_{5.0};
  double resample_dt_ms_{10.0};
  double max_lag_ms_{500.0};
  double min_correlation_{0.3};
  double min_cmd_stddev_rad_{0.05};
  double estimation_interval_sec_{1.0};
  double ema_alpha_{0.3};
};

}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__YAW_RESPONSE_LAG_ESTIMATOR_HPP_
