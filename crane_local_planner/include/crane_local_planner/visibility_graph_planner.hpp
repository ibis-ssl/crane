// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_LOCAL_PLANNER__VISIBILITY_GRAPH_PLANNER_HPP_
#define CRANE_LOCAL_PLANNER__VISIBILITY_GRAPH_PLANNER_HPP_

#include <array>
#include <chrono>
#include <vector>

#include "planner_base.hpp"
#include "visibility_graph.hpp"

namespace crane
{

class VisibilityGraphPlanner : public LocalPlannerBase
{
public:
  explicit VisibilityGraphPlanner(rclcpp::Node & node);
  auto calculateRobotCommand(const crane_msgs::msg::RobotCommands & msg, double theta_offset)
    -> crane_msgs::msg::RobotCommands override;

private:
  struct RobotPathState
  {
    std::vector<Point> path;
    Point goal = Point::Zero();
    bool valid = false;
    // 前周期に移動ロボットからの退避を出したか。退避判定のヒステリシスに使う
    bool escaping = false;
    std::chrono::steady_clock::time_point next_full_replan{};
    std::vector<Point> last_sent_intermediate_vertices;
    uint8_t path_generation = 0;
    // 直近の selectPath が返した経路の頂点 1 が、保持経路の射影点（本物の頂点ではない）か
    bool leading_projection = false;
  };
  /**
  * @brief 障害物を構築する
  *
  * @param robot_id 経路計画対象のロボットid
  * @param command 移動先の指令値
  * @return std::vector<visibility_graph::Obstacle> 構築した障害物
  */
  [[nodiscard]] auto buildObstacles(uint8_t robot_id, const crane_msgs::msg::RobotCommand & command)
    const -> std::vector<visibility_graph::Obstacle>;

  /**
  * @brief 再利用可能性などを考慮して経路を選択する
  *
  * @param robot_id 経路計画対象のロボットid
  * @param current 現在位置
  * @param goal 目標位置
  * @param obstacles 障害物
  * @return std::vector<Point> 選択された経路
  */
  [[nodiscard]] auto selectPath(
    uint8_t robot_id, const Point & current, const Point & planning_pos, const Point & goal,
    const std::vector<visibility_graph::Obstacle> & obstacles) -> std::vector<Point>;

  /**
   * @brief 単一ロボットの経路計画を行う
   *
   * @param command 移動先の指令値
   * @return crane_msgs::msg::RobotCommand 経路計画結果の移動先
   */
  [[nodiscard]] auto planSingleRobot(const crane_msgs::msg::RobotCommand & command)
    -> crane_msgs::msg::RobotCommand;

  /// 敵への接近速度の制限を、速度上限の 1 つとして指令に登録する
  /// @param direction 機体に実際に向かわせる向き（現在位置からサブゴールへ）
  /// @param max_velocity ほかの制限を反映した速度上限
  /// @param deceleration 見込める減速度
  auto addCrashAvoidanceFactor(
    crane_msgs::msg::RobotCommand & command, const Point & current, const Vector2 & direction,
    double max_velocity, double deceleration) const -> void;

  /// ペナルティエリアの手前で止まれる速度を、速度上限の 1 つとして指令に登録する
  auto addPenaltyAreaApproachFactor(
    crane_msgs::msg::RobotCommand & command, const Point & current, double deceleration) const
    -> void;

  /// 避けるべきペナルティエリア（余白を含む）。避けなくてよい状況では空
  [[nodiscard]] auto penaltyAreasToAvoid(const crane_msgs::msg::RobotCommand & command) const
    -> std::vector<Box>;

  visibility_graph::VisibilityGraph visibility_graph_;
  std::array<RobotPathState, 20> path_states_;

  double max_velocity_ = 5.0;
  double stop_state_max_velocity_ = 1.0;
  double prediction_horizon_ = 0.5;
  double safety_margin_ = 0.03;
  double lookahead_distance_ = 0.30;
  // 先読み点が不可視で中継点へフォールバックするときの、中継点までの最小弧長 [m]
  double min_subgoal_distance_ = 0.05;
  // 退避中に退避を解除するために必要な障害物外側への余裕 [m]
  double escape_release_margin_ = 0.03;
  // 退避先を障害物境界からどれだけ外側に置くか [m]。escape_release_margin_ より
  // ロボット側の到達許容誤差（CM4 は 0.01）ぶん以上大きくしないと退避が固着する
  double escape_clearance_ = 0.06;
  double replan_cross_track_distance_ = 0.50;
  double route_switch_improvement_ratio_ = 0.10;
  double goal_change_threshold_ = 0.05;
  double full_replan_interval_ = 0.5;
  double field_boundary_offset_ = 0.2;
  // 指令してから減速が始まるまでの遅れの見込み [s]。0 で接近速度の制限を無効にする。
  // 8番機の制動の遅れの実測は 0.21〜0.27 s
  double penalty_area_reaction_time_ = 0.3;
  visibility_graph::CrashAvoidanceConfig crash_avoidance_;
  // 経路の刈り込みと頂点の切替に使う自機位置を、world model の遅れの設定（観測 + 作動）だけ進めるか
  bool enable_latency_compensation_ = false;
  double lateral_acceleration_ = 1.3;
  double corner_tolerance_ = 0.10;
  bool enable_corner_speed_limit_ = true;
  bool enable_path_packets_ = true;
};

}  // namespace crane

#endif  // CRANE_LOCAL_PLANNER__VISIBILITY_GRAPH_PLANNER_HPP_
