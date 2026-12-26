// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SESSIONS__KICK_BENCH_SESSION_HPP_
#define CRANE_SESSIONS__KICK_BENCH_SESSION_HPP_

#include <crane_geometry/boost_geometry.hpp>
#include <crane_msg_wrappers/position_command_wrapper.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_msgs/msg/ball_info.hpp>
#include <crane_msgs/msg/robot_command.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <crane_sessions/session_base.hpp>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "visibility_control.h"

namespace crane
{
// 1 試行の条件。角度は rad
struct KickBenchTrial
{
  std::string label;
  Point ball{0.0, 0.0};
  Point ball_velocity{0.0, 0.0};
  double kick_angle = 0.0;  // フィールド座標でのキック方向
  Point robot{0.0, 0.0};    // 機体の開始位置
  double robot_theta = 0.0;
  double duration_sec = 4.0;
};

struct KickBenchScenario
{
  std::string skill;  // "kick"、"kick_old"、"line_kick" のいずれか
  std::map<std::string, std::variant<double, bool>> params;
  double max_velocity = 0.5;
  double max_acceleration = 3.0;
  int repeat = 1;
  // 実ボールを使う。試行の前に、機体が自分で球を ball の位置へ戻す（ドリブラーを使う）
  bool real_ball = false;
  // 実ボールのときに指令する、キックの目標の速さの上限 [m/s]。0 なら蹴らない
  double max_target_kick_speed = 0.0;
  std::vector<KickBenchTrial> trials;
};

struct KickBenchConfig
{
  uint8_t robot_id = 0;
  // 機体の中心がこの範囲を出たら試行を中止する。目標もこの内側に制限する
  Box bounds{Point(-1.02, -0.72), Point(1.02, 0.72)};
  // 実ボールを取りに行ってよい範囲。球か機体がこの外に出たら止まり、launch をやり直すまで動かない
  Box placement_bounds{Point(-1.02, -0.72), Point(1.02, 0.72)};
  // 実ボールは、機体の向きの延長がこの線分（x、|y| の上限）を通るときだけ蹴る
  double kick_exit_x = 0.0;
  double kick_exit_half_y = 0.0;
  std::map<std::string, KickBenchScenario> scenarios;
};

// YAML を読む。書式は config/kick_bench.yaml を参照。誤りがあれば例外を投げる
COMPOSITION_PUBLIC auto loadKickBenchConfig(const std::string & path) -> KickBenchConfig;

// 仮想ボールか実ボールに対する回り込みを、条件を変えて繰り返す実機試験。
// 仮想ボールは /virtual_ball/state へ送り、
// world model（launch の virtual_ball:=true）から受け取る。
// 試行の区切りは /kick_bench/status に JSON で出し、scenario_test/measure_kick_bench.py が読む。
class KickBenchSession : public SessionBase
{
public:
  enum class Phase { IDLE, PLACE, MOVE, RUN, REST, FINISHED };

  COMPOSITION_PUBLIC explicit KickBenchSession(
    WorldModelWrapper::SharedPtr & world_model, rclcpp::Node & node);

  auto getRobotSuitabilityFunc() const
    -> std::function<double(const std::shared_ptr<RobotInfo> &)> override
  {
    return [id = config_.robot_id](const std::shared_ptr<RobotInfo> & robot) {
      return robot->id == id ? 0.0 : 1000.0;
    };
  }

  COMPOSITION_PUBLIC std::pair<Status, std::vector<crane_msgs::msg::RobotCommand>>
  calculatePositionCommand(const std::vector<RobotIdentifier> & robots) override;

  auto phase() const -> Phase { return phase_; }

private:
  // シナリオの trial_index 番目の試行から始める
  auto select(const std::string & name, size_t trial_index) -> void;
  auto enter(Phase phase, double now) -> void;
  auto startSkill() -> bool;
  auto runSkill(double now) -> crane_msgs::msg::RobotCommand;
  auto moveToStart() -> crane_msgs::msg::RobotCommand;
  // 実ボールを試行の位置へ戻す。戻し終えたら MOVE へ進む
  auto placeBall(double now) -> crane_msgs::msg::RobotCommand;
  // 実ボールを見失うか、球か機体が範囲の外に出たら理由を返す
  auto realBallProblem(double now) -> std::string;
  auto isKickDirectionSafe() const -> bool;
  auto stop() -> crane_msgs::msg::RobotCommand;
  auto finishTrial(const std::string & result, double now) -> void;
  auto publishBall(double now) -> void;
  auto publishStatus(const std::string & event) -> void;
  auto headingStuck(double heading_error, double now) -> bool;
  auto trial() const -> const KickBenchTrial & { return scenario_->trials.at(trial_order_); }

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<crane_msgs::msg::BallInfo>::SharedPtr ball_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr scenario_sub_;

  std::string config_path_;
  KickBenchConfig config_;
  std::string scenario_name_;
  std::optional<KickBenchScenario> scenario_;
  size_t trial_index_ = 0;  // 走行を通した番号
  size_t trial_order_ = 0;  // scenario_->trials の番号
  Phase phase_ = Phase::IDLE;
  double phase_started_at_ = 0.0;
  std::optional<double> settled_since_;
  std::optional<double> touched_at_;  // 機体がボールに最初に触れた時刻
  std::optional<double> ball_seen_at_;
  std::optional<double> ball_gone_at_;  // 球を見失うか、球が範囲の外に出た時刻
  Point start_position_{0.0, 0.0};      // 今の試行の開始位置
  int consecutive_failures_ = 0;
  int clamped_targets_ = 0;
  double best_heading_error_ = 0.0;
  double heading_progress_at_ = 0.0;

  std::shared_ptr<PositionCommandWrapper> command_;
  std::shared_ptr<skills::SkillInterface> skill_;
  std::shared_ptr<skills::SkillInterface> placement_;
  double placement_edge_margin_ = 0.0;
};
}  // namespace crane
#endif  // CRANE_SESSIONS__KICK_BENCH_SESSION_HPP_
