// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SESSIONS__ATTACK_SESSION_HPP_
#define CRANE_SESSIONS__ATTACK_SESSION_HPP_

#include <crane_msg_wrappers/pass_planner.hpp>
#include <crane_msgs/msg/pass_plan.hpp>
#include <crane_robot_skills/attacker.hpp>
#include <crane_robot_skills/free_kicker.hpp>
#include <crane_robot_skills/receive.hpp>
#include <crane_sessions/session_base.hpp>
#include <crane_sessions/skill_assignment_history.hpp>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <utility>
#include <vector>

#include "visibility_control.h"

namespace crane
{
/// ボールを持つロボットと、パスの受け手を動かす。
///
/// シュート・パス・クリアのどれにするか、パスなら誰にどこで渡すかは、ここだけで決める。
/// 確定したパスは、出し手がすぐ蹴れる位置にいない間だけ、より良いパスに選び直せる。
/// それ以外は、蹴るか、getAbortReason() の条件に当てはまるまで変えない。
/// フリーキックも同じ決定を使い、出し手の選び方と蹴り方（FreeKicker）だけが違う。
class AttackSession : public SessionBase
{
public:
  enum class Phase {
    DECIDE,     // ボールへ向かいながら、行動を決める
    COMMITTED,  // パスを確定した。出し手は蹴りに、受け手は受領点へ行く
    KICKED,     // 出し手が蹴った。受け手だけを使い、出し手はほかの役割へ返す
  };

  COMPOSITION_PUBLIC explicit AttackSession(
    WorldModelWrapper::SharedPtr & world_model, rclcpp::Node & node,
    const std::string & name = "attacker_skill");

  auto calculatePositionCommand(const std::vector<RobotIdentifier> & robots)
    -> std::pair<Status, std::vector<crane_msgs::msg::RobotCommand>> override;

  auto getRobotSuitabilityFunc() const
    -> std::function<double(const std::shared_ptr<RobotInfo> &)> override;

  int getDesiredRobotNumber(int max_robots) const override;

  bool needsReallocation() const override;

  void onDeactivated(const crane_msgs::msg::PlaySituation &) override;

  auto getPhase() const -> Phase { return phase_; }

  /// 確定中のパス。DECIDE では STATE_INACTIVE
  auto getPlan() const -> const crane_msgs::msg::PassPlan & { return plan_; }

  /// 最後に終わったパスの結果
  auto getLastResult() const -> const crane_msgs::msg::PassPlan & { return last_result_; }

protected:
  virtual auto now() const -> rclcpp::Time { return clock_->now(); }

  /// ボールを担当しているロボット（-1 はなし）
  int owner_id_ = -1;

private:
  auto isAssigned(int robot_id) const -> bool;
  auto isAvailable(int robot_id) const -> bool;
  auto isFreeKickCommand() const -> bool;
  /// ボールを蹴ってよい状況（INPLAY か、味方のフリーキック）か
  auto canPlay() const -> bool;

  /// フリーキックを蹴り終えていないか。蹴る途中で INPLAY になっても true のまま
  auto isTakingFreeKick() const -> bool { return free_kick_ && free_kick_->skill; }
  /// もう触ったかもしれず、途中でやめられないか
  auto hasStartedFreeKick() const -> bool;
  auto isBallTouchedByOtherRobot(int robot_id) const -> bool;
  auto selectFreeKicker(int excluded_id) const -> int;
  auto loadFreeKickHistory() const -> std::shared_ptr<SkillAssignmentHistory>;
  void updateFreeKick();
  void startFreeKick();
  void endFreeKick(bool launched);
  void recordFreeKick(const crane_msgs::msg::PlaySituation & play_situation);
  void decideFreeKick();

  /// owner_id_ がボールを扱えず、パスを出せない理由。なければ空
  auto getBallLostReason() const -> std::string;

  /// パスを探さない理由。なければ空
  auto getPassBlockedReason() const -> std::string;

  void decide();
  auto findPass() const -> std::optional<PassCandidate>;
  void commit(const PassCandidate & candidate);
  /// 初速・所要時間・スコアの内訳を plan_ に入れる
  void setPlanEvaluation(const PassEvaluation & evaluation);
  void updateCommitted();
  /// 出し手の準備ができていない間に、確定したパスより良いパスがあれば返す
  auto findBetterPass(const PassEvaluation & current) const -> std::optional<PassCandidate>;
  void updateKicked();
  void finish(uint8_t state, const std::string & reason);

  auto isKickCommandRecent() const -> bool;
  auto isPassKicked() const -> bool;
  /// 確定したパスをやめる理由。なければ空
  auto getAbortReason() -> std::string;

  auto runAttacker() -> crane_msgs::msg::RobotCommand;
  auto runFreeKicker() -> crane_msgs::msg::RobotCommand;
  auto runReceiver() -> crane_msgs::msg::RobotCommand;
  void visualizePlan();

  Phase phase_ = Phase::DECIDE;
  skills::AttackAction action_;
  crane_msgs::msg::PassPlan plan_;
  crane_msgs::msg::PassPlan last_result_;
  PassPlannerConfig planner_config_;

  rclcpp::Time phase_started_at_;
  /// パスを出そうとし始めた時刻。選び直しても変えない
  rclcpp::Time pass_attempt_started_at_;
  Vector2 pass_direction_ = Vector2::Zero();  // 蹴ったときの、受領点への向き
  /// 直近の再評価で、確定したパスを今蹴っても成立するか
  bool can_kick_pass_ = false;
  /// 確定したときに見積もった、蹴るまでの時間 [s]
  double kick_lead_time_ = 0.0;
  /// 直近の再評価で、確定したパスを続けられない理由。続けられるなら空
  std::string infeasible_reason_;
  std::optional<rclcpp::Time> last_kick_command_at_;
  // 条件が続いているかを見るための、始まった時刻
  std::optional<rclcpp::Time> ball_lost_since_;
  std::optional<rclcpp::Time> infeasible_since_;
  std::optional<rclcpp::Time> deflected_since_;
  std::optional<rclcpp::Time> pass_disabled_until_;
  std::string last_no_pass_reason_;

  struct FreeKick
  {
    int kicker_id = -1;
    rclcpp::Time started_at;
    /// 開始時の game_events の数。その後のイベントだけで成否を判定する
    std::size_t initial_event_count = 0;
    /// 蹴り終えたら空にする。その後は、ほかのロボットが触るまで kicker_id にボールを触らせない
    std::shared_ptr<skills::FreeKicker> skill;
    bool launched = false;
  };
  std::optional<FreeKick> free_kick_;

  std::shared_ptr<skills::Attacker> attacker_;
  std::shared_ptr<skills::Receive> receiver_;

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<crane_msgs::msg::PassPlan>::SharedPtr plan_pub_;
};
}  // namespace crane
#endif  // CRANE_SESSIONS__ATTACK_SESSION_HPP_
