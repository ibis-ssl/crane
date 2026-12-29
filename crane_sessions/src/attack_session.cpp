// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_sessions/attack_session.hpp>
#include <crane_sessions/rotation_suitability.hpp>
#include <crane_utils/package.hpp>
#include <filesystem>
#include <format>
#include <limits>
#include <robocup_ssl_msgs/msg/game_event_type.hpp>
#include <robocup_ssl_msgs/msg/team.hpp>

namespace crane
{
namespace
{
using Plan = crane_msgs::msg::PassPlan;

// ボールの中心がこの距離より近ければ、動いていても運んでいるとみなす [m]
constexpr double CARRY_DISTANCE = 0.25;
constexpr double MOVING_BALL_SPEED = 0.5;  // [m/s]

// ほかの味方が、担当よりこれだけ近ければ、担当はボールを失ったとみなす [m]
constexpr double FRIEND_CLOSER_MARGIN = 0.5;
// 敵がこの距離より近く、担当が離れていれば、敵がボールを持ったとみなす [m]
constexpr double ENEMY_HOLD_DISTANCE = 0.2;

// 確定を取り消すまでに、条件が続くべき時間 [s]
constexpr double BALL_LOST_DURATION = 0.15;
constexpr double INFEASIBLE_DURATION = 0.3;
// 確定後に使う、採用時より緩い基準
constexpr double KEEP_SCORE_RATIO = 0.6;
constexpr double KEEP_TIME_TOLERANCE = 0.3;  // [s]
// 見込んだ時間のうちは、今は蹴れなくても、このスコアまでは蹴れるようになるのを待つ
constexpr double WAIT_SCORE_RATIO = 0.3;

// 蹴るまでの時間がこれより長い間は、パスを選び直せる [s]。ボールの後ろまで約 0.1 m に当たる
constexpr double READY_LEAD_TIME = 0.7;
// 選び直すのに要る、スコアの比。小さいと受け手の行き先が揺れる
constexpr double REPLAN_SCORE_RATIO = 1.3;
// 対戦では、これらがないと 0.1 秒ほどで選び直しを繰り返し、受け手が入れ替わり続けた
constexpr double MIN_PLAN_DURATION = 0.2;           // 選び直すまでに、確定を保つ時間 [s]
constexpr double REPLAN_INFEASIBLE_DURATION = 0.1;  // 不成立を外れ値とみなさない時間 [s]

constexpr double COMMIT_TIMEOUT = 5.0;  // [s]
// FreeKicker の回り込み（最大 6 秒）と静止（1 秒）が 1 回分収まる長さ [s]。
// 蹴り始めた後は時間切れにしないので、キックの 3 秒は含めない
constexpr double FREE_KICK_TIMEOUT = 8.0;
// 蹴れない・割り当てられないパスを、すぐ選び直さないようにする時間 [s]
constexpr double PASS_DISABLE_DURATION = 1.0;

// 自分が出したキック指令から、この時間内にボールが離れれば、そのキックとみなす [s]
constexpr double KICK_COMMAND_VALID_DURATION = 0.5;
constexpr double KICKED_BALL_DISTANCE = 0.2;   // [m]
constexpr double KICK_DIRECTION_ERROR = 0.35;  // [rad]
constexpr double OTHER_KICK_DISTANCE = 0.5;    // [m]

constexpr double RECEIVED_BALL_DISTANCE = 0.15;  // [m]
constexpr double STOPPED_BALL_SPEED = 0.3;       // [m/s]
constexpr double DEFLECTION_ANGLE = 0.8;         // [rad]
constexpr double DEFLECTED_DURATION = 0.1;       // [s]
constexpr double RECEIVE_TIMEOUT_MARGIN = 1.0;   // ボールの到達予定からの猶予 [s]

// 割当のコスト。小さいほど優先される
constexpr double KICKER_COST = -200.0;
constexpr double RECEIVER_COST = -100.0;
constexpr double HOLDER_COST = -10.0;
// 二度触りを防ぐため、フリーキックを蹴ったロボットを選ばせない
constexpr double RESTING_FREE_KICKER_COST = 100.0;
// 割当の継続ボーナス（1.5 m）より大きくして、推薦された担当への切り替えを妨げない
constexpr double NOT_RECOMMENDED_COST = 2.0;

// フリーキックは相手が構えているので、通常プレーより広く開いたときだけ狙う
constexpr double FREE_KICK_SHOOT_ANGLE = deg2rad(6.0);
constexpr double FREE_KICK_MAX_CHIP_DISTANCE = 6.0;  // [m]

/// condition が続いた時間 [s] を返す
auto updateDuration(std::optional<rclcpp::Time> & since, bool condition, const rclcpp::Time & now)
  -> double
{
  if (!condition) {
    since.reset();
    return 0.0;
  }
  if (!since) {
    since = now;
  }
  return (now - *since).seconds();
}

auto getReceivePoint(const Plan & plan) -> Point
{
  return Point(plan.receive_point.x, plan.receive_point.y);
}

/// first_index 以降に、味方のフリーキックの失敗を示すイベントがあるか
auto hasFreeKickFailure(
  const std::vector<robocup_ssl_msgs::msg::GameEvent> & events, std::size_t first_index,
  bool is_yellow) -> bool
{
  using Type = robocup_ssl_msgs::msg::GameEventType;
  const int our_team =
    is_yellow ? robocup_ssl_msgs::msg::Team::YELLOW : robocup_ssl_msgs::msg::Team::BLUE;
  for (std::size_t i = first_index; i < events.size(); ++i) {
    const auto & event = events[i].event;
    switch (events[i].type.value) {
      case Type::NO_PROGRESS_IN_GAME:
        return true;
      case Type::BOT_DRIBBLED_BALL_TOO_FAR:
        if (event.bot_dribbled_ball_too_far.by_team.value == our_team) return true;
        break;
      case Type::ATTACKER_DOUBLE_TOUCHED_BALL:
        if (event.attacker_double_touched_ball.by_team.value == our_team) return true;
        break;
      default:
        break;
    }
  }
  return false;
}
}  // namespace

AttackSession::AttackSession(
  WorldModelWrapper::SharedPtr & world_model, rclcpp::Node & node, const std::string & name)
: SessionBase(name, world_model),
  clock_(node.get_clock()),
  plan_pub_(node.create_publisher<Plan>("/pass_plan", 10))
{
  plan_.kicker_id = -1;
  plan_.receiver_id = -1;
}

auto AttackSession::calculatePositionCommand(const std::vector<RobotIdentifier> & robots)
  -> std::pair<Status, std::vector<crane_msgs::msg::RobotCommand>>
{
  switch (phase_) {
    case Phase::DECIDE:
      break;
    case Phase::COMMITTED:
      updateCommitted();
      break;
    case Phase::KICKED:
      updateKicked();
      break;
  }

  updateFreeKick();

  if (phase_ == Phase::DECIDE && !robots.empty()) {
    if (isTakingFreeKick()) {
      owner_id_ = free_kick_->kicker_id;
      decideFreeKick();
    } else {
      if (!isAssigned(owner_id_)) {
        owner_id_ = robots.front().id;
      }
      // フリーキックが始められない間と、蹴ったロボットしかいない間は、ボールに触らせない
      if (isFreeKickCommand() || (free_kick_ && owner_id_ == free_kick_->kicker_id)) {
        owner_id_ = -1;
      } else {
        decide();
      }
    }
  }

  if (phase_ == Phase::DECIDE) {
    world_model->pass_line.reset();
  } else {
    world_model->pass_line = Segment{world_model->ball().pos, getReceivePoint(plan_)};
  }

  std::vector<crane_msgs::msg::RobotCommand> commands;
  for (const auto & robot : robots) {
    if (phase_ != Phase::KICKED && robot.id == owner_id_) {
      commands.push_back(isTakingFreeKick() ? runFreeKicker() : runAttacker());
    } else if (phase_ != Phase::DECIDE && robot.id == plan_.receiver_id) {
      commands.push_back(runReceiver());
    } else {
      // 役目を終えたロボット。次の周期の割り当てで、ほかの役割へ移る
      PositionCommandWrapper command("attack_released", robot.id, world_model);
      command.stopHere();
      commands.push_back(command.getMsg());
    }
  }

  plan_pub_->publish(plan_);
  visualizePlan();
  return {Status::RUNNING, commands};
}

auto AttackSession::isAssigned(int robot_id) const -> bool
{
  return std::ranges::any_of(robots, [&](const auto & robot) { return robot.id == robot_id; });
}

auto AttackSession::isAvailable(int robot_id) const -> bool
{
  const auto ids = world_model->ours().robotsWhere().available().excludeGoalie().getIds();
  return std::ranges::find(ids, robot_id) != ids.end();
}

auto AttackSession::isFreeKickCommand() const -> bool
{
  return world_model->getMsg().play_situation.command.value ==
         crane_msgs::msg::PlaySituation::OUR_DIRECT_FREE;
}

auto AttackSession::canPlay() const -> bool
{
  return isFreeKickCommand() || world_model->getMsg().play_situation.command.value ==
                                  crane_msgs::msg::PlaySituation::INPLAY;
}

auto AttackSession::hasStartedFreeKick() const -> bool
{
  if (!isTakingFreeKick()) {
    return false;
  }
  const auto state = free_kick_->skill->getCurrentState();
  return state == skills::FreeKickerState::KICK || state == skills::FreeKickerState::FINISH;
}

auto AttackSession::isBallTouchedByOtherRobot(int robot_id) const -> bool
{
  // 見失ったボールは最後の位置に残るので、そこを通っただけのロボットを触ったとみなさない
  if (!world_model->ball().detected) {
    return false;
  }
  const Point ball_pos = world_model->ball().pos;
  const auto is_near = [&](const auto & robot) {
    return robot->getDistance(ball_pos) < RECEIVED_BALL_DISTANCE;
  };
  const auto friends = world_model->ours().robotsWhere().available().get();
  return std::ranges::any_of(
           friends, [&](const auto & robot) { return robot->id != robot_id && is_near(robot); }) ||
         std::ranges::any_of(world_model->theirs().robotsWhere().available().get(), is_near);
}

auto AttackSession::selectFreeKicker(int excluded_id) const -> int
{
  const auto cost =
    makeRotationSuitabilityFunc(world_model, loadFreeKickHistory(), RotationSuitabilityConfig{});
  int best_id = -1;
  double best_cost = std::numeric_limits<double>::infinity();
  for (const auto & robot : world_model->ours().robotsWhere().available().excludeGoalie().get()) {
    if (robot->id != excluded_id && cost(robot) < best_cost) {
      best_id = robot->id;
      best_cost = cost(robot);
    }
  }
  // 代わりがいなければ、もう一度同じロボットが蹴る。ボールはまだインプレーになっていない
  return best_id >= 0 || !isAvailable(excluded_id) ? best_id : excluded_id;
}

auto AttackSession::loadFreeKickHistory() const -> std::shared_ptr<SkillAssignmentHistory>
{
  // パラメータは、テストで本物の履歴を書き換えないためのもの
  auto path = std::filesystem::path(getSessionParameter<std::string>("history_file_path", ""));
  if (path.empty()) {
    path = resolve_package_path("crane_session_coordinator", "free_kicker_history.yaml");
    // symlink-install では、リンク先のファイルを更新する
    std::error_code error;
    if (const auto resolved = std::filesystem::weakly_canonical(path, error); !error) {
      path = resolved;
    }
  }
  return std::make_shared<SkillAssignmentHistory>(path);
}

void AttackSession::updateFreeKick()
{
  if (free_kick_ && !free_kick_->skill && isBallTouchedByOtherRobot(free_kick_->kicker_id)) {
    recordFreeKick(world_model->getMsg().play_situation);
  }
  if (phase_ != Phase::DECIDE) {
    return;
  }
  if (isTakingFreeKick()) {
    if (hasStartedFreeKick()) {
      if (free_kick_->skill->getCurrentState() == skills::FreeKickerState::FINISH) {
        endFreeKick(free_kick_->skill->kickActuallyLaunched());
      } else if (
        !canPlay() || !isAvailable(free_kick_->kicker_id) || !isAssigned(free_kick_->kicker_id)) {
        endFreeKick(false);
      }
    } else if (!canPlay() || !isAvailable(free_kick_->kicker_id)) {
      endFreeKick(false);
    } else if (!isFreeKickCommand()) {
      // 蹴り始める前に INPLAY になった。取り合いになるか時間がかかるなら、通常プレーに任せる
      const bool is_ball_lost =
        updateDuration(ball_lost_since_, !getBallLostReason().empty(), now()) >= BALL_LOST_DURATION;
      if (
        is_ball_lost || !isAssigned(free_kick_->kicker_id) ||
        (now() - free_kick_->started_at).seconds() >= FREE_KICK_TIMEOUT) {
        endFreeKick(false);
      }
    }
  }

  // 蹴ってもインプレーにならなければ、別のロボットでやり直す
  if (
    !isTakingFreeKick() && isFreeKickCommand() && !robots.empty() &&
    !world_model->ball().isMoving(MOVING_BALL_SPEED)) {
    startFreeKick();
  }
}

void AttackSession::startFreeKick()
{
  int previous_kicker_id = -1;
  if (free_kick_) {
    previous_kicker_id = free_kick_->kicker_id;
    recordFreeKick(world_model->getMsg().play_situation);
  }
  const int kicker_id = selectFreeKicker(previous_kicker_id);
  if (kicker_id < 0) {
    return;
  }
  free_kick_ = FreeKick{
    .kicker_id = kicker_id,
    .started_at = now(),
    .initial_event_count = world_model->getMsg().play_situation.referee_raw.game_events.size(),
    .skill = std::make_shared<skills::FreeKicker>(static_cast<uint8_t>(kicker_id), world_model)};
  action_ = {};
  ball_lost_since_.reset();
}

void AttackSession::endFreeKick(bool launched)
{
  const bool may_have_touched = hasStartedFreeKick();
  free_kick_->launched = launched;
  free_kick_->skill.reset();
  action_ = {};
  if (!may_have_touched) {
    recordFreeKick(world_model->getMsg().play_situation);
  }
}

void AttackSession::recordFreeKick(const crane_msgs::msg::PlaySituation & play_situation)
{
  const bool success =
    free_kick_->launched && !hasFreeKickFailure(
                              play_situation.referee_raw.game_events,
                              free_kick_->initial_event_count, world_model->isYellow());
  const auto history = loadFreeKickHistory();
  const auto id = static_cast<uint8_t>(free_kick_->kicker_id);
  const bool saved = success ? history->recordSuccess(id) : history->recordFailure(id);
  RCLCPP_INFO(
    rclcpp::get_logger("AttackSession"), "フリーキック終了: robot=%d %s%s", free_kick_->kicker_id,
    success ? "成功" : "失敗", saved ? "" : "（履歴の保存に失敗）");
  free_kick_.reset();
}

void AttackSession::decideFreeKick()
{
  // 割り当て直されるまでの間に、出し手がいないパスを確定しない
  if (!isAssigned(owner_id_)) {
    return;
  }
  auto & skill = *free_kick_->skill;
  // action_ の初期値。まだ決めていないか、パスを中断した後
  const bool is_undecided = action_.type == skills::AttackAction{}.type;
  // 静止してからやり直すと 7 秒近くかかるので、変えるのは回り込みの間だけにする
  if (
    !is_undecided && (skill.getCurrentState() == skills::FreeKickerState::ALIGN ||
                      skill.getCurrentState() == skills::FreeKickerState::KICK)) {
    return;
  }

  const auto log_action = [&](const char * name) {
    RCLCPP_INFO(
      rclcpp::get_logger("AttackSession"), "フリーキック: robot=%d %s 狙い(%.2f, %.2f)", owner_id_,
      name, skill.action.target.x(), skill.action.target.y());
  };
  const Point ball_pos = world_model->ball().pos;
  const double goal_angle_width =
    world_model->getLargestAttackGoalAngleRangeFromPoint(ball_pos).angle_width;
  if (action_.type == skills::AttackActionType::GOAL_KICK) {
    // 狙う向きは変えない。通常プレーでもシュートしない広さまで狭まったら、選び直す
    if (goal_angle_width > skills::GOAL_KICK_ANGLE) {
      return;
    }
  } else if (goal_angle_width > FREE_KICK_SHOOT_ANGLE) {
    const double angle = skills::GoalKick::getBestAngleToShootFromPoint(
      skills::GOAL_KICK_ANGLE, ball_pos, world_model, visualizer);
    action_ = {.type = skills::AttackActionType::GOAL_KICK};
    skill.action = {.target = ball_pos + getNormVec(angle) * 10.0};
    log_action("シュート");
    return;
  }

  if (getPassBlockedReason().empty()) {
    if (const auto candidate = findPass()) {
      pass_attempt_started_at_ = now();
      commit(*candidate);
      return;
    }
  }

  // チップの狙いはボールの位置で変わるので、一度決めたら計算し直さない
  if (action_.type != skills::AttackActionType::MOVE_BALL_TO_OPPONENT_HALF) {
    const Vector2 half_field = world_model->fieldSize() * 0.5;
    const Point target(
      world_model->getAttackSideSign() * half_field.x() * 0.4,
      std::clamp(ball_pos.y(), -half_field.y() * 0.3, half_field.y() * 0.3));
    action_ = {.type = skills::AttackActionType::MOVE_BALL_TO_OPPONENT_HALF};
    skill.action = {
      .target = target,
      .chip_distance = std::clamp((target - ball_pos).norm(), 1.0, FREE_KICK_MAX_CHIP_DISTANCE)};
    log_action("前方へのチップ");
  }
}

auto AttackSession::getBallLostReason() const -> std::string
{
  // 相手は近づけず、出し手は距離によらず決めてあるので、取られることはない
  if (isFreeKickCommand()) {
    return "";
  }
  const auto & ball = world_model->ball();
  const double distance = world_model->getOurRobot(owner_id_)->getDistance(ball.pos);
  if (ball.isMoving(MOVING_BALL_SPEED) && distance > CARRY_DISTANCE) {
    return "BALL_ROLLED_AWAY";
  }
  if (world_model->point_checker.isFriendPenaltyArea(ball.pos, skills::OUR_PENALTY_AREA_MARGIN)) {
    return "BALL_IN_OUR_PENALTY_AREA";
  }
  const auto friends = world_model->ours().robotsWhere().available().excludeGoalie().get();
  if (std::ranges::any_of(friends, [&](const auto & robot) {
        return robot->id != owner_id_ &&
               robot->getDistance(ball.pos) + FRIEND_CLOSER_MARGIN < distance;
      })) {
    return "FRIEND_CLOSER";
  }
  const auto enemies = world_model->theirs().robotsWhere().available().get();
  if (distance > CARRY_DISTANCE && std::ranges::any_of(enemies, [&](const auto & robot) {
        return robot->getDistance(ball.pos) < ENEMY_HOLD_DISTANCE;
      })) {
    return "ENEMY_HAS_BALL";
  }
  return "";
}

auto AttackSession::getPassBlockedReason() const -> std::string
{
  if (!canPlay()) {
    return "NOT_INPLAY";
  }
  if (!world_model->ball().detected) {
    return "BALL_NOT_DETECTED";
  }
  if (!isAvailable(owner_id_)) {
    return "KICKER_UNAVAILABLE";
  }
  if (pass_disabled_until_ && now() < *pass_disabled_until_) {
    return "DISABLED_AFTER_ABORT";
  }
  return getBallLostReason();
}

void AttackSession::decide()
{
  // パスにしなかった理由を残す。計画の探索はここでしか見えない
  const auto log_no_pass = [&](const std::string & reason, double goal_angle_width) {
    if (reason != last_no_pass_reason_) {
      last_no_pass_reason_ = reason;
      RCLCPP_INFO(
        rclcpp::get_logger("AttackSession"), "パスなし: robot=%d %s ゴール可視角=%.1f°", owner_id_,
        reason.c_str(), rad2deg(goal_angle_width));
    }
  };

  const auto & ball = world_model->ball();
  const double goal_angle_width =
    world_model->getLargestAttackGoalAngleRangeFromPoint(ball.pos).angle_width;
  if (skills::shouldShoot(goal_angle_width, action_.type)) {
    log_no_pass("SHOOT", goal_angle_width);
    action_ = {.type = skills::AttackActionType::GOAL_KICK};
    return;
  }

  auto no_pass_reason = getPassBlockedReason();
  if (no_pass_reason.empty()) {
    if (const auto candidate = findPass()) {
      last_no_pass_reason_.clear();
      pass_attempt_started_at_ = now();
      commit(*candidate);
      return;
    }
    no_pass_reason = "NO_CANDIDATE";
  }
  log_no_pass(no_pass_reason, goal_angle_width);

  action_ = {
    .type = skills::chooseFallbackAction(
      goal_angle_width, world_model->getOurRobot(owner_id_)->getDistance(ball.pos),
      std::abs(world_model->getAttackGoalCenter().x() - ball.pos.x()),
      world_model->fieldSize().x())};
}

auto AttackSession::findPass() const -> std::optional<PassCandidate>
{
  const auto can_receive = [&](int id) {
    return !usesCandidateRobots() || candidate_robots_.empty() ||
           std::ranges::find(candidate_robots_, id) != candidate_robots_.end();
  };
  return planPass(*world_model, world_model->ball().pos, owner_id_, can_receive, planner_config_);
}

void AttackSession::commit(const PassCandidate & candidate)
{
  phase_ = Phase::COMMITTED;
  phase_started_at_ = now();
  // 採用の判定は蹴るまでの時間を見込むので、今蹴ってよいかは次の周期に確かめる
  can_kick_pass_ = false;
  last_kick_command_at_.reset();
  ball_lost_since_.reset();
  infeasible_since_.reset();
  deflected_since_.reset();
  infeasible_reason_.clear();
  kick_lead_time_ = candidate.evaluation.kick_lead_time;

  // セッションが作り直されても番号が重ならないようにする
  static uint32_t last_plan_id = 0;
  plan_ = Plan();
  plan_.plan_id = ++last_plan_id;
  plan_.state = Plan::STATE_COMMITTED;
  plan_.kicker_id = owner_id_;
  plan_.receiver_id = candidate.receiver_id;
  plan_.receive_point.x = candidate.receive_point.x();
  plan_.receive_point.y = candidate.receive_point.y();
  setPlanEvaluation(candidate.evaluation);

  action_ = {
    .type = skills::AttackActionType::STANDARD_PASS,
    .pass_target = candidate.receive_point,
    .pass_speed = plan_.kick_speed};
  RCLCPP_INFO(
    rclcpp::get_logger("AttackSession"),
    "パス確定: id=%u %d -> %d 受領点(%.2f, %.2f) スコア%.2f 蹴るまで%.2f秒 敵の余裕%.2f",
    plan_.plan_id, plan_.kicker_id, plan_.receiver_id, plan_.receive_point.x, plan_.receive_point.y,
    plan_.score, kick_lead_time_, plan_.intercept_score);
}

void AttackSession::setPlanEvaluation(const PassEvaluation & evaluation)
{
  const auto & flight = evaluation.flight;
  const auto & rating = evaluation.rating;
  plan_.kick_speed = flight.kick_speed;
  plan_.ball_travel_time = flight.ball_travel_time;
  plan_.receiver_travel_time = flight.receiver_travel_time;
  // 採点の前に不成立とわかった周期は、最後に採点した値を残す
  if (!evaluation.feasible) {
    return;
  }
  plan_.score = rating.score;
  plan_.distance_factor = rating.distance_factor;
  plan_.goal_angle_bonus = rating.goal_angle_bonus;
  plan_.own_goal_penalty = rating.own_goal_penalty;
  plan_.their_goal_factor = rating.their_goal_factor;
  plan_.intercept_score = rating.intercept_score;
  plan_.shadow_score = rating.shadow_score;
}

auto AttackSession::isKickCommandRecent() const -> bool
{
  return last_kick_command_at_ &&
         (now() - *last_kick_command_at_).seconds() <= KICK_COMMAND_VALID_DURATION;
}

auto AttackSession::isPassKicked() const -> bool
{
  // ボールが飛んでいるかの推定は実機で安定しないので、自分が蹴ろうとしたことも条件にする
  if (!isKickCommandRecent()) {
    return false;
  }
  const Point kicker_pos = world_model->getOurRobot(plan_.kicker_id)->pose.pos;
  // 出し手のそばで別のロボットが蹴ったなら、自分のキックではない。
  // 離れた場所のキックは、転がってきたボールをそのまま蹴ったときに残る、前のキックの記録
  if (const auto & kicks = world_model->getMsg().game_analysis.ongoing_kick; !kicks.empty()) {
    const auto & kick = kicks.front();
    const bool is_own = kick.is_kicker_friend && kick.kicker_id == plan_.kicker_id;
    const double distance = (Point(kick.origin_x, kick.origin_y) - kicker_pos).norm();
    if (!is_own && distance < OTHER_KICK_DISTANCE) {
      return false;
    }
  }
  const auto & ball = world_model->ball();
  const Vector2 to_target = getReceivePoint(plan_) - ball.pos;
  const Vector2 from_kicker = ball.pos - kicker_pos;
  // 後ろから転がってくるボールへもキック指令は出るので、離れていく向きも確かめる
  return ball.isMoving(MOVING_BALL_SPEED) && from_kicker.norm() > KICKED_BALL_DISTANCE &&
         ball.vel.dot(from_kicker) > 0.0 &&
         std::abs(getAngleDiff(getAngle(ball.vel), getAngle(to_target))) < KICK_DIRECTION_ERROR;
}

auto AttackSession::getAbortReason() -> std::string
{
  const auto ball_lost_reason = getBallLostReason();
  if (updateDuration(ball_lost_since_, !ball_lost_reason.empty(), now()) >= BALL_LOST_DURATION) {
    return ball_lost_reason;
  }
  if (
    updateDuration(infeasible_since_, !infeasible_reason_.empty(), now()) >= INFEASIBLE_DURATION) {
    return world_model->ball().detected ? "INFEASIBLE" : "BALL_NOT_DETECTED";
  }
  if (
    (now() - pass_attempt_started_at_).seconds() >=
    (isTakingFreeKick() ? FREE_KICK_TIMEOUT : COMMIT_TIMEOUT)) {
    return "TIMEOUT";
  }
  return "";
}

auto AttackSession::findBetterPass(const PassEvaluation & current) const
  -> std::optional<PassCandidate>
{
  // フリーキックは回り込みに時間がかかり、狙いを変えると最初からやり直しになる
  const Point ball_pos = world_model->ball().pos;
  // キック指令は、ボールから離れていても向きが合えば出る。触れる距離のときだけ、蹴る直前とみなす
  const bool is_kicking =
    isKickCommandRecent() &&
    world_model->getOurRobot(plan_.kicker_id)->getDistance(ball_pos) < CARRY_DISTANCE;
  const bool is_feasible = infeasible_reason_.empty();
  if (
    isTakingFreeKick() || is_kicking || !getPassBlockedReason().empty() ||
    (now() - phase_started_at_).seconds() < MIN_PLAN_DURATION ||
    (!is_feasible &&
     (!infeasible_since_ || (now() - *infeasible_since_).seconds() < REPLAN_INFEASIBLE_DURATION)) ||
    estimateKickLeadTime(*world_model, ball_pos, plan_.kicker_id, getReceivePoint(plan_)) <=
      READY_LEAD_TIME) {
    return std::nullopt;
  }
  auto candidate = findPass();
  const double current_score = is_feasible ? current.rating.score : 0.0;
  if (!candidate || candidate->evaluation.rating.score <= current_score * REPLAN_SCORE_RATIO) {
    return std::nullopt;
  }
  return candidate;
}

void AttackSession::updateCommitted()
{
  if (!canPlay()) {
    finish(Plan::STATE_ABORTED, "NOT_INPLAY");
    return;
  }
  // 蹴った後なら出し手が使えなくなってもパスは続くので、先に確かめる
  const Point receive_point = getReceivePoint(plan_);
  if (isPassKicked()) {
    RCLCPP_INFO(
      rclcpp::get_logger("AttackSession"), "パスのキック: id=%u 確定から%.2f秒", plan_.plan_id,
      (now() - phase_started_at_).seconds());
    phase_ = Phase::KICKED;
    phase_started_at_ = now();
    plan_.state = Plan::STATE_KICKED;
    pass_direction_ = receive_point - world_model->ball().pos;
    // 出し手の役目は終わり。受け手が次の担当になる
    owner_id_ = plan_.receiver_id;
    if (isTakingFreeKick()) {
      endFreeKick(true);
    }
    return;
  }
  if (hasStartedFreeKick()) {
    // 触った後かもしれないので、パスが成立しなくなっても蹴り終える
    if (!isAvailable(plan_.kicker_id) || !isAssigned(plan_.kicker_id)) {
      finish(Plan::STATE_ABORTED, "ROBOT_UNAVAILABLE");
    } else if (
      free_kick_->skill->getCurrentState() == skills::FreeKickerState::FINISH &&
      !isKickCommandRecent()) {
      finish(Plan::STATE_ABORTED, "KICK_FAILED");
    }
    return;
  }
  if (!isAvailable(plan_.kicker_id) || !isAvailable(plan_.receiver_id)) {
    finish(Plan::STATE_ABORTED, "ROBOT_UNAVAILABLE");
    return;
  }
  // 確定した次の周期までに割り当て直されている（needsReallocation）。
  // それでも 2 台そろわないなら、優先度の高い役割か固定の割り当てに取られている
  if (!isAssigned(plan_.kicker_id) || !isAssigned(plan_.receiver_id)) {
    finish(Plan::STATE_ABORTED, "NOT_ALLOCATED");
    return;
  }

  auto config = planner_config_;
  config.feasibility.margin -= KEEP_TIME_TOLERANCE;
  config.friend_lead_time += KEEP_TIME_TOLERANCE;
  const auto evaluate = [&](double kick_lead_time) {
    config.kick_lead_time = kick_lead_time;
    return evaluatePass(
      *world_model, world_model->ball().pos, plan_.kicker_id, plan_.receiver_id, receive_point,
      config);
  };
  const auto evaluation = evaluate(0.0);
  // 一瞬の外れ値ではパスをやめないが、成立しない間は蹴らせない
  infeasible_reason_ =
    world_model->ball().detected
      ? getRejectionReason(evaluation, planner_config_.min_score * KEEP_SCORE_RATIO)
      : "BALL_NOT_DETECTED";
  can_kick_pass_ = infeasible_reason_.empty();
  // 今蹴ると成立しなくても、見込んだ時間が残っていれば、受け手が走るのを待つ
  const double remaining_time = kick_lead_time_ - (now() - phase_started_at_).seconds();
  auto keep_evaluation = evaluation;
  if (!can_kick_pass_ && world_model->ball().detected && remaining_time > 0.0) {
    // 受け手が走っている途中は、受領点の近くにいる味方のほうが先に着ける。味方は確定した
    // パスの線を避けるので、ここでは中断せず、蹴ってよいかの判定でだけ見る
    config.friend_lead_time = std::numeric_limits<double>::infinity();
    keep_evaluation = evaluate(remaining_time);
    infeasible_reason_ =
      getRejectionReason(keep_evaluation, planner_config_.min_score * WAIT_SCORE_RATIO);
  }
  if (const auto reason = getAbortReason(); !reason.empty()) {
    if (reason == "INFEASIBLE") {
      const auto & [failure, lead_time, feasible, flight, rating] = keep_evaluation;
      RCLCPP_INFO(
        rclcpp::get_logger("AttackSession"),
        "パス不成立: id=%u %s %s 受け手の余裕%.2f 見込み%.2f秒 確定から%.2f秒", plan_.plan_id,
        infeasible_reason_.c_str(),
        feasible
          ? std::format("敵の余裕{:.2f} 遮蔽{:.2f}", rating.intercept_score, rating.shadow_score)
              .c_str()
          : "未採点",
        flight.ball_travel_time - flight.receiver_travel_time, lead_time,
        (now() - phase_started_at_).seconds());
    }
    finish(Plan::STATE_ABORTED, reason);
    return;
  }
  if (const auto better = findBetterPass(keep_evaluation)) {
    finish(Plan::STATE_ABORTED, "REPLANNED");
    commit(*better);
    return;
  }
  // 受領点は変えず、ボールを運んで変わった距離に初速を合わせる
  setPlanEvaluation(evaluation);
  action_.pass_speed = evaluation.flight.kick_speed;
}

void AttackSession::updateKicked()
{
  if (!isAvailable(plan_.receiver_id) || !isAssigned(plan_.receiver_id)) {
    finish(Plan::STATE_ABORTED, "RECEIVER_UNAVAILABLE");
    return;
  }
  const auto & ball = world_model->ball();
  const double distance = world_model->getOurRobot(plan_.receiver_id)->getDistance(ball.pos);
  const bool deflected =
    ball.isMoving(MOVING_BALL_SPEED) &&
    std::abs(getAngleDiff(getAngle(ball.vel), getAngle(pass_direction_))) > DEFLECTION_ANGLE;
  // 見失ったボールは最後の位置で止まって見えるので、止まったかどうかは検出中だけ判断する
  if (ball.detected && distance < RECEIVED_BALL_DISTANCE && !ball.isMoving(MOVING_BALL_SPEED)) {
    finish(Plan::STATE_COMPLETED, "");
  } else if (!canPlay()) {
    finish(Plan::STATE_ABORTED, "NOT_INPLAY");
  } else if (updateDuration(deflected_since_, deflected, now()) >= DEFLECTED_DURATION) {
    finish(Plan::STATE_ABORTED, "DEFLECTED");
  } else if (ball.detected && ball.isStopped(STOPPED_BALL_SPEED)) {
    finish(Plan::STATE_ABORTED, "STOPPED_SHORT");
  } else if (
    (now() - phase_started_at_).seconds() > plan_.ball_travel_time + RECEIVE_TIMEOUT_MARGIN) {
    finish(Plan::STATE_ABORTED, "RECEIVE_TIMEOUT");
  }
}

void AttackSession::finish(uint8_t state, const std::string & reason)
{
  plan_.state = state;
  plan_.end_reason = reason;
  last_result_ = plan_;
  RCLCPP_INFO(
    rclcpp::get_logger("AttackSession"), "パス終了: id=%u %d -> %d %s", plan_.plan_id,
    plan_.kicker_id, plan_.receiver_id,
    state == Plan::STATE_COMPLETED ? "成功" : ("中断 " + reason).c_str());
  if (reason == "TIMEOUT" || reason == "NOT_ALLOCATED") {
    pass_disabled_until_ = now() + rclcpp::Duration::from_seconds(PASS_DISABLE_DURATION);
  }
  phase_ = Phase::DECIDE;
  action_ = {};

  // この後すぐに次のパスを確定しても結果が残るよう、ここで配信する
  plan_pub_->publish(plan_);
  plan_ = Plan();
  plan_.kicker_id = -1;
  plan_.receiver_id = -1;
}

void AttackSession::onDeactivated(const crane_msgs::msg::PlaySituation & play_situation)
{
  if (phase_ != Phase::DECIDE) {
    finish(Plan::STATE_ABORTED, "DEACTIVATED");
    world_model->pass_line.reset();
  }
  if (isTakingFreeKick()) {
    // 蹴った直後に止められても、蹴れたことは記録に残す
    free_kick_->launched = free_kick_->skill->kickActuallyLaunched();
  }
  if (free_kick_) {
    recordFreeKick(play_situation);
  }
}

auto AttackSession::runAttacker() -> crane_msgs::msg::RobotCommand
{
  if (!attacker_ || attacker_->getID() != owner_id_) {
    attacker_ = std::make_shared<skills::Attacker>(owner_id_, world_model);
  }
  attacker_->action = action_;
  attacker_->run();
  auto command = attacker_->getRobotCommand();
  if (phase_ == Phase::COMMITTED && (!can_kick_pass_ || !isAssigned(plan_.receiver_id))) {
    // パスが成立しない間と、受け手が割り当たるまでは蹴らない
    command.kick_power = 0.0f;
    command.local_planner_config.kick_power_override = false;
  }
  // 初速で指令するキックは kick_power に入らず、kick_power_override が立つ
  if (phase_ == Phase::COMMITTED && command.local_planner_config.kick_power_override) {
    last_kick_command_at_ = now();
  }
  return command;
}

auto AttackSession::runFreeKicker() -> crane_msgs::msg::RobotCommand
{
  auto & skill = *free_kick_->skill;
  if (phase_ == Phase::COMMITTED) {
    skill.action = {.target = action_.pass_target, .speed = action_.pass_speed};
  }
  skill.can_kick = phase_ != Phase::COMMITTED || (can_kick_pass_ && isAssigned(plan_.receiver_id));
  skill.run();
  const auto command = skill.getRobotCommand();
  if (phase_ == Phase::COMMITTED && command.local_planner_config.kick_power_override) {
    last_kick_command_at_ = now();
  }
  return command;
}

auto AttackSession::runReceiver() -> crane_msgs::msg::RobotCommand
{
  if (!receiver_ || receiver_->getID() != plan_.receiver_id) {
    receiver_ = std::make_shared<skills::Receive>("receiver", plan_.receiver_id, world_model);
  }
  if (phase_ == Phase::KICKED) {
    receiver_->run();
  } else {
    auto & command = receiver_->commander();
    command->beginCycle();
    // ボールはまだ出し手の足元にある。向かう途中で触れないよう、ボールを避ける
    command->lookAtBall().setDribblerTargetPosition(getReceivePoint(plan_)).kickStraight(0.0);
  }
  return receiver_->getRobotCommand();
}

auto AttackSession::getDesiredRobotNumber(int max_robots) const -> int
{
  const bool needs_receiver =
    phase_ == Phase::COMMITTED && isAvailable(plan_.kicker_id) && isAvailable(plan_.receiver_id);
  return std::min(max_robots, needs_receiver ? 2 : 1);
}

auto AttackSession::needsReallocation() const -> bool
{
  switch (phase_) {
    case Phase::DECIDE:
      return robots.size() > 1 || (isTakingFreeKick() && !isAssigned(free_kick_->kicker_id));
    case Phase::COMMITTED:
      return !isAssigned(plan_.kicker_id) || !isAssigned(plan_.receiver_id);
    case Phase::KICKED:
      return robots.size() > 1 || !isAssigned(plan_.receiver_id);
  }
  return false;
}

auto AttackSession::getRobotSuitabilityFunc() const
  -> std::function<double(const std::shared_ptr<RobotInfo> &)>
{
  return
    [wm = world_model, phase = phase_, kicker_id = plan_.kicker_id, receiver_id = plan_.receiver_id,
     owner_id = owner_id_, free_kicker_id = free_kick_ ? free_kick_->kicker_id : -1,
     is_taking_free_kick = isTakingFreeKick(),
     recommended_id =
       getGameAnalysis().recommended_attacker_id](const std::shared_ptr<RobotInfo> & robot) {
      if (phase == Phase::COMMITTED && robot->id == kicker_id) {
        return KICKER_COST;
      }
      if (phase != Phase::DECIDE && robot->id == receiver_id) {
        return RECEIVER_COST;
      }
      if (robot->id == free_kicker_id) {
        return is_taking_free_kick ? KICKER_COST : RESTING_FREE_KICKER_COST;
      }
      const double distance = robot->getDistance(wm->ball().pos);
      // ボールを持っている間は、推薦が揺れても担当を変えない
      if (robot->id == owner_id && distance < CARRY_DISTANCE) {
        return HOLDER_COST;
      }
      if (robot->id == recommended_id) {
        return 0.0;
      }
      return distance + NOT_RECOMMENDED_COST;
    };
}

void AttackSession::visualizePlan()
{
  if (phase_ == Phase::DECIDE) {
    return;
  }
  const Point receive_point = getReceivePoint(plan_);
  visualizer->drawLine(world_model->ball().pos, receive_point, "cyan", 30, 0.9);
  visualizer->drawStyledCircle(receive_point, 0.15, "none", 1.0, "cyan", 1.0, 20);
  visualizer->drawText(
    receive_point + Point(0.15, 0.15),
    std::format(
      "{} {}->{} v{:.1f}", phase_ == Phase::COMMITTED ? "COMMITTED" : "KICKED", plan_.kicker_id,
      plan_.receiver_id, plan_.kick_speed),
    "cyan", 90);
}
}  // namespace crane
