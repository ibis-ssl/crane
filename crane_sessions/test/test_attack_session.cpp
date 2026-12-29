// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 確定したパスが、蹴るか中断の条件に当てはまるまで変わらないことを確かめる。

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <crane_sessions/attack_session.hpp>
#include <crane_sessions/skill_assignment_history.hpp>
#include <filesystem>
#include <memory>
#include <robocup_ssl_msgs/msg/game_event_type.hpp>
#include <robocup_ssl_msgs/msg/team.hpp>
#include <string>
#include <thread>
#include <vector>

namespace crane
{
using Phase = AttackSession::Phase;
using Plan = crane_msgs::msg::PassPlan;

class TestableAttackSession : public AttackSession
{
public:
  using AttackSession::AttackSession;
  double time = 100.0;

protected:
  auto now() const -> rclcpp::Time override
  {
    return rclcpp::Time(static_cast<int64_t>(time * 1e9), RCL_ROS_TIME);
  }
};

class AttackSessionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_attack_session");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.goal_size.y = 0;  // ゴールを見えなくして、パスを選ばせる
    msg.on_positive_half = false;
    msg.play_situation.command.value = crane_msgs::msg::PlaySituation::INPLAY;
    msg.ball_info.detected = true;
    addRobot(1, -0.11, 0);
    addRobot(2, 2.5, 1.5);
    addRobot(3, 2.5, -2.5);
    session = std::make_unique<TestableAttackSession>(wm, *node);
  }

  void addRobot(uint8_t id, double x, double y)
  {
    crane_msgs::msg::RobotInfo robot;
    robot.id = id;
    robot.available_vision = true;
    robot.available_feedback = true;
    robot.pose.x = x;
    robot.pose.y = y;
    msg.robot_info_ours.push_back(robot);
  }

  auto step(double dt = 0.02) -> std::vector<crane_msgs::msg::RobotCommand>
  {
    session->time += dt;
    wm->update(msg);
    if (allocate && session->needsReallocation()) {
      const auto & plan = session->getPlan();
      std::vector<uint8_t> ids;
      if (session->getPhase() == Phase::COMMITTED) {
        ids = {static_cast<uint8_t>(plan.kicker_id), static_cast<uint8_t>(plan.receiver_id)};
      } else if (session->getPhase() == Phase::KICKED) {
        ids = {static_cast<uint8_t>(plan.receiver_id)};
      } else {
        ids = {session->getRobots().front().id};
      }
      session->setAllocatedRobots(ids);
    }
    return session->getPositionCommands().robot_commands;
  }

  void stepFor(double duration)
  {
    for (double t = 0; t < duration; t += 0.02) {
      step();
    }
  }

  /// 1 がパスを確定し、受け手も割り当たった状態にする
  auto commit() -> Plan
  {
    session->setAllocatedRobots({1});
    step();
    EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
    step();
    EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
    EXPECT_EQ(session->getRobots().size(), 2u);
    return session->getPlan();
  }

  /// 出し手を、受領点へ蹴れる姿勢にする
  void aim(const Plan & plan)
  {
    const Vector2 direction = getDirection(plan);
    msg.robot_info_ours[0].pose.x = -0.11 * direction.x();
    msg.robot_info_ours[0].pose.y = -0.11 * direction.y();
    msg.robot_info_ours[0].pose.theta = getAngle(direction);
  }

  void addEnemyOnPassLine(const Plan & plan)
  {
    crane_msgs::msg::RobotInfo enemy;
    enemy.id = 1;
    enemy.available_vision = true;
    enemy.pose.x = plan.receive_point.x * 0.5;
    enemy.pose.y = plan.receive_point.y * 0.5;
    msg.robot_info_theirs.push_back(enemy);
  }

  static auto isKicking(const crane_msgs::msg::RobotCommand & command) -> bool
  {
    return command.kick_power > 0.0f || command.local_planner_config.kick_power_override;
  }

  /// 出し手を受領点に向けてキック指令を出させ、ボールを受領点へ飛ばす
  void kick(const Plan & plan)
  {
    const Vector2 direction = getDirection(plan);
    aim(plan);
    const auto commands = step();
    ASSERT_TRUE(commands.front().local_planner_config.kick_power_override);
    setBall(direction * 0.2, direction * 2.5);
    step();
  }

  static auto getDirection(const Plan & plan) -> Vector2
  {
    return Vector2(plan.receive_point.x, plan.receive_point.y).normalized();
  }

  void setBall(const Point & position, const Vector2 & velocity)
  {
    msg.ball_info.position.x = position.x();
    msg.ball_info.position.y = position.y();
    msg.ball_info.velocity.x = velocity.x();
    msg.ball_info.velocity.y = velocity.y();
    msg.ball_info.state =
      velocity.norm() > 0 ? crane_msgs::msg::BallInfo::ROLLING : crane_msgs::msg::BallInfo::STOPPED;
  }

  auto getEndReason() -> std::string { return session->getLastResult().end_reason; }

  void expectSamePass(const Plan & expected)
  {
    const auto & plan = session->getPlan();
    EXPECT_EQ(plan.plan_id, expected.plan_id);
    EXPECT_EQ(plan.kicker_id, expected.kicker_id);
    EXPECT_EQ(plan.receiver_id, expected.receiver_id);
    EXPECT_EQ(plan.receive_point, expected.receive_point);
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::unique_ptr<TestableAttackSession> session;
  bool allocate = true;
};

TEST_F(AttackSessionTest, KicksAndWaitsAsPlanned)
{
  const auto plan = commit();
  const auto commands = step();
  ASSERT_EQ(commands.size(), 2u);
  EXPECT_EQ(commands[1].robot_id, plan.receiver_id);
  // ドリブラーの位置を合わせる分（約 0.1 m）だけずれる
  EXPECT_NEAR(commands[1].position_target_mode.front().target_x, plan.receive_point.x, 0.2);
  EXPECT_NEAR(commands[1].position_target_mode.front().target_y, plan.receive_point.y, 0.2);
  EXPECT_FLOAT_EQ(commands[1].kick_power, 0.0f);
}

TEST_F(AttackSessionTest, KeepsPassWhenGoalOpens)
{
  const auto plan = commit();
  msg.goal_size.y = 1.8;
  stepFor(0.6);
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  expectSamePass(plan);
}

// 受け手が動くと、選び直した場合の最良のパスは変わる。それでも確定したパスを続ける
TEST_F(AttackSessionTest, KeepsPassWhenBestCandidateChanges)
{
  const auto plan = commit();
  auto & receiver = msg.robot_info_ours[plan.receiver_id - 1];
  const Vector2 step_to_target =
    (Point(plan.receive_point.x, plan.receive_point.y) - Point(receiver.pose.x, receiver.pose.y)) /
    40.0;
  bool best_changed = false;
  for (int i = 0; i < 40; ++i) {
    receiver.pose.x += step_to_target.x();
    receiver.pose.y += step_to_target.y();
    step();
    const auto best =
      planPass(*wm, wm->ball().pos, plan.kicker_id, [](int) { return true; }, PassPlannerConfig{});
    best_changed |=
      !best || best->receiver_id != plan.receiver_id ||
      (best->receive_point - Point(plan.receive_point.x, plan.receive_point.y)).norm() > 0.1;
  }
  EXPECT_TRUE(best_changed);
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  expectSamePass(plan);
}

TEST_F(AttackSessionTest, KeepsRolesWhenRecommendationChanges)
{
  const auto plan = commit();
  crane_msgs::msg::GameAnalysis analysis;
  analysis.recommended_attacker_id = plan.receiver_id;
  session->setGameAnalysis(analysis);
  const auto cost = session->getRobotSuitabilityFunc();
  const int other = plan.receiver_id == 2 ? 3 : 2;
  EXPECT_LT(cost(wm->getOurRobot(plan.kicker_id)), cost(wm->getOurRobot(plan.receiver_id)));
  EXPECT_LT(cost(wm->getOurRobot(plan.receiver_id)), cost(wm->getOurRobot(other)));
}

// 運んでいる間は、ボールが動いていてもパスを続け、距離に合わせて初速だけを変える
TEST_F(AttackSessionTest, KeepsReceivePointWhileCarryingBall)
{
  const auto plan = commit();
  setBall(Point(-0.3, -0.2), Vector2(-0.8, 0.0));
  msg.robot_info_ours[0].pose.x = -0.41;
  msg.robot_info_ours[0].pose.y = -0.2;
  stepFor(0.4);
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  expectSamePass(plan);
}

TEST_F(AttackSessionTest, AbortsWhenReceiverBecomesUnavailable)
{
  const auto plan = commit();
  auto & robot = msg.robot_info_ours[plan.receiver_id - 1];
  robot.available_vision = false;
  robot.available_feedback = false;
  step();
  EXPECT_EQ(getEndReason(), "ROBOT_UNAVAILABLE");
}

TEST_F(AttackSessionTest, AbortsWhenReceiverIsNotAllocated)
{
  allocate = false;
  session->setAllocatedRobots({1});
  step();
  ASSERT_EQ(session->getPhase(), Phase::COMMITTED);
  step();
  EXPECT_EQ(getEndReason(), "NOT_ALLOCATED");
  // 割り当てられないパスを、すぐには選び直さない
  stepFor(0.5);
  EXPECT_EQ(session->getPhase(), Phase::DECIDE);
}

TEST_F(AttackSessionTest, AbortsWhenBallLeavesKicker)
{
  commit();
  setBall(Point(-1.0, 0.0), Vector2(-1.5, 0.0));
  step();
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);  // 一瞬の外れ値ではやめない
  stepFor(0.3);
  EXPECT_EQ(getEndReason(), "BALL_ROLLED_AWAY");
}

// 自陣ペナルティエリアのボールは GK が扱うので、パスを確定して受け手を拘束しない
TEST_F(AttackSessionTest, DoesNotPassFromOurPenaltyArea)
{
  commit();
  const Point ball = wm->getOurGoalCenter() * 0.9;
  setBall(ball, Vector2::Zero());
  msg.robot_info_ours[0].pose.x = ball.x();
  msg.robot_info_ours[0].pose.y = ball.y() + 0.11;
  stepFor(0.2);
  EXPECT_EQ(getEndReason(), "BALL_IN_OUR_PENALTY_AREA");
  stepFor(0.2);
  EXPECT_EQ(session->getPhase(), Phase::DECIDE);
}

TEST_F(AttackSessionTest, AbortsWhenPassIsBlocked)
{
  const auto plan = commit();
  addEnemyOnPassLine(plan);
  stepFor(0.2);
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  stepFor(0.2);
  EXPECT_EQ(getEndReason(), "INFEASIBLE");
}

// 今蹴ると受け手が間に合わなくても、見込んだ時間のうちは、蹴らずに受け手が走るのを待つ
TEST_F(AttackSessionTest, WaitsForRunningReceiverOnlyDuringLeadTime)
{
  msg.robot_info_ours[0].pose.x = -0.6;  // ボールへ着くまで時間がかかる
  msg.robot_info_ours.pop_back();        // 先に着くほかの味方をなくす
  const auto plan = commit();
  aim(plan);
  const double receiver_time = plan.ball_travel_time + 0.4;
  auto & receiver = msg.robot_info_ours[1];
  receiver.pose.x = plan.receive_point.x;
  receiver.pose.y = plan.receive_point.y - motion_profiles::FRIEND_INTERCEPT.max_acceleration *
                                             std::pow(receiver_time / 2, 2);
  EXPECT_FALSE(isKicking(step().front()));
  stepFor(0.4);  // 見込みがなければ、0.3 秒で中断する
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  expectSamePass(plan);
  EXPECT_FALSE(isKicking(step().front()));

  // 受け手が着けば蹴る
  auto arrived = receiver;
  arrived.pose.y = plan.receive_point.y;
  std::swap(receiver, arrived);
  EXPECT_TRUE(isKicking(step().front()));

  // 着かないまま時間を使い切れば中断する
  std::swap(receiver, arrived);
  stepFor(1.0);
  EXPECT_EQ(getEndReason(), "INFEASIBLE");
}

// 受け手が走っている間に、受領点の近くに味方がいても中断しない。ただし、いる間は蹴らない
TEST_F(AttackSessionTest, KeepsWaitingWhileFriendIsNearReceivePoint)
{
  msg.robot_info_ours[0].pose.x = -0.6;
  const auto plan = commit();
  aim(plan);
  auto & receiver = msg.robot_info_ours[plan.receiver_id - 1];
  auto & other = msg.robot_info_ours[plan.receiver_id == 2 ? 2 : 1];
  receiver.pose.x = plan.receive_point.x;
  receiver.pose.y = plan.receive_point.y - motion_profiles::FRIEND_INTERCEPT.max_acceleration *
                                             std::pow(plan.ball_travel_time / 2, 2);
  other.pose.x = plan.receive_point.x + 0.3;
  other.pose.y = plan.receive_point.y;
  stepFor(0.4);
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  expectSamePass(plan);
  EXPECT_FALSE(isKicking(step().front()));
}

// 出し手が着くまでは、敵に塞がれたパスにこだわらず、もう一方の受け手へ選び直す
TEST_F(AttackSessionTest, ReplansUntilKickerIsReady)
{
  msg.robot_info_ours[0].pose.x = -0.6;
  const auto plan = commit();
  stepFor(0.2);
  addEnemyOnPassLine(plan);
  step();
  expectSamePass(plan);  // 一瞬の外れ値では選び直さない
  stepFor(0.12);
  EXPECT_EQ(getEndReason(), "REPLANNED");
  ASSERT_EQ(session->getPhase(), Phase::COMMITTED);
  EXPECT_NE(session->getPlan().plan_id, plan.plan_id);
  EXPECT_NE(session->getPlan().receiver_id, plan.receiver_id);
}

// キック指令はボールに触れない距離でも出る。それだけで選び直しを止めない
TEST_F(AttackSessionTest, ReplansWhileApproachingStraightBehindBall)
{
  msg.robot_info_ours[0].pose.x = -0.6;
  const auto plan = commit();
  const Vector2 direction = getDirection(plan);
  msg.robot_info_ours[0].pose.x = -0.4 * direction.x();
  msg.robot_info_ours[0].pose.y = -0.4 * direction.y();
  msg.robot_info_ours[0].pose.theta = getAngle(direction);
  stepFor(0.2);
  ASSERT_TRUE(isKicking(step().front()));
  addEnemyOnPassLine(plan);
  stepFor(0.14);
  EXPECT_EQ(getEndReason(), "REPLANNED");
}

// 選び直しを繰り返しても、蹴れないままなら時間切れにする
TEST_F(AttackSessionTest, ReplanningDoesNotExtendTimeout)
{
  msg.robot_info_ours[0].pose.x = -0.6;
  const auto plan = commit();
  stepFor(3.0);
  addEnemyOnPassLine(plan);
  stepFor(0.14);
  ASSERT_EQ(getEndReason(), "REPLANNED");
  stepFor(2.0);
  EXPECT_EQ(getEndReason(), "TIMEOUT");
}

TEST_F(AttackSessionTest, AbortsWhenKickTakesTooLong)
{
  commit();
  stepFor(5.1);
  EXPECT_EQ(getEndReason(), "TIMEOUT");
}

TEST_F(AttackSessionTest, AbortsOutsideInplay)
{
  commit();
  msg.play_situation.command.value = crane_msgs::msg::PlaySituation::STOP;
  step();
  EXPECT_EQ(getEndReason(), "NOT_INPLAY");
  EXPECT_EQ(session->getPhase(), Phase::DECIDE);
}

TEST_F(AttackSessionTest, ReceiverTakesOverAfterKick)
{
  const auto plan = commit();
  kick(plan);
  ASSERT_EQ(session->getPhase(), Phase::KICKED);
  expectSamePass(plan);

  // 出し手は手放し、受け手だけで受ける
  const auto commands = step();
  ASSERT_EQ(commands.size(), 1u);
  EXPECT_EQ(commands.front().robot_id, plan.receiver_id);

  const auto & receiver = msg.robot_info_ours[plan.receiver_id - 1];
  setBall(Point(receiver.pose.x - 0.11, receiver.pose.y), Vector2::Zero());
  step();
  EXPECT_NE(session->getPhase(), Phase::KICKED);
  EXPECT_EQ(session->getLastResult().state, Plan::STATE_COMPLETED);
  ASSERT_EQ(session->getRobots().size(), 1u);
  EXPECT_EQ(session->getRobots().front().id, plan.receiver_id);
  // ボールを受けた受け手が、推薦が古いままでも次の担当に残る
  crane_msgs::msg::GameAnalysis analysis;
  analysis.recommended_attacker_id = plan.kicker_id;
  session->setGameAnalysis(analysis);
  const auto cost = session->getRobotSuitabilityFunc();
  EXPECT_LT(cost(wm->getOurRobot(plan.receiver_id)), cost(wm->getOurRobot(plan.kicker_id)));
}

TEST_F(AttackSessionTest, SharesPassLineOnlyWhilePassIsActive)
{
  session->setAllocatedRobots({1});
  EXPECT_FALSE(wm->pass_line);
  const auto plan = commit();
  ASSERT_TRUE(wm->pass_line);
  EXPECT_EQ(wm->pass_line->first, wm->ball().pos);
  EXPECT_EQ(wm->pass_line->second, Point(plan.receive_point.x, plan.receive_point.y));
  kick(plan);
  ASSERT_EQ(session->getPhase(), Phase::KICKED);
  ASSERT_TRUE(wm->pass_line);
  EXPECT_EQ(wm->pass_line->first, wm->ball().pos);
  session->onDeactivated(msg.play_situation);
  EXPECT_FALSE(wm->pass_line);
}

TEST_F(AttackSessionTest, ClearsPassLineWhenAborted)
{
  commit();
  msg.play_situation.command.value = crane_msgs::msg::PlaySituation::STOP;
  step();
  EXPECT_FALSE(wm->pass_line);
}

// 見失ったボールは、最後の位置で止まったように見える
TEST_F(AttackSessionTest, KeepsReceivingWhileBallIsNotDetected)
{
  const auto plan = commit();
  kick(plan);
  ASSERT_EQ(session->getPhase(), Phase::KICKED);
  const auto & receiver = msg.robot_info_ours[plan.receiver_id - 1];
  msg.ball_info.detected = false;
  setBall(Point(receiver.pose.x - 0.11, receiver.pose.y), Vector2::Zero());
  stepFor(0.3);
  EXPECT_EQ(session->getPhase(), Phase::KICKED);
  setBall(getDirection(plan) * 1.0, Vector2::Zero());
  stepFor(0.3);
  EXPECT_EQ(session->getPhase(), Phase::KICKED);
}

TEST_F(AttackSessionTest, StopsReceivingWhenPassIsDeflected)
{
  const auto plan = commit();
  kick(plan);
  ASSERT_EQ(session->getPhase(), Phase::KICKED);
  setBall(getDirection(plan) * 1.0, -getDirection(plan) * 2.0);
  stepFor(0.2);
  EXPECT_EQ(getEndReason(), "DEFLECTED");
}

// 受け手がそろう前に蹴ると、誰も受けに行かない
TEST_F(AttackSessionTest, DoesNotKickBeforeReceiverIsAllocated)
{
  const auto plan = commit();
  aim(plan);
  session = std::make_unique<TestableAttackSession>(wm, *node);
  session->setAllocatedRobots({1});
  const auto commands = step();
  ASSERT_EQ(session->getPhase(), Phase::COMMITTED);
  EXPECT_FALSE(isKicking(commands.front()));
}

// 採用の判定は蹴るまでの時間を見込んでいる。確定した周期には、今蹴ってよいかをまだ確かめていない
TEST_F(AttackSessionTest, DoesNotKickInTheCycleOfCommitment)
{
  const auto plan = commit();
  aim(plan);
  session = std::make_unique<TestableAttackSession>(wm, *node);
  session->setAllocatedRobots({1, static_cast<uint8_t>(plan.receiver_id)});
  EXPECT_FALSE(isKicking(step().front()));
  ASSERT_EQ(session->getPhase(), Phase::COMMITTED);
  EXPECT_TRUE(isKicking(step().front()));
}

// 中断を待つ間も、成立しないパスは蹴らない。成立に戻れば蹴る
TEST_F(AttackSessionTest, HoldsKickWhilePassIsBlocked)
{
  const auto plan = commit();
  aim(plan);
  ASSERT_TRUE(isKicking(step().front()));
  addEnemyOnPassLine(plan);
  EXPECT_FALSE(isKicking(step().front()));
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  msg.robot_info_theirs.clear();
  EXPECT_TRUE(isKicking(step().front()));
  expectSamePass(plan);
}

TEST_F(AttackSessionTest, HoldsKickAndAbortsWhenBallIsNotDetected)
{
  const auto plan = commit();
  aim(plan);
  ASSERT_TRUE(isKicking(step().front()));
  msg.ball_info.detected = false;
  EXPECT_FALSE(isKicking(step().front()));
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  stepFor(0.4);
  EXPECT_EQ(getEndReason(), "BALL_NOT_DETECTED");
}

TEST_F(AttackSessionTest, IgnoresKickByAnotherFriend)
{
  const auto plan = commit();
  crane_msgs::msg::Kick friend_kick;
  friend_kick.is_kicker_friend = true;
  friend_kick.kicker_id = plan.receiver_id == 2 ? 3 : 2;
  msg.game_analysis.ongoing_kick.push_back(friend_kick);
  kick(plan);
  EXPECT_NE(session->getPhase(), Phase::KICKED);
}

// 転がってきたボールを止めずに蹴ると、前のキックの記録がまだ残っている
TEST_F(AttackSessionTest, AcceptsPassWhileEarlierKickIsStillRecorded)
{
  const auto plan = commit();
  crane_msgs::msg::Kick earlier_kick;
  earlier_kick.is_kicker_friend = false;
  earlier_kick.origin_x = -3.0;
  msg.game_analysis.ongoing_kick.push_back(earlier_kick);
  kick(plan);
  EXPECT_EQ(session->getPhase(), Phase::KICKED);
}

TEST_F(AttackSessionTest, AcceptsKickObservedFromKicker)
{
  const auto plan = commit();
  crane_msgs::msg::Kick own_kick;
  own_kick.is_kicker_friend = true;
  own_kick.kicker_id = plan.kicker_id;
  msg.game_analysis.ongoing_kick.push_back(own_kick);
  kick(plan);
  EXPECT_EQ(session->getPhase(), Phase::KICKED);
}

// 蹴った後に出し手が使えなくなっても、飛んでいるパスは受けに行く
TEST_F(AttackSessionTest, KeepsPassWhenKickerIsLostAfterKick)
{
  const auto plan = commit();
  aim(plan);
  ASSERT_TRUE(isKicking(step().front()));
  msg.robot_info_ours[0].available_vision = false;
  msg.robot_info_ours[0].available_feedback = false;
  setBall(getDirection(plan) * 0.2, getDirection(plan) * 2.5);
  step();
  EXPECT_EQ(session->getPhase(), Phase::KICKED);
  step();
  EXPECT_EQ(session->getPhase(), Phase::KICKED);
}

// 後ろから転がってくるボールは、受領点の方へ動いていても、まだ蹴っていない
TEST_F(AttackSessionTest, IgnoresBallApproachingFromBehind)
{
  const auto plan = commit();
  aim(plan);
  ASSERT_TRUE(isKicking(step().front()));
  setBall(getDirection(plan) * -0.4, getDirection(plan) * 1.0);
  step();
  EXPECT_NE(session->getPhase(), Phase::KICKED);
}

TEST_F(AttackSessionTest, IgnoresKickByOpponent)
{
  const auto plan = commit();
  crane_msgs::msg::Kick enemy_kick;
  enemy_kick.is_kicker_friend = false;
  msg.game_analysis.ongoing_kick.push_back(enemy_kick);
  kick(plan);
  EXPECT_NE(session->getPhase(), Phase::KICKED);
}

// 自分が蹴っていないのにボールが受領点の方へ動いても、キックとはみなさない
TEST_F(AttackSessionTest, IgnoresBallMotionWithoutKickCommand)
{
  const auto plan = commit();
  session->time += 1.0;
  msg.robot_info_ours[0].pose.theta = M_PI;
  setBall(getDirection(plan) * 0.3, getDirection(plan) * 2.5);
  step();
  EXPECT_NE(session->getPhase(), Phase::KICKED);
}
class FreeKickTest : public AttackSessionTest
{
protected:
  using PlaySituation = crane_msgs::msg::PlaySituation;

  void SetUp() override
  {
    AttackSessionTest::SetUp();
    // 出し手は、近い順（同じ条件なら 1）に選ばれる
    msg.robot_info_ours[0].pose.x = -0.5;
    msg.play_situation.command.value = PlaySituation::OUR_DIRECT_FREE;
    history_path = std::filesystem::temp_directory_path() /
                   ("test_free_kick_history_" + std::to_string(::getpid()) + ".yaml");
    std::filesystem::remove(history_path);
    session->setSessionParameters({{"history_file_path", history_path.string()}});
    session->setAllocatedRobots({1});
  }

  void TearDown() override { std::filesystem::remove(history_path); }

  auto getHistory(uint8_t id) const -> SkillAssignmentHistory::Entry
  {
    return SkillAssignmentHistory(history_path).get(id);
  }

  auto findCommand(const std::vector<crane_msgs::msg::RobotCommand> & commands, uint8_t id) const
    -> std::optional<crane_msgs::msg::RobotCommand>
  {
    for (const auto & command : commands) {
      if (command.robot_id == id) {
        return command;
      }
    }
    return std::nullopt;
  }

  static auto isRunningFreeKicker(const crane_msgs::msg::RobotCommand & command) -> bool
  {
    return std::ranges::any_of(
      command.planning_factors, [](const auto & factor) { return factor.name == "free_kicker"; });
  }

  /// 1 を direction へ蹴る位置に置き、FreeKicker が蹴り始めるまで進める
  void startKick(const Vector2 & direction)
  {
    auto & kicker = msg.robot_info_ours[0].pose;
    kicker.x = msg.ball_info.position.x - 0.15 * direction.x();
    kicker.y = msg.ball_info.position.y - 0.15 * direction.y();
    kicker.theta = getAngle(direction);
    // FreeKicker が蹴る前に止まる時間（1 秒）は実時間で測られる
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      const auto command = findCommand(step(0.005), 1);
      ASSERT_TRUE(command);
      if (isKicking(*command)) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    FAIL() << "キックが始まらない";
  }

  auto getCost(uint8_t id) const -> double
  {
    return session->getRobotSuitabilityFunc()(wm->getOurRobot(id));
  }

  std::filesystem::path history_path;
};

TEST_F(FreeKickTest, PassContinuesIntoInplay)
{
  const auto plan = commit();
  EXPECT_EQ(plan.kicker_id, 1);
  startKick(getDirection(plan));
  ASSERT_EQ(session->getPhase(), Phase::COMMITTED);

  // ボールが少し動いて INPLAY になっても、Attacker に替えずに蹴り終える
  msg.play_situation.command.value = PlaySituation::INPLAY;
  const auto command = findCommand(step(), 1);
  ASSERT_TRUE(command);
  EXPECT_TRUE(isRunningFreeKicker(*command));
  EXPECT_TRUE(isKicking(*command));
  expectSamePass(plan);

  setBall(getDirection(plan) * 0.2, getDirection(plan) * 2.5);
  step();
  ASSERT_EQ(session->getPhase(), Phase::KICKED);
  // 受け手が触るまでは、成否を決めない
  EXPECT_EQ(getHistory(1).success, 0);
  const auto & receiver = msg.robot_info_ours[plan.receiver_id - 1].pose;
  setBall(Point(receiver.x - 0.11, receiver.y), Vector2::Zero());
  step();
  EXPECT_EQ(session->getLastResult().state, Plan::STATE_COMPLETED);
  EXPECT_EQ(getHistory(1).success, 1);
  EXPECT_LT(getCost(plan.receiver_id), getCost(1));
}

// 蹴り始めたら、成立しなくなっても止めない。止めるとボールを押してしまう
TEST_F(FreeKickTest, FinishesKickEvenWhenPassIsBlocked)
{
  const auto plan = commit();
  startKick(getDirection(plan));
  addEnemyOnPassLine(plan);
  for (int i = 0; i < 30; ++i) {
    const auto command = findCommand(step(), 1);
    ASSERT_TRUE(command);
    ASSERT_TRUE(isKicking(*command));
  }
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  expectSamePass(plan);
}

// 蹴れなかったら、止まったままにならず、別のロボットでやり直す
TEST_F(FreeKickTest, AnotherRobotRetriesWhenKickFails)
{
  const auto plan = commit();
  startKick(getDirection(plan));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (getEndReason().empty() && std::chrono::steady_clock::now() < deadline) {
    step();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(getEndReason(), "KICK_FAILED");
  EXPECT_EQ(getHistory(1).failure, 1);
  EXPECT_LT(std::min(getCost(2), getCost(3)), -100.0);
  EXPECT_GT(getCost(1), -100.0);
}

// 近くに味方がいるだけでは、選ばれた出し手のパスをやめない
TEST_F(FreeKickTest, FarKickerKeepsPassNextToCloserFriend)
{
  SkillAssignmentHistory(history_path).recordFailure(1);
  SkillAssignmentHistory(history_path).recordFailure(2);
  msg.robot_info_ours[0].pose.x = -1.5;
  msg.robot_info_ours[2].pose.x = -2.0;
  msg.robot_info_ours[2].pose.y = -2.5;
  step();
  // 選んだ出し手を割り当てるよう求める
  EXPECT_TRUE(session->needsReallocation());
  EXPECT_LT(getCost(3), getCost(1));
  session->setAllocatedRobots({3});
  step();
  ASSERT_EQ(session->getPhase(), Phase::COMMITTED);
  const auto plan = session->getPlan();
  EXPECT_EQ(plan.kicker_id, 3);
  stepFor(1.0);
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  expectSamePass(plan);
}

TEST_F(FreeKickTest, AllowsTimeToApproachBeforeTimeout)
{
  commit();
  stepFor(7.5);
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
  stepFor(0.6);
  EXPECT_EQ(getEndReason(), "TIMEOUT");
}

TEST_F(FreeKickTest, StopAbortsPassAndRecordsFailure)
{
  commit();
  msg.play_situation.command.value = PlaySituation::STOP;
  step();
  EXPECT_EQ(getEndReason(), "NOT_INPLAY");
  EXPECT_EQ(getHistory(1).failure, 1);
}

// 蹴り始める前に INPLAY になり、敵にボールを取られたら、通常プレーに戻る
TEST_F(FreeKickTest, ReturnsToNormalPlayWhenEnemyTakesBallBeforeKick)
{
  commit();
  msg.play_situation.command.value = PlaySituation::INPLAY;
  crane_msgs::msg::RobotInfo enemy;
  enemy.id = 1;
  enemy.available_vision = true;
  enemy.pose.x = 0.11;
  msg.robot_info_theirs.push_back(enemy);
  stepFor(0.3);
  ASSERT_EQ(session->getPhase(), Phase::DECIDE);
  const auto command = findCommand(step(), 1);
  ASSERT_TRUE(command);
  EXPECT_FALSE(isRunningFreeKicker(*command));
}

// 敵が隙間の片方の端にいるとき、隙間の中心でなく、反対の端から 3 度内側を狙う
TEST_F(FreeKickTest, ShotAimsAwayFromBlockingEnemyAndDoesNotFollowGap)
{
  msg.goal_size.y = 1.8;
  setBall(Point(2.0, 0.0), Vector2::Zero());
  msg.robot_info_ours[0].pose.x = 1.0;
  crane_msgs::msg::RobotInfo enemy;
  enemy.id = 1;
  enemy.available_vision = true;
  enemy.pose.x = 4.0;
  enemy.pose.y = 0.2;
  msg.robot_info_theirs.push_back(enemy);
  const auto theta = step().front().target_theta;
  const auto open = wm->getLargestAttackGoalAngleRangeFromPoint(wm->ball().pos);
  ASSERT_GT(open.angle_width, deg2rad(6.0));
  EXPECT_NEAR(theta, open.center_angle - open.angle_width * 0.5 + deg2rad(3.0), 1e-3);

  // 隙間が揺れても、回り込みの向きは変えない
  for (int i = 0; i < 20; ++i) {
    msg.robot_info_theirs[0].pose.y = i % 2 == 0 ? 0.1 : 0.2;
    ASSERT_NEAR(step().front().target_theta, theta, 1e-3);
  }
}

TEST_F(FreeKickTest, DoesNotShootThroughGapNarrowerThanSixDegrees)
{
  msg.goal_size.y = 0.6;  // 正面 6 m から約 5.7 度
  commit();
}

TEST_F(FreeKickTest, KickerDoesNotTouchBallAgainAfterShot)
{
  msg.goal_size.y = 1.8;
  startKick(Vector2(1.0, 0.0));
  ASSERT_EQ(session->getPhase(), Phase::DECIDE);
  msg.play_situation.command.value = PlaySituation::INPLAY;
  // 蹴り終えるまで、推薦が変わっても担当を替えない
  crane_msgs::msg::GameAnalysis analysis;
  analysis.recommended_attacker_id = 2;
  session->setGameAnalysis(analysis);
  auto commands = step();
  EXPECT_TRUE(isRunningFreeKicker(commands.front()));
  EXPECT_LT(getCost(1), getCost(2));

  setBall(Point(0.3, 0.0), Vector2(3.0, 0.0));
  stepFor(0.1);
  // ボールがそばに止まっても、ほかのロボットが触るまで担当に戻さない
  setBall(Point(0.3, 0.0), Vector2::Zero());
  analysis.recommended_attacker_id = 1;
  session->setGameAnalysis(analysis);
  for (int i = 0; i < 20; ++i) {
    commands = step();
    ASSERT_EQ(commands.size(), 1u);
    ASSERT_FALSE(isRunningFreeKicker(commands.front()));
    ASSERT_FALSE(isKicking(commands.front()));
    ASSERT_NEAR(
      commands.front().position_target_mode.front().target_x, msg.robot_info_ours[0].pose.x, 1e-3);
    ASSERT_GT(getCost(1), std::max(getCost(2), getCost(3)));
  }

  // 見失ったボールの最後の位置をほかのロボットが通っても、触ったことにはならない
  msg.robot_info_ours[1].pose.x = 0.41;
  msg.robot_info_ours[1].pose.y = 0.0;
  msg.ball_info.detected = false;
  step();
  EXPECT_GT(getCost(1), getCost(3));

  msg.ball_info.detected = true;
  step();
  EXPECT_LT(getCost(1), getCost(3));
  EXPECT_EQ(getHistory(1).success, 1);
}

TEST_F(FreeKickTest, DoubleTouchAfterKickIsRecordedAsFailure)
{
  msg.goal_size.y = 1.8;
  startKick(Vector2(1.0, 0.0));
  msg.play_situation.command.value = PlaySituation::INPLAY;
  setBall(Point(0.3, 0.0), Vector2(3.0, 0.0));
  stepFor(0.1);

  auto stopped = msg.play_situation;
  stopped.command.value = PlaySituation::STOP;
  robocup_ssl_msgs::msg::GameEvent event;
  event.type.value = robocup_ssl_msgs::msg::GameEventType::ATTACKER_DOUBLE_TOUCHED_BALL;
  event.event.attacker_double_touched_ball.by_team.value =
    wm->isYellow() ? robocup_ssl_msgs::msg::Team::YELLOW : robocup_ssl_msgs::msg::Team::BLUE;
  stopped.referee_raw.game_events.push_back(event);
  session->onDeactivated(stopped);
  EXPECT_EQ(getHistory(1).success, 0);
  EXPECT_EQ(getHistory(1).failure, 1);
}

TEST_F(FreeKickTest, KickJustBeforeStopIsRecordedAsSuccess)
{
  msg.goal_size.y = 1.8;
  startKick(Vector2(1.0, 0.0));
  setBall(Point(0.1, 0.0), Vector2(3.0, 0.0));
  step();  // FreeKicker が蹴れたと判断した周期
  session->onDeactivated(msg.play_situation);
  EXPECT_EQ(getHistory(1).success, 1);
  EXPECT_EQ(getHistory(1).failure, 0);
}

TEST_F(FreeKickTest, FallbackChipIsStableAndGivesWayToPass)
{
  // 味方が全員自陣にいて、パスもシュートもできない
  msg.robot_info_ours[1].pose.x = -4.0;
  msg.robot_info_ours[2].pose.x = -4.0;
  const auto theta = step().front().target_theta;
  for (int i = 0; i < 20; ++i) {
    msg.ball_info.position.y = i % 2 == 0 ? 0.005 : -0.005;
    ASSERT_NEAR(step().front().target_theta, theta, 0.01);
  }
  EXPECT_EQ(session->getPhase(), Phase::DECIDE);
  msg.robot_info_ours[1].pose.x = 2.5;
  step();
  EXPECT_EQ(session->getPhase(), Phase::COMMITTED);
}

TEST_F(FreeKickTest, FallbackIsChippedForward)
{
  msg.robot_info_ours[1].pose.x = -4.0;
  msg.robot_info_ours[2].pose.x = -4.0;
  startKick(Vector2(1.0, 0.0));
  const auto command = step().front();
  EXPECT_TRUE(command.chip_enable);
  EXPECT_NEAR(command.local_planner_config.target_chip_distance, 2.4, 1e-3);
}

// コーナーやタッチライン際のボールでも、計算が壊れず、パスを選べる
TEST_F(FreeKickTest, PlansFromFieldEdge)
{
  for (const auto & ball :
       {Point(5.8, 4.3), Point(5.8, -4.3), Point(0.0, 4.3), Point(-3.0, -4.3)}) {
    setBall(ball, Vector2::Zero());
    msg.robot_info_ours[0].pose.x = ball.x() - 0.5;
    msg.robot_info_ours[0].pose.y = ball.y() * 0.9;
    msg.robot_info_ours[1].pose.x = 3.0;
    msg.robot_info_ours[1].pose.y = std::copysign(1.5, ball.y());
    wm->update(msg);
    const auto candidate =
      planPass(*wm, wm->ball().pos, 1, [](int) { return true; }, PassPlannerConfig{});
    ASSERT_TRUE(candidate) << ball.transpose();
    EXPECT_TRUE(std::isfinite(candidate->evaluation.rating.score));
    EXPECT_TRUE(std::isfinite(candidate->evaluation.flight.kick_speed));
  }
}
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
