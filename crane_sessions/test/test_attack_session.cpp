// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 確定したパスが、蹴るか中断の条件に当てはまるまで変わらないことを確かめる。

#include <gtest/gtest.h>

#include <crane_sessions/attack_session.hpp>
#include <memory>
#include <string>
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
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
