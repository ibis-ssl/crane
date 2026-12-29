// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_msg_wrappers/pass_planner.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_physics/ball_physics_model.hpp>
#include <memory>

namespace crane
{
class PassPlannerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_pass_planner");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.goal_size.y = 1.8;
    msg.on_positive_half = false;
    msg.ball_info.detected = true;
    addFriend(1, 0, 0);
    addFriend(2, 3, 2);
    addFriend(3, 3, -2);
    config.min_score = 0.1;
  }

  void addFriend(uint8_t id, double x, double y)
  {
    crane_msgs::msg::RobotInfo robot;
    robot.id = id;
    robot.available_vision = true;
    robot.available_feedback = true;
    robot.pose.x = x;
    robot.pose.y = y;
    msg.robot_info_ours.push_back(robot);
  }

  auto plan(const std::function<bool(int)> & can_receive = [](int) { return true; })
    -> std::optional<PassCandidate>
  {
    wm->update(msg);
    return planPass(*wm, Point(0, 0), 1, can_receive, config);
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  PassPlannerConfig config;
};

TEST_F(PassPlannerTest, ScoresWithTheFlightUsedForFeasibility)
{
  const auto best = plan();
  ASSERT_TRUE(best);
  PassRatingConfig rating_config;
  rating_config.straight_flight = StraightPassFlight{
    best->evaluation.flight.kick_speed, wm->ball().getPhysicsModel()->getDeceleration()};
  const auto rating = ratePassCandidate(wm.get(), Point(0, 0), best->receive_point, rating_config);
  EXPECT_NEAR(best->evaluation.rating.score, rating.score, 1e-9);
}

TEST_F(PassPlannerTest, ChoosesReceiverOnlyFromAllowedRobots)
{
  for (const int allowed : {2, 3}) {
    const auto best = plan([&](int id) { return id == allowed; });
    ASSERT_TRUE(best);
    EXPECT_EQ(best->receiver_id, allowed);
  }
  EXPECT_FALSE(plan([](int) { return false; }));
}

// 評価できる点が少なくても、2 人目の受け手まで調べる。
// 受け手3は近くに置く。遠いと飛行時間が延び、離れた敵にも経路へ入られる。
TEST_F(PassPlannerTest, LimitedSearchStillReachesSecondReceiver)
{
  config.max_candidates = 2;
  msg.robot_info_ours[2].pose.x = 1.5;
  msg.robot_info_ours[2].pose.y = -1.0;
  crane_msgs::msg::RobotInfo enemy;
  enemy.id = 1;
  enemy.available_vision = true;
  enemy.pose = msg.robot_info_ours[1].pose;
  msg.robot_info_theirs.push_back(enemy);
  const auto best = plan();
  ASSERT_TRUE(best);
  EXPECT_EQ(best->receiver_id, 3);
}

// 別の味方が先に触れる受領点は使わない
TEST_F(PassPlannerTest, RejectsPointThatAnotherFriendReachesFirst)
{
  const auto original = plan();
  ASSERT_TRUE(original);
  const auto pose = msg.robot_info_ours[original->receiver_id - 1].pose;
  addFriend(4, pose.x, pose.y);
  const auto best = plan([](int id) { return id != 4; });
  EXPECT_TRUE(!best || best->receiver_id != original->receiver_id);
}

TEST_F(PassPlannerTest, KeepsReceivePointAwayFromFieldBoundary)
{
  msg.robot_info_ours[1].pose.y = 4.3;
  const auto best = plan([](int id) { return id == 2; });
  ASSERT_TRUE(best);
  EXPECT_LE(best->receive_point.y(), 4.0 + 1e-6);
}

// 出し手がボールから遠いほど、蹴るまでの時間が延び、受け手は遠くまで走れる
TEST_F(PassPlannerTest, ReceiverRunsWhileKickerApproachesBall)
{
  const Point target(2.0, 0.0);
  msg.robot_info_ours[1].pose.x = 2.0;
  msg.robot_info_ours[1].pose.y = 2.0;
  const auto evaluate_from = [&](double kicker_x) {
    msg.robot_info_ours[0].pose.x = kicker_x;
    wm->update(msg);
    auto lead_config = config;
    lead_config.kick_lead_time = estimateKickLeadTime(*wm, Point(0, 0), 1, target);
    return evaluatePass(*wm, Point(0, 0), 1, 2, target, lead_config);
  };
  const auto ready = evaluate_from(-0.11);
  const auto away = evaluate_from(-0.6);
  EXPECT_GT(away.kick_lead_time, ready.kick_lead_time);
  EXPECT_EQ(ready.failure, PassFailure::RECEIVER_LATE);
  EXPECT_EQ(away.failure, PassFailure::NONE);
}

TEST_F(PassPlannerTest, KickLeadTimeIsLimited)
{
  msg.robot_info_ours[0].pose.x = -5.0;
  wm->update(msg);
  EXPECT_LE(estimateKickLeadTime(*wm, Point(0, 0), 1, Point(2, 0)), 1.0);
}

// 蹴るまでに敵が線へ寄るなら、そのぶん敵の余裕を小さく見る。離れていく敵を、いないとはみなさない
TEST_F(PassPlannerTest, EnemyAlsoMovesBeforeKick)
{
  // 遠いパスは飛行時間が長く、離れた敵にも余裕がなくなる
  const Point target(1.5, 1.0);
  msg.robot_info_ours[1].pose.x = target.x();
  msg.robot_info_ours[1].pose.y = target.y();
  const auto intercept_score = [&](double velocity_y, double kick_lead_time) {
    crane_msgs::msg::RobotInfo enemy;
    enemy.id = 1;
    enemy.available_vision = true;
    enemy.pose.x = 0.1;
    enemy.pose.y = 1.5;
    enemy.velocity.y = velocity_y;
    msg.robot_info_theirs = {enemy};
    wm->update(msg);
    auto lead_config = config;
    lead_config.kick_lead_time = kick_lead_time;
    return evaluatePass(*wm, Point(0, 0), 1, 2, target, lead_config).rating.intercept_score;
  };
  ASSERT_GT(intercept_score(-0.5, 0.0), 0.0);
  EXPECT_LT(intercept_score(-0.5, 0.5), intercept_score(-0.5, 0.0));
  EXPECT_DOUBLE_EQ(intercept_score(0.5, 0.5), intercept_score(0.5, 0.0));
}

TEST_F(PassPlannerTest, RequiresEnemySlackForNewPass)
{
  crane_msgs::msg::RobotInfo enemy;
  enemy.id = 1;
  enemy.available_vision = true;
  enemy.pose.x = 1.5;
  enemy.pose.y = 0.0;
  msg.robot_info_theirs = {enemy};
  config.min_score = 0.0;
  const auto best = plan();
  EXPECT_TRUE(!best || best->evaluation.rating.intercept_score >= config.min_enemy_slack);
  config.min_enemy_slack = 2.0;
  EXPECT_FALSE(plan());
}

TEST_F(PassPlannerTest, ReportsWhyPassIsRejected)
{
  const auto reason = [&](const Point & target) {
    wm->update(msg);
    return getRejectionReason(
      evaluatePass(*wm, Point(0, 0), 1, 2, target, config), config.min_score);
  };
  const Point target(1.5, 1.0);
  msg.robot_info_ours[1].pose.x = target.x();
  msg.robot_info_ours[1].pose.y = target.y();
  EXPECT_EQ(reason(target), "");
  EXPECT_EQ(reason(Point(-3, 2)), "BAD_RECEIVE_POINT");
  EXPECT_EQ(reason(Point(0.5, -2)), "RECEIVER_LATE");
  addFriend(4, 0.75, 0.5);
  EXPECT_EQ(reason(target), "FRIEND_FIRST");
  msg.robot_info_ours.pop_back();
  crane_msgs::msg::RobotInfo enemy;
  enemy.id = 1;
  enemy.available_vision = true;
  enemy.pose.x = 0.75;
  enemy.pose.y = 0.5;
  msg.robot_info_theirs.push_back(enemy);
  EXPECT_EQ(reason(target), "ENEMY_INTERCEPT");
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
