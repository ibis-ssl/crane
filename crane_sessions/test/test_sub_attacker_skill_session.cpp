// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 確定したパスの線を、SubAttacker の待ち位置が邪魔しないことを確かめる。

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_sessions/sub_attacker_skill_session.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>

namespace crane
{
class SubAttackerSkillSessionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_sub_attacker_skill_session");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.goal_size.y = 1.8;
    msg.ball_info.detected = true;
    crane_msgs::msg::RobotInfo robot;
    robot.available_vision = true;
    msg.robot_info_ours.push_back(robot);
    wm->update(msg);
    session = std::make_unique<SubAttackerSkillSession>(wm, *node);
  }

  void placeRobot(const Point & position)
  {
    msg.robot_info_ours.front().pose.x = position.x();
    msg.robot_info_ours.front().pose.y = position.y();
    wm->update(msg);
  }

  void allocate()
  {
    session->prepareAllocation(1);
    session->setAllocatedRobots({0});
  }

  auto getTarget() -> Point
  {
    const auto commands = session->getPositionCommands().robot_commands;
    const auto & target = commands.front().position_target_mode.front();
    return {target.target_x, target.target_y};
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::unique_ptr<SubAttackerSkillSession> session;
};

// パスが確定したら、次の割当や探し直す間隔を待たずに、線を邪魔しない位置へ変える
TEST_F(SubAttackerSkillSessionTest, LeavesBlockedPositionImmediately)
{
  const Point robot(1.0, 1.0);
  placeRobot(robot);
  allocate();
  const Point preferred = getTarget();

  wm->pass_line = Segment{Point(0.0, 0.0), preferred};
  const Point target = getTarget();
  EXPECT_GT((target - preferred).norm(), 0.5);
  EXPECT_GT((target - robot).norm(), 0.1);
  EXPECT_TRUE(wm->isClearOfPass(robot, target));

  // 次の割当でも、線を邪魔する位置へ戻さない
  allocate();
  EXPECT_LT((getTarget() - target).norm(), 1e-3);
}

// 機体が決まる前の割当でも、線に近い位置を基準に機体を選ばない
TEST_F(SubAttackerSkillSessionTest, SelectsRobotForPositionOffPass)
{
  session->prepareAllocation(1);
  const auto get_cost = [&](const Point & position) {
    placeRobot(position);
    return session->getRobotSuitabilityFunc()(wm->getOurRobot(0));
  };
  placeRobot(Point(1.0, 1.0));
  session->setAllocatedRobots({0});
  const Point preferred = getTarget();
  EXPECT_LT(get_cost(preferred), 1e-3);

  session = std::make_unique<SubAttackerSkillSession>(wm, *node);
  wm->pass_line = Segment{Point(0.0, 0.0), preferred};
  session->prepareAllocation(1);
  EXPECT_GT(get_cost(preferred), 0.5);
}

// 行ける位置がなければ、線の外で待つ
TEST_F(SubAttackerSkillSessionTest, WaitsOffPassWithoutUsablePosition)
{
  // フィールドの中のどこも、線から 0.6 m 以上離れない広さ
  msg.field_info.x = 1;
  msg.field_info.y = 1;
  msg.penalty_area_size.x = 0;
  msg.penalty_area_size.y = 0;
  const Point robot(0.1, 0.2);
  placeRobot(robot);
  wm->pass_line = Segment{Point(-0.5, 0.0), Point(0.5, 0.0)};
  allocate();
  EXPECT_LT((getTarget() - wm->getWaitPointOffPass(robot)).norm(), 1e-3);
}

// 線の外側がフィールドの外なら、出ていかずに、行ける待ち位置へ向かう
TEST_F(SubAttackerSkillSessionTest, DoesNotLeaveFieldToAvoidPass)
{
  msg.ball_info.position.y = 4.2;
  const Point robot(1.0, 4.4);
  placeRobot(robot);
  wm->pass_line = Segment{Point(0.0, 4.2), Point(2.0, 4.2)};
  ASSERT_FALSE(wm->point_checker.isFieldInside(wm->getWaitPointOffPass(robot)));
  allocate();
  EXPECT_TRUE(wm->point_checker.isFieldInside(getTarget()));
}

// 割当が定期的に来なくても、ボールが大きく動けば待ち位置を変える
TEST_F(SubAttackerSkillSessionTest, FollowsBallWithoutReallocation)
{
  msg.ball_info.position.x = 1.0;
  placeRobot(Point(3.0, 1.5));
  allocate();
  const Point first = getTarget();
  std::this_thread::sleep_for(std::chrono::milliseconds(350));  // 探し直す間隔（0.3 秒）を空ける
  msg.ball_info.position.y = 3.0;
  wm->update(msg);
  EXPECT_GT((getTarget() - first).norm(), 0.5);
}

// 飛んでいるパスの線の上にいたら、軌道から離れる動きの途中で止まらず、線の外まで出る
TEST_F(SubAttackerSkillSessionTest, LeavesPassLineCompletely)
{
  const double side = wm->getAttackGoalCenter().x() > 0.0 ? 1.0 : -1.0;
  const Point receive_point(2.0 * side, 0.0);
  Point robot(0.0, 0.1);
  msg.ball_info.velocity.x = 2.0 * side;
  msg.ball_info.state = crane_msgs::msg::BallInfo::ROLLING;
  for (double x = -1.5; x < 1.5; x += 0.02) {
    msg.ball_info.position.x = x * side;
    placeRobot(robot);
    wm->pass_line = Segment{Point(x * side, 0.0), receive_point};
    allocate();
    const Vector2 move = getTarget() - robot;
    robot += move.normalized() * std::min(0.015, move.norm());  // 1.5 m/s
  }
  EXPECT_GE(getClosestPointAndDistance(robot, *wm->pass_line).distance, 0.59);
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
