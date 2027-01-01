// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_robot_skills/goal_kick.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

namespace crane
{
class GoalKickAngleTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_goal_kick_angle");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    setEnemies({});
    side = std::copysign(1.0, wm->getAttackGoalCenter().x());
    ball = Point(wm->getAttackGoalCenter().x() - 4.0 * side, 0.0);
  }

  // 敵の位置は、ボールから見てゴールへ向かう向きを正とする
  void setEnemies(const std::vector<Point> & offsets)
  {
    crane_msgs::msg::WorldModel msg;
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.goal_size.x = 0.18;
    msg.goal_size.y = 1.8;
    msg.ball_info.detected = true;
    for (const auto & offset : offsets) {
      crane_msgs::msg::RobotInfo enemy;
      enemy.id = msg.robot_info_theirs.size();
      enemy.available_vision = true;
      enemy.pose.x = ball.x() + offset.x() * side;
      enemy.pose.y = offset.y();
      msg.robot_info_theirs.push_back(enemy);
    }
    wm->update(msg);
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  double side = 1.0;
  Point ball = Point::Zero();
};

// 隙間の片方の端に敵がいるときは、いつも反対の端から 3 度内側を狙う。
// 端は敵に接する線なので、丸め誤差で狙いが中央に戻らないことを、位置を細かく変えて確かめる。
TEST_F(GoalKickAngleTest, AimsAtFarEdgeWithoutFlicker)
{
  auto visualizer = std::make_shared<VisualizerMessageBuilder>("test_goal_kick_angle");
  for (int i = 0; i < 100; ++i) {
    setEnemies({Point(2.0 + 0.003 * i, 0.15 + 0.001 * i)});
    const auto open = wm->getLargestAttackGoalAngleRangeFromPoint(ball);
    const double aimed =
      skills::GoalKick::getBestAngleToShootFromPoint(deg2rad(3.0), ball, wm, visualizer);
    EXPECT_NEAR(
      std::abs(getAngleDiff(aimed, open.center_angle)), open.angle_width * 0.5 - deg2rad(3.0), 1e-6)
      << "i=" << i;
    EXPECT_LT(getNormVec(aimed).y(), getNormVec(open.center_angle).y()) << "i=" << i;
  }
}

// 両側が同じ条件（どちらもロボットか、どちらもポスト）なら、隙間の真ん中を狙う
TEST_F(GoalKickAngleTest, AimsAtCenterWhenBothEdgesAreAlike)
{
  auto visualizer = std::make_shared<VisualizerMessageBuilder>("test_goal_kick_angle");
  const double center = getAngle(wm->getAttackGoalCenter() - ball);
  for (const auto & enemies :
       {std::vector<Point>{}, std::vector<Point>{Point(2.0, 0.35), Point(2.0, -0.35)}}) {
    setEnemies(enemies);
    const double angle =
      skills::GoalKick::getBestAngleToShootFromPoint(deg2rad(1.0), ball, wm, visualizer);
    EXPECT_NEAR(getAngleDiff(angle, center), 0.0, 1e-3) << enemies.size();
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
