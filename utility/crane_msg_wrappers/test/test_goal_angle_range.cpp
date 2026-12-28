// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

namespace crane
{
class GoalAngleRangeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_goal_angle_range");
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

// ボールの後ろにいる敵は、どれだけ近くてもゴールを塞がない
TEST_F(GoalAngleRangeTest, EnemyBehindBallDoesNotBlock)
{
  const double open = wm->getLargestAttackGoalAngleRangeFromPoint(ball).angle_width;
  ASSERT_NEAR(open, 2.0 * std::atan(0.9 / 4.0), 1e-6);
  for (const double distance : {0.05, 0.1, 0.12, 0.5, 1.0, 2.0, 2.5, 3.0, 4.0}) {
    setEnemies({Point(-distance, 0.0)});
    EXPECT_NEAR(wm->getLargestAttackGoalAngleRangeFromPoint(ball).angle_width, open, 1e-6)
      << "distance=" << distance;
  }
}

// 正面の敵は、距離によらず、今の位置で見える幅だけを塞ぐ。
// 途中で計算の仕方が切り替わると、開口に段差ができる
TEST_F(GoalAngleRangeTest, EnemyInFrontBlocksItsOwnWidth)
{
  ball = Point(wm->getAttackGoalCenter().x() - 6.0 * side, 0.0);
  for (const double distance : {1.0, 2.0, 3.0, 4.0, 4.1, 4.2, 5.0}) {
    setEnemies({Point(distance, 0.0)});
    EXPECT_NEAR(
      wm->getLargestAttackGoalAngleRangeFromPoint(ball).angle_width,
      std::atan(0.9 / 6.0) - std::asin(0.1 / distance), 1e-6)
      << "distance=" << distance;
  }
}

// ボールに触れている正面の敵は、ゴールをすべて塞ぐ
TEST_F(GoalAngleRangeTest, EnemyTouchingBallInFrontBlocksAll)
{
  for (const double distance : {0.05, 0.1}) {
    setEnemies({Point(distance, 0.0)});
    EXPECT_NEAR(wm->getLargestAttackGoalAngleRangeFromPoint(ball).angle_width, 0.0, 1e-6);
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
