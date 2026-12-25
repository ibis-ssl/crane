// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_robot_skills/free_kicker.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
// 敵が、空いている範囲の片方の端の近くにいるとき、範囲の中心でなく、
// 反対の端から 3 度内側を狙う。
TEST(FreeKickerTest, AimsAwayFromBlockingEnemy)
{
  auto node = std::make_shared<rclcpp::Node>("test_free_kicker");
  auto wm = std::make_shared<WorldModelWrapper>(*node, false);
  crane_msgs::msg::WorldModel msg;
  msg.field_info.x = 12;
  msg.field_info.y = 9;
  msg.penalty_area_size.x = 1.8;
  msg.penalty_area_size.y = 3.6;
  msg.goal_size.x = 0.18;
  msg.goal_size.y = 1.8;
  msg.ball_info.detected = true;
  crane_msgs::msg::RobotInfo robot;
  robot.id = 0;
  robot.available_vision = true;
  msg.robot_info_ours.push_back(robot);
  wm->update(msg);

  // ボールは攻める側のゴールの正面 4 m。敵はボールから 2 m 先と、上側のポストの手前
  const Point goal = wm->getAttackGoalCenter();
  const double side = std::copysign(1.0, goal.x());
  const Point ball(goal.x() - 4.0 * side, 0.0);
  msg.ball_info.position.x = ball.x();
  msg.robot_info_ours.front().pose.x = ball.x() - 1.0 * side;
  const auto add_enemy = [&](uint8_t id, double distance, double y) {
    crane_msgs::msg::RobotInfo enemy;
    enemy.id = id;
    enemy.available_vision = true;
    enemy.pose.x = ball.x() + distance * side;
    enemy.pose.y = y;
    msg.robot_info_theirs.push_back(enemy);
  };
  add_enemy(0, 2.03, 0.25);
  add_enemy(1, 3.57, 1.18);
  wm->update(msg);

  const auto open = wm->getLargestAttackGoalAngleRangeFromPoint(ball);
  ASSERT_GT(open.angle_width, deg2rad(6.0));

  skills::FreeKicker skill(0, wm);
  skill.run();
  const double aimed = skill.getRobotCommand().target_theta;
  EXPECT_NEAR(
    std::abs(getAngleDiff(aimed, open.center_angle)), open.angle_width * 0.5 - deg2rad(3.0), 1e-3);
  // 敵（y > 0）と反対の側を向く
  EXPECT_LT(getNormVec(aimed).y(), getNormVec(open.center_angle).y());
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
