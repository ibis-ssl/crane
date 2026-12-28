// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_skills/kick_old.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
// ボールの真後ろで、機体の向きだけが左右にずれているとき、押し込む量は左右で同じになる。
// 向きが合っていないうちは、合っているときより控えめに進む。
TEST(KickOldTest, AdvanceIsSymmetricForHeadingError)
{
  auto node = std::make_shared<rclcpp::Node>("test_kick_old");
  auto wm = std::make_shared<WorldModelWrapper>(*node, false);
  crane_msgs::msg::WorldModel msg;
  msg.field_info.x = 12;
  msg.field_info.y = 9;
  msg.ball_info.detected = true;
  crane_msgs::msg::RobotInfo robot;
  robot.id = 0;
  robot.available_vision = true;
  robot.pose.x = -0.2;
  msg.robot_info_ours.push_back(robot);
  wm->update(msg);
  skills::KickOld skill(0, wm);
  skill.setParameter("target", Point(5.0, 0.0));

  const auto targetX = [&](double theta) {
    msg.robot_info_ours.front().pose.theta = theta;
    wm->update(msg);
    skill.run();
    return skill.getRobotCommand().position_target_mode.front().target_x;
  };
  const auto aligned = targetX(0.0);
  EXPECT_NEAR(targetX(0.5), targetX(-0.5), 1e-6);
  EXPECT_LT(targetX(0.5), aligned - 0.1);
  EXPECT_LT(targetX(-0.5), aligned - 0.1);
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
