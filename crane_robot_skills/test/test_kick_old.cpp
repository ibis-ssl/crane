// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_skills/kick_old.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>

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
// 球のそばを回る間は蹴らず、向きがそろってから蹴る
TEST(KickOldTest, OrbitsBallWithoutKickingUntilAligned)
{
  auto node = std::make_shared<rclcpp::Node>("test_kick_old_orbit");
  auto wm = std::make_shared<WorldModelWrapper>(*node, false);
  crane_msgs::msg::WorldModel msg;
  msg.field_info.x = 12;
  msg.field_info.y = 9;
  msg.ball_info.detected = true;
  crane_msgs::msg::RobotInfo robot;
  robot.id = 0;
  robot.available_vision = true;
  msg.robot_info_ours.push_back(robot);
  wm->update(msg);
  skills::KickOld skill(0, wm);
  skill.setParameter("target", Point(0.0, 5.0));
  skill.setParameter("orbit_ball", true);

  // 球は原点。球から見て、蹴る向き（90°）から position_deg だけ手前の位置にいる
  const auto kickPower = [&](double position_deg, double theta_deg) {
    const Point position = -0.11 * getNormVec(deg2rad(90.0 - position_deg));
    auto & pose = msg.robot_info_ours.front().pose;
    pose.x = position.x();
    pose.y = position.y();
    pose.theta = deg2rad(theta_deg);
    wm->update(msg);
    skill.run();
    return skill.getRobotCommand().kick_power;
  };
  EXPECT_FLOAT_EQ(kickPower(90.0, 0.0), 0.0f);
  EXPECT_GT(skill.getRobotCommand().dribble_power, 0.0f);
  // 位置は蹴ってよい範囲に入ったが、向きがまだそろっていない
  EXPECT_FLOAT_EQ(kickPower(10.0, 80.0), 0.0f);
  EXPECT_GT(kickPower(2.0, 89.0), 0.0f);

  // 球の横速度を打ち消す分だけ、狙う向きは補正される（ここでは 90° から約 15° 手前）。
  // 補正した向きにそろっても、蹴ってよい位置に入るまでは、蹴らずに回り続ける。
  // 目標球速で蹴るときは kick_power が 0 のままなので、指令の有無は別の項目で見る
  skill.setParameter("use_target_kick_speed", true);
  skill.setParameter("target_kick_speed", 3.0);
  const auto isKicking = [&]() {
    return static_cast<bool>(skill.getRobotCommand().local_planner_config.kick_power_override);
  };
  kickPower(90.0, 0.0);
  EXPECT_FALSE(isKicking());
  msg.ball_info.velocity.x = 0.9;
  kickPower(-22.0, 105.0);
  EXPECT_FALSE(isKicking());
  EXPECT_GT(skill.getRobotCommand().dribble_power, 0.0f);
  msg.ball_info.velocity.x = 0.0;
  kickPower(2.0, 89.0);
  EXPECT_TRUE(isKicking());
  skill.setParameter("use_target_kick_speed", false);

  // 転がってくる球でも、先に回り始める
  msg.ball_info.velocity.x = -2.0;
  kickPower(90.0, 0.0);
  EXPECT_GT(skill.getRobotCommand().dribble_power, 0.0f);
  msg.ball_info.velocity.x = 0.0;
  EXPECT_GT(kickPower(2.0, 89.0), 0.0f);

  // 回り始めた後に球が弾かれて離れたら、回り続けずに従来の動きへ戻る
  EXPECT_FLOAT_EQ(kickPower(90.0, 0.0), 0.0f);
  EXPECT_GT(skill.getRobotCommand().dribble_power, 0.0f);
  msg.ball_info.velocity.x = 2.0;
  kickPower(90.0, 0.0);
  EXPECT_FLOAT_EQ(skill.getRobotCommand().dribble_power, 0.0f);
  msg.ball_info.velocity.x = 0.0;

  // 途中で長く中断したら、前の回り込みの時間を引き継がず、初めから回る
  EXPECT_FLOAT_EQ(kickPower(90.0, 0.0), 0.0f);
  std::this_thread::sleep_for(std::chrono::milliseconds(2100));
  EXPECT_FLOAT_EQ(kickPower(90.0, 0.0), 0.0f);
  EXPECT_GT(skill.getRobotCommand().dribble_power, 0.0f);

  // 時間切れになったら回り続けず、球の後ろへ着いても、向きがそろうまでは蹴らない
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(2100)) {
    kickPower(90.0, 0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_FLOAT_EQ(skill.getRobotCommand().dribble_power, 0.0f);
  EXPECT_FLOAT_EQ(kickPower(10.0, 60.0), 0.0f);
  // 球の横速度で補正した向きにそろっても、蹴ってよい位置に入っていなければ、解除しない
  skill.setParameter("use_target_kick_speed", true);
  msg.ball_info.velocity.x = 0.9;
  kickPower(-22.0, 105.0);
  kickPower(-18.0, 125.0);
  EXPECT_FALSE(isKicking());
  msg.ball_info.velocity.x = 0.0;
  skill.setParameter("use_target_kick_speed", false);
  EXPECT_GT(kickPower(10.0, 85.0), 0.0f);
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
