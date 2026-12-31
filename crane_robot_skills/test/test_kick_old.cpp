// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <crane_geometry/geometry_operations.hpp>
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
// 球を前に付けたまま、球を押さずに向きを変えて蹴る
TEST(KickOldTest, TurnsAroundBallInFront)
{
  auto node = std::make_shared<rclcpp::Node>("test_kick_old_pivot");
  auto wm = std::make_shared<WorldModelWrapper>(*node, false);
  crane_msgs::msg::WorldModel msg;
  msg.field_info.x = 12;
  msg.field_info.y = 9;
  msg.ball_info.detected = true;
  crane_msgs::msg::RobotInfo robot;
  robot.id = 0;
  robot.available_vision = true;
  msg.robot_info_ours.push_back(robot);
  auto & pose = msg.robot_info_ours.front().pose;

  for (const double turn_deg : {-170.0, -90.0, -45.0, 45.0, 90.0, 170.0}) {
    SCOPED_TRACE(turn_deg);
    // 球は原点。機体は正面に球を付けている
    pose.theta = 0.0;
    pose.x = -0.1;
    pose.y = 0.0;
    wm->update(msg);
    skills::KickOld skill(0, wm);
    skill.setParameter("enable_pivot_turn", true);
    skill.setParameter("target", Point(3.0 * getNormVec(deg2rad(turn_deg))));

    constexpr double DT = 0.01;
    double min_distance = 1.0;
    double max_distance = 0.0;
    double max_lateral = 0.0;
    bool is_kicking = false;
    bool has_pivoted = false;
    // 向きは速く変わるが、位置は加速の限界のために遅れて動く機体。
    // 対戦では、向きだけが先に変わって、球が正面から横へ外れていた
    Vector2 velocity = Vector2::Zero();
    for (int i = 0; i < 150 && !is_kicking; ++i) {
      msg.robot_info_ours.front().velocity.x = velocity.x();
      msg.robot_info_ours.front().velocity.y = velocity.y();
      wm->update(msg);
      skill.run();
      has_pivoted |= skill.getCurrentState() == skills::KickOldState::PIVOT_TURN;
      const auto command = skill.getRobotCommand();
      const auto & target = command.position_target_mode.front();
      const Point position(pose.x, pose.y);
      min_distance = std::min(min_distance, position.norm());
      max_distance = std::max(max_distance, position.norm());
      max_lateral = std::max(max_lateral, std::abs(position.dot(getNormVec(pose.theta + M_PI_2))));
      is_kicking = command.kick_power > 0.0f;

      constexpr double ACCELERATION = 4.0;
      double max_speed = 5.0;
      for (const auto & factor : command.local_planner_config.max_velocity_factors) {
        max_speed = std::min(max_speed, static_cast<double>(factor.value));
      }
      const Vector2 to_target = Point(target.target_x, target.target_y) - position;
      const Vector2 target_velocity =
        to_target.norm() > 1e-6
          ? Vector2(
              to_target.normalized() *
              std::min(
                {to_target.norm() * 10.0, std::sqrt(2.0 * ACCELERATION * to_target.norm()),
                 max_speed}))
          : Vector2(Vector2::Zero());
      velocity += clampNorm(target_velocity - velocity, ACCELERATION * DT);
      pose.x += velocity.x() * DT;
      pose.y += velocity.y() * DT;
      pose.theta = normalizeAngle(
        pose.theta +
        std::clamp(getAngleDiff(command.target_theta, pose.theta) * 10.0, -10.0, 10.0) * DT);
    }
    EXPECT_TRUE(has_pivoted);
    EXPECT_TRUE(is_kicking);
    EXPECT_GT(min_distance, 0.08);
    EXPECT_LT(max_distance, 0.13);
    EXPECT_LT(max_lateral, 0.04);  // 球がドリブラーの幅に収まっている
    EXPECT_NEAR(getAngleDiff(pose.theta, deg2rad(turn_deg)), 0.0, deg2rad(4.0));
  }
}

// 敵に押されるなどして回れなければ、旋回を繰り返さず、これまでの回り込みに戻る
TEST(KickOldTest, DoesNotRestartPivotAfterTimeout)
{
  using State = skills::KickOldState;
  auto node = std::make_shared<rclcpp::Node>("test_kick_old_timeout");
  auto wm = std::make_shared<WorldModelWrapper>(*node, false);
  crane_msgs::msg::WorldModel msg;
  msg.field_info.x = 12;
  msg.field_info.y = 9;
  msg.ball_info.detected = true;
  crane_msgs::msg::RobotInfo robot;
  robot.id = 0;
  robot.available_vision = true;
  robot.pose.x = -0.1;
  msg.robot_info_ours.push_back(robot);
  wm->update(msg);
  skills::KickOld skill(0, wm);
  skill.setParameter("enable_pivot_turn", true);
  skill.setParameter("target", Point(0.0, 3.0));
  skill.run();
  ASSERT_EQ(skill.getCurrentState(), State::PIVOT_TURN);
  std::this_thread::sleep_for(std::chrono::milliseconds(1600));
  for (int i = 0; i < 5; ++i) {
    skill.run();
    EXPECT_EQ(skill.getCurrentState(), State::AROUND_BALL_AND_KICK);
  }

  // 球が一度離れたら、また旋回できる
  msg.robot_info_ours.front().pose.x = -0.3;
  wm->update(msg);
  skill.run();
  msg.robot_info_ours.front().pose.x = -0.1;
  wm->update(msg);
  skill.run();
  EXPECT_EQ(skill.getCurrentState(), State::PIVOT_TURN);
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
