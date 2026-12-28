// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 自陣のエリアの近くに立つ役割の目標が、局所経路計画の余白の内側に入らないことを確かめる。

#include <gtest/gtest.h>

#include <crane_msg_wrappers/play_situation_wrapper.hpp>
#include <crane_robot_skills/marker.hpp>
#include <crane_robot_skills/second_threat_defender.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace crane
{
class PenaltyAreaTargets : public ::testing::TestWithParam<bool>
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_penalty_area_targets");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.goal_size.y = 1.8;
    msg.ball_info.detected = true;
    if (GetParam()) {
      msg.play_situation.command.value = crane_msgs::msg::PlaySituation::STOP;
      msg.play_situation.referee_raw.command.value = robocup_ssl_msgs::msg::RefereeCommand::STOP;
    } else {
      msg.play_situation.command.value = crane_msgs::msg::PlaySituation::INPLAY;
    }
    crane_msgs::msg::RobotInfo robot;
    robot.id = 0;
    robot.available_vision = true;
    msg.robot_info_ours.push_back(robot);
    msg.robot_info_theirs.push_back(robot);
    wm->update(msg);
    margin = getPenaltyAreaMargin(msg.play_situation).ours;
  }

  template <typename Skill>
  auto getTarget(Skill & skill) -> Point
  {
    skill.run();
    const auto target = skill.getRobotCommand().position_target_mode.front();
    return {target.target_x, target.target_y};
  }

  /// 経路計画と同じ広げ方をしたエリアの、内側に入っているか（境界の上は含めない）
  auto isInsideMargin(const Point & p) const -> bool
  {
    return wm->point_checker.isFriendPenaltyArea(p, margin - 1e-3);
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  double margin = 0.0;
};

TEST_P(PenaltyAreaTargets, SecondThreatDefender)
{
  skills::SecondThreatDefender skill(0, wm);
  EXPECT_FALSE(isInsideMargin(getTarget(skill)));
}

TEST_P(PenaltyAreaTargets, Marker)
{
  const double side = wm->getOurSideSign();
  for (const std::string mode : {"penalty_area", "save_goal"}) {
    for (const double distance : {0.3, 0.8, 1.5}) {
      SCOPED_TRACE(mode + " " + std::to_string(distance));
      const Point enemy((4.2 - distance) * side, 0.5);
      msg.robot_info_theirs.front().pose.x = enemy.x();
      msg.robot_info_theirs.front().pose.y = enemy.y();
      wm->update(msg);
      skills::Marker skill(0, wm);
      skill.setParameter("mark_mode", mode);
      // 目標の近くに来るまで動かし、最後に向かう点を見る
      Point target = Point::Zero();
      for (int i = 0; i < 20; ++i) {
        target = getTarget(skill);
        msg.robot_info_ours.front().pose.x = target.x();
        msg.robot_info_ours.front().pose.y = target.y();
        wm->update(msg);
      }
      EXPECT_FALSE(isInsideMargin(target)) << target.x() << ", " << target.y();
    }
  }
}

// INPLAY では、敵がエリアのすぐ外にいても、敵とゴールの間を守る
TEST_P(PenaltyAreaTargets, MarkerStaysOnGoalSideInPlay)
{
  if (GetParam()) {
    GTEST_SKIP() << "STOP ではエリアから離れるほうを優先する";
  }
  const double side = wm->getOurSideSign();
  msg.robot_info_theirs.front().pose.x = (4.2 - 0.12) * side;
  msg.robot_info_theirs.front().pose.y = 0.5;
  wm->update(msg);
  for (const std::string mode : {"penalty_area", "save_goal"}) {
    skills::Marker skill(0, wm);
    skill.setParameter("mark_mode", mode);
    msg.robot_info_ours.front().pose.x = (4.2 - 0.12) * side;
    msg.robot_info_ours.front().pose.y = 0.5;
    wm->update(msg);
    EXPECT_GT(getTarget(skill).x() * side, 4.2 - 0.12) << mode;
  }
}

INSTANTIATE_TEST_SUITE_P(StopAndInplay, PenaltyAreaTargets, ::testing::Bool());
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
