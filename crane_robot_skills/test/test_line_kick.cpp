// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <chrono>
#include <crane_robot_skills/kick_old.hpp>
#include <crane_robot_skills/line_kick.hpp>
#include <memory>
#include <thread>

namespace crane
{
// LineKick が実際に出す指令を、同じ command を使い回しながら周期をまたいで確かめる。
// ボールは原点、キック方向は +x
class LineKickTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_line_kick");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.ball_info.detected = true;
    crane_msgs::msg::RobotInfo robot;
    robot.id = 0;
    robot.available_vision = true;
    robot.available_feedback = true;
    msg.robot_info_ours.push_back(robot);
    wm->update(msg);
    skill = std::make_shared<skills::LineKick>(0, wm);
    skill->setParameter("target", Point(5.0, 0.0));
    skill->setParameter("kick_power", 0.5);
  }

  crane_msgs::msg::RobotCommand runAt(double x, double y, double theta = 0.0)
  {
    msg.robot_info_ours.front().pose.x = x;
    msg.robot_info_ours.front().pose.y = y;
    msg.robot_info_ours.front().pose.theta = theta;
    wm->update(msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    skill->run();
    return skill->getRobotCommand();
  }

  static size_t vertexCount(const crane_msgs::msg::RobotCommand & command)
  {
    return command.position_target_mode.front().path_vertex_x.size();
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::shared_ptr<skills::LineKick> skill;
};

TEST_F(LineKickTest, DoesNotCarryStateBetweenPhases)
{
  // 回り込み: 横の点が目標、後方の点が先読み頂点。繰り返しても増えない
  for (int i = 0; i < 3; ++i) {
    const auto around = runAt(0.6, 0.2);
    EXPECT_EQ(vertexCount(around), 1u);
    EXPECT_FALSE(around.local_planner_config.disable_collision_avoidance);
    EXPECT_EQ(around.kick_power, 0.0f);
  }
  // 押し込み: 前の後方の点を残さない
  const auto push = runAt(-0.13, 0.0);
  EXPECT_EQ(vertexCount(push), 0u);
  EXPECT_TRUE(push.local_planner_config.disable_collision_avoidance);
  EXPECT_GT(push.kick_power, 0.0f);
  // 回り込みに戻ったら、衝突回避とキックも元に戻る
  const auto again = runAt(0.6, 0.2);
  EXPECT_EQ(vertexCount(again), 1u);
  EXPECT_FALSE(again.local_planner_config.disable_collision_avoidance);
  EXPECT_EQ(again.kick_power, 0.0f);
}

TEST_F(LineKickTest, KeepsCollisionAvoidanceFarFromBall)
{
  const auto command = runAt(-1.0, 0.0);
  EXPECT_FALSE(command.local_planner_config.disable_collision_avoidance);
  EXPECT_EQ(command.kick_power, 0.0f);
}

// 相手がボールのそばにいても後方へ入れるように、回り込み中も近距離では衝突回避を切る
TEST_F(LineKickTest, DisablesCollisionAvoidanceNearBallWhileGoingAround)
{
  const auto command = runAt(0.3, 0.2);
  EXPECT_EQ(vertexCount(command), 1u);
  EXPECT_TRUE(command.local_planner_config.disable_collision_avoidance);
  EXPECT_EQ(command.kick_power, 0.0f);
}

TEST_F(LineKickTest, StopsWhenBallIsLost)
{
  EXPECT_GT(runAt(-0.13, 0.0).kick_power, 0.0f);
  msg.ball_info.detected = false;
  const auto lost = runAt(-0.13, 0.0);
  EXPECT_EQ(lost.kick_power, 0.0f);
  EXPECT_EQ(lost.dribble_power, 0.0f);
  EXPECT_FALSE(lost.local_planner_config.disable_collision_avoidance);
  EXPECT_NEAR(lost.position_target_mode.front().target_x, -0.13, 1e-6);
  EXPECT_EQ(vertexCount(lost), 0u);
}

TEST_F(LineKickTest, KicksOnlyWhenAlignedAndPushing)
{
  EXPECT_EQ(runAt(-0.13, 0.04).kick_power, 0.0f);      // 横ずれが残っている
  EXPECT_EQ(runAt(-0.13, 0.0, 1.0).kick_power, 0.0f);  // 向きが合っていない
  EXPECT_GT(runAt(-0.13, 0.0).kick_power, 0.0f);
}

// KickOld が近距離で切った衝突回避と目標球速は、同じ command を使う次のスキルに残らない
TEST_F(LineKickTest, KickOldDoesNotLeaveNearBallSettings)
{
  skills::KickOld kick_old(0, wm);
  kick_old.setParameter("target", Point(5.0, 0.0));
  kick_old.setParameter("use_target_kick_speed", true);
  const auto run_at = [&](double x) {
    msg.robot_info_ours.front().pose.x = x;
    wm->update(msg);
    kick_old.run();
    return kick_old.getRobotCommand().local_planner_config;
  };
  const auto near = run_at(-0.2);
  EXPECT_TRUE(near.disable_collision_avoidance);
  EXPECT_TRUE(near.kick_power_override);
  const auto far = run_at(-1.0);
  EXPECT_FALSE(far.disable_collision_avoidance);
  EXPECT_FALSE(far.kick_power_override);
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
