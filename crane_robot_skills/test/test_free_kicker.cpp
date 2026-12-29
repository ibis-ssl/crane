// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <crane_robot_skills/free_kicker.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <vector>

namespace crane
{
using State = skills::FreeKickerState;

class FreeKickerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_free_kicker");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.ball_info.detected = true;
    // ボールは原点。ロボットは、+x へ蹴るときに回り込む位置にいる
    crane_msgs::msg::RobotInfo robot;
    robot.id = 0;
    robot.available_vision = true;
    robot.pose.x = -0.15;
    msg.robot_info_ours.push_back(robot);
    wm->update(msg);
    skill = std::make_shared<skills::FreeKicker>(0, wm);
    skill->action = {.target = Point(3.0, 0.0), .speed = 3.2};
  }

  auto isKicking() const -> bool
  {
    return skill->getRobotCommand().local_planner_config.kick_power_override;
  }

  void runUntil(State state)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (skill->getCurrentState() != state && std::chrono::steady_clock::now() < deadline) {
      skill->run();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_EQ(skill->getCurrentState(), state);
  }

  /// スキルを作り直し、ALIGN に入ってから KICK に移るまでの時間 [s] を測る
  auto measureAlignTime() -> double
  {
    wm->update(msg);
    const auto action = skill->action;
    skill = std::make_shared<skills::FreeKicker>(0, wm);
    skill->action = action;
    runUntil(State::ALIGN);
    const auto start = std::chrono::steady_clock::now();
    runUntil(State::KICK);
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::shared_ptr<skills::FreeKicker> skill;
};

TEST_F(FreeKickerTest, KicksStraightAsRequested)
{
  runUntil(State::KICK);
  const auto command = skill->getRobotCommand();
  EXPECT_TRUE(command.local_planner_config.kick_power_override);
  EXPECT_FALSE(command.chip_enable);
  EXPECT_FLOAT_EQ(command.local_planner_config.target_kick_ball_speed, 3.2f);
}

TEST_F(FreeKickerTest, ChipsWithRequestedDistance)
{
  skill->action.chip_distance = 4.0;
  runUntil(State::KICK);
  const auto command = skill->getRobotCommand();
  EXPECT_TRUE(command.chip_enable);
  EXPECT_FLOAT_EQ(command.local_planner_config.target_chip_distance, 4.0f);
}

// ライン際では、近い側の回り込みがフィールドの外に当たる。そこで止まらず、蹴る位置に着く
TEST_F(FreeKickerTest, ReachesKickPositionNearFieldLines)
{
  struct Case
  {
    Point ball;
    Point target;
  };
  auto & pose = msg.robot_info_ours.front().pose;
  for (const auto & [ball, target] : std::vector<Case>{
         {Point(-0.2, 4.31), Point(-0.2, 1.7)},       // タッチライン際
         {Point(3.0, 4.31), Point(0.0, 4.0)},         // タッチラインとほぼ平行に蹴る
         {Point(5.52, 4.31), Point(-2.4, 1.4)},       // コーナーの近く
         {Point(5.82, -4.31), Point(-2.4, -1.4)},     // コーナー
         {Point(-5.82, -4.31), Point(-3.7, -3.5)},    // コーナー
         {Point(-5.82, -4.31), Point(-4.31, -3.04)},  // コーナーから斜め
         {Point(-1.91, 4.318), Point(-2.41, 1.35)},   // どちら回りもできるかが、わずかな差で決まる
         {Point(5.8, 4.29), Point(4.77, 1.47)},       // ボールが 1 mm 動くと、通れる向きが変わる
       }) {
    for (int i = 0; i < 72; ++i) {
      const int start_deg = i / 2 * 10;
      const double distance = i % 2 == 0 ? 0.3 : 0.125;
      const Point start = ball + distance * getNormVec(deg2rad(static_cast<double>(start_deg)));
      if (std::abs(start.x()) > 6.0 || std::abs(start.y()) > 4.5) {
        continue;
      }
      SCOPED_TRACE(
        ::testing::Message() << "ball " << ball.transpose() << " start " << distance << " m "
                             << start_deg << " deg");
      pose.x = start.x();
      pose.y = start.y();
      msg.ball_info.position.x = ball.x();
      msg.ball_info.position.y = ball.y();
      wm->update(msg);
      skill = std::make_shared<skills::FreeKicker>(0, wm);
      skill->action = {.target = target, .speed = 3.2};
      double min_ball_distance = 1.0;
      double max_target_overrun = -1.0;
      // 1 回に 1 cm ずつ目標へ動く。1 周しても 3 m に満たない
      for (int step = 0; step < 300 && skill->getCurrentState() != State::ALIGN; ++step) {
        // 観測の揺れ
        msg.ball_info.position.x = ball.x() + (step % 2 == 0 ? 0.002 : -0.002);
        wm->update(msg);
        skill->run();
        const auto command = skill->getRobotCommand().position_target_mode.front();
        const Point position(pose.x, pose.y);
        const Vector2 to_target = Point(command.target_x, command.target_y) - position;
        const Point next = position + clampNorm(to_target, 0.01);
        pose.x = next.x();
        pose.y = next.y();
        wm->update(msg);
        min_ball_distance = std::min(min_ball_distance, (next - ball).norm());
        max_target_overrun = std::max(
          {max_target_overrun, std::abs(command.target_x) - 6.0, std::abs(command.target_y) - 4.5});
      }
      EXPECT_EQ(skill->getCurrentState(), State::ALIGN);
      EXPECT_GT(min_ball_distance, 0.1115);  // ロボットとボールの半径の和
      EXPECT_LE(max_target_overrun, 0.1 + 1e-6);
    }
  }
}

TEST_F(FreeKickerTest, KicksSoonAfterSettling) { EXPECT_LT(measureAlignTime(), 0.5); }

// 1 つでも収まっていなければ早く蹴らない。それでも、止まったままにはならない
TEST_F(FreeKickerTest, WaitsLongerUnlessSettled)
{
  auto & robot = msg.robot_info_ours.front();
  const auto settled = robot;

  robot.pose.theta = 0.1;
  EXPECT_GT(measureAlignTime(), 0.9);

  robot = settled;
  robot.pose.y = 0.03;
  EXPECT_GT(measureAlignTime(), 0.9);

  robot = settled;
  robot.velocity.x = 0.2;
  EXPECT_GT(measureAlignTime(), 0.9);
}

// 蹴ってはいけない間は、ボールへ進まずに待つ
TEST_F(FreeKickerTest, WaitsBehindBallUntilKickIsAllowed)
{
  skill->can_kick = false;
  runUntil(State::ALIGN);
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(1200);
  while (std::chrono::steady_clock::now() < end) {
    skill->run();
    ASSERT_EQ(skill->getCurrentState(), State::ALIGN);
    ASSERT_FALSE(isKicking());
    ASSERT_NEAR(skill->getRobotCommand().position_target_mode.front().target_x, -0.15, 0.01);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  skill->can_kick = true;
  skill->run();
  EXPECT_TRUE(isKicking());
}

TEST_F(FreeKickerTest, ApproachesAgainWhenTargetChangesBeforeKick)
{
  runUntil(State::ALIGN);
  skill->action.target = Point(0.0, 3.0);
  skill->run();
  EXPECT_EQ(skill->getCurrentState(), State::APPROACH);
  EXPECT_NEAR(skill->getRobotCommand().target_theta, M_PI_2, 1e-3);
}

TEST_F(FreeKickerTest, KeepsTargetAfterKickStarts)
{
  runUntil(State::KICK);
  skill->action.target = Point(0.0, 3.0);
  skill->run();
  EXPECT_EQ(skill->getCurrentState(), State::KICK);
  EXPECT_NEAR(skill->getRobotCommand().target_theta, 0.0, 1e-3);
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
