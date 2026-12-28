// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// SubAttacker の機体選びと、選ばれた機体の目標が、同じ待ち位置に基づくことを確かめる。

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <crane_session_coordinator/robot_allocator.hpp>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace crane
{
class SubAttackerAllocation : public ::testing::Test
{
protected:
  static constexpr uint8_t GOALIE_ID = 0;
  // 攻撃・守備に取られず、SubAttacker の候補になる機体
  static constexpr uint8_t FAR_ID = 1;
  static constexpr uint8_t NEAR_ID = 4;
  static constexpr uint8_t ATTACKER_ID = 5;

  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_sub_attacker_allocation");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.goal_size.y = 1.8;
    msg.our_max_allowed_bots = 6;
    msg.our_goalie_id = GOALIE_ID;
    msg.play_situation.command.value = crane_msgs::msg::PlaySituation::INPLAY;
    msg.ball_info.detected = true;
    for (uint8_t id = 0; id < 6; ++id) {
      crane_msgs::msg::RobotInfo robot;
      robot.id = id;
      robot.available_vision = true;
      robot.available_feedback = true;
      msg.robot_info_ours.push_back(robot);
    }

    const auto config = std::make_shared<ConfigurationManager>(
      ament_index_cpp::get_package_share_directory("crane_session_coordinator"));
    registry = std::make_shared<SessionRegistry>();
    allocator = std::make_unique<RobotAllocator>(config, registry, node->get_logger());
  }

  void place(uint8_t id, const Point & position)
  {
    msg.robot_info_ours[id].pose.x = position.x();
    msg.robot_info_ours[id].pose.y = position.y();
  }

  void setBall(const Point & position)
  {
    msg.ball_info.position.x = position.x();
    msg.ball_info.position.y = position.y();
    wm->update(msg);
  }

  void allocate()
  {
    const auto ids = wm->ours().robotsWhere().available().getIds();
    allocator->allocate("INPLAY", ids, wm, *node, msg.play_situation);
  }

  /// SubAttacker に選ばれた機体と、その目標位置
  auto getSubAttacker() -> std::pair<int, Point>
  {
    for (const auto & session : registry->getAllPlanners()) {
      if (session->name == "sub_attacker_skill" && session->getRobots().size() == 1) {
        const auto commands = session->getPositionCommands().robot_commands;
        const auto & target = commands.front().position_target_mode.front();
        return {session->getRobots().front().id, Point(target.target_x, target.target_y)};
      }
    }
    return {-1, Point::Zero()};
  }

  auto getDistance(uint8_t id, const Point & target) const -> double
  {
    const auto & pose = msg.robot_info_ours[id].pose;
    return (Point(pose.x, pose.y) - target).norm();
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::shared_ptr<SessionRegistry> registry;
  std::unique_ptr<RobotAllocator> allocator;
};

// 状況が変わった直後の最初の割当でも、待ち位置に近い機体を選び、その位置へ動かす
TEST_F(SubAttackerAllocation, SelectsRobotNearestToItsTarget)
{
  for (const double ball_x : {1.0, -1.0}) {
    SCOPED_TRACE(ball_x);
    registry->clear();
    place(GOALIE_ID, Point(-5.8, 0));
    place(ATTACKER_ID, Point(ball_x - 0.11, 0));
    place(2, Point(-4.0, 0.3));
    place(3, Point(-4.0, -0.3));
    place(FAR_ID, Point(-5.0, 4.0));
    place(NEAR_ID, Point(ball_x + 2.0, 1.5));
    // 自陣のボールでは守備が 3 台になるので、候補が 2 台残るように 1 台足す
    crane_msgs::msg::RobotInfo extra = msg.robot_info_ours[2];
    extra.id = 6;
    extra.pose.y = 0.6;
    msg.robot_info_ours.resize(6);
    msg.robot_info_ours.push_back(extra);
    msg.our_max_allowed_bots = 7;
    setBall(Point(ball_x, 0));

    allocate();
    const auto [id, target] = getSubAttacker();
    SCOPED_TRACE(::testing::Message() << "target: " << target.x() << ", " << target.y());
    EXPECT_EQ(id, NEAR_ID);
    // その場に留まるのではなく、待ち位置へ向かう
    EXPECT_GT(getDistance(NEAR_ID, target), 0.05);
    EXPECT_LT(getDistance(NEAR_ID, target), getDistance(FAR_ID, target));
  }
}

// ボールが少し動いただけでは、選んだ機体も目標も変えない
TEST_F(SubAttackerAllocation, KeepsTargetWhileBallMovesSlightly)
{
  place(GOALIE_ID, Point(-5.8, 0));
  place(ATTACKER_ID, Point(0.89, 0));
  place(2, Point(-4.0, 0.3));
  place(3, Point(-4.0, -0.3));
  place(FAR_ID, Point(-5.0, 4.0));
  place(NEAR_ID, Point(3.0, 1.5));
  setBall(Point(1.0, 0));
  allocate();
  const auto [first_id, first_target] = getSubAttacker();

  // 探し直す間隔（0.3 秒）を空ける
  std::this_thread::sleep_for(std::chrono::milliseconds(350));
  setBall(Point(1.03, 0.03));
  allocate();
  const auto [second_id, second_target] = getSubAttacker();
  EXPECT_EQ(first_id, second_id);
  EXPECT_LT((first_target - second_target).norm(), 1e-6);

  // 大きく動けば、割り当てられたままでも目標が追従する
  std::this_thread::sleep_for(std::chrono::milliseconds(350));
  setBall(Point(1.0, 3.0));
  allocate();
  const auto [third_id, third_target] = getSubAttacker();
  EXPECT_GT((first_target - third_target).norm(), 0.5);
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
