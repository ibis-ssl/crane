// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 確定したパスの 2 台が、ほかの役割より先に攻撃セッションへ割り当たることを確かめる。

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <crane_session_coordinator/robot_allocator.hpp>
#include <crane_sessions/attack_session.hpp>
#include <memory>
#include <string>
#include <vector>

namespace crane
{
class AttackAllocation : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_attack_allocation");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.our_max_allowed_bots = 6;
    msg.play_situation.command.value = crane_msgs::msg::PlaySituation::INPLAY;
    msg.ball_info.detected = true;
    for (uint8_t id = 0; id < 6; ++id) {
      crane_msgs::msg::RobotInfo robot;
      robot.id = id;
      robot.available_vision = true;
      robot.available_feedback = true;
      robot.pose.x = -2;
      robot.pose.y = id * 0.5;
      msg.robot_info_ours.push_back(robot);
    }
    // 1 がボールを持ち、2 だけがパスを受けられる
    msg.robot_info_ours[1].pose.x = -0.11;
    msg.robot_info_ours[1].pose.y = 0;
    msg.robot_info_ours[2].pose.x = 2.5;
    msg.robot_info_ours[2].pose.y = 1.5;
    wm->update(msg);

    auto config = std::make_shared<ConfigurationManager>(
      ament_index_cpp::get_package_share_directory("crane_session_coordinator"));
    registry = std::make_shared<SessionRegistry>();
    allocator = std::make_unique<RobotAllocator>(config, registry, node->get_logger());
  }

  void allocate(const std::string & situation)
  {
    const auto ids = wm->ours().robotsWhere().available().getIds();
    allocator->allocate(situation, ids, wm, *node, msg.play_situation);
  }

  auto getSession(const std::string & name) -> std::shared_ptr<AttackSession>
  {
    for (const auto & session : registry->getAllPlanners()) {
      if (session->name == name) {
        return std::dynamic_pointer_cast<AttackSession>(session);
      }
    }
    return nullptr;
  }

  static auto getIds(const SessionBase & session) -> std::vector<uint8_t>
  {
    std::vector<uint8_t> ids;
    for (const auto & robot : session.getRobots()) {
      ids.push_back(robot.id);
    }
    return ids;
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::shared_ptr<SessionRegistry> registry;
  std::unique_ptr<RobotAllocator> allocator;
};

TEST_F(AttackAllocation, TakesReceiverBeforeDefendersOnlyWhileCommitted)
{
  allocate("INPLAY");
  auto session = getSession("attacker_skill");
  ASSERT_NE(session, nullptr);
  EXPECT_EQ(getIds(*session), std::vector<uint8_t>({1}));
  EXPECT_FALSE(session->needsReallocation());

  session->getPositionCommands();
  ASSERT_EQ(session->getPhase(), AttackSession::Phase::COMMITTED);
  EXPECT_TRUE(session->needsReallocation());

  allocate("INPLAY");
  // 割り当て直しても、確定したパスを持つセッションがそのまま残る
  ASSERT_EQ(getSession("attacker_skill"), session);
  EXPECT_EQ(getIds(*session), std::vector<uint8_t>({1, 2}));
  EXPECT_FALSE(session->needsReallocation());
}

// 交代で下げるロボットに出し手・受け手を取られたら、パスをやめる
TEST_F(AttackAllocation, AbortsWhenHigherPriorityRoleTakesReceiver)
{
  allocate("INPLAY");
  auto session = getSession("attacker_skill");
  session->getPositionCommands();
  ASSERT_EQ(session->getPhase(), AttackSession::Phase::COMMITTED);

  // 下げるのは、モーターが最も熱いロボット
  msg.our_max_allowed_bots = 5;
  msg.robot_info_ours[2].motor_temperatures = {80, 80, 80, 80};
  wm->update(msg);
  allocate("INPLAY");
  ASSERT_EQ(getSession("attacker_skill"), session);
  session->getPositionCommands();
  EXPECT_EQ(session->getLastResult().end_reason, "NOT_ALLOCATED");
}

TEST_F(AttackAllocation, HeatRotationKeepsSessionAcrossAllocations)
{
  allocate("HALF_FIELD_PRACTICE");
  const auto session = getSession("attacker_heat_rotation");
  ASSERT_NE(session, nullptr);
  allocate("HALF_FIELD_PRACTICE");
  EXPECT_EQ(getSession("attacker_heat_rotation"), session);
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
