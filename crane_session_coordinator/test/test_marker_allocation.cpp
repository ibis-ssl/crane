// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// マークに選ばれる機体と、その機体が実際に守る位置が食い違わないことを確かめる。

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <crane_session_coordinator/robot_allocator.hpp>
#include <map>
#include <memory>
#include <set>
#include <thread>
#include <vector>

namespace crane
{
class MarkerAllocation : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_marker_allocation");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.goal_size.y = 1.8;
    msg.our_max_allowed_bots = 9;
    msg.our_goalie_id = 0;
    msg.play_situation.command.value = crane_msgs::msg::PlaySituation::INPLAY;
    msg.ball_info.detected = true;
    msg.ball_info.position.x = 2.0;
    msg.ball_info.position.y = 1.0;
    // GK、ボール、守備ライン、SubAttacker、second_threat_defender の順に、それぞれの持ち場へ置く
    const std::vector<Point> ours{
      {-5.8, 0.0},
      {1.89, 1.0},
      {-3.9, 0.0},
      {4.5, 0.0},
      {-3.9, -2.1},
      // 敵 2 台の重心の近く
      {-3.0, 0.3},
      {-3.0, -0.3},
      // それぞれの敵とゴールの間の近く
      {-4.3, 2.6},
      {-4.3, -2.6}};
    for (uint8_t id = 0; id < ours.size(); ++id) {
      msg.robot_info_ours.push_back(makeRobot(id, ours[id]));
    }
    msg.robot_info_theirs.push_back(makeRobot(0, {-3.0, 3.5}));
    msg.robot_info_theirs.push_back(makeRobot(1, {-3.0, -3.5}));
    wm->update(msg);

    const auto config = std::make_shared<ConfigurationManager>(
      ament_index_cpp::get_package_share_directory("crane_session_coordinator"));
    registry = std::make_shared<SessionRegistry>();
    allocator = std::make_unique<RobotAllocator>(config, registry, node->get_logger());
  }

  static auto makeRobot(uint8_t id, const Point & position) -> crane_msgs::msg::RobotInfo
  {
    crane_msgs::msg::RobotInfo robot;
    robot.id = id;
    robot.available_vision = true;
    robot.available_feedback = true;
    robot.pose.x = position.x();
    robot.pose.y = position.y();
    return robot;
  }

  auto allocateMarker() -> SessionBase::SharedPtr
  {
    const auto ids = wm->ours().robotsWhere().available().getIds();
    allocator->allocate("INPLAY", ids, wm, *node, msg.play_situation);
    for (const auto & session : registry->getAllPlanners()) {
      if (session->name == "marker") {
        return session;
      }
    }
    return nullptr;
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::shared_ptr<SessionRegistry> registry;
  std::unique_ptr<RobotAllocator> allocator;
};

// 敵が両サイドにいるとき、その間にいる機体ではなく、それぞれの敵に近い機体を選ぶ
TEST_F(MarkerAllocation, SelectsRobotsNearEachEnemy)
{
  const auto session = allocateMarker();
  ASSERT_NE(session, nullptr);
  std::set<int> ids;
  for (const auto & robot : session->getRobots()) {
    ids.insert(robot.id);
  }
  EXPECT_EQ(ids, (std::set<int>{7, 8}));

  std::map<int, double> target_y;
  for (const auto & command : session->getPositionCommands().robot_commands) {
    target_y[command.robot_id] = command.position_target_mode.front().target_y;
  }
  EXPECT_GT(target_y[7], 1.0);
  EXPECT_LT(target_y[8], -1.0);
}

// 台数は割当のときに決まる。次の割当までの間に敵が増減しても、割り当てた全機に指令を出す
TEST_F(MarkerAllocation, CommandsEveryAllocatedRobotUntilNextAllocation)
{
  const auto session = allocateMarker();
  ASSERT_NE(session, nullptr);
  ASSERT_EQ(session->getRobots().size(), 2u);
  msg.robot_info_theirs.pop_back();
  wm->update(msg);
  EXPECT_EQ(session->getPositionCommands().robot_commands.size(), 2u);
}

// 割当が一度しか来なくても（/session_injection だけで動かすとき）、マークする敵を選び直す
TEST_F(MarkerAllocation, FollowsEnemiesWithoutReallocation)
{
  const auto session = allocateMarker();
  ASSERT_NE(session, nullptr);
  session->getPositionCommands();
  std::this_thread::sleep_for(std::chrono::milliseconds(350));  // 選び直す間隔（0.3 秒）を空ける

  // 右の敵が相手コートへ戻り、別の敵が左から来る
  msg.robot_info_theirs[1].pose.x = 3.0;
  msg.robot_info_theirs.push_back(makeRobot(2, {-3.0, 2.0}));
  wm->update(msg);
  // 守備ラインから離れた機体は、まず近い線に乗る。着いた先で判定する
  for (int i = 0; i < 3; ++i) {
    const auto commands = session->getPositionCommands().robot_commands;
    ASSERT_EQ(commands.size(), 2u);
    for (const auto & command : commands) {
      const auto & target = command.position_target_mode.front();
      msg.robot_info_ours[command.robot_id].pose.x = target.target_x;
      msg.robot_info_ours[command.robot_id].pose.y = target.target_y;
    }
    wm->update(msg);
  }
  EXPECT_GT(msg.robot_info_ours[7].pose.y, 0.0);
  EXPECT_GT(msg.robot_info_ours[8].pose.y, 0.0);
}

// 速いボールでは 2 台減らす
TEST_F(MarkerAllocation, ReducesMarkersWhileBallIsFast)
{
  msg.ball_info.velocity.x = 3.0;
  msg.ball_info.velocity_norm = 3.0;
  msg.ball_info.state = crane_msgs::msg::BallInfo::ROLLING;
  wm->update(msg);
  const auto session = allocateMarker();
  ASSERT_NE(session, nullptr);
  EXPECT_TRUE(session->getRobots().empty());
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
