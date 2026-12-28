// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 確定したパスの 2 台が、ほかの役割より先に攻撃セッションへ割り当たることを確かめる。

#include <gtest/gtest.h>
#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <crane_session_coordinator/robot_allocator.hpp>
#include <crane_sessions/attack_session.hpp>
#include <crane_sessions/skill_assignment_history.hpp>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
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

// フリーキックで確定したパスが、INPLAY へ移っても同じセッションで続き、受け手が次の担当になる
TEST_F(AttackAllocation, FreeKickPassContinuesAcrossSituations)
{
  using PlaySituation = crane_msgs::msg::PlaySituation;
  // 本物の履歴を書き換えないよう、設定済みのセッションを割り当て器に再利用させる
  const auto history_path = std::filesystem::temp_directory_path() /
                            ("test_attack_allocation_" + std::to_string(::getpid()) + ".yaml");
  std::filesystem::remove(history_path);
  registry->addPlanner(registry->getOrCreatePlanner(
    "attacker_skill", wm, *node, {}, {{"history_file_path", history_path.string()}}));

  msg.play_situation.command.value = PlaySituation::OUR_DIRECT_FREE;
  msg.robot_info_ours[1].pose.x = -0.5;
  wm->update(msg);
  allocate("OUR_FREE_KICK");
  const auto session = getSession("attacker_skill");
  ASSERT_NE(session, nullptr);

  // SessionCoordinator と同じ順に、必要なときだけ割り当て直してから指令を作る
  const auto step = [&](const std::string & situation) {
    wm->update(msg);
    if (session->needsReallocation()) {
      allocate(situation);
    }
    return session->getPositionCommands().robot_commands;
  };
  for (int i = 0; i < 3; ++i) {
    step("OUR_FREE_KICK");
  }
  ASSERT_EQ(session->getPhase(), AttackSession::Phase::COMMITTED);
  const auto plan = session->getPlan();
  EXPECT_EQ(plan.kicker_id, 1);
  EXPECT_EQ(getIds(*session), std::vector<uint8_t>({1, 2}));

  const Vector2 direction = Vector2(plan.receive_point.x, plan.receive_point.y).normalized();
  auto & kicker = msg.robot_info_ours[1].pose;
  kicker.x = -0.15 * direction.x();
  kicker.y = -0.15 * direction.y();
  kicker.theta = getAngle(direction);
  bool is_kicking = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!is_kicking && std::chrono::steady_clock::now() < deadline) {
    for (const auto & command : step("OUR_FREE_KICK")) {
      is_kicking |= command.robot_id == 1 && command.local_planner_config.kick_power_override;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(is_kicking);

  // ボールが 0.05 m 動いた時点で INPLAY になる
  msg.play_situation.command.value = PlaySituation::INPLAY;
  msg.ball_info.position.x = 0.06 * direction.x();
  msg.ball_info.position.y = 0.06 * direction.y();
  msg.ball_info.velocity.x = 2.5 * direction.x();
  msg.ball_info.velocity.y = 2.5 * direction.y();
  wm->update(msg);
  allocate("INPLAY");
  ASSERT_EQ(getSession("attacker_skill"), session);
  EXPECT_EQ(getIds(*session), std::vector<uint8_t>({1, 2}));
  step("INPLAY");
  EXPECT_EQ(session->getPlan().plan_id, plan.plan_id);

  msg.ball_info.position.x = 0.3 * direction.x();
  msg.ball_info.position.y = 0.3 * direction.y();
  step("INPLAY");
  ASSERT_EQ(session->getPhase(), AttackSession::Phase::KICKED);
  step("INPLAY");
  EXPECT_EQ(getIds(*session), std::vector<uint8_t>({2}));

  msg.ball_info.position.x = msg.robot_info_ours[2].pose.x - 0.11;
  msg.ball_info.position.y = msg.robot_info_ours[2].pose.y;
  msg.ball_info.velocity.x = 0;
  msg.ball_info.velocity.y = 0;
  step("INPLAY");
  EXPECT_EQ(session->getLastResult().state, crane_msgs::msg::PassPlan::STATE_COMPLETED);
  EXPECT_EQ(session->getLastResult().plan_id, plan.plan_id);
  allocate("INPLAY");
  EXPECT_EQ(getIds(*session).front(), 2);
  EXPECT_EQ(SkillAssignmentHistory(history_path).get(1).success, 1);
  std::filesystem::remove(history_path);
}

// ほかの役割が自分の目標へ動いても、確定したパスの線に入って中断させない
TEST_F(AttackAllocation, TeammatesDoNotBlockCommittedPass)
{
  using PlaySituation = crane_msgs::msg::PlaySituation;
  // 9 x 6 m のシミュレータで、4 か 5 が線に入って中断した配置
  msg.field_info.x = 9;
  msg.field_info.y = 6;
  msg.penalty_area_size.x = 1;
  msg.penalty_area_size.y = 2;
  msg.goal_size.x = 0.18;
  msg.goal_size.y = 1;
  msg.our_max_allowed_bots = 11;
  msg.play_situation.command.value = PlaySituation::OUR_DIRECT_FREE;
  msg.ball_info.position.x = 0.451;
  const auto make_robots = [](const std::vector<Point> & positions) {
    std::vector<crane_msgs::msg::RobotInfo> robots;
    for (const auto & position : positions) {
      crane_msgs::msg::RobotInfo robot;
      robot.id = robots.size();
      robot.available_vision = true;
      robot.available_feedback = true;
      robot.pose.x = position.x();
      robot.pose.y = position.y();
      robots.push_back(robot);
    }
    return robots;
  };
  msg.robot_info_ours = make_robots(
    {{-4.189, 0.0},
     {-0.196, 0.004},
     {2.465, 1.892},
     {2.465, -1.892},
     {-0.141, -0.69},
     {-0.119, 0.687},
     {-1.36, 1.648},
     {-1.375, -1.647},
     {-2.482, 0.597},
     {-2.482, -0.597},
     {-1.811, 0.0}});
  msg.robot_info_theirs = make_robots(
    {{4.2, 0.0},
     {3.3, 0.38},
     {3.3, 0.19},
     {3.3, 0.0},
     {3.3, -0.19},
     {3.3, -0.38},
     {-2.25, 1.2},
     {-2.25, -1.2}});
  wm->update(msg);

  const auto history_path = std::filesystem::temp_directory_path() /
                            ("test_pass_line_" + std::to_string(::getpid()) + ".yaml");
  std::filesystem::remove(history_path);
  registry->addPlanner(registry->getOrCreatePlanner(
    "attacker_skill", wm, *node, {}, {{"history_file_path", history_path.string()}}));
  allocate("OUR_FREE_KICK");
  const auto session = getSession("attacker_skill");
  ASSERT_NE(session, nullptr);

  // 確定してから蹴るまでは 2 秒ほど。出し手は動かさず、蹴る前の状態を保つ
  constexpr double DURATION = 2.5;
  constexpr double SPEED = 1.5;
  uint32_t first_plan_id = 0;
  double moved = 0.0;
  const auto start = std::chrono::steady_clock::now();
  auto previous = start;
  while (std::chrono::steady_clock::now() - start < std::chrono::duration<double>(DURATION)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const auto current = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(current - previous).count();
    previous = current;
    wm->update(msg);
    if (session->needsReallocation()) {
      allocate("OUR_FREE_KICK");
    }
    std::vector<crane_msgs::msg::RobotCommand> commands;
    for (const auto & planner : registry->getAllPlanners()) {
      const auto planned = planner->getPositionCommands().robot_commands;
      commands.insert(commands.end(), planned.begin(), planned.end());
    }
    const auto & plan = session->getPlan();
    if (first_plan_id == 0) {
      first_plan_id = plan.plan_id;
    }
    for (const auto & command : commands) {
      if (command.robot_id == plan.kicker_id || command.position_target_mode.empty()) {
        continue;
      }
      auto & robot = msg.robot_info_ours[command.robot_id];
      const auto & target = command.position_target_mode.front();
      const Vector2 to_target(target.target_x - robot.pose.x, target.target_y - robot.pose.y);
      const double distance = std::min(SPEED * dt, to_target.norm());
      const Vector2 step = to_target.normalized() * distance;
      robot.pose.x += step.x();
      robot.pose.y += step.y();
      moved += distance;
    }
  }
  std::filesystem::remove(history_path);
  ASSERT_NE(first_plan_id, 0u);
  EXPECT_GT(moved, 1.0);
  EXPECT_EQ(session->getLastResult().end_reason, "");
  EXPECT_EQ(session->getPhase(), AttackSession::Phase::COMMITTED);
  EXPECT_EQ(session->getPlan().plan_id, first_plan_id);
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
