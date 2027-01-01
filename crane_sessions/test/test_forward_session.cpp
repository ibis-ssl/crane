// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_geometry/geometry_operations.hpp>
#include <crane_msg_wrappers/pass_rating.hpp>
#include <crane_sessions/forward_session.hpp>
#include <memory>
#include <optional>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <vector>

namespace crane
{
class ForwardSessionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_forward_session");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    msg.ball_info.detected = true;
    msg.play_situation.command.value = crane_msgs::msg::PlaySituation::INPLAY;
    // 候補が x = 0.5, 1.0、y = -0.5, 0, 0.5 の 6 点だけになる広さ
    msg.field_info.x = 4;
    msg.field_info.y = 2;
  }

  void setRobots(const std::vector<Point> & positions)
  {
    msg.robot_info_ours.clear();
    std::vector<uint8_t> ids;
    for (const auto & position : positions) {
      crane_msgs::msg::RobotInfo robot;
      robot.id = ids.size();
      robot.available_vision = true;
      robot.pose.x = position.x();
      robot.pose.y = position.y();
      msg.robot_info_ours.push_back(robot);
      ids.push_back(robot.id);
    }
    wm->update(msg);
    if (!session) {
      session = std::make_unique<ForwardSession>(wm, *node);
    }
    session->setAllocatedRobots(ids);
  }

  auto getTargets() -> std::vector<Point>
  {
    std::vector<Point> targets;
    for (const auto & command : session->getPositionCommands().robot_commands) {
      const auto & target = command.position_target_mode.front();
      targets.emplace_back(target.target_x, target.target_y);
    }
    return targets;
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
  crane_msgs::msg::WorldModel msg;
  std::unique_ptr<ForwardSession> session;
};

// 使える点が 1 つなら 1 台だけが行き、もう 1 台は線の外で待つ
TEST_F(ForwardSessionTest, OnlyOneRobotTakesSingleUsablePoint)
{
  wm->pass_line = Segment{Point(0.1, 0.4), Point(0.6, -0.2)};
  const std::vector<Point> robots{Point(1.6, 0.6), Point(1.5, 0.9)};
  setRobots(robots);
  const auto targets = getTargets();
  const Point usable(1.0, 0.5);
  const auto is_same = [](const Point & a, const Point & b) { return (a - b).norm() < 1e-3; };
  EXPECT_NE(is_same(targets[0], usable), is_same(targets[1], usable));
  EXPECT_NE(is_same(targets[0], robots[0]), is_same(targets[1], robots[1]));
}

// 使える点がなければ、線のそばのロボットは自分の側へ離れ、外にいるロボットはその場で待つ
TEST_F(ForwardSessionTest, LeavesLineWithoutUsablePoints)
{
  wm->pass_line = Segment{Point(0.1, 0.4), Point(0.8, 0.0)};
  const Point inside(0.6, 0.4);
  const Point outside(1.8, 0.8);
  setRobots({inside, outside});
  const auto targets = getTargets();
  EXPECT_TRUE(wm->isClearOfPass(inside, targets[0]));
  EXPECT_GT((targets[0] - inside).dot(Vector2(0.4, 0.7)), 0.0);
  EXPECT_LT((targets[1] - outside).norm(), 1e-3);
}

// 線の上で計測位置が左右に揺れても、離れる向きを変えない
TEST_F(ForwardSessionTest, KeepsLeavingDirectionWhenPositionIsNoisy)
{
  const Point on_line(0.45, 0.2);
  const Vector2 normal = Vector2(0.4, 0.7).normalized();
  // 使える点がない線と、ある線
  for (const Point & receive_point : {Point(0.8, 0.0), Point(0.6, -0.2)}) {
    session.reset();
    wm->pass_line = Segment{Point(0.1, 0.4), receive_point};
    std::optional<Point> first;
    for (int i = 0; i < 20; ++i) {
      setRobots({on_line + normal * (i % 2 == 0 ? 0.02 : -0.02)});
      const Point target = getTargets().front();
      EXPECT_GE(getClosestPointAndDistance(target, *wm->pass_line).distance, 0.6);
      if (!first) {
        first = target;
      }
      ASSERT_LT((target - *first).norm(), 1e-3) << i;
    }
  }
}

// 確定したパスがあっても、全員が、線を邪魔しない別々の点へ向かう。
// 上位の候補が線の片側に偏る配置も含むよう、いろいろな配置で確かめる
TEST_F(ForwardSessionTest, TargetsAreDistinctAndClearOfPass)
{
  msg.field_info.x = 9;
  msg.field_info.y = 6;
  msg.penalty_area_size.x = 1;
  msg.penalty_area_size.y = 2;
  msg.goal_size.y = 1;

  constexpr uint8_t ROBOTS = 5;
  std::mt19937 random(1);
  const auto uniform = [&](double min, double max) {
    return std::uniform_real_distribution<double>(min, max)(random);
  };
  for (int scene = 0; scene < 300; ++scene) {
    msg.robot_info_ours.clear();
    msg.robot_info_theirs.clear();
    const Point ball(uniform(-1.0, 2.5), uniform(-2.0, 2.0));
    msg.ball_info.position.x = ball.x();
    msg.ball_info.position.y = ball.y();
    for (uint8_t id = 0; id < ROBOTS; ++id) {
      crane_msgs::msg::RobotInfo robot;
      robot.id = id;
      robot.available_vision = true;
      robot.pose.x = uniform(-1.0, 4.0);
      robot.pose.y = uniform(-2.8, 2.8);
      msg.robot_info_ours.push_back(robot);
      robot.pose.x = uniform(-1.0, 4.0);
      robot.pose.y = uniform(-2.8, 2.8);
      msg.robot_info_theirs.push_back(robot);
    }
    wm->update(msg);
    wm->pass_line = Segment{ball, Point(uniform(0.5, 3.0), uniform(-2.3, 2.3))};

    session = std::make_unique<ForwardSession>(wm, *node);
    session->setAllocatedRobots({0, 1, 2, 3, 4});
    std::vector<Point> targets;
    for (const auto & command : session->getPositionCommands().robot_commands) {
      const auto & target_msg = command.position_target_mode.front();
      const Point target(target_msg.target_x, target_msg.target_y);
      const Point robot = wm->getOurRobot(command.robot_id)->pose.pos;
      EXPECT_TRUE(wm->isClearOfPass(robot, target))
        << "scene " << scene << " robot " << static_cast<int>(command.robot_id);
      for (const auto & other : targets) {
        EXPECT_GT((target - other).norm(), 0.1) << "scene " << scene;
      }
      targets.push_back(target);
    }
    ASSERT_EQ(targets.size(), ROBOTS);
  }
}

// 周期をまたいで前回の目標を優遇しても、2 台が同じ点へ向かわない。ライン際でも待たない
TEST_F(ForwardSessionTest, TargetsStayDistinctWhileRobotsMove)
{
  msg.field_info.x = 12;
  msg.field_info.y = 9;
  msg.penalty_area_size.x = 1.8;
  msg.penalty_area_size.y = 3.6;
  msg.goal_size.y = 1.8;
  constexpr uint8_t ROBOTS = 5;
  constexpr double STEP = 0.05;
  std::mt19937 random(1);
  const auto uniform = [&](double min, double max) {
    return std::uniform_real_distribution<double>(min, max)(random);
  };
  for (int scene = 0; scene < 10; ++scene) {
    std::vector<Point> robots;
    std::vector<Vector2> enemy_velocities;
    msg.robot_info_theirs.clear();
    for (uint8_t id = 0; id < ROBOTS; ++id) {
      robots.emplace_back(uniform(0.0, 5.0), uniform(-4.0, 4.0));
      crane_msgs::msg::RobotInfo enemy;
      enemy.id = id;
      enemy.available_vision = true;
      enemy.pose.x = uniform(0.0, 5.0);
      enemy.pose.y = uniform(-4.0, 4.0);
      msg.robot_info_theirs.push_back(enemy);
      enemy_velocities.emplace_back(uniform(-1.0, 1.0), uniform(-1.0, 1.0));
    }
    session.reset();
    for (int cycle = 0; cycle < 60; ++cycle) {
      // 割り当てはそのままで、状況だけが変わる
      if (cycle == 0) {
        setRobots(robots);
      }
      for (uint8_t id = 0; id < ROBOTS; ++id) {
        msg.robot_info_ours[id].pose.x = robots[id].x();
        msg.robot_info_ours[id].pose.y = robots[id].y();
        msg.robot_info_theirs[id].pose.x += enemy_velocities[id].x() * STEP;
        msg.robot_info_theirs[id].pose.y += enemy_velocities[id].y() * STEP;
      }
      wm->update(msg);
      const auto targets = getTargets();
      ASSERT_EQ(targets.size(), ROBOTS);
      for (size_t i = 0; i < targets.size(); ++i) {
        EXPECT_LE(std::abs(targets[i].y()), 4.3) << "scene " << scene << " cycle " << cycle;
        for (size_t j = 0; j < i; ++j) {
          EXPECT_GT((targets[i] - targets[j]).norm(), 0.1)
            << "scene " << scene << " cycle " << cycle;
        }
        const Vector2 to_target = targets[i] - robots[i];
        robots[i] += to_target.normalized() * std::min(to_target.norm(), 1.5 * STEP);
      }
    }
  }
}

class ForwardSessionOpenPositionTest : public ForwardSessionTest
{
protected:
  void SetUp() override
  {
    ForwardSessionTest::SetUp();
    msg.field_info.x = 12;
    msg.field_info.y = 9;
    msg.penalty_area_size.x = 1.8;
    msg.penalty_area_size.y = 3.6;
    msg.goal_size.y = 1.8;
  }

  void setEnemies(const std::vector<Point> & positions)
  {
    msg.robot_info_theirs.clear();
    for (const auto & position : positions) {
      crane_msgs::msg::RobotInfo robot;
      robot.id = msg.robot_info_theirs.size();
      robot.available_vision = true;
      robot.pose.x = position.x();
      robot.pose.y = position.y();
      msg.robot_info_theirs.push_back(robot);
    }
  }

  auto getEnemySlack(const Point & target) -> double
  {
    return ratePassCandidate(wm.get(), wm->ball().pos, target, {2.0, 0.36}).intercept_score;
  }
};

// ボールのすぐ前に敵がいても、直進のパスでは越せない。敵の陰では待たない
TEST_F(ForwardSessionOpenPositionTest, AvoidsShadowOfEnemyNearBall)
{
  setEnemies({Point(0.8, 0.0)});
  const Point behind_enemy(2.5, 0.0);
  setRobots({behind_enemy});
  const Point target = getTargets().front();
  EXPECT_GT(getEnemySlack(target), getEnemySlack(behind_enemy) + 0.1) << target.transpose();
}

// 選んだ後に敵が線へ入ったら、別の場所へ移る
TEST_F(ForwardSessionOpenPositionTest, LeavesTargetAfterEnemyBlocksIt)
{
  setRobots({Point(2.5, 1.0)});
  const Point first = getTargets().front();
  setEnemies({first * 0.5});
  // 割り当て直すと前の目標を忘れるので、状況だけを更新する
  wm->update(msg);
  const Point second = getTargets().front();
  EXPECT_GT((second - first).norm(), 0.1);
  EXPECT_GT(getEnemySlack(second), getEnemySlack(first));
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
