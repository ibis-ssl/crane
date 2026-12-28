// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// パス評価の敵インターセプト係数が、ボールの減速を見込むことを確かめる。

#include <gtest/gtest.h>

#include <crane_msg_wrappers/pass_rating.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_physics/pass_kick.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
namespace
{
// 起点 (0, 0) から (6, 0) へのパス。初速は距離から 4 m/s になる。
// 敵はパスラインの x = 5 の真横 4 m にいる。
auto makeWorldModel(double deceleration) -> crane_msgs::msg::WorldModel
{
  crane_msgs::msg::WorldModel msg;
  msg.field_info.x = 12.0;
  msg.field_info.y = 9.0;
  msg.penalty_area_size.x = 1.8;
  msg.penalty_area_size.y = 3.6;
  msg.goal_size.x = 0.18;
  msg.goal_size.y = 1.8;
  msg.ball_info.detected = true;
  msg.ball_info.state = crane_msgs::msg::BallInfo::STOPPED;
  msg.ball_info.physics_config.deceleration = deceleration;
  msg.ball_info.physics_config.gravity = -9.81;

  crane_msgs::msg::RobotInfo enemy;
  enemy.id = 0;
  enemy.available_vision = true;
  enemy.pose.x = 5.0;
  enemy.pose.y = 4.0;
  msg.robot_info_theirs.push_back(enemy);
  return msg;
}

class PassRatingTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_pass_rating");
    world_model = std::make_shared<WorldModelWrapper>(*node, false);
  }

  auto interceptScore(double deceleration) -> double
  {
    world_model->update(makeWorldModel(deceleration));
    return ratePassCandidate(world_model.get(), Point(0.0, 0.0), Point(6.0, 0.0)).intercept_score;
  }

  rclcpp::Node::SharedPtr node;
  std::shared_ptr<WorldModelWrapper> world_model;
};

TEST_F(PassRatingTest, InterceptScoreAccountsForBallDeceleration)
{
  const double low = 0.36;
  const double high = 1.0;
  const double score_low = interceptScore(low);
  const double score_high = interceptScore(high);

  // どちらも 0 と 1 に張り付いていない（比べられる範囲にある）
  ASSERT_GT(score_high, 0.0);
  ASSERT_LT(score_low, 1.0);

  // 減速が大きいほどボールは遅く届き、敵に時間を与える。係数は、その時間の差だけ下がる。
  const double ball_time_gap = rollingTravelTime(5.0, 4.0, high) - rollingTravelTime(5.0, 4.0, low);
  EXPECT_GT(ball_time_gap, 0.2);
  EXPECT_NEAR(score_low - score_high, ball_time_gap, 0.05);
}
}  // namespace
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
