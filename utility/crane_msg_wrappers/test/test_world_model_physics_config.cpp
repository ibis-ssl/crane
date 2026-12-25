// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// world_model_publisher が /world_model に載せた物理設定が、受信側の予測に届くことを確かめる。

#include <gtest/gtest.h>

#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_physics/ball_physics_model.hpp>
#include <crane_physics/slack_time_config.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
namespace
{
auto makeWorldModel() -> crane_msgs::msg::WorldModel
{
  crane_msgs::msg::WorldModel msg;
  msg.field_info.x = 12.0;
  msg.field_info.y = 9.0;
  msg.penalty_area_size.x = 1.8;
  msg.penalty_area_size.y = 3.6;
  msg.goal_size.x = 0.18;
  msg.goal_size.y = 1.8;
  msg.ball_info.detected = true;
  msg.ball_info.velocity.x = 2.0;
  msg.ball_info.state = crane_msgs::msg::BallInfo::ROLLING;
  return msg;
}

class WorldModelPhysicsConfigTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_world_model_physics_config");
    world_model = std::make_shared<WorldModelWrapper>(*node, false);
  }

  rclcpp::Node::SharedPtr node;
  std::shared_ptr<WorldModelWrapper> world_model;
};

TEST_F(WorldModelPhysicsConfigTest, SlackConfigRoundTripsThroughMsg)
{
  SlackTimeConfig source;
  source.robot_max_acceleration = 1.5;
  source.robot_max_velocity = 3.0;
  source.time_horizon = 2.0;
  source.time_step = 0.05;
  source.slack_time_offset = 0.25;
  source.distance_horizon = 8.0;
  source.velocity_epsilon = 0.1;
  source.circling_radius = 0.3;

  SlackTimeConfig restored;
  ASSERT_TRUE(restored.updateFromMsg(source.toMsg()));
  EXPECT_DOUBLE_EQ(restored.robot_max_acceleration, 1.5);
  EXPECT_DOUBLE_EQ(restored.robot_max_velocity, 3.0);
  EXPECT_DOUBLE_EQ(restored.time_horizon, 2.0);
  EXPECT_DOUBLE_EQ(restored.time_step, 0.05);
  EXPECT_DOUBLE_EQ(restored.slack_time_offset, 0.25);
  EXPECT_DOUBLE_EQ(restored.distance_horizon, 8.0);
  EXPECT_DOUBLE_EQ(restored.velocity_epsilon, 0.1);
  EXPECT_DOUBLE_EQ(restored.circling_radius, 0.3);
}

TEST_F(WorldModelPhysicsConfigTest, SlackConfigFromWorldModelIsApplied)
{
  SlackTimeConfig source;
  source.robot_max_acceleration = 1.5;
  auto msg = makeWorldModel();
  msg.slack_config = source.toMsg();

  world_model->update(msg);

  EXPECT_DOUBLE_EQ(world_model->getSlackConfig().robot_max_acceleration, 1.5);
}

// 設定を載せていないメッセージ（古い bag、テスト用の手組み）では、手元の値を保つ。
TEST_F(WorldModelPhysicsConfigTest, UnsetSlackConfigKeepsCurrentValues)
{
  const SlackTimeConfig defaults;

  world_model->update(makeWorldModel());

  EXPECT_DOUBLE_EQ(
    world_model->getSlackConfig().robot_max_acceleration, defaults.robot_max_acceleration);
  EXPECT_DOUBLE_EQ(world_model->getSlackConfig().time_step, defaults.time_step);
}

TEST_F(WorldModelPhysicsConfigTest, BallDecelerationFromWorldModelChangesPrediction)
{
  // 先に取った共有ポインタにも届くこと（game_analyzer がキック予測に使う）。
  const auto shared_model = world_model->ball().getPhysicsModel();

  auto msg = makeWorldModel();
  msg.ball_info.physics_config.deceleration = 1.0;
  msg.ball_info.physics_config.gravity = -9.81;
  world_model->update(msg);

  EXPECT_DOUBLE_EQ(shared_model->getDeceleration(), 1.0);
  EXPECT_DOUBLE_EQ(world_model->ball().getStopTime(), 2.0);
  EXPECT_NEAR(world_model->ball().getPredictedPosition(1.0).x(), 1.5, 1e-9);
}

TEST_F(WorldModelPhysicsConfigTest, UnsetBallPhysicsKeepsDefaultDeceleration)
{
  const double default_deceleration = BallPhysicsModel::Config{}.deceleration;

  world_model->update(makeWorldModel());

  EXPECT_DOUBLE_EQ(world_model->ball().getPhysicsModel()->getDeceleration(), default_deceleration);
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
