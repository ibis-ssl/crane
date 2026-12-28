// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <chrono>
#include <crane_world_model_publisher/virtual_ball.hpp>
#include <crane_world_model_publisher/world_model_data_provider.hpp>
#include <memory>
#include <thread>

namespace
{
auto movingBall() -> crane_msgs::msg::BallInfo
{
  crane_msgs::msg::BallInfo ball;
  ball.detected = true;
  ball.position.x = 0.3;
  ball.velocity.x = 0.5;
  ball.velocity_norm = 0.5;
  return ball;
}

TEST(VirtualBall, ExtrapolatesThenBecomesUndetected)
{
  crane::VirtualBall ball;
  EXPECT_FALSE(ball.at(0.0).detected);
  ball.update(movingBall(), 10.0);
  EXPECT_TRUE(ball.at(10.1).detected);
  EXPECT_NEAR(ball.at(10.1).position.x, 0.35, 1e-9);
  EXPECT_FALSE(ball.at(10.6).detected);
}

class VirtualBallProviderTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  auto receivedBall(bool enabled) -> crane_msgs::msg::BallInfo
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {{"vision_address", "127.0.0.1"},
       {"vision_port", 0},
       {"tracker_address", "127.0.0.1"},
       {"tracker_port", 0},
       {"virtual_ball_enabled", enabled}});
    auto node = std::make_shared<rclcpp::Node>("test_virtual_ball", options);
    crane::WorldModelDataProvider provider(*node);
    auto pub = node->create_publisher<crane_msgs::msg::BallInfo>("/virtual_ball/state", 1);
    for (int i = 0; i < 20; ++i) {
      pub->publish(movingBall());
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      rclcpp::spin_some(node);
    }
    return provider.getMsg().ball_info;
  }
};

TEST_F(VirtualBallProviderTest, IgnoredUnlessEnabled)
{
  EXPECT_FALSE(receivedBall(false).detected);
}

TEST_F(VirtualBallProviderTest, ReplacesBallWhenEnabled)
{
  const auto ball = receivedBall(true);
  EXPECT_TRUE(ball.detected);
  EXPECT_NEAR(ball.position.x, 0.3, 0.05);
}
}  // namespace
