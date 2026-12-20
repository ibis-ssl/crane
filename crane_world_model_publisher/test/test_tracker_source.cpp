// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <boost/asio.hpp>
#include <chrono>
#include <crane_world_model_publisher/world_model_data_provider.hpp>
#include <string>
#include <thread>
#include <vector>

namespace
{
using boost::asio::ip::udp;
using namespace std::chrono_literals;

class TrackerSourceTest : public ::testing::TestWithParam<std::string>
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

// 同一の UDP ソケットから送った最後の正当なフレームを目印に、
// 別名や名前なしのフレームにしか存在しない機体が world model に混入していないか調べる。
TEST_P(TrackerSourceTest, AcceptsOnlyTheSelectedFramesOnLoopback)
{
  boost::asio::io_context io;
  const auto localhost = boost::asio::ip::address_v4::loopback();
  udp::socket reserve(io, udp::endpoint(localhost, 0));
  const auto endpoint = reserve.local_endpoint();
  udp::socket sender(io, udp::endpoint(localhost, 0));
  reserve.close();
  const auto & selected = GetParam();

  rclcpp::NodeOptions options;
  std::vector<rclcpp::Parameter> params{
    {"vision_address", "127.0.0.1"},
    {"vision_port", 0},
    {"tracker_address", "127.0.0.1"},
    {"tracker_port", static_cast<int>(endpoint.port())},
    {"robot_vision_hold_sec", 10.0}};
  // 空文字の試験ではパラメータ自体を渡さず、従来の起動を再現する。
  if (!selected.empty()) {
    params.emplace_back("tracker_source_name", selected);
  }
  options.parameter_overrides(params);
  rclcpp::Node node("test_tracker_source", options);
  crane::WorldModelDataProvider provider(node);

  auto send = [&](const std::string & source, int id) {
    robocup_ssl::TrackerWrapperPacket packet;
    packet.set_uuid("test-" + source);
    if (!source.empty()) {
      packet.set_source_name(source);
    }
    auto * frame = packet.mutable_tracked_frame();
    frame->set_frame_number(id);
    frame->set_timestamp(id);
    auto * robot = frame->add_robots();
    robot->mutable_robot_id()->set_team(robocup_ssl::BLUE);
    robot->mutable_robot_id()->set_id(id);
    robot->mutable_pos()->set_x(id);
    robot->mutable_pos()->set_y(0);
    robot->set_orientation(0);
    sender.send_to(boost::asio::buffer(packet.SerializeAsString()), endpoint);
  };

  send("duck-crane", 1);
  send("ER-FORCE", 2);
  send("", 3);
  send(selected, 4);

  const auto & blue = provider.getRobotInfo(0);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!blue.at(4).available_tracker && std::chrono::steady_clock::now() < deadline) {
    provider.on_udp_timer();
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(blue.at(4).available_tracker);
  EXPECT_EQ(blue.at(1).available_tracker, selected.empty() || selected == "duck-crane");
  EXPECT_EQ(blue.at(2).available_tracker, selected.empty() || selected == "ER-FORCE");
  EXPECT_EQ(blue.at(3).available_tracker, selected.empty());
}

INSTANTIATE_TEST_SUITE_P(
  Sources, TrackerSourceTest, ::testing::Values("duck-crane", "ER-FORCE", ""));
}  // namespace
