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
using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;

struct SourceCase
{
  std::string selected;
  std::string first;
};

class TrackerSourceTest : public ::testing::TestWithParam<SourceCase>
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
  const auto & [selected, first] = GetParam();
  const auto & expected = selected.empty() ? first : selected;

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

  unsigned seq = 0;
  auto send = [&](const std::string & source, int id, const std::string & uuid) {
    robocup_ssl::TrackerWrapperPacket packet;
    packet.set_uuid(uuid);
    if (!source.empty()) {
      packet.set_source_name(source);
    }
    auto * frame = packet.mutable_tracked_frame();
    frame->set_frame_number(++seq);
    frame->set_timestamp(seq * 0.01);
    auto * robot = frame->add_robots();
    robot->mutable_robot_id()->set_team(robocup_ssl::BLUE);
    robot->mutable_robot_id()->set_id(id);
    robot->mutable_pos()->set_x(id);
    robot->mutable_pos()->set_y(0);
    robot->set_orientation(0);
    sender.send_to(boost::asio::buffer(packet.SerializeAsString()), endpoint);
  };

  auto uuid = [](const std::string & source) { return "test-" + source; };
  send(expected, 6, "");  // 名前だけでは送信元を識別できない。
  send(first, 0, uuid(first));
  send("duck-crane", 1, uuid("duck-crane"));
  send("ER-FORCE", 2, uuid("ER-FORCE"));
  send("", 3, uuid(""));
  send(expected, 5, "second-producer-with-the-same-name");
  send("", 7, uuid(expected));  // 同じ UUID なら任意の名前を省略したフレームも同一送信元。
  send(expected.empty() ? "later-announced" : expected, 8, uuid(expected));
  send("conflicting-name", 9, uuid(expected));
  send(expected, 4, uuid(expected));

  const auto & blue = provider.getRobotInfo(0);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!blue.at(4).available_tracker && std::chrono::steady_clock::now() < deadline) {
    provider.on_udp_timer();
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(blue.at(4).available_tracker);
  EXPECT_EQ(blue.at(1).available_tracker, expected == "duck-crane");
  EXPECT_EQ(blue.at(2).available_tracker, expected == "ER-FORCE");
  EXPECT_EQ(blue.at(3).available_tracker, expected.empty());
  EXPECT_FALSE(blue.at(5).available_tracker);
  EXPECT_FALSE(blue.at(6).available_tracker);
  EXPECT_TRUE(blue.at(7).available_tracker);
  EXPECT_TRUE(blue.at(8).available_tracker);
  EXPECT_FALSE(blue.at(9).available_tracker);

  const auto sources = provider.takeTrackerSources();
  ASSERT_GE(sources.size(), 2u);  // 採用しなかった送信元も記録には残る
  for (const auto & source : sources) {
    EXPECT_FALSE(source.uuid.empty());
    if (source.uuid != uuid(expected)) {
      EXPECT_FALSE(source.selected) << source.uuid;
      continue;
    }
    EXPECT_TRUE(source.selected);
    EXPECT_EQ(source.frame_number, seq);
    EXPECT_DOUBLE_EQ(source.frame_timestamp, seq * 0.01);
    ASSERT_EQ(source.robots.size(), 1u);
    EXPECT_EQ(source.robots[0].id, 4);
  }
  EXPECT_TRUE(provider.takeTrackerSources().empty());  // 途絶えた送信元は載せ続けない
}

// 選択中の送信元が途絶えたら固定を解き、
// 同じ名前で UUID が変わった送信元（再起動後の Duck など）に追従する。
TEST(TrackerSourceReselectTest, FollowsRestartedSourceWithNewUuid)
{
  rclcpp::init(0, nullptr);
  {
    boost::asio::io_context io;
    const auto localhost = boost::asio::ip::address_v4::loopback();
    udp::socket reserve(io, udp::endpoint(localhost, 0));
    const auto endpoint = reserve.local_endpoint();
    udp::socket sender(io, udp::endpoint(localhost, 0));
    reserve.close();

    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {{"vision_address", "127.0.0.1"},
       {"vision_port", 0},
       {"tracker_address", "127.0.0.1"},
       {"tracker_port", static_cast<int>(endpoint.port())},
       {"tracker_source_name", "duck-crane"},
       {"tracker_source_stale_timeout_sec", 0.3},
       {"robot_vision_hold_sec", 10.0}});
    rclcpp::Node node("test_tracker_reselect", options);
    crane::WorldModelDataProvider provider(node);

    unsigned seq = 0;
    auto send = [&](int id, const std::string & uuid) {
      robocup_ssl::TrackerWrapperPacket packet;
      packet.set_uuid(uuid);
      packet.set_source_name("duck-crane");
      auto * frame = packet.mutable_tracked_frame();
      frame->set_frame_number(++seq);
      frame->set_timestamp(seq * 0.01);
      auto * robot = frame->add_robots();
      robot->mutable_robot_id()->set_team(robocup_ssl::BLUE);
      robot->mutable_robot_id()->set_id(id);
      robot->mutable_pos()->set_x(id);
      robot->mutable_pos()->set_y(0);
      robot->set_orientation(0);
      sender.send_to(boost::asio::buffer(packet.SerializeAsString()), endpoint);
    };
    const auto & blue = provider.getRobotInfo(0);
    auto wait_for = [&](int id) {
      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (!blue.at(id).available_tracker && std::chrono::steady_clock::now() < deadline) {
        provider.on_udp_timer();
        std::this_thread::sleep_for(1ms);
      }
      return blue.at(id).available_tracker;
    };

    send(1, "uuid-before-restart");
    ASSERT_TRUE(wait_for(1));
    // 途絶える前は別 UUID を受け付けない。
    send(2, "uuid-after-restart");
    send(1, "uuid-before-restart");
    for (int i = 0; i < 50; ++i) {
      provider.on_udp_timer();
      std::this_thread::sleep_for(1ms);
    }
    EXPECT_FALSE(blue.at(2).available_tracker);

    std::this_thread::sleep_for(400ms);
    send(2, "uuid-after-restart");
    EXPECT_TRUE(wait_for(2));
  }
  rclcpp::shutdown();
}

INSTANTIATE_TEST_SUITE_P(
  Sources, TrackerSourceTest,
  ::testing::Values(
    SourceCase{"duck-crane", "ER-FORCE"}, SourceCase{"ER-FORCE", "duck-crane"},
    SourceCase{"", "duck-crane"}, SourceCase{"", "ER-FORCE"}, SourceCase{"", ""}));
}  // namespace
