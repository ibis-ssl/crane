// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <crane_world_model_publisher/tracker_source_recorder.hpp>
#include <string>

namespace
{
using std::chrono_literals::operator""ms;

auto packet(const std::string & uuid, const std::string & name, unsigned number, double timestamp)
{
  robocup_ssl::TrackerWrapperPacket packet;
  packet.set_uuid(uuid);
  if (!name.empty()) packet.set_source_name(name);
  packet.mutable_tracked_frame()->set_frame_number(number);
  packet.mutable_tracked_frame()->set_timestamp(timestamp);
  return packet;
}

const std::chrono::system_clock::time_point RECEIVED{std::chrono::milliseconds{1'766'000'000'250}};

TEST(TrackerSourceRecorder, KeepsLatestFrameAndCountsReceivedFrames)
{
  crane::TrackerSourceRecorder recorder;
  recorder.record(packet("a", "duck-crane", 1, 1'766'000'000.0), true, RECEIVED);
  recorder.record(packet("a", "", 2, 1'766'000'000.2), true, RECEIVED);

  const auto sources = recorder.take();
  ASSERT_EQ(sources.size(), 1u);
  EXPECT_EQ(sources[0].source_name, "duck-crane");
  EXPECT_EQ(sources[0].received_frames, 2u);
  EXPECT_EQ(sources[0].frame_number, 2u);
  EXPECT_EQ(sources[0].received_stamp.sec, 1'766'000'000);
  EXPECT_EQ(sources[0].received_stamp.nanosec, 250'000'000u);
  EXPECT_NEAR(sources[0].frame_age_ms, 50.0f, 0.01f);
  EXPECT_TRUE(recorder.take().empty());

  // 名前は最初に届いたものを、配信の周期をまたいで使う
  recorder.record(packet("a", "", 3, 1'766'000'000.2), true, RECEIVED);
  EXPECT_EQ(recorder.take().at(0).source_name, "duck-crane");
}

TEST(TrackerSourceRecorder, LimitsUnselectedSourcesButAlwaysKeepsTheSelectedOne)
{
  crane::TrackerSourceRecorder recorder;
  for (int i = 0; i < 10; ++i) {
    recorder.record(packet("other-" + std::to_string(i), "x", 1, 0.0), false, RECEIVED);
  }
  recorder.record(packet("selected", "ER-FORCE", 1, 0.0), true, RECEIVED);

  const auto sources = recorder.take();
  ASSERT_EQ(sources.size(), 5u);
  EXPECT_EQ(std::ranges::count_if(sources, [](const auto & s) { return s.selected; }), 1);
  EXPECT_EQ(sources.back().source_name, "ER-FORCE");
}

TEST(TrackerSourceRecorder, MissingOptionalFieldsBecomeNan)
{
  auto wrapper = packet("a", "duck-crane", 1, 0.0);
  auto * full = wrapper.mutable_tracked_frame()->add_robots();
  full->mutable_robot_id()->set_id(8);
  full->mutable_robot_id()->set_team(robocup_ssl::YELLOW);
  full->mutable_pos()->set_x(1.5f);
  full->mutable_pos()->set_y(-0.5f);
  full->set_orientation(0.25f);
  auto * minimal = wrapper.mutable_tracked_frame()->add_robots();
  *minimal = *full;
  minimal->mutable_robot_id()->set_team(robocup_ssl::BLUE);
  full->mutable_vel()->set_x(2.0f);
  full->mutable_vel()->set_y(0.0f);
  full->set_vel_angular(3.0f);
  full->set_visibility(0.5f);

  crane::TrackerSourceRecorder recorder;
  recorder.record(wrapper, true, RECEIVED);
  const auto robots = recorder.take().at(0).robots;

  ASSERT_EQ(robots.size(), 2u);
  EXPECT_TRUE(robots[0].is_yellow);
  EXPECT_EQ(robots[0].id, 8);
  EXPECT_DOUBLE_EQ(robots[0].pose.x, 1.5);
  EXPECT_DOUBLE_EQ(robots[0].pose.theta, 0.25);
  EXPECT_DOUBLE_EQ(robots[0].velocity.x, 2.0);
  EXPECT_DOUBLE_EQ(robots[0].velocity.theta, 3.0);
  EXPECT_FLOAT_EQ(robots[0].visibility, 0.5f);
  EXPECT_FALSE(robots[1].is_yellow);
  EXPECT_TRUE(std::isnan(robots[1].velocity.x));
  EXPECT_TRUE(std::isnan(robots[1].velocity.theta));
  EXPECT_TRUE(std::isnan(robots[1].visibility));
}
}  // namespace
