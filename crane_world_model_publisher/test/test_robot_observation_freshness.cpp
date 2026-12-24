// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <boost/asio.hpp>
#include <chrono>
#include <crane_world_model_publisher/robot_observation_freshness.hpp>
#include <crane_world_model_publisher/world_model_data_provider.hpp>
#include <limits>
#include <memory>
#include <string>
#include <thread>

namespace
{
using boost::asio::ip::udp;
using crane::RobotObservationFreshness;
using std::chrono_literals::operator""ms;

constexpr int64_t MS = 1'000'000;

auto at(double x, int64_t time_ms, double vx = 0.0) -> crane::TrackedRobotSample
{
  return {.x = x, .vx = vx, .recv_time_ns = time_ms * MS};
}

TEST(RobotObservationFreshness, ExtrapolationDoesNotRefreshAndKeepsPoseTimePair)
{
  RobotObservationFreshness freshness;
  freshness.onTracked(at(0.0, 0, 2.0));
  ASSERT_TRUE(freshness.onDetection(0.02, 0.0, 10 * MS));
  freshness.onTracked(at(0.024, 12, 2.0));
  for (int t = 13; t <= 500; ++t) freshness.onTracked(at(0.002 * t, t, 2.0));  // 外挿

  EXPECT_EQ(freshness.lastObservationNs(), 10 * MS);
  EXPECT_FALSE(freshness.isStale(100 * MS, 0.1));
  EXPECT_TRUE(freshness.isStale(111 * MS, 0.1));
  // 検出の後に届いた最初の出力の、位置と時刻の組
  ASSERT_TRUE(freshness.lastGood().has_value());
  EXPECT_DOUBLE_EQ(freshness.lastGood()->x, 0.024);
  EXPECT_EQ(freshness.lastGood()->recv_time_ns, 12 * MS);
}

TEST(RobotObservationFreshness, IgnoresMisdetectionFarFromTracker)
{
  RobotObservationFreshness freshness;
  EXPECT_TRUE(freshness.isStale(0, 0.1));  // 一度も観測していない
  EXPECT_FALSE(freshness.onDetection(0.0, 0.0, 0));
  freshness.onTracked(at(0.0, 0));
  EXPECT_FALSE(freshness.onDetection(1.0, 0.0, MS));
  EXPECT_FALSE(freshness.onDetection(std::numeric_limits<double>::quiet_NaN(), 0.0, MS));
  EXPECT_FALSE(freshness.lastObservationNs().has_value());
  // 速いほど、検出とトラッカーの時刻の差による位置のずれを許す
  EXPECT_FALSE(freshness.onDetection(0.4, 0.0, MS));
  freshness.onTracked(at(0.0, 1, 3.0));
  EXPECT_TRUE(freshness.onDetection(0.4, 0.0, MS));
}

// 検出とトラッカーは別々にまとめて処理される。処理した順ではなく受信時刻で組にする
TEST(RobotObservationFreshness, MatchesByReceiveTimeNotByProcessingOrder)
{
  RobotObservationFreshness freshness;
  freshness.onTracked(at(0.0, 0));
  freshness.onDetection(0.0, 0.0, 9 * MS);
  freshness.onTracked(at(0.01, 4));  // 検出より前に受けていた出力
  EXPECT_FALSE(freshness.lastGood().has_value());
  freshness.onTracked(at(0.02, 10));
  ASSERT_TRUE(freshness.lastGood().has_value());
  EXPECT_DOUBLE_EQ(freshness.lastGood()->x, 0.02);

  // 次の検出が先に処理されても、その前の検出に対応する出力を取りこぼさない
  freshness.onDetection(0.03, 0.0, 12 * MS);
  freshness.onDetection(0.05, 0.0, 19 * MS);
  freshness.onTracked(at(0.04, 15));
  EXPECT_DOUBLE_EQ(freshness.lastGood()->x, 0.04);
}

TEST(RobotObservationFreshness, OutputResumedLongAfterDetectionIsNotGood)
{
  RobotObservationFreshness freshness;
  freshness.onTracked(at(0.0, 0));
  freshness.onDetection(0.0, 0.0, 5 * MS);
  freshness.onTracked(at(0.01, 6));
  freshness.onDetection(0.02, 0.0, 10 * MS);
  freshness.onTracked(at(2.0, 3000));  // 途絶の後、外挿だけで再開
  EXPECT_DOUBLE_EQ(freshness.lastGood()->x, 0.01);
}

TEST(RobotObservationFreshness, DetectionIsNotComparedWithDeadTracker)
{
  RobotObservationFreshness freshness;
  freshness.onTracked(at(0.0, 0));
  EXPECT_TRUE(freshness.onDetection(0.0, 0.0, 100 * MS));
  EXPECT_FALSE(freshness.onDetection(0.0, 0.0, 101 * MS));
}

TEST(RobotObservationFreshness, RecoversAtDistantPlaceOnceTrackerFollows)
{
  RobotObservationFreshness freshness;
  freshness.onTracked(at(0.0, 0));
  freshness.onDetection(0.0, 0.0, 0);
  EXPECT_FALSE(freshness.onDetection(2.5, 0.0, 900 * MS));  // トラッカーはまだ元の場所
  freshness.onTracked(at(2.5, 910));
  EXPECT_TRUE(freshness.onDetection(2.5, 0.0, 916 * MS));
  freshness.onTracked(at(2.5, 917));
  EXPECT_FALSE(freshness.isStale(920 * MS, 0.1));
  EXPECT_DOUBLE_EQ(freshness.lastGood()->x, 2.5);
}

// Vision とトラッカーを UDP で送り、world model に出る機体を調べる
class ObservationHoldTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void start(double max_age_sec, bool use_sim_time = false)
  {
    const auto localhost = boost::asio::ip::address_v4::loopback();
    {
      udp::socket a(io_, udp::endpoint(localhost, 0));
      udp::socket b(io_, udp::endpoint(localhost, 0));
      vision_ = a.local_endpoint();
      tracker_ = b.local_endpoint();
    }
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {{"vision_address", "127.0.0.1"},
       {"vision_port", static_cast<int>(vision_.port())},
       {"tracker_address", "127.0.0.1"},
       {"tracker_port", static_cast<int>(tracker_.port())},
       {"robot_vision_hold_sec", 0.3},
       {"use_sim_time", use_sim_time},
       {"robot_observation_max_age_sec", max_age_sec}});
    node_ = std::make_unique<rclcpp::Node>("test_observation_hold", options);
    provider_ = std::make_unique<crane::WorldModelDataProvider>(*node_);
    provider_->setOurTeamColor(crane::TeamColor::BLUE);
  }

  void detect(double x)
  {
    robocup_ssl::SSL_WrapperPacket packet;
    auto * detection = packet.mutable_detection();
    detection->set_frame_number(1);
    detection->set_t_capture(1.0);
    detection->set_t_sent(1.0);
    detection->set_camera_id(0);
    auto * robot = detection->add_robots_blue();
    robot->set_confidence(1.0f);
    robot->set_robot_id(3);
    robot->set_x(static_cast<float>(x * 1000.0));
    robot->set_y(0.0f);
    robot->set_orientation(0.0f);
    robot->set_pixel_x(0.0f);
    robot->set_pixel_y(0.0f);
    sender_.send_to(boost::asio::buffer(packet.SerializeAsString()), vision_);
    process();
  }

  void track(double x)
  {
    robocup_ssl::TrackerWrapperPacket packet;
    packet.set_uuid("u");
    auto * frame = packet.mutable_tracked_frame();
    frame->set_frame_number(++sequence_);
    frame->set_timestamp(sequence_ * 0.01);
    auto * robot = frame->add_robots();
    robot->mutable_robot_id()->set_team(robocup_ssl::BLUE);
    robot->mutable_robot_id()->set_id(3);
    robot->mutable_pos()->set_x(static_cast<float>(x));
    robot->mutable_pos()->set_y(0.0f);
    robot->set_orientation(0.0f);
    robot->mutable_vel()->set_x(1.0f);
    robot->mutable_vel()->set_y(0.0f);
    sender_.send_to(boost::asio::buffer(packet.SerializeAsString()), tracker_);
    process();
  }

  // 受信スレッドに届くのを待ってから処理する
  void process()
  {
    std::this_thread::sleep_for(5ms);
    provider_->on_udp_timer();
  }

  // x から 1 m/s で seconds の間、検出なしで外挿し続ける
  void extrapolate(double x, std::chrono::milliseconds duration)
  {
    const auto begin = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - begin < duration) {
      const std::chrono::duration<double> t = std::chrono::steady_clock::now() - begin;
      track(x + t.count());
    }
  }

  // 公開される味方の機体
  auto robot() { return provider_->getMsg().robot_info_ours.at(3); }

  boost::asio::io_context io_;
  udp::socket sender_{io_, udp::endpoint(boost::asio::ip::address_v4::loopback(), 0)};
  udp::endpoint vision_, tracker_;
  std::unique_ptr<rclcpp::Node> node_;
  std::unique_ptr<crane::WorldModelDataProvider> provider_;
  unsigned sequence_{0};
};

TEST_F(ObservationHoldTest, DisabledByDefaultButObservationTimeIsRecorded)
{
  start(0.0);
  track(1.0);
  EXPECT_EQ(provider_->getMsg().robot_info_ours.at(3).last_observation_stamp.sec, 0);
  detect(1.0);
  extrapolate(1.0, 400ms);

  EXPECT_TRUE(robot().available_vision);
  EXPECT_EQ(robot().pose_source, crane_msgs::msg::RobotInfo::POSE_SOURCE_TRACKER);
  EXPECT_GT(robot().pose.x, 1.3);
  const auto msg = provider_->getMsg();
  const auto & recorded = msg.robot_info_ours.at(3);
  const double age =
    (rclcpp::Time(msg.header.stamp) - rclcpp::Time(recorded.last_observation_stamp)).seconds();
  EXPECT_GT(age, 0.39);
  EXPECT_LT(age, 2.0);
}

TEST_F(ObservationHoldTest, ReturnsToLastObservationThenBecomesUnavailableAndRecovers)
{
  start(0.05);
  track(1.0);
  // 一度も検出されていない機体は採用しない。時刻が残ると受け手が利用可能に戻してしまう
  EXPECT_FALSE(robot().available_vision);
  EXPECT_EQ(robot().last_tracker_detection_stamp, builtin_interfaces::msg::Time{});
  detect(1.0);
  track(1.01);
  ASSERT_TRUE(robot().available_vision);
  const auto observed_stamp = robot().vision.stamp;

  extrapolate(1.01, 120ms);
  EXPECT_TRUE(robot().available_vision);
  EXPECT_EQ(robot().pose_source, crane_msgs::msg::RobotInfo::POSE_SOURCE_HELD);
  EXPECT_NEAR(robot().pose.x, 1.01, 1e-6);
  EXPECT_NEAR(robot().vision.pose.x, 1.01, 1e-6);
  EXPECT_EQ(robot().vision.stamp, observed_stamp);

  extrapolate(1.13, 300ms);
  EXPECT_FALSE(robot().available_vision);
  EXPECT_FALSE(robot().available_tracker);
  EXPECT_NEAR(robot().vision.pose.x, 1.01, 1e-6);

  track(3.0);  // 離れた場所で再び追跡される
  detect(3.0);
  track(3.0);
  EXPECT_TRUE(robot().available_vision);
  EXPECT_EQ(robot().pose_source, crane_msgs::msg::RobotInfo::POSE_SOURCE_TRACKER);
  EXPECT_NEAR(robot().pose.x, 3.0, 1e-6);
}

TEST_F(ObservationHoldTest, DeadlineWorksEvenIfTrackerStops)
{
  start(0.05);
  track(1.0);
  detect(1.0);
  track(1.01);
  extrapolate(1.01, 40ms);
  std::this_thread::sleep_for(60ms);  // 外挿の途中でトラッカーの出力が止まる
  EXPECT_EQ(robot().pose_source, crane_msgs::msg::RobotInfo::POSE_SOURCE_HELD);
  EXPECT_NEAR(robot().pose.x, 1.01, 1e-6);
  std::this_thread::sleep_for(300ms);
  EXPECT_FALSE(robot().available_vision);
  EXPECT_NEAR(robot().vision.pose.x, 1.01, 1e-6);
}

// sim time で /clock がまだ来ていなくても、Vision の処理を止めない
TEST_F(ObservationHoldTest, UninitializedSimTimeDoesNotStopVisionProcessing)
{
  start(0.0, true);
  ASSERT_EQ(node_->get_clock()->now().nanoseconds(), 0);
  track(1.0);
  detect(1.0);
  EXPECT_EQ(robot().last_observation_stamp, builtin_interfaces::msg::Time{});
  EXPECT_NEAR(robot().pose.x, 1.0, 1e-6);
}
}  // namespace
