// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// ibis_sender_node が /robot_commands を送信前に整える処理（kick/dribble の clamp、
// vision 経過時間の飽和、theta の保持、no_movement）を、トピックの入出力だけで固定する。
// ノードのクラスは実行ファイルのソースにしか無いので、main を改名して取り込む。
#define main ibis_sender_node_main
#include "../src/ibis_sender_node.cpp"  // NOLINT(build/include)
#undef main

#include <gtest/gtest.h>

#include <chrono>
#include <crane_msgs/msg/robot_commands.hpp>
#include <crane_msgs/msg/robot_feedback_array.hpp>
#include <crane_msgs/msg/world_model.hpp>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <vector>

using crane_msgs::msg::RobotCommand;
using crane_msgs::msg::RobotCommands;
using crane_msgs::msg::WorldModel;
using std::chrono_literals::operator""ms;

class SenderCallbackTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void startSender(bool no_movement, std::vector<rclcpp::Parameter> extra = {})
  {
    rclcpp::NodeOptions options;
    std::vector<rclcpp::Parameter> overrides = {
      {"unicast_to_robot_ip", false}, {"target_address", "127.0.0.1"},
      {"sim_port_base", 50990},       {"position_control.config_port", 50998},
      {"no_movement", no_movement},   {"kick_power_limit_straight", 0.5},
      {"kick_power_limit_chip", 0.8},
    };
    overrides.insert(overrides.end(), extra.begin(), extra.end());
    options.parameter_overrides(overrides);
    sender_ = std::make_shared<crane::IbisSenderNode>(options);
    probe_ = std::make_shared<rclcpp::Node>("sender_callback_probe");
    world_model_pub_ = probe_->create_publisher<WorldModel>("/world_model", 10);
    commands_pub_ = probe_->create_publisher<RobotCommands>("/robot_commands", 10);
    sent_sub_ = probe_->create_subscription<RobotCommands>(
      "/sent_robot_commands", 10, [this](const RobotCommands & msg) { sent_.push_back(msg); });
    executor_.add_node(sender_);
    executor_.add_node(probe_);

    spinUntil([this] {
      return world_model_pub_->get_subscription_count() > 0 &&
             commands_pub_->get_subscription_count() > 0 && sent_sub_->get_publisher_count() > 0;
    });
  }

  void TearDown() override
  {
    if (sender_) {
      executor_.remove_node(sender_);
      executor_.remove_node(probe_);
    }
  }

  template <class Pred>
  bool spinUntil(Pred pred, std::chrono::milliseconds timeout = 3000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (pred()) return true;
      executor_.spin_some(10ms);
    }
    return pred();
  }

  // id 1 を vision_age 前に検出したワールドモデルを送り、その検出時刻を返す
  // pose_source で、pose が観測とは別の値（odom 代用など）である状態を作る
  rclcpp::Time publishWorldModel(
    std::chrono::milliseconds vision_age, double pose_x = 0.0,
    uint8_t pose_source = crane_msgs::msg::RobotInfo::POSE_SOURCE_TRACKER)
  {
    WorldModel wm;
    const auto now = rclcpp::Clock(RCL_ROS_TIME).now();
    wm.header.stamp = now;
    wm.latency_config.valid = latency_config_valid_;
    wm.latency_config.observation_sec = 0.0125;
    wm.latency_config.actuation_sec = 0.08;  // 機体へは送らない
    crane_msgs::msg::RobotInfo robot;
    robot.id = 1;
    robot.available_vision = true;
    robot.available_feedback = true;
    robot.has_error = false;
    const auto vision_stamp = now - rclcpp::Duration(vision_age);
    robot.vision.stamp = vision_stamp;
    robot.pose.x = pose_x;
    robot.pose_source = pose_source;
    robot.vision.pose.theta = VISION_THETA;
    wm.robot_info_ours.push_back(robot);
    world_model_pub_->publish(wm);
    // 受信を待つ手段が無いので、配送に十分な時間だけ回す
    spinUntil([] { return false; }, 300ms);
    return vision_stamp;
  }

  std::optional<RobotCommands> send(const RobotCommands & msg)
  {
    const auto before = sent_.size();
    commands_pub_->publish(msg);
    if (!spinUntil([&] { return sent_.size() > before; })) {
      return std::nullopt;
    }
    return sent_.back();
  }

  static constexpr double VISION_THETA = 0.7;
  static constexpr double THETA_OFFSET = 0.4;  // 半面練習モードの向きの補正

  static RobotCommand command(uint8_t id)
  {
    RobotCommand cmd;
    cmd.robot_id = id;
    cmd.control_mode = RobotCommand::POLAR_VELOCITY_TARGET_MODE;
    return cmd;
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<crane::IbisSenderNode> sender_;
  rclcpp::Node::SharedPtr probe_;
  rclcpp::Publisher<WorldModel>::SharedPtr world_model_pub_;
  rclcpp::Publisher<RobotCommands>::SharedPtr commands_pub_;
  rclcpp::Subscription<RobotCommands>::SharedPtr sent_sub_;
  std::vector<RobotCommands> sent_;
  bool latency_config_valid_{true};
};

TEST_F(SenderCallbackTest, DoesNotSendBeforeWorldModel)
{
  startSender(false);
  RobotCommands msg;
  msg.robot_commands.push_back(command(1));
  commands_pub_->publish(msg);
  spinUntil([] { return false; }, 500ms);
  EXPECT_TRUE(sent_.empty());
}

TEST_F(SenderCallbackTest, DoesNotSendWithoutLatencyConfig)
{
  startSender(false);
  latency_config_valid_ = false;
  publishWorldModel(0ms);
  RobotCommands msg;
  msg.robot_commands.push_back(command(1));
  commands_pub_->publish(msg);
  spinUntil([] { return false; }, 500ms);
  EXPECT_TRUE(sent_.empty());

  latency_config_valid_ = true;
  publishWorldModel(0ms);
  EXPECT_TRUE(send(msg).has_value());
}

TEST_F(SenderCallbackTest, ClampsKickAndDribbleAndFillsLatency)
{
  startSender(false);
  publishWorldModel(0ms);

  RobotCommands msg;
  auto straight = command(1);
  straight.kick_power = 0.9f;
  straight.dribble_power = 1.5f;
  msg.robot_commands.push_back(straight);
  auto chip = command(1);
  chip.chip_enable = true;
  chip.kick_power = 0.9f;
  chip.dribble_power = -0.2f;
  msg.robot_commands.push_back(chip);
  auto negative = command(1);
  negative.kick_power = -0.3f;
  msg.robot_commands.push_back(negative);

  const auto sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  ASSERT_EQ(sent->robot_commands.size(), 3u);
  EXPECT_FLOAT_EQ(sent->robot_commands[0].kick_power, 0.5f);
  EXPECT_FLOAT_EQ(sent->robot_commands[0].dribble_power, 1.0f);
  EXPECT_FLOAT_EQ(sent->robot_commands[1].kick_power, 0.8f);
  EXPECT_FLOAT_EQ(sent->robot_commands[1].dribble_power, 0.0f);
  EXPECT_FLOAT_EQ(sent->robot_commands[2].kick_power, 0.0f);
  for (const auto & cmd : sent->robot_commands) {
    EXPECT_FLOAT_EQ(cmd.latency_ms, 12.5f);
    // POLAR モードで速度指令が空なら 0 の要素を 1 つ足す
    ASSERT_EQ(cmd.polar_velocity_target_mode.size(), 1u);
    EXPECT_FLOAT_EQ(cmd.polar_velocity_target_mode.front().target_velocity_r, 0.0f);
  }
}

TEST_F(SenderCallbackTest, ElapsedVisionTimeIsMeasuredAndSaturated)
{
  startSender(false);

  const auto vision_stamp = publishWorldModel(2000ms);
  RobotCommands msg;
  msg.robot_commands.push_back(command(1));
  // ワールドモデルに無い id（範囲外）は例外経路で最大値にする
  msg.robot_commands.push_back(command(25));
  auto sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  // header.stamp は送信側が経過時間の計算に使った現在時刻なので、配送遅延に依らず比べられる
  const double expected_ms =
    (rclcpp::Time(sent->header.stamp, RCL_ROS_TIME) - vision_stamp).nanoseconds() / 1e6;
  EXPECT_GT(expected_ms, 2000.0);
  EXPECT_NEAR(sent->robot_commands[0].elapsed_time_ms_since_last_vision, expected_ms, 1.0);
  EXPECT_EQ(sent->robot_commands[1].elapsed_time_ms_since_last_vision, 65535);

  // 65535ms を超えたら巻き戻らずに最大値で止まる
  publishWorldModel(100000ms);
  msg.robot_commands.resize(1);
  sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  EXPECT_EQ(sent->robot_commands[0].elapsed_time_ms_since_last_vision, 65535);
}

TEST_F(SenderCallbackTest, HoldsPreviousThetaWithinTolerance)
{
  startSender(false);
  publishWorldModel(0ms);

  auto cmd = command(1);
  cmd.local_planner_config.theta_tolerance = 0.1f;
  RobotCommands msg;

  cmd.target_theta = 1.0f;
  msg.robot_commands = {cmd};
  auto sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  EXPECT_FLOAT_EQ(sent->robot_commands[0].target_theta, 1.0f);

  cmd.target_theta = 1.05f;
  msg.robot_commands = {cmd};
  sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  EXPECT_FLOAT_EQ(sent->robot_commands[0].target_theta, 1.0f);

  cmd.target_theta = 1.5f;
  msg.robot_commands = {cmd};
  sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  EXPECT_FLOAT_EQ(sent->robot_commands[0].target_theta, 1.5f);
}

TEST_F(SenderCallbackTest, NoMovementStopsEveryRobot)
{
  startSender(true);
  publishWorldModel(0ms);

  auto cmd = command(1);
  cmd.control_mode = RobotCommand::POSITION_TARGET_MODE;
  cmd.omega_limit = 5.0f;
  cmd.chip_enable = true;
  cmd.kick_power = 0.5f;
  cmd.dribble_power = 0.5f;
  RobotCommands msg;
  msg.robot_commands = {cmd};

  const auto sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  const auto & out = sent->robot_commands[0];
  EXPECT_EQ(out.control_mode, RobotCommand::POLAR_VELOCITY_TARGET_MODE);
  ASSERT_EQ(out.polar_velocity_target_mode.size(), 1u);
  EXPECT_FLOAT_EQ(out.polar_velocity_target_mode.front().target_velocity_r, 0.0f);
  EXPECT_FLOAT_EQ(out.polar_velocity_target_mode.front().target_velocity_theta, 0.0f);
  EXPECT_FLOAT_EQ(out.omega_limit, 0.0f);
  EXPECT_FALSE(out.chip_enable);
  EXPECT_FLOAT_EQ(out.kick_power, 0.0f);
  EXPECT_FLOAT_EQ(out.dribble_power, 0.0f);
}

TEST_F(SenderCallbackTest, SendsOne65ByteDatagramPerRobotToItsOwnPort)
{
  // 機体 N は sim_port_base + N のポートへ、[CHECK_COUNTER][64B] が 1 つ届く
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  boost::asio::ip::udp::socket rx3(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50993));
  rx1.non_blocking(true);
  rx3.non_blocking(true);

  startSender(false);
  publishWorldModel(0ms);

  RobotCommands msg;
  msg.robot_commands = {command(1), command(3)};
  const auto sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  for (const auto & cmd : sent->robot_commands) {
    const auto factor = std::ranges::find_if(
      cmd.planning_factors, [](const auto & f) { return f.name == "SenderSent"; });
    ASSERT_NE(factor, cmd.planning_factors.end());
    EXPECT_EQ(factor->value, "1");
  }

  const auto receiveOne = [](boost::asio::ip::udp::socket & rx) {
    std::array<uint8_t, 1024> buf{};
    boost::system::error_code ec;
    const auto n = rx.receive(boost::asio::buffer(buf), 0, ec);
    return ec ? std::vector<uint8_t>{} : std::vector<uint8_t>(buf.begin(), buf.begin() + n);
  };
  std::vector<uint8_t> datagram1;
  std::vector<uint8_t> datagram3;
  spinUntil([&] {
    if (datagram1.empty()) datagram1 = receiveOne(rx1);
    if (datagram3.empty()) datagram3 = receiveOne(rx3);
    return !datagram1.empty() && !datagram3.empty();
  });
  for (const auto & datagram : {datagram1, datagram3}) {
    ASSERT_EQ(datagram.size(), 65u);
    EXPECT_EQ(datagram[0], datagram[1 + CHECK_COUNTER]);
  }
}

TEST_F(SenderCallbackTest, TxSequenceIsDisabledByDefault)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  rx1.non_blocking(true);
  startSender(false);
  publishWorldModel(0ms);
  RobotCommands msg;
  msg.robot_commands = {command(1)};
  ASSERT_TRUE(send(msg).has_value());
  std::array<uint8_t, 1024> buf{};
  size_t n = 0;
  spinUntil([&] {
    boost::system::error_code ec;
    n = rx1.receive(boost::asio::buffer(buf), 0, ec);
    return !ec;
  });
  // 対応を確認していない送信先へ bit 6・7 を立てない（Atlas Main はフレームを拒否する）
  ASSERT_EQ(n, 65u);
  EXPECT_EQ(buf[1 + FLAGS] & ((1 << PATH_VALID) | (1 << SEQUENCE_VALID)), 0);
  EXPECT_EQ(buf[1 + TX_SEQUENCE_HIGH], 0);
  EXPECT_EQ(buf[1 + TX_SEQUENCE_LOW], 0);
}

TEST_F(SenderCallbackTest, TxSequenceIsPerRobotAndAdvancesPerDatagram)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  boost::asio::ip::udp::socket rx3(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50993));
  rx1.non_blocking(true);
  rx3.non_blocking(true);

  startSender(false, {rclcpp::Parameter("tx_sequence.enabled", true)});
  publishWorldModel(0ms);

  const auto receiveOne = [](boost::asio::ip::udp::socket & rx) {
    std::array<uint8_t, 1024> buf{};
    boost::system::error_code ec;
    const auto n = rx.receive(boost::asio::buffer(buf), 0, ec);
    return ec ? std::vector<uint8_t>{} : std::vector<uint8_t>(buf.begin(), buf.begin() + n);
  };
  // 機体 1 は毎回、機体 3 は 2 回目だけ送る。連番は機体ごとに数える
  const auto sequenceOf = [](const std::vector<uint8_t> & datagram) -> uint16_t {
    // 長さが違うと以降の添字が範囲外になるので、検査に失敗したら読まない
    if (datagram.size() != 65u) {
      ADD_FAILURE() << "datagram size " << datagram.size();
      return 0xFFFF;
    }
    EXPECT_NE(datagram[1 + FLAGS] & (1 << SEQUENCE_VALID), 0);
    return convertTwoByteToUInt16(datagram[1 + TX_SEQUENCE_HIGH], datagram[1 + TX_SEQUENCE_LOW]);
  };
  const auto sendAndReceive = [&](std::vector<uint8_t> ids) {
    RobotCommands msg;
    for (const auto id : ids) msg.robot_commands.push_back(command(id));
    EXPECT_TRUE(send(msg).has_value());
    std::vector<uint8_t> d1;
    std::vector<uint8_t> d3;
    spinUntil([&] {
      if (d1.empty()) d1 = receiveOne(rx1);
      if (d3.empty()) d3 = receiveOne(rx3);
      const bool want1 = std::ranges::count(ids, 1) > 0;
      const bool want3 = std::ranges::count(ids, 3) > 0;
      return (!want1 || !d1.empty()) && (!want3 || !d3.empty());
    });
    return std::make_pair(d1, d3);
  };

  auto [first1, first3] = sendAndReceive({1});
  ASSERT_FALSE(first1.empty());
  EXPECT_EQ(sequenceOf(first1), 0);
  auto [second1, second3] = sendAndReceive({1, 3});
  ASSERT_FALSE(second1.empty());
  ASSERT_FALSE(second3.empty());
  EXPECT_EQ(sequenceOf(second1), 1);
  EXPECT_EQ(sequenceOf(second3), 0);
}

namespace
{
// 位置制御設定パケット（既定の config_port 50998）を 1 つ受け取る。届かなければ空
std::vector<uint8_t> receiveConfig(boost::asio::ip::udp::socket & rx)
{
  std::vector<uint8_t> datagram;
  std::array<uint8_t, 1024> buf{};
  boost::system::error_code ec;
  const auto n = rx.receive(boost::asio::buffer(buf), 0, ec);
  if (!ec) datagram.assign(buf.begin(), buf.begin() + n);
  return datagram;
}

float floatAt(const std::vector<uint8_t> & d, size_t offset)
{
  float v;
  std::memcpy(&v, &d[offset], sizeof(v));
  return v;
}
}  // namespace

TEST_F(SenderCallbackTest, PositionControlConfigDefaultsToVersion2With28Bytes)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50998));
  rx.non_blocking(true);
  startSender(false);
  publishWorldModel(0ms);
  RobotCommands msg;
  msg.robot_commands = {command(1)};
  ASSERT_TRUE(send(msg).has_value());
  spinUntil([] { return false; }, 200ms);

  const auto d = receiveConfig(rx);
  ASSERT_EQ(d.size(), 28u);
  EXPECT_EQ(d[4], 2);
  EXPECT_EQ(d[5], 0xFF);
  EXPECT_FLOAT_EQ(floatAt(d, 8), 2.0f);   // kp の既定
  EXPECT_FLOAT_EQ(floatAt(d, 12), 3.0f);  // deceleration の既定
}

TEST_F(SenderCallbackTest, PositionControlConfigVersion3UsesSpecDefaultsForExtraFields)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50998));
  rx.non_blocking(true);
  startSender(false, {rclcpp::Parameter("position_control.config_version", 3)});
  publishWorldModel(0ms);
  RobotCommands msg;
  msg.robot_commands = {command(1)};
  ASSERT_TRUE(send(msg).has_value());
  spinUntil([] { return false; }, 200ms);

  const auto d = receiveConfig(rx);
  ASSERT_EQ(d.size(), 40u);
  EXPECT_EQ(d[4], 3);
  // 追加項目の既定は specs の既定値
  EXPECT_FLOAT_EQ(floatAt(d, 28), 1.3f);
  EXPECT_FLOAT_EQ(floatAt(d, 32), 1.2f);
  EXPECT_FLOAT_EQ(floatAt(d, 36), 0.3f);
}

TEST_F(SenderCallbackTest, PositionControlConfigVersion3Has40BytesWithExtraFields)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50998));
  rx.non_blocking(true);
  startSender(
    false, {rclcpp::Parameter("position_control.config_version", 3),
            rclcpp::Parameter("position_control.lateral_acceleration", 2.5),
            rclcpp::Parameter("position_control.path_deceleration", 1.5),
            rclcpp::Parameter("position_control.lookahead_distance", 0.4)});
  publishWorldModel(0ms);
  RobotCommands msg;
  msg.robot_commands = {command(1)};
  ASSERT_TRUE(send(msg).has_value());
  spinUntil([] { return false; }, 200ms);

  const auto d = receiveConfig(rx);
  ASSERT_EQ(d.size(), 40u);
  EXPECT_EQ(d[4], 3);
  EXPECT_FLOAT_EQ(floatAt(d, 28), 2.5f);
  EXPECT_FLOAT_EQ(floatAt(d, 32), 1.5f);
  EXPECT_FLOAT_EQ(floatAt(d, 36), 0.4f);
  // deceleration（byte 12..15）は path_deceleration とは別の値のまま
  EXPECT_FLOAT_EQ(floatAt(d, 12), 3.0f);
}

TEST_F(SenderCallbackTest, PositionControlConfigVersion3RejectsOutOfRangeWithoutSending)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50998));
  rx.non_blocking(true);
  startSender(
    false, {rclcpp::Parameter("position_control.config_version", 3),
            rclcpp::Parameter("position_control.path_deceleration", 25.0)});
  std::vector<crane_msgs::msg::PositionControlConfig> recorded;
  auto config_sub = probe_->create_subscription<crane_msgs::msg::PositionControlConfig>(
    "/position_control_config", rclcpp::QoS(1).transient_local(),
    [&recorded](const crane_msgs::msg::PositionControlConfig & m) { recorded.push_back(m); });
  publishWorldModel(0ms);
  RobotCommands msg;
  msg.robot_commands = {command(1)};
  ASSERT_TRUE(send(msg).has_value());
  spinUntil([&] { return !recorded.empty(); });

  EXPECT_TRUE(receiveConfig(rx).empty());
  // 送らなくても、設定値と送れなかったことは bag に残る
  ASSERT_FALSE(recorded.empty());
  EXPECT_FALSE(recorded.back().sent);
  EXPECT_FLOAT_EQ(recorded.back().path_deceleration, 25.0f);
}

TEST_F(SenderCallbackTest, PositionControlConfigUnsupportedVersionIsNotSent)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50998));
  rx.non_blocking(true);
  startSender(false, {rclcpp::Parameter("position_control.config_version", 4)});
  publishWorldModel(0ms);
  RobotCommands msg;
  msg.robot_commands = {command(1)};
  ASSERT_TRUE(send(msg).has_value());
  spinUntil([] { return false; }, 200ms);

  EXPECT_TRUE(receiveConfig(rx).empty());
}

// ---- Atlas の PAD_POLAR 経路（手動操作の流用）----
namespace
{
using crane_msgs::msg::RobotFeedback;
using crane_msgs::msg::RobotFeedbackArray;
using crane_msgs::msg::RobotInfo;

// 届いている分のデータグラムをすべて読み、最後の 1 つを返す。無ければ空
std::vector<uint8_t> drainLast(boost::asio::ip::udp::socket & rx)
{
  std::vector<uint8_t> last;
  std::array<uint8_t, 1024> buf{};
  while (true) {
    boost::system::error_code ec;
    const auto n = rx.receive(boost::asio::buffer(buf), 0, ec);
    if (ec) break;
    last.assign(buf.begin(), buf.begin() + n);
  }
  return last;
}

// [CHECK_COUNTER][64B 本体] のデータグラムを本体として復号する
RobotCommandV2 decodeDatagram(const std::vector<uint8_t> & datagram)
{
  RobotCommandSerializedV2 serialized{};
  std::memcpy(serialized.data, datagram.data() + 1, sizeof(serialized.data));
  return RobotCommandSerializedV2_deserialize(&serialized);
}

int phaseOf(const RobotCommands & sent)
{
  for (const auto & f : sent.robot_commands.front().planning_factors) {
    if (f.name == "SenderPadPolarPhase") return std::stoi(f.value);
  }
  return -1;
}
}  // namespace

class PadPolarTest : public SenderCallbackTest
{
protected:
  // 機体 1 の帰還を流し、sender が受け取るまで少し待つ（指令の途絶判定 0.15 秒に収める）
  void publishFeedback(uint8_t machine_type, bool status_valid, uint8_t drive_state)
  {
    RobotFeedbackArray array;
    RobotFeedback fb;
    fb.robot_id = 1;
    fb.machine_type = machine_type;
    fb.drive_status_valid = status_valid;
    fb.drive_state = drive_state;
    array.feedback.push_back(fb);
    feedback_pub_->publish(array);
    spinUntil([] { return false; }, 40ms);
  }

  void startPadPolar(std::vector<rclcpp::Parameter> extra)
  {
    startSender(false, std::move(extra));
    feedback_pub_ = probe_->create_publisher<RobotFeedbackArray>("/robot_feedback", 10);
    spinUntil([this] { return feedback_pub_->get_subscription_count() > 0; });
    publishWorldModel(0ms);
  }

  static RobotCommand padPolarCommand()
  {
    auto cmd = command(1);
    cmd.polar_velocity_target_mode.emplace_back();
    cmd.polar_velocity_target_mode.front().target_velocity_r = 1.0f;
    cmd.polar_velocity_target_mode.front().target_velocity_theta = 0.5f;
    cmd.target_theta = 0.2f;
    cmd.current_pose.theta = 1.0;
    cmd.field_coordinate_theta_offset = THETA_OFFSET;
    cmd.omega_limit = 3.0f;
    cmd.kick_power = 0.5f;
    cmd.dribble_power = 1.0f;
    cmd.chip_enable = true;
    cmd.local_planner_config.final_planned_max_velocity.value = 2.0;
    return cmd;
  }

  rclcpp::Publisher<RobotFeedbackArray>::SharedPtr feedback_pub_;
};

TEST_F(PadPolarTest, IsDisabledByDefaultEvenForAtlasInReadyState)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  rx1.non_blocking(true);
  startPadPolar({});
  publishFeedback(RobotFeedback::MACHINE_TYPE_4WS, true, 1);

  RobotCommands msg;
  msg.robot_commands = {padPolarCommand()};
  const auto sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  EXPECT_EQ(0, phaseOf(*sent));
  spinUntil([] { return false; }, 100ms);
  const auto datagram = drainLast(rx1);
  ASSERT_EQ(65u, datagram.size());
  const auto wire = decodeDatagram(datagram);
  EXPECT_FALSE(wire.pad_polar);
  EXPECT_FLOAT_EQ(0.5f, wire.kick_power);  // 通常経路ではキックも従来どおり
}

TEST_F(PadPolarTest, NonAtlasMachineKeepsTheNormalPathEvenWhenEnabled)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  rx1.non_blocking(true);
  startPadPolar({rclcpp::Parameter("atlas_pad_polar.robot_ids", std::vector<int64_t>{1})});
  publishFeedback(RobotFeedback::MACHINE_TYPE_ORION, false, 0);

  RobotCommands msg;
  msg.robot_commands = {padPolarCommand()};
  const auto sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  EXPECT_EQ(0, phaseOf(*sent));
  spinUntil([] { return false; }, 100ms);
  const auto wire = decodeDatagram(drainLast(rx1));
  EXPECT_FALSE(wire.pad_polar);
}

TEST_F(PadPolarTest, PrepareThenEnableThenDriveInFieldFrame)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  boost::asio::ip::udp::socket rx_config(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50998));
  rx1.non_blocking(true);
  rx_config.non_blocking(true);
  startPadPolar({rclcpp::Parameter("atlas_pad_polar.robot_ids", std::vector<int64_t>{1})});

  const auto step = [&](uint8_t drive_state) {
    publishFeedback(RobotFeedback::MACHINE_TYPE_4WS, true, drive_state);
    (void)drainLast(rx1);
    RobotCommands msg;
    msg.robot_commands = {padPolarCommand()};
    const auto sent = send(msg);
    EXPECT_TRUE(sent.has_value());
    spinUntil([] { return false; }, 30ms);
    const auto datagram = drainLast(rx1);
    EXPECT_EQ(65u, datagram.size());
    return std::make_pair(sent.value_or(RobotCommands{}), decodeDatagram(datagram));
  };

  // 待機中: 停止付きの準備。キック・ドリブル・チップは 0 で、上限は受理範囲
  auto [sent0, wire0] = step(0);
  EXPECT_EQ(1, phaseOf(sent0));
  EXPECT_TRUE(wire0.pad_polar);
  EXPECT_TRUE(wire0.stop_emergency);
  EXPECT_EQ(FOUR_WHEEL_STEERING_TARGET_MODE, wire0.control_mode);  // 既定は Mode 5 A1
  EXPECT_FLOAT_EQ(0.0f, wire0.kick_power);
  EXPECT_FLOAT_EQ(0.0f, wire0.dribble_power);
  EXPECT_FALSE(wire0.enable_chip);
  EXPECT_FALSE(wire0.sequence_valid);
  EXPECT_FALSE(wire0.path_valid);

  // 準備完了: 非停止・速度 0（yaw0 = 1.0 を記録）
  auto [sent1, wire1] = step(1);
  EXPECT_EQ(2, phaseOf(sent1));
  EXPECT_TRUE(wire1.pad_polar);
  EXPECT_FALSE(wire1.stop_emergency);
  EXPECT_NEAR(0.0f, wire1.mode_args.polar_velocity.target_global_velocity_r, 0.01);

  // 操作中: 速度は上限内で、方向と方位はフィールド基準
  auto [sent2, wire2] = step(2);
  EXPECT_EQ(3, phaseOf(sent2));
  EXPECT_TRUE(wire2.pad_polar);
  EXPECT_TRUE(wire2.field_yaw);
  EXPECT_FALSE(wire2.stop_emergency);
  EXPECT_NEAR(1.0f, wire2.mode_args.polar_velocity.target_global_velocity_r, 0.01);
  EXPECT_NEAR(0.5f, wire2.mode_args.polar_velocity.target_global_velocity_theta, 0.01);
  EXPECT_NEAR(0.2f, wire2.target_global_theta, 0.01);
  EXPECT_NEAR(2.0f, wire2.linear_velocity_limit, 0.01);
  EXPECT_NEAR(3.0f, wire2.angular_velocity_limit, 0.01);
  EXPECT_GE(wire2.acceleration_limit, 0.1f);
  EXPECT_FLOAT_EQ(0.0f, wire2.kick_power);
  EXPECT_FLOAT_EQ(0.0f, wire2.dribble_power);
  EXPECT_FALSE(wire2.enable_chip);
  // スキルの指令は残り（キックしたい意図を bag で見られる）、抑止した値も記録される
  const auto & kept = sent2.robot_commands.front();
  EXPECT_FLOAT_EQ(0.5f, kept.kick_power);
  EXPECT_TRUE(kept.chip_enable);
  const auto suppressed = std::find_if(
    kept.planning_factors.begin(), kept.planning_factors.end(),
    [](const auto & f) { return f.name == "SenderAtlasKickSuppressed"; });
  ASSERT_NE(kept.planning_factors.end(), suppressed);
  EXPECT_EQ("kick=0.50 chip=1 dribble=1.00", suppressed->value);

  // 停止要求が来たら、停止付きの準備へ戻る
  publishFeedback(RobotFeedback::MACHINE_TYPE_4WS, true, 2);
  (void)drainLast(rx1);
  auto stop_cmd = padPolarCommand();
  stop_cmd.stop_flag = true;
  RobotCommands stop_msg;
  stop_msg.robot_commands = {stop_cmd};
  const auto stop_sent = send(stop_msg);
  ASSERT_TRUE(stop_sent.has_value());
  spinUntil([] { return false; }, 30ms);
  const auto stop_wire = decodeDatagram(drainLast(rx1));
  EXPECT_EQ(1, phaseOf(*stop_sent));
  EXPECT_TRUE(stop_wire.stop_emergency);
  EXPECT_NEAR(0.0f, stop_wire.mode_args.polar_velocity.target_global_velocity_r, 0.01);

  // PAD_POLAR 経路の機体へは、CM4 の位置制御設定パケットを送らない
  spinUntil([] { return false; }, 200ms);
  EXPECT_TRUE(receiveConfig(rx_config).empty());
}

TEST_F(PadPolarTest, PositionCommandIsNeverSentAsPositionModeToAtlas)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  rx1.non_blocking(true);
  startPadPolar({rclcpp::Parameter("atlas_pad_polar.robot_ids", std::vector<int64_t>{1})});
  publishFeedback(RobotFeedback::MACHINE_TYPE_4WS, true, 2);

  auto cmd = padPolarCommand();
  cmd.control_mode = RobotCommand::POSITION_TARGET_MODE;
  cmd.position_target_mode.emplace_back();
  RobotCommands msg;
  msg.robot_commands = {cmd};
  const auto sent = send(msg);
  ASSERT_TRUE(sent.has_value());
  spinUntil([] { return false; }, 100ms);
  const auto wire = decodeDatagram(drainLast(rx1));
  // 初回は準備（停止付き）から始まる。位置指令でも mode 4 は送らず、極座標（mode 5 A1）にする
  EXPECT_EQ(FOUR_WHEEL_STEERING_TARGET_MODE, wire.control_mode);
  EXPECT_TRUE(wire.pad_polar);
  EXPECT_TRUE(wire.stop_emergency);
}

TEST_F(PadPolarTest, PositionCommandIsConvertedToVelocityOnceActive)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  rx1.non_blocking(true);
  startPadPolar({rclcpp::Parameter("atlas_pad_polar.robot_ids", std::vector<int64_t>{1})});

  const auto step = [&](uint8_t drive_state) {
    publishFeedback(RobotFeedback::MACHINE_TYPE_4WS, true, drive_state);
    (void)drainLast(rx1);
    auto cmd = padPolarCommand();
    cmd.control_mode = RobotCommand::POSITION_TARGET_MODE;
    cmd.position_target_mode.emplace_back();
    cmd.position_target_mode.front().target_x = 0.2f;  // 現在位置 (0,0) から +x に 0.2 m
    cmd.position_target_mode.front().target_y = 0.0f;
    cmd.position_target_mode.front().path_valid = true;  // PAD_POLAR では経路ビットを立てない
    // 経路は +y 向き。基本指令のサブゴール（+x）と向きが違うので、経路追従が効いているか区別できる
    cmd.position_target_mode.front().path_vertex_x = {0.0f, 0.0f};
    cmd.position_target_mode.front().path_vertex_y = {0.0f, 0.2f};
    cmd.position_target_mode.front().path_vertex_tolerance = {0.0f, 0.0f};
    RobotCommands msg;
    msg.robot_commands = {cmd};
    const auto sent = send(msg);
    EXPECT_TRUE(sent.has_value());
    spinUntil([] { return false; }, 30ms);
    return std::make_pair(sent.value_or(RobotCommands{}), decodeDatagram(drainLast(rx1)));
  };
  (void)step(0);
  (void)step(1);
  auto [sent, wire] = step(2);
  EXPECT_EQ(3, phaseOf(sent));
  EXPECT_TRUE(wire.pad_polar);
  EXPECT_FALSE(wire.stop_emergency);
  EXPECT_FALSE(wire.path_valid);
  EXPECT_EQ(FOUR_WHEEL_STEERING_TARGET_MODE, wire.control_mode);
  // 経路追従が有効なので +y（π/2）へ向かう。基本指令なら +x（0）になる。フィールド座標のまま送る。
  // 速度は kp(2.0)·0.2 = 0.4 m/s
  EXPECT_NEAR(0.4f, wire.mode_args.four_wheel_steering_a1.polar.target_global_velocity_r, 0.02);
  EXPECT_NEAR(
    static_cast<float>(M_PI / 2.0),
    wire.mode_args.four_wheel_steering_a1.polar.target_global_velocity_theta, 0.02);
}

// トラッカーのパケットが途絶えると available_vision は立ったまま検出時刻だけが古くなる
TEST_F(PadPolarTest, StopsWhenVisionIsStaleUnlessOdomSubstitutes)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  rx1.non_blocking(true);
  startPadPolar({rclcpp::Parameter("atlas_pad_polar.robot_ids", std::vector<int64_t>{1})});
  const auto step = [&](uint8_t drive_state) {
    publishFeedback(RobotFeedback::MACHINE_TYPE_4WS, true, drive_state);
    (void)drainLast(rx1);
    RobotCommands msg;
    msg.robot_commands = {padPolarCommand()};
    EXPECT_TRUE(send(msg).has_value());
    spinUntil([] { return false; }, 30ms);
    return decodeDatagram(drainLast(rx1));
  };
  const auto activate = [&] {
    (void)step(0);
    (void)step(1);
    return step(2);
  };
  ASSERT_FALSE(activate().stop_emergency);

  publishWorldModel(600ms);
  EXPECT_TRUE(activate().stop_emergency);

  // pose が観測と違うだけでは代用とみなさない（据え置き・予測では止まる）
  publishWorldModel(600ms, 0.1);
  EXPECT_TRUE(activate().stop_emergency);
  publishWorldModel(600ms, 0.1, RobotInfo::POSE_SOURCE_HELD);
  EXPECT_TRUE(activate().stop_emergency);

  // odom で代用中は、world model の期限に任せる。機体へ送る観測は最後の Vision のまま
  publishWorldModel(600ms, 0.1, RobotInfo::POSE_SOURCE_ODOM_FALLBACK);
  const auto substituted = activate();
  EXPECT_FALSE(substituted.stop_emergency);
  EXPECT_NEAR(0.0f, substituted.vision_global_pos[0], 0.002);
  EXPECT_NEAR(VISION_THETA + THETA_OFFSET, substituted.vision_global_theta, 0.001);

  spinUntil([] { return false; }, 600ms);  // world model の配信ごと止まったら、代用中でも止める
  EXPECT_TRUE(activate().stop_emergency);
}

// CM4 の遅延補償と組み合わせて決めたゲインが、補償のない Atlas の位置制御に入らない
TEST_F(PadPolarTest, PositionControlGainsAreSeparateFromCm4)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  rx1.non_blocking(true);
  startPadPolar(
    {rclcpp::Parameter("atlas_pad_polar.robot_ids", std::vector<int64_t>{1}),
     rclcpp::Parameter("position_control.kp", 12.0),
     rclcpp::Parameter("position_control.deceleration", 6.5)});
  RobotCommandV2 wire{};
  for (const uint8_t drive_state : {0, 1, 2}) {
    publishFeedback(RobotFeedback::MACHINE_TYPE_4WS, true, drive_state);
    (void)drainLast(rx1);
    auto cmd = padPolarCommand();
    cmd.control_mode = RobotCommand::POSITION_TARGET_MODE;
    cmd.position_target_mode.emplace_back();
    cmd.position_target_mode.front().target_x = 0.2f;
    RobotCommands msg;
    msg.robot_commands = {cmd};
    ASSERT_TRUE(send(msg).has_value());
    spinUntil([] { return false; }, 30ms);
    wire = decodeDatagram(drainLast(rx1));
  }
  // kp 2.0 × 0.2 m = 0.4 m/s
  EXPECT_NEAR(0.4f, wire.mode_args.four_wheel_steering_a1.polar.target_global_velocity_r, 0.02);
}

TEST_F(PadPolarTest, Mode5A1CarriesSpecFieldsWithGuiDefaults)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  rx1.non_blocking(true);
  startPadPolar({rclcpp::Parameter("atlas_pad_polar.robot_ids", std::vector<int64_t>{1})});
  publishFeedback(RobotFeedback::MACHINE_TYPE_4WS, true, 0);

  RobotCommands msg;
  msg.robot_commands = {padPolarCommand()};
  ASSERT_TRUE(send(msg).has_value());
  spinUntil([] { return false; }, 100ms);
  const auto datagram = drainLast(rx1);
  ASSERT_EQ(65u, datagram.size());
  const uint8_t * body = datagram.data() + 1;
  EXPECT_EQ(5, body[CONTROL_MODE]);
  EXPECT_EQ('A', body[28]);
  EXPECT_EQ('1', body[29]);
  EXPECT_EQ(255, body[30]);         // 機動性 1.0
  EXPECT_EQ(153, body[31]);         // 方位優先度 0.6 = 153/255
  for (size_t i = 0; i < 4; ++i) {  // 基準角 0 rad
    EXPECT_EQ(0x7F, body[32 + 2 * i]);
    EXPECT_EQ(0xFF, body[33 + 2 * i]);
  }
  EXPECT_EQ(1, body[40]);  // 方式 1: SBC が基準角を計算
  EXPECT_EQ(0, body[41]);
  EXPECT_EQ(150, body[42]);  // 反転許可速度 150 mm/s
  EXPECT_EQ(20, body[43]);   // 先読み 20 ms
  for (size_t i = 44; i <= 63; ++i) {
    EXPECT_EQ(0, body[i]) << "byte " << i;  // 予約・連番領域は 0
  }
  EXPECT_NE(0, body[FLAGS] & (1 << PAD_POLAR));  // PAD_POLAR は 1
  EXPECT_EQ(0, body[FLAGS] & 0xC0);              // bit 6・7（経路・連番）は 0
}

TEST_F(PadPolarTest, Mode3CanBeSelectedAndA1ValuesAreConfigurable)
{
  boost::asio::io_service io;
  boost::asio::ip::udp::socket rx1(
    io, boost::asio::ip::udp::endpoint(boost::asio::ip::address_v4::loopback(), 50991));
  rx1.non_blocking(true);
  startPadPolar(
    {rclcpp::Parameter("atlas_pad_polar.robot_ids", std::vector<int64_t>{1}),
     rclcpp::Parameter("atlas_pad_polar.mode", 3)});
  publishFeedback(RobotFeedback::MACHINE_TYPE_4WS, true, 0);

  RobotCommands msg;
  msg.robot_commands = {padPolarCommand()};
  ASSERT_TRUE(send(msg).has_value());
  spinUntil([] { return false; }, 100ms);
  auto wire = decodeDatagram(drainLast(rx1));
  EXPECT_EQ(POLAR_VELOCITY_TARGET_MODE, wire.control_mode);
  EXPECT_TRUE(wire.pad_polar);
  EXPECT_TRUE(wire.stop_emergency);
}
