// Copyright (c) 2022 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <cmath>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_physics/ball_physics_model.hpp>
#include <crane_physics/slack_time_config.hpp>
#include <crane_utils/package.hpp>
#include <crane_utils/parameter.hpp>
#include <crane_visualization_interfaces/crane_visualizer_wrapper.hpp>
#include <crane_world_model_publisher/visualization_manager.hpp>
#include <crane_world_model_publisher/world_model_data_provider.hpp>
#include <crane_world_model_publisher/world_model_publisher.hpp>
#include <limits>
#include <sstream>

namespace crane
{
// ball_physics_config_path が空なら BallPhysicsModel の既定値を使う。
// 読めないファイルを指定した場合も既定値で続けるが、設定の誤りなのでエラーとして記録する。
static auto loadBallPhysicsConfig(rclcpp::Node & node) -> BallPhysicsModel::Config
{
  const std::string path = crane::get_or_declare_parameter(node, "ball_physics_config_path", "");
  if (path.empty()) {
    return BallPhysicsModel::Config{};
  }
  const auto full_path =
    crane::resolve_package_path(node.get_logger(), "crane_world_model_publisher", path);
  try {
    auto config = BallPhysicsModel::loadConfigFromYAML(full_path.string());
    RCLCPP_INFO(node.get_logger(), "ボール物理設定を読み込みました: %s", full_path.c_str());
    return config;
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      node.get_logger(), "ボール物理設定を読めません (%s): %s。既定値を使います", full_path.c_str(),
      ex.what());
    return BallPhysicsModel::Config{};
  }
}

static auto toMsg(const BallPhysicsModel::Config & config) -> crane_msgs::msg::BallPhysicsConfig
{
  crane_msgs::msg::BallPhysicsConfig msg;
  msg.deceleration = config.deceleration;
  msg.gravity = config.gravity;
  msg.air_resistance = config.air_resistance;
  msg.height_threshold = config.height_threshold;
  msg.speed_threshold = config.speed_threshold;
  msg.stop_threshold = config.stop_threshold;
  return msg;
}

static auto parseStringToIntArray(const std::string & str) -> std::vector<uint8_t>
{
  std::vector<uint8_t> result;
  std::stringstream ss(str);
  int value;
  char comma;
  while (ss >> value) {
    result.push_back(static_cast<uint8_t>(value));
    ss >> comma;
  }
  return result;
}

WorldModelPublisherComponent::WorldModelPublisherComponent(const rclcpp::NodeOptions & options)
: rclcpp::Node("world_model_publisher", options),
  data_provider_(std::make_unique<WorldModelDataProvider>(*this)),
  diagnostic_helper_(
    this, "world_model_publisher", "vision/processing", this,
    &WorldModelPublisherComponent::updateDiagnostics),
  pub_world_model(this, "/world_model", 1, 50., 70.)
{
  visualization_manager_ = std::make_unique<VisualizationManager>(*this);

  data_provider_->setVisualizationCallbacks(
    [this](const robocup_ssl::SSL_GeometryData & geometry_data, bool half_court_mode) {
      visualization_manager_->drawFieldGeometry(geometry_data, half_court_mode);
    },
    [this](const robocup_ssl_msgs::msg::Referee & msg, double field_w, double field_h) {
      visualization_manager_->drawRefereeInfo(
        msg, field_w, field_h, data_provider_->getLatestPlaySituation().command.name);
    });

  pub_tracker_sources_ =
    create_publisher<crane_msgs::msg::TrackerSourceStatusArray>("/tracker_sources", 10);

  auto robot_id_mask_str = crane::get_or_declare_parameter(this, "robot_id_mask", "1, 2, 3");
  data_provider_->setRobotIDsMask(parseStringToIntArray(robot_id_mask_str));

  latest_game_analysis_msg_.recommended_attacker_id = -1;
  sub_game_analysis_ = create_subscription<crane_msgs::msg::GameAnalysis>(
    "/game_analysis", 10, [this](const crane_msgs::msg::GameAnalysis::SharedPtr msg) {
      std::scoped_lock lock(latest_game_analysis_msg_mutex_);
      latest_game_analysis_msg_ = *msg;
    });

  // 自動/world_modelサブスクライブはOFF
  wrapper_ = std::make_shared<WorldModelWrapper>(*this, false);

  auto slack_config = SlackTimeConfig::fromNode(*this);
  wrapper_->setSlackConfig(slack_config);
  slack_config_msg_ = slack_config.toMsg();

  RCLCPP_INFO(get_logger(), "SlackTimeConfig loaded:");
  RCLCPP_INFO(
    get_logger(), "  robot_max_acceleration: %.2f m/s^2", slack_config.robot_max_acceleration);
  RCLCPP_INFO(get_logger(), "  robot_max_velocity: %.2f m/s", slack_config.robot_max_velocity);
  RCLCPP_INFO(get_logger(), "  time_horizon: %.2f s", slack_config.time_horizon);
  RCLCPP_INFO(get_logger(), "  time_step: %.2f s", slack_config.time_step);
  RCLCPP_INFO(get_logger(), "  slack_time_offset: %.2f s", slack_config.slack_time_offset);

  // 既定値を持たない。設定し忘れたときに、遅れ 0 として機体へ送らないため
  constexpr double UNSET = std::numeric_limits<double>::quiet_NaN();
  latency_config_msg_.observation_sec =
    crane::get_or_declare_parameter(this, "latency.observation_sec", UNSET);
  latency_config_msg_.actuation_sec =
    crane::get_or_declare_parameter(this, "latency.actuation_sec", UNSET);
  const auto is_valid_latency = [](double sec) { return std::isfinite(sec) && sec >= 0.0; };
  latency_config_msg_.valid = is_valid_latency(latency_config_msg_.observation_sec) &&
                              is_valid_latency(latency_config_msg_.actuation_sec);
  if (latency_config_msg_.valid) {
    RCLCPP_INFO(
      get_logger(), "遅れの設定: 観測 %.3f s、作動 %.3f s", latency_config_msg_.observation_sec,
      latency_config_msg_.actuation_sec);
  } else {
    RCLCPP_ERROR(
      get_logger(),
      "latency.observation_sec / latency.actuation_sec が未設定か不正です。sender "
      "は指令を送りません");
  }

  ball_physics_config_msg_ = toMsg(loadBallPhysicsConfig(*this));
  RCLCPP_INFO(
    get_logger(), "ボールの転がり減速度: %.3f m/s^2", ball_physics_config_msg_.deceleration);

  using std::chrono::operator""ms;
  timer = rclcpp::create_timer(this, get_clock(), 16ms, [this]() {
    publishTrackerSources();
    bool available = data_provider_->available();
    RCLCPP_DEBUG_THROTTLE(
      get_logger(), *get_clock(), 1000, "data_provider.available() = %s",
      available ? "true" : "false");

    if (available) {
      publishWorldModel();
      publishVisualization();
    } else {
      bool has_vision = data_provider_->hasVisionUpdated();
      bool has_tracker = data_provider_->hasTrackedFrameUpdated();
      bool has_geometry = data_provider_->isGeometryInitialized();

      if (!has_vision && !has_tracker) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 10000, "Vision/Trackerデータを待機中 - world_modelは未発行");
      } else if (!has_geometry) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 10000,
          "フィールド情報を待機中 - world_modelは未発行 (Vision/Trackerデータは受信済み)");
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 10000, "データ準備中 - world_modelは未発行");
      }
    }

    diagnostic_helper_.forceUpdate();
  });
}

WorldModelPublisherComponent::~WorldModelPublisherComponent()
{
  if (timer) {
    timer->cancel();
  }
  data_provider_.reset();
}

auto WorldModelPublisherComponent::publishWorldModel() -> void
{
  auto msg = data_provider_->getMsg();
  msg.ball_info.physics_config = ball_physics_config_msg_;
  msg.slack_config = slack_config_msg_;
  msg.latency_config = latency_config_msg_;

  // wrapper_->update(msg)はlatest_msg = world_modelという丸ごと代入のため、
  // update()より後にwrapper_へ追加したチェックポイントしか生き残らない。
  // そのため、update()より前に打刻したいチェックポイントはmsg.delay_checkpoints側に
  // 直接積んでおく（update()の代入でそのままwrapper_に引き継がれる）。
  DelayMonitorWrapper::addDelayCheckpoint(
    msg.delay_checkpoints, "vision_packet_received", "ros2_received");
  DelayMonitorWrapper::addDelayCheckpoint(
    msg.delay_checkpoints, "data_provider_getMsg", "vision_processed");

  wrapper_->update(msg);
  wrapper_->addDelayCheckpoint("wrapper_updated", "");

  updateBallContact();
  wrapper_->addDelayCheckpoint("ball_contact_updated", "");

  postProcessWorldModel();
  wrapper_->addDelayCheckpoint("post_processed", "");

  // publish()より後に打刻すると、そのタイムスタンプは配信されるメッセージには
  // 物理的に反映できない（getMsg()のコピーは既にpublish済み）ため、publish直前に打刻する。
  wrapper_->addDelayCheckpoint("world_model_published", "");
  pub_world_model.publish(wrapper_->getMsg());
}

auto WorldModelPublisherComponent::publishTrackerSources() -> void
{
  crane_msgs::msg::TrackerSourceStatusArray msg;
  msg.sources = data_provider_->takeTrackerSources();
  if (msg.sources.empty()) return;
  msg.header.stamp = now();
  pub_tracker_sources_->publish(msg);
}

auto WorldModelPublisherComponent::publishVisualization() -> void
{
  visualization_manager_->updateTeamInfo(wrapper_->isYellow(), wrapper_->onPositiveHalf());

  visualization_manager_->drawTrackedObjects(wrapper_);

  visualization_manager_->drawBallPlacement(wrapper_);

  crane::CraneVisualizerBuffer::publish();
}

auto WorldModelPublisherComponent::postProcessWorldModel() -> void
{
  crane_msgs::msg::GameAnalysis game_analysis_msg;
  {
    std::scoped_lock lock(latest_game_analysis_msg_mutex_);
    game_analysis_msg = latest_game_analysis_msg_;
  }
  wrapper_->update(game_analysis_msg);
}

auto WorldModelPublisherComponent::updateBallContact() -> void
{
  auto now = this->now();
  auto friend_robots = wrapper_->ours().robotsWhere().available().get();
  for (std::size_t i = 0; i < friend_robots.size(); i++) {
    auto robot = friend_robots[i];
    if (robot->getBallSensorAvailable(now) && not wrapper_->ball().detected) {
      const auto kicker_pos = robot->kicker_center();
      data_provider_->setBallSensorHint(
        static_cast<uint32_t>(robot->id), Eigen::Vector2d(kicker_pos.x(), kicker_pos.y()), now);
    }
  }
}

auto WorldModelPublisherComponent::updateDiagnostics(
  diagnostic_updater::DiagnosticStatusWrapper & stat) -> void
{
  bool available = data_provider_->available();

  if (available) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Vision processing is running");

    if (wrapper_->ball().detected) {
      stat.add("ball_detected", "true");
    } else {
      stat.add("ball_detected", "false");
    }

    auto our_robots = wrapper_->ours().robotsWhere().available().get();
    auto their_robots = wrapper_->theirs().robotsWhere().available().get();
    stat.add("our_robots_count", static_cast<int>(our_robots.size()));
    stat.add("their_robots_count", static_cast<int>(their_robots.size()));
  } else {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR, "No vision or tracker data available");
  }
}
}  // namespace crane

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(crane::WorldModelPublisherComponent)
