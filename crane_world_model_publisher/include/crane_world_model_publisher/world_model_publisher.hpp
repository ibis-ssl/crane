// Copyright (c) 2022 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_WORLD_MODEL_PUBLISHER__WORLD_MODEL_PUBLISHER_HPP_
#define CRANE_WORLD_MODEL_PUBLISHER__WORLD_MODEL_PUBLISHER_HPP_

#ifdef __cplusplus
extern "C" {
#endif

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
#ifdef __GNUC__
#define CRANE_EXPORT __attribute__((dllexport))
#define CRANE_IMPORT __attribute__((dllimport))
#else
#define CRANE_EXPORT __declspec(dllexport)
#define CRANE_IMPORT __declspec(dllimport)
#endif
#ifdef CRANE_BUILDING_DLL
#define CRANE_PUBLIC CRANE_EXPORT
#else
#define CRANE_PUBLIC CRANE_IMPORT
#endif
#define CRANE_PUBLIC_TYPE CRANE_PUBLIC
#define CRANE_LOCAL
#else
#define CRANE_EXPORT __attribute__((visibility("default")))
#define CRANE_IMPORT
#if __GNUC__ >= 4
#define CRANE_PUBLIC __attribute__((visibility("default")))
#define CRANE_LOCAL __attribute__((visibility("hidden")))
#else
#define CRANE_PUBLIC
#define CRANE_LOCAL
#endif
#define CRANE_PUBLIC_TYPE
#endif

#ifdef __cplusplus
}
#endif

#include <crane_comm/diagnosed_publisher.hpp>
#include <crane_comm/diagnostic_helper.hpp>
#include <crane_msgs/msg/ball_physics_config.hpp>
#include <crane_msgs/msg/game_analysis.hpp>
#include <crane_msgs/msg/slack_time_config.hpp>
#include <crane_msgs/msg/tracker_source_status_array.hpp>
#include <crane_msgs/msg/world_model.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
class WorldModelDataProvider;
class VisualizationManager;
class WorldModelWrapper;

class WorldModelPublisherComponent : public rclcpp::Node
{
public:
  CRANE_PUBLIC
  explicit WorldModelPublisherComponent(const rclcpp::NodeOptions &);
  CRANE_PUBLIC
  ~WorldModelPublisherComponent() override;

private:
  using WorldModelWrapperPtr = std::shared_ptr<WorldModelWrapper>;

  auto publishWorldModel() -> void;

  auto publishTrackerSources() -> void;

  auto publishVisualization() -> void;

  auto postProcessWorldModel() -> void;

  auto updateBallContact() -> void;

  auto updateDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat) -> void;

  std::unique_ptr<WorldModelDataProvider> data_provider_;

  DiagnosticHelper diagnostic_helper_;

  DiagnosedPublisher<crane_msgs::msg::WorldModel> pub_world_model;
  rclcpp::Publisher<crane_msgs::msg::TrackerSourceStatusArray>::SharedPtr pub_tracker_sources_;

  rclcpp::TimerBase::SharedPtr timer;

  std::unique_ptr<VisualizationManager> visualization_manager_;

  WorldModelWrapperPtr wrapper_;

  // 物理設定はこのノードだけがパラメータとファイルから読み、/world_model で配る。
  crane_msgs::msg::BallPhysicsConfig ball_physics_config_msg_;
  crane_msgs::msg::SlackTimeConfig slack_config_msg_;
  crane_msgs::msg::LatencyConfig latency_config_msg_;
  rclcpp::Subscription<crane_msgs::msg::GameAnalysis>::SharedPtr sub_game_analysis_;
  crane_msgs::msg::GameAnalysis latest_game_analysis_msg_;
  std::mutex latest_game_analysis_msg_mutex_;
};
}  // namespace crane
#endif  // CRANE_WORLD_MODEL_PUBLISHER__WORLD_MODEL_PUBLISHER_HPP_
