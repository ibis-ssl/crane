// Copyright (c) 2022 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_PLAY_SWITCHER__PLAY_SWITCHER_HPP_
#define CRANE_PLAY_SWITCHER__PLAY_SWITCHER_HPP_

#include <crane_msg_wrappers/play_situation_wrapper.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_msgs/msg/play_situation.hpp>
#include <crane_msgs/msg/world_model.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <robocup_ssl_msgs/msg/referee.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>

#include "visibility_control.h"

namespace crane
{
class PlaySwitcher : public rclcpp::Node
{
public:
  COMPOSITION_PUBLIC
  explicit PlaySwitcher(const rclcpp::NodeOptions & options);

private:
  rclcpp::Publisher<crane_msgs::msg::PlaySituation>::SharedPtr play_situation_pub;

  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr process_time_pub;

  rclcpp::Subscription<robocup_ssl_msgs::msg::Referee>::SharedPtr decoded_referee_sub;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr session_injection_sub;

  auto referee_callback(const robocup_ssl_msgs::msg::Referee & msg) -> void;

  void check_referee_timeout();

  WorldModelWrapper::SharedPtr world_model;

  crane_msgs::msg::PlaySituation play_situation_msg;

  std::string team_name = "ibis";

  bool is_test_mode_injected_ = false;

  // 起動パラメータで ROBOT_TEST に入り、まだ解除されていない
  bool is_startup_test_mode_ = false;

  bool has_received_referee_ = false;

  struct LastCommandChangedState
  {
    rclcpp::Time stamp;

    Point ball_position;
  } last_command_changed_state;

  struct InplayCommandInfo
  {
    std::string reason;
  } inplay_command_info;

  robocup_ssl_msgs::msg::Referee latest_raw_referee;

  rclcpp::TimerBase::SharedPtr referee_watchdog_timer_;
  rclcpp::Time last_referee_recv_time_;
  // タイムアウトで STOP に強制遷移している間だけ、遷移前の状態を持つ
  std::optional<int> play_situation_before_timeout_;
};
}  // namespace crane

#endif  // CRANE_PLAY_SWITCHER__PLAY_SWITCHER_HPP_
