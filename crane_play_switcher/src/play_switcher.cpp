// Copyright (c) 2022 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "crane_play_switcher/play_switcher.hpp"

#include <algorithm>
#include <cmath>
#include <crane_msg_wrappers/play_situation_wrapper.hpp>
#include <crane_utils/parameter.hpp>
#include <crane_utils/time.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <utility>
#include <vector>

#include "crane_play_switcher/referee_command_transition.hpp"

namespace crane
{
PlaySwitcher::PlaySwitcher(const rclcpp::NodeOptions & options)
: Node("crane_play_switcher", options),
  // 試合状況は変わったときにしか配信しない。後から起動したノードにも、今の状況を届ける
  play_situation_pub(
    create_publisher<crane_msgs::msg::PlaySituation>(
      "/play_situation", rclcpp::QoS(1).transient_local()))
{
  world_model = std::make_shared<WorldModelWrapper>(*this);

  RCLCPP_INFO(get_logger(), "PlaySwitcher is constructed.");

  process_time_pub = create_publisher<std_msgs::msg::Float32>("~/process_time", 10);

  team_name = crane::get_or_declare_parameter(this, "team_name", "ibis");

  decoded_referee_sub = create_subscription<robocup_ssl_msgs::msg::Referee>(
    "/referee", 10, [this](const robocup_ssl_msgs::msg::Referee & msg) { referee_callback(msg); });

  last_command_changed_state.stamp = now();
  last_referee_recv_time_ = now();

  constexpr double REFEREE_WATCHDOG_PERIOD_SEC = 0.5;
  referee_watchdog_timer_ = create_wall_timer(
    std::chrono::duration<double>(REFEREE_WATCHDOG_PERIOD_SEC),
    [this]() { check_referee_timeout(); });

  // 実機の単体試験向け。起動直後から ROBOT_TEST を注入した状態にする
  if (crane::get_or_declare_parameter(this, "initial_session", "HALT") == "ROBOT_TEST") {
    is_test_mode_injected_ = true;
    is_startup_test_mode_ = true;
    play_situation_msg.command =
      getSituationCommandNamedInt(crane_msgs::msg::PlaySituation::INJECTION);
  }

  session_injection_sub = create_subscription<std_msgs::msg::String>(
    "/session_injection", 1, [&](const std_msgs::msg::String & msg) {
      // イベント注入（次のレフェリーイベント発生まで有効。
      // 1 台だけを動かす ROBOT_TEST と TEST は、ほかの注入か新しい HALT まで保持）
      RCLCPP_INFO_STREAM(this->get_logger(), "[SESSION_INJECTION] " << msg.data);
      is_test_mode_injected_ = (msg.data == "ROBOT_TEST" || msg.data == "TEST");
      // TEST は機体が走り続けるので、レフェリーが途絶えたら止める安全策を外さない
      is_startup_test_mode_ = is_startup_test_mode_ && msg.data == "ROBOT_TEST";
      play_situation_msg.command =
        getSituationCommandNamedInt(crane_msgs::msg::PlaySituation::INJECTION);
      play_situation_msg.header.stamp = now();
      play_situation_pub->publish(play_situation_msg);
    });
}

auto PlaySwitcher::referee_callback(const robocup_ssl_msgs::msg::Referee & msg) -> void
{
  ScopedTimer process_timer(process_time_pub);
  last_referee_recv_time_ = now();
  // タイムアウト中は STOP に強制遷移しているので、復帰時はタイムアウト前の状態を起点に判定し直す
  const std::optional<int> play_situation_before_timeout =
    std::exchange(play_situation_before_timeout_, std::nullopt);
  if (play_situation_before_timeout) {
    RCLCPP_WARN(get_logger(), "レフェリーメッセージの受信が復帰しました");
  }

  // ROBOT_TEST・TEST 注入中は、新しく出された緊急停止（HALT）以外の外部レフェリーコマンドによる
  // 自動上書きを抑制する。出続けているだけの HALT では解除しない（解除すると、HALT の次の
  // コマンドで勝手に試合状況へ移る）。定期再送は command_counter が変わらない。
  // 初めて受信した HALT は、出続けているものか分からないので、起動時指定の ROBOT_TEST 以外は止める
  const bool is_new_halt =
    msg.command.value == robocup_ssl_msgs::msg::RefereeCommand::HALT &&
    (has_received_referee_ ? latest_raw_referee.command.value != msg.command.value ||
                               latest_raw_referee.command_counter != msg.command_counter
                           : !is_startup_test_mode_);
  has_received_referee_ = true;
  bool releases_test_mode = false;
  if (is_test_mode_injected_) {
    if (is_new_halt) {
      is_test_mode_injected_ = false;
      is_startup_test_mode_ = false;
      releases_test_mode = true;
    } else {
      latest_raw_referee = msg;
      return;
    }
  }
  using crane_msgs::msg::PlaySituation;
  using robocup_ssl_msgs::msg::Referee;

  constexpr double BALL_MOVE_THRESHOLD = 0.05;
  constexpr double KICKOFF_TIMEOUT_SEC = 10.0;
  constexpr double FREE_KICK_TIMEOUT_SEC = 12.0;

  const bool is_yellow = msg.yellow.name == team_name;

  std::optional<int> next_play_situation = std::nullopt;
  bool keeps_command_changed_state = false;

  // TODO(HansRobo): robocup_ssl_msgs/msg/Refereeをもう少しわかりやすい形式にする必要あり
  play_situation_msg.stage = getStageNamedInt(msg.stage.value);
  play_situation_msg.command_raw = getRefereeCommandNamedInt(msg.command.value);
  play_situation_msg.next_command_raw.clear();
  if (msg.has_field & msg.NEXT_COMMAND_FIELD_SET) {
    play_situation_msg.next_command_raw.push_back(
      getRefereeCommandNamedInt(msg.next_command.value));
  }
  if (is_yellow) {
    play_situation_msg.our_team_info = msg.yellow;
    play_situation_msg.their_team_info = msg.blue;
  } else {
    play_situation_msg.our_team_info = msg.blue;
    play_situation_msg.their_team_info = msg.yellow;
  }
  play_situation_msg.referee_raw = msg;

  if (
    msg.stage.value == robocup_ssl_msgs::msg::RefereeStage::NORMAL_HALF_TIME or
    msg.stage.value == robocup_ssl_msgs::msg::RefereeStage::EXTRA_HALF_TIME) {
    next_play_situation = PlaySituation::HALF_TIME;
  } else if (msg.stage.value == robocup_ssl_msgs::msg::RefereeStage::POST_GAME) {
    next_play_situation = PlaySituation::POST_GAME;
  } else {
    const auto transition = decideCommandTransition(
      play_situation_msg.command.value, latest_raw_referee, msg, is_yellow,
      play_situation_before_timeout);
    if (transition) {
      next_play_situation = transition->next_play_situation;
      inplay_command_info.reason = transition->reason;
      keeps_command_changed_state = transition->restored_before_timeout;
    } else {
      if (play_situation_msg.command.value != PlaySituation::INPLAY) {
        // INPLAY突入判定(ルール5.4)

        // キックオフ・フリーキック・ペナルティーキック開始後，ボールが少なくとも0.05m動いた
        if (
          play_situation_msg.command.value == PlaySituation::THEIR_KICKOFF_START or
          play_situation_msg.command.value == PlaySituation::THEIR_DIRECT_FREE or
          // 敵PKのINPLAYはOUR_PENALTY_STARTとして実装しているのでINPLAY遷移はしない
          play_situation_msg.command.value == PlaySituation::OUR_KICKOFF_START or
          play_situation_msg.command.value == PlaySituation::OUR_DIRECT_FREE
          // 味方PKのINPLAYはOUR_PENALTY_STARTとして実装しているのでINPLAY遷移はしない
        ) {
          const double ball_movement =
            (last_command_changed_state.ball_position - world_model->ball().pos).norm();
          if (BALL_MOVE_THRESHOLD <= ball_movement) {
            next_play_situation = PlaySituation::INPLAY;
            inplay_command_info.reason = "INPLAY判定：敵ボールが少なくとも0.05m動いた(移動量: " +
                                         std::to_string(ball_movement) + "m)";
          }
        }

        // キックオフから10秒経過
        if (
          play_situation_msg.command.value == PlaySituation::THEIR_KICKOFF_START &&
          KICKOFF_TIMEOUT_SEC <= (now() - last_command_changed_state.stamp).seconds()) {
          next_play_situation = PlaySituation::INPLAY;
          inplay_command_info.reason = "INPLAY判定：敵キックオフから10秒経過";
        }
        if (play_situation_msg.command.value == PlaySituation::THEIR_DIRECT_FREE) {
          if (FREE_KICK_TIMEOUT_SEC <= (now() - last_command_changed_state.stamp).seconds()) {
            next_play_situation = PlaySituation::INPLAY;
            inplay_command_info.reason = "INPLAY判定：敵フリーキックから12秒経過";
          }
        }
      }
    }
  }

  // HALT が出ている状態で出し直された HALT は RAW コマンドが変化せず、途絶からの復帰と重なると
  // 途絶前の試験に戻す判定になることもあるので、ここで HALT に決める
  if (releases_test_mode) {
    next_play_situation = PlaySituation::HALT;
    inplay_command_info.reason = "HALT：テストモードを解除";
  }

  if (
    next_play_situation != std::nullopt &&
    next_play_situation.value() != static_cast<int>(play_situation_msg.command.value)) {
    play_situation_msg.command = getSituationCommandNamedInt(next_play_situation.value());
    play_situation_msg.reason_text = inplay_command_info.reason;

    RCLCPP_DEBUG_STREAM(
      get_logger(), "---\n"
                      << "RAW_CMD      : " << msg.command.value << " ("
                      << getRefereeCommandText(msg.command.value) << ")\n"
                      << "INPLAY_CMD   : " << play_situation_msg.command.value << " ("
                      << play_situation_msg.command.name << ")\n"
                      << "REASON       : " << inplay_command_info.reason << "\n"
                      << "PREV_CMD_TIME: " << (now() - last_command_changed_state.stamp).seconds());

    if (not keeps_command_changed_state) {
      last_command_changed_state.stamp = now();
      last_command_changed_state.ball_position = world_model->ball().pos;
    }

    if (msg.has_field & msg.DESIGNATED_POSITION_FIELD_SET) {
      play_situation_msg.placement_position.x = msg.designated_position.x;
      play_situation_msg.placement_position.y = msg.designated_position.y;
    }

    play_situation_msg.header.stamp = now();
    play_situation_pub->publish(play_situation_msg);
  }

  latest_raw_referee = msg;
}

void PlaySwitcher::check_referee_timeout()
{
  using crane_msgs::msg::PlaySituation;
  constexpr double REFEREE_TIMEOUT_SEC = 1.0;

  // 起動時指定の ROBOT_TEST はレフェリー不在でも STOP に移さない。起動時は受信側の接続前に
  // 配信しても届かないので、解除されるまで繰り返し配信する
  if (is_startup_test_mode_) {
    play_situation_msg.header.stamp = now();
    play_situation_pub->publish(play_situation_msg);
    return;
  }

  const rclcpp::Time current_time = now();
  const double elapsed_sec = crane::getElapsedSec(last_referee_recv_time_, current_time);

  if (elapsed_sec <= REFEREE_TIMEOUT_SEC) {
    return;
  }

  const int current_cmd = play_situation_msg.command.value;
  if (
    current_cmd == PlaySituation::HALT || current_cmd == PlaySituation::STOP ||
    current_cmd == PlaySituation::HALF_TIME || current_cmd == PlaySituation::POST_GAME) {
    return;
  }

  if (play_situation_before_timeout_) {
    return;
  }

  // 試験中に STOP へ移すと、ほかの機体が試合の配置に動く。HALT で全機を止め、受信が戻っても
  // 自動では再開しない（再開するには注入し直す）
  const auto next_command = is_test_mode_injected_ ? PlaySituation::HALT : PlaySituation::STOP;
  const std::string next_name = is_test_mode_injected_ ? "HALT" : "STOP";
  RCLCPP_WARN(
    get_logger(), "レフェリーメッセージが%.1f秒受信できていません。安全のため%sに遷移します。",
    elapsed_sec, next_name.c_str());
  play_situation_before_timeout_ = current_cmd;

  play_situation_msg.command = getSituationCommandNamedInt(next_command);
  play_situation_msg.reason_text =
    "レフェリーメッセージタイムアウト：安全のため" + next_name + "に遷移";
  play_situation_msg.header.stamp = current_time;
  play_situation_pub->publish(play_situation_msg);
}

}  // namespace crane

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(crane::PlaySwitcher)
