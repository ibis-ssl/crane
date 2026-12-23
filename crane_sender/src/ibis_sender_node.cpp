// Copyright (c) 2022 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>

#include <algorithm>
#include <array>
#include <boost/asio.hpp>
#include <chrono>
#include <cmath>
#include <crane_msg_wrappers/command_wrapper_base.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_msgs/msg/position_control_config.hpp>
#include <crane_msgs/msg/robot_commands.hpp>
#include <crane_msgs/msg/robot_feedback_array.hpp>
#include <crane_utils/parameter.hpp>
#include <cstring>
#include <format>
#include <memory>
#include <ranges>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#include "crane_sender/atlas_pad_polar.hpp"
#include "crane_sender/atlas_position_control.hpp"
#include "crane_sender/latency_time.hpp"
#include "crane_sender/robot_packet.h"
#include "crane_sender/stale_vision_limit.hpp"
#include "crane_sender/vision_observation.hpp"

namespace crane
{

namespace CommConfig
{
// 実機 CM4 の制御指令の受信ポート
constexpr int DEFAULT_PORT = 12345;
// cm4_sim の機体別受信ポートの基準。機体 N は DEFAULT_SIM_PORT_BASE + N（specs pc/simulation.md）
constexpr int DEFAULT_SIM_PORT_BASE = 12400;
constexpr int AI_CMD_V2_SIZE = 64;
constexpr int AI_CMD_V2_ROBOT_NUM = 11;
// 機体ごとのデータグラム: CHECK_COUNTER 1B + コマンド 64B（specs common/control_packet.md）。
// 先頭は機体 ID ではなくコマンド本体の byte 1 と同じ CHECK_COUNTER。
// 機体は実機なら宛先 IP、sim なら宛先で識別される
constexpr int AI_CMD_V2_PACKET_SIZE = AI_CMD_V2_SIZE + 1;
// 位置制御設定パケットのフォーマット版（Orion_CM4 cm4/bridge/config_packet.h の byte 4）
constexpr uint8_t POSITION_CONTROL_CONFIG_VERSION = 2;
// version 3 は version 2 に lateral_acceleration / path_deceleration / lookahead_distance を
// 足した 40 バイト（specs common/motion_control_packets.md「位置制御設定：version 3」）。
// 全機の CM4 と cm4_sim が version 3 に対応するまで送らない。
// 非対応の CM4 は version 3 をデータグラムごと拒否し、kp などの更新も反映されなくなる
constexpr uint8_t POSITION_CONTROL_CONFIG_VERSION_3 = 3;
constexpr size_t POSITION_CONTROL_CONFIG_SIZE_V2 = 28;
constexpr size_t POSITION_CONTROL_CONFIG_SIZE_V3 = 40;
// version 3 の追加項目の範囲（範囲外・非有限は CM4 が設定全体を拒否する）
constexpr double LATERAL_ACCELERATION_MIN = 0.1;
constexpr double LATERAL_ACCELERATION_MAX = 10.0;
constexpr double PATH_DECELERATION_MIN = 0.1;
constexpr double PATH_DECELERATION_MAX = 20.0;
constexpr double LOOKAHEAD_DISTANCE_MIN = 0.05;
constexpr double LOOKAHEAD_DISTANCE_MAX = 1.0;
}  // namespace CommConfig

class IbisSenderNode : public rclcpp::Node
{
private:
  using VelocityCommandsMsg = crane_msgs::msg::RobotCommands;

  std::shared_ptr<WorldModelWrapper> world_model;

  // ノードの TimeSource には繋がっていない（use_sim_time を見ない）。crane は sender で
  // use_sim_time を使わないので get_clock() と同値だが、切り替えるなら挙動変更として扱う
  rclcpp::Clock clock;

  bool no_movement{false};

  double current_latency_ms{0.0};

  double kick_power_limit_straight{1.0};

  double kick_power_limit_chip{1.0};

  double robot_acceleration_acceleration_{2.5};
  double robot_acceleration_deceleration_high_{3.0};
  double robot_acceleration_deceleration_low_{2.0};
  double robot_acceleration_velocity_threshold_{1.5};

  VelocityCommandsMsg previous_commands;

  // 実際に送った指令（前処理済み + 送信側の planning_factors）。/robot_commands には
  // elapsed_time_ms_since_last_vision や is_vision_available が載らず、bag だけでは
  // 機体停止が crane 側の指令か機体側の安全停止か切り分けられないため残す
  rclcpp::Publisher<VelocityCommandsMsg>::SharedPtr sent_commands_pub_;

  rclcpp::Subscription<VelocityCommandsMsg>::SharedPtr sub_commands;

  boost::asio::io_service udp_io_service_;
  boost::asio::ip::udp::socket udp_socket_;

  // 位置制御設定パケットは指令と同じアドレスでポートだけ分ける。
  std::array<boost::asio::ip::udp::endpoint, CommConfig::AI_CMD_V2_ROBOT_NUM> command_endpoints_;
  std::array<boost::asio::ip::udp::endpoint, CommConfig::AI_CMD_V2_ROBOT_NUM> config_endpoints_;
  // 直近の sendCommands で指令を送った機体。設定パケットはこの機体にだけ送る
  std::vector<uint8_t> last_sent_robot_ids_;
  std::chrono::steady_clock::time_point last_position_control_config_send_;
  // CM4 の位置制御 PID のゲイン。ここにある値は既定値で、実際に送るのは
  // 1 秒ごとに get_parameter() で読み直した現在値である（sendPositionControlConfig）。
  // 既定は CM4 側の PositionControllerConfig と一致させること。
  double position_control_kp_ = 2.0;
  double position_control_deceleration_ = 3.0;
  double position_control_tolerance_ = 0.01;
  double position_control_ki_ = 0.0;
  double position_control_kd_ = 0.0;
  // 送る設定パケットの版。既定は 2。version 3 は全機の CM4 と cm4_sim（CM4_SIM_TAG）が
  // 対応してから明示的に指定する
  int position_control_config_version_ = CommConfig::POSITION_CONTROL_CONFIG_VERSION;
  // version 3 の追加項目。既定は specs の既定値。path_deceleration は crane の計画減速度と
  // 同じ値にする（launch で planning_deceleration を渡す）。deceleration とは別に管理する
  double position_control_lateral_acceleration_ = 1.3;
  double position_control_path_deceleration_ = 1.2;
  double position_control_lookahead_distance_ = 0.3;

  // 送ったゲインを bag に残すための publisher（sendPositionControlConfig で使う）
  rclcpp::Publisher<crane_msgs::msg::PositionControlConfig>::SharedPtr position_control_config_pub_;

  int counter_{0};
  // 機体ごとの送信連番（specs common/motion_control_packets.md「送信連番」）。
  // CHECK_COUNTER と違い機体ごとに数え、データグラムを実際に送れたときだけ進める。
  std::array<uint16_t, CommConfig::AI_CMD_V2_ROBOT_NUM> tx_sequences_{};
  // 連番（FLAGS bit 7）を載せるか。既定は無効。
  // 送信先の SBC が拡張に対応するまでは bit 6・7 を 0 にする。現行の Atlas Main は
  // いずれかが 1 のフレームを拒否して停止するので、拡張対応を確認した構成でだけ有効にする
  // （specs common/control_packet.md「FLAGS」）。
  bool tx_sequence_enabled_ = false;

  // Atlas（4WS）の手動操作経路（PAD_POLAR 付き Mode 3）で送る機体。既定は空（通常の送信経路のみ）。
  // PAD_POLAR は仕様上「手動操作」用で、AI 用の駆動許可ではない。ベンチ試験用に明示的に有効にする。
  // 詳細は crane_sender/atlas_pad_polar.hpp と docs/network.md。
  std::array<bool, CommConfig::AI_CMD_V2_ROBOT_NUM> atlas_pad_polar_enabled_{};
  std::array<atlas_pad_polar::Controller, CommConfig::AI_CMD_V2_ROBOT_NUM> atlas_controllers_{};
  // 位置指令（mode 4。visibility_graph）を極座標速度へ変換する機体ごとの状態。Atlas には CM4 の
  // 位置制御が無いので、sender で代わりに行う（atlas_position_control.hpp）
  std::array<atlas_position_control::Controller, CommConfig::AI_CMD_V2_ROBOT_NUM>
    atlas_position_controllers_{};
  // 経路頂点を追従に使うか。false なら基本指令（サブゴール＋終端速度）だけを使う
  bool atlas_use_path_ = true;
  // PAD_POLAR 経路で送るモード。5 = Mode 5 A1（既定）、3 = Mode 3。
  // A1 の既定値は Orion_CM4 の参照 GUI（host/apps/main_network_gui.py）と同じ。
  int atlas_pad_polar_mode_ = 5;
  double atlas_agility_ = 1.0;           // 機動性 0..1
  double atlas_yaw_priority_ = 0.6;      // 方位優先度 0..1
  int atlas_reversal_speed_mm_s_ = 150;  // 駆動反転許可速度の上限 0..500 mm/s
  // 最後の正常観測からの経過に応じた速度上限の引き下げ。start_ms が 0 以下で無効（既定）
  stale_vision_limit::Config stale_vision_{};
  int atlas_lookahead_ms_ = 20;  // 並進方向の先読み 0..80 ms

  struct RobotFeedbackCache
  {
    atlas_pad_polar::Feedback feedback;
    std::chrono::steady_clock::time_point received{};
    bool has_received = false;
  };
  std::array<RobotFeedbackCache, CommConfig::AI_CMD_V2_ROBOT_NUM> robot_feedback_cache_{};
  // /robot_feedback がこれ以上届いていなければ、駆動状態は無効として扱う
  static constexpr std::chrono::milliseconds ROBOT_FEEDBACK_TIMEOUT{300};
  rclcpp::Subscription<crane_msgs::msg::RobotFeedbackArray>::SharedPtr sub_robot_feedback_;

public:
  explicit IbisSenderNode(const rclcpp::NodeOptions & options)
  : Node("ibis_sender", options),
    clock(RCL_ROS_TIME),
    udp_socket_(udp_io_service_, boost::asio::ip::udp::endpoint(boost::asio::ip::udp::v4(), 0))
  {
    crane::get_or_declare_parameter(this, "no_movement", no_movement);
    crane::get_or_declare_parameter(this, "kick_power_limit_straight", kick_power_limit_straight);
    crane::get_or_declare_parameter(this, "kick_power_limit_chip", kick_power_limit_chip);
    crane::get_or_declare_parameter(this, "latency_ms", current_latency_ms);
    crane::get_or_declare_parameter(this, "tx_sequence.enabled", tx_sequence_enabled_);
    crane::get_or_declare_parameter(
      this, "robot_acceleration.acceleration", robot_acceleration_acceleration_);
    crane::get_or_declare_parameter(
      this, "robot_acceleration.deceleration_high", robot_acceleration_deceleration_high_);
    crane::get_or_declare_parameter(
      this, "robot_acceleration.deceleration_low", robot_acceleration_deceleration_low_);
    crane::get_or_declare_parameter(
      this, "robot_acceleration.velocity_threshold", robot_acceleration_velocity_threshold_);

    world_model = std::make_shared<WorldModelWrapper>(*this);

    crane::get_or_declare_parameter(this, "atlas_pad_polar.mode", atlas_pad_polar_mode_);
    crane::get_or_declare_parameter(this, "atlas_pad_polar.agility", atlas_agility_);
    crane::get_or_declare_parameter(this, "atlas_pad_polar.yaw_priority", atlas_yaw_priority_);
    crane::get_or_declare_parameter(
      this, "atlas_pad_polar.reversal_speed_mm_s", atlas_reversal_speed_mm_s_);
    crane::get_or_declare_parameter(this, "atlas_pad_polar.lookahead_ms", atlas_lookahead_ms_);
    crane::get_or_declare_parameter(this, "atlas_pad_polar.use_path", atlas_use_path_);
    crane::get_or_declare_parameter(
      this, "atlas_pad_polar.stale_vision_start_ms", stale_vision_.start_ms);
    crane::get_or_declare_parameter(
      this, "atlas_pad_polar.stale_vision_full_ms", stale_vision_.full_ms);
    crane::get_or_declare_parameter(
      this, "atlas_pad_polar.stale_vision_min_speed", stale_vision_.min_speed);
    if (atlas_pad_polar_mode_ != 3 && atlas_pad_polar_mode_ != 5) {
      RCLCPP_ERROR(
        get_logger(), "atlas_pad_polar.mode=%d は未対応です（3 か 5）。5 を使います",
        atlas_pad_polar_mode_);
      atlas_pad_polar_mode_ = 5;
    }
    {
      const auto ids =
        crane::get_or_declare_parameter(*this, "atlas_pad_polar.robot_ids", std::vector<int64_t>{});
      for (const auto id : ids) {
        // 負の値は「対象なし」の目印。空配列は launch の引数から渡すと型が決まらず
        // 宣言に失敗するため、launch の既定は [-1] にしてある
        if (id < 0) {
          continue;
        }
        if (id < CommConfig::AI_CMD_V2_ROBOT_NUM) {
          atlas_pad_polar_enabled_[static_cast<size_t>(id)] = true;
          RCLCPP_WARN(
            get_logger(),
            "robot_id=%ld: Atlas の PAD_POLAR 経路（手動操作の流用）を有効にしました。"
            "機体が 4WS と判別でき、駆動状態が準備完了のときだけ走ります",
            id);
        } else {
          RCLCPP_ERROR(get_logger(), "atlas_pad_polar.robot_ids の %ld は範囲外です（無視）", id);
        }
      }
    }
    sub_robot_feedback_ = create_subscription<crane_msgs::msg::RobotFeedbackArray>(
      "/robot_feedback", 10,
      [this](const crane_msgs::msg::RobotFeedbackArray & msg) { onRobotFeedback(msg); });

    sent_commands_pub_ = create_publisher<VelocityCommandsMsg>("/sent_robot_commands", 10);
    sub_commands = create_subscription<VelocityCommandsMsg>(
      "/robot_commands", 10, [this](const VelocityCommandsMsg & msg) { callback(msg); });

    // true: 機体 N の CM4（192.168.20.(100+N)）へ個別に送る（実機）。
    // false: 全機体を target_address の機体別ポート sim_port_base + id へ送る（シミュレーション）
    const bool unicast_to_robot_ip =
      crane::get_or_declare_parameter(this, "unicast_to_robot_ip", true);
    const std::string target_address =
      crane::get_or_declare_parameter(this, "target_address", std::string("127.0.0.1"));
    const int target_port =
      crane::get_or_declare_parameter(this, "target_port", CommConfig::DEFAULT_PORT);
    const int sim_port_base =
      crane::get_or_declare_parameter(this, "sim_port_base", CommConfig::DEFAULT_SIM_PORT_BASE);
    // position_control.* は CM4 側の位置制御 PID のゲイン（ki / kd の既定 0 は P 制御）。
    // 送り方は sendPositionControlConfig。詳細: framework/docs/robot-side-position-control.md
    crane::get_or_declare_parameter(this, "position_control.kp", position_control_kp_);
    crane::get_or_declare_parameter(
      this, "position_control.deceleration", position_control_deceleration_);
    // Atlas の位置制御は sender が閉じる。CM4 の遅延補償を通らず無線の遅れもループに入るので、
    // 遅延補償と組み合わせて決めた position_control.kp / deceleration は使わない
    crane::get_or_declare_parameter(this, "atlas_position_control.kp", 2.0);
    crane::get_or_declare_parameter(this, "atlas_position_control.deceleration", 3.0);
    crane::get_or_declare_parameter(
      this, "position_control.tolerance", position_control_tolerance_);
    crane::get_or_declare_parameter(this, "position_control.ki", position_control_ki_);
    crane::get_or_declare_parameter(this, "position_control.kd", position_control_kd_);
    crane::get_or_declare_parameter(
      this, "position_control.config_version", position_control_config_version_);
    crane::get_or_declare_parameter(
      this, "position_control.lateral_acceleration", position_control_lateral_acceleration_);
    crane::get_or_declare_parameter(
      this, "position_control.path_deceleration", position_control_path_deceleration_);
    crane::get_or_declare_parameter(
      this, "position_control.lookahead_distance", position_control_lookahead_distance_);

    // CM4 側の既定は 12350（ai_cmd_v2.out / cm4_sim.out の --config-port）。
    const int position_control_config_port =
      crane::get_or_declare_parameter(this, "position_control.config_port", 12350);

    try {
      for (int id = 0; id < CommConfig::AI_CMD_V2_ROBOT_NUM; ++id) {
        const auto address = boost::asio::ip::address::from_string(
          unicast_to_robot_ip ? robotAddress(id) : target_address);
        const int command_port = unicast_to_robot_ip ? target_port : sim_port_base + id;
        command_endpoints_[id] = boost::asio::ip::udp::endpoint(address, command_port);
        config_endpoints_[id] =
          boost::asio::ip::udp::endpoint(address, position_control_config_port);
      }

      checkNetworkInterfaces();

      RCLCPP_INFO(
        get_logger(), "【Unicast Mode Initialized】 %s",
        unicast_to_robot_ip ? "per-robot CM4 address" : "single target address");
      RCLCPP_INFO(
        get_logger(), "  Robot 0 Endpoint: %s:%d (config: %d)",
        command_endpoints_[0].address().to_string().c_str(), command_endpoints_[0].port(),
        position_control_config_port);
      RCLCPP_INFO(
        get_logger(), "  Local Socket: %s:%d",
        udp_socket_.local_endpoint().address().to_string().c_str(),
        udp_socket_.local_endpoint().port());
    } catch (std::exception & e) {
      RCLCPP_ERROR(get_logger(), "❌ Socket Init Error: %s", e.what());
    }

    // 1 Hz 以下の設定トピックなので、後から繋いだ購読者にも現在値が届くよう transient local。
    position_control_config_pub_ = create_publisher<crane_msgs::msg::PositionControlConfig>(
      "/position_control_config", rclcpp::QoS(1).transient_local());

    RCLCPP_INFO(
      get_logger(), "ibis_sender_node started (%s:%d)",
      command_endpoints_[0].address().to_string().c_str(), command_endpoints_[0].port());
  }

private:
  // 実機 CM4 のアドレス規則（crane_robot_receiver の ping_status_node と同じ）
  static std::string robotAddress(int id) { return std::format("192.168.20.{}", 100 + id); }

  void onRobotFeedback(const crane_msgs::msg::RobotFeedbackArray & msg)
  {
    const auto now = std::chrono::steady_clock::now();
    for (const auto & fb : msg.feedback) {
      if (fb.robot_id >= CommConfig::AI_CMD_V2_ROBOT_NUM) {
        continue;
      }
      auto & cache = robot_feedback_cache_[fb.robot_id];
      cache.feedback.is_atlas = fb.machine_type == crane_msgs::msg::RobotFeedback::MACHINE_TYPE_4WS;
      cache.feedback.drive_status_valid = fb.drive_status_valid;
      cache.feedback.drive_state = fb.drive_state;
      cache.received = now;
      cache.has_received = true;
    }
  }

  // 新しい /robot_feedback が届いていないときは、駆動状態を無効として返す
  atlas_pad_polar::Feedback currentFeedback(size_t robot_id) const
  {
    const auto & cache = robot_feedback_cache_[robot_id];
    auto feedback = cache.feedback;
    if (
      !cache.has_received ||
      std::chrono::steady_clock::now() - cache.received > ROBOT_FEEDBACK_TIMEOUT) {
      feedback.drive_status_valid = false;
    }
    return feedback;
  }

  // 0..1 を 0..255 に丸める。範囲外・非有限は 0..1 に収める（非有限は 0）
  static uint8_t unitToByte(double value)
  {
    if (!std::isfinite(value)) {
      return 0;
    }
    return static_cast<uint8_t>(std::lround(255.0 * std::clamp(value, 0.0, 1.0)));
  }

  // 位置指令を、CM4 の位置制御と同じ式で極座標速度（フィールド座標）に変換する
  atlas_position_control::Output computeAtlasPositionVelocity(
    const crane_msgs::msg::RobotCommand & command, const RobotCommandV2 & packet)
  {
    const auto & pm = command.position_target_mode.front();
    atlas_position_control::Config cfg;
    cfg.kp = get_parameter("atlas_position_control.kp").as_double();
    cfg.deceleration = get_parameter("atlas_position_control.deceleration").as_double();
    cfg.tolerance = get_parameter("position_control.tolerance").as_double();
    cfg.lateral_acceleration = get_parameter("position_control.lateral_acceleration").as_double();
    cfg.path_deceleration = get_parameter("position_control.path_deceleration").as_double();
    cfg.lookahead_distance = get_parameter("position_control.lookahead_distance").as_double();
    cfg.use_path = atlas_use_path_;

    atlas_position_control::Input in;
    in.position = {command.current_pose.x, command.current_pose.y};
    in.target = {pm.target_x, pm.target_y};
    in.terminal_velocity = {pm.terminal_velocity_x, pm.terminal_velocity_y};
    in.terminal_speed = pm.speed_limit_at_target;
    in.linear_velocity_limit = packet.linear_velocity_limit;
    in.now_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    const size_t n = std::min(pm.path_vertex_x.size(), pm.path_vertex_y.size());
    if (pm.path_valid && n >= 2 && n <= atlas_position_control::MAX_PATH_VERTICES) {
      in.path.valid = true;
      in.path.end_speed = pm.path_end_speed;
      in.path.generation = pm.path_generation;
      for (size_t i = 0; i < n; ++i) {
        in.path.vertices.push_back({pm.path_vertex_x[i], pm.path_vertex_y[i]});
        in.path.tolerances.push_back(
          i < pm.path_vertex_tolerance.size() ? pm.path_vertex_tolerance[i] : 0.0);
      }
    }
    return atlas_position_controllers_[command.robot_id].compute(in, cfg);
  }

  /**
   * @brief Atlas の PAD_POLAR 経路が有効な機体の指令を、手動操作の形式へ作り替える
   * @return PAD_POLAR 経路で送った（packet を上書きした）とき true
   */
  bool applyAtlasPadPolar(
    RobotCommandV2 & packet, crane_msgs::msg::RobotCommand & command, int robot_id,
    atlas_pad_polar::Output & out)
  {
    if (!atlas_pad_polar_enabled_[robot_id]) {
      return false;
    }
    using crane_msgs::msg::RobotCommand;
    atlas_pad_polar::Input in;
    in.enabled = true;
    in.feedback = currentFeedback(robot_id);
    in.now_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    in.velocity_mode = command.control_mode == RobotCommand::POLAR_VELOCITY_TARGET_MODE &&
                       !command.polar_velocity_target_mode.empty();
    // Orion は CM4 と Main が古い Vision で止まるが、PAD_POLAR の指令にはその判定が無い。
    // トラッカーのパケットが途絶えると available_vision も立ったままなので、経過時間でも止める
    const bool vision_lost = isVisionLostForAtlas(command, packet);
    in.stop_requested = command.stop_flag || vision_lost;
    addOrUpdatePlanningFactor(command, "SenderAtlasVisionLost", vision_lost ? "1" : "0");
    if (in.velocity_mode) {
      in.velocity_r = command.polar_velocity_target_mode.front().target_velocity_r;
      in.velocity_theta = command.polar_velocity_target_mode.front().target_velocity_theta;
    } else if (
      command.control_mode == RobotCommand::POSITION_TARGET_MODE &&
      !command.position_target_mode.empty()) {
      // visibility_graph の位置指令。CM4 の位置制御に相当する計算をここで行い、速度指令にする
      const auto pos = computeAtlasPositionVelocity(command, packet);
      if (pos.valid) {
        in.velocity_mode = true;
        in.velocity_r = static_cast<float>(pos.velocity_r);
        in.velocity_theta = static_cast<float>(pos.velocity_theta);
      }
      addOrUpdatePlanningFactor(
        command, "SenderAtlasPosControl",
        std::format(
          "valid={} path={} at_target={} limit={:.2f} remaining={:.3f}", pos.valid ? 1 : 0,
          pos.used_path ? 1 : 0, pos.at_target ? 1 : 0, pos.speed_limit, pos.remaining));
    } else {
      atlas_position_controllers_[robot_id].resetPath();
    }
    in.target_theta = command.target_theta;
    in.linear_velocity_limit = packet.linear_velocity_limit;
    // 古い位置のまま高速に走らない。stamp が据え置かれる odom 代用中も、経過に応じて落ちる。
    {
      const double elapsed_ms = command.elapsed_time_ms_since_last_vision;
      const double base_limit = in.linear_velocity_limit;
      const double scale = stale_vision_limit::scale(elapsed_ms, base_limit, stale_vision_);
      in.linear_velocity_limit = static_cast<float>(base_limit * scale);
      if (stale_vision_.start_ms > 0.0) {
        addOrUpdatePlanningFactor(
          command, "SenderStaleVisionLimit",
          std::format(
            "scale={:.3f} limit={:.2f} base={:.2f} elapsed_ms={:.0f}", scale,
            in.linear_velocity_limit, base_limit, elapsed_ms));
      }
    }
    in.acceleration_limit = packet.acceleration_limit;
    in.angular_velocity_limit = packet.angular_velocity_limit;
    in.yaw_valid = packet.is_vision_available;
    in.yaw = command.current_pose.theta;
    // 停滞（操作中なのに動かない）の検出に使う実測の並進速さ。Vision が無効なら検出しない
    const float measured_speed = std::hypot(command.current_velocity.x, command.current_velocity.y);
    in.measured_speed_valid = packet.is_vision_available && std::isfinite(measured_speed);
    in.measured_speed = measured_speed;

    out = atlas_controllers_[robot_id].update(in);
    if (!out.use_pad_polar) {
      return false;  // 4WS と判別できるまでは通常の経路
    }
    if (out.stall_recovery) {
      RCLCPP_WARN(
        get_logger(),
        "robot_id=%d: Atlas が操作中のまま動かないので、準備（停止付き指令）からやり直します "
        "(指令 %.2f m/s、実測 %.3f m/s、累計 %u 回)",
        robot_id, static_cast<double>(in.velocity_r), static_cast<double>(measured_speed),
        out.stall_count);
    }
    // 実際に送る値を bag に残す（床座標の極座標速度は yaw0 を引いた後の値）。停滞の解析に使う
    addOrUpdatePlanningFactor(
      command, "SenderPadPolarWire",
      std::format(
        "stop={} r={:.3f} theta={:.3f} target_theta={:.3f} limit={:.2f} acc={:.2f}",
        out.stop_emergency ? 1 : 0, out.velocity_r, out.velocity_theta, out.target_theta,
        out.linear_velocity_limit, out.acceleration_limit));
    addOrUpdatePlanningFactor(
      command, "SenderPadPolarStall",
      std::format(
        "recovered={} count={} detecting_s={:.2f} measured={:.3f} measured_valid={}",
        out.stall_recovery ? 1 : 0, out.stall_count, out.stall_s, measured_speed,
        in.measured_speed_valid ? 1 : 0));

    // 仕様: PAD_POLAR の指令は Mode 3 で、FLAGS は PAD_POLAR・Vision 有効・STOP_EMERGENCY に限る。
    // キック・ドリブルは 0。bit 6・7（経路・連番）は 0。
    // スキルが出したキック・ドリブル指令は command に残し、パケットには載せない。
    // 「指令は出たが送っていない」ことを bag で確認できるよう、抑止した値を残す。
    if (command.kick_power > 0.0f || command.dribble_power > 0.0f || command.chip_enable) {
      addOrUpdatePlanningFactor(
        command, "SenderAtlasKickSuppressed",
        std::format(
          "kick={:.2f} chip={} dribble={:.2f}", static_cast<double>(command.kick_power),
          command.chip_enable ? 1 : 0, static_cast<double>(command.dribble_power)));
    }
    packet.pad_polar = true;
    packet.stop_emergency = out.stop_emergency;
    packet.enable_chip = false;
    packet.kick_power = 0.0f;
    packet.dribble_power = 0.0f;
    packet.sequence_valid = false;
    packet.path_valid = false;
    packet.tx_sequence = 0;
    if (atlas_pad_polar_mode_ == 5) {
      // Mode 5 A1（specs common/control_modes.md）。方式 1 は SBC（Radxa）が操舵の基準角を計算する
      packet.control_mode = FOUR_WHEEL_STEERING_TARGET_MODE;
      auto & a1 = packet.mode_args.four_wheel_steering_a1;
      a1.polar.target_global_velocity_r = out.velocity_r;
      a1.polar.target_global_velocity_theta = out.velocity_theta;
      a1.agility = unitToByte(atlas_agility_);
      a1.yaw_priority = unitToByte(atlas_yaw_priority_);
      for (auto & raw : a1.steering_angle_raw) {
        raw = 32767;  // 基準角 0 rad（方式 1 では SBC が上書きする）
      }
      a1.steering_method = 1;
      a1.reversal_speed_limit_mm_s =
        static_cast<uint16_t>(std::clamp(atlas_reversal_speed_mm_s_, 0, 500));
      a1.lookahead_ms = static_cast<uint8_t>(std::clamp(atlas_lookahead_ms_, 0, 80));
    } else {
      packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
      packet.mode_args.polar_velocity.target_global_velocity_r = out.velocity_r;
      packet.mode_args.polar_velocity.target_global_velocity_theta = out.velocity_theta;
    }
    packet.target_global_theta = out.target_theta;
    packet.linear_velocity_limit = out.linear_velocity_limit;
    packet.acceleration_limit = out.acceleration_limit;
    packet.angular_velocity_limit = out.angular_velocity_limit;
    packet.target_global_pos[0] = command.current_pose.x;
    packet.target_global_pos[1] = command.current_pose.y;
    packet.terminal_velocity = 0.0f;
    return true;
  }

  void callback(const VelocityCommandsMsg & msg)
  {
    if (!world_model->hasUpdated()) {
      return;
    }

    const auto now = clock.now();

    VelocityCommandsMsg preprocessed_msg = msg;

    for (auto & command : preprocessed_msg.robot_commands) {
      if (command.control_mode == crane_msgs::msg::RobotCommand::POLAR_VELOCITY_TARGET_MODE) {
        if (command.polar_velocity_target_mode.empty()) {
          command.polar_velocity_target_mode.emplace_back();
        }
      }

      command.latency_ms = current_latency_ms;
      command.kick_power = std::clamp(
        command.kick_power, 0.f,
        static_cast<float>(
          command.chip_enable ? kick_power_limit_chip : kick_power_limit_straight));
      command.dribble_power = std::clamp(command.dribble_power, 0.f, 1.f);

      try {
        const auto elapsed =
          now - world_model->getOurRobot(command.robot_id)->vision_detection_stamp;
        // 浮動小数から符号なし整数への範囲外変換は未定義動作なので、代入前に飽和させる。
        // 飽和させないと 65536ms(65.5秒) が 0 になり、vision を 1 分以上見失っている状態で
        // 「たった今検出した」と主張してしまう。受信側(G474 / cm4_sim)の
        // elapsed_time_ms_since_last_vision > 500 による停止判定を素通りさせる最悪の値になる。
        const double elapsed_ms = elapsed.nanoseconds() / 1e6;
        command.elapsed_time_ms_since_last_vision =
          static_cast<uint16_t>(std::clamp(elapsed_ms, 0.0, 65535.0));
      } catch (...) {
        RCLCPP_ERROR(get_logger(), "Failed to get elapsed time of vision from world_model");
        // world_model からロボットを引けない状況で 0（＝たった今検出した）を送るのは
        // 最も危険な向きの fail-open なので、最大陳腐化を送って受信側を停止させる。
        // 実機 G474 / CM4 / simulator-cli はいずれも
        // elapsed_time_ms_since_last_vision > 500 で停止する。
        // なお is_vision_available は createRobotPacket で available_ids から
        // 独立に計算されるが、この catch は robots.at(id) が範囲外 id で投げた場合にしか
        // 入らず、その id は available_ids にも含まれないため false になる。
        // 両フィールドが矛盾する組み合わせにはならない。
        command.elapsed_time_ms_since_last_vision = 65535;
      }

      if (
        auto previous_command = std::ranges::find_if(
          previous_commands.robot_commands,
          [command](const auto & prev_cmd) { return command.robot_id == prev_cmd.robot_id; });
        previous_command != previous_commands.robot_commands.end()) {
        if (
          std::abs(command.target_theta - previous_command->target_theta) <
          command.local_planner_config.theta_tolerance) {
          command.target_theta = previous_command->target_theta;
        }
      }
    }

    if (no_movement) {
      for (auto & command : preprocessed_msg.robot_commands) {
        command.control_mode = crane_msgs::msg::RobotCommand::POLAR_VELOCITY_TARGET_MODE;
        if (command.polar_velocity_target_mode.empty()) {
          command.polar_velocity_target_mode.emplace_back();
        }
        command.polar_velocity_target_mode.front().target_velocity_r = 0.0f;
        command.polar_velocity_target_mode.front().target_velocity_theta = 0.0f;
        command.omega_limit = 0.0f;
        command.chip_enable = false;
        command.dribble_power = 0.0;
        command.kick_power = 0.0;
      }
    }

    previous_commands = preprocessed_msg;
    sendCommands(preprocessed_msg);

    // 実際に送った内容を残す。hasUpdated() は world model を一度でも受信したかの判定なので、
    // 起動直後を除けば /robot_commands の 1 フレームに /sent_robot_commands が 1 メッセージ
    // 対応する。
    // 送信の成否は sendCommands が planning_factors の SenderSent に残す。
    preprocessed_msg.header.stamp = now;
    sent_commands_pub_->publish(preprocessed_msg);
  }

  double calculateAccelerationLimit(double current_speed, double target_speed) const
  {
    if (current_speed < target_speed) {
      return robot_acceleration_acceleration_;
    } else if (current_speed >= robot_acceleration_velocity_threshold_) {
      return robot_acceleration_deceleration_high_;
    } else {
      return robot_acceleration_deceleration_low_;
    }
  }

  void checkNetworkInterfaces() const
  {
    struct ifaddrs * interfaces = nullptr;

    RCLCPP_INFO(get_logger(), "🌐 Available Network Interfaces:");

    if (getifaddrs(&interfaces) == -1) {
      RCLCPP_ERROR(get_logger(), "❌ Failed to get network interface info");
      return;
    }

    for (struct ifaddrs * ifa = interfaces; ifa != nullptr; ifa = ifa->ifa_next) {
      if (ifa->ifa_addr == nullptr) continue;

      if (ifa->ifa_addr->sa_family == AF_INET) {
        struct sockaddr_in * addr_in = reinterpret_cast<struct sockaddr_in *>(ifa->ifa_addr);
        char ip_str[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &(addr_in->sin_addr), ip_str, INET_ADDRSTRLEN);

        std::string log_msg =
          "  Interface: " + std::string(ifa->ifa_name) + " IP: " + std::string(ip_str);

        if (ifa->ifa_flags & IFF_UP) log_msg += " [UP]";
        if (ifa->ifa_flags & IFF_RUNNING) log_msg += " [RUNNING]";

        RCLCPP_INFO(get_logger(), "%s", log_msg.c_str());
      }
    }

    freeifaddrs(interfaces);
  }

  // Radxa へ送る観測位置。world model が odom 代用中なら最後の正常な観測、それ以外は current_pose。
  std::pair<double, double> selectVisionObservation(const crane_msgs::msg::RobotCommand & command)
  {
    if (world_model) {
      for (const auto & robot : world_model->getMsg().robot_info_ours) {
        if (robot.id != command.robot_id) continue;
        const bool stamp_valid = robot.vision.stamp.sec != 0 || robot.vision.stamp.nanosec != 0;
        return vision_observation::selectObservationXY(
          command.current_pose.x, command.current_pose.y, robot.pose.x, robot.pose.y,
          robot.vision.pose.x, robot.vision.pose.y, stamp_valid);
      }
    }
    return {command.current_pose.x, command.current_pose.y};
  }

  // Atlas を止めるべきほど Vision が古いか。odom 代用中は、続けてよい期限を world model が管理して
  // available_vision を落とすので、経過時間では止めない
  bool isVisionLostForAtlas(
    const crane_msgs::msg::RobotCommand & command, const RobotCommandV2 & packet)
  {
    if (!packet.is_vision_available) return true;
    if (command.elapsed_time_ms_since_last_vision <= vision_observation::VISION_AGE_LIMIT_MS) {
      return false;
    }
    // world model の配信自体が止まると、代用中の状態のまま残って期限も切れない
    const auto & wm = world_model->getMsg();
    const double wm_age_ms = (clock.now() - rclcpp::Time(wm.header.stamp)).nanoseconds() / 1e6;
    if (wm_age_ms > vision_observation::VISION_AGE_LIMIT_MS) return true;
    for (const auto & robot : wm.robot_info_ours) {
      if (robot.id != command.robot_id) continue;
      const bool stamp_valid = robot.vision.stamp.sec != 0 || robot.vision.stamp.nanosec != 0;
      // 代用中でも odom が最後の観測と一致していれば代用と見分けられず、止まる側になる
      return !vision_observation::isOdomSubstituted(
        robot.pose.x, robot.pose.y, robot.vision.pose.x, robot.vision.pose.y, stamp_valid);
    }
    return true;
  }

  RobotCommandV2 createRobotPacket(
    const crane_msgs::msg::RobotCommand & command, int counter,
    const std::vector<uint8_t> & available_ids)
  {
    RobotCommandV2 packet{};
    const float resolved_max_velocity =
      std::max(0.0f, command.local_planner_config.final_planned_max_velocity.value);
    const float resolved_max_acceleration =
      std::max(0.0f, command.local_planner_config.final_planned_max_acceleration.value);
    const float target_velocity_r = !command.polar_velocity_target_mode.empty()
                                      ? command.polar_velocity_target_mode.front().target_velocity_r
                                      : 0.0f;
    const float target_velocity_theta =
      !command.polar_velocity_target_mode.empty()
        ? command.polar_velocity_target_mode.front().target_velocity_theta
        : 0.0f;

    packet.header = 0x00;
    packet.check_counter = counter;
    {
      // odom 代用中は、制御用の current_pose（odom）ではなく最後の正常な観測を送る。
      // 経過時間は観測の時刻から計算しているので、この組で Radxa の移動量の加算が整合する。
      auto [obs_x, obs_y] = selectVisionObservation(command);
      packet.vision_global_pos[0] = obs_x;
      packet.vision_global_pos[1] = obs_y;
    }
    packet.vision_global_theta = command.current_pose.theta;
    packet.is_vision_available =
      std::count(available_ids.begin(), available_ids.end(), command.robot_id) == 1;
    packet.target_global_theta = command.target_theta;
    packet.kick_power = command.kick_power;
    packet.dribble_power = std::clamp(command.dribble_power, 0.f, 1.f);
    packet.enable_chip = command.chip_enable;
    packet.stop_emergency = command.stop_flag;
    // 拡張対応を確認した構成でだけ載せる。STEER_INIT / PAD_POLAR の指令は crane からは送らない。
    if (tx_sequence_enabled_ && command.robot_id < tx_sequences_.size()) {
      packet.sequence_valid = true;
      packet.tx_sequence = tx_sequences_[command.robot_id];
    }

    double current_speed = std::hypot(command.current_velocity.x, command.current_velocity.y);
    double target_speed = resolved_max_velocity;
    double selected_acceleration = calculateAccelerationLimit(current_speed, target_speed);

    packet.acceleration_limit =
      resolved_max_acceleration > 0.0f
        ? std::min(static_cast<float>(selected_acceleration), resolved_max_acceleration)
        : selected_acceleration;
    packet.linear_velocity_limit = resolved_max_velocity;
    packet.angular_velocity_limit = command.omega_limit;
    packet.latency_time_ms = toLatencyTimeMs(command.latency_ms);
    packet.elapsed_time_ms_since_last_vision = command.elapsed_time_ms_since_last_vision;

    // ROS 側とワイヤ側で control_mode の番号が異なる点に注意（意図的な対応付け）:
    //   ROS  crane_msgs::msg::RobotCommand::POSITION_TARGET_MODE       = 1
    //   ワイヤ POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE (robot_packet.h) = 4
    //   ROS/ワイヤ とも POLAR_VELOCITY_TARGET_MODE = 3（こちらは偶然一致している）
    //
    // POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE (mode=4) は、上位レイヤが明示的に
    // POSITION_TARGET_MODE を指定した場合のみ使用する。
    // 旧受信機 (ER-Force ibis branch / 現行実機ファーム) は mode=3 のみ対応しているため、
    // crane_local_planner が設定した control_mode フィールドを尊重することで後方互換性を維持する。
    if (
      command.control_mode == crane_msgs::msg::RobotCommand::POSITION_TARGET_MODE &&
      !command.position_target_mode.empty()) {
      const auto & pos_mode = command.position_target_mode.front();
      packet.control_mode = POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE;
      packet.mode_args.position_target.terminal_velocity_x = pos_mode.terminal_velocity_x;
      packet.mode_args.position_target.terminal_velocity_y = pos_mode.terminal_velocity_y;
      packet.target_global_pos[0] = pos_mode.target_x;
      packet.target_global_pos[1] = pos_mode.target_y;
      packet.terminal_velocity = pos_mode.speed_limit_at_target;
      const size_t n_vertices =
        std::min({pos_mode.path_vertex_x.size(), pos_mode.path_vertex_y.size(), size_t{4}});
      if (pos_mode.path_valid && n_vertices >= 2) {
        packet.path_valid = true;
        packet.path_vertex_count = static_cast<uint8_t>(n_vertices);
        packet.path_generation = pos_mode.path_generation & 0x1F;
        packet.path_end_speed = std::max(0.0f, pos_mode.path_end_speed);
        for (size_t i = 0; i < n_vertices; ++i) {
          packet.path_vertex_x[i] = pos_mode.path_vertex_x[i];
          packet.path_vertex_y[i] = pos_mode.path_vertex_y[i];
          packet.path_vertex_tolerance[i] =
            i < pos_mode.path_vertex_tolerance.size() ? pos_mode.path_vertex_tolerance[i] : 0.0f;
        }
      }
    } else {
      if (command.control_mode == crane_msgs::msg::RobotCommand::POSITION_TARGET_MODE) {
        // 上位レイヤは位置指令を要求しているのに position_target_mode が空。
        // このまま mode 3 に落ちると polar_velocity_target_mode も空なので速度 0 になり、
        // 「ロボットが無言で動かない」という最も切り分けにくい形で現れる。必ず可聴にする。
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "robot_id=%d: control_mode=POSITION_TARGET_MODE but position_target_mode is empty; "
          "falling back to POLAR_VELOCITY_TARGET_MODE (wire mode 3)",
          static_cast<int>(command.robot_id));
      }
      packet.control_mode = POLAR_VELOCITY_TARGET_MODE;
      packet.mode_args.polar_velocity.target_global_velocity_r = target_velocity_r;
      packet.mode_args.polar_velocity.target_global_velocity_theta = target_velocity_theta;
      packet.target_global_pos[0] = command.current_pose.x;
      packet.target_global_pos[1] = command.current_pose.y;
      packet.terminal_velocity = 0.0f;
    }

    return packet;
  }

  void sendCommands(crane_msgs::msg::RobotCommands & msg)
  {
    if (++counter_ > 200) {
      counter_ = 0;
    }

    const auto available_ids = world_model->ours().robotsWhere().available().getIds();

    last_sent_robot_ids_.clear();
    for (auto & command : msg.robot_commands) {
      if (command.robot_id >= CommConfig::AI_CMD_V2_ROBOT_NUM) {
        continue;
      }
      RobotCommandV2 packet = createRobotPacket(command, counter_, available_ids);
      atlas_pad_polar::Output atlas_out;
      const bool atlas_pad_polar = applyAtlasPadPolar(packet, command, command.robot_id, atlas_out);
      RobotCommandSerializedV2 serialized_packet{};
      RobotCommandSerializedV2_serialize(&serialized_packet, &packet);

      // ワイヤに載せた安全停止関連の値を /sent_robot_commands 用に残す。
      // CM4 / G474 は is_vision_available=0 や elapsed>500ms、linear_velocity_limit=0 で止まる
      addOrUpdatePlanningFactor(
        command, "SenderVisionAvailable", packet.is_vision_available ? "1" : "0");
      addOrUpdatePlanningFactor(
        command, "SenderWireMode", std::to_string(static_cast<int>(packet.control_mode)));
      addOrUpdatePlanningFactor(
        command, "SenderLinearVelocityLimit", formatPlanningDouble(packet.linear_velocity_limit));
      addOrUpdatePlanningFactor(
        command, "SenderAccelerationLimit", formatPlanningDouble(packet.acceleration_limit));
      addOrUpdatePlanningFactor(
        command, "SenderElapsedVisionMs", std::to_string(packet.elapsed_time_ms_since_last_vision));
      addOrUpdatePlanningFactor(command, "SenderTxSequence", std::to_string(packet.tx_sequence));
      addOrUpdatePlanningFactor(
        command, "SenderPadPolarPhase", std::to_string(static_cast<int>(atlas_out.phase)));
      addOrUpdatePlanningFactor(
        command, "SenderPadPolarYaw0", formatPlanningDouble(atlas_out.yaw0));

      std::array<uint8_t, CommConfig::AI_CMD_V2_PACKET_SIZE> buf{};
      // 受信側（ai_cmd_v2.out）は先頭が本体の CHECK_COUNTER と一致しないデータグラムを捨てる
      buf[0] = serialized_packet.data[CHECK_COUNTER];
      memcpy(&buf[1], serialized_packet.data, CommConfig::AI_CMD_V2_SIZE);

      // 機体ごとに送るので、1 台の CM4 に届かなくても他の機体への送信は続ける。
      // 電源の入っていない機体宛ては毎フレーム失敗しうるのでログは間引く
      bool sent = false;
      try {
        udp_socket_.send_to(boost::asio::buffer(buf), command_endpoints_[command.robot_id]);
        sent = true;
        // PAD_POLAR 経路の機体は CM4 側の位置制御を使わないので、設定パケットは送らない
        if (!atlas_pad_polar) {
          last_sent_robot_ids_.push_back(command.robot_id);
        }
        // 65535 の次は 0（uint16 の剰余）。
        if (tx_sequence_enabled_) {
          ++tx_sequences_[command.robot_id];
        }
      } catch (std::exception & e) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 1000, "❌ Packet Send Error (robot_id=%d, %s): %s",
          static_cast<int>(command.robot_id),
          command_endpoints_[command.robot_id].address().to_string().c_str(), e.what());
      }
      // 送信に失敗したフレームも /sent_robot_commands には残るので、送れたかどうかを区別する。
      // CM4 は ACK を返さないため、1 でもロボットが受け取った証拠にはならない
      addOrUpdatePlanningFactor(command, "SenderSent", sent ? "1" : "0");
    }

    sendPositionControlConfig();
  }

  /**
   * @brief 位置制御ゲインを CM4 へ送る（Orion_CM4 cm4/bridge/config_packet.h、28 バイト固定）
   *
   * 位置制御ループは CM4 側で閉じているので、ゲインを変えるにはロボットへ届ける必要がある。
   * 指令パケットに相乗りさせないのは、64 バイトのレイアウトが crane / G474 / framework /
   * CM4 の 4 者一致を不変条件にしているためである。別ポートなら他の 3 者は変わらない。
   *
   * 直近の sendCommands で指令を送った機体それぞれへユニキャストで送る。byte 5 は 0xFF
   * （全機に適用する値）のままにし、宛先は UDP で機体ごとに指定する。シミュレーションでは
   * 全機体の宛先が同じ cm4_sim なので、同じ宛先へは 1 回だけ送る。
   *
   * 1 秒ごとに get_parameter() で読み直して送る。ros2 param set で変えた値がそのまま乗り、
   * ロボットの再起動は要らない。同じ値の再送は無害で（CM4 は値が変わったときだけログを
   * 出す）、CM4 が再起動しても次の送信で追いつく。範囲外の値は CM4 側でクランプされず
   * データグラムごと破棄され、拒否理由が CM4 のログに出る。
   *
   * 【フォーマット v2（28 バイト）について】
   * ki / kd を含む v2 を送る。**後方互換は無い。**
   * CM4 は旧 v1（20 バイト）を WrongSize として拒否するので、crane と CM4 は
   * 同時に配ること。片方だけ古い機体は停止せず既定ゲイン（kp = 2.0）のまま走る。
   * 中途半端に互換を残すと「kp だけ効いて ki/kd が効いていない機体」が黙って混ざり、
   * 現地では「なんとなく追従が悪い」以外の症状が出ない。
   * リリース順序は docs/network.md に書いてある。
   */
  void sendPositionControlConfig()
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_position_control_config_send_ < std::chrono::seconds(1)) {
      return;
    }
    last_position_control_config_send_ = now;

    // 送る値と bag に残す値を二重に書かないよう、メッセージを先に組んでから
    // そこからパケットの並びを作る。片方だけ直して記録がずれるのを防ぐため。
    const auto version = get_parameter("position_control.config_version").as_int();
    if (
      version != CommConfig::POSITION_CONTROL_CONFIG_VERSION &&
      version != CommConfig::POSITION_CONTROL_CONFIG_VERSION_3) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "position_control.config_version=%d は未対応です（2 か 3）。設定パケットを送りません",
        static_cast<int>(version));
      return;
    }
    const bool is_v3 = version == CommConfig::POSITION_CONTROL_CONFIG_VERSION_3;

    crane_msgs::msg::PositionControlConfig config_msg;
    config_msg.header.stamp = get_clock()->now();
    config_msg.packet_version = static_cast<uint8_t>(version);
    config_msg.target_robot_id = crane_msgs::msg::PositionControlConfig::TARGET_ALL_ROBOTS;
    config_msg.kp = static_cast<float>(get_parameter("position_control.kp").as_double());
    config_msg.deceleration =
      static_cast<float>(get_parameter("position_control.deceleration").as_double());
    config_msg.tolerance =
      static_cast<float>(get_parameter("position_control.tolerance").as_double());
    config_msg.ki = static_cast<float>(get_parameter("position_control.ki").as_double());
    config_msg.kd = static_cast<float>(get_parameter("position_control.kd").as_double());

    // 並び順は Orion_CM4 cm4/bridge/config_packet.h の byte 8..27 と対応する。
    const float values[5] = {
      config_msg.kp, config_msg.deceleration, config_msg.tolerance, config_msg.ki, config_msg.kd};

    if (is_v3) {
      config_msg.lateral_acceleration =
        static_cast<float>(get_parameter("position_control.lateral_acceleration").as_double());
      config_msg.path_deceleration =
        static_cast<float>(get_parameter("position_control.path_deceleration").as_double());
      config_msg.lookahead_distance =
        static_cast<float>(get_parameter("position_control.lookahead_distance").as_double());
      // 追加項目が範囲外・非有限だと CM4 は設定全体を拒否する。送っても現在の設定が残るだけなので、
      // 送らずに原因を可聴にする
      const auto in_range = [](float v, double lo, double hi) {
        return std::isfinite(v) && v >= lo && v <= hi;
      };
      if (
        !in_range(
          config_msg.lateral_acceleration, CommConfig::LATERAL_ACCELERATION_MIN,
          CommConfig::LATERAL_ACCELERATION_MAX) ||
        !in_range(
          config_msg.path_deceleration, CommConfig::PATH_DECELERATION_MIN,
          CommConfig::PATH_DECELERATION_MAX) ||
        !in_range(
          config_msg.lookahead_distance, CommConfig::LOOKAHEAD_DISTANCE_MIN,
          CommConfig::LOOKAHEAD_DISTANCE_MAX)) {
        // 送らなくても、組み立てた設定は sent=false で残す（/rosout は bag に入らない）
        config_msg.sent = false;
        position_control_config_pub_->publish(config_msg);
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "version 3 の追加項目が範囲外です (lateral_acceleration=%.3f [0.1,10], "
          "path_deceleration=%.3f [0.1,20], lookahead_distance=%.3f [0.05,1.0])。"
          "設定パケットを送りません",
          config_msg.lateral_acceleration, config_msg.path_deceleration,
          config_msg.lookahead_distance);
        return;
      }
    }

    uint8_t buf[CommConfig::POSITION_CONTROL_CONFIG_SIZE_V3] = {};
    buf[0] = 'O';
    buf[1] = 'C';
    buf[2] = '4';
    buf[3] = 'C';
    buf[4] = config_msg.packet_version;
    buf[5] = config_msg.target_robot_id;
    memcpy(&buf[8], values, sizeof(values));
    if (is_v3) {
      // byte 28..39: lateral_acceleration, path_deceleration, lookahead_distance
      const float extra[3] = {
        config_msg.lateral_acceleration, config_msg.path_deceleration,
        config_msg.lookahead_distance};
      memcpy(&buf[28], extra, sizeof(extra));
    }
    const size_t buf_size = is_v3 ? CommConfig::POSITION_CONTROL_CONFIG_SIZE_V3
                                  : CommConfig::POSITION_CONTROL_CONFIG_SIZE_V2;

    config_msg.sent = !last_sent_robot_ids_.empty();
    std::vector<boost::asio::ip::udp::endpoint> sent_endpoints;
    for (const auto id : last_sent_robot_ids_) {
      const auto & endpoint = config_endpoints_[id];
      if (std::ranges::find(sent_endpoints, endpoint) != sent_endpoints.end()) {
        continue;
      }
      sent_endpoints.push_back(endpoint);
      try {
        udp_socket_.send_to(boost::asio::buffer(buf, buf_size), endpoint);
      } catch (std::exception & e) {
        config_msg.sent = false;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "位置制御設定パケットの送信に失敗 (robot_id=%d): %s",
          static_cast<int>(id), e.what());
      }
    }

    // 送信のたびに残す。理由と読み方は docs/network.md に書いてある。
    position_control_config_pub_->publish(config_msg);
  }
};
}  // namespace crane

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<crane::IbisSenderNode>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
