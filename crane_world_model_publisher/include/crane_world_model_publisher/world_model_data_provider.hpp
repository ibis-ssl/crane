// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_WORLD_MODEL_PUBLISHER__WORLD_MODEL_DATA_PROVIDER_HPP_
#define CRANE_WORLD_MODEL_PUBLISHER__WORLD_MODEL_DATA_PROVIDER_HPP_

#include <robocup_ssl_msgs/ssl_vision_detection.pb.h>
#include <robocup_ssl_msgs/ssl_vision_geometry.pb.h>
#include <robocup_ssl_msgs/ssl_vision_wrapper.pb.h>
#include <robocup_ssl_msgs/ssl_vision_wrapper_tracked.pb.h>

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <cmath>
#include <crane_comm/unicast.hpp>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_msgs/msg/ball_info.hpp>
#include <crane_msgs/msg/play_situation.hpp>
#include <crane_msgs/msg/practice_mode.hpp>
#include <crane_msgs/msg/robot_commands.hpp>
#include <crane_msgs/msg/robot_feedback.hpp>
#include <crane_msgs/msg/robot_feedback_array.hpp>
#include <crane_msgs/msg/robot_info.hpp>
#include <crane_msgs/msg/tracker_source_status.hpp>
#include <crane_msgs/msg/world_model.hpp>
#include <crane_world_model_publisher/robot_observation_freshness.hpp>
#include <crane_world_model_publisher/robot_odom_fallback.hpp>
#include <crane_world_model_publisher/tracker_frame_gate.hpp>
#include <crane_world_model_publisher/tracker_source_recorder.hpp>
#include <crane_world_model_publisher/tracker_stale_detector.hpp>
#include <crane_world_model_publisher/virtual_ball.hpp>
#include <crane_world_model_publisher/vision_ball_velocity_estimator.hpp>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <rclcpp/rclcpp.hpp>
#include <robocup_ssl_msgs/msg/referee.hpp>
#include <robocup_ssl_msgs/msg/ssl_detection_frame.hpp>
#include <robocup_ssl_msgs/msg/tracked_frame.hpp>
#include <string>
#include <utility>
#include <vector>

namespace crane
{
enum class TeamColor { BLUE, YELLOW };

struct FieldGeometry
{
  double field_width;
  double field_height;
  double goal_width;
  double goal_height;
  double penalty_area_width;
  double penalty_area_height;
  double center_circle_radius;
  double goal_depth;
  bool is_valid;

  FieldGeometry()
  : field_width(0.0),
    field_height(0.0),
    goal_width(0.0),
    goal_height(0.0),
    penalty_area_width(0.0),
    penalty_area_height(0.0),
    center_circle_radius(0.0),
    goal_depth(0.0),
    is_valid(false)
  {
  }
};

struct ProcessorConfig
{
  std::string vision_address;
  int vision_port;
  double confidence_threshold;
  std::string tracker_address;
  int tracker_port;
  std::string tracker_source_name{"*"};

  ProcessorConfig()
  : vision_address("224.5.23.2"),
    vision_port(10020),
    confidence_threshold(0.3),
    tracker_address("224.5.23.2"),
    tracker_port(10010)
  {
  }
};

// Vision用ボール状態
struct VisionBallState
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  rclcpp::Time last_detect_time{};
  bool detected{false};
  geometry_msgs::msg::Vector3 raw_position{};
  VisionFrameKey frame_key{};
};

// Tracker用ボール状態
struct TrackerBallState
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  rclcpp::Time last_detect_time{};
  bool detected{false};
};

// ボールセンサヒント（外部から通知される味方ロボットのボールセンサ情報）
struct BallSensorHint
{
  uint32_t robot_id{0};
  Eigen::Vector2d position{Eigen::Vector2d::Zero()};
  rclcpp::Time stamp{};
};

class WorldModelDataProvider
{
public:
  explicit WorldModelDataProvider(rclcpp::Node & node);

  ~WorldModelDataProvider();

  auto on_udp_timer() -> void;

  crane_msgs::msg::WorldModel getMsg();

  [[nodiscard]] auto available() const -> bool
  {
    bool has_data = has_vision_updated_ || has_tracked_frame_updated_;
    bool has_field = geometry_initialized || (game_data.field_w > 0.0 && game_data.field_h > 0.0);
    return has_data && has_field;
  }

  auto setRobotIDsMask(const std::vector<uint8_t> & ids) -> void { robot_ids_mask = ids; }

  auto setAreaMask(const Box & area) -> void { area_mask = area; }

  auto setVisualizationCallbacks(
    std::function<void(const robocup_ssl::SSL_GeometryData &, bool)> geometry_callback,
    std::function<void(const robocup_ssl_msgs::msg::Referee &, double, double)> referee_callback)
    -> void;

  auto updateGeometryIfNeeded() -> void;

  // 状態確認用メソッド
  [[nodiscard]] auto isGeometryInitialized() const -> bool { return geometry_initialized; }
  [[nodiscard]] auto hasVisionUpdated() const -> bool { return has_vision_updated_; }
  [[nodiscard]] auto hasTrackedFrameUpdated() const -> bool { return has_tracked_frame_updated_; }

  // 前回の呼び出しの後に届いたトラッカーの送信元の記録を取り出す
  [[nodiscard]] auto takeTrackerSources() -> std::vector<crane_msgs::msg::TrackerSourceStatus>
  {
    return tracker_source_recorder_.take();
  }

  // Vision処理関連メソッド
  [[nodiscard]] auto getBallInfo() const -> const crane_msgs::msg::BallInfo & { return ball_info_; }
  [[nodiscard]] auto getRobotInfo(int team_index) const
    -> const std::vector<crane_msgs::msg::RobotInfo> &
  {
    return robot_info_[team_index];
  }
  [[nodiscard]] auto field_geometry() const -> const FieldGeometry & { return field_geometry_; }
  [[nodiscard]] auto getLastVisionTCapture() const -> double { return last_t_capture_; }
  [[nodiscard]] auto getLastVisionTSent() const -> double { return last_t_sent_; }
  auto setOurTeamColor(TeamColor color) -> void { our_team_color_ = color; }

  /// 味方ロボットのボールセンサ反応を通知する（フォールバック推定に使用）
  auto setBallSensorHint(uint32_t robot_id, Eigen::Vector2d pos, rclcpp::Time stamp) -> void
  {
    // 複数台反応している場合は最新のものを採用（同時刻なら robot_id 小さい方を優先）
    if (
      !ball_sensor_hint_ || stamp > ball_sensor_hint_->stamp ||
      (stamp == ball_sensor_hint_->stamp && robot_id < ball_sensor_hint_->robot_id)) {
      ball_sensor_hint_ = BallSensorHint{robot_id, pos, stamp};
    }
  }

  [[nodiscard]] auto getLatestPlaySituation() const -> const crane_msgs::msg::PlaySituation &
  {
    return latest_play_situation;
  }

private:
  rclcpp::Node & node;

  std::function<void(const robocup_ssl::SSL_GeometryData &, bool)> geometry_visualization_callback_;
  std::function<void(const robocup_ssl_msgs::msg::Referee &, double, double)>
    referee_visualization_callback_;

  // 設定
  ProcessorConfig config_;
  TeamColor our_team_color_;

  // ネットワーク通信
  crane::AsioContext asio_ctx_;
  std::unique_ptr<crane::AsyncUdpReceiver> multicast_receiver_;

  // asioスレッドからROS2スレッドへの安全な受け渡し用バッファ
  struct TimedPacket
  {
    std::string data;
    std::chrono::steady_clock::time_point recv_time;
  };
  std::mutex recv_mutex_;
  std::vector<TimedPacket> pending_vision_packets_;
  std::vector<TimedPacket> pending_tracker_packets_;
  // ROS スレッドだけで扱う。選択された送信元の UUID と名前を固定する。
  // tracker_source_stale_timeout_sec 途絶えたら選び直す。
  std::optional<std::pair<std::string, std::string>> active_tracker_source_;
  std::chrono::steady_clock::time_point last_accepted_tracker_steady_{};
  double tracker_source_stale_timeout_sec_ = 2.0;
  auto acceptsTracker(const robocup_ssl::TrackerWrapperPacket & packet) -> bool;
  TrackerSourceRecorder tracker_source_recorder_;

  // 直近処理したTrackerフレームのUDP受信時刻・パース完了時刻（DelayCheckpoints用、steady_clock基準）
  std::chrono::steady_clock::time_point last_tracker_udp_recv_steady_{};
  std::chrono::steady_clock::time_point last_tracker_parsed_steady_{};
  bool has_tracker_delay_checkpoint_{false};

  // データ状態
  crane_msgs::msg::BallInfo ball_info_;
  // 実機試験用の仮想ボール。virtual_ball_enabled のときだけ購読し、実ボールの代わりに配る
  VirtualBall virtual_ball_;
  rclcpp::Subscription<crane_msgs::msg::BallInfo>::SharedPtr sub_virtual_ball_;
  std::vector<crane_msgs::msg::RobotInfo> robot_info_[2];  // [our_team, their_team]
  FieldGeometry field_geometry_;
  bool has_vision_updated_;
  int feedback_stale_timeout_ms_{100};
  double robot_vision_hold_sec_{0.15};
  // 味方機が生 Vision でこの秒数を超えて検出されなければ、トラッカーの位置を採用せず、
  // 最後に観測した位置と時刻に戻す。0 以下で無効（既定）。
  double robot_observation_max_age_sec_{0.0};
  // 4WS（Atlas）でビジョンが robot_vision_hold_sec_ を超えて途切れたとき、feedback の odom 位置で
  // 利用可能のままにする上限 [s]。0 以下で無効（既定）。
  double robot_odom_fallback_sec_{0.0};
  // 代用開始時に、odom と最後の正常なビジョン位置の距離がこの値 [m] を超えるなら代用しない。
  // 0 以下で検証なし（既定）。
  double robot_odom_fallback_max_jump_m_{0.0};
  // odom 代用中のロボット（味方のみ）。切替・復帰のログと、復帰時の位置の飛びの算出に使う。
  struct OdomFallbackState
  {
    bool active = false;
    double last_x = 0.0;
    double last_y = 0.0;
  };
  std::array<OdomFallbackState, 20> odom_fallback_state_{};

  // トラッカーの等速外挿の検知（味方 4WS のみ）。tracker_stale_frames_ が 0 以下で無効（既定）。
  int tracker_stale_frames_{0};
  // フレーム時刻の間隔がこの秒数以上空いた最初のフレームで速度が同一なら外挿とみなす。
  // 0 以下で無効。
  double tracker_stale_gap_sec_{0.0};
  double tracker_stale_min_speed_{0.3};
  std::array<TrackerStaleDetector, 20> tracker_stale_detectors_{};
  // 遅れて届いた古いトラッカーフレームの棄却（既定は無効）。
  TrackerFrameGate tracker_frame_gate_{};
  // feedback から分かった味方の機体種別（4WS か）。processTrackedFrame は feedback を持たないため
  // 最後に受信した値を覚えておく。未受信は 4WS でないものとして扱う。
  std::array<bool, 20> our_robot_is_4ws_{};

  // エラー継続時間を算出するためのトラッキング用構造体
  struct ErrorTracker
  {
    bool active = false;
    uint16_t id = 0;
    uint16_t info = 0;
    rclcpp::Time start{};  // 現在のエラー(id, info)が開始した時刻
  };
  std::vector<ErrorTracker> error_tracker_[2];  // [our_team, their_team]

  // 最新のSSL_DetectionFrame（detection_frame生成用）
  mutable robocup_ssl::SSL_DetectionFrame latest_ssl_detection_frame_;
  mutable bool has_latest_detection_frame_;

  // タイムスタンプ
  double last_t_capture_;
  double last_t_sent_;
  rclcpp::Time last_prediction_time_;
  rclcpp::Time last_vision_recv_time_;
  rclcpp::Time last_tracker_recv_time_;

  static constexpr size_t MAX_ROBOT_COUNT = 20;

  // 生 Vision から求めた機体ごとの観測の鮮度。添字は Color（BLUE, YELLOW）と機体番号
  std::array<std::array<RobotObservationFreshness, MAX_ROBOT_COUNT>, 2> robot_observations_{};

  // ボール状態管理（Vision/Tracker分離）
  VisionBallState vision_ball_state_;
  TrackerBallState tracker_ball_state_;

  // Vision/Tracker のボール検出がこの時間途切れたら未検出とする
  static constexpr double BALL_DETECTION_TIMEOUT_SEC = 0.1;
  // Vision 差分速度の上限（SSL のキック最高速）。これを超える値はノイズ・誤検出とみなして縮める
  static constexpr double MAX_VISION_BALL_SPEED = 6.5;  // m/s
  // Tracker 未検出時のボール速度（Vision の連続観測の差分）
  VisionBallVelocityEstimator vision_ball_velocity_estimator_{
    BALL_DETECTION_TIMEOUT_SEC, MAX_VISION_BALL_SPEED};

  // フォールバック推定用
  Eigen::Vector3d last_known_ball_position_{Eigen::Vector3d::Zero()};
  rclcpp::Time last_known_ball_stamp_{};
  bool last_known_ball_valid_{false};
  std::optional<uint32_t> last_known_ball_camera_id_;
  std::optional<BallSensorHint> ball_sensor_hint_;
  std::map<uint32_t, Eigen::Vector3d> camera_positions_;  // camera_id → world position (m)

  rclcpp::TimerBase::SharedPtr udp_timer;
  rclcpp::TimerBase::SharedPtr status_check_timer_;

  enum class Color { BLUE, YELLOW };

  struct GameData
  {
    std::string team_name;

    Color our_color;

    Color their_color;

    int our_goalie_id;

    int their_goalie_id;

    int our_max_allowed_bots;

    int their_max_allowed_bots;

    double field_w;

    double field_h;

    double goal_w;

    double goal_h;

    double penalty_area_w;

    double penalty_area_h;
  } game_data;

  bool on_positive_half = false;

  bool is_emplace_positive_side;

  rclcpp::Time last_ball_detect_time;

  rclcpp::Subscription<crane_msgs::msg::PlaySituation>::SharedPtr sub_play_situation;

  crane_msgs::msg::PlaySituation latest_play_situation;

  rclcpp::Subscription<crane_msgs::msg::RobotFeedbackArray>::SharedPtr sub_robot_feedback;

  crane_msgs::msg::RobotFeedbackArray robot_feedback;

  rclcpp::Subscription<robocup_ssl_msgs::msg::Referee>::SharedPtr sub_referee;

  rclcpp::Subscription<crane_msgs::msg::PracticeMode>::SharedPtr sub_practice_mode;
  crane_msgs::msg::PracticeMode latest_practice_mode;

  robocup_ssl_msgs::msg::TrackedFrame latest_tracked_frame;
  bool has_tracked_frame_updated_;

  // Tracker UDP receiver
  std::unique_ptr<crane::AsyncUdpReceiver> tracker_receiver_;

  // Whether to use UDP detection (legacy Vision) for ball/robots
  bool use_udp_detection_ = false;

  // Helper: convert Tracker protobuf to ROS msg
  auto parseTrackedFrameFromWrapper(const robocup_ssl::TrackerWrapperPacket & wrapper_packet)
    -> robocup_ssl_msgs::msg::TrackedFrame;

  std::vector<uint8_t> robot_ids_mask;

  Box area_mask;

  bool geometry_initialized = false;

  // 設定ファイル(field_geometry_div_*.yaml)で暫定初期化したか。
  // この値はvision geometry受信までのブートストラップにすぎず、実行時の権威ではない。
  bool geometry_from_config_ = false;

  // vision geometryを一度でも受信したか。
  // 偽のまま試合が進むと、設定ファイルの推測値でcraneが判断し続けることになる。
  bool vision_geometry_received_ = false;

  auto processDetectionFrame(const robocup_ssl::SSL_DetectionFrame & detection) -> bool;
  auto processGeometryData(const robocup_ssl::SSL_GeometryData & geometry) -> bool;
  auto convertFieldGeometry(const robocup_ssl::SSL_GeometryData & ssl_geometry) -> void;
  auto loadFieldGeometryFromConfig(const std::string & config_path) -> bool;
  auto reportError(const std::string & error_message) -> void;

  // ビジョンが途切れた味方 4WS ロボットの位置を feedback の odom で代用する
  // （robot_odom_fallback_sec_ > 0 のときのみ）。
  auto applyOdomFallback(
    crane_msgs::msg::RobotInfo & robot, const crane_msgs::msg::RobotFeedback & feedback,
    double feedback_age_ms, const rclcpp::Time & now) -> void;
  // ビジョンの保持時間を超えたロボットを利用不可にする。tracker のパケットが来ない間も
  // world_model の publish 周期で評価するために、processTrackedFrame とは別に呼ぶ。
  auto applyVisionHold(crane_msgs::msg::RobotInfo & robot, const rclcpp::Time & now) const -> void;
  // feedback が来なくなったとき、代用中ならログを出して代用状態を解除する。
  auto endOdomFallbackIfActive(const crane_msgs::msg::RobotInfo & robot) -> void;

  auto mergeRobotInfo(
    const crane_msgs::msg::RobotInfo & vision_robot,
    const crane_msgs::msg::RobotInfo & feedback_robot) -> crane_msgs::msg::RobotInfo;

  // ボール状態更新メソッド（Vision/Tracker分離）
  auto updateVisionBallState(
    const robocup_ssl::SSL_DetectionBall & ssl_ball,
    const robocup_ssl::SSL_DetectionFrame & detection) -> void;
  auto updateTrackerBallState(const robocup_ssl_msgs::msg::TrackedBall & tracked_ball) -> void;
  auto integrateBallInfo() -> void;
  auto estimateFallbackBall(const rclcpp::Time & now) -> void;

  // 半面練習モード: 自陣ゴールに最も近いボールのインデックスを返す
  template <typename BallContainer, typename PosExtractor>
  auto selectClosestBallToOurGoal(const BallContainer & balls, PosExtractor pos_fn) const -> size_t
  {
    if (balls.size() <= 1) return 0;
    const double our_goal_x = on_positive_half ? game_data.field_w / 2.0 : -game_data.field_w / 2.0;
    size_t best = 0;
    double best_dist = std::numeric_limits<double>::max();
    for (size_t i = 0; i < static_cast<size_t>(balls.size()); ++i) {
      auto [bx, by] = pos_fn(balls[static_cast<int>(i)]);
      double dist = std::hypot(bx - our_goal_x, by);
      if (dist < best_dist) {
        best_dist = dist;
        best = i;
      }
    }
    return best;
  }

  // TrackedFrame処理関連メソッド
  // recv_steady: パケットの UDP 受信時刻。タイマー周期での遅延を遅れの評価に含めないために使う。
  auto processTrackedFrame(
    const robocup_ssl_msgs::msg::TrackedFrame & tracked_frame,
    std::chrono::steady_clock::time_point recv_steady) -> void;
  auto convertTrackedRobot(const robocup_ssl_msgs::msg::TrackedRobot & tracked_robot)
    -> crane_msgs::msg::RobotInfo;
  // トラッカーの外挿を検知したロボットの位置・時刻を、外挿の始まりのものに据え置く
  // （tracker_stale_frames_ > 0 の味方 4WS のみ）。
  auto applyTrackerStaleHold(
    crane_msgs::msg::RobotInfo & robot, const robocup_ssl_msgs::msg::TrackedFrame & tracked_frame,
    const robocup_ssl_msgs::msg::TrackedRobot & tracked_robot, const rclcpp::Time & now) -> void;
  auto applyObservationHold(
    crane_msgs::msg::RobotInfo & robot, const RobotObservationFreshness & observation,
    const rclcpp::Time & now) -> void;
  // 位置・速度・時刻を good の組に戻す。保持時間を超えていれば利用不可にする
  auto holdRobot(
    crane_msgs::msg::RobotInfo & robot, const TrackedRobotSample & good,
    const rclcpp::Time & now) const -> void;
  auto updateRobotObservations(
    const robocup_ssl::SSL_DetectionFrame & detection,
    std::chrono::steady_clock::time_point received) -> void;
};
}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__WORLD_MODEL_DATA_PROVIDER_HPP_
