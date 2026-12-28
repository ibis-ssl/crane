// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

/// mcap埋め込みメッセージ定義を使った動的デシリアライズのためのプレーンC++構造体。
/// ROSメッセージヘッダに依存しないため、定義が変わった古いrosbagも読み込める。

namespace crane::bag
{

// ─── 幾何プリミティブ ─────────────────────────────────────────────────────────

struct Point2D
{
  double x = 0, y = 0;
};

struct Point3D
{
  double x = 0, y = 0, z = 0;
};

struct Pose2D
{
  double x = 0, y = 0, theta = 0;
};

// ─── WorldModel ───────────────────────────────────────────────────────────────

struct BallInfo
{
  Point3D position;
  Point2D velocity;
};

/// ボールの平面の速さ [m/s]
inline double ball_speed(const BallInfo & ball)
{
  return std::sqrt(ball.velocity.x * ball.velocity.x + ball.velocity.y * ball.velocity.y);
}

struct RobotInfo
{
  uint8_t id = 0;
  Pose2D pose;
  Point2D velocity;
  bool available_vision = false;
  /// ball_contact/last_contacted_time [ns]（WorldModel header と同一クロック）
  int64_t ball_contact_last_ns = 0;
};

/// WorldModel.game_analysis.ongoing_kick[<=1] の抜粋（パス解析用）
struct OngoingKickInfo
{
  bool present = false;
  int32_t kicker_id = -1;
  bool is_kicker_friend = false;
  Point2D origin;
  double direction = 0.0;
};

struct FieldInfo
{
  double x = 0, y = 0;  // フィールド寸法 [m]
};

struct WorldModel
{
  BallInfo ball_info;
  FieldInfo field_info;
  /// goal_size.y がゴール幅 [m]（goal_size.x は奥行き）
  FieldInfo goal_size;
  bool is_yellow = false;
  /// 自陣が +x 側かどうか。ゴール判定の自陣/敵陣を決めるのに要る
  bool on_positive_half = false;
  std::vector<RobotInfo> robot_info_ours;
  std::vector<RobotInfo> robot_info_theirs;
  /// header/stamp [ns]。ball_contact_last_ns との比較に使う（同一クロック保証）
  int64_t header_stamp_ns = 0;
  // ─ 内包 game_analysis の抜粋（パス解析用。欄が無いbagでは既定値）─
  int32_t pass_target_id = -1;                ///< /pass_plan を配信する前の bag だけにある
  int32_t recommended_pass_receiver_id = -1;  ///< 古い bag だけにある
  OngoingKickInfo ongoing_kick;
};

/// ゴールマウスの半幅 [m]。goal_size が未記録の古い bag では 0.5 m にフォールバックする
inline double goal_half_width(const WorldModel & wm)
{
  return wm.goal_size.y > 0.0 ? wm.goal_size.y / 2.0 : 0.5;
}

// ─── PlaySituation ────────────────────────────────────────────────────────────

struct PlaySituation
{
  std::string command_name;
  std::string reason_text;
};

// ─── RobotCommands ────────────────────────────────────────────────────────────

struct NamedString
{
  std::string name;
  std::string value;
};

struct PositionTarget
{
  float target_x = 0, target_y = 0;
  float terminal_velocity_x = 0, terminal_velocity_y = 0;
};

struct PolarVelocityTarget
{
  float target_velocity_r = 0, target_velocity_theta = 0;
};

struct RobotCommand
{
  uint8_t robot_id = 0;
  float kick_power = 0;
  float dribble_power = 0;
  bool stop_flag = false;
  bool chip_enable = false;
  /// RobotCommand.msg の control_mode（1=POSITION_TARGET, 2=SIMPLE_VELOCITY, 3=POLAR_VELOCITY）
  uint8_t control_mode = 0;
  /// 指令生成時に crane が見ていた機体の位置・速度。指令と実挙動の突き合わせに使う
  Pose2D current_pose;
  Pose2D current_velocity;
  std::string planner_name;
  std::vector<NamedString> planning_factors;
  std::vector<PositionTarget> position_target_mode;
  std::vector<PolarVelocityTarget> polar_velocity_target_mode;
};

struct RobotCommands
{
  std::vector<RobotCommand> robot_commands;
};

// ─── GameAnalysis ─────────────────────────────────────────────────────────────

struct GameAnalysis
{
  int32_t recommended_attacker_id = 0;
  float attacker_suitability_score = 0;
  int32_t pass_target_id = -1;  ///< /pass_plan を配信する前の bag だけにある
};

// ─── PassPlan ─────────────────────────────────────────────────────────────────

struct PassPlan
{
  // PassPlan.msg の STATE_* と同じ値
  static constexpr uint8_t STATE_COMMITTED = 1;
  static constexpr uint8_t STATE_KICKED = 2;

  uint32_t plan_id = 0;
  uint8_t state = 0;
  int32_t kicker_id = -1;
  int32_t receiver_id = -1;
};

// ─── RobotSelectResults ───────────────────────────────────────────────────────

struct SelectResult
{
  std::string name;
  std::vector<uint8_t> selected_robots;
};

struct RobotSelectResults
{
  std::vector<SelectResult> results;
};

// ─── KickPredictionTrace ────────────────────────────────────────────────────

/// /kick_prediction_traces（キック予実トレース）のプレーン構造体。
/// prediction_point[<=1] / actual[<=1] は has_* フラグ付きでフラット化。
struct KickPredictionTraceData
{
  int64_t reference_timestamp_ns = 0;
  uint32_t trace_id = 0;
  bool has_prediction = false;
  std::string source;
  double kick_power = 0;
  bool is_chip_kick = false;
  double predicted_ball_speed = 0;
  double predicted_stop_distance = 0;
  bool has_actual = false;
  double actual_ball_speed = 0;
  double actual_stop_distance = 0;
  double speed_error = 0;             // 実測 - 予測 [m/s]
  double speed_error_percent = 0;     // 予測比 [%]
  double distance_error = 0;          // 実測 - 予測 [m]
  double distance_error_percent = 0;  // 予測比 [%]
};

// ─── Log (rosout) ─────────────────────────────────────────────────────────────

struct LogMessage
{
  uint8_t level = 0;
  std::string name;
  std::string msg;
};

// ─── Referee ─────────────────────────────────────────────────────────────────

struct TeamInfo
{
  std::string name;
  uint32_t score = 0;
  uint32_t yellow_cards = 0;
  uint32_t red_cards = 0;
  uint32_t foul_counter = 0;
  uint32_t goalkeeper = 0;
};

/// ファウル種別ごとに必要なフィールドをフラット化して保持。
/// CDR上では全サブフィールドが存在するため、type_valueに応じて
/// 該当フィールドのみを読み取る（他フィールドはゼロ初期化）。
struct GameEventInfo
{
  int32_t type_value = 0;
  int32_t by_team_value = 0;
  uint32_t violator = 0;
  uint32_t victim = 0;
  uint32_t by_bot = 0;
  float location_x = 0, location_y = 0;
  float crash_speed = 0;
  float speed = 0;
  float duration = 0;
};

struct Referee
{
  int32_t command_value = 0;
  uint32_t command_counter = 0;
  int32_t stage_value = 0;
  TeamInfo yellow;
  TeamInfo blue;
  uint32_t has_field = 0;
  float designated_position_x = 0, designated_position_y = 0;
  int32_t next_command_value = 0;
  int32_t current_action_time_remaining = 0;
  std::vector<GameEventInfo> game_events;
};

// ─── Referee has_field ビットマスク定数 ───────────────────────────────────────
// robocup_ssl_msgs::msg::Referee と同じ値を持つ（IDLで定義）

constexpr uint32_t REFEREE_DESIGNATED_POSITION_FIELD_SET = 256;
constexpr uint32_t REFEREE_NEXT_COMMAND_FIELD_SET = 1024;

}  // namespace crane::bag
