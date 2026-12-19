// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SENDER__ATLAS_PAD_POLAR_HPP_
#define CRANE_SENDER__ATLAS_PAD_POLAR_HPP_

// Atlas（4WS）のネットワーク手動操作（PAD_POLAR 付き Mode 3）で crane の極座標速度指令を送るための
// 機体ごとの状態機械。ROS に依存しないので、状態遷移と座標変換を単体でテストできる。
//
// 仕様の正本:
//   specs common/control_packet.md「Atlasの極座標手動操作」
//   specs common/safety_stop.md「Atlasの極座標手動操作」
//   specs common/drive_status.md（駆動状態の値）
//
// 重要な前提:
//   - PAD_POLAR は仕様上「手動操作」用で、通常の AI 指令では 0 にする。AI 用の駆動許可（0x80）は
//     現行の Atlas Main が出さない。この経路は、明示的に有効にした機体だけの
//     ベンチ試験用の流用である。
//   - 速度と方位は、駆動許可時の機体前方を +X とする床座標で渡す。Vision による補正は反映されない。
//     crane のフィールド座標の指令は yaw0（許可時の機体向き）を引いて変換する。
//   - 準備は STOP_EMERGENCY 付きの指令から始める。非停止指令に移ってよいのは、駆動状態が
//     「準備完了（1）」になってからである。

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>

namespace crane::atlas_pad_polar
{

// specs common/drive_status.md の byte 6（RobotFeedback.msg の DRIVE_STATE_* と同じ値）
constexpr uint8_t DRIVE_STATE_MANUAL_READY = 1;
constexpr uint8_t DRIVE_STATE_MANUAL_ACTIVE = 2;

// specs common/control_packet.md「Atlasの極座標手動操作」の受理範囲。範囲外の値は指令ごと拒否される
constexpr float LINEAR_VELOCITY_LIMIT_MIN = 0.01f;  // [m/s]
constexpr float LINEAR_VELOCITY_LIMIT_MAX = 5.0f;
constexpr float ACCELERATION_LIMIT_MIN = 0.1f;  // [m/s^2]
constexpr float ACCELERATION_LIMIT_MAX = 20.0f;
constexpr float ANGULAR_VELOCITY_LIMIT_MIN = 0.1f;  // [rad/s]
constexpr float ANGULAR_VELOCITY_LIMIT_MAX = 10.0f;

// 指令の更新がこれを超えて途切れたら、準備からやり直す。Main は 100 ms の途絶で停止を要求する
constexpr double COMMAND_GAP_RESET_S = 0.15;
// 非停止指令（速度 0）を送ってから駆動状態が「操作中」にならないときに、準備へ戻す時間
constexpr double ENABLING_TIMEOUT_S = 0.5;
// 操作中に、駆動状態の通知が一瞬だけ無効になっても、準備（停止）へ戻さない猶予。
// 通知は周期番号・指令エコーの照合が1周期外れるだけで無効になる（実測で約10 ms）。ここで即座に
// STOP_EMERGENCY を送ると、Main の状態が正常でも、自分の停止指令で待機に落ちてしまう。
// Main が本当に待機などへ移った場合は、有効な状態通知で分かるので、猶予なしで準備へ戻す。
constexpr double ACTIVE_STATUS_INVALID_GRACE_S = 0.1;

enum class Phase : uint8_t {
  kOff = 0,       // この機体では使わない（通常の送信経路）
  kPrepare = 1,   // STOP_EMERGENCY 付きの準備指令
  kEnabling = 2,  // 非停止・速度 0。yaw0 を記録し、駆動状態が操作中になるのを待つ
  kActive = 3,    // 非停止。速度・方位を yaw0 基準に変換して送る
};

struct Feedback
{
  // 4WS（Atlas）と判別できているか。不明・Orion は false
  bool is_atlas = false;
  // 駆動状態通知が照合済みで新しいか（RobotFeedback.drive_status_valid）
  bool drive_status_valid = false;
  uint8_t drive_state = 0;
};

struct Input
{
  // 設定でこの機体を PAD_POLAR 経路の対象にしているか
  bool enabled = false;
  Feedback feedback;
  double now_s = 0.0;

  // 上位の指令。速度はフィールド座標の極座標（r [m/s]、theta [rad]）
  bool velocity_mode = false;  // false（位置指令など）は速度に変換できないので停止する
  bool stop_requested = false;
  float velocity_r = 0.0f;
  float velocity_theta = 0.0f;
  float target_theta = 0.0f;  // フィールド座標の目標方位
  float linear_velocity_limit = 0.0f;
  float acceleration_limit = 0.0f;
  float angular_velocity_limit = 0.0f;

  // Vision の機体向き（フィールド座標、反時計回り正）。yaw0 の記録に使う
  bool yaw_valid = false;
  float yaw = 0.0f;
};

struct Output
{
  Phase phase = Phase::kOff;
  // false のときは、他のフィールドを使わず通常の送信経路をそのまま使う
  bool use_pad_polar = false;
  bool stop_emergency = false;
  float velocity_r = 0.0f;
  float velocity_theta = 0.0f;  // 床座標（駆動許可時の前方が +X）
  float target_theta = 0.0f;    // 床座標
  float linear_velocity_limit = LINEAR_VELOCITY_LIMIT_MIN;
  float acceleration_limit = ACCELERATION_LIMIT_MIN;
  float angular_velocity_limit = ANGULAR_VELOCITY_LIMIT_MIN;
  float yaw0 = 0.0f;
};

inline auto wrapAngle(float angle) -> float
{
  constexpr float pi = std::numbers::pi_v<float>;
  if (!std::isfinite(angle)) {
    return 0.0f;
  }
  angle = std::fmod(angle + pi, 2.0f * pi);
  if (angle < 0.0f) {
    angle += 2.0f * pi;
  }
  return angle - pi;
}

// 非有限値は下限へ倒す（上限へ倒すと、範囲外の入力で最大の上限を送ってしまう）
inline auto clampLimit(float value, float min_value, float max_value) -> float
{
  if (!std::isfinite(value)) {
    return min_value;
  }
  return std::clamp(value, min_value, max_value);
}

class Controller
{
public:
  [[nodiscard]] auto update(const Input & in) -> Output
  {
    Output out;
    const bool eligible = in.enabled && in.feedback.is_atlas;
    if (!eligible) {
      reset();
      return out;  // kOff
    }

    out.use_pad_polar = true;
    out.linear_velocity_limit =
      clampLimit(in.linear_velocity_limit, LINEAR_VELOCITY_LIMIT_MIN, LINEAR_VELOCITY_LIMIT_MAX);
    out.acceleration_limit =
      clampLimit(in.acceleration_limit, ACCELERATION_LIMIT_MIN, ACCELERATION_LIMIT_MAX);
    out.angular_velocity_limit =
      clampLimit(in.angular_velocity_limit, ANGULAR_VELOCITY_LIMIT_MIN, ANGULAR_VELOCITY_LIMIT_MAX);

    // 指令の更新が途切れたら、Main 側も停止要求を出しているはずなので、準備からやり直す
    if (has_last_update_ && in.now_s - last_update_s_ > COMMAND_GAP_RESET_S) {
      phase_ = Phase::kPrepare;
    }
    has_last_update_ = true;
    last_update_s_ = in.now_s;

    const bool finite_command = std::isfinite(in.velocity_r) && std::isfinite(in.velocity_theta) &&
                                std::isfinite(in.target_theta);
    const bool go = in.velocity_mode && !in.stop_requested && finite_command;
    const auto & fb = in.feedback;
    const bool ready = fb.drive_status_valid && fb.drive_state == DRIVE_STATE_MANUAL_READY;
    const bool active = fb.drive_status_valid && fb.drive_state == DRIVE_STATE_MANUAL_ACTIVE;

    if (phase_ == Phase::kOff) {
      phase_ = Phase::kPrepare;
    }

    if (!go) {
      // 停止要求・速度に変換できない指令・非有限値では、駆動を止めて準備からやり直す
      phase_ = Phase::kPrepare;
    }
    if (phase_ != Phase::kActive) {
      status_invalid_since_s_ = -1.0;
    }
    if (go) {
      switch (phase_) {
        case Phase::kPrepare:
          if (ready && in.yaw_valid && std::isfinite(in.yaw)) {
            // 非停止・速度 0 へ。この瞬間の機体向きを、床座標の基準にする（機体は停止中）
            yaw0_ = in.yaw;
            enabling_since_s_ = in.now_s;
            phase_ = Phase::kEnabling;
          }
          break;
        case Phase::kEnabling:
          if (active) {
            phase_ = Phase::kActive;
          } else if (!ready || in.now_s - enabling_since_s_ > ENABLING_TIMEOUT_S) {
            phase_ = Phase::kPrepare;
          }
          break;
        case Phase::kActive:
          if (active) {
            status_invalid_since_s_ = -1.0;
          } else if (!fb.drive_status_valid) {
            // 通知の一時的な無効は猶予する。続くときだけ準備へ戻す（通信途絶などの安全側）
            if (status_invalid_since_s_ < 0.0) {
              status_invalid_since_s_ = in.now_s;
            }
            if (in.now_s - status_invalid_since_s_ > ACTIVE_STATUS_INVALID_GRACE_S) {
              phase_ = Phase::kPrepare;
            }
          } else {
            phase_ = Phase::kPrepare;  // 有効な通知で、操作中でないと分かった
          }
          break;
        case Phase::kOff:
          break;
      }
    }

    out.phase = phase_;
    out.yaw0 = yaw0_;
    switch (phase_) {
      case Phase::kPrepare:
      case Phase::kOff:
        out.stop_emergency = true;
        break;
      case Phase::kEnabling:
        out.stop_emergency = false;  // 速度 0 のまま非停止にして、操作中へ進ませる
        break;
      case Phase::kActive:
        out.stop_emergency = false;
        out.velocity_r = std::clamp(in.velocity_r, 0.0f, out.linear_velocity_limit);
        out.velocity_theta = wrapAngle(in.velocity_theta - yaw0_);
        out.target_theta = wrapAngle(in.target_theta - yaw0_);
        break;
    }
    return out;
  }

  void reset()
  {
    phase_ = Phase::kOff;
    has_last_update_ = false;
  }

  [[nodiscard]] auto phase() const -> Phase { return phase_; }

private:
  Phase phase_ = Phase::kOff;
  bool has_last_update_ = false;
  double last_update_s_ = 0.0;
  double enabling_since_s_ = 0.0;
  double status_invalid_since_s_ = -1.0;  // 操作中に通知が無効になり始めた時刻
  float yaw0_ = 0.0f;
};

}  // namespace crane::atlas_pad_polar

#endif  // CRANE_SENDER__ATLAS_PAD_POLAR_HPP_
