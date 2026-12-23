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

// 操作中（駆動状態 2）で指令が出ているのに機体が動かない状態（停滞）の検出と復帰。
// 2026-12-20 の実機走行で、反転の後に、駆動状態は 2・Fault なし・指令ありのまま、全輪の電流と
// 回転数が 0 になり、指令方向を変えても数秒〜118 秒動かない状態が 5 回あった。復帰は、Main が
// 待機へ落ちて準備（停止付き指令）からやり直したときだった。そこで、この状態を検出したら
// 自分から準備（STOP_EMERGENCY）へ戻して、Main の再発進待ちを解く。
// 指令速度（制限後）がこの値以上のときだけ、停滞とみなす [m/s]
constexpr double STALL_COMMAND_SPEED_MIN = 0.3;
// 実測速度（Vision 由来）がこの値未満なら、動いていないとみなす [m/s]
constexpr double STALL_MEASURED_SPEED_MAX = 0.05;
// 上の 2 条件がこの時間続いたら復帰する。発進直後の加速と Vision の遅れ（約 0.1 s）より長くする
constexpr double STALL_DETECT_S = 0.5;
// 操作中に入ってからこの時間は数えない（入った直後は機体がまだ動き出していない）
constexpr double STALL_SETTLE_S = 0.7;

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

  // Vision 由来の実測の並進速さ [m/s]。停滞の検出に使う。無効なら検出しない
  bool measured_speed_valid = false;
  float measured_speed = 0.0f;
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
  // この周期で停滞を検出し、準備へ戻した
  bool stall_recovery = false;
  // 停滞の検出を始めてからの経過 [s]（検出中でなければ 0）
  double stall_s = 0.0;
  // 停滞から復帰した累計回数
  uint32_t stall_count = 0;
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
      stall_since_s_ = -1.0;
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
            active_since_s_ = in.now_s;
            stall_since_s_ = -1.0;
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
          if (phase_ == Phase::kActive) {
            checkStall(in, out);
          }
          break;
        case Phase::kOff:
          break;
      }
    }

    out.phase = phase_;
    out.yaw0 = yaw0_;
    out.stall_count = stall_count_;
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
        // 上限 0（以下・非有限）は「動くな」の指令。パケットの上限は仕様の下限（0 にできない）まで
        // 引き上げられるので、速度と目標方位のほうで止める
        out.velocity_r = in.linear_velocity_limit > 0.0f
                           ? std::clamp(in.velocity_r, 0.0f, out.linear_velocity_limit)
                           : 0.0f;
        out.velocity_theta = wrapAngle(in.velocity_theta - yaw0_);
        out.target_theta = resolveTargetTheta(in);
        break;
    }
    if (phase_ != Phase::kActive) {
      holding_heading_ = false;
      last_target_theta_ = 0.0f;  // yaw0 の向き
    }
    return out;
  }

  void reset()
  {
    phase_ = Phase::kOff;
    has_last_update_ = false;
    stall_since_s_ = -1.0;
  }

  [[nodiscard]] auto phase() const -> Phase { return phase_; }

private:
  // 床座標の目標方位。角速度の上限が 0 の間は、0 になった時点の機体の向きを保持する。
  // 指令の目標方位をそのまま送ると、引き上げられた上限（0.1 rad/s）で回り続ける
  auto resolveTargetTheta(const Input & in) -> float
  {
    if (in.angular_velocity_limit > 0.0f) {
      holding_heading_ = false;
      last_target_theta_ = wrapAngle(in.target_theta - yaw0_);
    } else if (!holding_heading_) {
      holding_heading_ = true;
      if (in.yaw_valid && std::isfinite(in.yaw)) {
        last_target_theta_ = wrapAngle(in.yaw - yaw0_);
      }
    }
    return last_target_theta_;
  }

  // 操作中の停滞を見る。検出したら準備へ戻す（この周期から停止付き指令を送る）
  void checkStall(const Input & in, Output & out)
  {
    const double command_speed = std::clamp(in.velocity_r, 0.0f, out.linear_velocity_limit);
    const bool measured_ok = in.measured_speed_valid && std::isfinite(in.measured_speed);
    const bool stalled =
      measured_ok && std::isfinite(in.velocity_r) && command_speed >= STALL_COMMAND_SPEED_MIN &&
      in.measured_speed < STALL_MEASURED_SPEED_MAX && in.now_s - active_since_s_ >= STALL_SETTLE_S;
    if (!stalled) {
      stall_since_s_ = -1.0;
      return;
    }
    if (stall_since_s_ < 0.0) {
      stall_since_s_ = in.now_s;
    }
    out.stall_s = in.now_s - stall_since_s_;
    if (out.stall_s > STALL_DETECT_S) {
      phase_ = Phase::kPrepare;
      stall_since_s_ = -1.0;
      ++stall_count_;
      out.stall_recovery = true;
    }
  }

  Phase phase_ = Phase::kOff;
  bool has_last_update_ = false;
  double last_update_s_ = 0.0;
  double enabling_since_s_ = 0.0;
  double status_invalid_since_s_ = -1.0;  // 操作中に通知が無効になり始めた時刻
  double active_since_s_ = 0.0;           // 操作中に入った時刻
  double stall_since_s_ = -1.0;           // 停滞の条件が揃い始めた時刻
  uint32_t stall_count_ = 0;
  float yaw0_ = 0.0f;
  bool holding_heading_ = false;    // 角速度の上限が 0 で、向きを保持している
  float last_target_theta_ = 0.0f;  // 最後に送った目標方位（床座標）
};

}  // namespace crane::atlas_pad_polar

#endif  // CRANE_SENDER__ATLAS_PAD_POLAR_HPP_
