// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_WORLD_MODEL_PUBLISHER__TRACKER_FRAME_GATE_HPP_
#define CRANE_WORLD_MODEL_PUBLISHER__TRACKER_FRAME_GATE_HPP_

// 遅れて届いた古いトラッカーフレームを棄却する、フレーム単位の純粋な判定。ROS に依存しない。
//
// 背景: ER-Force のプロセスが数秒止まると、再開後の最初のフレームは止まる前の古い状態で
// 出てくる。フレーム時刻は止まる前（78.7 s）なのに受信は 3.97 s 後（82.7 s）、のように。
// crane は受信時刻を観測時刻として扱うため、実位置から 0.37 m 離れた位置を「いま」の位置として
// 採用し、計画と odom の起点が狂った。さらに、ER-Force は止まった直後のフレームを 0.13 s 遅れ程度の
// 小さな遅れで出すが、位置は古いままのことがある（再開直後の型）。
//
// 判定は 2 つ（どちらも既定は無効）。
//  (1) 遅れ型: 遅れ = 受信時刻 − フレーム時刻 が max_frame_age_sec を超えたフレームを棄却する。
//  (2) 再開型: 直前のパケットの受信から resume_gap_sec 以上空いたあとの最初の
//      resume_hold_frames 個の新規フレームを棄却して、位置が落ち着くのを待つ。
// 位置の飛び（速度 × 経過時間で説明できない距離）による判定はしない。再開直後の古い位置は
// フレームの途絶と同時に起きるため (2) で足りる。飛びの閾値は最大速度・加速度・追跡の質に
// 依存して誤検知を招きやすい。
//
// 時計の前提: フレーム時刻は unix 秒（double）。ER-Force は送信時の現在時刻（外挿済み）、
// Duck は撮影時刻を付ける。受信時刻も unix 秒（wall clock）で渡すこと。別マシンのトラッカーで
// 時計がずれていると、遅れが恒常的に正または負になる。ずれが閾値に近い環境では
// max_frame_age_sec を有効にしないこと（負の遅れは棄却しないが、呼び出し側で警告できるよう
// age_sec に残す）。同一フレームの重複パケット（ER-Force は約 8 個）は、最初の判定を引き継ぐ。

#include <cstdint>

namespace crane
{
struct TrackerFrameGateConfig
{
  // 遅れ（受信時刻 − フレーム時刻）がこの秒数を超えたフレームを棄却する。
  // 0 以下で無効。目安 0.3〜0.5。
  double max_frame_age_sec{0.0};
  // 直前のパケットからこの秒数以上空いたら「再開」とみなす。0 以下で無効。目安 0.5。
  double resume_gap_sec{0.0};
  // 再開とみなしたあと、棄却する新規フレーム数（再開の最初のフレームを含む）。
  // 0 以下で無効。目安 3〜5。
  int resume_hold_frames{0};

  [[nodiscard]] auto enabled() const -> bool
  {
    return max_frame_age_sec > 0.0 || (resume_gap_sec > 0.0 && resume_hold_frames > 0);
  }
};

struct TrackerFrameSample
{
  // frame_number / timestamp のどちらも持たないときは false（重複の判定に使わない）。
  bool has_frame_id{false};
  uint32_t frame_number{0};
  // フレーム時刻 [unix 秒]。0 以下は未設定として扱い、遅れを評価しない。
  double frame_timestamp{0.0};
  // 受信時刻 [unix ns]。
  int64_t recv_time_ns{0};
};

enum class TrackerFrameReject { NONE, TOO_OLD, RESUME };

struct TrackerFrameDecision
{
  bool reject{false};
  TrackerFrameReject reason{TrackerFrameReject::NONE};
  // 遅れ [s]。フレーム時刻が未設定のとき 0（has_age は false）。負は未来のフレーム時刻。
  double age_sec{0.0};
  bool has_age{false};
  // 直前のパケットからの受信間隔 [s]（最初は 0）。
  double gap_sec{0.0};
  // 同一フレームの重複パケットか。
  bool duplicate{false};
};

class TrackerFrameGate
{
public:
  TrackerFrameGate() = default;
  explicit TrackerFrameGate(const TrackerFrameGateConfig & config) : config_(config) {}

  auto setConfig(const TrackerFrameGateConfig & config) -> void { config_ = config; }
  auto reset() -> void { *this = TrackerFrameGate(config_); }

  auto update(const TrackerFrameSample & s) -> TrackerFrameDecision
  {
    TrackerFrameDecision d;
    if (!config_.enabled()) return d;  // 無効: 何もしない

    if (has_last_) d.gap_sec = static_cast<double>(s.recv_time_ns - last_recv_ns_) * 1e-9;
    const bool had_last = has_last_;
    last_recv_ns_ = s.recv_time_ns;
    has_last_ = true;

    // 同一フレームの重複は最初の判定を引き継ぐ（フレーム全体で一貫させる）。
    if (
      had_last && s.has_frame_id && last_has_frame_id_ && s.frame_number == last_frame_number_ &&
      s.frame_timestamp == last_frame_timestamp_) {
      d = last_decision_;
      d.duplicate = true;
      return d;
    }
    last_has_frame_id_ = s.has_frame_id;
    last_frame_number_ = s.frame_number;
    last_frame_timestamp_ = s.frame_timestamp;

    // 再開型: 長い途絶のあと、最初の N 個の新規フレームを保留する。
    if (
      had_last && config_.resume_gap_sec > 0.0 && config_.resume_hold_frames > 0 &&
      d.gap_sec >= config_.resume_gap_sec) {
      hold_left_ = config_.resume_hold_frames;
    }
    bool resume_reject = false;
    if (hold_left_ > 0) {
      --hold_left_;
      resume_reject = true;
    }

    // 遅れ型。
    if (s.frame_timestamp > 0.0) {
      d.has_age = true;
      d.age_sec = static_cast<double>(s.recv_time_ns) * 1e-9 - s.frame_timestamp;
    }
    const bool too_old =
      config_.max_frame_age_sec > 0.0 && d.has_age && d.age_sec > config_.max_frame_age_sec;

    if (too_old) {
      d.reject = true;
      d.reason = TrackerFrameReject::TOO_OLD;
    } else if (resume_reject) {
      d.reject = true;
      d.reason = TrackerFrameReject::RESUME;
    }
    last_decision_ = d;
    return d;
  }

private:
  TrackerFrameGateConfig config_;
  bool has_last_{false};
  int64_t last_recv_ns_{0};
  bool last_has_frame_id_{false};
  uint32_t last_frame_number_{0};
  double last_frame_timestamp_{0.0};
  int hold_left_{0};
  TrackerFrameDecision last_decision_{};
};
}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__TRACKER_FRAME_GATE_HPP_
