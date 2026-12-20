// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_WORLD_MODEL_PUBLISHER__TRACKER_STALE_DETECTOR_HPP_
#define CRANE_WORLD_MODEL_PUBLISHER__TRACKER_STALE_DETECTOR_HPP_

// トラッカー（ER-Force）の「外挿中」を検知する、ロボット 1 台分の純粋な状態機械。ROS に依存しない。
//
// 背景: 検出フレームが欠落すると、トラッカーは直前の速度のまま位置を等速外挿し続け、
// タイムスタンプも更新し続ける。このため鮮度（vision.stamp の経過）では異常に気づけず、
// 速度の減速・反転で実位置から大きくずれ、検出復帰時に飛び戻る。
// 正常時の速度は検出のたびに変わるので、動いているのに速度が同一値のまま数フレーム続いたら
// 外挿とみなす。停止中は速度が自然に長く同一になるため、速度が閾値以下のときは対象外。
//
// もう 1 つの型（Duck）: 検出が 0.3 s 以上欠けたあとの最初のフレームを、生検出を採らず等速外挿
// （直前位置 + 速度 × dt）のまま 1 枚だけ出す。速度は直前フレームと同一になるが、1 フレームしか
// 続かないので上の N フレーム条件では検知できない。そこで、直前の（重複でない）フレームから
// stale_gap_sec 以上空いた最初のフレームで速度が直前フレームと同一なら、外挿とみなす。
// 間隔はフレームのタイムスタンプ（撮影時刻）の差で測る。正常なトラッカー（ER-Force の 100 Hz、
// Duck の約 40 Hz）の連続フレームは間隔が 0.01〜0.03 s なので誤検知しない。

#include <cmath>
#include <cstdint>

namespace crane
{
struct TrackerStaleConfig
{
  // 速度が同一値で連続した新規フレーム数がこの値以上で外挿とみなす。0 以下で無効。
  int stale_frames{0};
  // 直前の新規フレームから、フレーム時刻でこの秒数以上空いた最初のフレームで速度が同一なら
  // 外挿とみなす。0 以下で無効（N フレーム条件とは独立に併用できる）。目安 0.25。
  double stale_gap_sec{0.0};
  // 外挿とみなす対象の最小速度 [m/s]。繰り返される速度のノルムがこれを超えるときだけ判定する。
  double min_speed{0.3};
  // 速度が変化して外挿から復帰したあと、採用を保留する新規フレーム数
  // （復帰時は位置・向きが飛ぶため）。
  int resume_hold_frames{2};
  // この秒数より長くフレームが来なかったら、状態を捨てて判定をやり直す。
  double reset_gap_sec{0.5};

  // どちらかの外挿条件が有効か。
  [[nodiscard]] auto enabled() const -> bool { return stale_frames > 0 || stale_gap_sec > 0.0; }
};

// 1 フレーム分の入力。
struct TrackerStaleSample
{
  // トラッカーフレームの識別（frame_number / timestamp）。どちらも持たないときは false。
  bool has_frame_id{false};
  uint32_t frame_number{0};
  double frame_timestamp{0.0};
  // 受信時刻 [ns]（ROS 時計）。復帰時に「最後の正常な位置」の時刻として使う。
  int64_t recv_time_ns{0};
  double x{0.0};
  double y{0.0};
  double theta{0.0};
  double vx{0.0};
  double vy{0.0};
};

enum class TrackerStaleEvent { NONE, STARTED, RECOVERED };

struct TrackerStaleResult
{
  // true の間、この フレームの位置は採用せず last_good を使うこと。
  bool stale{false};
  TrackerStaleEvent event{TrackerStaleEvent::NONE};
  // stale のときだけ有効。速度が最後に変化した直後のフレーム（外挿の始まり）。
  TrackerStaleSample last_good{};
  // 速度が同一値で連続している新規フレーム数。
  int run_length{0};
  // 同一フレームの再受信（重複）として無視したか。
  bool duplicate{false};
  // この フレームが、フレーム間隔（stale_gap_sec 以上）と同一速度による外挿として検知されたか。
  bool gap_extrapolation{false};
  // 直前の新規フレームとのフレーム時刻の間隔 [s]（判定できないとき 0）。
  double frame_gap_sec{0.0};
};

class TrackerStaleDetector
{
public:
  TrackerStaleDetector() = default;
  explicit TrackerStaleDetector(const TrackerStaleConfig & config) : config_(config) {}

  auto setConfig(const TrackerStaleConfig & config) -> void { config_ = config; }
  auto reset() -> void { *this = TrackerStaleDetector(config_); }

  [[nodiscard]] auto isStale() const -> bool { return stale_; }

  auto update(const TrackerStaleSample & s) -> TrackerStaleResult
  {
    TrackerStaleResult result;
    if (!config_.enabled()) return result;  // 無効: 何もしない

    // 長い欠落のあとは古い状態を引き継がない。ただし、フレーム間隔による判定のための
    // 直前フレームの記録は残す（長い欠落の直後こそ外挿フレームが出やすい）。
    if (
      has_last_ &&
      static_cast<double>(s.recv_time_ns - last_recv_ns_) * 1e-9 > config_.reset_gap_sec) {
      const auto kept = prev_;
      reset();
      prev_ = kept;
    }

    // 同一フレームの再受信（重複記録・再送）は数えない。
    if (
      has_last_ && s.has_frame_id && last_has_frame_id_ && s.frame_number == last_frame_number_ &&
      s.frame_timestamp == last_frame_timestamp_) {
      result.duplicate = true;
      result.stale = stale_;
      result.run_length = run_length_;
      if (stale_) result.last_good = last_good_;
      return result;
    }
    // フレーム時刻の間隔と、直前フレームと同一速度か（フレーム間隔による外挿の判定用）。
    double frame_gap = 0.0;
    bool gap_same_velocity = false;
    if (prev_.valid && prev_.has_frame_id && s.has_frame_id) {
      frame_gap = s.frame_timestamp - prev_.sample.frame_timestamp;
      gap_same_velocity = std::abs(s.vx - prev_.sample.vx) < VELOCITY_EPS &&
                          std::abs(s.vy - prev_.sample.vy) < VELOCITY_EPS;
    }
    const bool had_last = has_last_;
    last_has_frame_id_ = s.has_frame_id;
    last_frame_number_ = s.frame_number;
    last_frame_timestamp_ = s.frame_timestamp;
    last_recv_ns_ = s.recv_time_ns;

    const bool same_velocity = has_last_ && std::abs(s.vx - run_vx_) < VELOCITY_EPS &&
                               std::abs(s.vy - run_vy_) < VELOCITY_EPS;
    if (same_velocity) {
      ++run_length_;
    } else {
      // 速度が変化した = 新しい検出が反映された。ここが「最後の正常な位置」の候補。
      run_length_ = 1;
      run_vx_ = s.vx;
      run_vy_ = s.vy;
      run_start_ = s;
      if (stale_ && !recovering_) {
        recovering_ = true;
        hold_left_ = config_.resume_hold_frames;
      }
    }
    has_last_ = true;

    const bool moving = std::hypot(run_vx_, run_vy_) > config_.min_speed;
    const bool frames_extrapolating =
      config_.stale_frames > 0 && moving && run_length_ >= config_.stale_frames;
    // フレーム間隔による外挿: 大きく空いた最初のフレームが直前と同一速度。
    const bool gap_extrapolating = config_.stale_gap_sec > 0.0 && moving && gap_same_velocity &&
                                   frame_gap >= config_.stale_gap_sec;
    const bool extrapolating = frames_extrapolating || gap_extrapolating;
    // 外挿の始まり。速度が同一の連続の先頭。連続の記録が無い（長い欠落で捨てた）ときは直前フレーム。
    const TrackerStaleSample & good_start =
      (!frames_extrapolating && gap_extrapolating && !had_last) ? prev_.sample : run_start_;
    result.frame_gap_sec = frame_gap;
    result.gap_extrapolation = gap_extrapolating;

    if (extrapolating) {
      if (!stale_) {
        stale_ = true;
        last_good_ = good_start;
        result.event = TrackerStaleEvent::STARTED;
      } else if (recovering_) {
        // 復帰の保留中に再び外挿に入った。新しい外挿の始まりを正常位置にし直す。
        recovering_ = false;
        last_good_ = good_start;
      }
    } else if (stale_ && recovering_) {
      // 速度が変化したフレーム自身を含めて resume_hold_frames 個の新規フレームを保留する。
      if (hold_left_ <= 0) {
        stale_ = false;
        recovering_ = false;
        result.event = TrackerStaleEvent::RECOVERED;
      } else {
        --hold_left_;
      }
    }

    prev_.valid = true;
    prev_.has_frame_id = s.has_frame_id;
    prev_.sample = s;

    result.stale = stale_;
    result.run_length = run_length_;
    if (stale_) result.last_good = last_good_;
    return result;
  }

private:
  // 直前の新規フレーム（フレーム間隔による判定用）。長い欠落での状態の破棄では残す。
  struct PrevFrame
  {
    bool valid{false};
    bool has_frame_id{false};
    TrackerStaleSample sample{};
  };

  // 速度の同一判定の許容差 [m/s]。トラッカーの速度は float なので、同一値ならビット一致する。
  static constexpr double VELOCITY_EPS = 1e-6;

  TrackerStaleConfig config_;
  bool has_last_{false};
  bool last_has_frame_id_{false};
  uint32_t last_frame_number_{0};
  double last_frame_timestamp_{0.0};
  int64_t last_recv_ns_{0};
  double run_vx_{0.0};
  double run_vy_{0.0};
  int run_length_{0};
  TrackerStaleSample run_start_{};
  bool stale_{false};
  bool recovering_{false};
  int hold_left_{0};
  TrackerStaleSample last_good_{};
  PrevFrame prev_{};
};
}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__TRACKER_STALE_DETECTOR_HPP_
