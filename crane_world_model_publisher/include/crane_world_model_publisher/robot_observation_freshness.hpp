// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_WORLD_MODEL_PUBLISHER__ROBOT_OBSERVATION_FRESHNESS_HPP_
#define CRANE_WORLD_MODEL_PUBLISHER__ROBOT_OBSERVATION_FRESHNESS_HPP_

// 機体が最後に実際に観測された時刻を、生 Vision の検出から求める。ROS に依存しない。
//
// 背景: トラッカーは検出が途切れても 1 秒ほど等速で外挿し、機体を出力し続ける。crane は
// トラッカーのフレームを受けるたびに観測時刻を更新するので、外挿だけの位置も「いま観測した」
// 位置として機体へ送られ、機体側の停止判定（最後の観測から 500 ms）も働かない。
// トラッカーの出力（フレーム数・同一速度・フレーム時刻）から外挿を見分ける方法は、配信の周期や
// 予測の方式に依存する。生の検出を直接数えれば、どのトラッカーでも同じ意味になる。
//
// 検出は、トラッカーの位置の近くにあるものだけを数える。ID の誤認識で別の機体を数えないため。
// 比べる相手は、据え置きで上書きする前のトラッカーの位置にすること。据え置いた位置と比べると、
// 離れた場所で復帰した機体の観測を認められず、据え置きが解けなくなる。

// 時刻は 2 種類を使う。期限と順序は、UDP を受けた単調時計で判定する。ROS 時刻は sim time で
// 止まったり巻き戻ったりする。機体へ送る観測時刻には、通常時と同じ ROS 時刻（stamp_ns）を使う。

#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>

namespace crane
{
struct TrackedRobotSample
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
  double vx{0.0};
  double vy{0.0};
  int64_t recv_time_ns{0};  // UDP を受けた時刻（単調時計）
  int64_t stamp_ns{0};      // 観測時刻として配る ROS 時刻
};

class RobotObservationFreshness
{
public:
  // トラッカーの機体の状態を受け取るたびに呼ぶ
  void onTracked(const TrackedRobotSample & sample)
  {
    tracked_ = sample;
    // 観測の直後に受けた最初の出力を、観測に基づく位置として覚える。以後の出力は、次の検出が
    // 届くまでは予測とみなす。検出とトラッカーは別々にまとめて処理されるので、処理した順ではなく
    // 受信時刻で対応を取る。位置と時刻は必ずこの組で使う
    std::optional<int64_t> matched;
    for (const int64_t observed : recent_observations_) {
      const int64_t delay = sample.recv_time_ns - observed;
      if (delay >= 0 && delay <= MAX_MATCH_DELAY_NS) matched = observed;
    }
    if (matched && (!last_good_ || last_good_->recv_time_ns < *matched)) last_good_ = sample;
  }

  // 同じチーム・ID の生の検出を受け取るたびに呼ぶ。認めた検出なら true
  auto onDetection(double x, double y, int64_t recv_time_ns) -> bool
  {
    // 途絶えたトラッカーの最後の位置とは比べない
    if (!tracked_ || recv_time_ns - tracked_->recv_time_ns > MAX_TRACKED_AGE_NS) return false;
    const double radius =
      BASE_RADIUS_M + std::hypot(tracked_->vx, tracked_->vy) * TIME_MISMATCH_SEC;
    // 非有限の値は認めない側に倒す
    if (!(std::hypot(x - tracked_->x, y - tracked_->y) <= radius)) return false;
    recent_observations_.push_back(recv_time_ns);
    while (recv_time_ns - recent_observations_.front() > MAX_MATCH_DELAY_NS) {
      recent_observations_.pop_front();
    }
    return true;
  }

  // 最後に認めた検出の受信時刻（単調時計）。まだ無ければ nullopt
  [[nodiscard]] auto lastObservationNs() const -> std::optional<int64_t>
  {
    if (recent_observations_.empty()) return std::nullopt;
    return recent_observations_.back();
  }

  // 最後に観測に基づいていた位置。まだ無ければ nullopt
  [[nodiscard]] auto lastGood() const -> const std::optional<TrackedRobotSample> &
  {
    return last_good_;
  }

  // 最後の検出から max_age_sec を超えたか。一度も観測していなければ true
  [[nodiscard]] auto isStale(int64_t now_ns, double max_age_sec) const -> bool
  {
    const auto observed = lastObservationNs();
    return !observed || static_cast<double>(now_ns - *observed) * 1e-9 > max_age_sec;
  }

private:
  // 機体の半径（約 0.09 m）と、カメラ間の位置のずれを見込む。隣の機体（中心間 0.18 m 以上）と
  // 完全には区別できないが、ID も一致した検出だけを数えるので、近くの誤認識だけが残る
  static constexpr double BASE_RADIUS_M = 0.15;
  // 検出とトラッカーの出力が表す時刻の差の上限。撮影から受信までと、予測の先読みを見込む
  static constexpr double TIME_MISMATCH_SEC = 0.1;
  // 検出の後、これより遅く受けた出力は、その検出に基づくとみなさない。Duck の配信周期
  // （約 16 ms）の 3 回分
  static constexpr int64_t MAX_MATCH_DELAY_NS = 50'000'000;
  static constexpr int64_t MAX_TRACKED_AGE_NS = 100'000'000;

  std::optional<TrackedRobotSample> tracked_;
  std::optional<TrackedRobotSample> last_good_;
  std::deque<int64_t> recent_observations_;
};
}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__ROBOT_OBSERVATION_FRESHNESS_HPP_
