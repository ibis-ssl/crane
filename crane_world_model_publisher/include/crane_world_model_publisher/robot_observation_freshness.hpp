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

#include <cmath>
#include <cstdint>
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
  int64_t recv_time_ns{0};
};

class RobotObservationFreshness
{
public:
  // トラッカーの機体の状態を受け取るたびに呼ぶ
  void onTracked(const TrackedRobotSample & sample)
  {
    tracked_ = sample;
    // 観測の後に届いた最初の出力を、観測に基づく位置として覚える。以後の出力は、
    // 次の検出が届くまでは予測とみなす。位置と時刻は必ずこの組で使う
    if (observed_since_last_good_) {
      last_good_ = sample;
      observed_since_last_good_ = false;
    }
  }

  // 同じチーム・ID の生の検出を受け取るたびに呼ぶ。認めた検出なら true
  auto onDetection(double x, double y, int64_t recv_time_ns) -> bool
  {
    if (!tracked_) return false;
    const double radius =
      BASE_RADIUS_M + std::hypot(tracked_->vx, tracked_->vy) * TIME_MISMATCH_SEC;
    // 非有限の値は認めない側に倒す
    if (!(std::hypot(x - tracked_->x, y - tracked_->y) <= radius)) return false;
    last_observation_ns_ = recv_time_ns;
    observed_since_last_good_ = true;
    return true;
  }

  // 最後に認めた検出の受信時刻。まだ無ければ nullopt
  [[nodiscard]] auto lastObservationNs() const -> std::optional<int64_t>
  {
    return last_observation_ns_;
  }

  // 最後に観測に基づいていた位置。まだ無ければ nullopt
  [[nodiscard]] auto lastGood() const -> const std::optional<TrackedRobotSample> &
  {
    return last_good_;
  }

  // 最後の検出から max_age_sec を超えたか。一度も観測していなければ true
  [[nodiscard]] auto isStale(int64_t now_ns, double max_age_sec) const -> bool
  {
    if (!last_observation_ns_) return true;
    return static_cast<double>(now_ns - *last_observation_ns_) * 1e-9 > max_age_sec;
  }

private:
  // 機体の半径（約 0.09 m）と、カメラ間の位置のずれを見込む。隣の機体（中心間 0.18 m 以上）と
  // 完全には区別できないが、ID も一致した検出だけを数えるので、近くの誤認識だけが残る
  static constexpr double BASE_RADIUS_M = 0.15;
  // 検出とトラッカーの出力が表す時刻の差の上限。撮影から受信までと、予測の先読みを見込む
  static constexpr double TIME_MISMATCH_SEC = 0.1;

  std::optional<TrackedRobotSample> tracked_;
  std::optional<TrackedRobotSample> last_good_;
  std::optional<int64_t> last_observation_ns_;
  bool observed_since_last_good_{false};
};
}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__ROBOT_OBSERVATION_FRESHNESS_HPP_
