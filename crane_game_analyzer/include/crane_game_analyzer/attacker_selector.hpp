// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_GAME_ANALYZER__ATTACKER_SELECTOR_HPP_
#define CRANE_GAME_ANALYZER__ATTACKER_SELECTOR_HPP_

#include <algorithm>
#include <cstdint>
#include <optional>
#include <vector>

namespace crane
{
/// ボールに触れるまでの時間が最も短いロボットを、入れ替わりを抑えながら選ぶ。
///
/// 担当が替わると、新しい担当は動き出しからやり直しになる。はっきり早く触れる
/// ロボットが、見積もりの揺れではなく続けて現れたときだけ替える。
class AttackerSelector
{
public:
  struct Candidate
  {
    uint8_t id;
    double contact_time;  // ボールに触れるまでの時間 [s]
  };

  static constexpr double MIN_GAIN_SEC = 0.5;      // 担当を替えるのに必要な、早く触れる時間 [s]
  static constexpr double CONFIRM_TIME_SEC = 0.1;  // その差が続いているべき時間 [s]

  /// @param now 単調に増える時刻 [s]
  /// @return 選んだロボット。候補がなければ空
  auto select(const std::vector<Candidate> & candidates, double now) -> std::optional<uint8_t>
  {
    if (candidates.empty()) {
      current_id_.reset();
      better_since_.reset();
      return std::nullopt;
    }
    const auto best = std::ranges::min_element(candidates, {}, &Candidate::contact_time);
    const auto current = std::ranges::find_if(
      candidates, [&](const auto & candidate) { return current_id_ == candidate.id; });

    if (current == candidates.end()) {
      current_id_ = best->id;
      better_since_.reset();
    } else if (current->contact_time - best->contact_time < MIN_GAIN_SEC) {
      better_since_.reset();
    } else if (!better_since_ || challenger_id_ != best->id) {
      challenger_id_ = best->id;
      better_since_ = now;
    } else if (now - *better_since_ >= CONFIRM_TIME_SEC) {
      current_id_ = best->id;
      better_since_.reset();
    }
    return current_id_;
  }

private:
  std::optional<uint8_t> current_id_;
  uint8_t challenger_id_{0};            // 今の担当よりはっきり早いロボット
  std::optional<double> better_since_;  // challenger_id_ が現れた時刻 [s]。いなければ空
};
}  // namespace crane

#endif  // CRANE_GAME_ANALYZER__ATTACKER_SELECTOR_HPP_
