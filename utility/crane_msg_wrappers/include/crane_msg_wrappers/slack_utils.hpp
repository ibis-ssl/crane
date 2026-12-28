// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_MSG_WRAPPERS__SLACK_UTILS_HPP_
#define CRANE_MSG_WRAPPERS__SLACK_UTILS_HPP_

#include <algorithm>
#include <crane_msgs/msg/slack.hpp>
#include <optional>
#include <vector>

namespace crane
{
/// 先に着ける点があるロボットの slack。ない（間に合わない）ロボットは空を返す。
///
/// Slack.min は「ボール軌道上で、ロボットが先に着ける最初の点」。
/// 間に合う点がないロボットを slack 0 として比べないために、この関数を通して読む。
inline auto reachableSlack(const crane_msgs::msg::Slack & slack) -> std::optional<double>
{
  if (not slack.min.valid) {
    return std::nullopt;
  }
  return static_cast<double>(slack.min.slack_time);
}

/// id のロボットの、先に着ける点での slack。間に合わない、または記録がなければ空。
inline auto reachableSlackOf(const std::vector<crane_msgs::msg::Slack> & slacks, uint8_t id)
  -> std::optional<double>
{
  const auto it =
    std::find_if(slacks.begin(), slacks.end(), [id](const auto & s) { return s.id == id; });
  return it == slacks.end() ? std::nullopt : reachableSlack(*it);
}

/// チームの中で最も余裕のあるロボットの slack。誰も間に合わなければ空。
inline auto bestReachableSlack(const std::vector<crane_msgs::msg::Slack> & slacks)
  -> std::optional<double>
{
  std::optional<double> best;
  for (const auto & slack : slacks) {
    if (const auto value = reachableSlack(slack); value && (not best || *value > *best)) {
      best = value;
    }
  }
  return best;
}

/// 相手のほうが margin [s] を超えて早くボールに着けるか。
///
/// - 相手が誰も間に合わなければ false（競合しない）。
/// - 相手が間に合い、自分が間に合わなければ true。
inline auto isOutpacedBy(
  const std::optional<double> & my_slack, const std::optional<double> & opponent_slack,
  double margin) -> bool
{
  if (not opponent_slack) {
    return false;
  }
  if (not my_slack) {
    return true;
  }
  return *opponent_slack > *my_slack + margin;
}
}  // namespace crane

#endif  // CRANE_MSG_WRAPPERS__SLACK_UTILS_HPP_
