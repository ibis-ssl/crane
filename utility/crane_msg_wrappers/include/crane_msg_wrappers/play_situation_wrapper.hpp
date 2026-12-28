// Copyright (c) 2023 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_MSG_WRAPPERS__PLAY_SITUATION_WRAPPER_HPP_
#define CRANE_MSG_WRAPPERS__PLAY_SITUATION_WRAPPER_HPP_

#include <crane_geometry/boost_geometry.hpp>
#include <crane_msgs/msg/named_int.hpp>
#include <crane_msgs/msg/play_situation.hpp>
#include <string>

namespace crane
{
auto getStageText(uint32_t id) -> std::string;

auto getStageNamedInt(uint32_t id) -> crane_msgs::msg::NamedInt;

auto getRefereeCommandText(uint32_t id) -> std::string;

auto getRefereeCommandNamedInt(uint32_t id) -> crane_msgs::msg::NamedInt;

auto getSituationCommandText(uint32_t id) -> std::string;

auto getSituationCommandNamedInt(uint32_t id) -> crane_msgs::msg::NamedInt;

/// ペナルティエリアから離れる距離 [m]
struct PenaltyAreaMargin
{
  double ours;
  double theirs;
};

/// 局所経路計画がペナルティエリアの周りに取る余白。目標を置く側も、これより内側へ置かない。
///
/// 自陣側は STOP のときだけ広げる。相手側は、ボールが動き出すまで 0.2 m 以上離れる規則
/// （SSL Rule 5.2.4）があるので、STOP に加えてセットプレー中も広げる。
auto getPenaltyAreaMargin(const crane_msgs::msg::PlaySituation & situation) -> PenaltyAreaMargin;
}  // namespace crane
#endif  // CRANE_MSG_WRAPPERS__PLAY_SITUATION_WRAPPER_HPP_
