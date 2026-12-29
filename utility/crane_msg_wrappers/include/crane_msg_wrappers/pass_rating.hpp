// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_MSG_WRAPPERS__PASS_RATING_HPP_
#define CRANE_MSG_WRAPPERS__PASS_RATING_HPP_

#include <crane_geometry/boost_geometry.hpp>
#include <crane_physics/pass_interception.hpp>
#include <crane_physics/pass_rating_math.hpp>
#include <crane_physics/slack_time_config.hpp>
#include <optional>

namespace crane
{
// 前方宣言（実装は world_model_wrapper.hpp）
struct WorldModelWrapper;

/// ratePassCandidate の設定
struct PassRatingConfig
{
  double slack_scale = 1.0;  ///< intercept_score 正規化スケール [s]
  /// 敵インターセプト評価の物理パラメータ
  SlackTimeConfig enemy_slack{
    .robot_max_acceleration = motion_profiles::ENEMY_INTERCEPT.max_acceleration,
    .robot_max_velocity = motion_profiles::ENEMY_INTERCEPT.max_velocity,
  };
  /// 指定時はこの初速・減速で全敵の経路上迎撃を評価する（直進パス用。planPass はこれを使う）。
  /// 未指定なら初速を距離から決め、パス起点に近い敵はチップで越えられるとみなして除く。
  std::optional<StraightPassFlight> straight_flight = std::nullopt;
  /// 蹴るまでの時間 [s]。straight_flight を指定したときだけ使う。
  /// 敵が今の位置で止まる場合と、今の速度でこの時間だけ動く場合の、悪いほうで評価する。
  double kick_lead_time = 0.0;
};

/**
 * @brief パス候補（起点→受領点）を評価しスコアと内訳を返す
 *
 * world_model から角度幅・敵slack・遮蔽等の
 * スカラを集め、crane_physics の combinePassScore で合成する。receiver 走行時間や
 * リードパス（受領点≠受け手現在位置）の扱いは含まない（上位マイルストーンで拡張）。
 */
auto ratePassCandidate(
  WorldModelWrapper * world_model, const Point & pass_origin, const Point & target,
  const PassRatingConfig & config = {}) -> PassRating;
}  // namespace crane

#endif  // CRANE_MSG_WRAPPERS__PASS_RATING_HPP_
