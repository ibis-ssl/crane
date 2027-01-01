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

namespace crane
{
// 前方宣言（実装は world_model_wrapper.hpp）
struct WorldModelWrapper;

/**
 * @brief 直進で転がすパス（起点→受領点、初速と減速は flight）を評価しスコアと内訳を返す
 *
 * world_model から角度幅・敵slack・遮蔽等の
 * スカラを集め、crane_physics の combinePassScore で合成する。receiver 走行時間や
 * リードパス（受領点≠受け手現在位置）の扱いは含まない（上位マイルストーンで拡張）。
 */
auto ratePassCandidate(
  WorldModelWrapper * world_model, const Point & pass_origin, const Point & target,
  const StraightPassFlight & flight) -> PassRating;
}  // namespace crane

#endif  // CRANE_MSG_WRAPPERS__PASS_RATING_HPP_
