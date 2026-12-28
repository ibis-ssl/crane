// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_MSG_WRAPPERS__SUB_ATTACKER_EVALUATION_HPP_
#define CRANE_MSG_WRAPPERS__SUB_ATTACKER_EVALUATION_HPP_

#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <optional>

namespace crane
{

/**
 * @brief SubAttacker配置の評価スコアを計算する
 *
 * ゴール可視角度・敵ブロック率・パス距離・シュートライン等を総合評価する。
 *
 * @param p 評価する候補位置
 * @param world_model ワールドモデル参照
 * @return スコア（高いほど良い配置）
 */
double evaluateSubAttackerPosition(const Point & p, const WorldModelWrapper & world_model);

/**
 * @brief ボールの周りから、スコアが最も高い SubAttacker の待ち位置を探す
 *
 * @param from 今の機体の位置。渡すと、確定したパスの線に近づかずに行ける位置だけから選ぶ。
 *             nullopt なら、線から離れた位置だけから選ぶ
 * @return 待ち位置。スコアが正になる位置がなければ nullopt
 */
auto findSubAttackerPosition(
  const WorldModelWrapper & world_model, const std::optional<Point> & from) -> std::optional<Point>;

}  // namespace crane

#endif  // CRANE_MSG_WRAPPERS__SUB_ATTACKER_EVALUATION_HPP_
