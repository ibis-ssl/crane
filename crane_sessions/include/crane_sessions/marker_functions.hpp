// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SESSIONS__MARKER_FUNCTIONS_HPP_
#define CRANE_SESSIONS__MARKER_FUNCTIONS_HPP_

#include <crane_geometry/boost_geometry.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_robot_skills/marker.hpp>
#include <crane_visualization_interfaces/crane_visualizer_wrapper.hpp>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace crane
{
/// マークが必要な敵ロボットを、危険な順に取得
/// @param world_model ワールドモデル
/// @return 敵ロボットのID（危険な順）
auto getDangerEnemies(
  const WorldModelWrapper::SharedPtr & world_model,
  const VisualizerMessageBuilder::SharedPtr & visualizer) -> std::vector<uint8_t>;

struct MarkingResult
{
  std::vector<std::shared_ptr<skills::Marker>> markers;
  std::vector<uint8_t> selected_robot_ids;
  // 割り当て結果マップ（ヒステリシス引き継ぎ用: enemy_id -> our_robot_id）
  std::unordered_map<uint8_t, uint8_t> enemy_to_marker;
};

/// 敵ごとに、マークする機体を割り当てる
/// @param available_robot_ids 割り当て可能なロボットIDのリスト
/// @param enemy_ids マークする敵。先頭から順に割り当て、機体が足りなければ残りはマークしない
/// @param mark_mode skills::Marker::getPlacement() の mode
/// @param prev_assignments 前の割り当て。同じ敵を続けてマークする機体を優先する
/// @return マーキング結果（生成したMarkerリストと選択されたロボットIDリスト）
auto assignMarkersToEnemies(
  const std::vector<uint8_t> & available_robot_ids, const std::vector<uint8_t> & enemy_ids,
  const WorldModelWrapper::SharedPtr & world_model,
  const VisualizerMessageBuilder::SharedPtr & visualizer, const std::string & mark_mode,
  const std::unordered_map<uint8_t, uint8_t> & prev_assignments = {}) -> MarkingResult;

}  // namespace crane
#endif  // CRANE_SESSIONS__MARKER_FUNCTIONS_HPP_
