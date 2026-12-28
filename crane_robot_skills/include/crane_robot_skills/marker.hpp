// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__MARKER_HPP_
#define CRANE_ROBOT_SKILLS__MARKER_HPP_

#include <algorithm>
#include <crane_geometry/boost_geometry.hpp>
#include <crane_geometry/vector2d_adapter.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace crane::skills
{
/// 敵をマークするときに立つ場所
struct MarkPlacement
{
  /// first が最も守りたい位置。second までの間ならマークできる
  Segment segment;
  /// 守備ライン上の点か
  bool is_on_defense_line;
};

class Marker : public SkillBase
{
public:
  template <typename... Args>
  explicit Marker(Args &&... args) : SkillBase("marker", std::forward<Args>(args)...)
  {
    initialize();
  }

  void initialize();

  Status update() override;

  /// マークする位置。機体を選ぶ側と、動かす側の両方が使う
  /// @param mode "penalty_area": 守備ライン上
  ///             "save_goal": ゴールとの間
  ///             "intercept_pass": ボールとの間
  static auto getPlacement(
    const Point & enemy, const std::string & mode, const WorldModelWrapper & world_model)
    -> MarkPlacement;
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__MARKER_HPP_
