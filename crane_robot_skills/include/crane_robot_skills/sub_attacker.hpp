// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__SUB_ATTACKER_HPP_
#define CRANE_ROBOT_SKILLS__SUB_ATTACKER_HPP_

#include <crane_geometry/boost_geometry.hpp>
#include <crane_geometry/interval.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace crane::skills
{
class SubAttacker : public SkillBase
{
public:
  template <typename... Args>
  explicit SubAttacker(Args &&... args) : SkillBase("sub_attacker", std::forward<Args>(args)...)
  {
    initialize();
  }

  void initialize();

  Status update() override;

private:
  /// 向かってくるボールを、自分の近くでゴールへ蹴り返す。触れてよい点がなければ false
  bool redirectToGoal();

  void moveToBestPosition();

  /// 蹴り返すボールの軌道上で、受けると決めたときの最も近い点。
  /// ここから離れた点は選ばず、ほかの味方とボールを取り合わないようにする
  std::optional<Point> redirect_anchor_;

  /// 前の周期に選んだ、ボールに触れる点
  std::optional<Point> prev_contact_;

public:
  static double getPointScore(
    const Point & p, const Point & next_target, const WorldModelWrapper::SharedPtr & world_model);
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__SUB_ATTACKER_HPP_
