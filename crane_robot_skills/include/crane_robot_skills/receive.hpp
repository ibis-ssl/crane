// Copyright (c) 2023 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__RECEIVE_HPP_
#define CRANE_ROBOT_SKILLS__RECEIVE_HPP_

#include <crane_geometry/vector2d_adapter.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <memory>
#include <optional>

namespace crane::skills
{
class Receive : public SkillBase
{
public:
  template <typename... Args>
  explicit Receive(Args &&... args) : SkillBase("receive", std::forward<Args>(args)...)
  {
    setParameter("dribble_power", 0.3);
    setParameter("enable_redirect", false);
    setParameter("redirect_target", Point(0, 0));
    setParameter("redirect_kick_speed", 3.9);  // 蹴り返す初速 [m/s]
  }

  Status update() override;

private:
  /// 前の周期に選んだ触れる点
  std::optional<Point> prev_contact_;
};

}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__RECEIVE_HPP_
