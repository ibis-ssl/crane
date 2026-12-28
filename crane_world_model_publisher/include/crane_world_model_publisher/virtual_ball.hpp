// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_WORLD_MODEL_PUBLISHER__VIRTUAL_BALL_HPP_
#define CRANE_WORLD_MODEL_PUBLISHER__VIRTUAL_BALL_HPP_

#include <crane_msgs/msg/ball_info.hpp>
#include <optional>

namespace crane
{
// 実機試験で、実ボールの代わりに world model へ載せるボール。
// 位置は、同じ world model に載る機体位置と同じ観測時点の値とみなす。実ボールも機体と同じだけ
// 遅れて観測されるので、送り手が遅れを足し引きする必要はない。
class VirtualBall
{
public:
  static constexpr double TIMEOUT_SEC = 0.5;

  auto update(const crane_msgs::msg::BallInfo & state, double now_sec) -> void
  {
    state_ = state;
    received_at_sec_ = now_sec;
  }

  // 最後に受けた状態から等速で進めたボール。未受信、途絶、送り手が detected=false のときは
  // 未検出のボールを返す（実ボールには戻さない）
  [[nodiscard]] auto at(double now_sec) const -> crane_msgs::msg::BallInfo
  {
    crane_msgs::msg::BallInfo ball;
    if (!state_ || !state_->detected) return ball;
    const double age = now_sec - received_at_sec_;
    if (!(age >= 0.0 && age <= TIMEOUT_SEC)) return ball;
    ball.position = state_->position;
    ball.velocity = state_->velocity;
    ball.position.x += ball.velocity.x * age;
    ball.position.y += ball.velocity.y * age;
    ball.velocity_norm = state_->velocity_norm;
    ball.state = state_->state;
    ball.detected = true;
    return ball;
  }

private:
  std::optional<crane_msgs::msg::BallInfo> state_;
  double received_at_sec_{0.0};
};
}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__VIRTUAL_BALL_HPP_
