// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <crane_robot_skills/ball_approach_input.hpp>
#include <crane_robot_skills/receive.hpp>
#include <iomanip>
#include <sstream>

namespace crane::skills
{
Status Receive::update()
{
  const auto & ball = world_model()->ball();
  auto input = makeBallApproachInput(world_model(), *robot());
  input.previous_contact = prev_contact_;
  const bool redirect = getParameter<bool>("enable_redirect");
  if (redirect) {
    input.redirect_target = getParameter<Point>("redirect_target");
    input.redirect_speed = getParameter<double>("redirect_kick_speed");
  }

  const auto plan = planBallTrap(input, makeBallApproachConfig(*world_model()));
  if (!plan) {
    prev_contact_ = std::nullopt;
    command->stopHere().lookAtBall().kickStraight(0.0).withDribble(0.0);
    command->addPlanningFactor("Receive::approach", "NO_CONTACT_POINT");
    return Status::RUNNING;
  }
  prev_contact_ = plan->contact;

  command->setTargetTheta(plan->target_theta)
    .setTargetPosition(plan->target)
    .setTerminalVelocity(plan->terminal_speed);
  if (!plan->needs_ball_avoidance) {
    command->disableBallAvoidance();
  }
  if (redirect) {
    command->dribble(0.0).setKickStraightTargetSpeed(input.redirect_speed);
  } else {
    // 触れる少し前から、止めた後も回し続ける
    constexpr double DRIBBLE_DISTANCE = 0.3;
    const bool near_ball = robot()->getDistance(ball.pos) < DRIBBLE_DISTANCE;
    command->kickStraight(0.0).withDribble(near_ball ? getParameter<double>("dribble_power") : 0.0);
  }

  command->addPlanningFactor("Receive::approach", plan->reachable ? "REACHABLE" : "LATE");
  std::ostringstream label;
  label << std::fixed << std::setprecision(2) << plan->slack() << "s";
  visualizer->doubleCircle(plan->contact, 0.06, 0.09, "#ffffff", "#222", 8);
  visualizer->drawCenteredLabel(plan->contact + Vector2(0.0, -0.18), label.str(), "white", 60);
  return Status::RUNNING;
}
}  // namespace crane::skills
