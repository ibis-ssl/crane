// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SESSIONS__PASS_RECEIVER_SESSION_HPP_
#define CRANE_SESSIONS__PASS_RECEIVER_SESSION_HPP_

#include <algorithm>
#include <crane_geometry/boost_geometry.hpp>
#include <crane_geometry/ddps.hpp>
#include <crane_msg_wrappers/pass_plan.hpp>
#include <crane_msg_wrappers/position_command_wrapper.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_robot_skills/receive.hpp>
#include <crane_sessions/session_base.hpp>
#include <functional>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "visibility_control.h"

namespace crane
{
class PassReceiverSession : public SessionBase
{
public:
  std::shared_ptr<skills::Receive> receive_skill = nullptr;

  COMPOSITION_PUBLIC explicit PassReceiverSession(
    WorldModelWrapper::SharedPtr & world_model, rclcpp::Node &)
  : SessionBase("pass_receive", world_model)
  {
  }

  std::pair<Status, std::vector<crane_msgs::msg::RobotCommand>> calculatePositionCommand(
    const std::vector<RobotIdentifier> & robots) override
  {
    if (robots.empty()) {
      return {SessionBase::Status::RUNNING, {}};
    }
    if (!receive_skill) {
      receive_skill = std::make_shared<skills::Receive>("receiver", robots.front().id, world_model);
      receive_skill->setParameter("policy", std::string("closest"));
      visualizer->layer = "skill/" + receive_skill->name;
    }

    const bool our_kick_ongoing = [&]() {
      const auto & ks = world_model->getMsg().game_analysis.ongoing_kick;
      return !ks.empty() && ks.front().is_kicker_friend;
    }();

    if (world_model->ball().isMoving(1.0) || our_kick_ongoing) {
      receive_skill->setParameter("policy", std::string("closest"));
      auto pos = receive_skill->commander()->getRobot()->pose.pos;
      visualizer->drawCircle(pos, 0.25, "cyan", 18);
      visualizer->drawCenteredLabel(pos + Vector2(0.0, 0.32), "RECEIVER RESERVED", "cyan", 90);
      auto status = receive_skill->run();
      return {static_cast<SessionBase::Status>(status), {receive_skill->getRobotCommand()}};
    }

    auto & command = receive_skill->commander();
    command->beginCycle();
    // トラップした直後や、ボールが遅くなって届く直前もここに来る。
    // 止めたボールを離さないよう、ボールのそばではドリブラーを回し続ける
    const auto & ball_pos = world_model->ball().pos;
    if (command->getRobot()->getDistance(ball_pos) < TRAPPED_BALL_DISTANCE) {
      command->withDribble(receive_skill->getParameter<double>("dribble_power"));
    }

    const auto & plan = world_model->getMsg().game_analysis.pass_plan;
    if (isUsablePassPlan(plan, *world_model) && plan.receiver_id == robots.front().id) {
      const Point receive_point(plan.receive_point.x, plan.receive_point.y);
      if ((ball_pos - receive_point).norm() < BALL_ARRIVED_DISTANCE) {
        command->disableBallAvoidance();
      }
      command->lookAtBall().setDribblerTargetPosition(receive_point).kickStraight(0.0);
      return {SessionBase::Status::RUNNING, {receive_skill->getRobotCommand()}};
    }

    // 有効な計画がなければボールを見て待機する。来たボールは避けない
    command->stopHere().lookAtBall().disableBallAvoidance();
    return {SessionBase::Status::RUNNING, {receive_skill->getRobotCommand()}};
  }

  auto getRobotSuitabilityFunc() const
    -> std::function<double(const std::shared_ptr<RobotInfo> &)> override
  {
    auto game_analysis = getGameAnalysis();
    game_analysis.pass_plan = world_model->getMsg().game_analysis.pass_plan;
    const bool has_plan = isUsablePassPlan(game_analysis.pass_plan, *world_model);
    return [game_analysis, has_plan](const std::shared_ptr<RobotInfo> & robot) {
      if (has_plan) {
        return robot->id == game_analysis.pass_plan.receiver_id ? -100.0 : 100.0;
      }
      if (
        game_analysis.recommended_pass_receiver_id >= 0 &&
        robot->id == static_cast<uint8_t>(game_analysis.recommended_pass_receiver_id)) {
        return 0.0;
      }
      return 10.0;
    };
  }

protected:
  void onRobotsChanged() override { receive_skill.reset(); }

private:
  // 機体の中心からこの距離以内にボールがあれば、止めて持っているとみなす [m]
  static constexpr double TRAPPED_BALL_DISTANCE = 0.15;
  // ボールが受領点のこの距離以内まで来たら、ボールを避けない [m]。
  // キッカーの足元にあるうちは、受領点へ向かう途中でボールに触れないよう避ける
  static constexpr double BALL_ARRIVED_DISTANCE = 0.5;
};

}  // namespace crane
#endif  // CRANE_SESSIONS__PASS_RECEIVER_SESSION_HPP_
