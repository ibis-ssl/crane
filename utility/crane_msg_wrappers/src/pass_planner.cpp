// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <cmath>
#include <crane_geometry/ddps.hpp>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_msg_wrappers/pass_planner.hpp>
#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <crane_physics/ball_physics_model.hpp>
#include <crane_physics/travel_time.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <utility>
#include <vector>

namespace crane
{
namespace
{
/// 味方が経路を横切るかを調べるとき、受領点の手前で除く長さ [m]。
/// 終端まで含めると、受領点の近くに味方が立っているだけで候補が消える
/// （563 候補中 427 がこれで落ちた）。終端は、受け手と味方のどちらが先に着くかで見る。
constexpr double RECEIVE_POINT_CLEARANCE = 0.6;

/// 受け手より先に、別の味方がボールに触れるか。
///
/// lead_time 以上の差で、ボールより先に経路へ入れる味方がいるか、受け手より先に受領点へ
/// 着ける味方がいれば true。
/// 後者をボールの到達時刻と比べると、受け手が間に合う点まで落ちて候補がなくなる。
auto friendWouldReachFirst(
  const WorldModelWrapper & world_model, const Point & origin, const Point & target,
  const StraightPassFlight & flight, int kicker_id, int receiver_id, double receiver_travel_time,
  const ReceiveFeasibilityParams & params, double lead_time) -> bool
{
  const double pass_distance = (target - origin).norm();
  const double ball_time =
    rollingTravelTime(pass_distance, flight.initial_speed, flight.deceleration);
  if (!std::isfinite(ball_time) || ball_time <= 0.0) {
    return false;
  }
  // 停止状態から動いて止まるまでに、この時間で進める最大距離。届かない味方を先に除く
  const double max_reach = 0.25 * params.receiver_max_acceleration * ball_time * ball_time;
  const Segment pass_line{origin, target};
  const auto friends = world_model.ours().robotsWhere().available().excludeGoalie().get();
  return std::ranges::any_of(friends, [&](const auto & robot) {
    const int id = static_cast<int>(robot->id);
    if (
      id == kicker_id || id == receiver_id ||
      getClosestPointAndDistance(robot->pose.pos, pass_line).distance > max_reach) {
      return false;
    }
    if (
      straightPassInterceptionSlack(
        origin, target, flight, robot->pose.pos, robot->vel.linear,
        params.receiver_max_acceleration, params.receiver_max_velocity,
        PassPathRange{0.0, pass_distance - RECEIVE_POINT_CLEARANCE}) <= -lead_time) {
      return true;
    }
    const double friend_time = getTravelTimeTrapezoidal(
      robot->pose.pos, robot->vel.linear, target, params.receiver_max_acceleration,
      params.receiver_max_velocity);
    return std::isfinite(friend_time) && friend_time + lead_time <= receiver_travel_time;
  });
}

/// 受領点にしてよい場所か（相手側の半分で、ペナルティエリアの外、境界から余裕がある）
auto isLegalReceivePoint(
  const WorldModelWrapper & world_model, const Point & point, double field_margin) -> bool
{
  // isFieldInside の offset は正で外側へ広げるので、負を渡して内側へ狭める
  return point.x() * world_model.getOurSideSign() < 0.0 &&
         !world_model.point_checker.isPenaltyArea(point) &&
         world_model.point_checker.isFieldInside(point, -field_margin);
}

/// 受領点での球の速さを決めて、パスを評価する
auto evaluatePassAtSpeed(
  WorldModelWrapper & world_model, const Point & origin, int kicker_id, int receiver_id,
  const Point & receive_point, double arrival_speed, const PassPlannerConfig & config)
  -> PassEvaluation
{
  auto params = config.feasibility;
  params.desired_arrival_speed = arrival_speed;
  params.ball_deceleration = world_model.ball().getPhysicsModel()->getDeceleration();
  const auto receiver = world_model.getOurRobot(static_cast<uint8_t>(receiver_id));

  PassEvaluation result;
  result.flight =
    feasibleReceivePoint(origin, receive_point, receiver->pose.pos, receiver->vel.linear, params);

  const StraightPassFlight flight{result.flight.kick_speed, params.ball_deceleration};
  // 採点は重いので、安く判定できるものを先に済ませる
  if (!isLegalReceivePoint(world_model, receive_point, config.field_margin)) {
    result.failure = PassFailure::BAD_RECEIVE_POINT;
  } else if (!result.flight.ball_reachable) {
    result.failure = PassFailure::BALL_SHORT;
  } else if (!result.flight.feasible) {
    result.failure = PassFailure::RECEIVER_LATE;
  } else if (
    friendWouldReachFirst(
      world_model, origin, receive_point, flight, kicker_id, receiver_id,
      result.flight.receiver_travel_time, params, config.friend_lead_time)) {
    result.failure = PassFailure::FRIEND_FIRST;
  }
  if (result.failure != PassFailure::NONE) {
    return result;
  }
  result.feasible = true;
  PassRatingConfig rating_config;
  rating_config.straight_flight = flight;
  result.rating = ratePassCandidate(&world_model, origin, receive_point, rating_config);
  return result;
}

}  // namespace

auto getRejectionReason(const PassEvaluation & evaluation, double min_score) -> std::string
{
  switch (evaluation.failure) {
    case PassFailure::BAD_RECEIVE_POINT:
      return "BAD_RECEIVE_POINT";
    case PassFailure::BALL_SHORT:
      return "BALL_SHORT";
    case PassFailure::RECEIVER_LATE:
      return "RECEIVER_LATE";
    case PassFailure::FRIEND_FIRST:
      return "FRIEND_FIRST";
    case PassFailure::NONE:
      break;
  }
  if (evaluation.isAcceptable(min_score)) {
    return "";
  }
  const auto & rating = evaluation.rating;
  if (std::min(rating.intercept_score, rating.shadow_score) >= 1.0) {
    return "LOW_VALUE";
  }
  return rating.intercept_score <= rating.shadow_score ? "ENEMY_INTERCEPT" : "ENEMY_SHADOW";
}

auto evaluatePass(
  WorldModelWrapper & world_model, const Point & origin, int kicker_id, int receiver_id,
  const Point & receive_point, const PassPlannerConfig & config) -> PassEvaluation
{
  const double base_speed = config.feasibility.desired_arrival_speed;
  const auto evaluate = [&](double arrival_speed) {
    return evaluatePassAtSpeed(
      world_model, origin, kicker_id, receiver_id, receive_point, arrival_speed, config);
  };
  // 採用の基準を満たす速さを、割り引いた後のスコアより優先する
  const auto getValue = [&](const PassEvaluation & evaluation, double arrival_speed) {
    const bool acceptable = evaluation.isAcceptable(config.min_score);
    const double score = evaluation.isAcceptable(0.0) ? evaluation.rating.score : -1.0;
    return std::pair(
      acceptable, score * (1.0 - config.arrival_speed_discount * (arrival_speed - base_speed)));
  };

  auto best = evaluate(base_speed);
  // 場所が悪いときや、遅い球でも受け手が間に合わないときは、速くしても成立しない
  if (
    best.failure == PassFailure::BAD_RECEIVE_POINT || best.failure == PassFailure::RECEIVER_LATE) {
    return best;
  }
  auto best_value = getValue(best, base_speed);
  double last_kick_speed = best.flight.kick_speed;
  const double distance = (receive_point - origin).norm();
  const double deceleration = world_model.ball().getPhysicsModel()->getDeceleration();
  for (const double arrival_speed : config.faster_arrival_speeds) {
    // 初速の上限か下限に当たり、前に調べた速さと同じになるなら、採点し直さない
    const double kick_speed =
      planStraightPass(
        distance, arrival_speed, deceleration, config.feasibility.min_initial_speed,
        config.feasibility.max_initial_speed)
        .initial_speed;
    if (kick_speed <= last_kick_speed + 1e-6) {
      continue;
    }
    last_kick_speed = kick_speed;
    const auto evaluation = evaluate(arrival_speed);
    if (evaluation.failure == PassFailure::RECEIVER_LATE) {
      break;
    }
    if (const auto value = getValue(evaluation, arrival_speed); value > best_value) {
      best = evaluation;
      best_value = value;
    }
  }
  return best;
}

auto planPass(
  WorldModelWrapper & world_model, const Point & origin, int kicker_id,
  const std::function<bool(int)> & can_receive, const PassPlannerConfig & config)
  -> std::optional<PassCandidate>
{
  auto receivers = world_model.ours().robotsWhere().available().excludeGoalie().get();
  std::erase_if(receivers, [&](const auto & robot) {
    const int id = static_cast<int>(robot->id);
    return id == kicker_id || !can_receive(id);
  });

  // 近い点から、受け手を交互に調べる。1 人目の周りだけで上限を使い切らないようにする
  auto offsets = getDPPSPoints(
    Point::Zero(), config.search_resolution, config.search_radius, config.search_directions);
  std::ranges::stable_sort(offsets, {}, [](const Point & p) { return p.squaredNorm(); });
  offsets.insert(offsets.begin(), Point::Zero());

  std::optional<PassCandidate> best;
  int evaluated = 0;
  for (const auto & offset : offsets) {
    for (const auto & receiver : receivers) {
      const Point point = receiver->pose.pos + offset;
      // 使えない点は、評価した数に入れない
      if (!isLegalReceivePoint(world_model, point, config.field_margin)) {
        continue;
      }
      if (evaluated++ >= config.max_candidates) {
        static rclcpp::Clock clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(
          rclcpp::get_logger("PassPlanner"), clock, 2000,
          "候補の評価が上限 %d に達したため、残りを調べません", config.max_candidates);
        return best;
      }
      const auto evaluation =
        evaluatePass(world_model, origin, kicker_id, static_cast<int>(receiver->id), point, config);
      if (
        evaluation.isAcceptable(config.min_score) &&
        (!best || evaluation.rating.score > best->evaluation.rating.score)) {
        best = PassCandidate{static_cast<int>(receiver->id), point, evaluation};
      }
    }
  }
  return best;
}
}  // namespace crane
