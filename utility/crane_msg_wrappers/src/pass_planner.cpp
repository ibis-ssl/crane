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
#include <vector>

namespace crane
{
namespace
{
/// 味方が経路を横切るかを調べるとき、受領点の手前で除く長さ [m]。
/// 終端まで含めると、受領点の近くに味方が立っているだけで候補が消える
/// （563 候補中 427 がこれで落ちた）。終端は、受け手と味方のどちらが先に着くかで見る。
constexpr double RECEIVE_POINT_CLEARANCE = 0.6;

// 蹴るまでの時間の見積もり。TIGERs との対戦 4 試合で、確定からキックまでを測れた 32 回の
// 中央値は 0.84 秒。ボールの後ろまでの距離ごとの中央値は次のとおりで、下の式と 0.1 秒以内で合う。
//   0.04 m -> 0.47 秒 / 0.16 m -> 0.80 秒 / 0.29 m -> 0.99 秒
constexpr double KICKING_DISTANCE = 0.11;      // 蹴るときの、ボールと出し手の中心の距離 [m]
constexpr double KICK_PREPARATION_TIME = 0.3;  // 向きを合わせて蹴るまで [s]
constexpr double MAX_KICK_LEAD_TIME = 1.0;     // これより先の敵の動きは読めない [s]

/// 受け手より先に、別の味方がボールに触れるか。
///
/// lead_time 以上の差で、ボールより先に経路へ入れる味方がいるか、受け手より先に受領点へ
/// 着ける味方がいれば true。
/// 後者をボールの到達時刻と比べると、受け手が間に合う点まで落ちて候補がなくなる。
auto friendWouldReachFirst(
  const WorldModelWrapper & world_model, const Point & origin, const Point & target,
  const StraightPassFlight & flight, int kicker_id, int receiver_id, double receiver_travel_time,
  const ReceiveFeasibilityParams & params, double lead_time, double kick_lead_time) -> bool
{
  const double pass_distance = (target - origin).norm();
  const double ball_time =
    rollingTravelTime(pass_distance, flight.initial_speed, flight.deceleration);
  if (!std::isfinite(ball_time) || ball_time <= 0.0) {
    return false;
  }
  // 停止状態から動いて止まるまでに、この時間で進める最大距離。届かない味方を先に除く
  // 受領点への先着は受け手と同じ能力で比べる。途中の横切りは、ほかの役割の指令で動く味方
  // なので、指令の上限で見積もる
  constexpr auto CROSSING = motion_profiles::PASS_RECEIVER;
  const double max_reach = 0.25 * CROSSING.max_acceleration * ball_time * ball_time;
  const Segment pass_line{origin, target};
  const auto friends = world_model.ours().robotsWhere().available().excludeGoalie().get();
  return std::ranges::any_of(friends, [&](const auto & robot) {
    const int id = static_cast<int>(robot->id);
    // 蹴るまでに動くぶん
    const Vector2 movement = robot->vel.linear * kick_lead_time;
    if (
      id == kicker_id || id == receiver_id ||
      getClosestPointAndDistance(robot->pose.pos, pass_line).distance >
        max_reach + movement.norm()) {
      return false;
    }
    const auto crosses_from = [&](const Point & position) {
      return straightPassInterceptionSlack(
               origin, target, flight, position, robot->vel.linear, CROSSING.max_acceleration,
               CROSSING.max_velocity,
               PassPathRange{0.0, pass_distance - RECEIVE_POINT_CLEARANCE}) <= -lead_time;
    };
    if (
      crosses_from(robot->pose.pos) ||
      (kick_lead_time > 0.0 && crosses_from(robot->pose.pos + movement))) {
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

auto estimateKickLeadTime(
  WorldModelWrapper & world_model, const Point & origin, int kicker_id, const Point & receive_point)
  -> double
{
  const auto kicker = world_model.getOurRobot(static_cast<uint8_t>(kicker_id));
  const Vector2 to_target = receive_point - origin;
  const double distance = to_target.norm();
  const Point kick_position =
    distance > 1e-6 ? Point(origin - to_target / distance * KICKING_DISTANCE) : origin;
  const double approach_time = getTravelTime(
    kicker->pose.pos, kicker->vel.linear, kick_position, motion_profiles::FRIEND_INTERCEPT);
  return std::clamp(approach_time + KICK_PREPARATION_TIME, 0.0, MAX_KICK_LEAD_TIME);
}

auto evaluatePass(
  WorldModelWrapper & world_model, const Point & origin, int kicker_id, int receiver_id,
  const Point & receive_point, const PassPlannerConfig & config) -> PassEvaluation
{
  auto params = config.feasibility;
  params.ball_deceleration = world_model.ball().getPhysicsModel()->getDeceleration();
  // 受け手は、蹴るのを待たずに走り出せる
  params.margin -= config.kick_lead_time;
  const auto receiver = world_model.getOurRobot(static_cast<uint8_t>(receiver_id));

  PassEvaluation result;
  result.kick_lead_time = config.kick_lead_time;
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
      result.flight.receiver_travel_time, params, config.friend_lead_time, config.kick_lead_time)) {
    result.failure = PassFailure::FRIEND_FIRST;
  }
  if (result.failure != PassFailure::NONE) {
    return result;
  }
  result.feasible = true;
  PassRatingConfig rating_config;
  rating_config.straight_flight = flight;
  rating_config.kick_lead_time = config.kick_lead_time;
  result.rating = ratePassCandidate(&world_model, origin, receive_point, rating_config);
  return result;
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

  // 迎撃の点は、敵の余裕 [s] を slack_scale で割って 0〜1 に収めたもの
  const double min_intercept_score = config.min_enemy_slack / PassRatingConfig{}.slack_scale;
  auto candidate_config = config;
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
      candidate_config.kick_lead_time = estimateKickLeadTime(world_model, origin, kicker_id, point);
      const auto evaluation = evaluatePass(
        world_model, origin, kicker_id, static_cast<int>(receiver->id), point, candidate_config);
      if (
        evaluation.isAcceptable(config.min_score) &&
        evaluation.rating.intercept_score >= min_intercept_score &&
        (!best || evaluation.rating.score > best->evaluation.rating.score)) {
        best = PassCandidate{static_cast<int>(receiver->id), point, evaluation};
      }
    }
  }
  return best;
}
}  // namespace crane
