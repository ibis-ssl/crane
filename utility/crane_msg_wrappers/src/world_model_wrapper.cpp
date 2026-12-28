// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "crane_msg_wrappers/world_model_wrapper.hpp"

#include <algorithm>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_physics/travel_time.hpp>
#include <range/v3/algorithm/max.hpp>
#include <range/v3/algorithm/min.hpp>
#include <range/v3/range/conversion.hpp>
#include <range/v3/view/filter.hpp>
#include <range/v3/view/take_while.hpp>
#include <range/v3/view/transform.hpp>
#include <rclcpp/rclcpp.hpp>

namespace crane
{

auto BallContact::update(bool is_contacted) -> void
{
  auto now = std::chrono::system_clock::now();
  if (is_contacted) {
    last_contact_end_time = now;
    if (not is_contacted_pre_frame) {
      last_contact_start_time = now;
    }
  } else {
    last_contact_start_time = last_contact_end_time;
  }
  is_contacted_pre_frame = is_contacted;
}

WorldModelWrapper::WorldModelWrapper(rclcpp::Node & node, bool setup_subscriber)
: point_checker(this)
{
  // ヒトサッカーの台数は超えないはず
  constexpr uint8_t MAX_ROBOT_NUM = 20;
  for (uint8_t i = 0; i < MAX_ROBOT_NUM; i++) {
    // IDはスロット番号で固定する。未検出のスロットもIDを持っていないと、
    // RobotInfo::id経由でスロットを参照する側（配列の添字に使うプランナーなど）が
    // すべて0番に化けて、0番ロボットの状態を壊す。
    auto our_robot = std::make_shared<RobotInfo>();
    our_robot->id = i;
    ours_.robots.emplace_back(std::move(our_robot));

    auto their_robot = std::make_shared<RobotInfo>();
    their_robot->id = i;
    theirs_.robots.emplace_back(std::move(their_robot));
  }

  if (setup_subscriber) {
    subscriber = node.create_subscription<crane_msgs::msg::WorldModel>(
      "/world_model", 10,
      [this](const crane_msgs::msg::WorldModel::SharedPtr msg) -> void { this->update(*msg); });
  }

  diagnostics_agg_sub_ = node.create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics_agg", 10,
    [this](const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) -> void {
      this->diagnosticsCallback(msg);
    });
}

WorldModelWrapper::~WorldModelWrapper() = default;

auto WorldModelWrapper::update(const crane_msgs::msg::WorldModel & world_model) -> void
{
  has_updated = true;
  latest_msg = world_model;
  for (auto & our_robot : ours_.robots) {
    our_robot->available_vision = false;
    our_robot->available_feedback = false;
  }

  for (auto & their_robot : theirs_.robots) {
    their_robot->available_vision = false;
    their_robot->available_feedback = false;
  }

  ours_.max_allowed_bots = world_model.our_max_allowed_bots;
  theirs_.max_allowed_bots = world_model.their_max_allowed_bots;

  ball_.fromMsg(world_model.ball_info);
  slack_config_.updateFromMsg(world_model.slack_config);
  ball_.ball_speed_hysteresis.update(ball_.vel.norm());
  ball_.side_hysteresis.update(ball_.pos.y());

  const auto now = rclcpp::Time(world_model.header.stamp);

  for (auto & robot : world_model.robot_info_ours) {
    auto & info = ours_.robots.at(robot.id);

    // IDは検出状態に依らず常に同期させる（未検出時に0へ化けるのを防ぐ）
    info->id = robot.id;
    info->available_vision = robot.available_vision;
    info->available_feedback = robot.available_feedback && !robot.has_error;
    info->available_hardware =
      robot_diagnostic_errors_.count(robot.id) == 0 || !robot_diagnostic_errors_[robot.id];

    updateRobotTimestamps(*info, robot, now);

    if (info->available()) {
      info->vision_detection_stamp = robot.vision.stamp;
      info->pose.pos << robot.pose.x, robot.pose.y;
      info->pose.theta = robot.pose.theta;
      info->vel.linear << robot.velocity.x, robot.velocity.y;
      info->ball_contact.update((info->kicker_center() - ball_.pos).norm() < 0.1);
      // ボールセンサは味方だけ
      info->ball_sensor = robot.ball_sensor;
      info->motor_temperatures = robot.motor_temperatures;
      if (robot.last_ball_sensor_stamp.sec == 0 && robot.last_ball_sensor_stamp.nanosec == 0) {
        info->ball_sensor_stamp = std::nullopt;
      } else {
        info->ball_sensor_stamp = rclcpp::Time(robot.last_ball_sensor_stamp, RCL_ROS_TIME);
      }
    } else {
      info->ball_contact.update(false);
    }
  }

  for (const auto & robot : world_model.robot_info_theirs) {
    auto & info = theirs_.robots.at(robot.id);

    // IDは検出状態に依らず常に同期させる（未検出時に0へ化けるのを防ぐ）
    info->id = robot.id;
    // 敵ロボットはビジョン検出のみで判定（診断情報なし）
    info->available_vision = robot.available_vision;
    info->available_hardware = true;  // 敵ロボットの診断情報はないため常にtrue
    info->available_feedback = true;  // 敵ロボットのフィードバックはないため常にtrue

    updateRobotTimestamps(*info, robot, now);

    if (info->available()) {
      info->ball_contact.update(
        robot.ball_contact.current_time == robot.ball_contact.last_contacted_time);
      info->pose.pos << robot.pose.x, robot.pose.y;
      info->pose.theta = robot.pose.theta;
      info->vel.linear << robot.velocity.x, robot.velocity.y;
      // todo : omega
    } else {
      info->ball_contact.update(false);
    }
  }

  ours_.goalie_id = world_model.our_goalie_id;
  theirs_.goalie_id = world_model.their_goalie_id;

  field_size_ << world_model.field_info.x, world_model.field_info.y;
  penalty_area_size_ << world_model.penalty_area_size.x, world_model.penalty_area_size.y;

  goal_size_ << world_model.goal_size.x, world_model.goal_size.y;
  goal_ << getOurSideSign() * fieldSize().x() * 0.5, 0.;

  if (onPositiveHalf()) {
    ours_.penalty_area.max_corner() << goal_.x(), goal_.y() + world_model.penalty_area_size.y / 2.;
    ours_.penalty_area.min_corner() << goal_.x() - world_model.penalty_area_size.x,
      goal_.y() - world_model.penalty_area_size.y / 2.;
  } else {
    ours_.penalty_area.max_corner() << goal_.x() + world_model.penalty_area_size.x,
      goal_.y() + world_model.penalty_area_size.y / 2.;
    ours_.penalty_area.min_corner() << goal_.x(), goal_.y() - world_model.penalty_area_size.y / 2.;
  }
  theirs_.penalty_area.max_corner()
    << std::max(-ours_.penalty_area.max_corner().x(), -ours_.penalty_area.min_corner().x()),
    ours_.penalty_area.max_corner().y();
  theirs_.penalty_area.min_corner()
    << std::min(-ours_.penalty_area.max_corner().x(), -ours_.penalty_area.min_corner().x()),
    ours_.penalty_area.min_corner().y();

  for (auto & callback : callbacks) {
    callback();
  }
}

auto WorldModelWrapper::getNearestRobotWithDistanceFromSegment(
  const Segment & segment, const RobotList & robots) const -> std::optional<RobotWithDistance>
{
  if (robots.empty()) {
    return std::nullopt;
  }
  auto nearest_robot = ranges::min(robots, [&segment](const auto & robot1, const auto & robot2) {
    return bg::distance(segment, robot1->pose.pos) < bg::distance(segment, robot2->pose.pos);
  });
  double min_distance = bg::distance(segment, nearest_robot->pose.pos);
  return std::make_optional<RobotWithDistance>({.robot = nearest_robot, .distance = min_distance});
}

auto WorldModelWrapper::getNearestRobotWithDistanceFromPoint(
  const Point & point, const RobotList & robots) const -> std::optional<RobotWithDistance>
{
  if (robots.empty()) {
    return std::nullopt;
  }
  auto nearest_robot = ranges::min(robots, [point](const auto & robot1, const auto & robot2) {
    return (robot1->pose.pos - point).norm() < (robot2->pose.pos - point).norm();
  });
  double min_distance = (nearest_robot->pose.pos - point).norm();
  return std::make_optional<RobotWithDistance>({.robot = nearest_robot, .distance = min_distance});
}

auto WorldModelWrapper::getBallPlacementTarget() const -> std::optional<Point>
{
  if (
    latest_msg.play_situation.command.value == crane_msgs::msg::PlaySituation::OUR_BALL_PLACEMENT or
    latest_msg.play_situation.command.value ==
      crane_msgs::msg::PlaySituation::THEIR_BALL_PLACEMENT) {
    const auto & referee = latest_msg.play_situation.referee_raw;
    if (referee.has_field & referee.DESIGNATED_POSITION_FIELD_SET) {
      const auto & designated_position = referee.designated_position;
      return Point(designated_position.x / 1000., designated_position.y / 1000.);
    }
  }
  return std::nullopt;
}

namespace
{
// 味方が止まっていても、線に近いと、ボールより先に触れるとみなされてパスが中断する。
// 要る距離はパスが長いほど広がり、2.2 m なら 0.4 m、2.4 m なら 0.6 m になる
constexpr double PASS_CLEARANCE = 0.6;
// 移動中は、これだけ余計に近づくことを許す。線のすぐそばからは、どちら側へも出られる
constexpr double PASS_MOVING_TOLERANCE = 0.1;
}  // namespace

auto WorldModelWrapper::isClearOfPass(const Point & from, const Point & to) const -> bool
{
  if (!pass_line) {
    return true;
  }
  if (getClosestPointAndDistance(to, *pass_line).distance < PASS_CLEARANCE) {
    return false;
  }
  // すでに範囲の中にいるなら、今より線に近づかずに出ていく動きだけを許す
  const double limit =
    std::min(PASS_CLEARANCE, getClosestPointAndDistance(from, *pass_line).distance);
  return bg::distance(Segment{from, to}, *pass_line) >= limit - PASS_MOVING_TOLERANCE;
}

auto WorldModelWrapper::getWaitPointOffPass(const Point & from) const -> Point
{
  if (!pass_line) {
    return from;
  }
  const auto closest = getClosestPointAndDistance(from, *pass_line);
  if (closest.distance >= PASS_CLEARANCE) {
    return from;
  }
  const Vector2 line = pass_line->second - pass_line->first;
  const Vector2 away =
    closest.distance > 1e-6 ? Vector2(from - closest.closest_point) : Vector2(-line.y(), line.x());
  // 線が少し動いても、また邪魔にならない余裕を足す
  return closest.closest_point + away.normalized() * (PASS_CLEARANCE + PASS_MOVING_TOLERANCE);
}

auto WorldModelWrapper::getBallPlacementArea(const double offset) const -> std::optional<Capsule>
{
  if (auto target = getBallPlacementTarget()) {
    return Capsule{.segment = Segment(ball_.pos, target.value()), .radius = 0.5 + offset};
  } else {
    return std::nullopt;
  }
}

auto WorldModelWrapper::getLargestGoalAngleRangeFromPoint(
  const Point from, const std::pair<Point, Point> & goal_posts,
  const RobotList & obstacle_robots) const -> GoalAngleRange
{
  Interval goal_range;

  if (goal_posts.first.x() < 0.) {
    goal_range.append(
      normalizeAngle(getAngle(goal_posts.first - from) + M_PI),
      normalizeAngle(getAngle(goal_posts.second - from) + M_PI));
  } else {
    goal_range.append(getAngle(goal_posts.first - from), getAngle(goal_posts.second - from));
  }

  for (auto & obstacle : obstacle_robots) {
    constexpr double MACHINE_RADIUS = 0.1;
    // シュートはロボットが寄せるより先に届くので、今の位置で遮りを見る
    const Point obstacle_pos = obstacle->pose.pos;
    const double distance = (obstacle_pos - from).norm();

    double center_angle = [&]() {
      if (goal_posts.first.x() < 0.) {
        return normalizeAngle(getAngle(obstacle_pos - from) + M_PI);
      } else {
        return getAngle(obstacle_pos - from);
      }
    }();
    // from がロボットに重なっているときは、ロボットのいる側の半分を塞ぐ
    const double diff_angle = std::asin(std::min(1.0, MACHINE_RADIUS / distance));

    goal_range.erase(center_angle - diff_angle, center_angle + diff_angle);
  }

  auto largest_interval = goal_range.getLargestInterval();

  double target_angle = [&]() {
    if (goal_posts.first.x() < 0.) {
      return normalizeAngle(
        getIntermediateAngle(largest_interval.first, largest_interval.second) - M_PI);
    } else {
      return getIntermediateAngle(largest_interval.first, largest_interval.second);
    }
  }();

  if (std::abs(getAngleDiff(largest_interval.second, largest_interval.first)) < 0.0001) {
    target_angle =
      getIntermediateAngle(getAngle(goal_posts.first - from), getAngle(goal_posts.second - from));
  }

  return {target_angle, getAngleDiff(largest_interval.second, largest_interval.first)};
}

auto WorldModelWrapper::getSlackTimeAt(
  const Point & intercept_point, const Vector2 & ball_velocity, double time,
  const RobotList & robots, const SlackTimeConfig & config) -> std::optional<SlackTimeResult>
{
  // https://www.youtube.com/live/bizGFvaVUIk?si=mFZqirdbKDZDttIA&t=1452

  if (robots.empty()) {
    return std::nullopt;
  }

  if (!std::isfinite(intercept_point.x()) || !std::isfinite(intercept_point.y())) {
    RCLCPP_WARN(
      rclcpp::get_logger("WorldModelWrapper"),
      "getSlackTimeAt: intercept_point is NaN, skipping processing");
    return std::nullopt;
  }

  // 各ロボットの到達時間を見積もり、最も早く着くロボットを選ぶ
  const RobotMotionProfile profile{config.robot_max_acceleration, config.robot_max_velocity};
  const InterceptApproach approach{
    .ball_velocity = ball_velocity, .circling_radius = config.circling_radius};
  auto best_robot = ranges::min(
    robots | ranges::views::transform([&](const auto & robot) {
      return std::make_pair(
        robot, evaluateIntercept(
                 intercept_point, time, robot->pose.pos, robot->vel.linear, profile, approach));
    }),
    ranges::less{}, [](const auto & pair) { return pair.second.robot_time; });

  double slack_time = best_robot.second.slack();
  if (!std::isfinite(slack_time)) {
    RCLCPP_WARN(
      rclcpp::get_logger("WorldModelWrapper"),
      "getSlackTimeAt: slack_time is NaN, skipping processing");
    return std::nullopt;
  }

  return std::make_optional<SlackTimeResult>(
    {.slack_time = slack_time,
     .intercept_point = intercept_point,
     .robot = best_robot.first,
     .ball_time = best_robot.second.ball_time,
     .robot_time = best_robot.second.robot_time});
}

auto WorldModelWrapper::getBallSequence(double t_horizon, double t_step)
  -> std::vector<std::pair<Point, double>>
{
  return ball_.getBallSequence(t_horizon, t_step);
}

auto WorldModelWrapper::getSlackInterceptPointAndSlackTimeArray(
  const RobotList & robots, const SlackTimeConfig & config) -> std::vector<SlackTimeResult>
{
  // 減速モデル（BallPhysicsModel）を使ってボールシーケンスを生成する。
  // 等速直線モデルとは異なり、実際のボールの減速を考慮した
  // インターセプト候補を計算できる。
  std::vector<std::pair<Point, double>> ball_sequence;
  if (ball_.isMoving(config.velocity_epsilon)) {
    ball_sequence = ball_.getBallSequence(config.time_horizon, config.time_step);
  } else {
    ball_sequence.emplace_back(ball_.pos, 0.0);
  }

  auto their_robots = theirs_.robotsWhere().available().get();

  return ball_sequence | ranges::views::filter([&](const auto & ball_state) {
           return (ball_state.first - ball_.pos).norm() < config.distance_horizon;
         }) |
         ranges::views::filter([&](const auto & ball_state) {
           return point_checker.isFieldInside(ball_state.first) &&
                  not point_checker.isPenaltyArea(ball_state.first);
         }) |
         ranges::views::take_while([&](const auto & ball_state) {
           auto nearest = getNearestRobotWithDistanceFromPoint(ball_state.first, their_robots);
           if (nearest.has_value()) {
             return nearest->distance > 0.2;
           } else {
             return true;
           }
         }) |
         ranges::views::transform([&](const auto & ball_state) -> std::optional<SlackTimeResult> {
           auto [p_ball, t_ball] = ball_state;
           // その点を通るときのボール速度を渡す。ボールの後ろから追う機体には、
           // 前へ回り込む時間が足される。
           auto slack =
             getSlackTimeAt(p_ball, ball_.getPredictedVelocity(t_ball), t_ball, robots, config);
           if (slack) {
             // 余裕を足した値を slack_time に入れる。足したぶんは margin に残す。
             slack->margin = config.slack_time_offset;
             slack->slack_time += slack->margin;
           }
           return slack;
         }) |
         ranges::views::filter([&](const auto & opt_slack) {
           return opt_slack.has_value() && point_checker.isFieldInside(opt_slack->intercept_point);
         }) |
         ranges::views::transform([](const auto & opt_pair) { return opt_pair.value(); }) |
         ranges::to<std::vector>();
}

auto WorldModelWrapper::getMinMaxSlackInterceptPointAndSlackTime(
  const RobotList & robots, const SlackTimeConfig & config)
  -> std::pair<std::optional<SlackTimeResult>, std::optional<SlackTimeResult>>
{
  auto slack_times = getSlackInterceptPointAndSlackTimeArray(robots, config);
  if (ranges::empty(slack_times)) {
    return {std::nullopt, std::nullopt};
  }

  // min_slackは時系列で最初に到達可能な位置（ボール軌道上で最もボールに近い）
  // slack_timesはボール軌道の時系列順にソートされているため、
  // 最初に見つかった正のslack時間がボールに最も近い受取可能位置となる
  std::optional<SlackTimeResult> min_slack = std::nullopt;
  for (const auto & slack : slack_times) {
    if (slack.slack_time > 0.0) {
      min_slack = slack;
      break;
    }
  }

  auto max_slack = ranges::max(
    slack_times, ranges::less{}, [](const auto & opt_pair) { return opt_pair.slack_time; });

  return {min_slack, max_slack};
}

auto WorldModelWrapper::getPenaltyAreaCorners(double offset_x, double offset_y) const
  -> std::tuple<Point, Point, Point, Point>
{
  // ディフェンスエリアを囲みし4つの点
  Point p1;
  p1 << goal_.x() + std::copysign(0.5, goal_.x()), penalty_area_size_.y() * 0.5 + offset_y;
  Point p2 = p1;
  if (goal_.x() > 0) {
    p2.x() -= (penalty_area_size_.x() + offset_x + 0.5);
  } else {
    p2.x() += (penalty_area_size_.x() + offset_x + 0.5);
  }

  Point p3(p2.x(), -p2.y());
  Point p4(p1.x(), p3.y());
  return {p1, p2, p3, p4};
}

auto WorldModelWrapper::getIntersectionOurPenaltyArea(
  const Segment & target_segment, double offset_x, double offset_y) const -> std::optional<Point>
{
  auto [p1, p2, p3, p4] = getPenaltyAreaCorners(offset_x, offset_y);
  if (
    auto intersections = getIntersections(Segment{p1, p2}, target_segment);
    not intersections.empty()) {
    return intersections[0];
  } else if (
    intersections = getIntersections(Segment{p2, p3}, target_segment); not intersections.empty()) {
    return intersections[0];
  } else if (
    intersections = getIntersections(Segment{p3, p4}, target_segment); not intersections.empty()) {
    return intersections[0];
  } else if (
    intersections = getIntersections(Segment{p4, p1}, target_segment); not intersections.empty()) {
    return intersections[0];
  } else {
    return std::nullopt;
  }
}
auto WorldModelWrapper::getForwardDefenseRatio(const Segment & ball_line) const
  -> std::optional<double>
{
  const Vector2 segment_vec = (ball_line.second - ball_line.first).normalized();
  const auto ball_line_long_behind = Segment(ball_line.first - segment_vec * 20, ball_line.second);
  const auto ball_line_long_forward = Segment(ball_line.first, ball_line.second + segment_vec * 20);

  const auto intersect_to_penalty_area =
    getIntersectionOurPenaltyArea(ball_line_long_forward, 0.0, 0.0);
  if (not intersect_to_penalty_area) {
    return std::nullopt;
  }

  const auto intersect_to_field_area =
    getIntersectionOurPenaltyArea(ball_line_long_behind, 0.0, 0.0);
  if (not intersect_to_field_area) {
    return std::nullopt;
  }

  double distance_ball_to_penalty_area = bg::distance(ball_.pos, intersect_to_penalty_area.value());
  double distance_ball_to_field_area = bg::distance(ball_.pos, intersect_to_field_area.value());
  double distance_sum = distance_ball_to_penalty_area + distance_ball_to_field_area;

  // ボールからペナルティエリアまでの距離が小さいほど大きな値が返る。
  return distance_ball_to_field_area / distance_sum;
}

auto WorldModelWrapper::diagnosticsCallback(
  const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) -> void
{
  for (const auto & status : msg->status) {
    // 診断名の形式: "SSL_System/Team/Robot_X/..."
    std::string name = status.name;
    size_t robot_pos = name.find("Robot_");
    if (robot_pos != std::string::npos) {
      size_t id_start = robot_pos + 6;  // "Robot_"の長さ
      size_t id_end = name.find("/", id_start);
      if (id_end == std::string::npos) {
        id_end = name.length();
      }
      std::string id_str = name.substr(id_start, id_end - id_start);
      try {
        uint8_t robot_id = static_cast<uint8_t>(std::stoi(id_str));

        if (status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR) {
          robot_diagnostic_errors_[robot_id] = true;
        } else if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
          robot_diagnostic_errors_[robot_id] = false;
        }
        // WARNの場合は現状を維持（エラーとして扱わない）
      } catch (const std::exception &) {
        // IDのパースに失敗した場合は無視
      }
    }
  }
}

auto WorldModelWrapper::updateRobotTimestamps(
  RobotInfo & info, const crane_msgs::msg::RobotInfo & robot_msg, const rclcpp::Time & now) -> void
{
  if (
    robot_msg.last_tracker_detection_stamp.sec > 0 ||
    robot_msg.last_tracker_detection_stamp.nanosec > 0) {
    info.last_tracker_detection_stamp = rclcpp::Time(robot_msg.last_tracker_detection_stamp);
  } else {
    info.last_tracker_detection_stamp = std::nullopt;
  }

  if (
    robot_msg.last_feedback_detection_stamp.sec > 0 ||
    robot_msg.last_feedback_detection_stamp.nanosec > 0) {
    info.last_feedback_detection_stamp = rclcpp::Time(robot_msg.last_feedback_detection_stamp);
  } else {
    info.last_feedback_detection_stamp = std::nullopt;
  }

  constexpr double TRACKER_TIMEOUT_SEC = 0.1;
  if (info.last_tracker_detection_stamp.has_value()) {
    auto elapsed = (now - *info.last_tracker_detection_stamp).seconds();
    info.available_tracker = (elapsed < TRACKER_TIMEOUT_SEC);
  } else {
    info.available_tracker = false;
  }
}
}  // namespace crane
