// Copyright (c) 2024 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <crane_robot_skills/ball_approach.hpp>
#include <crane_robot_skills/receive.hpp>
#include <iomanip>
#include <iostream>
#include <ostream>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <string>

namespace
{
bool isValidPoint(const crane::Point & p) { return std::isfinite(p.x()) && std::isfinite(p.y()); }

/// ボール軌道線分を味方ペナルティエリア（+offset）でクリップ。
/// seg.first（ボール現在位置）がPA外のとき、PA侵入点で切り詰めて返す。
/// 交差しない場合はそのまま返す。
crane::Segment clipSegmentAtPenaltyArea(
  const crane::Segment & seg, const crane::Box & penalty_area, double offset)
{
  using crane::Point;
  using crane::Segment;
  const double xmin = penalty_area.min_corner().x() - offset;
  const double xmax = penalty_area.max_corner().x() + offset;
  const double ymin = penalty_area.min_corner().y() - offset;
  const double ymax = penalty_area.max_corner().y() + offset;

  // ボール自体がPA内の場合はクリップしない（上流ガードで対処）
  if (
    seg.first.x() >= xmin && seg.first.x() <= xmax && seg.first.y() >= ymin &&
    seg.first.y() <= ymax) {
    return seg;
  }

  // 拡張PAの4辺との交点を求め、seg.firstに最も近いものをカット点とする
  const std::array<Segment, 4> edges = {{
    {Point(xmin, ymin), Point(xmax, ymin)},
    {Point(xmax, ymin), Point(xmax, ymax)},
    {Point(xmax, ymax), Point(xmin, ymax)},
    {Point(xmin, ymax), Point(xmin, ymin)},
  }};

  double min_dist = std::numeric_limits<double>::max();
  Point clip_point = seg.second;
  bool found = false;
  for (const auto & edge : edges) {
    for (const auto & p : crane::getIntersections(seg, edge)) {
      double d = (p - seg.first).norm();
      if (d < min_dist) {
        min_dist = d;
        clip_point = p;
        found = true;
      }
    }
  }
  return found ? Segment(seg.first, clip_point) : seg;
}
}  // namespace

namespace crane::skills
{
Status Receive::update()
{
  if (const char * p = std::getenv("CRANE_RX_POLICY")) setParameter("policy", std::string(p));  // TMP比較用
  if (getParameter<std::string>("policy") == "approach") {
    return updateWithApproach();
  }

  // ボール方向が90度以上変わったら前フレームインターセプト位置をリセット
  // (Sumatra BallInterceptor参考: 大きな方向変化は新規インターセプト位置を採用)
  if (prev_interception_point_) {
    constexpr double BALL_SPEED_RESET_THRESHOLD = 0.5;  // リセット判定の最低ボール速度 [m/s]
    constexpr double PREV_DIST_RESET_THRESHOLD = 0.1;   // リセット判定の最低距離 [m]
    auto ball_vel = world_model()->ball().vel;
    double ball_speed = ball_vel.norm();
    Vector2 to_prev = prev_interception_point_.value() - world_model()->ball().pos;
    double prev_dist = to_prev.norm();
    if (ball_speed > BALL_SPEED_RESET_THRESHOLD && prev_dist > PREV_DIST_RESET_THRESHOLD) {
      double cos_angle = (ball_vel / ball_speed).dot(to_prev / prev_dist);
      if (cos_angle < 0.0) {  // 90度以上の方向変化
        prev_interception_point_ = std::nullopt;
      }
    }
  }

  auto offset = [&]() -> Point {
    Point offset(0, 0);
    if (getParameter<bool>("enable_software_bumper")) {
      command->addPlanningFactor("Receive", "enable software bumper");
      // ボール到着まで残り<software_bumper_start_time>秒になったら、ボール速度方向に少し加速して衝撃を和らげる
      double ball_speed = world_model()->ball().vel.norm();
      if (
        robot()->getDistance(world_model()->ball().pos) <
        ball_speed * getParameter<double>("software_bumper_start_time")) {
        command->setMaxVelocity(
          "ボールから逃げ切らないようにするため、速度の0.5倍に制限", ball_speed * 0.5);
        // ボールが 0.5 秒で進むぶんだけ、進行方向へオフセットする
        offset += world_model()->ball().getPredictedPosition(0.5) - world_model()->ball().pos;
      }
    }
    if (getParameter<bool>("enable_active_receive")) {
      command->addPlanningFactor("Receive", "enable active receive");
      if (world_model()->ball().isMovingTowards(robot()->pose.pos, 2.0, 0.5)) {
        offset += (world_model()->ball().pos - robot()->pose.pos);
        double distance = (world_model()->ball().pos - robot()->pose.pos).norm();
        command->setMaxVelocity("Receive::active_receive", distance);
      }
    }
    return offset;
  }();

  // Base interception point before offset (also draws candidate visuals inside)
  Point base_interception_point = getInterceptionPointWithEnemyAvoidance();
  Point interception_point = base_interception_point + offset;

  // Minimal HUD near robot: policy only
  visualizer->text()
    .position(robot()->pose.pos + Vector2(0.0, 0.35))
    .text(std::string("Receive[") + getParameter<std::string>("policy") + "]")
    .fontSize(60)
    .fill("white")
    .textAnchor("middle")
    .build();

  // Offset arrow (from base to final) for clarity
  if (getParameter<bool>("viz_offset_arrow")) {
    Vector2 off_vec = interception_point - base_interception_point;
    if (off_vec.squaredNorm() > 1e-6) {
      visualizer->arrow(base_interception_point, off_vec, off_vec.norm(), "cyan", 8);
    }
  }

  if (getParameter<bool>("enable_redirect")) {
    command->addPlanningFactor("Receive", "enable redirect");
    Point redirect_target = getParameter<Point>("redirect_target");
    auto target_angle = [&]() {
      Vector2 to_ball = world_model()->ball().pos - interception_point;
      Vector2 to_target = redirect_target - interception_point;
      // ボールとターゲットの角度の中間角を求める（暫定実装）
      return getIntermediateAngle(getAngle(to_ball), getAngle(to_target));
    }();
    command->dribble(0.0)
      .setKickStraightTargetSpeed(getParameter<double>("redirect_kick_speed"))
      .setTargetTheta(target_angle);

    // Redirect preview (incoming and outgoing directions)
    if (getParameter<bool>("viz_redirect_preview")) {
      Vector2 in_vec = interception_point - world_model()->ball().pos;
      if (in_vec.norm() < 1e-6 && world_model()->ball().vel.norm() > 1e-6) {
        in_vec =
          interception_point - (interception_point - world_model()->ball().vel.normalized() * 0.3);
      }
      Vector2 out_vec = redirect_target - interception_point;
      if (in_vec.norm() > 1e-6) {
        visualizer->arrow(
          interception_point - in_vec.normalized() * 0.35, in_vec.normalized(), 0.35, "red", 10);
      }
      if (out_vec.norm() > 1e-6) {
        visualizer->arrow(interception_point, out_vec.normalized(), 0.6, "lime", 10);
      }
    }
  } else {
    command->lookAtBall().kickStraight(0.);
    // ソフトバンパーと同条件（有効かつボール接近）でドリブラー(既定0.3)を回しトラップ性を高める。
    // software_bumper を切る側（Attacker/ball_placement）は条件不成立で挙動不変。
    // 発火時のみ withDribble し、親がこの周期に設定した dribble を else 側で上書きしない。
    // 止めたボールは遅いので、触れている間は距離だけで判定して回し続ける。
    constexpr double TRAPPED_BALL_DISTANCE = 0.15;
    const double ball_speed = world_model()->ball().vel.norm();
    if (
      getParameter<bool>("enable_software_bumper") &&
      robot()->getDistance(world_model()->ball().pos) <
        std::max(
          ball_speed * getParameter<double>("software_bumper_start_time"), TRAPPED_BALL_DISTANCE)) {
      command->withDribble(getParameter<double>("dribble_power"));
      command->addPlanningFactor("Receive", "dribbler ON (ボール接近・トラップ)");
    }
  }
  command->setDribblerTargetPosition(interception_point).disableBallAvoidance();

  return Status::RUNNING;
}

Status Receive::updateWithApproach()
{
  const auto & ball = world_model()->ball();
  const auto & slack_config = world_model()->getSlackConfig();
  const auto enemies = world_model()->theirs().robotsWhere().available().get();

  BallApproachConfig config;
  config.profile.max_acceleration = slack_config.robot_max_acceleration;
  config.profile.max_velocity = slack_config.robot_max_velocity;
  config.circling_radius = slack_config.circling_radius;

  BallApproachInput input;
  input.ball_position = [&](double t) { return ball.getPredictedPosition(t); };
  input.ball_velocity = [&](double t) { return Vector2(ball.getPredictedVelocity(t)); };
  input.ball_stop_time = ball.isMoving(slack_config.velocity_epsilon) ? ball.getStopTime() : 0.0;
  input.robot_position = robot()->pose.pos;
  input.robot_velocity = robot()->vel.linear;
  input.previous_contact = prev_contact_;
  const bool redirect = getParameter<bool>("enable_redirect");
  if (redirect) {
    input.redirect_target = getParameter<Point>("redirect_target");
    input.redirect_speed = getParameter<double>("redirect_kick_speed");
  }
  input.is_allowed = [&](const Point & p) {
    return world_model()->point_checker.isFieldInside(p) &&
           !world_model()->point_checker.isPenaltyArea(p);
  };
  input.is_blocked = [&](const Point & p) {
    constexpr double BLOCKING_DISTANCE = 0.2;
    const auto nearest = world_model()->getNearestRobotWithDistanceFromPoint(p, enemies);
    return nearest.has_value() && nearest->distance < BLOCKING_DISTANCE;
  };

  const auto plan = planBallTrap(input, config);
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
  if (getParameter<bool>("viz_candidates")) {
    std::ostringstream label;
    label << std::fixed << std::setprecision(2) << plan->slack() << "s";
    visualizer->doubleCircle(plan->contact, 0.06, 0.09, "#ffffff", "#222", 8);
    visualizer->drawCenteredLabel(plan->contact + Vector2(0.0, -0.18), label.str(), "white", 60);
  }
  return Status::RUNNING;
}

Point Receive::getInterceptionPoint() const
{
  Segment ball_line = world_model()->ball().getTrajectorySegmentByDistance(10.0);
  // 味方ペナルティエリアで軌道をクリップし、PA内候補点を事前排除する
  ball_line = clipSegmentAtPenaltyArea(ball_line, world_model()->getOurPenaltyArea(), 0.1);
  Point closest_point = getClosestPointAndDistance(robot()->pose.pos, ball_line).closest_point;

  // Optionally draw ball trajectory thin and semi-transparent for both policies
  if (getParameter<bool>("viz_ball_traj")) {
    visualizer->drawLine(ball_line.first, ball_line.second, "#00aaff", 6, 0.5);
  }

  if (!isValidPoint(closest_point)) {
    RCLCPP_WARN(
      rclcpp::get_logger("Receive"), "closest_point is NaN, falling back to robot position");
    command->addPlanningFactor(
      "Receive", "closest_pointがNaN値のため、ロボット位置をフォールバック使用");
    closest_point = robot()->pose.pos;
  }

  if (robot()->getDistance(closest_point) < 0.1) {
    command->addPlanningFactor(
      "Receive", "ロボットがclosest_pointに十分近いため、closest policyを強制適用");
    return closest_point;
  }

  std::string policy = getParameter<std::string>("policy");
  command->addPlanningFactor("Receive::policy", policy);

  if (
    policy.ends_with("slack") &&
    world_model()->ball().vel.norm() > world_model()->getSlackConfig().velocity_epsilon) {
    auto slack_times = world_model()->getSlackInterceptPointAndSlackTimeArray({robot()});
    // Slack color mapper: [-0.5, 0, +0.5] -> red, yellow, green
    auto slackColor = [](double s) -> std::string {
      double v = std::clamp(s, -0.5, 0.5);
      double t = (v + 0.5) / 1.0;
      int r = 0;
      int g = 0;
      if (t < 0.5) {
        // red (255,0,0) to yellow (255,255,0)
        double k = t / 0.5;
        r = 255;
        g = static_cast<int>(255 * k);
      } else {
        // yellow (255,255,0) to green (0,200,0)
        double k = (t - 0.5) / 0.5;
        r = static_cast<int>(255 * (1.0 - k));
        g = static_cast<int>(255 - 55 * k);  // 255 -> ~200
      }
      std::ostringstream oss;
      oss << "rgb(" << r << "," << g << ",0)";
      return oss.str();
    };

    // マイナスのスラックタイム、NaN値、味方PA内の候補点を削除
    slack_times.erase(
      std::remove_if(
        slack_times.begin(), slack_times.end(),
        [&](const auto & slack) {
          return slack.slack_time < 0 || !isValidPoint(slack.intercept_point) ||
                 world_model()->point_checker.isFriendPenaltyArea(slack.intercept_point, 0.1);
        }),
      slack_times.end());

    if (slack_times.empty()) {
      // ボール停止予測位置へ先回りする（減速モデル対応フォールバック）
      const auto & ball = world_model()->ball();
      double stop_time = ball.getStopTime();
      Point stop_pos = ball.getPredictedPosition(stop_time);
      if (
        isValidPoint(stop_pos) && world_model()->point_checker.isFieldInside(stop_pos) &&
        !world_model()->point_checker.isPenaltyArea(stop_pos)) {
        command->addPlanningFactor(
          "Receive", "WARN: [Receive] slack_timesが空のため、ボール停止予測位置にフォールバック");
        return stop_pos;
      }

      // フィールド外またはNaN値の場合は従来の closest point フォールバック
      command->addPlanningFactor(
        "Receive", "WARN: [Receive] 停止予測位置が無効のため、closest pointにフォールバック");
      Point fallback_point = getClosestPointAndDistance(robot()->pose.pos, ball_line).closest_point;
      if (!isValidPoint(fallback_point)) {
        command->addPlanningFactor(
          "Receive", "WARN: [Receive] fallback_pointもNaN値のため、ロボット位置を使用");
        RCLCPP_WARN(
          rclcpp::get_logger("Receive"),
          "fallback_point is also NaN, falling back to robot position");
        return robot()->pose.pos;
      }
      return fallback_point;
    }

    auto [min_slack, max_slack] = std::minmax_element(
      slack_times.begin(), slack_times.end(),
      [](const auto & a, const auto & b) { return a.slack_time < b.slack_time; });
    // Draw candidate points colored by slack
    if (getParameter<bool>("viz_candidates")) {
      for (const auto & s : slack_times) {
        visualizer->drawStyledCircle(
          s.intercept_point, 0.06, slackColor(s.slack_time), 0.6, "black", 0.3, 4);
      }
    }

    Point selected_point;
    double selected_slack = 0.0;
    if (policy == "max_slack" && max_slack != slack_times.end()) {
      selected_point = max_slack->intercept_point;
      selected_slack = max_slack->slack_time;
    } else if (policy == "min_slack" && min_slack != slack_times.end()) {
      selected_point = min_slack->intercept_point;
      selected_slack = min_slack->slack_time;
    } else {
      selected_point = world_model()->ball().pos;
    }

    // 選択されたポイントのNaN値チェック
    if (!isValidPoint(selected_point)) {
      std::string message = "WARN: [Receive] selected_pointがNaN値のため、ロボット位置を使用";
      RCLCPP_WARN(
        rclcpp::get_logger("Receive"), "selected_point is NaN, falling back to robot position");
      command->addPlanningFactor("Receive", message);
      return robot()->pose.pos;
    }

    // 前フレーム位置の安定化ボーナス（Sumatra BallInterceptor参考）
    if (prev_interception_point_) {
      double dist_to_prev = (selected_point - prev_interception_point_.value()).norm();
      constexpr double STABILITY_DISTANCE_THRESHOLD = 0.5;  // 0.5m以内なら前回位置を優先
      if (dist_to_prev < STABILITY_DISTANCE_THRESHOLD) {
        selected_point = prev_interception_point_.value();
      }
    }
    prev_interception_point_ = selected_point;

    // Emphasize selected point with double circle and small label
    if (getParameter<bool>("viz_candidates")) {
      visualizer->doubleCircle(selected_point, 0.06, 0.09, "#ffffff", "#222", 8);
      std::ostringstream ss;
      if (policy == "max_slack") ss << "max ";
      if (policy == "min_slack") ss << "min ";
      ss << std::fixed << std::setprecision(2) << selected_slack << "s";
      visualizer->drawCenteredLabel(selected_point + Vector2(0.0, -0.18), ss.str(), "white", 60);
    }
    return selected_point;

  } else if (policy == "closest") {
    // Highlight closest point slightly and annotate
    visualizer->labeledCircle(closest_point, 0.06, "closest", "#222", "white", 6, 50);
    return closest_point;
  } else {
    throw std::runtime_error("Invalid policy for Receive::getInterceptionPoint: " + policy);
  }
}

bool Receive::isEnemyBlockingPassLine(const Point & interception_point) const
{
  Segment pass_line{world_model()->ball().pos, interception_point};
  auto enemy_robots = world_model()->theirs().robotsWhere().available().get();

  if (
    auto nearest_enemy =
      world_model()->getNearestRobotWithDistanceFromSegment(pass_line, enemy_robots);
    nearest_enemy.has_value()) {
    constexpr double BLOCKING_THRESHOLD = 0.3;  // 敵がパスラインから0.3m以内
    return nearest_enemy->distance < BLOCKING_THRESHOLD;
  }
  return false;
}

Point Receive::getInterceptionPointWithEnemyAvoidance() const
{
  Point base_point = getInterceptionPoint();

  if (!isEnemyBlockingPassLine(base_point)) {
    return base_point;  // 敵がいなければそのまま
  }

  // 敵が割り込んでいる場合、Slack Timeベースで代替位置を探す
  auto slack_times = world_model()->getSlackInterceptPointAndSlackTimeArray({robot()});

  std::vector<WorldModelWrapper::SlackTimeResult> valid_points;
  for (const auto & slack : slack_times) {
    if (
      slack.slack_time > 0 && isValidPoint(slack.intercept_point) &&
      !isEnemyBlockingPassLine(slack.intercept_point)) {
      valid_points.push_back(slack);
    }
  }

  if (valid_points.empty()) {
    command->addPlanningFactor("Receive", "敵割り込み: 有効な代替位置なし");
    return base_point;  // 代替がなければ元の位置を維持
  }

  // 最もSlack Timeが大きい位置を選択
  auto best = std::max_element(
    valid_points.begin(), valid_points.end(),
    [](const auto & a, const auto & b) { return a.slack_time < b.slack_time; });

  command->addPlanningFactor("Receive", "敵割り込み: 代替位置に移動");

  // 可視化: 敵割り込み警告マーカー
  if (getParameter<bool>("viz_enemy_block")) {
    visualizer->drawCircle(base_point, 0.08, "red", 0.7, 8);
    visualizer->drawCircle(best->intercept_point, 0.08, "lime", 0.7, 8);
  }

  return best->intercept_point;
}
}  // namespace crane::skills
