// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_robot_skills/kick.hpp>
#include <crane_robot_skills/kick_old.hpp>
#include <crane_robot_skills/line_kick.hpp>
#include <crane_sessions/kick_bench_session.hpp>
#include <crane_utils/package.hpp>
#include <cstdlib>
#include <format>
#include <stdexcept>

namespace crane
{
namespace
{
auto benchLogger() -> rclcpp::Logger { return rclcpp::get_logger("KickBenchSession"); }

constexpr double OMEGA_LIMIT = 10.0;
constexpr double TARGET_DISTANCE = 3.0;  // キック目標までの距離。方向が変わらないよう毎周期置き直す
constexpr double MOVE_TIMEOUT_SEC = 8.0;
constexpr double SETTLE_SEC = 0.4;
constexpr double REST_SEC = 0.3;
constexpr double HEADING_STUCK_SEC = 1.0;
constexpr double TOUCH_DISTANCE = 0.1065;  // 機体の半径 0.09 + ボールの半径 0.0215 より 5 mm 内側
constexpr double RECORD_AFTER_TOUCH_SEC = 0.1;  // 触れた瞬間の速度を集計できるだけ残す
constexpr int MAX_CONSECUTIVE_FAILURES = 3;
constexpr double RESUME_WINDOW_SEC = 20.0;

// 通信の途切れで機体が一時的に利用不可になると、割り当てが外れてセッションが作り直される。
// 作り直されても続きの試行から再開できるよう、進み具合をインスタンスの外に置く
struct Progress
{
  std::string scenario;
  size_t trial_index = 0;
  double updated_at = 0.0;
};
std::optional<Progress> progress;

auto toPoint(const YAML::Node & node) -> Point
{
  return Point(node[0].as<double>(), node[1].as<double>());
}

auto phaseName(KickBenchSession::Phase phase) -> const char *
{
  switch (phase) {
    case KickBenchSession::Phase::IDLE:
      return "IDLE";
    case KickBenchSession::Phase::MOVE:
      return "MOVE";
    case KickBenchSession::Phase::RUN:
      return "RUN";
    case KickBenchSession::Phase::REST:
      return "REST";
    case KickBenchSession::Phase::FINISHED:
      return "FINISHED";
  }
  return "";
}
}  // namespace

auto loadKickBenchConfig(const std::string & path) -> KickBenchConfig
{
  const YAML::Node root = YAML::LoadFile(path);
  KickBenchConfig config;
  config.robot_id = static_cast<uint8_t>(root["robot_id"].as<int>());
  if (const auto bounds = root["bounds"]) {
    config.bounds = Box(toPoint(bounds["min"]), toPoint(bounds["max"]));
  }

  std::map<std::string, std::vector<KickBenchTrial>> trial_sets;
  for (const auto & set : root["trial_sets"]) {
    for (const auto & node : set.second) {
      KickBenchTrial trial;
      trial.label = node["label"].as<std::string>();
      trial.ball = toPoint(node["ball"]);
      if (node["ball_velocity"]) trial.ball_velocity = toPoint(node["ball_velocity"]);
      trial.kick_angle = deg2rad(node["kick_deg"].as<double>());
      trial.robot = toPoint(node["robot"]);
      // 既定ではボールを向いて始める
      trial.robot_theta = node["robot_deg"] ? deg2rad(node["robot_deg"].as<double>())
                                            : getAngle(trial.ball - trial.robot);
      trial.duration_sec = node["duration_sec"].as<double>();
      const Point ball_end = trial.ball + trial.ball_velocity * trial.duration_sec;
      if (
        !isInBox(config.bounds, trial.robot) || !isInBox(config.bounds, trial.ball) ||
        !isInBox(config.bounds, ball_end)) {
        throw std::runtime_error("試行 " + trial.label + " の機体かボールが bounds の外に出ます");
      }
      trial_sets[set.first.as<std::string>()].push_back(trial);
    }
  }
  for (const auto & entry : root["scenarios"]) {
    const auto name = entry.first.as<std::string>();
    const auto & node = entry.second;
    KickBenchScenario scenario;
    scenario.skill = node["skill"].as<std::string>();
    if (scenario.skill != "kick" && scenario.skill != "kick_old" && scenario.skill != "line_kick") {
      throw std::runtime_error("シナリオ " + name + " の skill が不明です: " + scenario.skill);
    }
    for (const auto & param : node["params"]) {
      const auto text = param.second.as<std::string>();
      if (text == "true" || text == "false") {
        scenario.params[param.first.as<std::string>()] = (text == "true");
      } else {
        scenario.params[param.first.as<std::string>()] = param.second.as<double>();
      }
    }
    scenario.max_velocity = node["max_velocity"].as<double>();
    scenario.max_acceleration = node["max_acceleration"].as<double>();
    scenario.repeat = node["repeat"].as<int>();
    scenario.trials = trial_sets.at(node["trials"].as<std::string>());
    config.scenarios.emplace(name, std::move(scenario));
  }
  return config;
}

KickBenchSession::KickBenchSession(WorldModelWrapper::SharedPtr & world_model, rclcpp::Node & node)
: SessionBase("kick_bench", world_model), clock_(node.get_clock())
{
  if (const char * path = std::getenv("CRANE_KICK_BENCH_CONFIG"); path && path[0] != '\0') {
    config_path_ = path;
  } else {
    config_path_ = resolve_package_path("crane_sessions", "kick_bench.yaml").string();
  }
  config_ = loadKickBenchConfig(config_path_);
  auto topics = node.get_node_topics_interface();
  ball_pub_ = rclcpp::create_publisher<crane_msgs::msg::BallInfo>(topics, "/virtual_ball/state", 1);
  status_pub_ = rclcpp::create_publisher<std_msgs::msg::String>(topics, "/kick_bench/status", 10);
  scenario_sub_ = rclcpp::create_subscription<std_msgs::msg::String>(
    topics, "/kick_bench/scenario", rclcpp::QoS(1),
    [this](std_msgs::msg::String::ConstSharedPtr msg) { select(msg->data, 0); });

  if (progress && clock_->now().seconds() - progress->updated_at < RESUME_WINDOW_SEC) {
    RCLCPP_WARN(benchLogger(), "試行 %zu から再開します", progress->trial_index);
    select(std::string(progress->scenario), progress->trial_index);
  }
}

auto KickBenchSession::select(const std::string & name, size_t trial_index) -> void
{
  scenario_.reset();
  skill_.reset();
  phase_ = Phase::IDLE;
  const auto it = config_.scenarios.find(name);
  if (it == config_.scenarios.end()) {
    RCLCPP_ERROR(benchLogger(), "未知のシナリオです: %s", name.c_str());
    return;
  }
  scenario_name_ = name;
  scenario_ = it->second;
  trial_index_ = trial_index;
  trial_order_ = scenario_->trials.empty() ? 0 : trial_index % scenario_->trials.size();
  consecutive_failures_ = 0;
  enter(
    scenario_->trials.empty() || scenario_->repeat <= 0 ? Phase::FINISHED : Phase::MOVE,
    clock_->now().seconds());
}

auto KickBenchSession::enter(Phase phase, double now) -> void
{
  phase_ = phase;
  phase_started_at_ = now;
  if (phase == Phase::FINISHED) progress.reset();
  settled_since_.reset();
  if (phase == Phase::RUN) {
    clamped_targets_ = 0;
    touched_at_.reset();
    best_heading_error_ = M_PI;
    heading_progress_at_ = now;
  }
}

auto KickBenchSession::startSkill() -> bool
{
  const auto id = command_->getMsg().robot_id;
  if (scenario_->skill == "kick") {
    skill_ = std::make_shared<skills::Kick>(id, world_model);
  } else if (scenario_->skill == "line_kick") {
    skill_ = std::make_shared<skills::LineKick>(id, world_model);
  } else {
    skill_ = std::make_shared<skills::KickOld>(id, world_model);
  }
  try {
    for (const auto & [key, value] : scenario_->params) {
      std::visit(
        [&, &key = key](const auto v) {
          // 名前と型の誤りを、走らせる前に例外で見つける
          static_cast<void>(skill_->getParameter<std::decay_t<decltype(v)>>(key));
          skill_->setParameter(key, v);
        },
        value);
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(benchLogger(), "スキルのパラメータが不正です: %s", e.what());
    return false;
  }
  return true;
}

auto KickBenchSession::headingStuck(double heading_error, double now) -> bool
{
  if (heading_error < deg2rad(15.0) || heading_error < best_heading_error_ - deg2rad(3.0)) {
    best_heading_error_ = heading_error;
    heading_progress_at_ = now;
  }
  return now - heading_progress_at_ > HEADING_STUCK_SEC;
}

auto KickBenchSession::runSkill(double) -> crane_msgs::msg::RobotCommand
{
  const Point ball = world_model->ball().pos;
  skill_->setParameter("target", Point(ball + getNormVec(trial().kick_angle) * TARGET_DISTANCE));
  skill_->run();
  auto msg = skill_->getRobotCommand();

  auto & config = msg.local_planner_config;
  config.disable_goal_area_avoidance = true;
  config.disable_placement_avoidance = true;
  config.max_velocity_factors.push_back(
    crane_msgs::msg::NamedFloat().set__name("KickBench").set__value(scenario_->max_velocity));
  config.max_acceleration_factors.push_back(
    crane_msgs::msg::NamedFloat().set__name("KickBench").set__value(scenario_->max_acceleration));

  for (auto & target : msg.position_target_mode) {
    const auto clamp = [&](float & x, float & y) {
      const Point clamped = clampPoint(Point(x, y), config_.bounds);
      const bool changed = (clamped - Point(x, y)).norm() > 1e-4;
      x = static_cast<float>(clamped.x());
      y = static_cast<float>(clamped.y());
      return changed;
    };
    bool changed = clamp(target.target_x, target.target_y);
    for (size_t i = 0; i < std::min(target.path_vertex_x.size(), target.path_vertex_y.size());
         ++i) {
      changed |= clamp(target.path_vertex_x[i], target.path_vertex_y[i]);
    }
    clamped_targets_ += changed;
  }
  return msg;
}

auto KickBenchSession::moveToStart() -> crane_msgs::msg::RobotCommand
{
  command_->clearMaxVelocityFactors()
    .clearMaxAccelerationFactors()
    .setMaxVelocity("KickBench", std::min(1.0, scenario_->max_velocity))
    .setMaxAcceleration("KickBench", 3.0)
    .setTerminalVelocity(0.0)
    .setTargetPosition(trial().robot)
    .setTargetTheta(trial().robot_theta)
    .setOmegaLimit(OMEGA_LIMIT)
    .disableAnyAreaAvoidance()
    .disableCollisionAvoidance();
  return command_->getMsg();
}

auto KickBenchSession::stop() -> crane_msgs::msg::RobotCommand
{
  command_->stopHere();
  return command_->getMsg();
}

auto KickBenchSession::finishTrial(const std::string & result, double now) -> void
{
  const bool failed = result != "DONE";
  publishStatus(result);
  if (failed) {
    RCLCPP_WARN(
      benchLogger(), "試行 %zu (%s): %s", trial_index_, trial().label.c_str(), result.c_str());
  }
  consecutive_failures_ = failed ? consecutive_failures_ + 1 : 0;
  ++trial_index_;
  trial_order_ = trial_index_ % scenario_->trials.size();
  skill_.reset();
  const size_t total = scenario_->trials.size() * static_cast<size_t>(scenario_->repeat);
  if (consecutive_failures_ >= MAX_CONSECUTIVE_FAILURES) {
    RCLCPP_ERROR(benchLogger(), "失敗が続いたので試験を打ち切ります");
    enter(Phase::FINISHED, now);
  } else {
    enter(trial_index_ >= total ? Phase::FINISHED : Phase::REST, now);
  }
}

auto KickBenchSession::publishBall(double now) -> void
{
  crane_msgs::msg::BallInfo ball;
  if (phase_ == Phase::MOVE || phase_ == Phase::RUN) {
    const Point velocity = phase_ == Phase::RUN ? trial().ball_velocity : Point(0.0, 0.0);
    const Point pos = trial().ball + velocity * (now - phase_started_at_);
    ball.detected = true;
    ball.position.x = pos.x();
    ball.position.y = pos.y();
    ball.velocity.x = velocity.x();
    ball.velocity.y = velocity.y();
    ball.velocity_norm = static_cast<float>(velocity.norm());
    ball.state = velocity.norm() < 0.1 ? crane_msgs::msg::BallInfo::STOPPED
                                       : crane_msgs::msg::BallInfo::ROLLING;
  }
  ball_pub_->publish(ball);
}

auto KickBenchSession::publishStatus(const std::string & event) -> void
{
  std_msgs::msg::String msg;
  const auto & stamp = world_model->getMsg().header.stamp;
  const bool has_trial = phase_ != Phase::IDLE && phase_ != Phase::FINISHED;
  msg.data = std::format(
    R"({{"stamp":{}.{:09},"scenario":"{}","skill":"{}","phase":"{}","event":"{}","trial":{},"label":"{}","kick_angle":{:.6f},"clamped":{}}})",
    stamp.sec, stamp.nanosec, scenario_name_, scenario_ ? scenario_->skill : "", phaseName(phase_),
    event, trial_index_, has_trial ? trial().label : "", has_trial ? trial().kick_angle : 0.0,
    clamped_targets_);
  status_pub_->publish(msg);
}

std::pair<SessionBase::Status, std::vector<crane_msgs::msg::RobotCommand>>
KickBenchSession::calculatePositionCommand(const std::vector<RobotIdentifier> & robots)
{
  if (robots.empty()) return {Status::RUNNING, {}};
  if (!command_ || command_->getMsg().robot_id != robots[0].id) {
    command_ = std::make_shared<PositionCommandWrapper>("kick_bench", robots[0].id, world_model);
  }
  const double now = clock_->now().seconds();
  const auto robot = world_model->getOurRobot(robots[0].id);
  // 対象の機体以外には、割り当てられても停止だけを送る
  const bool active = scenario_ && robots[0].id == config_.robot_id;
  if (active && phase_ != Phase::FINISHED) progress = Progress{scenario_name_, trial_index_, now};
  crane_msgs::msg::RobotCommand msg = stop();

  if (active && phase_ == Phase::REST && now - phase_started_at_ > REST_SEC) {
    enter(Phase::MOVE, now);
  }
  if (active && phase_ == Phase::MOVE) {
    msg = moveToStart();
    const bool settled =
      (robot->pose.pos - trial().robot).norm() < 0.03 && robot->vel.linear.norm() < 0.05 &&
      std::abs(getAngleDiff(robot->pose.theta, trial().robot_theta)) < deg2rad(5.0);
    if (!settled) {
      settled_since_.reset();
    } else if (!settled_since_) {
      settled_since_ = now;
    }
    if (settled_since_ && now - *settled_since_ > SETTLE_SEC) {
      if (startSkill()) {
        enter(Phase::RUN, now);
      } else {
        enter(Phase::FINISHED, now);
      }
    } else if (now - phase_started_at_ > MOVE_TIMEOUT_SEC) {
      finishTrial("MOVE_TIMEOUT", now);
      msg = stop();
    }
  } else if (active && phase_ == Phase::RUN) {
    msg = runSkill(now);
    const double heading_error = std::abs(getAngleDiff(msg.target_theta, robot->pose.theta));
    if (!touched_at_ && robot->getDistance(world_model->ball().pos) < TOUCH_DISTANCE) {
      touched_at_ = now;
    }
    std::string result;
    if (!isInBox(config_.bounds, robot->pose.pos)) {
      result = "OUT_OF_BOUNDS";
    } else if (headingStuck(heading_error, now)) {
      result = "HEADING_STUCK";
    } else if (
      now - phase_started_at_ >= trial().duration_sec ||
      // 実ボールは最初に触れた時点で動くので、その先の動きには意味がない
      (touched_at_ && now - *touched_at_ > RECORD_AFTER_TOUCH_SEC)) {
      result = "DONE";
    }
    if (!result.empty()) {
      finishTrial(result, now);
      msg = stop();
    }
  }

  // 実ボールがなく空撃ちになるので、どのスキルの指令でもキッカーとドリブラーは動かさない。
  // kick_power_override が残ると planner が目標速度から kick_power を計算し直すので、これも消す
  msg.kick_power = 0.0f;
  msg.chip_enable = false;
  msg.dribble_power = 0.0f;
  msg.local_planner_config.kick_power_override = false;

  publishBall(now);
  publishStatus("");
  return {Status::RUNNING, {msg}};
}
}  // namespace crane
