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
#include <crane_robot_skills/single_ball_placement.hpp>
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
constexpr double REAL_REST_SEC = 1.5;                // 蹴った球の動きを残す時間
constexpr double REAL_RECORD_AFTER_TOUCH_SEC = 0.4;  // 触れてからキックが出るまで待つ
constexpr double PLACE_TIMEOUT_SEC = 60.0;
constexpr double PLACE_TOLERANCE = 0.15;
constexpr double REACH = 0.1;              // 機体の中心から、前にある球の中心まで
constexpr double PLACE_EDGE_MARGIN = 0.3;  // 線からこの距離より外の球は、端にあるとみなす
constexpr double PLACE_EDGE_BAND = 0.08;
constexpr double PLACE_CLEARANCE = 0.22;  // 戻した後、機体が球から離れる距離
constexpr double PLACE_MAX_VELOCITY = 1.0;
constexpr double PLACE_MAX_DRIBBLE = 0.6;
constexpr double BALL_LOST_SEC = 1.0;
constexpr double RUN_BALL_LOST_SEC = 0.3;  // 触れる前にこれだけ見えなければ、試行をやめる
constexpr double PLACE_START_SEC = 1.0;    // 仮想ボールの座標が残っていても、消えるのを待つ
constexpr double BALL_RETURN_SEC = 6.0;    // 見えない所へ出た球が、跳ね返って戻るのを待つ時間
constexpr double BALL_HIDDEN_SEC = 4.0;    // 機体のそばでは、球が隠れて見えないことがある

// 通信の途切れで機体が一時的に利用不可になると、割り当てが外れてセッションが作り直される。
// 作り直されても続きの試行から再開できるよう、進み具合をインスタンスの外に置く
struct Progress
{
  std::string scenario;
  size_t trial_index = 0;
  double updated_at = 0.0;
};
std::optional<Progress> progress;

// 実ボールの試験を止めた理由。人が球を置き直すことがあるので、セッションが作り直されても
// 次のシナリオを受け取っても、launch をやり直すまで動かさない
std::optional<std::string> real_ball_halt;

auto toPoint(const YAML::Node & node) -> Point
{
  return Point(node[0].as<double>(), node[1].as<double>());
}

auto phaseName(KickBenchSession::Phase phase) -> const char *
{
  switch (phase) {
    case KickBenchSession::Phase::IDLE:
      return "IDLE";
    case KickBenchSession::Phase::PLACE:
      return "PLACE";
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
  config.placement_bounds = config.bounds;
  if (const auto bounds = root["placement_bounds"]) {
    config.placement_bounds = Box(toPoint(bounds["min"]), toPoint(bounds["max"]));
  }
  if (const auto exit = root["kick_exit"]) {
    config.kick_exit_x = exit["x"].as<double>();
    config.kick_exit_half_y = exit["half_y"].as<double>();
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
    if (node["real_ball"]) scenario.real_ball = node["real_ball"].as<bool>();
    if (node["max_target_kick_speed"])
      scenario.max_target_kick_speed = node["max_target_kick_speed"].as<double>();
    if (
      scenario.max_target_kick_speed > 0.0 &&
      (!scenario.real_ball || config.kick_exit_half_y <= 0.0)) {
      throw std::runtime_error(
        "シナリオ " + name + " で蹴るには real_ball と kick_exit が必要です");
    }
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
  if (scenario_->trials.empty() || scenario_->repeat <= 0) {
    enter(Phase::FINISHED, clock_->now().seconds());
  } else if (real_ball_halt) {
    RCLCPP_ERROR(benchLogger(), "止まったままにします: %s", real_ball_halt->c_str());
    enter(Phase::FINISHED, clock_->now().seconds());
  } else {
    enter(scenario_->real_ball ? Phase::PLACE : Phase::MOVE, clock_->now().seconds());
  }
}

auto KickBenchSession::enter(Phase phase, double now) -> void
{
  phase_ = phase;
  phase_started_at_ = now;
  if (phase == Phase::FINISHED) progress.reset();
  settled_since_.reset();
  ball_gone_at_.reset();
  placement_.reset();
  if (phase == Phase::PLACE || phase == Phase::MOVE) start_position_ = trial().robot;
  if (phase == Phase::PLACE) ball_seen_at_ = now;
  if (phase == Phase::MOVE && scenario_->real_ball) {
    // 戻した球の位置のずれに合わせて、開始位置もずらす
    start_position_ =
      clampPoint(world_model->ball().pos + (trial().robot - trial().ball), config_.bounds);
  }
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

auto KickBenchSession::realBallProblem(double now) -> std::string
{
  const auto robot = world_model->getOurRobot(config_.robot_id);
  const Point ball = world_model->ball().pos;
  if (world_model->getMsg().ball_info.detected) ball_seen_at_ = now;
  const double limit = robot->getDistance(ball) < 0.2 ? BALL_HIDDEN_SEC : BALL_LOST_SEC;
  if (!ball_seen_at_ || now - *ball_seen_at_ > limit) return "BALL_LOST";
  // 機体は球の手前までしか行かないので、球はその分だけ外にあってもよい
  if (!isInBox(config_.placement_bounds, ball, REACH)) return "BALL_OUT";
  if (!isInBox(config_.placement_bounds, robot->pose.pos)) return "ROBOT_OUT";
  return "";
}

auto KickBenchSession::placeBall(double now) -> crane_msgs::msg::RobotCommand
{
  const auto robot = world_model->getOurRobot(config_.robot_id);
  const auto & ball = world_model->ball();
  const bool placed = (ball.pos - trial().ball).norm() < PLACE_TOLERANCE;
  if (placed && ball.vel.norm() < 0.1 && robot->getDistance(ball.pos) > PLACE_CLEARANCE) {
    if (!settled_since_) settled_since_ = now;
    if (now - *settled_since_ > SETTLE_SEC) enter(Phase::MOVE, now);
    return stop();
  }
  settled_since_.reset();
  // 転がっている球は追わない
  if (!placement_ && ball.vel.norm() > 0.1) return stop();
  if (!placement_) {
    placement_ = std::make_shared<skills::SingleBallPlacement>(config_.robot_id, world_model);
    placement_->setParameter("placement_x", trial().ball.x());
    placement_->setParameter("placement_y", trial().ball.y());
    placement_edge_margin_ = PLACE_EDGE_MARGIN;
  }
  // 端の近くの球は、外側へ回り込まず、内側から近づいて引き戻す。
  // 外側へ出ると Vision から外れ、機体の位置が分からなくなる。
  // スキルは境目の内側 0.05 m では引き戻す先を球の位置にしてしまい、球を外へ押し出す。
  // 球がそこにあれば境目を外へずらし、端ではないとみなさせる
  const Point half = world_model->fieldSize() * 0.5;
  const double beyond_edge =
    std::max(std::abs(ball.pos.x()) - half.x(), std::abs(ball.pos.y()) - half.y()) +
    PLACE_EDGE_MARGIN;
  if (beyond_edge > 0.0) {
    placement_edge_margin_ = PLACE_EDGE_MARGIN;
  } else if (beyond_edge > -PLACE_EDGE_BAND) {
    placement_edge_margin_ = PLACE_EDGE_MARGIN - PLACE_EDGE_BAND;
  }
  placement_->setParameter("コート端判定のオフセット", -placement_edge_margin_);
  // スキルは目標を審判の指示からも読むので、呼ぶ間だけ書き換える
  auto & situation = world_model->getEditableMsg().play_situation;
  const auto original = situation;
  situation.command.value = crane_msgs::msg::PlaySituation::OUR_BALL_PLACEMENT;
  situation.referee_raw.has_field |= situation.referee_raw.DESIGNATED_POSITION_FIELD_SET;
  situation.referee_raw.designated_position.x = trial().ball.x() * 1000.0;
  situation.referee_raw.designated_position.y = trial().ball.y() * 1000.0;
  placement_->run();
  situation = original;

  auto msg = placement_->getRobotCommand();
  auto & config = msg.local_planner_config;
  config.max_velocity_factors.push_back(
    crane_msgs::msg::NamedFloat().set__name("KickBench").set__value(PLACE_MAX_VELOCITY));
  config.max_acceleration_factors.push_back(
    crane_msgs::msg::NamedFloat().set__name("KickBench").set__value(2.0));
  // 行き過ぎても範囲を出ないよう、目標は少し内側に抑える
  const Vector2 margin(0.05, 0.05);
  const Box area(
    config_.placement_bounds.min_corner() + margin, config_.placement_bounds.max_corner() - margin);
  for (auto & target : msg.position_target_mode) {
    const Point p = clampPoint(Point(target.target_x, target.target_y), area);
    target.target_x = static_cast<float>(p.x());
    target.target_y = static_cast<float>(p.y());
  }
  return msg;
}

auto KickBenchSession::isKickDirectionSafe() const -> bool
{
  const auto robot = world_model->getOurRobot(config_.robot_id);
  const Vector2 dir = getNormVec(robot->pose.theta);
  const double dx = config_.kick_exit_x - robot->pose.pos.x();
  // 線と反対を向いているか、線に近すぎて向きで判断できないときは蹴らない
  if (dx * dir.x() <= 0.05) return false;
  return std::abs(robot->pose.pos.y() + dir.y() * dx / dir.x()) < config_.kick_exit_half_y;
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
  if (scenario_->real_ball) {
    // 球に当たらないよう、球の回避は切らない
    command_->enableBallAvoidance().disableGoalAreaAvoidance().disablePlacementAvoidance();
  } else {
    command_->disableAnyAreaAvoidance();
  }
  command_->clearMaxVelocityFactors()
    .clearMaxAccelerationFactors()
    .setMaxVelocity("KickBench", std::min(1.0, scenario_->max_velocity))
    .setMaxAcceleration("KickBench", 3.0)
    .setTerminalVelocity(0.0)
    .setTargetPosition(start_position_)
    .setTargetTheta(trial().robot_theta)
    .setOmegaLimit(OMEGA_LIMIT)
    .disableCollisionAvoidance();
  return command_->getMsg();
}

auto KickBenchSession::stop() -> crane_msgs::msg::RobotCommand
{
  // 回避が有効だと、球やゴール前のエリアから離れるよう planner が目標を書き換え、機体が動く
  command_->stopHere().disableAnyAreaAvoidance().disableCollisionAvoidance();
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
  float dribble_power = 0.0f;  // 球を戻すときだけ回す
  double kick_speed = 0.0;     // 実ボールで、向きが安全なときだけ蹴る

  const bool real_ball = active && scenario_->real_ball;
  bool waiting_ball = false;  // 球が見えないので、止まって待つ
  if (
    active && phase_ == Phase::REST &&
    now - phase_started_at_ > (real_ball ? REAL_REST_SEC : REST_SEC)) {
    enter(real_ball ? Phase::PLACE : Phase::MOVE, now);
  }
  // 離れた所の球が見えなければ、見失ったと決まる前でも、古い座標では動かない
  if (
    real_ball && !world_model->getMsg().ball_info.detected &&
    robot->getDistance(world_model->ball().pos) > 0.2) {
    waiting_ball = true;
  }
  if (real_ball && phase_ == Phase::PLACE && now - phase_started_at_ < PLACE_START_SEC) {
    waiting_ball = true;
  }
  if (real_ball && phase_ == Phase::RUN && !touched_at_) {
    std::string problem = realBallProblem(now);
    if (problem.empty() && now - ball_seen_at_.value_or(now) > RUN_BALL_LOST_SEC) {
      problem = "BALL_LOST";
    }
    // 次の PLACE で、球が戻るのを待つか、止まったままにするかを決める
    if (!problem.empty()) finishTrial(problem, now);
  }
  if (real_ball && (phase_ == Phase::PLACE || phase_ == Phase::MOVE)) {
    std::string problem = realBallProblem(now);
    if (!problem.starts_with("BALL_")) {
      ball_gone_at_.reset();
    } else {
      if (!ball_gone_at_) ball_gone_at_ = now;
      if (now - *ball_gone_at_ < BALL_RETURN_SEC) {
        waiting_ball = true;
        problem.clear();
        placement_.reset();
        settled_since_.reset();
      }
    }
    if (phase_ == Phase::PLACE && now - phase_started_at_ > PLACE_TIMEOUT_SEC) {
      problem = "PLACE_TIMEOUT";
    }
    if (!problem.empty()) {
      real_ball_halt = problem;
      publishStatus(problem);
      RCLCPP_ERROR(benchLogger(), "実ボールの試験を止めます: %s", problem.c_str());
      enter(Phase::FINISHED, now);
    } else if (
      !waiting_ball && phase_ == Phase::MOVE &&
      (world_model->ball().pos - trial().ball).norm() > 0.2) {
      enter(Phase::PLACE, now);  // 途中で球が動いた
    }
  }
  if (real_ball && phase_ == Phase::PLACE && !waiting_ball) {
    msg = placeBall(now);
    dribble_power = std::min(msg.dribble_power, static_cast<float>(PLACE_MAX_DRIBBLE));
  }
  if (active && phase_ == Phase::MOVE && !waiting_ball) {
    msg = moveToStart();
    const bool settled =
      (robot->pose.pos - start_position_).norm() < 0.03 && robot->vel.linear.norm() < 0.05 &&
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
    if (
      real_ball && scenario_->max_target_kick_speed > 0.0 && !msg.chip_enable &&
      msg.local_planner_config.kick_power_override && isKickDirectionSafe()) {
      kick_speed = std::min<double>(
        msg.local_planner_config.target_kick_ball_speed, scenario_->max_target_kick_speed);
    }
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
      // 本物の球は最初に触れた時点で動くので、その先の動きには意味がない
      (touched_at_ &&
       now - *touched_at_ > (real_ball ? REAL_RECORD_AFTER_TOUCH_SEC : RECORD_AFTER_TOUCH_SEC))) {
      result = "DONE";
    }
    if (!result.empty()) {
      finishTrial(result, now);
      msg = stop();
      kick_speed = 0.0;
    }
  }

  // 仮想ボールでは空撃ちになるので、どのスキルの指令でもキッカーとドリブラーは動かさない。
  // kick_power_override が残ると planner が目標速度から kick_power を計算し直すので、これも消す
  msg.kick_power = 0.0f;
  msg.chip_enable = false;
  msg.dribble_power = dribble_power;
  msg.local_planner_config.kick_power_override = kick_speed > 0.0;
  msg.local_planner_config.target_kick_ball_speed = static_cast<float>(kick_speed);

  // 実ボールの試験では送らない。
  // 送ると、virtual_ball:=true のままの launch で、自分の送った座標を追ってしまう
  if (!real_ball) publishBall(now);
  publishStatus("");
  return {Status::RUNNING, {msg}};
}
}  // namespace crane
