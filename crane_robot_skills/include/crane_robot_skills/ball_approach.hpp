// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__BALL_APPROACH_HPP_
#define CRANE_ROBOT_SKILLS__BALL_APPROACH_HPP_

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <crane_geometry/boost_geometry.hpp>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_physics/intercept.hpp>
#include <functional>
#include <optional>

namespace crane::skills
{
struct BallApproachConfig
{
  // 減速の上限は加速と分ける。加速と同じ低い値にすると、目標の手前で止まりかけるたびに
  // 「行き過ぎて戻る」時間が見積もりに入り、間に合わない扱いになって点が飛ぶ
  static constexpr double MAX_DECELERATION = 4.0;  // local planner の planning_deceleration と同じ
  RobotMotionProfile profile{
    motion_profiles::FRIEND_INTERCEPT.max_acceleration,
    motion_profiles::FRIEND_INTERCEPT.max_velocity, MAX_DECELERATION};
  double circling_radius = 0.15;            // ボールの後ろから追うときの、回り込みの基準半径 [m]
  double contact_distance = 0.09 + 0.0215;  // 触れるときの機体中心とボール中心の距離 [m]
  double margin = 0.2;                      // ボールより先に着いていたい時間 [s]
  double time_step = 0.05;    // 触れる点を探す刻み [s]。見つけた後、刻みの間を二分して詰める
  double time_horizon = 5.0;  // 触れる点を探す時間の上限 [s]
  // これより近く、遅ければ、もう着いているとみなす
  double arrival_tolerance = 0.05;  // [m]
  double arrival_speed = 0.3;       // [m/s]
  // 前の周期の点より早く触れる点が見つかっても、この時間以上早くならなければ変えない [s]
  double switch_gain = 0.3;
  double keep_slack = -0.1;  // 選んだ点は、余裕がこれを下回るまで手放さない [s]
  // 触れる直前から、ボールの速さの cushion_ratio 倍で下がって受ける
  double cushion_time = 0.25;  // [s]
  double cushion_ratio = 0.5;
  double cushion_distance = 0.15;  // 触れる位置からこれより離れていれば、下がらずに寄る [m]
};

struct BallApproachInput
{
  /// 今から t 秒後のボールの位置と速度。減速などの物理は呼び出し元のモデルに任せる
  std::function<Point(double)> ball_position;
  std::function<Vector2(double)> ball_velocity;
  double ball_stop_time = 0.0;  // ボールが止まるまでの時間 [s]。止まっていれば 0
  Point robot_position = Point::Zero();
  Vector2 robot_velocity = Vector2::Zero();
  /// 前の周期で選んだ、ボールに触れる点
  std::optional<Point> previous_contact;
  /// 受けたボールをそのまま蹴り返す先。なければ、ボールへ正対して受け止める
  std::optional<Point> redirect_target;
  double redirect_speed = 4.0;  // 蹴り返す初速 [m/s]。機体の向きを決めるのに使う
  /// ボールに触れてよい点か（フィールドの中、ペナルティエリアの外など）
  std::function<bool(const Point &)> is_allowed = [](const Point &) { return true; };
  /// ボールがここで遮られるか。true なら、その先の軌道は調べない
  std::function<bool(const Point &)> is_blocked = [](const Point &) { return false; };
};

struct BallApproachPlan
{
  Point contact;              // 触れるときのボール中心
  Point target;               // 機体中心の目標
  double target_theta;        // 機体の向き [rad]
  double terminal_speed;      // 目標での速さ [m/s]
  double ball_time;           // ボールが contact に着くまで [s]
  double robot_time;          // 機体が触れる位置に着くまで [s]
  bool reachable;             // ボールより先に着けるか。止まったボールなら常に true
  bool needs_ball_avoidance;  // 今のボールをよけて回り込む必要があるか
  [[nodiscard]] auto slack() const -> double { return ball_time - robot_time; }
};

/// @brief 来たボールを out_angle へ蹴り返すための、機体の向きを求める [rad]
///
/// 機体の正面方向の速度は受け止められてキックの初速に置き換わり、横方向の速度はそのまま残る
/// とみなす。残った横速度の分だけ、狙う向きからボールの来る側へ機体を向ける。
inline auto getRedirectAngle(const Vector2 & ball_velocity, double out_angle, double kick_speed)
  -> double
{
  const double speed = ball_velocity.norm();
  if (speed < 1e-3) {
    return out_angle;
  }
  const double incoming = getAngleDiff(getAngle(Vector2(-ball_velocity)), out_angle);
  // 蹴った後の速度のうち、狙う向きに直交する成分。狙う向きで負、ボールの来る向きで正になる
  const auto error = [&](double offset) {
    return kick_speed * std::sin(offset) -
           speed * std::sin(std::abs(incoming) - offset) * std::cos(offset);
  };
  double lower = 0.0;
  double upper = std::min(std::abs(incoming), M_PI_2);
  for (int i = 0; i < 20; ++i) {
    const double middle = 0.5 * (lower + upper);
    (error(middle) < 0.0 ? lower : upper) = middle;
  }
  return normalizeAngle(out_angle + std::copysign(0.5 * (lower + upper), incoming));
}

/// @brief 転がるボールを受けるための、触れる点・機体の目標・向き・終端速度を決める
///
/// ボールより margin だけ先に着ける、最も早い点を選ぶ。なければボールが止まる点、
/// それも使えなければ、最も余裕のある（遅れの小さい）点を選ぶ。
/// 触れてよい点が軌道上に 1 つもなければ nullopt を返す。
inline auto planBallTrap(const BallApproachInput & in, const BallApproachConfig & config)
  -> std::optional<BallApproachPlan>
{
  // 回り込む時間が要るのは、今のボールより後ろにいるときだけ。
  // 前にいれば、触れる点より手前にいても、まっすぐ軌道に入れる
  const bool behind_ball =
    (in.robot_position - in.ball_position(0.0)).dot(in.ball_velocity(0.0)) < 0.0;
  const auto evaluate = [&](double t) -> BallApproachPlan {
    BallApproachPlan plan;
    plan.contact = in.ball_position(t);
    plan.ball_time = t;
    const Vector2 velocity = in.ball_velocity(t);
    const bool resting = t >= in.ball_stop_time || velocity.norm() < 1e-3;

    // 機体の正面。転がるボールには正対し、止まったボールには今いる側から向き合う
    Vector2 front = resting ? Vector2(plan.contact - in.robot_position) : Vector2(-velocity);
    front = front.norm() > 1e-6 ? Vector2(front.normalized()) : Vector2(1.0, 0.0);
    Vector2 tmp_shift = Vector2::Zero();
    if (in.redirect_target) {
      const Vector2 out = *in.redirect_target - plan.contact;
      if (out.norm() > 1e-6) {
        front = getNormVec(getRedirectAngle(
          resting ? Vector2(Vector2::Zero()) : velocity, getAngle(out), in.redirect_speed));
        // TMP比較用: old = 修正前の中間の向き、数値 = 横へずらす量 [m]
        if (const char * v = std::getenv("CRANE_RD_VARIANT")) {
          if (std::string(v) == "old") {
            front = Vector2(Vector2(-velocity).normalized() + out.normalized()).normalized();
          } else {
            const Vector2 left(-front.y(), front.x());
            const double side = Vector2(-velocity).dot(left);
            // ボールは来た側から反対側へ流れるので、機体を反対側へずらし、口の来た側へ入れる
            tmp_shift = -left * (side > 0.0 ? 1.0 : -1.0) * std::stod(v) *
                        std::min(1.0, std::abs(side) / 0.5);
          }
        }
      }
    }
    plan.target_theta = getAngle(front);
    plan.target = plan.contact - front * config.contact_distance + tmp_shift;
    plan.terminal_speed = 0.0;
    const double distance = (plan.target - in.robot_position).norm();
    const bool arrived =
      distance < config.arrival_tolerance && in.robot_velocity.norm() < config.arrival_speed;
    // 下がりながら受けている間は、触れる位置から離れていくので、着いたままとみなす
    const bool catching = distance < config.cushion_distance && t < config.cushion_time;
    if (arrived || catching) {
      plan.robot_time = 0.0;
    } else {
      plan.robot_time = evaluateIntercept(
                          plan.target, t, in.robot_position, in.robot_velocity, config.profile,
                          {.ball_velocity = behind_ball ? velocity : Vector2(Vector2::Zero()),
                           .circling_radius = config.circling_radius})
                          .robot_time;
    }
    plan.reachable = resting || plan.slack() >= config.margin;
    plan.needs_ball_avoidance = false;
    return plan;
  };

  const double end = std::clamp(in.ball_stop_time, 0.0, config.time_horizon);
  std::optional<BallApproachPlan> best;      // 最も早く触れる点
  std::optional<BallApproachPlan> fallback;  // 間に合う点がないときの、最も遅れの小さい点
  std::optional<BallApproachPlan> kept;      // 前の周期の点に最も近い点
  double last_unreachable = -1.0;
  const int steps = static_cast<int>(std::ceil(end / config.time_step - 1e-9));
  for (int i = 0; i <= steps; ++i) {
    const double t = std::min(i * config.time_step, end);
    const Point ball = in.ball_position(t);
    if (!ball.allFinite() || in.is_blocked(ball)) {
      break;
    }
    if (!in.is_allowed(ball)) {
      last_unreachable = -1.0;  // 使えない点との間は詰めない
      continue;
    }
    const auto plan = evaluate(t);
    if (!std::isfinite(plan.robot_time)) {
      continue;
    }
    if (
      in.previous_contact && (!kept || (plan.contact - *in.previous_contact).norm() <
                                         (kept->contact - *in.previous_contact).norm())) {
      kept = plan;
    }
    if (!fallback || plan.slack() > fallback->slack()) {
      fallback = plan;
    }
    if (best) {
      continue;
    }
    if (!plan.reachable) {
      last_unreachable = t;
      continue;
    }
    best = plan;
    // 刻みの間で点が飛ばないよう、間に合い始める時刻まで詰める
    double late = last_unreachable;
    double early = t;
    for (int k = 0; late >= 0.0 && k < 8; ++k) {
      const double middle = 0.5 * (late + early);
      const auto refined = evaluate(middle);
      if (refined.reachable && in.is_allowed(refined.contact)) {
        best = refined;
        early = middle;
      } else {
        late = middle;
      }
    }
  }
  if (!best && !fallback) {
    return std::nullopt;
  }
  BallApproachPlan plan = best ? *best : *fallback;

  // 前の周期の点にまだ間に合い、早くなる分も小さければ、点を変えない。
  // 機体が近づくほど早い点が見つかり続け、目標がボールへ寄っていくのを防ぐ
  if (kept) {
    // 刻みの間を詰めて、前の点に最も近い、今の軌道上の点を求める。前の点そのものは使わない。
    // ボールは予測からずれて止まるので、古い予測の点に留まると触れられない
    const auto error = [&](double t) {
      return (in.ball_position(t) - *in.previous_contact).norm();
    };
    double lower = std::max(0.0, kept->ball_time - config.time_step);
    double upper = std::min(end, kept->ball_time + config.time_step);
    for (int k = 0; k < 12; ++k) {
      const double third = (upper - lower) / 3.0;
      if (error(lower + third) < error(upper - third)) {
        upper -= third;
      } else {
        lower += third;
      }
    }
    if (
      const auto refined = evaluate(0.5 * (lower + upper));
      in.is_allowed(refined.contact) && std::isfinite(refined.robot_time)) {
      kept = refined;
    }
    constexpr double MAX_PREDICTION_CHANGE = 0.1;  // これより離れたら、別の軌道とみなす [m]
    const bool on_trajectory =
      (kept->contact - *in.previous_contact).norm() <= MAX_PREDICTION_CHANGE;
    // 触れる位置のそばでは、わずかな行き過ぎで余裕が大きく減るので、見積もりによらず留まる
    const bool in_time = kept->slack() >= config.keep_slack ||
                         kept->ball_time >= in.ball_stop_time ||
                         (kept->target - in.robot_position).norm() < config.cushion_distance;
    if (on_trajectory && in_time && kept->ball_time - plan.ball_time < config.switch_gain) {
      plan = *kept;
      plan.reachable = true;
    }
  }

  // 触れる位置から見て、今のボールの反対側にいるときは、よけて回り込む。
  // 通り道の近くにボールがなければ、回避を切って触れにいく
  const Point ball_now = in.ball_position(0.0);
  const Vector2 front = getNormVec(plan.target_theta);
  const bool behind = (in.robot_position - ball_now).dot(front) > 0.0;
  const Segment path{in.robot_position, plan.target};
  plan.needs_ball_avoidance =
    behind && getClosestPointAndDistance(ball_now, path).distance < 2.0 * config.contact_distance;

  // 着いて待っているところへボールが来たら、同じ向きへ下がりながら受けて、当たりを弱める
  const Vector2 velocity = in.ball_velocity(plan.ball_time);
  if (
    !in.redirect_target && plan.robot_time <= 0.0 && plan.ball_time < config.cushion_time &&
    velocity.norm() > 1e-3) {
    plan.terminal_speed = velocity.norm() * config.cushion_ratio;
    plan.target += velocity * (config.cushion_ratio * config.cushion_time);
  }
  return plan;
}
}  // namespace crane::skills

#endif  // CRANE_ROBOT_SKILLS__BALL_APPROACH_HPP_
