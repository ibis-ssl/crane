// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__LINE_KICK_PATH_HPP_
#define CRANE_ROBOT_SKILLS__LINE_KICK_PATH_HPP_

#include <algorithm>
#include <cmath>
#include <crane_geometry/boost_geometry.hpp>
#include <crane_geometry/geometry_operations.hpp>
#include <optional>
#include <vector>

namespace crane::skills
{
constexpr double KICK_TOUCH_DISTANCE = 0.09 + 0.0215;  // 触れるときの機体中心とボール中心の距離 [m]

struct AroundBallPathConfig
{
  // ボールの横を通る点の、ボールからの距離 [m]。CM4 は角の 0.1 m ほど内側を通るので、その分も空ける
  double side_offset = 0.25;
  double behind_offset = 0.238;   // キック線に乗る点の、ボールからの距離 [m]
  double clearance = 0.146;       // 直進してよいとみなす、経路とボール中心の最短距離 [m]
  double ahead_clearance = 0.16;  // ボールより前（キック方向側）にいる間の clearance [m]
  // 回り込む側を変えるのに必要な、逆側への横ずれ [m]。
  // 小さいと、横へ動くボールで側が入れ替わり続ける
  double side_switch = 0.12;
  double average_speed = 1.774;  // ボールの動きを見越すときに仮定する、経路上の平均の速さ [m/s]
  // ボールの動きを見越す時間の上限 [s]。
  // average_speed より速く逃げるボールでは、着く時刻が求まらない
  double max_prediction = 1.0;
  double response_delay = 0.141;  // 指令が動きに表れるまでの遅れ [s]
};

struct AroundBallPath
{
  std::vector<Point> vertices;  // 機体中心が通る点。最後はキック線上の後方の点
  double side = 1.0;            // 回り込む側（キック方向に対して左が +1）
};

// robot と ball には同じ時刻の位置を渡す。
// 機体中心の経路を、機体 → ボールの横 → キック線上の後方 の折れ線で作る。
// 直進してもボールに当たらなければ横の点は省く。各点は、機体がそこへ着く時刻のボールを基準に置く。
// 回り込む側は、previous_side と逆の側へはっきり移るまで変えない
inline auto planAroundBall(
  const Point & robot, const Point & ball, const Vector2 & ball_velocity, const Vector2 & kick_dir,
  double previous_side, const AroundBallPathConfig & config) -> AroundBallPath
{
  const Vector2 left(-kick_dir.y(), kick_dir.x());
  const double back = -(robot - ball).dot(kick_dir);
  const double clearance = back < 0.0 ? config.ahead_clearance : config.clearance;

  AroundBallPath path;
  double side_time = 0.0;
  double behind_time = 0.0;
  // 点の位置と着く時刻は互いに依存するので、数回繰り返して合わせる
  for (int i = 0; i < 5; ++i) {
    const Point ball_at_side = ball + ball_velocity * side_time;
    const Point behind = ball + ball_velocity * behind_time - kick_dir * config.behind_offset;

    path.vertices.clear();
    double length = 0.0;
    const auto go = [&](const Point & next) {
      length += (next - (path.vertices.empty() ? robot : path.vertices.back())).norm();
      path.vertices.push_back(next);
      return std::min(config.response_delay + length / config.average_speed, config.max_prediction);
    };

    const double side_lateral = (robot - ball_at_side).dot(left);
    path.side = std::abs(side_lateral) > config.side_switch ? std::copysign(1.0, side_lateral)
                                                            : previous_side;

    // 間隔は、横を通る時刻のボール（指令の遅れを含む場合と含まない場合）と、ボールから見た機体の
    // 動きで確かめる。先へ動いたボールだけを見ると、まだ手前にいるボールに近すぎることを見落とす
    const Point ball_without_delay =
      ball + ball_velocity * std::max(0.0, side_time - config.response_delay);
    const double travel_time = (behind - robot).norm() / config.average_speed;
    const Segment to_behind{robot, behind};
    const Segment relative_motion{robot, Point(behind - ball_velocity * travel_time)};
    const double distance = std::min(
      {getClosestPointAndDistance(ball_at_side, to_behind).distance,
       getClosestPointAndDistance(ball_without_delay, to_behind).distance,
       getClosestPointAndDistance(ball, relative_motion).distance});
    if (distance < clearance) {
      // CM4 は角の内側を通るので、逃げるボールの横では、今のボールからも間隔を取る
      const bool moving_away = (ball - ball_at_side).dot(left) * path.side > 0.0;
      // ボールの横を過ぎていたら、横の点まで戻らずにその場で外へ離れる
      const double passed = std::clamp(back, 0.0, config.behind_offset);
      side_time = go(
        (moving_away ? ball : ball_at_side) + left * path.side * config.side_offset -
        kick_dir * passed);
    }
    behind_time = go(behind);
  }
  return path;
}

struct KickLineConfig
{
  double enter_lateral = 0.057;  // 横ずれがこれより小さくなったら線を追い始める [m]
  double exit_lateral = 0.104;   // 追い始めた後は、横ずれがこれを超えるまで回り込みに戻さない [m]
  double push_lateral = 0.010;   // 横ずれがこれより小さければ押し込む [m]
  double push_lateral_speed = 0.12;  // ボールに対する横速度がこれより小さければ押し込む [m/s]
  double push_hold = 1.6;            // 押し込み始めた後は、上の 2 つをこの倍まで許す
  double carrot = 0.162;             // 押し込むとき、機体からこれだけ先の線上の点を目標にする [m]
  double push_distance = 0.08;       // 目標は、触れる位置からこれより先へは進めない [m]
  double margin = 0.02;              // 押し込む前に待つ位置の、触れる位置からの余裕 [m]
  double cone = 0.6;                 // 横ずれのこの倍だけ、待つ位置をさらに後ろへ下げる
  double lead = 0.357;               // 動くボールに並走するため、目標を先へ進める時間 [s]
  double integral = 3.47;            // 残った横ずれを打ち消す積分の強さ [1/s]
  double integral_limit = 0.04;      // 積分で動かす目標の上限 [m]
  // 横ずれがこれより小さい間だけ積分する [m]。線へ近づく途中でもためると、線を通り過ぎる
  double integral_zone = 0.025;
};

// ボールの後方に着いた後、ボールと一緒に動くキック線を追い、横ずれと横速度が収まったら押し込む。
// 機体が横へ流れる分は積分で打ち消す。回り込みと行き来しないよう、出入りの幅を変える
class KickLineFollower
{
public:
  struct Output
  {
    Point target;
    bool pushing;
  };

  void reset() { *this = KickLineFollower(); }

  // rel と rel_velocity は同じ時刻の、ボールから見た機体の位置と速度。
  // 線を追わないときは nullopt を返す
  std::optional<Output> update(
    const Vector2 & rel, const Vector2 & rel_velocity, const Point & ball,
    const Vector2 & ball_velocity, const Vector2 & kick_dir, double dt,
    const KickLineConfig & config)
  {
    constexpr double MIN_BACK = 0.05;  // これより前にいれば、ボールの後方にいるとみなさない [m]
    const Vector2 left(-kick_dir.y(), kick_dir.x());
    const double back = -rel.dot(kick_dir);
    const double lateral = rel.dot(left);
    if (
      back <= MIN_BACK ||
      std::abs(lateral) >= (active_ ? config.exit_lateral : config.enter_lateral)) {
      reset();
      return std::nullopt;
    }
    active_ = true;
    const double hold = pushing_ ? config.push_hold : 1.0;
    pushing_ = std::abs(lateral) < config.push_lateral * hold &&
               std::abs(rel_velocity.dot(left)) < config.push_lateral_speed * hold;
    if (std::abs(lateral) < config.integral_zone) {
      bias_ = std::clamp(
        bias_ - lateral * config.integral * dt, -config.integral_limit, config.integral_limit);
    }
    const double target_back =
      pushing_
        ? std::clamp(
            back - config.carrot, KICK_TOUCH_DISTANCE - config.push_distance, KICK_TOUCH_DISTANCE)
        : KICK_TOUCH_DISTANCE + config.margin + config.cone * std::abs(lateral);
    return Output{
      ball + ball_velocity * config.lead - kick_dir * target_back + left * bias_, pushing_};
  }

private:
  bool active_ = false;
  bool pushing_ = false;
  double bias_ = 0.0;  // 目標を横へずらす量 [m]
};
}  // namespace crane::skills

#endif  // CRANE_ROBOT_SKILLS__LINE_KICK_PATH_HPP_
