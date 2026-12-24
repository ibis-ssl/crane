// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__AROUND_BALL_PATH_HPP_
#define CRANE_ROBOT_SKILLS__AROUND_BALL_PATH_HPP_

#include <algorithm>
#include <cmath>
#include <crane_geometry/boost_geometry.hpp>
#include <crane_geometry/geometry_operations.hpp>
#include <vector>

namespace crane::skills
{
struct AroundBallPathConfig
{
  double side_offset = 0.20;     // ボールの横を通る点の、ボールからの距離 [m]
  double behind_offset = 0.235;  // キック線に乗る点の、ボールからの距離 [m]
  double clearance = 0.122;      // 直進してよいとみなす、経路とボール中心の最短距離 [m]
  double push_distance = 0.08;   // 触れる位置からさらに押し込む距離 [m]
  double line_width = 0.023;     // キック線からの横ずれがこれ以下なら、そのまま押し込む [m]
  // キック線からの横ずれがこれより大きい間は、押し込む点を経路に入れない [m]。CM4 は後方の点の
  // 0.1 m ほど手前で次の点へ曲がり始めるので、入れておくと線に乗る前にボールへ向かってしまう
  double push_lateral = 0.05;
  // キック線からの横ずれの、この倍だけ反対側を狙って押し込む。押し込む点は触れる位置より先にあり、
  // 線上を狙うだけでは触れる時点で横ずれが残る
  double lateral_gain = 1.3;
  double average_speed = 1.7;    // ボールの動きを見越すときに仮定する、経路上の平均の速さ [m/s]
  double response_delay = 0.24;  // 指令が動きに表れるまでの遅れ [s]
};

struct AroundBallPath
{
  std::vector<Point> vertices;  // 機体中心が通る点
  bool pushing = false;         // 最後の点がボールを押し込む点か（false なら後方の点で終わる）
  double side = 1.0;            // 回り込む側（キック方向に対して左が +1）
};

// robot と ball には同じ時刻の位置を渡す。
// 機体中心の経路を、機体 → ボールの横 → キック線上の後方 → 押し込む点 の折れ線で作る。
// 直進してもボールに当たらない区間の点は省く。各点は、機体がそこへ着く時刻のボールを基準に置く。
// ボールの真正面にいるときは左右どちらも同じ長さなので、毎周期入れ替わらないよう前回の側を使う
inline auto planAroundBall(
  const Point & robot, const Point & ball, const Vector2 & ball_velocity, const Vector2 & kick_dir,
  double previous_side, const AroundBallPathConfig & config) -> AroundBallPath
{
  constexpr double TOUCH_DISTANCE = 0.09 + 0.0215;
  const Vector2 left(-kick_dir.y(), kick_dir.x());

  AroundBallPath path;
  double side_time = 0.0;
  double behind_time = 0.0;
  double touch_time = 0.0;
  // 点の位置と着く時刻は互いに依存するので、数回繰り返して合わせる
  for (int i = 0; i < 5; ++i) {
    const Point ball_at_side = ball + ball_velocity * side_time;
    const Point ball_at_behind = ball + ball_velocity * behind_time;
    const Point ball_at_touch = ball + ball_velocity * touch_time;
    const Point behind = ball_at_behind - kick_dir * config.behind_offset;
    const Point push = ball_at_touch + kick_dir * (config.push_distance - TOUCH_DISTANCE);

    path.vertices.clear();
    double length = 0.0;
    const auto go = [&](const Point & next) {
      length += (next - (path.vertices.empty() ? robot : path.vertices.back())).norm();
      path.vertices.push_back(next);
      return config.response_delay + length / config.average_speed;
    };

    // 線に乗ったかは同じ時刻の位置どうしで比べる。先へ進めたボールと比べると、横に動くボールと
    // 並走していてもずれているように見える
    const Vector2 rel = robot - ball;
    const double back = -rel.dot(kick_dir);
    const double lateral = rel.dot(left);
    // キック線の後方の扇形の中にいれば、横ずれは押し込みながら直せる
    const bool on_line =
      back > 0.0 &&
      std::abs(lateral) <= config.line_width * std::max(1.0, back / config.behind_offset);
    if (!on_line) {
      const double side_lateral = (robot - ball_at_side).dot(left);
      path.side = std::abs(side_lateral) > 0.03 ? std::copysign(1.0, side_lateral) : previous_side;
      // side_time は指令の遅れを含むので、横を通る瞬間のボールはまだ手前にいることがある。
      // 遅れがある場合とない場合のボールの両方から間隔を取る
      const Point ball_without_delay =
        ball + ball_velocity * std::max(0.0, side_time - config.response_delay);
      const Segment to_behind{robot, behind};
      const double distance = std::min(
        getClosestPointAndDistance(ball_at_side, to_behind).distance,
        getClosestPointAndDistance(ball_without_delay, to_behind).distance);
      if (distance < config.clearance) {
        const bool outer = (ball_without_delay - ball_at_side).dot(left) * path.side > 0.0;
        const Point & passing_ball = outer ? ball_without_delay : ball_at_side;
        side_time = go(passing_ball + left * path.side * config.side_offset);
      }
      behind_time = go(behind);
    } else {
      path.side = previous_side;
    }
    path.pushing = on_line || (back > 0.0 && std::abs(lateral) <= config.push_lateral);
    touch_time = go(on_line ? Point(push - left * lateral * config.lateral_gain) : push) -
                 std::min(config.push_distance, length) / config.average_speed;
  }
  if (!path.pushing) path.vertices.pop_back();
  return path;
}
}  // namespace crane::skills

#endif  // CRANE_ROBOT_SKILLS__AROUND_BALL_PATH_HPP_
