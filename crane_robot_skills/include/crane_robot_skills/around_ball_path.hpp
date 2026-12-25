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
#include <optional>
#include <vector>

namespace crane::skills
{
struct AroundBallPathConfig
{
  double side_offset = 0.20;     // ボールの横を通る点の、ボールからの距離 [m]
  double behind_offset = 0.235;  // キック線に乗る点の、ボールからの距離 [m]
  double clearance = 0.122;      // 直進してよいとみなす、経路とボール中心の最短距離 [m]
  // ボールより前（キック方向側）にいる間の clearance [m]。余裕が小さいと、直進で内側へ勢いがついて
  // から横の点に切り替わり、膨らみきれずに触れる。clearance より小さければ clearance を使う
  double ahead_clearance = 0.0;
  // 回り込む側を変えるのに必要な、逆側への横ずれ [m]。
  // 小さいと、横へ動くボールで側が入れ替わり続ける
  double side_switch = 0.03;
  // 直進してよいかを、ボールから見た機体の動きで判定する。false なら、横を通る時刻に先へ動いた
  // ボールとの間隔で判定するので、まだ手前にいるボールに近すぎることを見落とす
  bool relative_clearance = false;
  double push_distance = 0.08;  // 触れる位置からさらに押し込む距離 [m]
  double line_width = 0.023;    // キック線からの横ずれがこれ以下なら、そのまま押し込む [m]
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
      path.side = std::abs(side_lateral) > config.side_switch ? std::copysign(1.0, side_lateral)
                                                              : previous_side;
      // side_time は指令の遅れを含むので、横を通る瞬間のボールはまだ手前にいることがある。
      // 遅れがある場合とない場合のボールの両方から間隔を取る
      const Point ball_without_delay =
        ball + ball_velocity * std::max(0.0, side_time - config.response_delay);
      const Segment to_behind{robot, behind};
      double distance = std::min(
        getClosestPointAndDistance(ball_at_side, to_behind).distance,
        getClosestPointAndDistance(ball_without_delay, to_behind).distance);
      if (config.relative_clearance) {
        const double travel_time = (behind - robot).norm() / config.average_speed;
        const Segment relative_motion{robot, Point(behind - ball_velocity * travel_time)};
        distance = std::min(distance, getClosestPointAndDistance(ball, relative_motion).distance);
      }
      const double clearance =
        back < 0.0 ? std::max(config.clearance, config.ahead_clearance) : config.clearance;
      if (distance < clearance) {
        const bool outer = (ball_without_delay - ball_at_side).dot(left) * path.side > 0.0;
        Point passing_ball = outer ? ball_without_delay : ball_at_side;
        // CM4 は角の内側を通るので、逃げるボールの横では、今のボールからも間隔を取る
        if (config.relative_clearance && (ball - passing_ball).dot(left) * path.side > 0.0) {
          passing_ball = ball;
        }
        // ボールの横を過ぎていたら、横の点まで戻らずにその場で外へ離れる
        const double passed =
          config.relative_clearance ? std::clamp(back, 0.0, config.behind_offset) : 0.0;
        side_time = go(passing_ball + left * path.side * config.side_offset - kick_dir * passed);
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

struct KickLineConfig
{
  double enter_lateral = 0.057;  // 横ずれがこれより小さくなったら線を追い始める [m]
  double exit_lateral = 0.104;   // 追い始めた後は、横ずれがこれを超えるまで回り込みに戻さない [m]
  double push_lateral =
    0.010;                // 横ずれがこれより小さければ押し込む（始めた後は 1.6 倍まで許す）[m]
  double carrot = 0.162;  // 押し込むとき、機体からこれだけ先の線上の点を目標にする [m]
  double push_distance = 0.08;   // 目標は、触れる位置からこれより先へは進めない [m]
  double margin = 0.005;         // 押し込む前に待つ位置の、触れる位置からの余裕 [m]
  double cone = 0.169;           // 横ずれのこの倍だけ、待つ位置をさらに後ろへ下げる
  double lead = 0.357;           // 動くボールに並走するため、目標を先へ進める時間 [s]
  double integral = 3.47;        // 残った横ずれを打ち消す積分の強さ [1/s]
  double integral_limit = 0.04;  // 積分で動かす目標の上限 [m]
  // 横ずれがこれより小さい間だけ積分する [m]。線へ近づく途中でもためると、線を通り過ぎる
  double integral_zone = 1.0;
  double push_lateral_speed = 10.0;  // ボールに対する横速度がこれより小さければ押し込む [m/s]
};

// ボールの後方に着いた後、ボールと一緒に動くキック線を追う。
// 毎周期 planAroundBall に任せると、少しの横ずれで後方や横の点が経路に戻り、押し込みと後退を
// 繰り返すことがある。出入りの幅を変えてそれを防ぎ、機体が横へ流れる分は積分で打ち消す。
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
    constexpr double TOUCH_DISTANCE = 0.09 + 0.0215;
    constexpr double MIN_BACK = 0.05;
    const Vector2 left(-kick_dir.y(), kick_dir.x());
    const double back = -rel.dot(kick_dir);
    const double lateral = rel.dot(left);
    const double limit = active_ ? config.exit_lateral : config.enter_lateral;
    if (back <= (active_ ? MIN_BACK : TOUCH_DISTANCE) || std::abs(lateral) >= limit) {
      reset();
      return std::nullopt;
    }
    active_ = true;
    const double hold = pushing_ ? 1.6 : 1.0;
    pushing_ = std::abs(lateral) < config.push_lateral * hold &&
               std::abs(rel_velocity.dot(left)) < config.push_lateral_speed * hold;
    if (std::abs(lateral) < config.integral_zone) {
      bias_ = std::clamp(
        bias_ - lateral * config.integral * dt, -config.integral_limit, config.integral_limit);
    }
    const double target_back =
      pushing_
        ? std::clamp(back - config.carrot, TOUCH_DISTANCE - config.push_distance, TOUCH_DISTANCE)
        : TOUCH_DISTANCE + config.margin + config.cone * std::abs(lateral);
    return Output{
      ball + ball_velocity * config.lead - kick_dir * target_back + left * bias_, pushing_};
  }

private:
  bool active_ = false;
  bool pushing_ = false;
  double bias_ = 0.0;  // 目標を横へずらす量 [m]
};
}  // namespace crane::skills

#endif  // CRANE_ROBOT_SKILLS__AROUND_BALL_PATH_HPP_
