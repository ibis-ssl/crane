// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_SENDER__ATLAS_POSITION_CONTROL_HPP_
#define CRANE_SENDER__ATLAS_POSITION_CONTROL_HPP_

// Atlas（4WS）には CM4 の位置制御（mode 4 → mode 3）が無いので、visibility_graph の位置指令を
// sender 側で極座標速度に変換する。ROS に依存しないので単体でテストできる。
//
// 出典:
//   - 制御則: Orion_CM4 doc/position_control.md「制御則」（cm4/control/position_controller.cpp）
//       v = kp·e + ff、|v| <= min(linear_velocity_limit, sqrt(|ff|² + 2·deceleration·|e|))
//   - 経路追従: specs proposals/motion_control_packets.md「経路追従の候補」手順 1〜5。
//     仕様では検討中で CM4 はまだ有効にしていない。ここでは Atlas 向けに先行して実装している。
//     use_path = false にすると基本指令（サブゴール＋終端速度）だけを使う。
//
// 出力は PAD_POLAR 経路の入力（フィールド座標の極座標速度）。停止要求ではないので、
// 到着時も非停止の速度 0 を返す。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace crane::atlas_position_control
{

// range 付き 2 バイト値がゼロ埋めで -32.767 になるため、|v| >= 32 は未設定として扱う（CM4 と同じ）
constexpr double UNSET_THRESHOLD = 32.0;
// 連続する 2 頂点の距離の下限（区間 0 は機体位置なので除く）
constexpr double MIN_SEGMENT_LENGTH = 0.05;
constexpr size_t MAX_PATH_VERTICES = 4;

struct Config
{
  double kp = 2.0;
  double deceleration = 3.0;
  double tolerance = 0.01;
  double lateral_acceleration = 1.3;
  double path_deceleration = 1.2;
  double lookahead_distance = 0.3;
  bool use_path = true;
};

struct Vec2
{
  double x = 0.0;
  double y = 0.0;
};

struct Path
{
  bool valid = false;
  std::vector<Vec2> vertices;
  std::vector<double> tolerances;  // vertices と同じ長さ（足りなければ 0）
  double end_speed = 0.0;
  // 経路の世代番号（0〜31）。変わったら区間の選択をやり直す
  uint8_t generation = 0;
};

struct Input
{
  Vec2 position;  // 現在位置（vision）
  Vec2 target;    // 基本指令のサブゴール
  Vec2 terminal_velocity;
  double terminal_speed = 0.0;  // TERMINAL_VELOCITY（> 0 のとき ff をノルム制限）
  double linear_velocity_limit = 0.0;
  Path path;
};

struct Output
{
  bool valid = false;  // false なら入力が不正。速度 0 を返している
  bool at_target = false;
  bool used_path = false;
  double velocity_r = 0.0;
  double velocity_theta = 0.0;
  // 診断用
  double speed_limit = 0.0;
  double remaining = 0.0;
};

namespace detail
{
inline auto finite(const Vec2 & v) -> bool { return std::isfinite(v.x) && std::isfinite(v.y); }
inline auto sub(const Vec2 & a, const Vec2 & b) -> Vec2 { return {a.x - b.x, a.y - b.y}; }
inline auto norm(const Vec2 & a) -> double { return std::hypot(a.x, a.y); }
inline auto dist(const Vec2 & a, const Vec2 & b) -> double { return norm(sub(a, b)); }
inline auto unset(double v) -> bool { return !std::isfinite(v) || std::fabs(v) >= UNSET_THRESHOLD; }
}  // namespace detail

class Controller
{
public:
  // 経路の世代が変わったら区間の選択をやり直す。経路が無い周期でも呼んで状態を捨てる
  void resetPath()
  {
    segment_ = 0;
    has_path_ = false;
  }

  [[nodiscard]] auto compute(const Input & in, const Config & cfg) -> Output
  {
    Output out;
    if (
      !detail::finite(in.position) || !detail::finite(in.target) || detail::unset(in.target.x) ||
      detail::unset(in.target.y)) {
      resetPath();
      return out;
    }
    const double limit =
      std::isfinite(in.linear_velocity_limit) ? std::max(0.0, in.linear_velocity_limit) : 0.0;

    Vec2 target = in.target;
    Vec2 ff{0.0, 0.0};
    if (
      detail::finite(in.terminal_velocity) && !detail::unset(in.terminal_velocity.x) &&
      !detail::unset(in.terminal_velocity.y)) {
      ff = in.terminal_velocity;
    }
    double speed_limit = limit;

    if (cfg.use_path && pathUsable(in.path, limit)) {
      Vec2 path_ff;
      double path_limit;
      if (followPath(in, cfg, limit, target, path_ff, path_limit)) {
        ff = path_ff;
        speed_limit = std::min(limit, path_limit);
        out.used_path = true;
      }
    }
    if (!out.used_path) {
      resetPath();
    }

    // ff を TERMINAL_VELOCITY でノルム制限（基本指令のときだけ。経路では通過速度を直接使う）
    if (!out.used_path && in.terminal_speed > 0.0 && detail::norm(ff) > in.terminal_speed) {
      const double s = in.terminal_speed / detail::norm(ff);
      ff = {ff.x * s, ff.y * s};
    }

    const Vec2 e = detail::sub(target, in.position);
    const double e_norm = detail::norm(e);
    out.valid = true;
    out.remaining = e_norm;
    out.speed_limit = speed_limit;
    if (e_norm <= cfg.tolerance && detail::norm(ff) < 1e-3) {
      out.at_target = true;
      return out;
    }

    Vec2 v{cfg.kp * e.x + ff.x, cfg.kp * e.y + ff.y};
    const double envelope = std::sqrt(
      detail::norm(ff) * detail::norm(ff) + 2.0 * std::max(0.0, cfg.deceleration) * e_norm);
    const double cap = std::min(speed_limit, envelope);
    const double vn = detail::norm(v);
    if (vn > cap) {
      const double s = vn > 1e-9 ? cap / vn : 0.0;
      v = {v.x * s, v.y * s};
    }
    out.velocity_r = detail::norm(v);
    out.velocity_theta = out.velocity_r > 1e-9 ? std::atan2(v.y, v.x) : 0.0;
    return out;
  }

private:
  size_t segment_ = 0;  // 現在の区間（頂点 segment_ → segment_+1）
  bool has_path_ = false;
  uint8_t generation_ = 0;
  size_t vertex_count_ = 0;

  static auto pathUsable(const Path & p, double limit) -> bool
  {
    if (!p.valid || p.vertices.size() < 2 || p.vertices.size() > MAX_PATH_VERTICES) {
      return false;
    }
    for (const auto & v : p.vertices) {
      if (!detail::finite(v) || detail::unset(v.x) || detail::unset(v.y)) {
        return false;
      }
    }
    for (size_t i = 2; i < p.vertices.size(); ++i) {
      if (detail::dist(p.vertices[i], p.vertices[i - 1]) < MIN_SEGMENT_LENGTH) {
        return false;
      }
    }
    return std::isfinite(p.end_speed) && p.end_speed >= 0.0 && p.end_speed <= limit + 1e-6;
  }

  auto tolerance(const Path & p, size_t i) const -> double
  {
    return i < p.tolerances.size() && std::isfinite(p.tolerances[i]) ? p.tolerances[i] : 0.0;
  }

  // 頂点 i（途中）の通過速度の上限 sqrt(a_n·R_i)。終点は end_speed
  auto vertexSpeed(const Path & p, size_t i, const Config & cfg) const -> double
  {
    const size_t n = p.vertices.size();
    if (i + 1 == n) {
      return p.end_speed;
    }
    const double inf = std::numeric_limits<double>::infinity();
    const Vec2 in_dir = detail::sub(p.vertices[i], p.vertices[i - 1]);
    const Vec2 out_dir = detail::sub(p.vertices[i + 1], p.vertices[i]);
    const double ln_in = detail::norm(in_dir);
    const double ln_out = detail::norm(out_dir);
    if (ln_in < 1e-9 || ln_out < 1e-9) {
      return inf;
    }
    const double cos_phi =
      std::clamp((in_dir.x * out_dir.x + in_dir.y * out_dir.y) / (ln_in * ln_out), -1.0, 1.0);
    const double phi = std::acos(cos_phi);
    const double delta = tolerance(p, i);
    constexpr double deg = M_PI / 180.0;
    if (phi < 1.0 * deg && delta > 0.0) {
      return inf;
    }
    if (delta <= 0.0 || phi > 170.0 * deg) {
      return 0.0;
    }
    // L_i: 区間 1 以降の隣接区間の短いほう（区間 0 は機体位置なので除く）
    double L = ln_out;
    if (i >= 2) {
      L = std::min(L, ln_in);
    }
    const double c = std::cos(phi / 2.0);
    const double r1 = delta * c / (1.0 - c);
    const double r2 = L / (2.0 * std::tan(phi / 2.0));
    const double R = std::min(r1, r2);
    return std::sqrt(std::max(0.0, cfg.lateral_acceleration * R));
  }

  auto followPath(
    const Input & in, const Config & cfg, double /*limit*/, Vec2 & target, Vec2 & pass_vel,
    double & speed_limit) -> bool
  {
    const Path & p = in.path;
    const size_t n = p.vertices.size();
    // 再計画（世代・頂点数の変化）や経路追従の中断後は、先頭の区間から選び直す。
    // 古い区間番号を使うと、新しい経路の最初の回避頂点を飛ばしうる
    if (!has_path_ || generation_ != p.generation || vertex_count_ != n || segment_ + 1 >= n) {
      segment_ = 0;
    }
    has_path_ = true;
    generation_ = p.generation;
    vertex_count_ = n;

    double t_raw = 0.0;
    auto project = [&](size_t s, double & t_out) {
      const Vec2 a = p.vertices[s];
      const Vec2 d = detail::sub(p.vertices[s + 1], a);
      const double len2 = d.x * d.x + d.y * d.y;
      double t =
        len2 > 1e-12 ? ((in.position.x - a.x) * d.x + (in.position.y - a.y) * d.y) / len2 : 0.0;
      t_raw = t;
      t = std::clamp(t, 0.0, 1.0);
      t_out = t;
      return Vec2{a.x + d.x * t, a.y + d.y * t};
    };

    // 現在の区間と次の区間のうち最も近いほうへ射影する（同等 2 cm 以内なら前の区間）。後戻りしない
    double t_cur = 0.0;
    Vec2 q = project(segment_, t_cur);
    if (segment_ + 2 < n) {
      double t_next = 0.0;
      const Vec2 q_next = project(segment_ + 1, t_next);
      if (detail::dist(q_next, in.position) + 0.02 < detail::dist(q, in.position)) {
        ++segment_;
        q = q_next;
        t_cur = t_next;
      }
    }
    // 現在の区間の終わりの頂点が停止点でなく近ければ通過済みにする（終点は通過しない）
    while (segment_ + 2 < n) {
      const size_t i = segment_ + 1;
      const double delta = tolerance(p, i);
      if (
        delta > 0.0 && detail::dist(in.position, p.vertices[i]) <= std::max(delta, cfg.tolerance)) {
        ++segment_;
        t_cur = 0.0;
        q = project(segment_, t_cur);
      } else {
        break;
      }
    }

    // 射影点から各頂点までの経路長。最後の区間で終点を行き過ぎたときは、射影点が終点に固定され
    // 経路長が 0 になって戻り指令が消えるので、実際の行き過ぎ量を足す
    const double overshoot =
      (segment_ + 2 == n && t_raw > 1.0) ? detail::dist(in.position, q) : 0.0;
    std::array<double, MAX_PATH_VERTICES> d_from_q{};
    for (size_t j = segment_ + 1; j < n; ++j) {
      d_from_q[j] = (j == segment_ + 1)
                      ? detail::dist(q, p.vertices[j]) + overshoot
                      : d_from_q[j - 1] + detail::dist(p.vertices[j - 1], p.vertices[j]);
    }
    auto envelope_at = [&](double offset) {
      // 射影点から offset 先の点での、先の頂点・終点に基づく速度上限
      double v = std::numeric_limits<double>::infinity();
      for (size_t j = segment_ + 1; j < n; ++j) {
        const double d = std::max(0.0, d_from_q[j] - offset);
        const double vj = vertexSpeed(p, j, cfg);
        v = std::min(v, std::sqrt(vj * vj + 2.0 * cfg.path_deceleration * d));
      }
      return v;
    };

    const Vec2 seg_end = p.vertices[segment_ + 1];
    const double to_end = detail::dist(q, seg_end);
    const double ahead = std::min(cfg.lookahead_distance, to_end);
    const Vec2 dir_vec = detail::sub(seg_end, p.vertices[segment_]);
    const double dir_len = detail::norm(dir_vec);
    if (dir_len < 1e-9) {
      return false;
    }
    const Vec2 dir{dir_vec.x / dir_len, dir_vec.y / dir_len};
    target = {q.x + dir.x * ahead, q.y + dir.y * ahead};

    speed_limit = envelope_at(0.0);
    // 終点を行き過ぎているときは、進行方向への通過速度を足さない（終点へ戻る向きと逆になる）
    const double pass_speed = overshoot > 0.0 ? 0.0 : envelope_at(ahead);
    pass_vel = {dir.x * pass_speed, dir.y * pass_speed};
    return std::isfinite(speed_limit) && std::isfinite(pass_speed);
  }
};

}  // namespace crane::atlas_position_control

#endif  // CRANE_SENDER__ATLAS_POSITION_CONTROL_HPP_
