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
// 出典（Orion_CM4 と同じ計算を、Atlas 向けに sender へ移植している）:
//   - 制御則: Orion_CM4 doc/position_control.md「制御則」（cm4/control/position_controller.cpp）
//       v = kp·e + ff、|v| <= min(linear_velocity_limit, sqrt(|ff|² + 2·deceleration·|e|))
//   - 経路追従: Orion_CM4 cm4/control/path_follower.cpp と、specs
//     common/motion_control_packets.md「経路追従」（手順 1〜5、区間の選択、停止点）。
//     use_path = false にすると基本指令（サブゴール＋終端速度）だけを使う。
//
// CM4 の path_follower との違い（意図的）:
//   - 最後の区間で終点を行き過ぎたとき、射影点が終点に固定されて速度上限が 0 になり、戻る指令が
//     消える。ここでは行き過ぎた距離を経路長に足し、通過速度を 0 にして終点へ戻す。
//   - 頂点の同一判定は符号化値ではなく座標の近さ（1 mm 未満）で行う。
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
// 機体から折れ線までの距離の上限。これを超えたら経路を使わない
constexpr double MAX_CROSS_TRACK = 0.5;
// 経路を使わなかった期間がこれを超えたら保持を消す [s]
constexpr double HOLD_CLEAR_S = 0.03;
// 区間の距離が同等とみなす差 [m]。同等なら前の区間を優先する
constexpr double SEGMENT_TIE_DISTANCE = 0.02;
// 停止点を通過済みとみなす実測速度の上限 [m/s]、近傍の距離 [m]、近傍に留まる時間 [s]
constexpr double STOP_SPEED_THRESHOLD = 0.05;
constexpr double STOP_NEAR_DISTANCE = 0.05;
constexpr double STOP_TIMEOUT_S = 0.5;
// 速度推定の窓 [s]
constexpr double SPEED_WINDOW_S = 0.05;
// φ がこれ未満なら角の上限なし、これを超えたら v = 0 [rad]
constexpr double STRAIGHT_ANGLE = 0.017453293;
constexpr double UTURN_ANGLE = 2.9670597;
// 区間長がこれ未満のとき、その区間の向きは定義しない
constexpr double DEGENERATE_SEGMENT = 1e-3;
// 頂点 1 の進入方向を更新してよい、区間 0 の最小の長さ [m]
constexpr double DIR_HOLD_REFRESH_LENGTH = 0.15;
// 同一頂点とみなす座標差 [m]（符号化の 1 LSB は約 1 mm）
constexpr double SAME_VERTEX_TOLERANCE = 5e-4;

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
  // 経路の世代番号（0〜31）。変わったら区間の保持を捨てる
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
  double now_s = 0.0;  // 単調な時刻 [s]。停止点の判定と保持の消去に使う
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
inline auto add(const Vec2 & a, const Vec2 & b) -> Vec2 { return {a.x + b.x, a.y + b.y}; }
inline auto scale(const Vec2 & a, double k) -> Vec2 { return {a.x * k, a.y * k}; }
inline auto dot(const Vec2 & a, const Vec2 & b) -> double { return a.x * b.x + a.y * b.y; }
inline auto cross(const Vec2 & a, const Vec2 & b) -> double { return a.x * b.y - a.y * b.x; }
inline auto norm(const Vec2 & a) -> double { return std::hypot(a.x, a.y); }
inline auto dist(const Vec2 & a, const Vec2 & b) -> double { return norm(sub(a, b)); }
inline auto unset(double v) -> bool { return !std::isfinite(v) || std::fabs(v) >= UNSET_THRESHOLD; }
inline auto same(const Vec2 & a, const Vec2 & b) -> bool
{
  return std::fabs(a.x - b.x) < SAME_VERTEX_TOLERANCE &&
         std::fabs(a.y - b.y) < SAME_VERTEX_TOLERANCE;
}

struct Projection
{
  Vec2 point;
  double t_raw = 0.0;  // クランプ前
  double distance = 0.0;
};

inline auto projectToSegment(const Vec2 & p, const Vec2 & a, const Vec2 & b) -> Projection
{
  const Vec2 ab = sub(b, a);
  const double len2 = dot(ab, ab);
  Projection r;
  r.t_raw = len2 > 1e-9 ? dot(sub(p, a), ab) / len2 : 0.0;
  const double t = std::clamp(r.t_raw, 0.0, 1.0);
  r.point = add(a, scale(ab, t));
  r.distance = norm(sub(p, r.point));
  return r;
}
}  // namespace detail

class Controller
{
public:
  // 経路追従の状態を捨てる
  void resetPath() { state_ = PathState{}; }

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

    if (cfg.use_path && in.path.valid && pathUsable(in, limit)) {
      Vec2 path_ff;
      double path_limit = 0.0;
      if (followPath(in, cfg, target, path_ff, path_limit)) {
        ff = path_ff;
        speed_limit = std::min(limit, path_limit);
        out.used_path = true;
      }
    }

    // ff を TERMINAL_VELOCITY でノルム制限（基本指令のときだけ。経路では通過速度を直接使う）
    if (!out.used_path && in.terminal_speed > 0.0 && detail::norm(ff) > in.terminal_speed) {
      ff = detail::scale(ff, in.terminal_speed / detail::norm(ff));
    }

    const Vec2 e = detail::sub(target, in.position);
    const double e_norm = detail::norm(e);
    out.valid = true;
    out.remaining = e_norm;
    out.speed_limit = speed_limit;
    if (e_norm <= cfg.tolerance && detail::norm(ff) < 1e-3) {
      out.at_target = true;
    } else {
      Vec2 v{cfg.kp * e.x + ff.x, cfg.kp * e.y + ff.y};
      const double envelope = std::sqrt(
        detail::norm(ff) * detail::norm(ff) + 2.0 * std::max(0.0, cfg.deceleration) * e_norm);
      const double cap = std::min(speed_limit, envelope);
      const double vn = detail::norm(v);
      if (vn > cap) {
        v = vn > 1e-9 ? detail::scale(v, cap / vn) : Vec2{};
      }
      out.velocity_r = detail::norm(v);
      out.velocity_theta = out.velocity_r > 1e-9 ? std::atan2(v.y, v.x) : 0.0;
    }
    // 停止点の通過判定に、直前の制御結果（到着）を使う（CM4 の notifyPathFollowControlResult）
    state_.last_at_target = out.used_path && out.at_target;
    return out;
  }

private:
  struct PathState
  {
    // 現在の区間の始点頂点と世代番号（区間は前へだけ進める）
    bool has_hold = false;
    Vec2 hold;
    uint8_t hold_generation = 0;
    // 頂点 1 の進入方向（頂点 0 の位置雑音で φ_1 が揺れるのを防ぐ）
    bool has_dir_hold = false;
    Vec2 dir_hold_vertex;
    Vec2 dir_hold;
    // 通過済みの停止点
    bool has_passed_stop = false;
    Vec2 passed_stop;
    // 直前の周期で現在の区間の終わりが未通過の停止点だったか
    bool awaiting_stop = false;
    Vec2 awaiting;
    bool last_at_target = false;
    bool stop_near = false;
    double stop_near_since = 0.0;
    // 実測速度の推定（停止点の判定用。位置の差分）
    bool has_ref = false;
    Vec2 ref_pos;
    double ref_time = 0.0;
    double speed = 0.0;
    // 経路を最後に使った時刻
    bool has_last_use = false;
    double last_use = 0.0;
  };
  PathState state_;

  static auto pathUsable(const Input & in, double limit) -> bool
  {
    const Path & p = in.path;
    if (p.vertices.size() < 2 || p.vertices.size() > MAX_PATH_VERTICES) {
      return false;
    }
    for (const auto & v : p.vertices) {
      if (!detail::finite(v) || detail::unset(v.x) || detail::unset(v.y)) {
        return false;
      }
    }
    for (size_t i = 1; i + 1 < p.vertices.size(); ++i) {
      if (detail::dist(p.vertices[i + 1], p.vertices[i]) < MIN_SEGMENT_LENGTH) {
        return false;
      }
    }
    if (!std::isfinite(p.end_speed) || p.end_speed < 0.0 || p.end_speed > limit + 1e-6) {
      return false;
    }
    // 機体から折れ線までの距離
    double min_dist = std::numeric_limits<double>::infinity();
    for (size_t s = 0; s + 1 < p.vertices.size(); ++s) {
      min_dist = std::min(
        min_dist, detail::projectToSegment(in.position, p.vertices[s], p.vertices[s + 1]).distance);
    }
    return min_dist <= MAX_CROSS_TRACK;
  }

  static auto tolerance(const Path & p, size_t i) -> double
  {
    return i < p.tolerances.size() && std::isfinite(p.tolerances[i]) ? p.tolerances[i] : 0.0;
  }

  auto followPath(
    const Input & in, const Config & cfg, Vec2 & target, Vec2 & pass_vel, double & speed_limit)
    -> bool
  {
    constexpr double kInf = std::numeric_limits<double>::infinity();
    constexpr double kEps = 1e-6;
    const Path & p = in.path;
    const int n = static_cast<int>(p.vertices.size());
    const int nseg = n - 1;
    const Vec2 pos = in.position;
    auto vtx = [&](int i) -> const Vec2 & { return p.vertices[static_cast<size_t>(i)]; };

    // --- 保持の消去: 経路を使わなかった期間が長い、または世代番号が変わった ---
    if (state_.has_last_use && in.now_s - state_.last_use > HOLD_CLEAR_S) {
      resetPath();
    }
    if (state_.has_hold && state_.hold_generation != p.generation) {
      state_.has_hold = false;
      state_.has_dir_hold = false;
      state_.has_passed_stop = false;
      state_.awaiting_stop = false;
      state_.stop_near = false;
    }

    // --- 実測速度の推定（停止点の判定用） ---
    if (!state_.has_ref) {
      state_.ref_pos = pos;
      state_.ref_time = in.now_s;
      state_.has_ref = true;
      state_.speed = 0.0;
    } else if (in.now_s - state_.ref_time >= SPEED_WINDOW_S) {
      state_.speed = detail::dist(pos, state_.ref_pos) / (in.now_s - state_.ref_time);
      state_.ref_pos = pos;
      state_.ref_time = in.now_s;
    }

    // --- 区間の長さと向き ---
    std::array<double, MAX_PATH_VERTICES> seg_len{};
    std::array<Vec2, MAX_PATH_VERTICES> seg_dir{};
    for (int s = 0; s < nseg; ++s) {
      const Vec2 d = detail::sub(vtx(s + 1), vtx(s));
      seg_len[s] = detail::norm(d);
      if (seg_len[s] >= DEGENERATE_SEGMENT) {
        seg_dir[s] = detail::scale(d, 1.0 / seg_len[s]);
      }
    }
    // 向きが未定義の区間は次の区間の向きを借りる
    for (int s = nseg - 1; s >= 0; --s) {
      if (seg_len[s] < DEGENERATE_SEGMENT && s + 1 < nseg) {
        seg_dir[s] = seg_dir[s + 1];
      }
    }

    auto isStopVertex = [&](int i) {
      return i >= 1 && i <= n - 2 && tolerance(p, static_cast<size_t>(i)) <= kEps;
    };
    auto isPassedStop = [&](int i) {
      return state_.has_passed_stop && detail::same(vtx(i), state_.passed_stop);
    };
    auto markPassed = [&](int i) {
      state_.has_passed_stop = true;
      state_.passed_stop = vtx(i);
      state_.awaiting_stop = false;
      state_.stop_near = false;
    };

    // --- 手順 1: 現在の区間 ---
    int lo = 0;
    if (state_.has_hold) {
      for (int i = 0; i < nseg; ++i) {
        if (detail::same(vtx(i), state_.hold)) {
          lo = i;
          break;
        }
      }
    }
    int s = lo;
    if (lo + 1 < nseg && !(isStopVertex(lo + 1) && !isPassedStop(lo + 1))) {
      const double d_first = detail::projectToSegment(pos, vtx(lo), vtx(lo + 1)).distance;
      const double d_second = detail::projectToSegment(pos, vtx(lo + 1), vtx(lo + 2)).distance;
      if (d_second + SEGMENT_TIE_DISTANCE < d_first) {
        s = lo + 1;
      }
    }
    // 現在の区間の終わりの頂点（終点を除く）を通過済みにして次の区間へ進める
    while (s < nseg - 1) {
      const int i = s + 1;
      if (isStopVertex(i)) {
        bool passed = isPassedStop(i);
        if (
          !passed && state_.awaiting_stop && detail::same(state_.awaiting, vtx(i)) &&
          state_.last_at_target && state_.speed < STOP_SPEED_THRESHOLD) {
          passed = true;
        }
        if (!passed) {
          // 停止点の近傍に留まり続けたら通過済みにする（P 制御の手前止まり対策）
          if (detail::norm(detail::sub(pos, vtx(i))) <= STOP_NEAR_DISTANCE) {
            if (!state_.stop_near) {
              state_.stop_near = true;
              state_.stop_near_since = in.now_s;
            } else if (in.now_s - state_.stop_near_since > STOP_TIMEOUT_S) {
              passed = true;
            }
          } else {
            state_.stop_near = false;
          }
        }
        if (!passed) {
          break;
        }
        markPassed(i);
        ++s;
        continue;
      }
      const double tol = std::max(tolerance(p, static_cast<size_t>(i)), cfg.tolerance);
      if (detail::dist(pos, vtx(i)) <= tol) {
        ++s;
        continue;
      }
      break;
    }

    // 次の周期の停止点判定のために、現在の区間の終わりが未通過の停止点かを覚える
    {
      const int end_i = s + 1;
      if (isStopVertex(end_i) && !isPassedStop(end_i)) {
        state_.awaiting_stop = true;
        state_.awaiting = vtx(end_i);
      } else {
        state_.awaiting_stop = false;
        state_.stop_near = false;
      }
    }

    // 現在の区間の始点頂点と世代番号を保持する（区間は前へだけ進める）
    state_.has_hold = true;
    state_.hold = vtx(s);
    state_.hold_generation = p.generation;

    const auto proj = detail::projectToSegment(pos, vtx(s), vtx(s + 1));
    const Vec2 P = proj.point;

    // --- 手順 2: 頂点の速度の上限 ---
    auto incomingDir = [&](int i) -> Vec2 {
      if (i >= 2) {
        return seg_dir[i - 1];
      }
      // i == 1（このとき s == 0）。頂点 0 は機体位置なので、保持した向きを使う
      const Vec2 & v1 = vtx(1);
      const bool matches = state_.has_dir_hold && detail::same(state_.dir_hold_vertex, v1);
      if (matches) {
        if (seg_len[0] >= DIR_HOLD_REFRESH_LENGTH) {
          state_.dir_hold = seg_dir[0];
        }
        return state_.dir_hold;
      }
      if (seg_len[0] >= DEGENERATE_SEGMENT) {
        state_.has_dir_hold = true;
        state_.dir_hold_vertex = v1;
        state_.dir_hold = seg_dir[0];
        return seg_dir[0];
      }
      return seg_dir[1];  // 向きが取れないときは直進扱い（φ = 0）
    };

    const double a_n = std::max(cfg.lateral_acceleration, kEps);
    const double a_p = std::max(cfg.path_deceleration, kEps);
    std::array<double, MAX_PATH_VERTICES> vertex_limit{};
    vertex_limit.fill(kInf);
    vertex_limit[n - 1] = p.end_speed;
    for (int i = s + 1; i <= n - 2; ++i) {
      const double delta = tolerance(p, static_cast<size_t>(i));
      const Vec2 din = incomingDir(i);
      const Vec2 dout = seg_dir[i];
      const double phi = std::fabs(std::atan2(detail::cross(din, dout), detail::dot(din, dout)));
      if (delta <= kEps || phi > UTURN_ANGLE) {
        vertex_limit[i] = 0.0;
        continue;
      }
      if (phi < STRAIGHT_ANGLE) {
        continue;  // 上限なし
      }
      const double half = phi * 0.5;
      const double c = std::cos(half);
      const double r_tol = delta * c / std::max(1.0 - c, kEps);
      // 隣り合う区間のうち区間 1 以降の短いほう（区間 0 は機体位置が始点なので除く）
      double adj = seg_len[i];
      if (i - 1 >= 1) {
        adj = std::min(adj, seg_len[i - 1]);
      }
      const double r_seg = adj / (2.0 * std::tan(half));
      vertex_limit[i] = std::sqrt(a_n * std::min(r_tol, r_seg));
    }

    // --- 手順 3: 速度の上限（射影した点より先の各頂点と終点の制動曲線） ---
    // 最後の区間で終点を行き過ぎたときは、射影点が終点に固定されて経路長が 0 になり、戻る指令が
    // 消える。行き過ぎた距離を足して、終点へ戻れるようにする（CM4 にはない補正）
    const double overshoot = (s == nseg - 1 && proj.t_raw > 1.0) ? detail::dist(pos, P) : 0.0;
    const double lin_limit = std::max(0.0, in.linear_velocity_limit);
    std::array<double, MAX_PATH_VERTICES> dist_to_vertex{};
    const double seg_remaining = detail::dist(vtx(s + 1), P);
    dist_to_vertex[s + 1] = seg_remaining + overshoot;
    for (int j = s + 2; j < n; ++j) {
      dist_to_vertex[j] = dist_to_vertex[j - 1] + seg_len[j - 1];
    }
    speed_limit = lin_limit;
    for (int j = s + 1; j < n; ++j) {
      if (vertex_limit[j] == kInf) {
        continue;
      }
      speed_limit = std::min(
        speed_limit, std::sqrt(vertex_limit[j] * vertex_limit[j] + 2.0 * a_p * dist_to_vertex[j]));
    }

    // --- 手順 4: 目標点（射影した点から lookahead だけ先。現在の区間の終わりを越えない） ---
    const double lookahead = std::max(cfg.lookahead_distance, kEps);
    const double adv = std::min(lookahead, seg_remaining);
    const Vec2 dir = seg_dir[s];
    target = detail::add(P, detail::scale(dir, adv));

    // --- 手順 5: 通過速度（目標点での手順 3 と同じ式。行き過ぎているときは 0） ---
    double pass_speed = lin_limit;
    for (int j = s + 1; j < n; ++j) {
      if (vertex_limit[j] == kInf) {
        continue;
      }
      const double d = std::max(0.0, dist_to_vertex[j] - adv);
      pass_speed =
        std::min(pass_speed, std::sqrt(vertex_limit[j] * vertex_limit[j] + 2.0 * a_p * d));
    }
    if (overshoot > 0.0) {
      pass_speed = 0.0;
    }
    pass_vel = detail::scale(dir, pass_speed);

    state_.has_last_use = true;
    state_.last_use = in.now_s;
    return std::isfinite(speed_limit) && std::isfinite(pass_speed) && detail::finite(target);
  }
};

}  // namespace crane::atlas_position_control

#endif  // CRANE_SENDER__ATLAS_POSITION_CONTROL_HPP_
