// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_SKILLS__FREE_KICKER_HPP_
#define CRANE_ROBOT_SKILLS__FREE_KICKER_HPP_

#include <chrono>
#include <crane_geometry/boost_geometry.hpp>
#include <crane_robot_skills/skill_base.hpp>
#include <memory>
#include <optional>
#include <string>

namespace crane::skills
{
enum class FreeKickerState {
  ENTRY_POINT,
  APPROACH,
  ALIGN,
  KICK,
  FINISH,
};

struct FreeKickAction
{
  Point target = Point::Zero();
  double speed = 5.0;                                  // 直進で蹴るときの初速 [m/s]
  std::optional<double> chip_distance = std::nullopt;  // 入っていれば、この距離のチップで蹴る [m]
};

/// 止まったボールの後ろへ回り込み、action のとおりに 1 回だけ蹴る
class FreeKicker : public SkillBaseWithState
{
public:
  template <typename... Args>
  explicit FreeKicker(Args &&... args)
  : SkillBaseWithState(
      static_cast<int>(FreeKickerState::ENTRY_POINT), &FreeKicker::getStateName, "free_kicker",
      std::forward<Args>(args)...)
  {
    initialize();
  }

  /// どこへどう蹴るか。攻撃セッションが決める。KICK に入った後の target の変更は使わない
  FreeKickAction action;

  /// false の間は ALIGN で待つ。KICK はボールへ進むので、入った後にキックだけを止めると
  /// ボールを押してしまう
  bool can_kick = true;

  FreeKickerState getCurrentState() const
  {
    return static_cast<FreeKickerState>(SkillBaseWithState::getCurrentState());
  }

  /// 直近の試行で実際にボールが意図方向へ高速発射されたか。
  /// FINISH 状態到達時点で確定する: ball_speed > FK_KICK_DETECT_VEL かつ
  /// 意図方向との cos が FK_KICK_DIRECTION_COS_THRESHOLD を超えていれば true、
  /// FK_KICK_TIMEOUT_SEC タイムアウトで FINISH した場合は false。
  /// 試行ごと(ENTRY_POINT 自己遷移時) に false にリセットされる。
  bool kickActuallyLaunched() const { return kick_actually_launched_; }

private:
  void initialize();
  static std::string getStateName(int s);

  void resetInternalState();

  // APPROACH の周回目標をフィールド内に保つための補助
  auto fieldBoxWithMargin() const -> Box;
  auto orbitRadiusLimit(const Point & ball, double interval) const -> double;
  /// ボールの後ろへ回り込む途中の目標。フィールドの内側を通れる回り方を選ぶ
  auto getOrbitTarget(const Point & ball, double interval) const -> Point;
  auto keepStandoffInField(const Point & ball, const Point & standoff) const -> Point;
  // ボールから kick_target_ への単位ベクトル。一致する退行ケースでは攻撃方向（NaN を作らない）
  auto kickDirection(const Point & ball) const -> Vector2;
  /// ボールの手前で止まり、狙う方を向いているか
  auto isAligned() const -> bool;

  Point kick_target_{Point::Zero()};
  Point standoff_{Point::Zero()};
  // APPROACH 後半で目標を最終 standoff に固定したか（ラッチ）。
  // 自機位置に依存して動く周回目標を追い続けると ALIGN 突入条件が満たせず、
  // 満たしたときには減速していない。ラッチ時のボール位置からボールが離れたら解除して再判定する
  bool approach_final_latched_ = false;
  Point latched_ball_pos_{Point::Zero()};
  std::optional<Point> orbit_ball_pos_;  // 回り込み方を決めるのに使うボールの位置
  Point latched_standoff_{Point::Zero()};

  bool kick_started_ = false;
  std::chrono::steady_clock::time_point kick_started_time_{};

  std::optional<std::chrono::steady_clock::time_point> approach_entry_time_;
  std::optional<std::chrono::steady_clock::time_point> align_entry_time_;
  /// ALIGN で isAligned() が続いている間、その始まった時刻
  std::optional<std::chrono::steady_clock::time_point> settled_since_;

  Point align_target_locked_{Point::Zero()};

  bool kick_actually_launched_ = false;
};
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__FREE_KICKER_HPP_
