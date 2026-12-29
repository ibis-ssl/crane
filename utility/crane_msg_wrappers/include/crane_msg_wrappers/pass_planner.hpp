// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_MSG_WRAPPERS__PASS_PLANNER_HPP_
#define CRANE_MSG_WRAPPERS__PASS_PLANNER_HPP_

#include <crane_geometry/boost_geometry.hpp>
#include <crane_msg_wrappers/pass_rating.hpp>
#include <crane_physics/pass_feasibility.hpp>
#include <crane_physics/pass_rating_math.hpp>
#include <functional>
#include <optional>
#include <string>

namespace crane
{
struct WorldModelWrapper;

struct PassPlannerConfig
{
  /// 初速の下限 2.0 は下げない。1.5 に下げると、到達速度は設計どおりになるが、遅いパスに
  /// 出し手自身が追いついて触り直し、成功が 15 試行中 7 回から 4 回に落ちた。
  /// 上限を上げると飛行時間が縮み、受け手の届く範囲が狭くなって候補がなくなる。
  /// ball_deceleration は、評価のたびにボールの物理モデルの値で上書きする。
  /// 受け手の加速度は、蹴った後に受けに行く Receive と同じ値にする。指令の上限（5.0）で
  /// 見積もると、間に合わない受け手を選び、受領点のずれと受け損ねが増えた。
  ReceiveFeasibilityParams feasibility{
    .receiver_max_acceleration = motion_profiles::FRIEND_INTERCEPT.max_acceleration,
    .receiver_max_velocity = motion_profiles::FRIEND_INTERCEPT.max_velocity,
    .min_initial_speed = 2.0,
    .max_initial_speed = 5.5};

  /// 採用するスコアの下限。構造の異なる 3 配置で最良スコアは 0.13〜0.46 だった。
  /// 自ゴールの減点が自ゴールから約 6.8 m 以内で上限に張り付くため、0.5 では成立しない。
  double min_score = 0.2;

  /// 採用するのに要る、敵がボールに間に合わない余裕 [s]。蹴るまでに縮むぶんを見込む。
  double min_enemy_slack = 0.2;

  /// 受領点とフィールド境界の間に要る余裕 [m]。境界の近くでは、受け手が後ろへ回り込めず
  /// 受け損なったボールがそのまま外へ出る（9 試行中 5 回）。
  double field_margin = 0.5;

  /// ほかの味方が先に触れるとみなすのに要る、時間の差 [s]
  double friend_lead_time = 0.0;

  /// 蹴るまでの時間 [s]。その間も受け手は走れるが、敵とほかの味方も動く。
  /// planPass は候補ごとに estimateKickLeadTime() で上書きする。
  double kick_lead_time = 0.0;

  // 受け手の周りの探索点
  double search_resolution = 0.3;  // [m]
  double search_radius = 2.5;      // [m]
  int search_directions = 16;
  int max_candidates = 800;  // 評価する点の上限
};

/// 採点の前にパスが成立しないとわかった理由
enum class PassFailure {
  NONE,
  BAD_RECEIVE_POINT,  ///< 受領点に使えない場所
  BALL_SHORT,         ///< ボールが届かない
  RECEIVER_LATE,      ///< 受け手が間に合わない
  FRIEND_FIRST,       ///< ほかの味方が先に触る
};

/// あるパスを今の状況で評価した結果
struct PassEvaluation
{
  PassFailure failure = PassFailure::NONE;
  double kick_lead_time = 0.0;  ///< 評価に使った、蹴るまでの時間 [s]
  bool feasible = false;        ///< 受領点が使え、受け手が間に合い、ほかの味方が先に触らないか
  ReceiveFeasibility flight;    ///< 所要時間と初速。feasible が false でも入る
  PassRating rating;            ///< feasible のときだけ入る

  [[nodiscard]] auto isAcceptable(double min_score) const -> bool
  {
    return feasible && std::isfinite(rating.score) && rating.score >= min_score;
  }
};

/// @brief 採用できない理由を表す、集計用の名前。採用できるなら空
///
/// スコアが足りないときは、迎撃と遮蔽のうち、より大きく減点したほうを返す。
/// どちらも減点していなければ LOW_VALUE。
auto getRejectionReason(const PassEvaluation & evaluation, double min_score) -> std::string;

struct PassCandidate
{
  int receiver_id = -1;
  Point receive_point = Point::Zero();
  PassEvaluation evaluation;
};

/// @brief 出し手が origin のボールを receive_point へ蹴るまでの時間 [s] を見積もる
auto estimateKickLeadTime(
  WorldModelWrapper & world_model, const Point & origin, int kicker_id, const Point & receive_point)
  -> double;

/// @brief origin から receive_point へ直進で蹴り、receiver_id が受けるパスを評価する
auto evaluatePass(
  WorldModelWrapper & world_model, const Point & origin, int kicker_id, int receiver_id,
  const Point & receive_point, const PassPlannerConfig & config) -> PassEvaluation;

/// @brief kicker_id が出すパスのうち、最もスコアの高いものを探す
///
/// 状態を持たない。同じ状況なら同じ結果を返すので、揺れを抑えるのは呼び出し元の役目になる。
/// 受け手は、使える味方（ゴールキーパーと出し手を除く）のうち can_receive が true のロボット。
auto planPass(
  WorldModelWrapper & world_model, const Point & origin, int kicker_id,
  const std::function<bool(int)> & can_receive, const PassPlannerConfig & config)
  -> std::optional<PassCandidate>;
}  // namespace crane

#endif  // CRANE_MSG_WRAPPERS__PASS_PLANNER_HPP_
