// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_LOCAL_PLANNER__VISIBILITY_GRAPH_HPP_
#define CRANE_LOCAL_PLANNER__VISIBILITY_GRAPH_HPP_

#include <algorithm>
#include <crane_geometry/boost_geometry.hpp>
#include <optional>
#include <vector>

namespace crane::visibility_graph
{

struct Obstacle
{
  enum class Type { CIRCLE, BOX, CAPSULE };

  Type type = Type::CIRCLE;
  Circle circle{Point::Zero(), 0.0};
  Box box{};
  Capsule capsule{};
  // nearestDynamicEscape 専用の形状。経路計画用の capsule は相対速度で自機側へ伸びるため、
  // 静止ロボットへ近づくだけで「食い込み」になり退避が誤発火する。退避判定は相手の実位置と
  // 相手自身の予測移動だけで行う。makeCapsule では capsule と同じ形状になる。
  Capsule escape_capsule{};

  bool is_dynamic_robot = false;

  static auto makeCircle(const Point & center, double radius) -> Obstacle;
  static auto makeBox(const Box & box) -> Obstacle;
  static auto makeCapsule(const Capsule & capsule, bool is_dynamic_robot = false) -> Obstacle;
  /**
  * @brief 指定した点が、障害物の境界からどれだけ離れているかを計算する
  *
  * @param point 指定した点
  * @retval <0 点が障害物の内側にある
  * @retval 0 点が障害物の境界上にある
  * @retval >0 点が障害物の外側にある
  */
  [[nodiscard]] auto signedDistance(const Point & point) const -> double;

  /**
   * @brief 指定した点が障害物の内側にあるときに、外側に押し出す
   *
   * @param point 指定点
   * @param clearance クリアランス
   * @return Point 押し出したあとの点
   */
  [[nodiscard]] auto projectOutside(const Point & point, double clearance = 1e-3) const -> Point;
};

class VisibilityGraph
{
public:
  struct Config
  {
    int circle_samples = 12;
    int capsule_end_samples = 6;
    double node_clearance = 1e-3;
  };

  void configure(const Config & config) { config_ = config; }

  /**
   * @brief start から goal まで、障害物を避ける可視グラフ上の最短経路を求める
   *
   * @param start 経路の始点
   * @param goal 経路の終点
   * @param obstacles 障害物リスト
   * @return std::optional<std::vector<Point>> 生成された経路。経路が生成できなかった場合は std::nullopt
   */
  [[nodiscard]] auto plan(
    const Point & start, const Point & goal, const std::vector<Obstacle> & obstacles) const
    -> std::optional<std::vector<Point>>;

  /**
  * @brief 経路の各線分に障害物との干渉がないかチェックする
  *
  * @param path チェック対象のパス
  * @param obstacles 障害物リスト
  * @retval true 経路が障害物と干渉していない
  * @retval false 経路が障害物と干渉する
  */
  [[nodiscard]] auto isPathVisible(
    const std::vector<Point> & path, const std::vector<Obstacle> & obstacles) const -> bool;

  /**
    * @brief 指定した点が、移動ロボットの障害物に食い込んでいる場合、障害物の外側に押し出す
    *
    * 判定には Obstacle::escape_capsule（相手の実位置 + 相手自身の予測移動）を使う。
    *
    * @param point 指定点
    * @param obstacles 障害物リスト
    * @param inside_margin 「食い込み」と判定する符号付き距離の上限。退避中はこの値を正にして
    *                      ヒステリシスをかけ、境界すれすれで退避と復帰を往復させない
    * @param escape_clearance 退避先を境界からどれだけ外側に置くか（node_clearance に加算）。
    *                         inside_margin よりロボット側の到達許容誤差ぶん以上大きくすること。
    *                         同程度だと機体が解除線の手前で止まり、退避が固着する
    * @return std::optional<Point> 押し出したあとの点
    */
  [[nodiscard]] auto nearestDynamicEscape(
    const Point & point, const std::vector<Obstacle> & obstacles, double inside_margin = 0.0,
    double escape_clearance = 0.0) const -> std::optional<Point>;

private:
  /**
   * @brief 障害物を囲む軸平行矩形境界。辺との重なりが無ければ厳密判定を省ける。
   * 円・カプセルは半径ぶん広げてあるので、この判定は必ず保守的（取りこぼさない）
   *
   */
  struct ObstacleBounds
  {
    double min_x = 0.0;
    double min_y = 0.0;
    double max_x = 0.0;
    double max_y = 0.0;
  };

  /**
   * @brief 衝突判定の簡易化のために、障害物を囲む矩形を作成する
   *
   * @param obstacles 障害物リスト
   * @return std::vector<ObstacleBounds> 作成した矩形境界
   */
  [[nodiscard]] static auto computeObstacleBounds(const std::vector<Obstacle> & obstacles)
    -> std::vector<ObstacleBounds>;

  /**
  * @brief 矩形境界リストと、障害物リストから、線分が障害物と干渉していないかを判定する
  *
  * @param from 始点
  * @param to 終点
  * @param obstacles 障害物リスト
  * @param bounds 障害物の矩形境界リスト
  * @retval true 経路が障害物と干渉していない
  * @retval false 経路が障害物と干渉する
  */
  [[nodiscard]] auto isEdgeVisible(
    const Point & from, const Point & to, const std::vector<Obstacle> & obstacles,
    const std::vector<ObstacleBounds> & bounds) const -> bool;

  /**
   * @brief 障害物の周りに回避するための座標を生成する
   *
   * @param obstacles 障害物
   * @return std::vector<Point> 回避するために生成した座標
   */
  [[nodiscard]] auto generateNodes(const std::vector<Obstacle> & obstacles) const
    -> std::vector<Point>;

  Config config_;
};

/**
 * @brief 経路再計画の戦略
 */
enum class ReplanAction {
  USE_DIRECT_PATH,      ///< 直接経路を使用する
  REUSE_RETAINED_PATH,  ///< 保持している経路を再利用する
  RUN_FULL_REPLAN       ///< 経路を完全に再計画する
};

/**
 * @brief どの経路を使うか判定する
 *
 * @param has_safe_retained_path 既存経路が安全か
 * @param direct_path_visible 直線経路が安全か
 * @param full_replan_due 経路再生成をする時刻になったか
 * @retval USE_DIRECT_PATH: 直線経路が安全なのでそれを使う
 * @retval REUSE_RETAINED_PATH: 保持経路が安全なのでそれを使う
 * @retval RUN_FULL_REPLAN: 全グラフ再計算を行う
 */
[[nodiscard]] auto decideReplanAction(
  bool has_safe_retained_path, bool direct_path_visible, bool full_replan_due) -> ReplanAction;

/**
 * @brief 経路の長さを計算する
 *
 * @param path 経路
 * @return double 経路の長さ
 */
[[nodiscard]] auto pathLength(const std::vector<Point> & path) -> double;

/**
 * @brief firstWaypointBeyond の結果
 */
struct WaypointChoice
{
  size_t index = 0;         ///< path 上の添字（path.size() >= 2 なら 1 以上）
  double arc_length = 0.0;  ///< path[0] から path[index] までの弧長
};

/**
 * @brief 現在位置（path[0]）から十分離れた最初の中継点を選ぶ
 *
 * trimPathFromCurrent の射影点や plan() の押し出し始点は現在位置から 1mm 程度のことがあり、
 * そのまま目標にすると「今いる場所へ行け、ただし終端速度は大きく」という指令になり、
 * 終端速度ベクトルの向きだけがフレームごとに反転する。見つからなければ終点を返す。
 *
 * @param path 経路（2 点以上）
 * @param min_distance 中継点までの最小弧長 [m]
 * @return WaypointChoice 選んだ中継点の添字と弧長
 */
[[nodiscard]] auto firstWaypointBeyond(const std::vector<Point> & path, double min_distance)
  -> WaypointChoice;

/**
 * @brief 既に通過した経路を切り捨てる
 *
 * @param current 現在位置
 * @param path 経路
 * @return std::vector<Point> 切り詰めた経路（先頭は current、経路が 2 点未満なら空）
 */
[[nodiscard]] auto trimPathFromCurrent(const Point & current, const std::vector<Point> & path)
  -> std::vector<Point>;

/**
 * @brief 経路の頂点 1 が、機体の背後に残った短い突起（射影点・過去の始点の名残）か判定する
 *
 * 頂点 0（機体位置）から頂点 1 までが短く、その向きが「頂点 0 から最初に十分離れた頂点」への
 * 向きと逆向き（内積が負）のとき、頂点 1 は通過済みの区間に残った突起とみなす。
 * 突起が複数の頂点に連なる場合（過去の始点が背後へ並ぶ）も、先頭から 1 つずつ判定して除ける。
 * そのまま送ると、CM4 が頂点 1 へ向かう逆向きの指令を一瞬出し、突起の座標が毎周期動くので
 * 世代番号も毎周期進む（仕様の「射影点を送信経路から除く」）。
 *
 * @param path 経路（先頭が機体位置）
 * @param max_stub_length 突起とみなす |頂点 1 - 頂点 0| と、基準頂点の距離 [m]
 */
[[nodiscard]] inline auto isLeadingStub(
  const std::vector<Point> & path, double max_stub_length = 0.35) -> bool
{
  if (path.size() < 3) {
    return false;
  }
  const Vector2 incoming = path[1] - path[0];
  if (incoming.norm() >= max_stub_length) {
    return false;
  }
  Vector2 reference = path.back() - path[0];
  for (size_t i = 2; i < path.size(); ++i) {
    if ((path[i] - path[0]).norm() >= max_stub_length) {
      reference = path[i] - path[0];
      break;
    }
  }
  return incoming.dot(reference) < 0.0;
}

/**
 * @brief trimPathFromCurrent が挿入した射影点（頂点 1）を取り除く
 *
 * 射影点は機体位置から経路へ下ろした足で、経路の本物の頂点ではない。保持経路にそのまま残すと、
 * 次周期の刈り込みで過去の始点・射影点が背後に積み重なる（足跡）。また送信経路に含めると、
 * 射影点は機体と一緒に毎周期動くので世代番号が毎周期進む。
 *
 * @param trimmed trimPathFromCurrent の結果（先頭が機体位置）
 * @param original 刈り込み前の経路
 * @return 頂点 1 が original の頂点でなければそれを除いた経路。そうでなければ trimmed のまま
 */
[[nodiscard]] inline auto removeProjectionPoint(
  const std::vector<Point> & trimmed, const std::vector<Point> & original) -> std::vector<Point>
{
  if (trimmed.size() < 3) {
    return trimmed;
  }
  for (size_t i = 1; i < original.size(); ++i) {
    if ((original[i] - trimmed[1]).norm() < 1e-6) {
      return trimmed;
    }
  }
  std::vector<Point> result = trimmed;
  result.erase(result.begin() + 1);
  return result;
}

/**
 * @brief 世代番号の判定に使う途中頂点（頂点 1 以降の、機体位置でも終点でもない頂点）を取り出す
 *
 * 送信経路の頂点 1 が射影点・機体近傍の点・背後の突起のときは、見通しの都合で送信経路に残っていても
 * 本物の頂点ではない（機体と一緒に毎周期動く）。これを含めて比較すると世代番号が毎周期進むので、
 * 比較用の列からは除く。送信する頂点列そのものは変えない。
 *
 * @param tx_path 送信経路（先頭が機体位置、末尾が終点）
 * @param vertex1_is_projection 頂点 1 が trimPathFromCurrent の射影点であることが分かっているか
 * @param near_robot_distance この距離以内の頂点 1 は機体位置とみなす [m]
 */
[[nodiscard]] inline auto generationVertices(
  const std::vector<Point> & tx_path, bool vertex1_is_projection, double near_robot_distance = 0.05)
  -> std::vector<Point>
{
  std::vector<Point> result;
  for (size_t i = 1; i + 1 < tx_path.size(); ++i) {
    if (
      i == 1 && (vertex1_is_projection || (tx_path[1] - tx_path[0]).norm() < near_robot_distance ||
                 isLeadingStub(tx_path))) {
      continue;
    }
    result.push_back(tx_path[i]);
  }
  return result;
}

/**
 * @brief 途中頂点が前周期のどれとも一致しないものがあれば世代番号を進めるべきか判定する
 *
 * 先頭通過による除去や末尾追加は許容し、対応する途中頂点自体が動いたときだけ進める。
 * 直線経路から迂回経路へ切り替わったときも進める。
 */
[[nodiscard]] inline auto shouldAdvanceGeneration(
  const std::vector<Point> & current, const std::vector<Point> & previous, double tolerance = 0.02)
  -> bool
{
  if (current.empty()) {
    return false;
  }
  if (previous.empty()) {
    return true;
  }
  for (const auto & v : current) {
    bool matched = false;
    for (const auto & q : previous) {
      if ((v - q).norm() < tolerance) {
        matched = true;
        break;
      }
    }
    if (!matched) {
      return true;
    }
  }
  return false;
}

/**
 * @brief 経路（折れ線）までの最短距離を求める
 *
 * @param point 位置
 * @param path 経路
 * @return double 最も近い区間までの距離（経路が 2 点未満なら無限大）
 */
[[nodiscard]] auto distanceToPath(const Point & point, const std::vector<Point> & path) -> double;

/**
 * @brief 経路にそって移動量分移動した先の位置を求める
 *
 * @param path 複数ポイントからなる経路
 * @param distance 移動量
 * @return Point 移動量分移動した先の位置（経路長を超える場合は終点）
 */
[[nodiscard]] auto pointAtDistance(const std::vector<Point> & path, double distance) -> Point;

/**
 * @brief サブゴールの選び方
 */
enum class SubgoalMode {
  LOOKAHEAD,      ///< 経路上 lookahead_distance 先の点
  WAYPOINT,       ///< 先読み点が不可視で、最初の中継点 path[1] を採用
  WAYPOINT_SKIP,  ///< path[1] が現在位置に近すぎるので、より先の中継点を採用
  PATH_POINT,     ///< 読み飛ばした中継点へ直接向かえないので、経路上 min_subgoal_distance 先の点
};

[[nodiscard]] auto toString(SubgoalMode mode) -> const char *;

/**
 * @brief selectSubgoal の結果
 */
struct SubgoalChoice
{
  Point point = Point::Zero();
  double arc_length = 0.0;  ///< 現在位置(path[0]) から point までの弧長
  SubgoalMode mode = SubgoalMode::LOOKAHEAD;
};

/**
 * @brief 経路からサブゴールを選ぶ
 *
 * 基本は経路上 lookahead_distance 先の点。そこへ現在位置から直接向かえないときは中継点へ
 * フォールバックするが、現在位置から min_subgoal_distance 未満の中継点は読み飛ばす。
 * 読み飛ばした先の中継点へ現在位置から直接向かうと障害物の角をかすめる場合は、
 * 経路に沿って min_subgoal_distance だけ進んだ点を採用し、退化した path[1] には戻さない。
 *
 * @param graph 可視性判定に使うグラフ
 * @param current 現在位置（path[0] と一致している前提）
 * @param path 選択済みの経路（2 点以上）
 * @param obstacles 障害物
 * @param lookahead_distance 先読み距離 [m]
 * @param min_subgoal_distance 中継点までの最小弧長 [m]
 * @return SubgoalChoice
 */
[[nodiscard]] auto selectSubgoal(
  const VisibilityGraph & graph, const Point & current, const std::vector<Point> & path,
  const std::vector<Obstacle> & obstacles, double lookahead_distance, double min_subgoal_distance)
  -> SubgoalChoice;

/**
 * @brief 制動の計算に使ってよい減速度を返す
 *
 * 送信する加速度上限は、Main が減速の上限にも使う（3.0 未満は 3.0 に置き換える。
 * G474 control_speed.c の setTargetAccel）。計画減速度がそれを超えると、計画した距離で止まれない。
 *
 * @param planning_deceleration 計画減速度 [m/s^2]
 * @param max_acceleration 送信する加速度上限 [m/s^2]
 */
[[nodiscard]] inline auto achievableDeceleration(
  double planning_deceleration, double max_acceleration) -> double
{
  constexpr double kMainMinAcceleration = 3.0;
  return std::min(planning_deceleration, std::max(kMainMinAcceleration, max_acceleration));
}

/**
 * @brief 経路の各中間頂点の旋回角に応じた通過速度上限と手前からの減速上限を計算する
 *
 * @param path 経路（2 点以上）
 * @param reference_arc_length 評価基準点（サブゴール等）の path[0] からの弧長 [m]
 * @param planning_deceleration 計画減速度 [m/s^2]
 * @param lateral_acceleration 横加速度上限 [m/s^2]
 * @param corner_tolerance 頂点での許容誤差 [m]
 * @param max_velocity 速度上限 [m/s]
 * @return double 制限された速度上限 [m/s]
 */
[[nodiscard]] auto computeCornerLimitedSpeed(
  const std::vector<Point> & path, double reference_arc_length, double planning_deceleration,
  double lateral_acceleration, double corner_tolerance, double max_velocity) -> double;

/**
 * @brief 経路の末尾へ、目標の後に続く頂点（先読み）を足す
 *
 * 前の頂点との区間が min_segment 未満の点は足さずに読み飛ばす。前の頂点との見通しが
 * 障害物で通らない点に当たったら、そこで打ち切る（障害物を避ける経路は組まない）。
 * path が 2 頂点未満のときは何もしない。
 *
 * @param graph 見通し判定に使うグラフ
 * @param path 経路（足す先。呼び出し側のコピーを渡す）
 * @param lookahead 先読み頂点（順番どおり）
 * @param obstacles 障害物
 * @param min_segment 足してよい最小の区間長 [m]
 */
auto appendLookaheadVertices(
  const VisibilityGraph & graph, std::vector<Point> & path, const std::vector<Point> & lookahead,
  const std::vector<Obstacle> & obstacles, double min_segment) -> void;

/**
 * @brief 予測されたロボットの障害物を作成する
 *
 * @param ego_velocity 自分の速度
 * @param ego_radius 自分の半径
 * @param other_position 他のロボットの位置
 * @param other_velocity 他のロボットの速度
 * @param other_radius 他のロボットの半径
 * @param prediction_horizon 予測時間
 * @param safety_margin セーフティマージン
 * @return Obstacle 作成された障害物
 */
[[nodiscard]] auto makePredictedRobotObstacle(
  const Vector2 & ego_velocity, double ego_radius, const Point & other_position,
  const Vector2 & other_velocity, double other_radius, double prediction_horizon,
  double safety_margin) -> Obstacle;

/// 敵ロボットへの接近速度の制限（SSL ルールの Crashing 対策）の設定
struct CrashAvoidanceConfig
{
  double speed_limit = 1.5;        ///< 許す相対接近速度 [m/s]
  double safety_margin = 0.3;      ///< speed_limit から引く余裕 [m/s]
  double contact_distance = 0.18;  ///< 2 台が接触する中心間距離 [m]
  /// 指令してから減速が始まるまでの遅れ [s]。8番機の実測は 0.21〜0.27 だが、
  /// 対戦で衝突を減らすため大きめに取り、早めに減速させる
  double reaction_time = 0.35;
  /// 最も近づくときの中心間距離がこれ以下なら、ぶつかる敵とみなす [m]
  double collision_distance = 0.3;
  /// 最も近づいてもこれ以上離れている敵は制限しない。間は滑らかにつなぐ [m]
  double clear_distance = 0.5;
  /// 敵へ向かう成分は、敵がどれだけ速く迫っていてもこの値までは許す [m/s]。
  /// 0 にすると、敵へわずかでも向かう経路の上限がすべて 0 になり、横へ抜ける動きも止まる
  double min_approach_speed = 0.3;
};

/**
 * @brief 敵 1 台に対する接近速度の制限から、経路方向の速度上限を求める
 *
 * 遅れのあと減速して、接触する時点で許す相対接近速度まで落とせる速度を上限にする。
 * 経路方向の速度のうち、敵へ向かう成分だけを制限する。敵から離れる向きと、
 * 今の速度のままでも、進む向きへ加速しても、十分に離れてすれ違う敵では制限しない。
 *
 * @param position 自機の位置
 * @param direction 進む向き（長さは問わない）
 * @param velocity 今の速度
 * @param enemy_position 敵の位置
 * @param enemy_velocity 敵の速度
 * @param max_velocity 制限前の速度上限 [m/s]
 * @param deceleration 減速度 [m/s^2]
 * @param config 設定
 * @return 経路方向の速度上限 [m/s]。制限がなければ max_velocity
 */
[[nodiscard]] auto crashAvoidanceSpeedLimit(
  const Point & position, const Vector2 & direction, const Vector2 & velocity,
  const Point & enemy_position, const Vector2 & enemy_velocity, double max_velocity,
  double deceleration, const CrashAvoidanceConfig & config) -> double;

/**
 * @brief 今の速度で進んでも、進入禁止の箱の手前で止まれる速度の上限を求める
 *
 * 経路は箱を避けていても、ほかの機体を避ける中間点が箱のすぐ手前にあると、
 * 遅れのある機体は止まりきれずに入る。箱の面に垂直な速度だけを抑えるので、面に沿う移動は遅くしない。
 *
 * @param position 機体の位置
 * @param velocity 機体の速度
 * @param box 進入禁止の箱（余白を含む）
 * @param deceleration 減速度 [m/s^2]
 * @param reaction_time 減速が始まるまでの遅れ [s]
 * @param max_velocity 制限前の速度上限 [m/s]
 * @return 進行方向の速度上限 [m/s]。箱に向かっていないか、すでに中にいれば max_velocity
 */
[[nodiscard]] auto boxApproachSpeedLimit(
  const Point & position, const Vector2 & velocity, const Box & box, double deceleration,
  double reaction_time, double max_velocity) -> double;

/**
 * @brief 点が、動かない障害物（ペナルティエリア・ボール・配置領域・場外）の内側にあるか
 *
 * 長さ 0 の経路は見通しの判定では常に通る。目標が現在位置と同じ機体を、
 * 禁止域の中に留めないために使う。
 */
[[nodiscard]] auto isInsideStaticObstacle(
  const Point & point, const std::vector<Obstacle> & obstacles) -> bool;

/**
 * @brief 目標をフィールド境界の障害物の内側（走れる側）へ丸める
 *
 * 境界の障害物は half_width / half_height から始まり、接触も交差として扱う。
 * ちょうど境界上に丸めると見通しが必ず通らず、経路が見つからないので、わずかに内側へ置く。
 */
[[nodiscard]] auto clampInsideFieldBoundary(
  const Point & point, double half_width, double half_height) -> Point;

}  // namespace crane::visibility_graph

#endif  // CRANE_LOCAL_PLANNER__VISIBILITY_GRAPH_HPP_
