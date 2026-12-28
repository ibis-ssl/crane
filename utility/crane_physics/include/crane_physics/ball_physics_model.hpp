// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_PHYSICS__BALL_PHYSICS_MODEL_HPP_
#define CRANE_PHYSICS__BALL_PHYSICS_MODEL_HPP_

#include <algorithm>
#include <cmath>
#include <crane_physics/ball_info.hpp>
#include <memory>
#include <optional>

namespace crane
{
/// @brief 放物運動するボールが地面（z = 0）に着くまでの時間 [s]
///
/// z(t) = pos_z + vel_z * t + 0.5 * gravity * t^2 = 0 を解く。gravity は負。
/// z(t) は上に凸なので、大きい方の根が「下降して地面に達する時刻」になる。
/// 小さい方の根は、pos_z < 0 から上昇して地面を通過する時刻なので使わない。
///
/// 着地時刻の計算はこの関数だけに置く。
///
/// @return 着地までの時間。すでに着地している（根が 0 以下）なら 0。
///         地面に届かない（pos_z < 0 のまま上がりきらない）なら空。
inline auto parabolicLandingTime(double pos_z, double vel_z, double gravity)
  -> std::optional<double>
{
  const double a = 0.5 * gravity;
  const double discriminant = vel_z * vel_z - 4.0 * a * pos_z;
  if (discriminant < 0.0) {
    return std::nullopt;
  }
  const double sqrt_discriminant = std::sqrt(discriminant);
  const double landing_time =
    std::max((-vel_z + sqrt_discriminant) / (2.0 * a), (-vel_z - sqrt_discriminant) / (2.0 * a));
  return landing_time > 1e-6 ? landing_time : 0.0;
}

class BallPhysicsModel
{
public:
  struct Config
  {
    /// ER-Force シミュレータ実測値。yaml（erforce_ball_physics.yaml）と
    /// pass_kick::kDefaultDeceleration に揃える。
    /// yaml を読まない経路（単体テスト等）でもここが使われるので、
    /// 片方だけ更新すると経路によって物理が変わる。
    double deceleration = 0.36;      // 転がり時の減速度 (m/s²)
    double gravity = -9.81;          // 重力加速度 (m/s²)
    double air_resistance = 0.0;     // 空気抵抗係数
    double height_threshold = 0.05;  // 飛行判定の高度閾値 (m)
    double speed_threshold = 0.1;    // 移動判定の速度閾値 (m/s)
    double stop_threshold = 0.05;    // 停止判定の速度閾値 (m/s)
  };

  BallPhysicsModel();
  explicit BallPhysicsModel(const Config & config);

  ~BallPhysicsModel() = default;

  // YAML設定ファイル読み込み
  static auto loadConfigFromYAML(const std::string & yaml_file_path) -> Config;

  // 状態推定
  [[nodiscard]] auto estimateStateFromMeasurement(
    const Vector3 & position, const Vector3 & velocity) const -> Ball::State;

  [[nodiscard]] auto checkStateTransition(
    Ball::State current_state, const Vector3 & position, const Vector3 & velocity) const
    -> Ball::State;

  // 予測計算
  [[nodiscard]] auto predictPosition(
    const Point & position, const Point & velocity, Ball::State state, double pos_z, double vel_z,
    double time_ahead) const -> Point;

  [[nodiscard]] auto predictVelocity(
    const Point & position, const Point & velocity, Ball::State state, double pos_z, double vel_z,
    double time_ahead) const -> Point;

  [[nodiscard]] auto getStopTime(
    const Point & velocity, Ball::State state, double pos_z, double vel_z) const -> double;

  [[nodiscard]] auto getMaxDistance(
    const Point & position, const Point & velocity, Ball::State state, double pos_z,
    double vel_z) const -> double;

  // 設定アクセサ
  [[nodiscard]] auto getConfig() const -> const Config & { return config_; }

  auto setConfig(const Config & config) -> void { config_ = config; }

  // 静的ファクトリーメソッド
  [[nodiscard]] static auto getDefaultConfig() -> Config;

  [[nodiscard]] static auto createDefault() -> BallPhysicsModel;

  // 物理定数アクセサ
  [[nodiscard]] auto getDeceleration() const -> double { return config_.deceleration; }

  [[nodiscard]] auto getGravity() const -> double { return config_.gravity; }

  [[nodiscard]] auto getAirResistance() const -> double { return config_.air_resistance; }

private:
  Config config_;

  // ヘルパー関数
  // FLYING状態のボールが着地するまでの時間 [s] を返す。predictPosition / predictVelocity /
  // getStopTime / getMaxDistance はすべてこの時刻を空中と転がりの境目に使う。
  // pos_z は接地面を 0 とする高さ [m]（上向き正、checkStateTransition も z <= 0 を着地とみなす）、
  // vel_z はその時間微分 [m/s]、config_.gravity は負値 [m/s²]。
  // z(t) = 0 の大きい方の根（下降して地面に達する時刻）を返し、それが正でない、
  // または判別式が負（地面まで上がらない）なら 0 を返す。
  [[nodiscard]] auto getFlyingLandingTime(double pos_z, double vel_z) const -> double;

  [[nodiscard]] auto getRollingStopTime(const Point & velocity) const -> double;

  [[nodiscard]] auto getRollingMaxDistance(const Point & velocity) const -> double;

  [[nodiscard]] auto getRollingPredictedPosition(
    const Point & position, const Point & velocity, double time_ahead) const -> Point;

  [[nodiscard]] auto getRollingPredictedVelocity(const Point & velocity, double time_ahead) const
    -> Point;
};

// シングルトンファクトリー
class BallPhysicsModelFactory
{
public:
  static auto getInstance() -> std::shared_ptr<BallPhysicsModel>;

  static auto createWithConfig(const BallPhysicsModel::Config & config)
    -> std::shared_ptr<BallPhysicsModel>;

  static auto createWithYAMLConfig(const std::string & yaml_file_path)
    -> std::shared_ptr<BallPhysicsModel>;

private:
  static std::shared_ptr<BallPhysicsModel> instance_;
};
}  // namespace crane

#endif  // CRANE_PHYSICS__BALL_PHYSICS_MODEL_HPP_
