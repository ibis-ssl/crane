// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <cmath>
#include <crane_geometry/geometry_operations.hpp>
#include <crane_robot_skills/free_kicker.hpp>
#include <magic_enum/magic_enum.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>

namespace crane::skills
{
namespace
{
constexpr double FK_KICK_DETECT_VEL = 0.7;
constexpr double FK_KICK_DIRECTION_COS_THRESHOLD = 0.7;
constexpr double FK_APPROACH_PHASE_TIMEOUT = 6.0;
// 位置・向き・速度がこの範囲に収まり続けたら、蹴り始める。TIGERs 戦 10 試合の軌跡に当てはめると、
// 1 秒待ってから蹴るのと同じ精度（向き 0.8°、位置 1 cm）のまま、待ちが中央値で 0.3 秒になる
constexpr double FK_SETTLED_POSITION_ERROR = 0.02;       // [m]
constexpr double FK_SETTLED_ANGLE_ERROR = deg2rad(2.0);  // [rad]
constexpr double FK_SETTLED_SPEED = 0.1;                 // [m/s]
constexpr double FK_SETTLED_DURATION = 0.1;              // [s]
// 収まらなくても蹴り始めるまでの時間 [s]。ライン際では目標の位置まで行けないことがある
constexpr double FK_ALIGN_TIMEOUT_SEC = 1.0;
constexpr double FK_KICK_TIMEOUT_SEC = 3.0;
// フィールド余裕の計算に使う実機半径。RobotInfo::geometry() は 0.06 で実機より小さい
constexpr double FK_ROBOT_RADIUS = 0.09;
// SSL 公式球の半径（直径 43mm）
constexpr double FK_BALL_RADIUS = 0.0215;
// APPROACH 目標を最終 standoff に固定してよい条件: 自機から最終 standoff への直線がボール中心から
// これ以上離れていること。ボール回避を無効にしているので、直線上でボールに触れない保証が要る。
// 角度（ボール後方 ±45°）で判定すると、ライン際でフィールド内に収めた周回目標からは満たせず、
// 6 秒タイムアウトで APPROACH をやり直し続ける
constexpr double FK_APPROACH_BALL_CLEARANCE = FK_ROBOT_RADIUS + FK_BALL_RADIUS + 0.02;
// 周回で、ボールの真後ろからこの角度以内まで来れば、最終 standoff へ直進できる [rad]
constexpr double FK_ORBIT_GOAL_ANGLE = deg2rad(70.0);
constexpr double FK_ORBIT_LOOKAHEAD = deg2rad(60.0);  // 周回の目標を、どれだけ先に置くか [rad]
// どちら回りでもフィールド内を通れないコーナーで、ロボット中心がラインから出てよい距離 [m]。
// プランナは 0.2 m まで許す
constexpr double FK_ORBIT_MAX_OVERRUN = 0.1;

auto segmentClearsBall(const Point & from, const Point & to, const Point & ball) -> bool
{
  return getClosestPointAndDistance(ball, Segment(from, to)).distance >= FK_APPROACH_BALL_CLEARANCE;
}
}  // namespace

std::string FreeKicker::getStateName(int s)
{
  return std::string(magic_enum::enum_name(static_cast<FreeKickerState>(s)));
}

void FreeKicker::resetInternalState()
{
  kick_started_ = false;
  kick_target_ = action.target;
  approach_entry_time_ = std::nullopt;
  align_entry_time_ = std::nullopt;
  settled_since_ = std::nullopt;
  align_target_locked_ = Point::Zero();
  kick_actually_launched_ = false;
  approach_final_latched_ = false;
  latched_ball_pos_ = Point::Zero();
  orbit_ball_pos_ = std::nullopt;
  latched_standoff_ = Point::Zero();
}

void FreeKicker::initialize()
{
  setParameter("approach_max_velocity", 1.5);
  setParameter("align_max_velocity", 0.3);
  setParameter("kick_max_velocity", 0.5);
  setParameter("approach_distance", 0.15);
  setParameter("approach_position_tolerance", 0.05);
  // ALIGN へ進んでよい速度上限。0.8 m/s で突入すると位置制御器が 0.09 m 過走してボールを小突く
  // （2026-09-20 bag）。0.3 m/s なら減速度 3 m/s^2 で過走 0.015 m に収まる
  setParameter("approach_exit_speed", 0.3);
  // 最終 standoff からこの距離以内で、そこへの直線がボールに触れなければ目標を固定する。
  // 周回半径 0.30 の上でボール後方 80° にいても届くよう 0.40（機体〜standoff 約 0.31）
  setParameter("approach_final_latch_distance", 0.40);
  // ラッチ後にボールがこれ以上動いたら解除して再判定する（固定 standoff がボールを横切らないため）
  setParameter("approach_relatch_ball_move", 0.05);
  // フィールドラインからロボット中心までに残す余裕（ロボット半径に加算）
  setParameter("field_margin", 0.05);

  using S = FreeKickerState;
  auto s = [](S st) { return static_cast<int>(st); };

  // ENTRY_POINT: 自己遷移で内部状態リセット後、必ず APPROACH へ
  addTransition(s(S::ENTRY_POINT), s(S::ENTRY_POINT), [this]() -> bool {
    resetInternalState();
    return false;
  });
  addTransition(s(S::ENTRY_POINT), s(S::APPROACH), []() -> bool { return true; });

  // 狙いが変わったら、回り込みからやり直す。KICK では、触った後かもしれないので変えない
  for (const auto state : {S::APPROACH, S::ALIGN}) {
    addTransition(
      s(state), s(S::ENTRY_POINT), [this]() -> bool { return action.target != kick_target_; });
  }

  addStateFunction(s(S::APPROACH), [this]() -> Status {
    if (!approach_entry_time_.has_value()) {
      approach_entry_time_ = std::chrono::steady_clock::now();
    }

    const Point ball_pos = world_model()->ball().pos;
    const double interval = getParameter<double>("approach_distance");
    const Vector2 kick_dir = kickDirection(ball_pos);
    // ALIGN の align_target_locked_ と同じ式。ラッチ後はここへ終端速度 0 で減速させる
    const Point final_standoff = ball_pos - kick_dir * interval;

    if (
      approach_final_latched_ &&
      (ball_pos - latched_ball_pos_).norm() > getParameter<double>("approach_relatch_ball_move")) {
      // ボールが動いた。固定 standoff へ直進すると新しいボール位置を横切りかねないので再判定
      approach_final_latched_ = false;
    }
    if (!approach_final_latched_) {
      const Point robot_pos = robot()->pose.pos;
      const bool near_final =
        (robot_pos - final_standoff).norm() < getParameter<double>("approach_final_latch_distance");
      // 自機位置に依存して動く周回目標の追いかけ回しを止める。最終 standoff への直線が
      // ボールに触れないことを幾何で確かめる（APPROACH はボール回避を無効にしている）
      if (near_final && segmentClearsBall(robot_pos, final_standoff, ball_pos)) {
        approach_final_latched_ = true;
        latched_ball_pos_ = ball_pos;
        latched_standoff_ = final_standoff;
      }
    }

    if (approach_final_latched_) {
      standoff_ = latched_standoff_;
    } else {
      // 周回半径はフィールド境界までの余裕で上限を切り、standoff をフィールド内に保つ。
      // 以前は disableFieldBoundary() でプランナのクランプを外していたが、コーナーでは
      // 周回目標がタッチライン外へ出てロボットが境界へ向かう原因になっていた。
      // 観測の揺れで近回りと遠回りが入れ替わらないよう、ボールが動くまで同じ位置で考える
      if (
        !orbit_ball_pos_ ||
        (ball_pos - *orbit_ball_pos_).norm() > getParameter<double>("approach_relatch_ball_move")) {
        orbit_ball_pos_ = ball_pos;
      }
      standoff_ = getOrbitTarget(*orbit_ball_pos_, interval);
    }

    command->setMaxVelocity("FreeKicker::APPROACH", getParameter<double>("approach_max_velocity"))
      .setTargetPosition(standoff_, 0.0)
      .lookAtFrom(kick_target_, ball_pos)
      .disableBallAvoidance()
      .disablePlacementAvoidance()
      .dribble(0.0)
      .setOmegaLimit(10.0);
    command->addPlanningFactor("FreeKickerApproachLatched", approach_final_latched_ ? "1" : "0");

    return Status::RUNNING;
  });
  // ラッチ済み（目標が固定）かつ到達かつ減速済みのときだけ ALIGN へ進む。
  // #1360 で振動対策として ALIGN 側の条件を外した経緯があるため、ALIGN から出る辺は増やさない
  addTransition(s(S::APPROACH), s(S::ALIGN), [this]() -> bool {
    return approach_final_latched_ &&
           command->getTargetDistance() < getParameter<double>("approach_position_tolerance") &&
           robot()->vel.linear.norm() < getParameter<double>("approach_exit_speed");
  });
  addTransition(s(S::APPROACH), s(S::ENTRY_POINT), [this]() -> bool {
    using std::chrono::duration;
    using std::chrono::duration_cast;
    using std::chrono::steady_clock;
    return approach_entry_time_.has_value() &&
           duration_cast<duration<double>>(steady_clock::now() - *approach_entry_time_).count() >
             FK_APPROACH_PHASE_TIMEOUT;
  });

  addStateFunction(s(S::ALIGN), [this]() -> Status {
    if (!align_entry_time_.has_value()) {
      align_entry_time_ = std::chrono::steady_clock::now();
      // APPROACH 最終地点と整合させるため、進入時のボール位置を基準に1回だけ計算してロック
      const Point ball_pos = world_model()->ball().pos;
      align_target_locked_ =
        ball_pos - kickDirection(ball_pos) * getParameter<double>("approach_distance");
    }

    command->setTargetPosition(align_target_locked_)
      .lookAtFrom(kick_target_, world_model()->ball().pos)
      .setMaxVelocity("FreeKicker::ALIGN", getParameter<double>("align_max_velocity"))
      .disableBallAvoidance()
      .disablePlacementAvoidance();

    if (!isAligned()) {
      settled_since_ = std::nullopt;
    } else if (!settled_since_) {
      settled_since_ = std::chrono::steady_clock::now();
    }

    return Status::RUNNING;
  });
  addTransition(s(S::ALIGN), s(S::KICK), [this]() -> bool {
    using std::chrono::duration;
    using std::chrono::steady_clock;
    const auto has_passed = [](const auto & since, double seconds) {
      return since && duration<double>(steady_clock::now() - *since).count() >= seconds;
    };
    return can_kick && (has_passed(settled_since_, FK_SETTLED_DURATION) ||
                        has_passed(align_entry_time_, FK_ALIGN_TIMEOUT_SEC));
  });

  addStateFunction(s(S::KICK), [this]() -> Status {
    if (!kick_started_) {
      kick_started_ = true;
      kick_started_time_ = std::chrono::steady_clock::now();
    }

    command
      ->setTargetPosition(
        world_model()->ball().pos + kickDirection(world_model()->ball().pos) * 0.1)
      .lookAtFrom(kick_target_, robot()->pose.pos)
      .setMaxVelocity("FreeKicker::KICK", getParameter<double>("kick_max_velocity"))
      .disableBallAvoidance()
      .disablePlacementAvoidance();
    // 衝突回避は有効のまま（KickOld と異なる、フィールド外押し出し防止の肝）

    if (action.chip_distance) {
      command->setKickWithChipTargetDistance(*action.chip_distance);
    } else {
      command->setKickStraightTargetSpeed(action.speed);
    }

    return Status::RUNNING;
  });
  // KICK → ENTRY_POINT のリトライ遷移は意図的に設けない（ダブルタッチ防止）
  // 同じ FINISH 遷移でも、ボールが意図方向に飛んだ場合は kick_actually_launched_=true、
  // タイムアウトで諦めた場合は false にして外部 (Session) から判別できるようにする。
  addTransition(s(S::KICK), s(S::FINISH), [this]() -> bool {
    if (!kick_started_) return false;

    using std::chrono::duration;
    using std::chrono::duration_cast;
    using std::chrono::steady_clock;
    double elapsed =
      duration_cast<duration<double>>(steady_clock::now() - kick_started_time_).count();
    if (elapsed > FK_KICK_TIMEOUT_SEC) {
      kick_actually_launched_ = false;
      return true;
    }

    double ball_speed = world_model()->ball().vel.norm();
    if (ball_speed > FK_KICK_DETECT_VEL) {
      Vector2 ball_vel_dir = world_model()->ball().vel.normalized();
      Vector2 intended_dir = kickDirection(world_model()->ball().pos);
      if (ball_vel_dir.dot(intended_dir) > FK_KICK_DIRECTION_COS_THRESHOLD) {
        kick_actually_launched_ = true;
        return true;
      }
    }
    return false;
  });

  addStateFunction(s(S::FINISH), [this]() -> Status {
    // 蹴り終えた位置で止まる。ボール回避を戻すと、近くに残ったボールから離れようと動き出す
    command->stopHere().disableBallAvoidance().disablePlacementAvoidance();
    return Status::SUCCESS;
  });
}

auto FreeKicker::fieldBoxWithMargin() const -> Box
{
  const double margin = FK_ROBOT_RADIUS + getParameter<double>("field_margin");
  const Point half = world_model()->fieldSize() * 0.5;
  return Box(
    Point(-half.x() + margin, -half.y() + margin), Point(half.x() - margin, half.y() - margin));
}

auto FreeKicker::getOrbitTarget(const Point & ball, double interval) const -> Point
{
  const Point direct = computeAroundBallApproachTargetDynamic(
    ball, kick_target_, robot()->pose.pos, interval, orbitRadiusLimit(ball, interval));

  const double from = getAngle(robot()->pose.pos - ball);
  const double shorter = getAngleDiff(getAngle(-kickDirection(ball)), from);
  const double longer = shorter - std::copysign(2.0 * M_PI, shorter);
  const auto get_point = [&](double angle) -> Point {
    return ball + interval * 2.0 * getNormVec(from + angle);
  };
  const auto get_remaining = [](double angle) {
    return std::max(0.0, std::abs(angle) - FK_ORBIT_GOAL_ANGLE);
  };
  const auto can_pass = [&](double angle, const Box & box) {
    // 今の位置から刻むと、少し動くたびに判定が変わって往復するので、ボールの後ろ側から刻む
    constexpr double STEP = deg2rad(5.0);
    for (double a = get_remaining(angle); a > 0.0; a -= STEP) {
      if (!isInBox(box, get_point(std::copysign(a, angle)))) {
        return false;
      }
    }
    return true;
  };

  const Box field = fieldBoxWithMargin();
  if (isInBox(field, direct) && can_pass(shorter, field)) {
    return direct;
  }
  // 近回りがフィールドの外に当たるなら遠回りする。箱に収めるだけだと、その手前で止まってしまう
  const Point half =
    world_model()->fieldSize() * 0.5 + Point(FK_ORBIT_MAX_OVERRUN, FK_ORBIT_MAX_OVERRUN);
  for (const auto & box : {field, Box(-half, half)}) {
    for (const double angle : {shorter, longer}) {
      if (can_pass(angle, box)) {
        const double step = std::min(FK_ORBIT_LOOKAHEAD, get_remaining(angle));
        return clampPoint(get_point(std::copysign(step, angle)), -half, half);
      }
    }
  }
  return keepStandoffInField(ball, direct);
}

auto FreeKicker::orbitRadiusLimit(const Point & ball, double interval) const -> double
{
  // ボールから余裕付き境界までの距離を周回半径の上限にする。半径 <= room なら周回点は必ず箱の中。
  // 下限 interval*2 は、追従遅れで目標がボール側へ寄ってもロボットがボールに触れないための余裕で、
  // それを超えた分は keepStandoffInField のクランプで吸収する。
  const Box box = fieldBoxWithMargin();
  const double room = std::min(
    {ball.x() - box.min_corner().x(), box.max_corner().x() - ball.x(),
     ball.y() - box.min_corner().y(), box.max_corner().y() - ball.y()});
  return std::clamp(room, interval * 2.0, interval * 4.0);
}

auto FreeKicker::kickDirection(const Point & ball) const -> Vector2
{
  const Vector2 kick_dir = kick_target_ - ball;
  if (kick_dir.squaredNorm() < 1e-12) {
    // kick_target_ がボールと一致する退行ケース。normalized() の NaN を避けて攻撃方向に倒す
    return Vector2(world_model()->getAttackSideSign(), 0.0);
  }
  return kick_dir.normalized();
}

auto FreeKicker::isAligned() const -> bool
{
  // 固定した目標ではなく今のボールを基準にし、ボールが動いたら早く蹴り始めない
  const Point & ball = world_model()->ball().pos;
  const Vector2 kick_dir = kickDirection(ball);
  const Point standoff = ball - kick_dir * getParameter<double>("approach_distance");
  return robot()->getDistance(standoff) < FK_SETTLED_POSITION_ERROR &&
         std::abs(getAngleDiff(robot()->pose.theta, getAngle(kick_dir))) < FK_SETTLED_ANGLE_ERROR &&
         robot()->vel.linear.norm() < FK_SETTLED_SPEED;
}

auto FreeKicker::keepStandoffInField(const Point & ball, const Point & standoff) const -> Point
{
  // 箱へ単純にクランプすると、ライン際のボール（配置位置は 0.2 m でロボット余裕 0.14 m より
  // 内側に 0.06 m しかない）に対して standoff がボールへ寄り、ボール回避無効の APPROACH で
  // ボールを押してしまう。ボールからの距離を保ったまま、周回円上で箱に入る最寄りの点へ滑らせる。
  // 周回円が箱と交わらない（ボール自体が箱の外）ときは箱へクランプし、プランナ側の境界クランプに任せる
  return slideOntoCircleInsideBox(ball, standoff, fieldBoxWithMargin());
}
}  // namespace crane::skills
