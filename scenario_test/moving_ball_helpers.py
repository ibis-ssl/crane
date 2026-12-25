"""転がるボールへの反応を vision だけから測るヘルパー。

ボールを初速つきで置き、yellow(crane) が触れるまでを追跡する。成功・失敗を
判定するのではなく、接触までの時間や接触時の相対速度を記録するのが目的。
予測処理やアプローチを変える前後で、同じシナリオの記録を比べるために使う。

制約（pass_helpers と同じ）:
- rcst の Ball と Robot は速度を持たないので、位置差分から推定する。
- crane は配置直後から yellow を動かす。配置後に固定時間待つと、テストが作った
  配置は崩れる。配置の反映を確かめ次第、開始する。
"""

import dataclasses
import math
import time

from field_helpers import DEFENDED_SIDE, Field
from pass_helpers import (
    CONTACT_DIST,
    OUT_OF_PLAY_MARGIN,
    PLACEMENT_TOLERANCE,
    PLACEMENT_WAIT_TIMEOUT,
    STOP_SPEED,
    _BallSpeedEstimator,
)

# 初速つきの配置が vision に現れたとみなす、開始点からの距離 [m]。
# 現れるまでにボールは進むので、静止物の許容誤差（PLACEMENT_TOLERANCE）より広く取る。
BALL_START_TOLERANCE = 0.5
# 転がり始めたとみなす速度の、指示した初速に対する割合。
ROLL_CONFIRM_RATIO = 0.5
# 転がり始めを確かめる時間 [s]。
ROLL_CONFIRM_WINDOW = 0.4
# 停止の判定を始めるまでの時間 [s]。速度推定が立ち上がる前に停止と誤判定しないため。
SETTLE_TIME = 0.3
# 動き始めたとみなす、開始位置からの距離 [m]。
MOVE_START_DISTANCE = 0.1
# 軌跡を残す間隔 [s]。
TRACE_INTERVAL = 0.25


@dataclasses.dataclass
class RolledBallResult:
    """1 試行の記録。outcome は以下のいずれか:

    TOUCHED      yellow がボールに触れた
    BLUE_TOUCHED blue がボールに触れた（blue は静止している。ボールが当たった場合）
    GOAL         誰も触れず、yellow が守るゴールに入った
    OUT_OF_PLAY  誰も触れず、場外に出た
    STOPPED      誰も触れず、ボールが止まった
    TIMEOUT      上のどれにもならないまま時間切れ
    """

    label: str = ""
    outcome: str = "TIMEOUT"
    # 指示した開始点と初速
    start: tuple = (0.0, 0.0)
    commanded_velocity: tuple = (0.0, 0.0)
    # 転がり始めに観測した最大速度 [m/s]
    observed_peak_speed: float = 0.0
    # 触れた yellow の ID（触れなければ -1）
    toucher_id: int = -1
    # 転がり始めてから接触・終了までの時間 [s]
    duration: float = 0.0
    # ボールが止まった時刻 [s]（止まらなければ NaN）
    ball_stop_time: float = float("nan")
    # 接触直前のボール速度、ロボット速度、両者の相対速度 [m/s]
    ball_speed_at_touch: float = float("nan")
    robot_speed_at_touch: float = float("nan")
    relative_speed_at_touch: float = float("nan")
    # 終了時のボール位置と、開始点からの移動距離 [m]
    end_pos: tuple = (0.0, 0.0)
    ball_travel: float = 0.0
    # 各 yellow の、試行中の移動距離 [m] と終了時の位置
    robot_path_length: dict = dataclasses.field(default_factory=dict)
    robot_end_pos: dict = dataclasses.field(default_factory=dict)
    # 各 yellow がボールに最も近づいたときの距離 [m]
    closest_approach: dict = dataclasses.field(default_factory=dict)
    # 各 yellow が動き始めた時刻 [s]（開始位置から MOVE_START_DISTANCE 離れた時刻）。
    # 動かなかった機体は入らない。
    robot_move_start: dict = dataclasses.field(default_factory=dict)
    # 追跡する機体の軌跡 [(経過時間, x, y), ...]。trace_ids を渡したときだけ残す。
    traces: dict = dataclasses.field(default_factory=dict)

    def to_dict(self) -> dict:
        return dataclasses.asdict(self)


def wait_for_robots(field: Field, expected: dict) -> float:
    """配置した yellow が vision に現れるまで待ち、要した秒数を返す。

    確かめられなければ AssertionError にする。配置が反映されていない試行の
    記録は、別の世界の記録になる。
    """
    start = time.time()
    while time.time() - start < PLACEMENT_WAIT_TIMEOUT:
        robots = field.comm.observer.get_world().get_yellow_robots()
        if all(
            rid in robots
            and math.hypot(robots[rid].x - x, robots[rid].y - y) <= PLACEMENT_TOLERANCE
            for rid, (x, y) in expected.items()
        ):
            return time.time() - start
        time.sleep(0.01)
    raise AssertionError(
        f"yellow の配置が {PLACEMENT_WAIT_TIMEOUT} 秒以内に vision へ反映されなかった: {expected}"
    )


def defended_goal_contains(field: Field, x: float, y: float) -> bool:
    """yellow が守るゴールの中（ゴールラインの向こう、ポストの間）にあるか。"""
    return x * DEFENDED_SIDE > field.half_length and abs(y) <= field.half_goal_width


def roll_ball_and_watch(
    field: Field,
    start: tuple,
    velocity: tuple,
    label: str = "",
    timeout_sec: float = 6.0,
    trace_ids: tuple = (),
    stop_ends_trial: bool = True,
    watch_ids: tuple | None = None,
) -> RolledBallResult:
    """ボールを初速つきで置き、yellow の反応を追跡する。

    stop_ends_trial を False にすると、ボールが止まった後も時間切れか接触まで
    追跡を続ける。届かない弱いボールに対して、止まった後の動きまで見るときに使う。

    watch_ids を渡すと、その ID の yellow だけを見る。send_empty_world の直後は、
    消したはずの機体が vision の保持時間だけ残る。配置した ID を渡して除く。

    ボールが指示どおりに転がり始めなければ AssertionError にする。
    それ以外は判定せず、記録だけを返す。
    """
    get_world = field.comm.observer.get_world
    result = RolledBallResult(label=label, start=start, commanded_velocity=velocity)
    commanded_speed = math.hypot(*velocity)

    field.send_ball(start[0], start[1], velocity[0], velocity[1])

    # 初速つきの配置が vision に現れるのを待つ。現れる前のサンプルを速度推定に
    # 混ぜると、テレポートの移動を速度として数えてしまう。
    deadline = time.time() + PLACEMENT_WAIT_TIMEOUT
    while time.time() < deadline:
        ball = get_world().get_ball()
        if math.hypot(ball.x - start[0], ball.y - start[1]) <= BALL_START_TOLERANCE:
            break
        time.sleep(0.005)
    else:
        raise AssertionError(
            f"ボールが開始点 {start} に現れなかった（{PLACEMENT_WAIT_TIMEOUT} 秒）"
        )

    ball_estimator = _BallSpeedEstimator()
    robot_estimators: dict = {}
    previous_pos: dict = {}
    initial_pos: dict = {}
    last_trace_time = -TRACE_INTERVAL
    start_wall = time.time()

    while True:
        elapsed = time.time() - start_wall
        if elapsed >= timeout_sec:
            break
        world = get_world()
        ball = world.get_ball()
        t = world.get_timestamp()
        ball_speed = ball_estimator.update(t, ball.x, ball.y)
        yellows = world.get_yellow_robots()

        result.duration = elapsed
        result.end_pos = (ball.x, ball.y)
        if elapsed <= ROLL_CONFIRM_WINDOW:
            result.observed_peak_speed = max(result.observed_peak_speed, ball_speed)

        nearest_id, nearest_d = None, float("inf")
        for robot in yellows.values():
            if watch_ids is not None and robot.id not in watch_ids:
                continue
            estimator = robot_estimators.setdefault(robot.id, _BallSpeedEstimator())
            estimator.update(t, robot.x, robot.y)
            if robot.id in previous_pos:
                px, py = previous_pos[robot.id]
                result.robot_path_length[robot.id] = result.robot_path_length.get(
                    robot.id, 0.0
                ) + math.hypot(robot.x - px, robot.y - py)
            previous_pos[robot.id] = (robot.x, robot.y)
            origin = initial_pos.setdefault(robot.id, (robot.x, robot.y))
            if (
                robot.id not in result.robot_move_start
                and math.hypot(robot.x - origin[0], robot.y - origin[1])
                >= MOVE_START_DISTANCE
            ):
                result.robot_move_start[robot.id] = round(elapsed, 2)
            result.robot_end_pos[robot.id] = (round(robot.x, 3), round(robot.y, 3))

            d = math.hypot(robot.x - ball.x, robot.y - ball.y)
            result.closest_approach[robot.id] = min(
                result.closest_approach.get(robot.id, float("inf")), d
            )
            if d < nearest_d:
                nearest_id, nearest_d = robot.id, d

        if elapsed - last_trace_time >= TRACE_INTERVAL:
            last_trace_time = elapsed
            for rid in trace_ids:
                if rid in yellows:
                    result.traces.setdefault(rid, []).append(
                        (
                            round(elapsed, 2),
                            round(yellows[rid].x, 3),
                            round(yellows[rid].y, 3),
                        )
                    )

        if nearest_id is not None and nearest_d <= CONTACT_DIST:
            ball_vx, ball_vy = ball_estimator.velocity()
            robot_vx, robot_vy = robot_estimators[nearest_id].velocity()
            result.outcome = "TOUCHED"
            result.toucher_id = nearest_id
            result.ball_speed_at_touch = math.hypot(ball_vx, ball_vy)
            result.robot_speed_at_touch = math.hypot(robot_vx, robot_vy)
            result.relative_speed_at_touch = math.hypot(
                ball_vx - robot_vx, ball_vy - robot_vy
            )
            break

        # blue は制御されておらず静止している。ボールが当たったら、そこで試行を終える。
        blue_hit = next(
            (
                robot.id
                for robot in world.get_blue_robots().values()
                if math.hypot(robot.x - ball.x, robot.y - ball.y) <= CONTACT_DIST
            ),
            None,
        )
        if blue_hit is not None:
            result.outcome = "BLUE_TOUCHED"
            result.toucher_id = blue_hit
            break

        if defended_goal_contains(field, ball.x, ball.y):
            result.outcome = "GOAL"
            break

        if (
            abs(ball.x) > field.half_length + OUT_OF_PLAY_MARGIN
            or abs(ball.y) > field.half_width + OUT_OF_PLAY_MARGIN
        ):
            result.outcome = "OUT_OF_PLAY"
            break

        if elapsed >= SETTLE_TIME and ball_speed < STOP_SPEED:
            if math.isnan(result.ball_stop_time):
                result.ball_stop_time = round(elapsed, 2)
            if stop_ends_trial:
                break

        time.sleep(0.005)

    if result.outcome == "TIMEOUT" and not math.isnan(result.ball_stop_time):
        result.outcome = "STOPPED"

    result.ball_travel = math.hypot(
        result.end_pos[0] - start[0], result.end_pos[1] - start[1]
    )
    result.robot_path_length = {
        rid: round(length, 3) for rid, length in result.robot_path_length.items()
    }
    result.closest_approach = {
        rid: round(d, 3) for rid, d in result.closest_approach.items()
    }

    assert result.observed_peak_speed >= ROLL_CONFIRM_RATIO * commanded_speed, (
        f"[{label}] ボールが指示どおりに転がらなかった: 初速 {commanded_speed:.2f} m/s に対して"
        f"観測した最大速度は {result.observed_peak_speed:.2f} m/s。"
        "配置直後に触れられたか、シミュレータが初速を受け付けていない。"
    )
    return result


def rolling_stop_distance(speed: float, deceleration: float) -> float:
    """等減速で転がるボールが止まるまでに進む距離 [m]。"""
    return speed * speed / (2.0 * deceleration)
