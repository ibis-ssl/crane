"""パスシナリオテスト用の観測ヘルパーと共通配置。

vision 情報のみから yellow(crane) のキック→受領を分類する。
bag 解析（crane_bag pass）と異なり意図（/pass_plan の受け手）は観測できないため、
「キック後に最初にボールへ触れたのが別の yellow ロボットなら成功」という
機能的成功の定義を用いる。

制約:
- rcst の Ball は速度を持たない（常に0）ため、位置差分から速度を推定する
- ボール高さ z も観測できないため、チップキックが敵の頭上を越える場合に
  INTERCEPTED と誤判定し得る（本シナリオはストレートパスが成立する配置を使う）
- **静止しているのは blue だけ。** crane は yellow 全機を制御下に置いていて、
  配置した直後から自分の陣形へ動かし始める。保存ログの実測では、テレポートの
  0.09 秒後には動き出し、0.8 秒後に受け手が 0.7 m、3.8 秒後には 2.8 m 離れた。
  したがって「配置してしばらく待ってから開始する」と、テストが作ったパスコースは
  キック時点では存在しない。run_pass_trial は反映を確認し次第 FORCE_START する。

座標系（vision）: crane(yellow) が守るのは field_helpers.DEFENDED_SIDE 側で、
攻めるのは ATTACKING_SIDE 側。rcst 環境では -x を守り +x へ攻める（rcst が
blue_team_on_positive_half を送らず on_positive_half が初期値 false のままになるため。
根拠の連鎖は field_helpers.DEFENDED_SIDE のコメントに書いた）。

配置座標は Division を決め打ちせず vision の geometry から導出する（field_helpers）。
ロボット間隔のようなロボットスケールの距離は絶対値のまま持つ。
"""

import dataclasses
import math
import time
from collections import deque

from field_helpers import ATTACKING_SIDE, DEFENDED_SIDE, ROBOT_RADIUS, Field

# ─── 判定パラメータ ──────────────────────────────────────────────────────────
KICK_DETECT_SPEED = 1.5  # キック開始とみなすボール速度 [m/s]
KICK_PROXIMITY = 0.4  # キッカー帰属のボール近傍距離 [m]
# キッカーから離れていく速度のしきい値 [m/s]。
# ボール速度だけでキックを判定すると、運び（ドリブル）中の小突きを拾う。
# 運び中はボールがロボットと一緒に動くので、キッカーから見た分離速度は
# ほぼ 0 になる。蹴った瞬間だけこれが立ち上がるので、速度としきい値の
# 両方を課す。これが無いと、計画キック初速（実測 2.1〜2.3 m/s）を
# 検出できる低いしきい値にしたとたん運びを誤検出する。
KICK_SEPARATION_SPEED = 1.2
CONTACT_DIST = 0.13  # 接触とみなすロボット中心-ボール距離 [m]
KICKER_RELEASE_DIST = 0.5  # キッカー再接触を有効化するボール離脱距離 [m]
# ボールの速度の変化で接触を確かめるとき、ロボットの近くとみなす距離 [m]。
# 5 m/s のボールは vision の 1 コマで 0.1〜0.2 m 進み、最も近づいた瞬間は写らない
CONTACT_WATCH_DIST = 0.3
# 速度の変化がこれだけ続いたら接触とする [s]（カメラの切り替わりで位置が跳ぶのを除く）
CONTACT_CONFIRM_TIME = 0.05
# キックの検出から、蹴り出しの加速が速度の推定に影響しなくなるまでの時間 [s]。
# これより前は、近くの味方が触って速くなったように見える
KICK_ACCELERATION_TIME = 0.15
# 触れたとみなす、向きの変化 [deg] と、速さの比の範囲。
# チップの着地では、向きは変わらず、速さが 0.7 倍ほどに落ちる。これを接触に数えない
CONTACT_MIN_TURN_DEG = 20.0
CONTACT_SPEED_RATIO = (0.5, 1.3)
STOP_SPEED = 0.3  # こぼれ球とみなすボール速度 [m/s]
SETTLE_TIME = 0.2  # キック直後の判定無効時間 [s]
OUT_OF_PLAY_MARGIN = 0.05  # 場外判定をフィールド境界から何 m 外に置くか
SPEED_WINDOW_SEC = 0.08  # 速度推定の差分窓 [s]
# 初速の直線回帰に使う窓 [s]（キック検出からの経過時間）。
# 立ち上がり途中を避けて始め、他のロボットに触れる前に終える。
KICK_FIT_START = 0.10
KICK_FIT_END = 0.60
MARKER_DISTANCE = 0.7  # 受け手からマーカーまでの距離 [m]
PLACEMENT_TOLERANCE = 0.05  # 配置が vision に反映されたとみなす許容誤差 [m]
PLACEMENT_WAIT_TIMEOUT = 2.0  # 配置の反映を待つ上限 [s]
KICKOFF_DELAY = 0.1  # FORCE_START 送信後、観測を始めるまでの待ち [s]


@dataclasses.dataclass
class PassTrialResult:
    """1試行の結果。outcome は以下のいずれか:

    SUCCESS      キッカー以外の yellow が最初に接触
    SELF_TOUCH   キッカー自身が再接触（パス不成立）
    INTERCEPTED  blue が最初に接触
    OVERRUN      誰も触れずにボールが停止
    OUT_OF_PLAY  ボールが場外に出た
    NO_KICK      タイムアウトまでキックが発生しなかった
    TIMEOUT      キック後、解決しないままタイムアウト
    """

    outcome: str = "NO_KICK"
    kicker_id: int = -1
    receiver_id: int = -1
    kick_pos: tuple = (0.0, 0.0)
    end_pos: tuple = (0.0, 0.0)
    kick_speed: float = 0.0
    # キック直後の速度サンプルに直線を当てて得た初速 [m/s] と減速度 [m/s^2]。
    # kick_speed は 0.3 秒窓の最大値なので vision ノイズで上振れする。
    # 計画初速と突き合わせるには偏りの無い推定が要る。
    # 減速度も併せて出す。設定（kicker_physics.yaml）は 0.7 m/s^2。
    kick_speed_fit: float = float("nan")
    ball_decel_fit: float = float("nan")
    pass_distance: float = 0.0
    duration: float = 0.0
    # キックを検出した壁時計時刻。PassPlan の観測ログ（pass_plan_log）は同じ
    # time.time() で打刻されるので、この値で「キック時点の計画」を引ける。
    kick_wall_time: float = 0.0
    # 開始のレフェリー指令を出した壁時計時刻
    command_wall_time: float = 0.0
    # キックより前に、ボールが置いた位置から 0.05 m 動いた壁時計時刻（0 なら動いていない）。
    # キックの検出は動き出しより遅れるので、蹴った直後の動きが入ることもある
    ball_moved_wall_time: float = 0.0
    # 味方に渡ってから hold_check_sec 秒後の、受け手とボールの距離 [m]（NaN なら見ていない）
    receiver_ball_distance: float = float("nan")
    # 配置が vision に反映されるまでに要した秒数（NaN なら確認できなかった）
    placement_wait: float = float("nan")
    # キック時点で、各 yellow が配置座標からどれだけ離れていたか {id: m}
    # 最大値ではなく機体ごとに持つ。attacker がボールへ寄るのは当然の移動なので、
    # 「受け手が持ち場を離れたか」は個別に見ないと分からない。
    drift_at_kick: dict = dataclasses.field(default_factory=dict)

    def to_dict(self) -> dict:
        return dataclasses.asdict(self)


class _BallSpeedEstimator:
    """vision 位置差分によるボール速度推定（タイムスタンプ重複は無視）"""

    # ボールが写らないコマが続くとみなす上限 [s]。これより長く同じ位置なら静止している
    MAX_MISSED = 0.05

    def __init__(self, skip_missed: bool = False):
        self.samples = deque(maxlen=32)  # (t, x, y)
        self._skip_missed = skip_missed

    def update(self, t: float, x: float, y: float) -> float:
        if self.samples and t <= self.samples[-1][0]:
            return self.speed()
        if (
            self._skip_missed
            and self.samples
            and (x, y) == self.samples[-1][1:]
            and t - self.samples[-1][0] < self.MAX_MISSED
        ):
            # ボールの写らないコマでも時刻は進む。前の位置を使うと、遅くなったように見える
            return self.speed()
        self.samples.append((t, x, y))
        return self.speed()

    def speed(self) -> float:
        vx, vy = self.velocity()
        return math.hypot(vx, vy)

    def velocity(self) -> tuple[float, float]:
        """速度ベクトル [m/s]。速さだけでなく向きも要る（分離速度の判定）。"""
        if len(self.samples) < 2:
            return (0.0, 0.0)
        t1, x1, y1 = self.samples[-1]
        # 窓の外側で最も新しいサンプルとの差分を取る
        for t0, x0, y0 in reversed(self.samples):
            if t1 - t0 >= SPEED_WINDOW_SEC:
                return ((x1 - x0) / (t1 - t0), (y1 - y0) / (t1 - t0))
        t0, x0, y0 = self.samples[0]
        if t1 - t0 <= 0:
            return (0.0, 0.0)
        return ((x1 - x0) / (t1 - t0), (y1 - y0) / (t1 - t0))


def _separation_speed(estimator: "_BallSpeedEstimator", kicker, ball) -> float:
    """キッカーから見てボールが離れていく速度 [m/s]。運びの判別に使う。"""
    if kicker is None:
        return 0.0
    dx, dy = ball.x - kicker.x, ball.y - kicker.y
    norm = math.hypot(dx, dy)
    if norm < 1e-6:
        return 0.0
    vx, vy = estimator.velocity()
    return (vx * dx + vy * dy) / norm


def was_deflected(before: tuple, after: tuple) -> bool:
    """ボールの速度ベクトルの変化から、ロボットに触れたと言えるかを返す。"""
    speed_before, speed_after = math.hypot(*before), math.hypot(*after)
    if speed_before < 1e-6:
        return speed_after > STOP_SPEED
    low, high = CONTACT_SPEED_RATIO
    if not low <= speed_after / speed_before <= high:
        return True
    dot = before[0] * after[0] + before[1] * after[1]
    cos = max(-1.0, min(1.0, dot / (speed_before * speed_after)))
    return math.degrees(math.acos(cos)) >= CONTACT_MIN_TURN_DEG


def _fit_initial_speed(samples: list[tuple[float, float]]) -> tuple[float, float]:
    """(初速 [m/s], 減速度 [m/s^2]) を最小二乗で推定する。

    転がるボールの速度は v(t) = v0 - a*t なので、キック直後の窓で直線を当てる。
    サンプルが足りない、または傾きが増加方向（接触で加速＝自由転がりでない）の
    場合は NaN を返す。
    """
    if len(samples) < 4:
        return (float("nan"), float("nan"))
    n = len(samples)
    sum_t = sum(s[0] for s in samples)
    sum_v = sum(s[1] for s in samples)
    sum_tt = sum(s[0] * s[0] for s in samples)
    sum_tv = sum(s[0] * s[1] for s in samples)
    denominator = n * sum_tt - sum_t * sum_t
    if abs(denominator) < 1e-12:
        return (float("nan"), float("nan"))
    slope = (n * sum_tv - sum_t * sum_v) / denominator
    intercept = (sum_v - slope * sum_t) / n
    if slope > 0.0:
        return (float("nan"), float("nan"))
    return (intercept, -slope)


def _nearest_robot(robots, x: float, y: float):
    """(id, distance) を返す。空なら (None, inf)"""
    best_id, best_d = None, float("inf")
    for robot in robots.values():
        d = math.hypot(robot.x - x, robot.y - y)
        if d < best_d:
            best_id, best_d = robot.id, d
    return best_id, best_d


def _drifts(yellows, expected: dict | None) -> dict:
    """配置座標からのずれ [m] を機体ごとに返す。expected が無ければ空。"""
    if not expected:
        return {}
    return {
        rid: round(math.hypot(yellows[rid].x - x, yellows[rid].y - y), 3)
        for rid, (x, y) in expected.items()
        if rid in yellows
    }


def _wait_for_placement(field: Field, expected: dict) -> float:
    """配置した座標が vision に現れるまで待ち、要した秒数を返す。

    確認できないまま PLACEMENT_WAIT_TIMEOUT に達したら NaN を返す。

    固定 sleep に戻さないこと。crane はテレポート直後から yellow を動かすので
    （実測はモジュール docstring）、待つほどテストが作ったパスコースは崩れる。
    """
    deadline = time.time() + PLACEMENT_WAIT_TIMEOUT
    start = time.time()
    while time.time() < deadline:
        robots = field.comm.observer.get_world().get_yellow_robots()
        if all(
            rid in robots
            and math.hypot(robots[rid].x - x, robots[rid].y - y) <= PLACEMENT_TOLERANCE
            for rid, (x, y) in expected.items()
        ):
            return time.time() - start
        time.sleep(0.01)
    return float("nan")


class _ContactDetector:
    """ロボットの近くでボールの速度が変わったことから、接触したロボットを決める。"""

    # 接触してから、速度の推定が接触後の動きだけになるまでの時間 [s]（1 コマの余裕を含む）
    SETTLE = SPEED_WINDOW_SEC + 0.04

    def __init__(self):
        self._before = None  # ロボットに近づく直前のボールの速度
        self._near = []  # 近くにいた記録 (時刻, 距離, (味方か, ID), ボールの位置)
        self._changed_at = None

    @property
    def confirming(self) -> bool:
        """速度は変わったが、接触とはまだ決めていない。"""
        return self._changed_at is not None

    def update(self, t: float, ball, velocity: tuple, robots: dict):
        """接触が確かめられたら ((味方か, ID), 位置) を返す。無ければ None。

        robots は {(味方か, ID): ボールとの距離}。触れてよいロボットだけを渡す。
        """
        if self._before is None:
            self._before = velocity
        if robots:
            robot, distance = min(robots.items(), key=lambda item: item[1])
            if distance <= CONTACT_WATCH_DIST:
                self._near.append((t, distance, robot, (ball.x, ball.y)))
        if not self.confirming and (
            not self._near or t - self._near[-1][0] > self.SETTLE
        ):
            # まだ近づいていないか、触れずに通り過ぎた
            self._near.clear()
            self._before = velocity
            return None
        if not was_deflected(self._before, velocity):
            self._changed_at = None
            return None
        if self._changed_at is None:
            self._changed_at = t
        if t - self._changed_at < CONTACT_CONFIRM_TIME:
            return None
        around = [n for n in self._near if n[0] >= self._changed_at - self.SETTLE]
        _, _, robot, position = min(around, key=lambda n: n[1])
        return robot, position


def _set_contact(result: PassTrialResult, robot_id: int, ours: bool) -> None:
    result.receiver_id = robot_id
    if not ours:
        result.outcome = "INTERCEPTED"
    elif robot_id == result.kicker_id:
        result.outcome = "SELF_TOUCH"
    else:
        result.outcome = "SUCCESS"


def watch_pass_outcome(
    field: Field,
    timeout_sec: float = 25.0,
    expected: dict | None = None,
    kick_detect_speed: float = KICK_DETECT_SPEED,
    kicker_release_dist: float = KICKER_RELEASE_DIST,
    confirm_contact: bool = False,
    hold_check_sec: float = 0.0,
) -> PassTrialResult:
    """次の yellow キック1本を追跡して結果を分類する。

    expected を渡すと、キック時点で配置座標からどれだけずれていたかを
    result.drift_at_kick に記録する。crane は yellow 全機を制御下に置いて
    いるので、テストが作った配置は放っておくと崩れる。判定そのものには
    使わないが、「意図した配置で試行できたのか」がログから分かるようにする。

    confirm_contact を True にすると、近づいた前後でボールの速度が変わったときだけ
    接触と数える。距離だけで決めると、頭上を越えたチップや脇を抜けたボールを
    「味方に渡った」「敵に取られた」と数え、速いボールの接触は見落とす。

    hold_check_sec を渡すと、味方に渡ってからその秒数だけ見続け、受け手とボールの距離を
    残す。当たって跳ね返っただけのボールを、受け止めたボールと区別できる。
    """
    get_world = field.comm.observer.get_world
    field_half_x = field.half_length + OUT_OF_PLAY_MARGIN
    field_half_y = field.half_width + OUT_OF_PLAY_MARGIN
    result = PassTrialResult()
    estimator = _BallSpeedEstimator(skip_missed=confirm_contact)
    start_wall = time.time()
    tracking = False
    kick_wall_time = 0.0
    ball_left_kicker = False
    prev_ball = None  # キック直前のボール位置（キック点の推定用）
    speed_samples: list[tuple[float, float]] = []
    first_ball = None
    mover_id = None  # 止まっていたボールを最初に動かしたロボット
    contacts = _ContactDetector()

    while time.time() - start_wall < timeout_sec:
        world = get_world()
        ball = world.get_ball()
        t = world.get_timestamp()
        speed = estimator.update(t, ball.x, ball.y)
        yellows = world.get_yellow_robots()
        blues = world.get_blue_robots()

        if not tracking:
            first_ball = first_ball or (ball.x, ball.y)
            if (
                not result.ball_moved_wall_time
                and math.dist(first_ball, (ball.x, ball.y)) > 0.05
            ):
                result.ball_moved_wall_time = time.time()
                mover_id, _ = _nearest_robot(yellows, *first_ball)
            if speed >= kick_detect_speed and prev_ball is not None:
                kick_x, kick_y = prev_ball
                y_id, y_d = _nearest_robot(yellows, kick_x, kick_y)
                _b_id, b_d = _nearest_robot(blues, kick_x, kick_y)
                if (
                    y_id is not None
                    and y_d <= KICK_PROXIMITY
                    and y_d <= b_d
                    and _separation_speed(estimator, yellows.get(y_id), ball)
                    >= KICK_SEPARATION_SPEED
                ):
                    tracking = True
                    kick_wall_time = time.time()
                    result.kick_wall_time = kick_wall_time
                    ball_left_kicker = False
                    result.kicker_id = y_id
                    if (
                        confirm_contact
                        and mover_id is not None
                        and kick_wall_time - result.ball_moved_wall_time < SETTLE_TIME
                    ):
                        # 検出した時には、ボールは隣の味方のほうに近いことがある
                        result.kicker_id = mover_id
                    result.kick_pos = (kick_x, kick_y)
                    result.kick_speed = speed
                    result.drift_at_kick = _drifts(yellows, expected)
                # blue 起因の速度立ち上がり（跳ね返り等）は無視して次のキックを待つ
            else:
                prev_ball = (ball.x, ball.y)
            time.sleep(0.01)
            continue

        # ─ 追跡中 ─
        dt = time.time() - kick_wall_time
        result.duration = dt
        result.end_pos = (ball.x, ball.y)
        result.kick_speed = max(result.kick_speed, speed if dt <= 0.3 else 0.0)
        if KICK_FIT_START <= dt <= KICK_FIT_END:
            speed_samples.append((dt, speed))
        if (
            not ball_left_kicker
            and math.hypot(ball.x - result.kick_pos[0], ball.y - result.kick_pos[1])
            > kicker_release_dist
        ):
            ball_left_kicker = True

        near = {
            (ours, robot.id): math.hypot(robot.x - ball.x, robot.y - ball.y)
            for ours, robots in ((True, yellows), (False, blues))
            for robot in robots.values()
            if not ours or robot.id != result.kicker_id or ball_left_kicker
        }
        contact = (
            contacts.update(t, ball, estimator.velocity(), near)
            if confirm_contact and dt >= KICK_ACCELERATION_TIME
            else None
        )
        if contact is not None:
            (ours, robot_id), result.end_pos = contact
            _set_contact(result, robot_id, ours)
            if result.outcome == "SUCCESS" and hold_check_sec > 0.0:
                time.sleep(hold_check_sec)
                world = get_world()
                ball, receiver = (
                    world.get_ball(),
                    world.get_yellow_robots().get(robot_id),
                )
                if receiver is not None:
                    result.receiver_ball_distance = math.hypot(
                        receiver.x - ball.x, receiver.y - ball.y
                    )
            break

        if dt >= SETTLE_TIME and not contacts.confirming:
            # 場外
            if abs(ball.x) > field_half_x or abs(ball.y) > field_half_y:
                result.outcome = "OUT_OF_PLAY"
                break

            # 接触（最も近いロボットを優先）
            if not confirm_contact and near:
                (ours, robot_id), distance = min(near.items(), key=lambda n: n[1])
                if distance <= CONTACT_DIST:
                    _set_contact(result, robot_id, ours)
                    break

            # こぼれ球
            if speed < STOP_SPEED:
                result.outcome = "OVERRUN"
                break

        time.sleep(0.01)
    else:
        if tracking:
            result.outcome = "TIMEOUT"

    result.pass_distance = math.hypot(
        result.end_pos[0] - result.kick_pos[0], result.end_pos[1] - result.kick_pos[1]
    )
    result.kick_speed_fit, result.ball_decel_fit = _fit_initial_speed(speed_samples)
    return result


# ─── 共通配置 ────────────────────────────────────────────────────────────────


def receiver_positions(field: Field) -> list:
    """受け手候補（左右ウィング）の座標。マーカー配置でも参照する。

    ハーフウェイラインをわずかに攻撃側へ越えた位置。
    """
    x = field.x(0.07) * ATTACKING_SIDE
    return [(x, field.y(0.49)), (x, field.y(-0.49))]


def setup_buildup_static(field: Field) -> dict:
    """ビルドアップ配置: シュートラインを blue の壁で塞ぎ、ウィングの受け手は空ける。

    ボールから見て相手ゴールマウスは blue 壁で完全に遮蔽され（ゴール可視角 ≈ 0）、
    attacker はパスを選択せざるを得ない。
    受け手 2/3 は攻撃ハーフにいるため pass_target 候補になる。

    配置した yellow の座標を {id: (x, y)} で返す。run_pass_trial がこれを使って
    「配置が vision に反映されたか」を確かめ、反映され次第 FORCE_START する。
    """
    field.send_empty_world()
    # ボールは自陣側。そこから攻撃側のウィングへ繋ぐのがこのシナリオ。
    ball_x = field.x(0.33) * DEFENDED_SIDE
    left_receiver, right_receiver = receiver_positions(field)
    facing = math.atan2(0.0, ATTACKING_SIDE)  # 攻撃方向を向かせる

    # yellow (crane)
    yellows = {
        0: (field.from_goal_line(DEFENDED_SIDE, 0.3), 0.0),  # GK
        1: (ball_x + 0.4 * DEFENDED_SIDE, 0.1),  # ボール至近（attacker 候補）
        2: left_receiver,
        3: right_receiver,
        4: (field.x(0.58) * DEFENDED_SIDE, field.y(-0.33)),  # 後方サポート
    }
    for robot_id, (x, y) in yellows.items():
        field.send_yellow_robot(robot_id, x, y, facing)
    # blue: 全機静止（制御なし）。シュートコースを塞ぐ壁 + GK + 後方2機
    field.send_blue_robot(0, field.from_goal_line(ATTACKING_SIDE, 0.3), 0.0, 0.0)
    field.send_blue_robot(1, field.x(0.15) * ATTACKING_SIDE, 0.0, 0.0)
    field.send_blue_robot(2, field.x(0.117) * ATTACKING_SIDE, 0.25, 0.0)
    field.send_blue_robot(3, field.x(0.117) * ATTACKING_SIDE, -0.25, 0.0)
    field.send_blue_robot(4, field.x(0.33) * ATTACKING_SIDE, 0.6, 0.0)
    field.send_blue_robot(5, field.x(0.33) * ATTACKING_SIDE, -0.6, 0.0)
    field.send_ball(ball_x, 0.0)
    return yellows


def setup_under_mark(field: Field) -> dict:
    """受け手がゴール側からマークされた配置。

    マーカーはパスラインを塞がない位置（受け手のゴール側 0.7m）に置き、
    「密着マーク下でのレシーブ」を試す。直接のパスコース自体は通っている。
    """
    yellows = setup_buildup_static(field)
    # 受け手から、crane が攻めるゴールへ 0.7m 寄った位置にマーカーを置く
    goal = field.own_goal_center(ATTACKING_SIDE)
    for robot_id, receiver in zip((6, 7), receiver_positions(field)):
        marker_x, marker_y = field.toward(receiver, goal, MARKER_DISTANCE)
        field.send_blue_robot(robot_id, marker_x, marker_y, 0.0)
    return yellows


# PassPlan 検証用の受け手深さ（ハーフ長さ比）。
#
# receiver_positions の 0.07（≒0.3m）では浅すぎる。実測では受け手が 1.38 m 自陣側へ動き、
# planPass の `point.x() * getOurSideSign() < 0.0`（攻撃ハーフ厳密）を
# 割って計画が消えた。
#
# 0.33（≒1.5m）は実測から決めた。0.22（≒1.0m）では受け手が遮蔽列の手前に
# なり、相手ゴールが見えないので goal_angle_bonus が 0 のままになる。
# own_goal_penalty が幾何のみで上限 0.5 に張り付くため、ボーナス 0 だと
# スコアの括弧が (1.0 - 0.5) = 0.5 にしかならず、迎撃スコアが少しでも落ちると
# 下限 0.20 を割る（実測: 迎撃 0.18〜0.40 でスコア 0.09〜0.19）。
# 逆に深すぎると遮蔽列に近づき、そちらに迎撃される。
PASS_PLAN_RECEIVER_DEPTH = 0.33

# 遮蔽列に足す余裕 [m]。出し手はキックまでにボールを運ぶので、
# 運んだぶん「ゴールの影」がずれる。実測ではキック時に 1.0〜1.5m 運んでいた。
BLOCKER_CARRY_MARGIN = 0.35

# 受け手の y（ハーフ幅比）。
# 0.65（≒1.95m）だと、受領点探索のリング（半径最大2.5m）がタッチライン際まで
# 伸び、実測では y≈-2.9（ラインまで0.1m）の受領点が選ばれた。
# そこは敵から最も遠いので迎撃評価は良いが、受け損なうと即場外になる。
# 0.50（≒1.5m）に寄せて、場外までの余裕を作る。
PASS_PLAN_RECEIVER_SPAN = 0.60


def setup_pass_plan_pair(field: Field) -> dict:
    """PassPlan の出し手・受け手ペアが成立する配置。

    setup_buildup_static との違いは2点。どちらも実測から決めた。

    1. **黄色をフルチーム11機置く。** INPLAY の守備系ロールは
       defender(3) + second_threat_defender(1) + marker(2) = 6機を要求する
       （unified_session_config.yaml）。8機だと GK と attacker を除いた6機が
       すべて守備に吸われ、攻撃ハーフに誰も残らない。
       11機なら守備系6機を賄ってなお攻撃ハーフに実体が残る。

    2. **受け手を攻撃ハーフの深い位置に置く。** 理由は
       PASS_PLAN_RECEIVER_DEPTH のコメントを参照。

    blue は setup_buildup_static と同じくシュートラインを塞ぐ壁を維持する。
    AttackSession はシュート（ゴール可視角 3° 超）をパスより先に選ぶため、
    ゴールが開いているとパスを確定しない。

    配置した yellow の座標を {id: (x, y)} で返す。
    """
    field.send_empty_world()
    ball_x = field.x(0.33) * DEFENDED_SIDE
    facing = math.atan2(0.0, ATTACKING_SIDE)

    receiver_x = field.x(PASS_PLAN_RECEIVER_DEPTH) * ATTACKING_SIDE
    yellows = {
        0: (field.from_goal_line(DEFENDED_SIDE, 0.3), 0.0),  # GK
        1: (ball_x + 0.4 * DEFENDED_SIDE, 0.1),  # ボール至近（出し手候補）
        2: (receiver_x, field.y(PASS_PLAN_RECEIVER_SPAN)),  # 受け手候補（左）
        3: (receiver_x, field.y(-PASS_PLAN_RECEIVER_SPAN)),  # 受け手候補（右）
        # 以下は守備ロールに吸わせる実体。これが無いと守備が受け手を奪う。
        # defender(3) + second_threat_defender(1) + marker(2) の6機ぶんを賄う。
        4: (field.x(0.58) * DEFENDED_SIDE, field.y(-0.33)),
        5: (field.x(0.58) * DEFENDED_SIDE, field.y(0.33)),
        6: (field.x(0.75) * DEFENDED_SIDE, field.y(0.15)),
        7: (field.x(0.75) * DEFENDED_SIDE, field.y(-0.15)),
        8: (field.x(0.45) * DEFENDED_SIDE, field.y(-0.55)),
        9: (field.x(0.45) * DEFENDED_SIDE, field.y(0.55)),
        10: (field.x(0.30) * DEFENDED_SIDE, field.y(-0.70)),
    }
    for robot_id, (x, y) in yellows.items():
        field.send_yellow_robot(robot_id, x, y, facing)

    # blue: 全機静止。GK + 「ボールから見たゴールの影」だけを塞ぐ遮蔽列。
    #
    # 壁をボールの近くに置くと、シュートは塞げるがウィングへのパスラインにも
    # 近くなり、迎撃スコアが潰れて計画が成立しなくなる。実測（壁を
    # x=0.117*half_length に5機）では迎撃 0.18〜0.40 まで落ち、スコアが
    # 下限 0.20 に届かなかった。
    #
    # そこで遮蔽列を相手ゴール側へ寄せ、ボールから見てゴールを覆うのに必要な
    # 幅だけを塞ぐ。パスラインは遠く離れるので迎撃スコアを潰さない。
    # 受領点はゴールに近く、かつ横に開いているので、そこからは遮蔽列の脇に
    # ゴールが見える（goal_angle_bonus が乗る）。own_goal_penalty が幾何のみで
    # 上限に張り付くため、このボーナスが無いとスコアが下限を越えない。
    #
    # ペナルティエリアの外に置く。中に入れると autoref が
    # DEFENDER_IN_DEFENSE_AREA を取って INPLAY が途切れる。
    goal_x = field.from_goal_line(ATTACKING_SIDE, 0.0)
    block_x = field.from_goal_line(ATTACKING_SIDE, field.penalty_depth + 0.2)
    ball_to_goal = abs(goal_x - ball_x)
    ball_to_block = abs(block_x - ball_x)
    # ボールから見てゴールが隠れる最小の半幅。
    shadow_half = field.half_goal_width * ball_to_block / ball_to_goal
    # 出し手はキックまでにボールを運ぶ（実測 1.0〜1.5m）。運んだぶん影がずれても
    # 覆えるよう余裕を足す。
    shadow_half += BLOCKER_CARRY_MARGIN
    # 機数は blue の残り（GK 以外の 10 機）が上限。上限に当たったら間隔を広げて
    # 範囲全体へ均等配分する。間隔を固定したまま機数だけ頭打ちにすると、列が
    # -shadow_half 側にしか伸びず、ゴールの片側が丸ごと開く。
    max_blockers = 10
    needed = int(2.0 * shadow_half / (2.0 * ROBOT_RADIUS)) + 1
    count = min(needed, max_blockers)
    step = (2.0 * shadow_half / (count - 1)) if count > 1 else 0.0
    field.send_blue_robot(0, field.from_goal_line(ATTACKING_SIDE, 0.3), 0.0, 0.0)
    for robot_id in range(1, count + 1):
        field.send_blue_robot(
            robot_id, block_x, -shadow_half + (robot_id - 1) * step, 0.0
        )
    field.send_ball(ball_x, 0.0)
    return yellows


def run_pass_trial(
    field: Field,
    setup_fn,
    timeout_sec: float = 25.0,
    kick_detect_speed: float = KICK_DETECT_SPEED,
    start_command: str = "FORCE_START",
    wait_until_ready=None,
    **watch_options,
) -> PassTrialResult:
    """1試行: STOP→配置→（反映を確認したら即）start_command→パス1本を観測

    wait_until_ready は、開始の指令を出す前に呼ぶ関数。vision への反映のほかに
    待つものがあるときに渡す。watch_options は watch_pass_outcome へそのまま渡す。

    配置してから開始の指令までの時間を最小にするのが肝。crane は yellow 全機を
    動かすので、待てば待つほどテストが作った配置は崩れる。固定 sleep をやめ、
    vision に反映されたことを確認し次第そのまま開始する。
    """
    comm = field.comm
    comm.change_referee_command("STOP", 1.0)
    expected = setup_fn(field)
    placement_wait = _wait_for_placement(field, expected)
    if wait_until_ready is not None:
        wait_until_ready()
    comm.observer.reset()
    command_wall_time = time.time()
    comm.change_referee_command(start_command, KICKOFF_DELAY)
    result = watch_pass_outcome(
        field, timeout_sec, expected, kick_detect_speed, **watch_options
    )
    result.command_wall_time = command_wall_time
    result.placement_wait = placement_wait
    comm.change_referee_command("STOP", 1.0)
    return result


def run_pass_trials(field: Field, setup_fn, label: str, trials: int = 3) -> list:
    """`trials` 回試行して診断を出力し、outcome のリストを返す。合否判定は呼び出し側。"""
    results = [run_pass_trial(field, setup_fn) for _ in range(trials)]
    outcomes = [r.outcome for r in results]
    print(f"{label} outcomes: {outcomes}")
    # 配置が反映されるまでの待ちと、キック時点で配置からどれだけ崩れていたか。
    # crane は yellow 全機を動かすので、ずれが大きい試行は「テストが作った
    # パスコースとは別の状況」を見ている。判定ではなく切り分けのために出す。
    waits = [f"{r.placement_wait:.2f}" for r in results]
    print(f"  配置待ち[s]: {waits}")
    for i, r in enumerate(results, 1):
        drift = ", ".join(f"Y{k}:{v:.2f}" for k, v in sorted(r.drift_at_kick.items()))
        print(f"  試行{i} キック時の配置ずれ[m]: {drift or '(未計測)'}")
    for r in results:
        print(f"  {r.to_dict()}")
    return outcomes
