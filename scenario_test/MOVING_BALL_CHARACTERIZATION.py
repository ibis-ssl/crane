"""転がるボールへの反応を記録する特性シナリオ。

予測処理やボールへのアプローチを変える前後で比べるための記録を取る。
合否を決めるシナリオではない。assert するのは前提条件（配置が反映されたこと、
ボールが指示どおりに転がり始めたこと）だけで、接触までの時間や接触時の
相対速度は出力に残す。出力は `MOVING_BALL_RESULT` で始まる JSON 1 行で、
`-rP` 付きの実行ログから拾える。

シナリオテストは試行ごとのばらつきが大きい。1 回の結果で前後を比べず、
複数回流した記録を並べて見ること。

座標は Division を決め打ちせず vision の geometry から導出する（field フィクスチャ）。
"""

import json
import math
import time

import pytest
from field_helpers import ATTACKING_SIDE, DEFENDED_SIDE, Field
from moving_ball_helpers import (
    RolledBallResult,
    roll_ball_and_watch,
    rolling_stop_distance,
    wait_for_robots,
)
from pass_helpers import KICKOFF_DELAY

GOALKEEPER_ID = 0
# シミュレータ上の転がり減速度 [m/s^2]（erforce_ball_physics.yaml の実測値）。
# 「ゴールまで届かない初速」を決めるためだけに使う。
# 初速つきで置いたボールは、転がりに移るまで滑って余計に減速する。実際に進む
# 距離はこの値で求めた距離より短い（実測: 1.2 m/s で約 1.1 m、計算上は 2.0 m）。
# 「届かない」ことを確かめる用途では安全側にずれる。
SIM_BALL_DECELERATION = 0.36


# 消した機体を crane が見失うまでの時間 [s]。トラッカーの外挿と、見失った後の保持を含む。
FORGET_ROBOTS_SEC = 3.0

# アタッカーのスキルが指令に載せる planning factor の名前。値は状態名（RECEIVE など）。
ATTACKER_FACTOR = "attacker"


def _decision_log(pass_plan_log, start: float, end: float) -> dict:
    """試行中の「ボールを取りに行くか」の判断材料を、記録からまとめる。

    attacker_states: アタッカーの状態の移り変わり [(経過時間, 機体, 状態), ...]
    slack: 味方と敵の slack の時系列
        [(経過時間, アタッカーの機体, アタッカーの slack, 敵の最良の slack), ...]
        slack は「先に着ける最初の点」での値。先に着ける点がなければ None。
        valid の項目が無いビルドでは区別できないので、配信された値をそのまま入れる
        （先に着ける点がないロボットは 0.0 になる）。
    """
    states = []
    attacker_at = []  # (時刻, 機体)
    for record in pass_plan_log.between("factors", start, end):
        state = record["factors"].get(ATTACKER_FACTOR)
        if state is None:
            continue
        attacker_at.append((record["t"], record["robot"]))
        if not states or states[-1][1:] != (record["robot"], state):
            states.append((round(record["t"] - start, 2), record["robot"], state))

    def attacker_id(when: float):
        current = None
        for t, robot in attacker_at:
            if t > when:
                break
            current = robot
        return current

    def value(point: dict):
        if point["valid"] is False:
            return None
        return point["slack"]

    slack = []
    for record in pass_plan_log.between("slack", start, end):
        robot = attacker_id(record["t"])
        mine = record["ours"].get(str(robot)) if robot is not None else None
        enemy = [
            v
            for v in (value(s["min"]) for s in record["theirs"].values())
            if v is not None
        ]
        slack.append(
            (
                round(record["t"] - start, 2),
                robot,
                value(mine["min"]) if mine else None,
                max(enemy) if enemy else None,
            )
        )
    return {"attacker_states": states, "slack": slack}


def _report(
    test: str, result: RolledBallResult, sessions: dict | None, decision: dict
) -> None:
    record = result.to_dict()
    record["test"] = test
    record["sessions"] = sessions
    record.update(decision)
    print("MOVING_BALL_RESULT " + json.dumps(record, ensure_ascii=False))


@pytest.fixture(autouse=True)
def _forget_initial_robots(field: Field):
    """シミュレータが起動時に置く機体を消し、crane が忘れるまで待つ。

    待たないと、最初の試行だけ、消えた機体が担当に選ばれた状態から始まる。
    """
    field.comm.change_referee_command("HALT", 0.1)
    field.send_empty_world()
    time.sleep(FORGET_ROBOTS_SEC)


def _sessions_at(pass_plan_log, when: float) -> dict | None:
    assign = pass_plan_log.assign_at(when)
    return assign["sessions"] if assign else None


def _run_trial(
    field: Field,
    pass_plan_log,
    test: str,
    label: str,
    yellows: dict,
    start: tuple,
    velocity: tuple,
    blues: dict | None = None,
    **watch_kwargs,
) -> RolledBallResult:
    """STOP → 配置 → 反映を確かめ次第 FORCE_START → ボールを転がして追跡する。"""
    comm = field.comm
    comm.change_referee_command("STOP", 1.0)
    field.send_empty_world()
    facing = math.atan2(0.0, ATTACKING_SIDE)
    for robot_id, (x, y) in yellows.items():
        field.send_yellow_robot(robot_id, x, y, facing)
    for robot_id, (x, y) in (blues or {}).items():
        field.send_blue_robot(robot_id, x, y, 0.0)
    # 転がす前のボールを開始点に置いておく。ボールが無い世界で FORCE_START すると、
    # 転がし始めた瞬間にボールが現れることになり、役割の割当がその場で入れ替わる。
    field.send_ball(start[0], start[1])
    wait_for_robots(field, yellows)
    comm.change_referee_command("FORCE_START", KICKOFF_DELAY)

    started = time.time()
    result = roll_ball_and_watch(
        field,
        start,
        velocity,
        label=label,
        watch_ids=tuple(yellows),
        stop_ends_trial=False,
        **watch_kwargs,
    )
    ended = time.time()
    # recorder が書き終えるのを少し待ってから読む
    time.sleep(0.2)
    _report(
        test,
        result,
        _sessions_at(pass_plan_log, ended),
        _decision_log(pass_plan_log, started, ended),
    )
    return result


def _field_players(field: Field) -> dict:
    """キーパーとフィールドプレーヤー 5 機。自陣に散らして置く。"""
    return {
        GOALKEEPER_ID: (field.from_goal_line(DEFENDED_SIDE, 0.3), 0.0),
        1: (field.x(0.25) * DEFENDED_SIDE, 0.3),
        2: (field.x(0.35) * DEFENDED_SIDE, field.y(0.4)),
        3: (field.x(0.35) * DEFENDED_SIDE, field.y(-0.4)),
        4: (field.x(0.6) * DEFENDED_SIDE, 0.5),
        5: (field.x(0.6) * DEFENDED_SIDE, -0.5),
    }


def test_receive_rolling_ball(field: Field, pass_plan_log):
    """フィールドを転がるボールを、フィールドプレーヤーが取りに行くまで。

    記録するもの: 触れた機体、接触までの時間、接触時のボールとロボットの相対速度。
    """
    yellows = _field_players(field)
    trials = [
        # 相手側から自陣へ、正面に転がってくる遅いボール
        (
            "head_on_slow",
            (field.x(0.5) * ATTACKING_SIDE, 0.0),
            (1.5 * DEFENDED_SIDE, 0.0),
        ),
        # 同じ向きの速いボール
        (
            "head_on_fast",
            (field.x(0.5) * ATTACKING_SIDE, 0.0),
            (3.5 * DEFENDED_SIDE, 0.0),
        ),
        # 自陣を横切るボール
        ("crossing", (field.x(0.2) * DEFENDED_SIDE, field.y(0.7)), (0.0, -2.5)),
        # 中央から相手側へ離れていくボール
        ("going_away", (0.0, 0.0), (2.0 * ATTACKING_SIDE, 0.0)),
    ]
    results = [
        _run_trial(field, pass_plan_log, "receive", label, yellows, start, velocity)
        for label, start, velocity in trials
    ]
    print("receive outcomes:", [(r.label, r.outcome) for r in results])


def test_receive_contested(field: Field, pass_plan_log):
    """敵（blue）がボールの近くにいるときの、フィールドプレーヤーの動き。

    blue は制御されておらず、置いた場所に静止している。crane から見ると、
    ボールの通り道の近くにいる blue は「先にボールへ着ける敵」になる。
    敵と自分のどちらが先に着けるかの見積もりで、ボールを取りに行くかが変わる。

    記録するもの: 触れた機体、各機体が動き始めた時刻、移動距離、ボールへの最接近距離。
    """
    yellows = _field_players(field)
    head_on_start = (field.x(0.5) * ATTACKING_SIDE, 0.0)
    head_on_velocity = (2.5 * DEFENDED_SIDE, 0.0)
    # 味方から遠い相手陣を、タッチラインへ向けて速く横切るボール。
    # 味方は止まる前に追いつけない。
    far_cross_start = (field.x(0.6) * ATTACKING_SIDE, field.y(0.7))
    far_cross_velocity = (0.0, -3.5)
    trials = [
        # 敵はボールから遠く、先に着けない。比較の基準。
        (
            "enemy_far",
            head_on_start,
            head_on_velocity,
            {0: (field.x(0.8) * ATTACKING_SIDE, field.y(0.8))},
        ),
        # 敵がボールの通り道のすぐ脇にいる。味方も敵も先に着ける。
        (
            "enemy_beside_path",
            head_on_start,
            head_on_velocity,
            {0: (field.x(0.18) * ATTACKING_SIDE, 0.3)},
        ),
        # 敵だけが先に着ける。味方は遠くて追いつけない。
        (
            "only_enemy_reaches",
            far_cross_start,
            far_cross_velocity,
            # 通り道の先のほう、0.3 m 脇に置く。静止した敵は「止まった状態から
            # 加速する」と見積もられるので、ボールがすぐ届く位置に置くと間に合わない
            # 判定になる（実測: 開始点から 2.1 m 先の 0.5 m 脇では、最初の 0.3 秒しか
            # 間に合う判定にならなかった）。ボールが遅れて届く位置なら判定が続く。
            # 0.2 m 以内に置くと、そこから先の軌道が評価されなくなる。
            {0: (far_cross_start[0] + 0.3 * ATTACKING_SIDE, field.y(-0.6))},
        ),
        # 同じボールで敵がいない。味方が追いつけないことだけが効く。
        ("nobody_reaches", far_cross_start, far_cross_velocity, {}),
    ]
    results = [
        _run_trial(
            field,
            pass_plan_log,
            "contested",
            label,
            yellows,
            start,
            velocity,
            blues=blues,
            trace_ids=(1, 2, 3),
        )
        for label, start, velocity, blues in trials
    ]
    print("contested outcomes:", [(r.label, r.outcome) for r in results])


def _shot_toward_goal(field: Field, speed: float) -> tuple:
    """自陣ゴールの枠内へ向かうボールの開始点と初速。"""
    distance_from_goal_line = 3.0
    start = (field.from_goal_line(DEFENDED_SIDE, distance_from_goal_line), 1.0)
    # ゴール中央から、開始点と反対のポスト側へ半分寄った点を狙う
    aim = (field.from_goal_line(DEFENDED_SIDE), -0.5 * field.half_goal_width)
    dx, dy = aim[0] - start[0], aim[1] - start[1]
    norm = math.hypot(dx, dy)
    return start, (speed * dx / norm, speed * dy / norm), norm


def test_goalie_rolling_shot(field: Field, pass_plan_log):
    """自陣ゴールへ向かうボールに対するキーパーの動き。

    ゴールまで届く強いボールと、手前で止まる弱いボールの 2 条件を記録する。
    弱いボールは、等速で外挿するとゴールに届くように見える。減速を考えるか
    どうかで、キーパーの動きが変わる条件にあたる。

    キーパーだけを置く。ほかの機体がいると、キーパーより先に触れてしまう。
    """
    yellows = {GOALKEEPER_ID: (field.from_goal_line(DEFENDED_SIDE, 0.3), 0.0)}

    strong_speed = 4.0
    weak_speed = 1.2
    _, _, shot_distance = _shot_toward_goal(field, strong_speed)
    assert rolling_stop_distance(strong_speed, SIM_BALL_DECELERATION) > shot_distance
    weak_stop = rolling_stop_distance(weak_speed, SIM_BALL_DECELERATION)
    assert weak_stop < shot_distance - field.penalty_depth, (
        f"弱いボール（{weak_speed} m/s）が {weak_stop:.2f} m 進み、ペナルティエリアに届いてしまう。"
        f"ゴールまで {shot_distance:.2f} m、エリアの奥行き {field.penalty_depth:.2f} m。"
    )

    results = []
    for label, speed in (("reaches_goal", strong_speed), ("stops_short", weak_speed)):
        start, velocity, _ = _shot_toward_goal(field, speed)
        results.append(
            _run_trial(
                field,
                pass_plan_log,
                "goalie",
                label,
                yellows,
                start,
                velocity,
                timeout_sec=7.0,
                trace_ids=(GOALKEEPER_ID,),
            )
        )
    print("goalie outcomes:", [(r.label, r.outcome) for r in results])


def test_defense_weak_shot(field: Field, pass_plan_log):
    """ゴールまで届かない弱いボールに対する守備の動き。

    キーパーとフィールドプレーヤー 4 機を自陣に置く。守備に割り当てられた機体と、
    その移動距離・最終位置を記録する。
    """
    yellows = {
        GOALKEEPER_ID: (field.from_goal_line(DEFENDED_SIDE, 0.3), 0.0),
        1: (field.x(0.2) * DEFENDED_SIDE, field.y(-0.5)),
        # ボールの通り道（y > 0 の側）から外して置く。通り道に置くと、
        # 守備が動く前にその機体がボールに触れて試行が終わる。
        2: (field.from_goal_line(DEFENDED_SIDE, 1.4), 0.0),
        3: (field.from_goal_line(DEFENDED_SIDE, 1.4), -0.6),
        4: (field.from_goal_line(DEFENDED_SIDE, 1.4), -1.2),
    }
    start, velocity, _ = _shot_toward_goal(field, 1.2)
    result = _run_trial(
        field,
        pass_plan_log,
        "defense",
        "stops_short",
        yellows,
        start,
        velocity,
        timeout_sec=7.0,
        trace_ids=(1, 2, 3, 4),
    )
    print("defense outcome:", result.outcome)
