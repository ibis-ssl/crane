"""自チームのフリーキック（OUR_DIRECT_FREE）から、味方へボールが渡るかを測る。

主な判定は、蹴り方（直進・チップ）や /pass_plan の有無によらず同じ規則で出す。
/pass_plan があるときだけ、予定した受け手と受領点に対する誤差を添える（合否には使わない）。

試行ごとに `FREE_KICK_RESULT {json}` を 1 行出す。まとめて集計するときはこの行を読む。
"""

import json
import math
import time

import pytest
from field_helpers import ATTACKING_SIDE, DEFENDED_SIDE, ROBOT_RADIUS, Field
from pass_helpers import run_pass_trial
from rcst.sim_world import SimWorld

TRIALS = 3
REQUIRED_SUCCESSES = 2

# INPLAY へ移ってからキックを検出するまでの上限 [s]。蹴れば 0.05 m はすぐ動くので、
# これより前に INPLAY になっていたら、蹴る前に小突いてボールを動かしている。
# レフェリーの受信は 0.1 秒ごとなので、移行も検出も同じくらい遅れる。
# 小突いて動いた時刻と、INPLAY へ移った時刻の差も、同じ幅で見る。
INPLAY_TO_KICK_MAX = 0.3

# 置いた配置が crane に届くまで待つ上限 [s]
PLACEMENT_TIMEOUT = 8.0

# フリーキックの前に STOP を出しておく時間 [s]。レフェリーの送信は 0.1 秒ごと。
# 長くすると、置いたロボットが STOP の陣形へ動く
STOP_BEFORE_KICK = 0.3

# 蹴ったボールがこれだけ離れてから、また触れたら二度触りとする [m]。
KICKER_RELEASE_DIST = 0.25

# 渡ってからこの秒数の後に、受け手の手元に残っているかを見る [s] と、その距離 [m]
HOLD_CHECK_SEC = 1.0
HOLD_DISTANCE = 0.2

# 記録がキック指令を持たないときに、tracker の初速の上向き成分でチップとみなす下限 [m/s]
CHIP_MIN_VZ = 0.5

# 壁をボールから離す距離 [m]。相手はボールから 0.5 m 以上離れる規則がある。
# FreeKicker は 1.5 m 以内の敵をチップで越せるとみなし、直進のパスは近い壁に取られやすい。
# どちらの蹴り方にも肩入れしないよう、1.5 m より離す。
SIDE_WALL_DISTANCE = 1.7

# ボールの後ろに置く、出し手の候補 (ゴールの反対方向からの角度 [deg], 距離 [m])。
# 蹴るロボットは、ボールに近い 3 台から順番に選ばれる。3 台とも受け手にしない。
CENTER_KICKERS = ((0, 0.65), (50, 0.9), (-50, 0.9))
SIDE_KICKERS = ((0, 0.65), (45, 0.9), (80, 1.1))  # タッチラインの外へ出さない


def _layout(field: Field, name: str) -> dict:
    """配置の座標を返す。receivers は敵陣の受け手候補 2 台。

    side    相手陣のサイド寄り。受け手は逆サイドと中央寄り
    center  中央付近。受け手は左右の前方
    """
    goal = field.own_goal_center(ATTACKING_SIDE)
    if name == "side":
        ball = (field.x(0.45) * ATTACKING_SIDE, field.y(0.73))
        receivers = [
            (field.x(0.58) * ATTACKING_SIDE, field.y(-0.53)),
            (field.x(0.22) * ATTACKING_SIDE, field.y(-0.30)),
        ]
        wall_center = field.toward(ball, goal, SIDE_WALL_DISTANCE)
        wall_count, kicker_offsets = 4, SIDE_KICKERS
    else:
        ball = (field.x(0.1) * ATTACKING_SIDE, 0.0)
        receivers = [
            (field.x(0.55) * ATTACKING_SIDE, field.y(0.63)),
            (field.x(0.55) * ATTACKING_SIDE, field.y(-0.63)),
        ]
        # ペナルティエリアの中に置くと、autoref が反則を取る
        front = field.from_goal_line(ATTACKING_SIDE, field.penalty_depth + 0.2)
        wall_center = (front, 0.0)
        wall_count, kicker_offsets = 5, CENTER_KICKERS

    behind = math.atan2(ball[1] - goal[1], ball[0] - goal[0])
    kickers = [
        (
            ball[0] + distance * math.cos(behind + math.radians(degree)),
            ball[1] + distance * math.sin(behind + math.radians(degree)),
        )
        for degree, distance in kicker_offsets
    ]
    # ボールからゴールへの線に直交する列。ほぼ隙間なく並べ、ゴールを隠す
    step = 2.0 * ROBOT_RADIUS + 0.01
    side = behind + math.pi / 2.0
    wall = [
        (
            wall_center[0] + (i - (wall_count - 1) / 2.0) * step * math.cos(side),
            wall_center[1] + (i - (wall_count - 1) / 2.0) * step * math.sin(side),
        )
        for i in range(wall_count)
    ]
    return {"ball": ball, "receivers": receivers, "kickers": kickers, "wall": wall}


def _robots(field: Field, layout: dict) -> tuple[dict, dict]:
    """(yellow, blue) の座標 {id: (x, y)} を返す。"""
    yellows = {
        0: (field.from_goal_line(DEFENDED_SIDE, 0.3), 0.0),  # GK
        1: layout["kickers"][0],
        2: layout["receivers"][0],
        3: layout["receivers"][1],
        4: layout["kickers"][1],
        5: layout["kickers"][2],
        # 守備の役割に就くロボット。これが無いと、守備が受け手の候補を引き抜く
        6: (field.x(0.30) * DEFENDED_SIDE, field.y(0.55)),
        7: (field.x(0.30) * DEFENDED_SIDE, field.y(-0.55)),
        8: (field.x(0.55) * DEFENDED_SIDE, field.y(0.20)),
        9: (field.x(0.55) * DEFENDED_SIDE, field.y(-0.20)),
        10: (field.x(0.40) * DEFENDED_SIDE, 0.0),
    }
    blues = [
        (field.from_goal_line(ATTACKING_SIDE, 0.3), 0.0),  # GK
        *layout["wall"],
        # crane の陣内に残る相手。マークの役割が、受け手の周りへ寄らずに済む
        (field.x(0.50) * DEFENDED_SIDE, field.y(0.40)),
        (field.x(0.50) * DEFENDED_SIDE, field.y(-0.40)),
    ]
    return yellows, dict(enumerate(blues))


def _place(field: Field, ball: tuple, yellows: dict, blues: dict) -> dict:
    """配置を送り、yellow の座標を返す。"""
    field.comm.change_referee_command("HALT", 0.3)
    field.send_empty_world()
    field.send_ball(*ball)
    facing = math.atan2(0.0, ATTACKING_SIDE)
    for robot_id, (x, y) in yellows.items():
        field.send_yellow_robot(robot_id, x, y, facing)
    for robot_id, (x, y) in blues.items():
        field.send_blue_robot(robot_id, x, y, 0.0)
    return yellows


def _hold_until_seen(field: Field, log, ball: tuple, yellows: dict, blues: dict):
    """crane が新しい配置を見るまで yellow を保ち、待った秒数を返す。届かなければ NaN。

    ロボットのテレポートは、tracker を通って crane に届くまで 1 秒以上かかる。その間に
    フリーキックを出すと、crane は古い配置のまま出し手や的を選ぶ。HALT で待っても、
    crane は古い位置に留まれと指令するので、置いたロボットがそこへ戻ろうとして何 m も
    動く。そこで、届くまで同じ位置へのテレポートを繰り返す。
    """
    world = SimWorld()
    facing = math.atan2(0.0, ATTACKING_SIDE)
    for robot_id, (x, y) in yellows.items():
        world.set_yellow_robot(robot_id, x, y, facing)
    start = time.time()
    while time.time() - start < PLACEMENT_TIMEOUT:
        # 座標の検査は _place で済んでいる
        field.comm.send_simulator_command(world)
        if log.sees_world(ball, yellows, blues, start):
            return time.time() - start
        time.sleep(0.03)
    return math.nan


def judge(
    outcome: str, kick_time: float, situations: list[dict], ball_moved_time: float
) -> str:
    """主な判定を返す。situations は、指令を出してからの試合状況の記録。

    NOT_FREE_KICK  crane が OUR_DIRECT_FREE に入らなかった（試行として数えない）
    FALSE_INPLAY   ボールは動いていないのに INPLAY になった（試行として数えない）。
                   tracker が一瞬だけ別の場所のボールを出すと起きる
    NUDGED         蹴る前にボールを動かし、INPLAY になっていた
    <outcome>      フリーキックとして蹴った結果（watch_pass_outcome の分類）
                   SELF_TOUCH は、ほかのロボットより先に出し手がまた触った（二度触り）
    """
    started = [r["t"] for r in situations if r["name"] == "OUR_DIRECT_FREE"]
    if not started:
        return "NOT_FREE_KICK"
    inplay = [
        r["t"] for r in situations if r["name"] == "INPLAY" and r["t"] >= started[0]
    ]
    if inplay and (not kick_time or kick_time - inplay[0] > INPLAY_TO_KICK_MAX):
        nudged = 0.0 < ball_moved_time <= inplay[0] + INPLAY_TO_KICK_MAX
        return "NUDGED" if nudged else "FALSE_INPLAY"
    return outcome


def kick_type(command: dict | None, tracker_kick: dict | None) -> str:
    """STRAIGHT / CHIP / UNKNOWN。crane の指令を優先し、無ければ tracker で補う。"""
    if command is not None:
        return "CHIP" if command["chip"] else "STRAIGHT"
    if tracker_kick is not None:
        return "CHIP" if tracker_kick["vz"] >= CHIP_MIN_VZ else "STRAIGHT"
    return "UNKNOWN"


def plan_match(plan: dict | None, trial) -> dict:
    """計画との一致。計画がなければ空。受領点の誤差は、味方に渡ったときだけ出す。"""
    if plan is None:
        return {}
    point = plan["receive_point"]
    result = {
        "plan_receiver": plan["receiver_id"],
        "plan_kicker_match": plan["kicker_id"] == trial.kicker_id,
    }
    if trial.outcome == "SUCCESS":
        result["plan_receiver_match"] = plan["receiver_id"] == trial.receiver_id
        result["receive_point_error"] = round(
            math.dist(trial.end_pos, (point["x"], point["y"])), 3
        )
    return result


@pytest.mark.parametrize("placement", ["side", "center"])
def test_free_kick_pass(field: Field, pass_plan_log, placement: str):
    layout = _layout(field, placement)
    ball = layout["ball"]
    yellows, blues = _robots(field, layout)
    world_waits: list[float] = []

    def wait_until_ready():
        world_waits.append(_hold_until_seen(field, pass_plan_log, ball, yellows, blues))
        field.comm.change_referee_command("STOP", STOP_BEFORE_KICK)

    verdicts = []
    for i in range(1, TRIALS + 1):
        trial = run_pass_trial(
            field,
            lambda f: _place(f, ball, yellows, blues),
            start_command="DIRECT_FREE_YELLOW",
            wait_until_ready=wait_until_ready,
            kicker_release_dist=KICKER_RELEASE_DIST,
            confirm_contact=True,
            hold_check_sec=HOLD_CHECK_SEC,
        )
        kick_time = trial.kick_wall_time
        started = trial.command_wall_time
        situations = pass_plan_log.between("situation", started, math.inf)
        verdict = judge(
            trial.outcome, kick_time, situations, trial.ball_moved_wall_time
        )
        if math.isnan(world_waits[-1]):
            # 意図した配置で始められていない（試行として数えない）
            verdict = "BAD_PLACEMENT"
        verdicts.append(verdict)

        record = {"placement": placement, "trial": i, "verdict": verdict}
        record["world_wait"] = round(world_waits[-1], 3)
        record["situations"] = [
            (round(r["t"] - started, 2), r["name"]) for r in situations
        ]
        if kick_time:
            tracker_kick = pass_plan_log.tracker_kick_near(kick_time)
            # 蹴った直後に INPLAY の役割が別の指令を出すので、動き出した時刻で引く
            command = pass_plan_log.kick_command(
                trial.kicker_id, trial.ball_moved_wall_time or kick_time
            )
            flight = pass_plan_log.between(
                "ball", kick_time - 0.2, kick_time + trial.duration
            )
            assign = pass_plan_log.assign_at(kick_time - INPLAY_TO_KICK_MAX)
            record |= {
                "kick_type": kick_type(command, tracker_kick),
                "kick_delay": round(kick_time - started, 2),
                "held": trial.receiver_ball_distance <= HOLD_DISTANCE,
                "max_height": max((r["z"] for r in flight), default=None),
                "command": command,
                "tracker_kick": tracker_kick,
                "sessions": assign["sessions"] if assign else None,
                **plan_match(pass_plan_log.plan_acted_on(kick_time), trial),
            }
        record["observed"] = trial.to_dict()
        print(f"FREE_KICK_RESULT {json.dumps(record, ensure_ascii=False)}", flush=True)

    received = verdicts.count("SUCCESS")
    assert received >= REQUIRED_SUCCESSES, (
        f"{placement}: 味方に渡った {received}/{TRIALS} "
        f"(要求: {REQUIRED_SUCCESSES}以上): {verdicts}"
    )
