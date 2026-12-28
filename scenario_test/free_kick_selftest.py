"""フリーキックの判定と配置の自己テスト（シミュレータ不要・数秒で終わる）。

`pytest scenario_test/free_kick_selftest.py` で単独実行できる。
"""

import json
import math
import time
from types import SimpleNamespace

import pytest
from field_helpers import ATTACKING_SIDE, Field
from FREE_KICK_PASS import INPLAY_TO_KICK_MAX, _layout, judge, kick_type, plan_match
from pass_helpers import was_deflected, watch_pass_outcome
from pass_plan_log import PassPlanLog


def _situations(*items):
    return [{"t": t, "name": name} for t, name in items]


def _log(tmp_path, records):
    path = tmp_path / "log.jsonl"
    path.write_text("".join(json.dumps(r) + "\n" for r in records), encoding="utf-8")
    return PassPlanLog(str(path))


# ─── 主な判定 ────────────────────────────────────────────────────────────────


def test_judge_keeps_outcome_when_inplay_follows_the_kick():
    situations = _situations((0.1, "OUR_DIRECT_FREE"), (5.1, "INPLAY"))
    assert judge("SUCCESS", 5.0, situations, 4.9) == "SUCCESS"
    late = 5.0 + INPLAY_TO_KICK_MAX
    assert judge("SELF_TOUCH", late, situations, 4.9) == "SELF_TOUCH"


def test_judge_nudged_when_ball_moved_long_before_the_kick():
    situations = _situations((0.1, "OUR_DIRECT_FREE"), (3.0, "INPLAY"))
    assert judge("SUCCESS", 5.0, situations, 2.9) == "NUDGED"
    assert judge("NO_KICK", 0.0, situations, 2.9) == "NUDGED"


def test_judge_false_inplay_when_the_ball_did_not_move():
    situations = _situations((0.1, "OUR_DIRECT_FREE"), (3.0, "INPLAY"))
    assert judge("NO_KICK", 0.0, situations, 0.0) == "FALSE_INPLAY"
    # INPLAY になってから蹴ったボールの動きは、INPLAY の理由ではない
    assert judge("SUCCESS", 5.0, situations, 4.9) == "FALSE_INPLAY"


def test_judge_no_kick_while_still_in_free_kick():
    situations = _situations((0.1, "OUR_DIRECT_FREE"))
    assert judge("NO_KICK", 0.0, situations, 0.0) == "NO_KICK"


def test_judge_rejects_trial_that_never_became_a_free_kick():
    assert judge("SUCCESS", 5.0, _situations((0.1, "INPLAY")), 4.9) == "NOT_FREE_KICK"
    assert judge("NO_KICK", 0.0, [], 0.0) == "NOT_FREE_KICK"


def test_kick_type_prefers_command_over_tracker():
    assert kick_type({"chip": True}, {"vz": 0.0}) == "CHIP"
    assert kick_type({"chip": False}, {"vz": 3.0}) == "STRAIGHT"
    assert kick_type(None, {"vz": 3.0}) == "CHIP"
    assert kick_type(None, {"vz": 0.0}) == "STRAIGHT"
    assert kick_type(None, None) == "UNKNOWN"


def test_plan_match_is_empty_without_plan():
    assert plan_match(None, None) == {}


def test_plan_match_reports_error_only_when_received():
    plan = {"kicker_id": 1, "receiver_id": 2, "receive_point": {"x": 1.0, "y": 0.0}}
    trial = SimpleNamespace(
        outcome="SUCCESS", kicker_id=1, receiver_id=3, end_pos=(1.0, 0.5)
    )
    matched = plan_match(plan, trial)
    assert matched["plan_kicker_match"]
    assert not matched["plan_receiver_match"]
    assert math.isclose(matched["receive_point_error"], 0.5)
    trial.outcome = "INTERCEPTED"
    assert "receive_point_error" not in plan_match(plan, trial)


# ─── 記録の読み取り ──────────────────────────────────────────────────────────


def _command(t, armed, *, robot=1, chip=True):
    return {
        "kind": "kick_command",
        "t": t,
        "robot": robot,
        "armed": armed,
        "chip": chip,
    }


def test_kick_command_takes_the_one_in_effect_at_the_kick(tmp_path):
    log = _log(
        tmp_path,
        [
            _command(1.0, False),
            _command(4.0, True, chip=True),
            _command(4.5, True, robot=2, chip=False),
            _command(9.9, False),
        ],
    )
    # 長く出し続けた指令は記録が古い
    assert log.kick_command(1, 9.0)["chip"]
    # 検出より先に指令を止めていることがある
    assert log.kick_command(1, 10.0)["chip"]
    # 前のキックの指令は拾わない
    assert log.kick_command(1, 11.5) is None
    assert log.kick_command(3, 9.0) is None


def test_sees_world_needs_ball_and_every_robot(tmp_path):
    ball, yellows = (2.0, 1.0), {0: (-4.0, 0.0), 1: (1.0, 1.0)}
    ready = {"0": (-4.0, 0.0), "1": (1.0, 1.05)}

    def sees(ours, *, seen_ball=ball, theirs=None, since=9.0):
        record = {"kind": "robots", "t": 10.0, "ball": seen_ball, "ours": ours}
        log = _log(tmp_path, [{**record, "theirs": theirs or {}}])
        return log.sees_world(ball, yellows, {}, since)

    assert sees(ready)
    assert not sees({"0": (-4.0, 0.0)})
    assert not sees({**ready, "1": (0.0, 1.0)})
    assert not sees(ready, seen_ball=(2.0, 1.1))
    # 前の試行のロボットが、まだ残って見えている
    assert not sees(ready, theirs={"7": (0.0, 0.0)})
    # 前の試行の記録では始めない
    assert not sees(ready, since=11.0)


# ─── 接触の判定 ──────────────────────────────────────────────────────────────


def test_deflection_ignores_ball_that_flew_over_or_bounced():
    # 試走の実測。頭上を越えた球と、着地で 5.5 m/s から 3.9 m/s に落ちた球
    assert not was_deflected((4.0, -4.1), (3.9, -4.2))
    assert not was_deflected((0.8, -5.4), (0.7, -3.85))


def test_deflection_detects_trap_deflection_and_second_kick():
    assert was_deflected((3.0, 0.0), (0.3, 0.0))
    assert was_deflected((3.0, 0.0), (2.0, 2.0))
    assert was_deflected((1.0, 0.0), (4.0, 0.0))


def _watch(ball_x, yellows, blues=None, *, vision_period=0.016):
    """ボールが時刻の関数 ball_x(t) で x 軸上を動くときの判定。vision は離散的に届く。"""
    start = time.time()

    def robots(positions):
        return {
            i: SimpleNamespace(id=i, x=x, y=y)
            for i, (x, y) in (positions or {}).items()
        }

    def world():
        t = int((time.time() - start) / vision_period) * vision_period
        return SimpleNamespace(
            get_ball=lambda: SimpleNamespace(x=ball_x(t), y=0.0),
            get_timestamp=lambda: t,
            get_yellow_robots=lambda: robots(yellows),
            get_blue_robots=lambda: robots(blues),
        )

    field = SimpleNamespace(
        comm=SimpleNamespace(observer=SimpleNamespace(get_world=world)),
        half_length=4.5,
        half_width=3.0,
    )
    return watch_pass_outcome(
        field, timeout_sec=3.0, confirm_contact=True, kicker_release_dist=0.25
    )


def _kicked(t: float) -> float:
    """0.2 秒後に、原点から 5 m/s で蹴られたボール。"""
    return max(0.0, (t - 0.2) * 5.0)


KICKER = {1: (-0.1, 0.0)}


def test_watch_counts_trapped_ball_as_received():
    result = _watch(lambda t: min(_kicked(t), 1.9), {**KICKER, 2: (2.0, 0.0)})
    assert (result.outcome, result.kicker_id, result.receiver_id) == ("SUCCESS", 1, 2)
    assert math.isclose(result.end_pos[0], 1.9, abs_tol=0.1)


def test_watch_counts_fast_ball_that_bounced_back():
    """速いボールは、接触距離に入った瞬間が写らないまま跳ね返る。"""

    def ball_x(t):
        x = _kicked(t)
        return x if x < 1.85 else 1.85 - (x - 1.85) * 0.5

    result = _watch(ball_x, {**KICKER, 2: (2.0, 0.0)}, vision_period=0.03)
    assert (result.outcome, result.receiver_id) == ("SUCCESS", 2)
    result = _watch(ball_x, KICKER, {7: (2.0, 0.0)}, vision_period=0.03)
    assert (result.outcome, result.receiver_id) == ("INTERCEPTED", 7)


def test_watch_ignores_robots_the_ball_only_passes():
    """頭上を越えた相手 2 も、蹴り出してすぐ横を通る味方 3 も、触れていない。"""
    yellows = {**KICKER, 2: (2.0, 0.0), 3: (0.7, 0.2)}
    assert _watch(_kicked, yellows).outcome == "OUT_OF_PLAY"


def test_watch_takes_the_robot_at_the_resting_ball_as_kicker():
    """蹴ったボールのすぐ先に味方 4 がいても、出し手は止まったボールを動かした 1。"""
    result = _watch(_kicked, {**KICKER, 4: (0.15, 0.17)})
    assert result.kicker_id == 1


def test_watch_reports_second_touch_by_the_kicker():
    """1 m 先で止まったボールへ、出し手が追いついてもう一度蹴る。"""
    robots = {1: (-0.1, 0.0)}

    def ball_x(t):
        x = min(_kicked(t), 1.0) if t < 1.0 else 1.0 + (t - 1.0) * 3.0
        if t > 0.8:
            robots[1] = (0.9, 0.0)
        return x if t >= 1.0 else min(x, 0.6 + 0.35 * t)

    result = _watch(ball_x, robots)
    assert (result.outcome, result.receiver_id) == ("SELF_TOUCH", 1)


# ─── 配置 ────────────────────────────────────────────────────────────────────


@pytest.fixture
def field():
    # Division B（9 x 6 m）。scenario のシミュレータと同じ
    geometry = SimpleNamespace(
        half_length=4.5, half_width=3.0, half_goal_width=0.5, penalty_depth=1.0
    )
    return Field(None, geometry)


def _open_goal_angle(field, ball, wall) -> float:
    """ボールから見て、壁で隠れない最大のゴールの角度 [deg]（細かく刻んで数える）。"""
    goal_x = field.from_goal_line(ATTACKING_SIDE)
    angles = [
        math.atan2(-0.5 + i * 0.001 - ball[1], goal_x - ball[0]) for i in range(1001)
    ]
    widest = start = 0.0
    previous_open = False
    for angle in angles:
        is_open = all(
            abs(angle - math.atan2(y - ball[1], x - ball[0]))
            > math.asin(0.09 / math.dist(ball, (x, y)))
            for x, y in wall
        )
        if is_open and not previous_open:
            start = angle
        if is_open:
            widest = max(widest, abs(angle - start))
        previous_open = is_open
    return math.degrees(widest)


@pytest.mark.parametrize("placement", ["side", "center"])
def test_layout_leaves_pass_as_the_natural_choice(field, placement):
    layout = _layout(field, placement)
    ball = layout["ball"]
    # ゴールが 3 度より開いていると、パスよりシュートを選ぶ
    assert _open_goal_angle(field, ball, layout["wall"]) < 3.0
    for x, y in layout["wall"]:
        assert math.dist(ball, (x, y)) > 1.5
        assert not (abs(x) > 3.5 - 0.09 and abs(y) < 1.0 + 0.09)
    for x, y in layout["receivers"]:
        assert x * ATTACKING_SIDE > 0.0
        assert 1.5 < math.dist(ball, (x, y)) < 6.0
        assert abs(x) < 4.0 and abs(y) < 2.5
    for x, y in layout["kickers"]:
        assert 0.5 < math.dist(ball, (x, y)) < 1.2
        assert abs(x) < 4.5 - 0.09 and abs(y) < 3.0 - 0.09
