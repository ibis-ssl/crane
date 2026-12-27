"""測定器そのものの自己テスト（シミュレータ不要・数秒で終わる）。

PassPlan の検証は sidecar が書く JSONL の読み取りと判定ロジックに全面的に依存する。
ここが間違っていると、シミュレータを何回回しても得られる数字が意味を持たない。
実際に開発中、読み取り側で「書きかけの行を読み飛ばす」バグと、判定側で
「INACTIVE を計画ありと数える」「出し手が一致しているか見ていない」バグを出した。
同じ壊れ方を二度しないよう、合成データで固定する。

Docker もクレーンも要らないので `pytest scenario_test/pass_plan_log_selftest.py` で
単独実行できる（`TEST=all` でも収集される。pytest.ini が python_files = *.py）。
"""

import json
import math
from types import SimpleNamespace

from PASS_PLAN_AS_PLANNED import RECEIVE_POINT_TOLERANCE, _verdict
from pass_plan_log import PassPlanLog


def _plan(t, state_name, *, plan_id=1, kicker=1, receiver=2, x=1.0, y=0.0):
    return {
        "kind": "plan",
        "t": t,
        "plan_id": plan_id,
        "state_name": state_name,
        "kicker_id": kicker,
        "receiver_id": receiver,
        "receive_point": {"x": x, "y": y},
        "kick_speed": 3.0,
        "score": 0.4,
        "ball_travel_time": 1.2,
        "end_reason": "",
    }


def _write(path, records, *, trailing_partial=False):
    with open(path, "w", encoding="utf-8") as fp:
        fp.writelines(json.dumps(record) + "\n" for record in records)
        if trailing_partial:
            # 改行の来ていない書きかけの行。recorder は行バッファなので実際に起こる。
            fp.write('{"kind": "plan", "t": 99')


def _trial(outcome="SUCCESS", *, kicker=1, receiver=2, end_pos=(1.0, 0.0)):
    return SimpleNamespace(
        outcome=outcome, kicker_id=kicker, receiver_id=receiver, end_pos=end_pos
    )


# ─── 読み取り ────────────────────────────────────────────────────────────────


def test_poll_holds_back_incomplete_line(tmp_path):
    """書きかけの行は取り込まず、完成してから読む（理由は PassPlanLog.poll）。"""
    path = tmp_path / "log.jsonl"
    _write(path, [_plan(1.0, "COMMITTED")], trailing_partial=True)
    log = PassPlanLog(str(path))
    assert len(log.poll()) == 1

    # 書きかけの行が完成したら、次の poll で読める。
    with open(path, "a", encoding="utf-8") as fp:
        fp.write(
            ', "state_name": "COMMITTED", "plan_id": 2, "kicker_id": 1, '
            '"receiver_id": 2, "receive_point": {"x": 1.0, "y": 0.0}, '
            '"kick_speed": 3.0, "score": 0.4, "ball_travel_time": 1.2, '
            '"end_reason": ""}\n'
        )
    records = log.poll()
    assert len(records) == 2
    assert records[1]["plan_id"] == 2


def test_latest_before_returns_state_in_effect(tmp_path):
    """recorder は変化時だけ書くので、直前の行がその時刻の状態を表す。"""
    path = tmp_path / "log.jsonl"
    _write(
        path, [_plan(1.0, "COMMITTED", plan_id=1), _plan(3.0, "INACTIVE", plan_id=2)]
    )
    log = PassPlanLog(str(path))
    assert log.plan_at(2.0)["plan_id"] == 1
    assert log.plan_at(3.5)["plan_id"] == 2
    assert log.plan_at(0.5) is None


# ─── キック時点の計画のラッチ ────────────────────────────────────────────────


def test_plan_acted_on_ignores_unusable_states(tmp_path):
    """INACTIVE / ABORTED は「計画あり」ではない。

    ここを緩めると、計画が無いまま蹴った試行が
    WRONG_RECEIVER に化けて「計画はあったが相手が違った」と誤読される。
    """
    path = tmp_path / "log.jsonl"
    _write(path, [_plan(9.0, "INACTIVE"), _plan(9.5, "ABORTED")])
    log = PassPlanLog(str(path))
    assert log.plan_acted_on(10.0, 1.0) is None


def test_plan_acted_on_takes_last_usable_within_lookback(tmp_path):
    """キック検出は遅れるので、さかのぼって最後に有効だった計画を採る。"""
    path = tmp_path / "log.jsonl"
    _write(
        path,
        [
            _plan(8.0, "COMMITTED", plan_id=1),
            _plan(9.6, "COMMITTED", plan_id=2),  # これが採られる
            _plan(9.9, "INACTIVE", plan_id=3),  # もう終わっている
        ],
    )
    log = PassPlanLog(str(path))
    assert log.plan_acted_on(10.0, 1.0)["plan_id"] == 2
    # 区間の始まり（9.8）で有効だった計画も数える
    assert log.plan_acted_on(10.0, 0.2)["plan_id"] == 2


def test_plan_acted_on_ignores_plan_aborted_before_kick(tmp_path):
    """中断した後のクリアが、たまたま予定の受け手に届いても計画どおりではない。"""
    path = tmp_path / "log.jsonl"
    _write(path, [_plan(9.2, "COMMITTED"), _plan(9.6, "ABORTED")])
    log = PassPlanLog(str(path))
    assert log.plan_acted_on(10.0, 1.0) is None


def test_plan_acted_on_keeps_pass_that_ended_after_kick(tmp_path):
    path = tmp_path / "log.jsonl"
    _write(path, [_plan(9.2, "COMMITTED"), _plan(9.5, "KICKED"), _plan(9.8, "ABORTED")])
    log = PassPlanLog(str(path))
    assert log.plan_acted_on(10.0, 1.0)["state_name"] == "KICKED"


def test_plan_acted_on_ignores_pass_finished_before_another_kick(tmp_path):
    path = tmp_path / "log.jsonl"
    _write(
        path, [_plan(9.0, "COMMITTED"), _plan(9.2, "KICKED"), _plan(9.6, "COMPLETED")]
    )
    log = PassPlanLog(str(path))
    assert log.plan_acted_on(10.0, 1.0) is None


def test_plan_acted_on_ignores_pass_still_flying_from_earlier_kick(tmp_path):
    path = tmp_path / "log.jsonl"
    _write(path, [_plan(9.0, "COMMITTED"), _plan(9.2, "KICKED")])
    log = PassPlanLog(str(path))
    assert log.plan_acted_on(10.0, 1.0) is None


def test_plan_acted_on_prefers_kicked_pass_over_next_commit(tmp_path):
    path = tmp_path / "log.jsonl"
    _write(
        path,
        [
            _plan(9.2, "COMMITTED", plan_id=1),
            _plan(9.6, "KICKED", plan_id=1),
            _plan(9.8, "COMPLETED", plan_id=1),
            _plan(9.9, "COMMITTED", plan_id=2),
        ],
    )
    log = PassPlanLog(str(path))
    assert log.plan_acted_on(10.0, 1.0)["plan_id"] == 1


def test_plan_acted_on_finds_plan_stable_longer_than_lookback(tmp_path):
    """記録は変化時だけなので、長く安定した計画は区間内に行がない。"""
    path = tmp_path / "log.jsonl"
    _write(path, [_plan(5.0, "COMMITTED", plan_id=1)])
    log = PassPlanLog(str(path))
    assert log.plan_acted_on(10.0, 1.0)["plan_id"] == 1


def test_committed_changes_counts_only_within_same_plan(tmp_path):
    path = tmp_path / "log.jsonl"
    _write(
        path,
        [
            _plan(1.0, "COMMITTED", plan_id=1, x=1.0),
            _plan(1.5, "KICKED", plan_id=1, x=1.0),
            _plan(2.0, "COMMITTED", plan_id=2, x=2.0),  # 別のパスなので数えない
            _plan(2.5, "COMMITTED", plan_id=2, x=2.1),
        ],
    )
    log = PassPlanLog(str(path))
    assert log.committed_changes(0.0, 2.1) == 0
    assert log.committed_changes(0.0, 3.0) == 1


# ─── Tracker のキック検出 ────────────────────────────────────────────────────


def _tracker_kick(t, *, robot=1, team=1, speed=2.0, start=None):
    return {
        "kind": "tracker_kick",
        "t": t,
        "start_timestamp": t if start is None else start,
        "x": 0.0,
        "y": 0.0,
        "vx": speed,
        "vy": 0.0,
        "vz": 0.0,
        "speed": speed,
        "robot_id": robot,
        "team": team,
    }


def test_tracker_kick_is_taken_from_before_the_detection(tmp_path):
    """検出時刻より後のキックは採らない。

    自前のキック検出はボール速度がしきい値を越えるまで待つので必ず遅れる。
    前後で最も近いものを採ると、受け手が触った瞬間のキックを拾って出し手を
    取り違える。実測でそれが起き、計画どおりの試行が WRONG_KICKER に化けた。
    """
    path = tmp_path / "log.jsonl"
    _write(path, [_tracker_kick(9.5, robot=1), _tracker_kick(10.3, robot=3)])
    log = PassPlanLog(str(path))
    kick = log.tracker_kick_near(10.0)
    assert kick is not None
    assert kick["robot_id"] == 1


def test_tracker_kick_uses_arrival_time(tmp_path):
    """start_timestamp はシミュレーション内の時刻のことがあり、壁時計と比べられない。"""
    path = tmp_path / "log.jsonl"
    _write(path, [_tracker_kick(9.9, start=146.4)])
    log = PassPlanLog(str(path))
    kick = log.tracker_kick_near(10.0, window=0.5)
    assert kick is not None
    assert math.isclose(PassPlanLog.kick_time(kick), 9.9)


def test_tracker_kick_absent_is_not_an_error(tmp_path):
    """kicked_ball は optional。来なくても落ちず、None を返すだけ。"""
    path = tmp_path / "log.jsonl"
    _write(path, [_plan(1.0, "COMMITTED")])
    log = PassPlanLog(str(path))
    assert log.tracker_kick_near(10.0) is None


# ─── 判定 ────────────────────────────────────────────────────────────────────


def test_verdict_as_planned():
    plan = _plan(1.0, "COMMITTED", kicker=1, receiver=2, x=1.0, y=0.0)
    verdict, error = _verdict(_trial(kicker=1, receiver=2, end_pos=(1.2, 0.0)), plan)
    assert verdict == "AS_PLANNED"
    assert math.isclose(error, 0.2, abs_tol=1e-6)


def test_verdict_point_off_beyond_tolerance():
    plan = _plan(1.0, "COMMITTED", x=1.0, y=0.0)
    far = (1.0 + RECEIVE_POINT_TOLERANCE + 0.1, 0.0)
    verdict, _ = _verdict(_trial(end_pos=far), plan)
    assert verdict == "POINT_OFF"


def test_verdict_wrong_kicker_takes_priority():
    """受け手がたまたま計画どおりでも、別の味方が蹴ったなら計画どおりではない。"""
    plan = _plan(1.0, "COMMITTED", kicker=1, receiver=2)
    verdict, _ = _verdict(_trial(kicker=5, receiver=2), plan)
    assert verdict == "WRONG_KICKER"


def test_verdict_wrong_receiver():
    plan = _plan(1.0, "COMMITTED", kicker=1, receiver=2)
    verdict, _ = _verdict(_trial(kicker=1, receiver=7), plan)
    assert verdict == "WRONG_RECEIVER"


def test_verdict_no_plan():
    verdict, error = _verdict(_trial(), None)
    assert verdict == "NO_PLAN"
    assert math.isnan(error)


def test_verdict_passes_through_failed_outcome():
    """パスが成立していない試行は、計画との照合以前の問題として理由をそのまま出す。"""
    verdict, error = _verdict(_trial(outcome="INTERCEPTED"), _plan(1.0, "COMMITTED"))
    assert verdict == "INTERCEPTED"
    assert math.isnan(error)
