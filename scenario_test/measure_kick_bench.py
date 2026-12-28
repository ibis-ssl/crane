#!/usr/bin/env python3
"""仮想ボールへの回り込み試験（kick_bench）の bag を集計する。

使い方: measure_kick_bench.py <bag>... [--robot-id 8] [--json 出力先] [--trials]

スキル自身の判定は使わず、同じ /world_model に載っている機体とボールから求める。
実際のキッカーは触れた瞬間に蹴るので、機体がボールに最初に触れたときの状態で成否を決める。
正面で触れ、横ずれ・向き・横方向の相対速度が条件を満たせば KICK、満たさなければ
ボールを弾いたとみなして BAD_TOUCH とする。
触れる前に CM4 が安全停止した試行は集計から外す。
"""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

ROBOT_RADIUS = 0.09
BALL_RADIUS = 0.0215

# 最初に触れた瞬間が、これをすべて満たせば KICK
MAX_LATERAL_M = 0.02
MAX_HEADING_DEG = 5.0
MAX_LATERAL_SPEED = 0.2

VELOCITY_WINDOW = 4  # 速度を求めるときに使う、前後の点の数（約 100 Hz）
TOUCH_DEPTH_M = 0.002  # 位置の雑音による見かけの接触は数えない
CM4_NORMAL_REASONS = (0, 1)  # Ok, AtTarget


@dataclass
class Trial:
    scenario: str
    index: int
    label: str
    result: str  # KICK / BAD_TOUCH / TIMEOUT / 中止の理由
    time_s: float | None = None  # 最初に触れるまでの時間
    lateral_mm: float | None = None  # ここから closing_speed までは触れた瞬間の値
    heading_deg: float | None = None
    lateral_speed: float | None = None
    closing_speed: float | None = None
    max_radius_m: float = 0.0  # 触れるまでにボールから最も離れた距離
    clamped: int = 0
    safety_stops: int = 0


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def velocity_at(t: np.ndarray, xy: np.ndarray, i: int) -> np.ndarray:
    """位置の前後 VELOCITY_WINDOW 点に直線を当てはめた速度。

    Tracker の速度は位置の微分より約 50 ms 遅れるので、減速しながら触れる動きでは使えない。
    """
    window = slice(max(0, i - VELOCITY_WINDOW), i + VELOCITY_WINDOW + 1)
    return np.polyfit(t[window] - t[i], xy[window], 1)[0]


def evaluate(
    t: np.ndarray,
    robot: np.ndarray,
    ball: np.ndarray,
    ball_v: np.ndarray,
    kick_angle: float,
) -> dict:
    """1 試行の軌跡を評価する。robot は (N,3) の x, y, theta。"""
    rel = ball - robot[:, :2]
    distance = np.linalg.norm(rel, axis=1)
    touched = np.flatnonzero(distance < ROBOT_RADIUS + BALL_RADIUS - TOUCH_DEPTH_M)
    if len(touched) == 0:
        return {"result": "TIMEOUT", "max_radius_m": float(distance.max())}
    i = int(touched[0])
    forward = np.array([np.cos(kick_angle), np.sin(kick_angle)])
    left = np.array([-forward[1], forward[0]])
    lateral = abs(rel[i] @ left)
    heading = abs(np.degrees(wrap(robot[i, 2] - kick_angle)))
    rel_v = velocity_at(t, robot[:, :2], i) - ball_v[i]
    lateral_speed = abs(rel_v @ left)
    good = (
        rel[i] @ forward > 0  # ボールの後ろ側にいる
        and lateral <= MAX_LATERAL_M
        and heading <= MAX_HEADING_DEG
        and lateral_speed <= MAX_LATERAL_SPEED
    )
    return {
        "result": "KICK" if good else "BAD_TOUCH",
        "time_s": float(t[i] - t[0]),
        "lateral_mm": float(lateral * 1000),
        "heading_deg": float(heading),
        "lateral_speed": float(lateral_speed),
        "closing_speed": float(rel_v @ forward),
        "max_radius_m": float(distance[: i + 1].max()),
    }


def load(bag: Path, robot_id: int):
    from bag_loader import iter_messages, stamp_s

    world, status, diag, kicks, foreign = [], [], [], 0, 0
    volts = []
    for topic, m in iter_messages(
        bag,
        (
            "/world_model",
            "/kick_bench/status",
            "/cm4_diagnostics",
            "/sent_robot_commands",
            "/robot_commands",
            "/robot_feedback",
        ),
    ):
        if topic == "/world_model":
            b = m.ball_info
            for r in m.robot_info_ours:
                if r.id == robot_id:
                    world.append(
                        (stamp_s(m.header.stamp), r.pose.x, r.pose.y, r.pose.theta)
                        + (r.velocity.x, r.velocity.y, b.position.x, b.position.y)
                        + (b.velocity.x, b.velocity.y, float(b.detected))
                    )
        elif topic == "/kick_bench/status":
            status.append(json.loads(m.data))
        elif topic == "/cm4_diagnostics":
            if m.robot_id == robot_id:
                diag.append((stamp_s(m.header.stamp), m.reason))
        elif topic == "/sent_robot_commands":
            for c in m.robot_commands:
                if c.robot_id == robot_id:
                    kicks += bool(c.kick_power or c.dribble_power or c.chip_enable)
        elif topic == "/robot_commands":
            # 試験セッション以外が同じ機体へ出した指令
            foreign += sum(
                c.robot_id == robot_id and c.control_mode != 1 for c in m.robot_commands
            )
        else:
            volts += [
                f.voltage[0]
                for f in m.feedback
                if f.robot_id == robot_id and len(f.voltage) and f.voltage[0] > 5.0
            ]
    return np.array(world), status, np.array(diag).reshape(-1, 2), kicks, foreign, volts


def split_trials(
    world: np.ndarray, status: list[dict], diag: np.ndarray
) -> list[Trial]:
    trials: list[Trial] = []
    rows: list[dict] = []
    for s in status:
        if s["phase"] == "RUN" and not s["event"]:
            rows.append(s)
            continue
        # 終わりを知らせる event は 1 回しか出ず、bag に残らないことがある。
        # そのときは RUN でなくなったことで終わりとみなす
        if not s["event"] and not rows:
            continue
        # 次の試行の通知が event より先に届くと、終わったと数えた試行の event が後から来る
        if not rows and trials:
            last = trials[-1]
            if (last.scenario, last.index) == (s["scenario"], s["trial"]):
                continue
        first = rows[0] if rows else s
        event, run, rows = s["event"] or "DONE", rows, []
        trial = Trial(first["scenario"], first["trial"], first["label"], event)
        trials.append(trial)
        if len(run) < 2:
            continue
        t0, t1 = run[0]["stamp"], run[-1]["stamp"]
        w = world[(world[:, 0] >= t0) & (world[:, 0] <= t1) & (world[:, 10] > 0)]
        r = evaluate(w[:, 0], w[:, 1:4], w[:, 6:8], w[:, 8:10], run[0]["kick_angle"])
        if r["result"] == "TIMEOUT" and event != "DONE":
            r["result"] = event
        for key, value in r.items():
            setattr(trial, key, value)
        end = t1 if trial.time_s is None else t0 + trial.time_s
        d = diag[(diag[:, 0] >= t0) & (diag[:, 0] <= end)]
        trial.safety_stops = int((~np.isin(d[:, 1], CM4_NORMAL_REASONS)).sum())
        trial.clamped = run[-1]["clamped"]
    return trials


def med(values) -> float:
    values = [v for v in values if v is not None]
    return float(np.median(values)) if values else float("nan")


HEADER = (
    "条件",
    "成功",
    "時間 中央値 [最小, 最大] s",
    "弾いた",
    "時間切れ・中止",
    "横ずれ mm",
    "向き deg",
    "横速度 m/s",
    "接近速度 m/s",
    "最大距離 m",
    "除外",
)


def table_row(name: str, trials: list[Trial]) -> tuple:
    used = [tr for tr in trials if tr.safety_stops == 0]
    times = [tr.time_s for tr in used if tr.result == "KICK"]
    span = f"{med(times):.2f} [{min(times):.2f}, {max(times):.2f}]" if times else "-"
    bad = sum(tr.result == "BAD_TOUCH" for tr in used)
    return (
        name,
        f"{len(times)}/{len(used)}",
        span,
        bad,
        len(used) - len(times) - bad,
        f"{med(tr.lateral_mm for tr in used):.0f}",
        f"{med(tr.heading_deg for tr in used):.1f}",
        f"{med(tr.lateral_speed for tr in used):.2f}",
        f"{med(tr.closing_speed for tr in used):.2f}",
        f"{max((tr.max_radius_m for tr in used), default=0.0):.2f}",
        len(trials) - len(used),
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--robot-id", type=int, default=8)
    parser.add_argument("--json", type=Path)
    parser.add_argument("--trials", action="store_true", help="試行ごとの値も出す")
    args = parser.parse_args()

    out = []
    for bag in args.bags:
        world, status, diag, kicks, foreign, volts = load(bag, args.robot_id)
        trials = split_trials(world, status, diag)
        volt = f"{np.mean(volts):.1f} V (最低 {np.min(volts):.1f})" if volts else "不明"
        print(f"\n## {bag.name} 電圧 {volt}")
        if kicks:
            print(f"!! キックかドリブルの指令が {kicks} 件あります")
        if foreign:
            print(f"!! 位置指令以外の指令が {foreign} 件混ざっています")
        groups: dict[str, list[Trial]] = defaultdict(list)
        for tr in trials:
            groups[f"{tr.scenario}/{tr.label}"].append(tr)
            if args.trials:
                print(asdict(tr))
        print("| " + " | ".join(HEADER) + " |")
        print("|---" * len(HEADER) + "|")
        for name, group in groups.items():
            print("| " + " | ".join(map(str, table_row(name, group))) + " |")
        out.append({"bag": str(bag), "trials": [asdict(t) for t in trials]})
    if args.json:
        args.json.write_text(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
