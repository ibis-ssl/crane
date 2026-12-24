#!/usr/bin/env python3
"""仮想ボールへの回り込み試験（kick_bench）の bag を集計する。

使い方: measure_kick_bench.py <bag>... [--robot-id 8] [--json 出力先] [--trials]

スキル自身の判定は使わず、同じ /world_model に載っている機体とボールから
「蹴れる状態」になるまでの時間を求める。接触は、蹴れる状態になる前に
機体の外形とボールが重なったことを指す。CM4 が安全停止した試行は集計から外す。
"""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

ROBOT_RADIUS = 0.09
KICKER_DISTANCE = 0.09  # RobotInfo::getDribblerDistance と同じ
BALL_RADIUS = 0.0215

# 蹴れる状態の条件
MAX_LATERAL_M = 0.02
MAX_GAP_M = 0.03
MIN_GAP_M = -0.02  # 押し込みすぎ（ボールを通り抜けた）を除く
MAX_HEADING_DEG = 5.0
MAX_LATERAL_SPEED = 0.2
MAX_CLOSING_SPEED = 0.5
HOLD_SEC = 0.05

CONTACT_DEPTH_M = 0.005  # 位置の雑音による見かけの重なりは数えない
CM4_NORMAL_REASONS = (0, 1)  # Tracking, AtTarget


@dataclass
class Trial:
    index: int
    label: str
    result: str  # KICKABLE / TIMEOUT / 中止の理由
    time_s: float | None
    contact_mm: float  # 蹴れる状態になる前の最大の重なり
    lateral_mm: float | None
    heading_deg: float | None
    max_radius_m: float  # ボールから最も離れた距離
    clamped: int
    safety_stops: int


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def outline_distance(rel_body: np.ndarray) -> np.ndarray:
    """機体座標のボール中心から、前面が平らな円形の外形までの距離（内側は負）。"""
    x, y = rel_body[:, 0], rel_body[:, 1]
    # 前面は x = KICKER_DISTANCE の平面。円の半径と同じなので、外形は円で近似できる
    return np.hypot(x, y) - ROBOT_RADIUS


def evaluate(
    t: np.ndarray,
    robot: np.ndarray,
    robot_v: np.ndarray,
    ball: np.ndarray,
    ball_v: np.ndarray,
    kick_angle: float,
) -> dict:
    """1 試行の軌跡を評価する。robot は (N,3) の x, y, theta。"""
    rel = ball - robot[:, :2]
    c, s = np.cos(kick_angle), np.sin(kick_angle)
    along = rel @ np.array([c, s])
    lateral = rel @ np.array([-s, c])
    gap = along - KICKER_DISTANCE - BALL_RADIUS
    heading = wrap(robot[:, 2] - kick_angle)
    rel_v = robot_v - ball_v
    ok = (
        (np.abs(lateral) <= MAX_LATERAL_M)
        & (gap <= MAX_GAP_M)
        & (gap >= MIN_GAP_M)
        & (np.abs(heading) <= np.radians(MAX_HEADING_DEG))
        & (np.abs(rel_v @ np.array([-s, c])) <= MAX_LATERAL_SPEED)
        & (np.abs(rel_v @ np.array([c, s])) <= MAX_CLOSING_SPEED)
    )
    start = None
    kick_at = None
    for i, good in enumerate(ok):
        if not good:
            start = None
        elif start is None:
            start = i
        if start is not None and t[i] - t[start] >= HOLD_SEC:
            kick_at = start
            break

    theta = robot[:, 2]
    body = np.column_stack(
        (
            rel[:, 0] * np.cos(theta) + rel[:, 1] * np.sin(theta),
            -rel[:, 0] * np.sin(theta) + rel[:, 1] * np.cos(theta),
        )
    )
    end = kick_at if kick_at is not None else len(t)
    before = slice(0, max(end, 1))
    depth = BALL_RADIUS - outline_distance(body[before])
    # 正面からの接触は蹴る直前の正常な動きなので、横と後ろの重なりだけを数える
    front = (np.abs(np.arctan2(body[before, 1], body[before, 0])) < np.radians(20)) & (
        np.abs(heading[before]) <= np.radians(2 * MAX_HEADING_DEG)
    )
    side_depth = np.where(front, 0.0, depth)
    return {
        "time_s": None if kick_at is None else float(t[kick_at] - t[0]),
        "contact_mm": float(max(0.0, side_depth.max()) * 1000),
        "lateral_mm": None if kick_at is None else float(abs(lateral[kick_at]) * 1000),
        "heading_deg": None
        if kick_at is None
        else float(abs(np.degrees(heading[kick_at]))),
        "max_radius_m": float(np.linalg.norm(rel[before], axis=1).max()),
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
    runs: dict[int, list[dict]] = defaultdict(list)
    events: dict[int, str] = {}
    for s in status:
        if s["event"]:
            events[s["trial"]] = s["event"]
        elif s["phase"] == "RUN":
            runs[s["trial"]].append(s)
    trials = []
    for index, event in sorted(events.items()):
        rows = runs.get(index, [])
        if len(rows) < 2:
            trials.append(Trial(index, "", event, None, 0, None, None, 0, 0, 0))
            continue
        t0, t1 = rows[0]["stamp"], rows[-1]["stamp"]
        w = world[(world[:, 0] >= t0) & (world[:, 0] <= t1) & (world[:, 10] > 0)]
        r = evaluate(
            w[:, 0], w[:, 1:4], w[:, 4:6], w[:, 6:8], w[:, 8:10], rows[0]["kick_angle"]
        )
        d = diag[(diag[:, 0] >= t0) & (diag[:, 0] <= t1)]
        stops = int((~np.isin(d[:, 1], CM4_NORMAL_REASONS)).sum())
        if r["time_s"] is not None:
            result = "KICKABLE"
        else:
            result = "TIMEOUT" if event == "DONE" else event
        trials.append(
            Trial(
                index,
                rows[0]["label"],
                result,
                clamped=rows[-1]["clamped"],
                safety_stops=stops,
                **r,
            )
        )
    return trials


def med(values) -> float:
    values = [v for v in values if v is not None]
    return float(np.median(values)) if values else float("nan")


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
        names = sorted({s["scenario"] for s in status if s["scenario"]})
        trials = split_trials(world, status, diag)
        volt = f"{np.mean(volts):.1f} V (最低 {np.min(volts):.1f})" if volts else "不明"
        print(f"\n## {bag.name} {','.join(names)} 電圧 {volt}")
        if kicks:
            print(f"!! キックかドリブルの指令が {kicks} 件あります")
        if foreign:
            print(f"!! 位置指令以外の指令が {foreign} 件混ざっています")
        groups: dict[str, list[Trial]] = defaultdict(list)
        for tr in trials:
            groups[tr.label].append(tr)
            if args.trials:
                print(asdict(tr))
        print(
            "| 条件 | 成功 | 時間 中央値 [最小, 最大] s | 接触 | 重なり最大 mm | 横ずれ mm | 向き deg | 最大距離 m | 除外 |"
        )
        print("|---|---|---|---|---|---|---|---|---|")
        for label, all_trials in groups.items():
            used = [tr for tr in all_trials if tr.safety_stops == 0]
            times = [tr.time_s for tr in used if tr.time_s is not None]
            span = (
                f"{med(times):.2f} [{min(times):.2f}, {max(times):.2f}]"
                if times
                else "-"
            )
            contacts = sum(tr.contact_mm > CONTACT_DEPTH_M * 1000 for tr in used)
            worst = max((tr.contact_mm for tr in used), default=0.0)
            print(
                f"| {label} | {len(times)}/{len(used)} | {span} | {contacts} | {worst:.0f} "
                f"| {med(tr.lateral_mm for tr in used):.0f} | {med(tr.heading_deg for tr in used):.1f} "
                f"| {max((tr.max_radius_m for tr in used), default=0):.2f} | {len(all_trials) - len(used)} |"
            )
        out.append(
            {"bag": str(bag), "scenario": names, "trials": [asdict(t) for t in trials]}
        )
    if args.json:
        args.json.write_text(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
