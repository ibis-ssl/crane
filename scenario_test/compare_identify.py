#!/usr/bin/env python3
"""同定走行（identify_brake.py）の bag を、実機とシミュレータで並べて比べる。

試行の区切りと条件は、bag の速度指令（/sent_robot_commands の mode 3）から求めるので、
identify_brake.py の試行 JSON が残っていない bag でも使える。

使い方: compare_identify.py --real BAG... --sim BAG...
"""

from __future__ import annotations

import argparse
import math
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from bag_loader import iter_messages, stamp_s

WINDOW = 2.6  # 指令の開始から見る時間 [s]
LOW, HIGH = 0.4, 1.2  # 加減速度を測る速度の範囲 [m/s]
DT = 0.002
DIRECTIONS = {
    0: "前", 45: "左前", 90: "左", 135: "左後",
    180: "後", 225: "右後", 270: "右", 315: "右前",
}  # fmt: skip


@dataclass
class Trial:
    direction: int  # 機体座標の進行方向 [deg]
    up: int  # 指令の加速度 [m/s^2]
    down: int  # 指令の減速度 [m/s^2]
    accel: float
    decel: float
    lag_up: float  # [ms]
    lag_down: float  # [ms]
    peak: float


def load(bag: Path, robot_id: int) -> tuple[np.ndarray, np.ndarray]:
    """(時刻, 向き, vx, vy) と、速度指令 (時刻, 大きさ, 方向) を返す。"""
    pose, command = [], []
    for topic, m in iter_messages(bag, ("/world_model", "/sent_robot_commands")):
        t = stamp_s(m.header.stamp)
        if topic == "/world_model":
            pose.extend(
                (t, r.pose.theta, r.velocity.x, r.velocity.y)
                for r in m.robot_info_ours
                if r.id == robot_id
            )
        else:
            for c in m.robot_commands:
                if c.robot_id == robot_id and c.polar_velocity_target_mode:
                    p = c.polar_velocity_target_mode[0]
                    r = 0.0 if c.stop_flag else p.target_velocity_r
                    command.append((t, r, p.target_velocity_theta))
    return np.array(pose), np.array(command)


def ramp_time(v: np.ndarray, rising: bool) -> float:
    """LOW と HIGH の間を通過する時間 [s]。通過しなければ NaN。"""
    peak = int(np.argmax(v))
    if rising:
        part = v[: peak + 1]
        first, last = np.flatnonzero(part >= LOW), np.flatnonzero(part >= HIGH)
    else:
        part = v[peak:]
        first, last = np.flatnonzero(part <= HIGH), np.flatnonzero(part <= LOW)
    if not len(first) or not len(last) or last[0] <= first[0]:
        return math.nan
    return (last[0] - first[0]) * DT


def best_lag(v: np.ndarray, reference: np.ndarray, lo: float, hi: float) -> float:
    """区間 [lo, hi) で、指令を何 ms ずらすと実速度に最も合うか。"""
    t = np.arange(len(v)) * DT
    window = (t >= lo) & (t < hi)
    lags = np.arange(0.0, 0.6, 0.01)
    errors = [
        np.mean((v[window] - np.interp(t[window] - lag, t, reference, left=0.0)) ** 2)
        for lag in lags
    ]
    return float(lags[int(np.argmin(errors))] * 1e3)


def trials(pose: np.ndarray, command: np.ndarray, v0: float) -> list[Trial]:
    result = []
    t = np.arange(int(WINDOW / DT)) * DT
    moving = command[:, 1] > 1e-3
    starts = np.flatnonzero(moving & ~np.r_[False, moving[:-1]])
    for i in starts:
        stops = np.flatnonzero(~moving[i:])
        j = i + (stops[0] if len(stops) else len(moving) - i)
        if abs(command[i:j, 1].max() / v0 - 1) > 0.03 or command[j - 1, 1] > 0.3:
            continue  # 位置合わせの移動か、途中で中止した試行
        t0 = command[i, 0]
        seen = pose[(pose[:, 0] > t0 - 0.1) & (pose[:, 0] < t0 + WINDOW)]
        if len(seen) < 60 or np.diff(seen[:, 0]).max() > 0.12:
            continue  # Vision の途切れ
        speed = np.hypot(seen[:, 2], seen[:, 3])
        v = np.interp(t, seen[:, 0] - t0, speed)
        if v[:25].max() > 0.25:
            continue  # 前の移動が止まりきっていない
        reference = np.interp(
            t, np.r_[command[i:j, 0] - t0, command[j - 1, 0] - t0 + DT],
            np.r_[command[i:j, 1], 0.0],
        )  # fmt: skip
        cruise = np.flatnonzero(reference > 0.97 * v0)
        brake_start = cruise[-1] * DT
        up = (
            0.8
            * v0
            / (np.argmax(reference > 0.9 * v0) - np.argmax(reference > 0.1 * v0))
            / DT
        )
        tail = reference[cruise[-1] :]
        down = 0.8 * v0 / (np.argmax(tail < 0.1 * v0) - np.argmax(tail < 0.9 * v0)) / DT
        body = math.degrees(command[i, 2] - seen[0, 1])
        result.append(
            Trial(
                int(round(body / 45) * 45 % 360),
                2 * round(up / 2),  # 指令は 4・6・8・10
                2 * round(down / 2),
                (HIGH - LOW) / ramp_time(v, rising=True),
                (HIGH - LOW) / ramp_time(v, rising=False),
                best_lag(v, reference, 0.0, brake_start + 0.1),
                best_lag(v, reference, brake_start, brake_start + v0 / down + 0.9),
                float(v.max()),
            )
        )
    return result


def mean_by(items: list[Trial], key, value) -> dict:
    groups = defaultdict(list)
    for x in items:
        groups[key(x)].append(value(x))
    return {k: float(np.nanmean(v)) for k, v in groups.items()}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--real", type=Path, nargs="+", required=True)
    ap.add_argument("--sim", type=Path, nargs="+", required=True)
    ap.add_argument("--robot-id", type=int, default=8)
    ap.add_argument(
        "--v0", type=float, default=2.0, help="identify_brake.py の --v0 [m/s]"
    )
    ap.add_argument("--tolerance", type=float, default=0.2, help="加減速度の許容差")
    ap.add_argument("--lag-tolerance-ms", type=float, default=40.0)
    args = ap.parse_args()
    real, sim = (
        [x for b in bags for x in trials(*load(b, args.robot_id), args.v0)]
        for bags in (args.real, args.sim)
    )
    print(f"試行数: 実機 {len(real)}、sim {len(sim)}\n")
    if not real or not sim:
        sys.exit(
            f"error: 巡航速度 {args.v0} m/s の試行が見つかりません。identify_brake.py の --v0 と合わせてください"
        )
    rows = [
        (
            "加速",
            lambda x: x.down == 4,
            lambda x: (x.direction, x.up),
            lambda x: x.accel,
        ),
        (
            "減速",
            lambda x: x.up == 4,
            lambda x: (x.direction, x.down),
            lambda x: x.decel,
        ),
    ]
    for name, use, key, value in rows:
        a = mean_by([x for x in real if use(x)], key, value)
        b = mean_by([x for x in sim if use(x)], key, value)
        limits = sorted({k[1] for k in a})
        print(f"| {name} [m/s²] | " + " | ".join(f"指令{x}" for x in limits) + " |")
        print("|---" * (len(limits) + 1) + "|")
        ok = total = 0
        for d, label in DIRECTIONS.items():
            cells = []
            for x in limits:
                r, s = a.get((d, x), math.nan), b.get((d, x), math.nan)
                good = abs(s / r - 1) <= args.tolerance
                ok += good
                total += 1
                cells.append(f"{r:.1f} → {s:.1f}{'' if good else ' ✗'}")
            print(f"| {label} | " + " | ".join(cells) + " |")
        print(f"許容差 ±{args.tolerance:.0%} に入った数: {ok}/{total}\n")
    print(
        "| 方向 | 加速の遅れ [ms] | 制動の遅れ [ms] | 最高速度 [m/s] |\n|---|---|---|---|"
    )
    for d, label in DIRECTIONS.items():
        cells = []
        for field, limit in (
            ("lag_up", args.lag_tolerance_ms),
            ("lag_down", args.lag_tolerance_ms),
            ("peak", 0.2),
        ):
            r, s = (
                float(
                    np.mean(
                        [getattr(x, field) for x in items if x.direction == d]
                        or [math.nan]
                    )
                )
                for items in (real, sim)
            )
            f = ".2f" if field == "peak" else ".0f"
            cells.append(f"{r:{f}} → {s:{f}}{'' if abs(s - r) <= limit else ' ✗'}")
        print(f"| {label} | " + " | ".join(cells) + " |")


if __name__ == "__main__":
    main()
