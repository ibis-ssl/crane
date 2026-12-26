#!/usr/bin/env python3
"""走行制御ベンチ（motion_bench.yaml）の rosbag を評価し、条件間を比較する。

使い方:
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  measure_motion_bench.py --kind straight_y --label base BAG [BAG ...] [--robot-id 8]
  measure_motion_bench.py --kind corner --label base BAG... --label tuned BAG...
  （--label NAME の後ろに、その条件の BAG を並べる）
  measure_motion_bench.py --selftest

kind:
  straight_y / straight_x : 停止往復。レグごとに 5 cm 収束時間・行き過ぎ・停止誤差を出す。
  corner                  : 迂回あり停止往復。上に加えて折れ線（A→角→B）からの最大逸脱。
                            停止往復ではどれも、下の「停止直前の指標」も出す。
  figure8                 : 8の字。measure_figure_eight.py のローブ指標（所要時間・横ずれ）。

`--label` は以降の BAG に付く条件名で、複数回指定して条件を並べて比較する。

停止直前の指標:
  10cm→停止     : 目標の 10 cm 以内に入ってから、最後に静止するまでの時間
  低速の時間     : 最大速度の後、静止するまでに 0.3 m/s 未満で動いていた時間
  再発進         : 5 cm 以内で CM4 が到達（AT_TARGET）から制御（OK）へ戻った回数
  指令の戻り     : 最大速度の後、静止するまでに CM4 の速度指令が増えた量の合計（減速だけなら 0）
  車輪の脈動     : 減速中の車輪の回転数から滑らかな変化を除いた残りの、平均の回転数に対する比

実測の位置・速度は /world_model（Tracker 出力）、診断は /cm4_diagnostics、電圧は /robot_feedback。
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from dataclasses import asdict, dataclass
from itertools import pairwise
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import measure_figure_eight as fe
from bag_loader import RunData as Bag
from bag_loader import load_run

# 停止往復の端点（motion_bench.yaml と同じ値。--selftest 以外では yaml から読む）
BENCH_YAML = (
    Path(__file__).resolve().parents[1] / "crane_sessions/config/motion_bench.yaml"
)
SCENARIO = {
    "straight_y": "bench_straight_y",
    "straight_x": "bench_straight_x",
    "corner": "bench_corner",
    "figure8": "bench_figure8",
    "figure8_hd": "bench_figure8_hd",
}
# 迂回の角（A→B の直線が膨張したペナルティエリア x>0.745, |y|<0.4 を横切るときの頂点）
CORNER_VERTEX = (0.74, 0.40)

STILL_SPEED = 0.08  # [m/s] これ未満が続けば静止
STILL_HOLD_S = 0.4  # [s]
AT_POINT_M = 0.20  # [m] 端点とみなす距離
SETTLE_M = 0.05  # [m] 収束半径
NEAR_M = 0.10  # [m] 停止直前とみなす距離
DEPART_S = 0.3  # [s] 区間の終わりのうち、次の出発の指令・動きが混ざりうる長さ
REST_M = 0.005  # [m] 最後の位置からこれ以内なら静止
SLOW_SPEED = 0.3  # [m/s]
REASON_OK, REASON_AT_TARGET = 0, 1
RIPPLE_HZ = 125.0  # 帰還の周期に合わせた再標本化
RIPPLE_MAX_GAP_S = 0.05  # [s] 帰還がこれより長く途切れた窓は使わない
RIPPLE_WINDOW = 48  # 約 0.38 s。滑らかな減速は 4 次式で表せる長さ
SAFE_STOP_REASONS = {2, 3, 4, 5, 6, 7}  # AT_TARGET(1) と OK(0) 以外


@dataclass
class Leg:
    bag: str
    label: str
    index: int
    goal: int  # 目標の端点番号。往復の向きを分けるのに使う
    settle_time_s: float  # 出発から 5 cm 収束まで
    overshoot_m: float
    final_error_m: float
    peak_speed_mps: float
    path_dev_max_m: float | None  # corner のみ
    near_to_rest_s: float | None  # 10 cm 以内に入ってから静止まで（入らなければ None）
    slow_time_s: float  # 静止までに 0.3 m/s 未満で動いた時間
    restarts: int | None  # 5 cm 以内での到達 → 再発進
    cmd_rise_mps: float | None  # 減速中に指令が増えた量の合計
    wheel_ripple: float | None  # 減速中の車輪の回転数の脈動（平均に対する比）


def load_endpoints(kind: str, yaml_path: Path = BENCH_YAML) -> np.ndarray:
    import yaml

    d = yaml.safe_load(yaml_path.read_text())
    wps = d["scenarios"][SCENARIO[kind]]["waypoints"]
    # position は [x, y] でも [x, y, theta] でもよい。端点は x, y だけ使う
    return np.array([w["position"][:2] for w in wps], dtype=float)


def stationary_intervals(t: np.ndarray, speed: np.ndarray) -> list[tuple[int, int]]:
    """速度が STILL_SPEED 未満で STILL_HOLD_S 以上続く区間のインデックス範囲 [i0, i1]。"""
    out, i, n = [], 0, len(t)
    while i < n:
        if speed[i] < STILL_SPEED:
            j = i
            while j + 1 < n and speed[j + 1] < STILL_SPEED:
                j += 1
            if t[j] - t[i] >= STILL_HOLD_S:
                out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out


def wheel_ripple(wheels: np.ndarray, t0: float, t1: float) -> float | None:
    """[t0, t1] の車輪の回転数から 4 次式を除いた残りの RMS を、平均の回転数で割る（窓ごとの中央値）。"""
    grid = np.arange(t0, t1, 1.0 / RIPPLE_HZ)
    if len(grid) < RIPPLE_WINDOW:
        return None
    w = np.array([np.interp(grid, wheels[:, 0], wheels[:, i]) for i in range(1, 5)])
    x = np.linspace(-1.0, 1.0, RIPPLE_WINDOW)
    out = []
    for i in range(0, len(grid) - RIPPLE_WINDOW + 1, RIPPLE_WINDOW // 4):
        s = w[:, i : i + RIPPLE_WINDOW]
        # 帰還のない時間を補間した値で脈動を測らないように、前後 1 点を含めて途切れを調べる
        a = np.searchsorted(wheels[:, 0], grid[i], side="right") - 1
        z = np.searchsorted(wheels[:, 0], grid[i + RIPPLE_WINDOW - 1])
        if a < 0 or z >= len(wheels):
            continue
        if np.max(np.diff(wheels[a : z + 1, 0])) > RIPPLE_MAX_GAP_S:
            continue
        mean = float(np.abs(s).mean())
        if mean < 0.5:  # ほぼ止まっている窓は比が発散する
            continue
        fit = np.polynomial.polynomial.polyfit(x, s.T, 4)
        out.append(float((s - np.polynomial.polynomial.polyval(x, fit)).std()) / mean)
    return statistics.median(out) if out else None


def approach_metrics(b: Bag, seg: slice, goal: np.ndarray) -> dict:
    """1 レグの停止直前の指標。seg は次の出発の直前まで（到着後の再発進と、その後の静止を含む）。"""
    t, p = b.t[seg], b.xy[seg]
    speed = np.linalg.norm(b.v[seg], axis=1)
    d = np.linalg.norm(p - goal, axis=1)
    peak = int(np.argmax(speed))
    # 区間の終わりは次の出発の動き出しを含みうるので、静止の判定から除く
    calm = t <= t[-1] - DEPART_S
    rest_pos = np.median(p[calm & (t >= t[-1] - DEPART_S - 0.3)], axis=0)
    away = np.nonzero(calm & (np.linalg.norm(p - rest_pos, axis=1) > REST_M))[0]
    rest = min(int(away[-1]) + 1, len(t) - 1) if len(away) else 0
    near = np.nonzero(d[peak:] <= NEAR_M)[0]
    slow = (speed[peak + 1 : rest + 1] < SLOW_SPEED) if rest > peak else np.zeros(0)
    out: dict = {
        "near_to_rest_s": float(max(0.0, t[rest] - t[peak + int(near[0])]))
        if len(near)
        else None,
        "slow_time_s": float(np.sum(np.diff(t[peak : rest + 1])[slow > 0]))
        if len(slow)
        else 0.0,
        "restarts": None,
        "cmd_rise_mps": None,
        "wheel_ripple": None,
    }
    lo, hi = b.t0_abs + t[peak], b.t0_abs + t[rest]
    if b.diag:
        end = b.t0_abs + t[-1] - DEPART_S
        rs = [(ts - b.t0_abs, r) for ts, r in b.diag if lo <= ts <= end]
        out["restarts"] = sum(
            1
            for (_, x), (ts, y) in pairwise(rs)
            if (x, y) == (REASON_AT_TARGET, REASON_OK)
            and np.interp(ts, t, d) <= SETTLE_M
        )
    if b.cmd is not None:
        c = b.cmd[(b.cmd[:, 0] >= lo) & (b.cmd[:, 0] <= hi), 1]
        out["cmd_rise_mps"] = float(np.sum(np.clip(np.diff(c), 0.0, None)))
    if b.wheels is not None:
        out["wheel_ripple"] = wheel_ripple(b.wheels, lo, hi)
    return out


def analyze_legs(
    b: Bag, ends: np.ndarray, kind: str, label: str, bag_name: str
) -> list[Leg]:
    speed = np.linalg.norm(b.v, axis=1)
    stops = []  # (終了インデックス=出発, 端点番号, 端点からの距離)
    for i0, i1 in stationary_intervals(b.t, speed):
        p = b.xy[i0 : i1 + 1].mean(axis=0)
        d = np.linalg.norm(ends - p, axis=1)
        k = int(np.argmin(d))
        if d[k] <= AT_POINT_M:
            stops.append((i1, k, float(d[k])))
    # 同じ端点で静止区間が分かれることがある（停止中の揺れなど）。1 回の滞在にまとめ、
    # レグは「最後に止まっていた時刻」から「次の端点で最初に止まった区間の終わり」までとする
    # ただし端点から離れた所での静止は、出発後の一時停止なので滞在に含めない
    visits: list[
        tuple[int, int, int]
    ] = []  # (最初の区間の終わり, 最後の区間の終わり, 端点)
    dist = 0.0
    for i, k, d_k in stops:
        if not visits or visits[-1][2] != k:
            visits.append((i, i, k))
            dist = d_k
        elif d_k <= dist + SETTLE_M:
            visits[-1] = (visits[-1][0], i, k)
            dist = min(dist, d_k)
    legs: list[Leg] = []
    poly = None
    if kind == "corner":
        poly = np.array([ends[0], CORNER_VERTEX, ends[1]])
    for n, ((_, i_dep, _), (i_end, i_last, k_goal)) in enumerate(pairwise(visits)):
        goal = ends[k_goal]
        seg = slice(i_dep, i_end + 1)
        t, p = b.t[seg], b.xy[seg]
        d = np.linalg.norm(p - goal, axis=1)
        out_idx = np.nonzero(d > SETTLE_M)[0]
        settle = float(t[out_idx[-1]] - t[0]) if len(out_idx) else 0.0
        # 行き過ぎ: 到達方向（出発点→目標、corner は角→目標）に沿って目標を越えた量
        ref = np.array(CORNER_VERTEX) if kind == "corner" else b.xy[i_dep]
        u = goal - ref
        u = u / (np.linalg.norm(u) or 1.0)
        over = float(max(0.0, np.max((p - goal) @ u)))
        tail = d[t >= t[-1] - 0.3]
        legs.append(
            Leg(
                bag_name,
                label,
                n,
                k_goal,
                settle,
                over,
                float(np.median(tail)),
                float(np.max(speed[seg])),
                float(np.max(fe.dist_to_polyline(p, poly, closed=False)))
                if poly is not None
                else None,
                **approach_metrics(b, slice(i_dep, i_last + 1), goal),
            )
        )
    return legs


def _stat(xs: list[float]) -> str:
    xs = [x for x in xs if x is not None]
    if not xs:
        return "—"
    sd = statistics.pstdev(xs) if len(xs) > 1 else 0.0
    return f"{statistics.mean(xs):.3f}±{sd:.3f} (med {statistics.median(xs):.3f}, n={len(xs)})"


def summarize_legs(rows: list[Leg], bags: dict[str, list[Bag]]) -> str:
    labels = list(dict.fromkeys(r.label for r in rows))
    cols = [
        ("settle_time_s", "5cm収束時間[s]"),
        ("overshoot_m", "行き過ぎ[m]"),
        ("final_error_m", "停止誤差[m]"),
        ("peak_speed_mps", "最大速度[m/s]"),
        ("path_dev_max_m", "経路逸脱最大[m]"),
        ("near_to_rest_s", "10cm→停止[s]"),
        ("slow_time_s", "低速の時間[s]"),
        ("restarts", "再発進[回]"),
        ("cmd_rise_mps", "指令の戻り[m/s]"),
        ("wheel_ripple", "車輪の脈動[比]"),
    ]
    out = []
    for lab in labels:
        rs = [r for r in rows if r.label == lab]
        out.append(f"## {lab}")
        for f, name in cols:
            out.append(f"- {name}: {_stat([getattr(r, f) for r in rs])}")
        # 往復の向きで応答が違うと、全レグの中央値は片方に偏る。最大値も中央値では見えない
        for goal in sorted({r.goal for r in rs}):
            gs = [r for r in rs if r.goal == goal]
            settle = [r.settle_time_s for r in gs]
            over = [r.overshoot_m for r in gs]
            out.append(
                f"- 端点{goal}行き (n={len(gs)}): "
                f"5cm収束 med {statistics.median(settle):.3f} / 最大 {max(settle):.3f} s、"
                f"行き過ぎ med {statistics.median(over):.3f} / 最大 {max(over):.3f} m、"
                f"10cm→停止 {_stat([r.near_to_rest_s for r in gs])} s"
            )
        out.append(diag_summary(bags[lab]))
    return "\n".join(out)


def stops_in_motion(b: Bag) -> int:
    """最初に動き出してから最後に動き終わるまでの間にある安全停止フレーム数。"""
    speed = np.linalg.norm(b.v, axis=1)
    moving = np.nonzero(speed > 0.3)[0]
    if len(moving) == 0:
        return 0
    lo, hi = b.t0_abs + b.t[moving[0]], b.t0_abs + b.t[moving[-1]]
    return sum(1 for ts, r in b.diag if lo <= ts <= hi and r in SAFE_STOP_REASONS)


def diag_summary(bs: list[Bag]) -> str:
    stops = sum(stops_in_motion(b) for b in bs)
    rej = sum(b.path_rejected for b in bs)
    act = statistics.mean(b.flags_path_active for b in bs)
    pr = statistics.mean(b.path_ratio for b in bs)
    vs = [b.voltage_mean for b in bs if b.voltage_mean is not None]
    vmin = [b.voltage_min for b in bs if b.voltage_min is not None]
    dirty = any(b.build_dirty for b in bs)
    volt = f"{statistics.mean(vs):.2f}V（最低 {min(vmin):.2f}V）" if vs else "—"
    return (
        f"- 診断: 走行中の安全停止{stops}フレーム / path_active {act:.2f} / path_valid {pr:.2f} / "
        f"PathRejected {rej}フレーム / 電圧 {volt} / BUILD_DIRTY {'あり' if dirty else 'なし'}"
    )


def figure8_rows(
    b: Bag,
    label: str,
    bag_name: str,
    kind: str = "figure8",
    yaml_path: Path = BENCH_YAML,
) -> list[dict]:
    verts = fe.load_vertices(yaml_path, SCENARIO[kind])
    s = fe.Series(b.t, b.xy, b.v, np.zeros_like(b.v), b.path_ratio)
    lobes = fe.split_lobes(s, verts)[1:]
    rows = []
    for k, (i0, i1) in enumerate(lobes):
        m = fe.lobe_metrics(s, verts, i0, i1, bag_name, label, k)
        rows.append(asdict(m))
    return rows


def summarize_f8(rows: list[dict], bags: dict[str, list[Bag]]) -> str:
    out = []
    for lab in list(dict.fromkeys(r["condition"] for r in rows)):
        rs = [r for r in rows if r["condition"] == lab]
        out.append(f"## {lab}")
        for f, name in [
            ("duration_s", "ローブ時間[s]"),
            ("xtrack_rms_m", "横ずれRMS[m]"),
            ("xtrack_max_m", "横ずれ最大[m]"),
            ("speed_max_mps", "最大速度[m/s]"),
            ("corner_dev_max_m", "角逸脱最大[m]"),
        ]:
            out.append(f"- {name}: {_stat([r[f] for r in rs])}")
        out.append(diag_summary(bags[lab]))
    return "\n".join(out)


def selftest() -> None:
    # 合成: A(0,0)→B(1,0) の停止往復。B で 3cm 行き過ぎて戻る。
    t = np.arange(0, 12, 0.02)
    x = np.zeros_like(t)
    for i, ti in enumerate(t):
        if ti < 1:
            x[i] = 0
        elif ti < 3:
            x[i] = 1.03 * (1 - math.cos(math.pi * (ti - 1) / 2)) / 2
        elif ti < 3.4:
            x[i] = 1.03 - 0.03 * (ti - 3) / 0.4
        elif ti < 5:
            x[i] = 1.0
        elif ti < 7:
            x[i] = 1.0 - (1 - math.cos(math.pi * (ti - 5) / 2)) / 2
        else:
            x[i] = 0
    xy = np.stack([x, np.zeros_like(x)], axis=1)
    v = np.gradient(xy, t, axis=0)
    b = Bag(t, xy, v, 1.0)
    ends = np.array([[0.0, 0.0], [1.0, 0.0]])
    legs = analyze_legs(b, ends, "straight_y", "t", "synthetic")
    assert len(legs) >= 2, legs
    first = legs[0]
    assert abs(first.overshoot_m - 0.03) < 0.005, first
    assert 1.4 < first.settle_time_s < 1.8, first
    assert first.final_error_m < 0.005, first
    assert (
        abs(fe.dist_to_polyline(np.array([[0.5, 0.2]]), ends, closed=False)[0] - 0.2)
        < 1e-9
    )
    # B の停止中に一瞬だけ揺れて静止区間が 2 つに分かれても、次のレグは最後に止まっていた時刻から数える
    xy2, v2 = xy.copy(), v.copy()
    v2[(t >= 4.0) & (t < 4.1), 0] = 0.2
    split = analyze_legs(Bag(t, xy2, v2, 1.0), ends, "straight_y", "t", "split")
    assert len(split) == len(legs), split
    assert abs(split[1].settle_time_s - legs[1].settle_time_s) < 0.05, (split, legs)
    # 出発後に端点の近く（20 cm 以内）で一時停止しても、出発時刻は変わらない
    paused = np.interp(t, [0, 1, 1.4, 2.4, 4, 12], [0, 0, 0.15, 0.15, 1.0, 1.0])
    xy3 = np.stack([paused, np.zeros_like(paused)], axis=1)
    pause_legs = analyze_legs(
        Bag(t, xy3, np.gradient(xy3, t, axis=0), 1.0), ends, "straight_y", "t", "pause"
    )
    assert len(pause_legs) == 1, pause_legs
    assert 2.7 < pause_legs[0].settle_time_s < 3.0, pause_legs
    # waypoint の position が [x, y, theta]（3 要素）でも端点は x, y だけを使う
    import tempfile

    with tempfile.TemporaryDirectory() as d:
        y = Path(d) / "bench.yaml"
        y.write_text(
            "scenarios:\n  bench_straight_x:\n    waypoints:\n"
            "      - position: [0.0, 0.0, 1.57]\n      - position: [1.0, 0.0, 1.57]\n"
        )
        ends3 = load_endpoints("straight_x", y)
        assert ends3.shape == (2, 2), ends3.shape
        legs3 = analyze_legs(b, ends3, "straight_x", "t3", "synthetic")
        assert [asdict(x) | {"label": ""} for x in legs3] == [
            asdict(x) | {"label": ""} for x in legs
        ]
    selftest_approach()
    print("selftest OK")


def selftest_approach() -> None:
    """停止直前の指標を、答えの分かる動きで確かめる。"""
    # 1 m/s で 0.8 m 進み、残り 0.2 m を 0.2 m/s で 1 秒かけて進んで止まる
    t = np.arange(0, 6, 0.01)
    # 最後の 0.15 秒は次の出発で、7 mm 動く（速度が静止のしきい値より低いので、区間に含まれる）
    x = np.interp(t, [0, 1, 1.8, 2.8, 5.85, 6], [0, 0, 0.8, 1.0, 1.0, 0.993])
    xy = np.stack([x, np.zeros_like(x)], axis=1)
    v = np.gradient(xy, t, axis=0)
    ends = np.array([[0.0, 0.0], [1.0, 0.0]])
    # 指令は 0.5 → 0.1 → 0.3 → 0 と 1 回戻る。停止の前後で到達と再発進を 1 回はさむ
    cmd = np.array([(1.9, 0.5), (2.2, 0.1), (2.4, 0.3), (2.7, 0.0), (5.9, 2.0)])
    diag = [(2.6, 0), (3.0, 1), (3.1, 0), (3.2, 1), (5.9, 0)]
    tw = np.arange(0, 6, 1 / 125)
    base = np.interp(tw, t, v[:, 0]) * 5
    clean = np.stack([tw, base, base, base, base], axis=1)
    b = Bag(t, xy, v, 1.0, diag=diag, cmd=cmd, wheels=clean)
    leg = analyze_legs(b, ends, "straight_y", "t", "approach")[0]
    assert abs(leg.near_to_rest_s - 0.475) < 0.03, leg
    assert abs(leg.slow_time_s - 0.975) < 0.03, leg
    assert leg.restarts == 1, leg  # 5.9 s は次の出発なので数えない
    assert abs(leg.cmd_rise_mps - 0.2) < 1e-6, leg
    # 目標の 15 cm 手前で止まったレグは、10 cm に入っていないので None
    short = Bag(t, xy * [0.85, 1.0], v * 0.85, 1.0)
    leg = analyze_legs(short, ends, "straight_y", "t", "short")[0]
    assert leg.near_to_rest_s is None, leg
    # 0.5 秒止まってから 2 cm 動き直して止まる: 最後の静止までを測り、動き直しも数える
    x2 = np.interp(
        t, [0, 1, 1.8, 2.7, 3.2, 3.3, 5.85, 6], [0, 0, 0.8, 0.98, 0.98, 1, 1, 0.993]
    )
    xy2 = np.stack([x2, np.zeros_like(x2)], axis=1)
    diag2 = [(2.8, 1), (3.2, 0), (3.4, 1), (5.9, 0)]
    again = Bag(t, xy2, np.gradient(xy2, t, axis=0), 1.0, diag=diag2)
    leg = analyze_legs(again, ends, "straight_y", "t", "again")[0]
    assert leg.near_to_rest_s > 0.9 and leg.restarts == 1, leg
    # 一定の減速に 15 Hz、平均の 5 % の正弦波を足すと、比は 0.05/√2
    ramp = np.linspace(10, 5, 125)
    tr = np.arange(125) / 125
    wave = ramp + 7.5 * 0.05 * np.sin(2 * math.pi * 15 * tr)
    smooth = wheel_ripple(np.stack([tr] + [ramp] * 4, axis=1), 0, 1)
    rough = wheel_ripple(np.stack([tr] + [wave] * 4, axis=1), 0, 1)
    assert smooth < 1e-6, smooth
    assert abs(rough - 0.05 / math.sqrt(2)) < 0.005, rough
    # 帰還が途中で途切れた窓と、帰還の範囲外の窓は使わない
    gap = np.stack([tr] + [wave] * 4, axis=1)[(tr < 0.1) | (tr > 0.9)]
    assert wheel_ripple(gap, 0, 1) is None
    assert wheel_ripple(np.stack([tr] + [wave] * 4, axis=1), 2, 3) is None


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--kind", choices=list(SCENARIO))
    ap.add_argument("--robot-id", type=int, default=8)
    ap.add_argument("--json", type=Path)
    ap.add_argument(
        "--yaml",
        type=Path,
        default=BENCH_YAML,
        help="端点を読むベンチ設定（既定は motion_bench.yaml）",
    )
    ap.add_argument(
        "--label",
        action="append",
        nargs="+",
        metavar=("NAME", "BAG"),
        help="条件名と、その条件の BAG（複数可）。繰り返して条件を並べる",
    )
    args = ap.parse_args()
    if args.selftest:
        selftest()
        return
    if not args.kind or not args.label:
        ap.error("--kind と --label NAME BAG... が必要")
    groups = [(g[0], Path(p)) for g in args.label for p in g[1:]]
    if not groups:
        ap.error("BAG がありません")
    is_f8 = args.kind in ("figure8", "figure8_hd")
    ends = load_endpoints(args.kind, args.yaml) if not is_f8 else None
    bags: dict[str, list[Bag]] = {}
    legs: list[Leg] = []
    f8: list[dict] = []
    for lab, p in groups:
        b = load_run(p, args.robot_id)
        bags.setdefault(lab, []).append(b)
        if is_f8:
            f8 += figure8_rows(b, lab, p.name, args.kind, args.yaml)
        else:
            ls = analyze_legs(b, ends, args.kind, lab, p.name)
            print(f"{p.name}: {lab} レグ数={len(ls)}", file=sys.stderr)
            legs += ls
    if is_f8:
        print(summarize_f8(f8, bags))
        data = f8
    else:
        print(summarize_legs(legs, bags))
        data = [asdict(r) for r in legs]
    if args.json:
        args.json.write_text(json.dumps(data, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
