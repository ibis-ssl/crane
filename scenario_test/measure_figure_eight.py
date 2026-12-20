#!/usr/bin/env python3
"""TestPlanner の figure_eight 走行を rosbag から評価し、軌道追従と点追従を比較する。

使い方:
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  measure_figure_eight.py BAG [BAG ...] [--robot-id 8] [--json out.json] [--plot out.png]
  measure_figure_eight.py --selftest

条件（軌道追従 / 点追従）は /sent_robot_commands の path_valid の割合から自動判定する。
走行区間は、原点頂点（頂点 0 と 4）の通過で区切った「ローブ」（半周）単位で評価する。
指標は world_model の自機位置・速度・加速度から算出する（指令値ではなく実測）。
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

DEFAULT_YAML = (
    Path(__file__).resolve().parents[1] / "crane_sessions/config/test_planner.yaml"
)
ORIGIN_RADIUS = 0.15  # 原点通過とみなす半径 [m]（yaml の arrival_radius と同じ）
CORNER_ZONE = 0.25  # 頂点付近とみなす半径 [m]
REVERSAL_ANGLE_DEG = 90.0
MIN_SPEED_FOR_DIRECTION = 0.3  # 方向反転の判定に使う最低速度 [m/s]
LOBE_TIMEOUT_S = 20.0  # 1 ローブがこれより長ければ走行中断として捨てる


def load_vertices(yaml_path: Path, scenario: str = "figure_eight") -> np.ndarray:
    import yaml

    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)
    wps = cfg["scenarios"][scenario]["waypoints"]
    return np.array([w["position"] for w in wps], dtype=float)


def dist_to_polyline(
    points: np.ndarray, verts: np.ndarray, closed: bool = True
) -> np.ndarray:
    """各点から折れ線への最短距離。points: (N,2)、verts: (M,2)。"""
    a = verts
    b = np.roll(verts, -1, axis=0) if closed else verts[1:]
    if not closed:
        a = verts[:-1]
    ab = b - a
    ab2 = np.maximum((ab**2).sum(axis=1), 1e-12)
    p = points[:, None, :]
    t = np.clip(((p - a[None]) * ab[None]).sum(axis=2) / ab2[None], 0.0, 1.0)
    proj = a[None] + t[:, :, None] * ab[None]
    return np.sqrt(((p - proj) ** 2).sum(axis=2)).min(axis=1)


@dataclass
class Series:
    t: np.ndarray  # [s] 先頭を 0
    xy: np.ndarray  # (N,2) 位置
    v: np.ndarray  # (N,2) 速度
    a: np.ndarray  # (N,2) 加速度
    path_ratio: float  # /sent_robot_commands で path_valid が立っている割合


@dataclass
class LobeMetrics:
    bag: str
    condition: str
    lobe: int
    duration_s: float
    xtrack_mean_m: float
    xtrack_rms_m: float
    xtrack_max_m: float
    speed_mean_mps: float
    speed_max_mps: float
    corner_miss_mean_m: float  # 非原点頂点への最近接距離（大きいほど内側を切る/膨らむ）
    corner_dev_max_m: float  # 頂点付近の経路からの最大逸脱
    reversals: int
    accel_rms: float
    jerk_rms: float


def read_series(bag_path: Path, robot_id: int) -> Series:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = (
        rosbag2_py.SequentialCompressionReader()
    )  # 圧縮 bag（message / file 方式）も読める
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for need in ("/world_model", "/sent_robot_commands"):
        if need not in types:
            raise SystemExit(f"{bag_path}: トピック {need} がありません")
    wm_t = get_message(types["/world_model"])
    rc_t = get_message(types["/sent_robot_commands"])

    ts, xy, v, a = [], [], [], []
    path_flags = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == "/world_model":
            m = deserialize_message(data, wm_t)
            for r in m.robot_info_ours:
                if r.id == robot_id:
                    ts.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
                    xy.append((r.pose.x, r.pose.y))
                    v.append((r.velocity.x, r.velocity.y))
                    a.append((r.acceleration.x, r.acceleration.y))
        elif topic == "/sent_robot_commands":
            m = deserialize_message(data, rc_t)
            for c in m.robot_commands:
                if c.robot_id == robot_id and len(c.position_target_mode) > 0:
                    path_flags.append(bool(c.position_target_mode[0].path_valid))
    if not ts:
        raise SystemExit(f"{bag_path}: robot_id={robot_id} の world_model がありません")
    t = np.array(ts)
    return Series(
        t - t[0],
        np.array(xy),
        np.array(v),
        np.array(a),
        float(np.mean(path_flags)) if path_flags else 0.0,
    )


def split_lobes(s: Series, verts: np.ndarray) -> list[tuple[int, int]]:
    """原点（頂点 0）への進入で区切ったサンプル範囲のリスト。"""
    origin = verts[0]
    inside = np.hypot(*(s.xy - origin).T) < ORIGIN_RADIUS
    entries = [i for i in range(1, len(inside)) if inside[i] and not inside[i - 1]]
    lobes = []
    for i0, i1 in pairwise(entries):
        if s.t[i1] - s.t[i0] <= LOBE_TIMEOUT_S:
            lobes.append((i0, i1))
    return lobes


def _smooth(x: np.ndarray, t: np.ndarray, window_s: float = 0.1) -> np.ndarray:
    n = max(1, round(window_s / max(float(np.median(np.diff(t))), 1e-3)))
    if n <= 1 or len(x) < n:
        return x
    k = np.ones(n) / n
    return np.stack(
        [np.convolve(x[:, i], k, mode="same") for i in range(x.shape[1])], axis=1
    )


def _derivative(x: np.ndarray, t: np.ndarray) -> np.ndarray:
    return np.gradient(x, t, axis=0)


def lobe_metrics(
    s: Series, verts: np.ndarray, i0: int, i1: int, bag: str, cond: str, idx: int
) -> LobeMetrics:
    sl = slice(i0, i1 + 1)
    t, xy, v = s.t[sl], s.xy[sl], s.v[sl]
    # world_model の acceleration は埋まっていないことがあるため、実測速度の差分から求める。
    # 速度を 0.1 秒の移動平均でならしてから微分する（ビジョンのノイズで加速度が膨らむのを抑える）
    a = _derivative(_smooth(v, t), t)
    xt = dist_to_polyline(xy, verts)
    speed = np.hypot(v[:, 0], v[:, 1])

    # 原点でない全頂点のうち、経路が実際に 0.4 m 以内を通った頂点だけを使う。
    non_origin = np.array([p for k, p in enumerate(verts) if k not in (0, 4)])
    miss = []
    for c in non_origin:
        d = np.hypot(*(xy - c).T)
        if d.min() < 0.4:
            miss.append(float(d.min()))
    near_corner = np.zeros(len(xy), bool)
    for c in non_origin:
        near_corner |= np.hypot(*(xy - c).T) < CORNER_ZONE
    corner_dev = float(xt[near_corner].max()) if near_corner.any() else 0.0

    # 方向反転: 0.1 秒間隔で速度方向が REVERSAL_ANGLE_DEG 以上変わった回数（十分な速度があるとき）
    reversals = 0
    step = max(1, round(0.1 / max(np.median(np.diff(t)), 1e-3)))
    for k in range(step, len(v)):
        v0, v1 = v[k - step], v[k]
        n0, n1 = np.hypot(*v0), np.hypot(*v1)
        if n0 > MIN_SPEED_FOR_DIRECTION and n1 > MIN_SPEED_FOR_DIRECTION:
            cosang = float(np.dot(v0, v1) / (n0 * n1))
            if (
                math.degrees(math.acos(max(-1.0, min(1.0, cosang))))
                >= REVERSAL_ANGLE_DEG
            ):
                reversals += 1

    a_norm = np.hypot(a[:, 0], a[:, 1])
    dt = np.diff(t)
    ok = dt > 1e-4
    jerk = (
        np.hypot(*np.diff(a, axis=0).T)[ok] / dt[ok] if ok.any() else np.array([0.0])
    )  # a は差分由来
    return LobeMetrics(
        bag=bag,
        condition=cond,
        lobe=idx,
        duration_s=float(t[-1] - t[0]),
        xtrack_mean_m=float(xt.mean()),
        xtrack_rms_m=float(np.sqrt((xt**2).mean())),
        xtrack_max_m=float(xt.max()),
        speed_mean_mps=float(speed.mean()),
        speed_max_mps=float(speed.max()),
        corner_miss_mean_m=float(np.mean(miss)) if miss else float("nan"),
        corner_dev_max_m=corner_dev,
        reversals=reversals,
        accel_rms=float(np.sqrt((a_norm**2).mean())),
        jerk_rms=float(np.sqrt((jerk**2).mean())),
    )


def classify(path_ratio: float) -> str:
    return "path(軌道追従)" if path_ratio > 0.5 else "point(点追従)"


def analyze(
    bag: Path, robot_id: int, verts: np.ndarray, skip_first: int = 1
) -> list[LobeMetrics]:
    s = read_series(bag, robot_id)
    cond = classify(s.path_ratio)
    lobes = split_lobes(s, verts)[skip_first:]  # 先頭は静止からの発進なので除外
    print(
        f"{bag.name}: {cond} path_valid={s.path_ratio:.2f} ローブ数={len(lobes)}",
        file=sys.stderr,
    )
    return [
        lobe_metrics(s, verts, i0, i1, bag.name, cond, k)
        for k, (i0, i1) in enumerate(lobes)
    ]


FIELDS = [
    ("duration_s", "ローブ時間[s]"),
    ("xtrack_rms_m", "横ずれRMS[m]"),
    ("xtrack_max_m", "横ずれ最大[m]"),
    ("speed_mean_mps", "平均速度[m/s]"),
    ("speed_max_mps", "最大速度[m/s]"),
    ("corner_dev_max_m", "角逸脱最大[m]"),
    ("corner_miss_mean_m", "角最近接[m]"),
    ("reversals", "方向反転"),
    ("accel_rms", "加速度RMS"),
    ("jerk_rms", "ジャークRMS"),
]


def summarize(rows: list[LobeMetrics]) -> str:
    conds = sorted({r.condition for r in rows})
    out = [
        "| 指標 | "
        + " | ".join(f"{c} (n={sum(r.condition == c for r in rows)})" for c in conds)
        + " |"
    ]
    out.append("|---|" + "---|" * len(conds))
    for key, label in FIELDS:
        cells = []
        for c in conds:
            vals = [
                getattr(r, key)
                for r in rows
                if r.condition == c and not math.isnan(getattr(r, key))
            ]
            if not vals:
                cells.append("-")
            elif len(vals) == 1:
                cells.append(f"{vals[0]:.3f}")
            else:
                cells.append(
                    f"{statistics.mean(vals):.3f} ± {statistics.stdev(vals):.3f}"
                )
        out.append(f"| {label} | " + " | ".join(cells) + " |")
    return "\n".join(out)


def plot(bags: list[Path], robot_id: int, verts: np.ndarray, out: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(7, 6))
    closed = np.vstack([verts, verts[:1]])
    ax.plot(closed[:, 0], closed[:, 1], "k--", lw=1, label="ideal")
    colors = {"path(軌道追従)": "tab:blue", "point(点追従)": "tab:red"}
    labels = {"path(軌道追従)": "path-following", "point(点追従)": "point-following"}
    seen = set()
    for b in bags:
        s = read_series(b, robot_id)
        cond = classify(s.path_ratio)
        lobes = split_lobes(s, verts)
        if len(lobes) > 1:
            i0, i1 = lobes[1][0], lobes[-1][1]
            s = Series(s.t[i0:i1], s.xy[i0:i1], s.v[i0:i1], s.a[i0:i1], s.path_ratio)
        ax.plot(
            s.xy[:, 0],
            s.xy[:, 1],
            color=colors[cond],
            alpha=0.35,
            lw=0.8,
            label=None if cond in seen else labels[cond],
        )
        seen.add(cond)
    ax.set_aspect("equal")
    ax.legend()
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    fig.savefig(out, dpi=150, bbox_inches="tight")


def selftest() -> None:
    verts = np.array(
        [
            [0, 0],
            [0.35, 0.55],
            [0.58, 0],
            [0.35, -0.55],
            [0, 0],
            [-0.35, 0.55],
            [-0.58, 0],
            [-0.35, -0.55],
        ]
    )
    # 理想経路上の点は誤差 0、1 cm ずらした点は 0.01
    on = np.array([[0.175, 0.275], [0.58, 0.0]])
    assert np.allclose(dist_to_polyline(on, verts), 0, atol=1e-9)
    off = np.array([[0.58 + 0.01, 0.0]])
    assert abs(dist_to_polyline(off, verts)[0] - 0.01) < 1e-9
    # 合成走行: 理想経路を 1 m/s で 2 周
    pts, ts = [], []
    closed = np.vstack([verts, verts[:1]])
    t = 0.0
    for _ in range(2):
        for a, b in pairwise(closed):
            L = np.hypot(*(b - a))
            n = max(int(L / 0.01), 1)
            for k in range(n):
                pts.append(a + (b - a) * k / n)
                ts.append(t)
                t += 0.01
    xy = np.array(pts)
    tt = np.array(ts)
    v = np.gradient(xy, tt, axis=0)
    a = np.gradient(v, tt, axis=0)
    s = Series(tt, xy, v, a, 1.0)
    lobes = split_lobes(s, verts)
    assert len(lobes) >= 2, lobes
    m = lobe_metrics(s, verts, *lobes[0], "synthetic", classify(1.0), 0)
    assert m.xtrack_max_m < 1e-6, m
    assert abs(m.speed_mean_mps - 1.0) < 0.2, m
    print("selftest OK:", asdict(m))


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("bags", nargs="*", type=Path)
    ap.add_argument("--robot-id", type=int, default=8)
    ap.add_argument("--yaml", type=Path, default=DEFAULT_YAML)
    ap.add_argument("--scenario", default="figure_eight")
    ap.add_argument(
        "--skip-first", type=int, default=1, help="各走行の先頭から除外するローブ数"
    )
    ap.add_argument("--json", type=Path)
    ap.add_argument("--plot", type=Path)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        selftest()
        return
    if not args.bags:
        ap.error("bag を指定してください")
    verts = load_vertices(args.yaml, args.scenario)
    rows: list[LobeMetrics] = []
    for b in args.bags:
        rows += analyze(b, args.robot_id, verts, args.skip_first)
    if not rows:
        print(
            "ローブが検出できませんでした（figure_eight の走行でない、または原点を通過していません）",
            file=sys.stderr,
        )
        sys.exit(1)
    print(summarize(rows))
    if args.json:
        args.json.write_text(
            json.dumps([asdict(r) for r in rows], ensure_ascii=False, indent=2)
        )
    if args.plot:
        plot(args.bags, args.robot_id, verts, args.plot)


if __name__ == "__main__":
    main()
