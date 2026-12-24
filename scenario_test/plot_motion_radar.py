#!/usr/bin/env python3
"""機体の加減速性能を、機体座標の並進方向ごとのレーダーチャートと数値表にする。

加速も減速も同じ指標「達成した加速度の大きさ [m/s²]」にそろえる。
Vision 速度が 0.2*v0 と 0.6*v0 を通過する時間から 0.4*v0 / 所要時間 で求める（加速は立ち上がり、
減速はピーク後の下り）。外側ほど高性能。指令した加速度（a_up / 減速度）を変えた系列を重ねる。
前=上、左=左、後=下、右=右。使い方:
  plot_motion_radar.py --accel BAG TRIALS_JSON --decel BAG TRIALS_JSON --v0 2.0
"""

import argparse
import collections
import json
import math
from pathlib import Path

import analyze_identify as ai
import matplotlib
import numpy as np
from bag_loader import load_vision_rows

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = "Noto Sans CJK JP"

DIRS = [0, 45, 90, 135, 180, -135, -90, -45]  # 機体座標 [deg]
NAMES = {
    0: "前",
    45: "左前",
    90: "左",
    135: "左後",
    180: "後",
    -135: "右後",
    -90: "右",
    -45: "右前",
}
ACCEL_COLORS = {4.0: "#9ec5ea", 6.0: "#4f93d6", 8.0: "#1f4e8c"}
DECEL_COLORS = {4.0: "#f6c79b", 6.0: "#ee9a4f", 8.0: "#d9772b", 10.0: "#8c4a10"}


def crossing(t, v, level, rising):
    idx = np.where(v >= level)[0] if rising else np.where(v <= level)[0]
    if not len(idx):
        return np.nan
    i = idx[0]
    if i == 0:
        return t[0]
    j = i - 1  # 線形補間
    return t[j] + (level - v[j]) * (t[i] - t[j]) / (v[i] - v[j] + 1e-12)


def collect(bag, trials_json, v0, robot_id=8):
    """試行ごとに (方向, 指令 a_up, 指令 減速度, 達成加速, 達成減速, 加速遅れ, 制動遅れ, 向きずれ) を返す。"""
    w = load_vision_rows(Path(bag), robot_id)
    sp = np.hypot(w[:, 2], w[:, 3])
    out = []
    with open(trials_json) as f:
        trial_list = json.load(f)
    for tr in trial_list:
        if not tr.get("ok", True):
            continue
        t, v, _, a, au, _, la, ld = ai.trial_window(w, sp, tr, v0, 0.15, 4.0)
        ip = int(np.argmax(v))
        lo, hi = (
            0.2 * v0,
            0.6 * v0,
        )  # 左右はピークが 1.6 m/s に届かない試行があるので 1.2 m/s まで
        up = crossing(t[: ip + 1], v[: ip + 1], hi, True) - crossing(
            t[: ip + 1], v[: ip + 1], lo, True
        )
        dn = crossing(t[ip:], v[ip:], lo, False) - crossing(t[ip:], v[ip:], hi, False)
        out.append(
            (
                round(tr["body_dir_deg"]),
                au,
                a,
                (hi - lo) / up if up > 0 else np.nan,
                (hi - lo) / dn if dn > 0 else np.nan,
                la[0],
                ld[0],
                tr["max_heading_dev_deg"],
            )
        )
    return out


def _fmt(v, spec):
    """欠測（NaN）は「—」にする。"""
    return "—" if math.isnan(v) else spec.format(v)


def radar(ax, series, rmax, title, label_key):
    ang = [math.radians(d % 360) for d in DIRS]
    for key, (vals, color) in series.items():
        r = [vals[d] for d in DIRS]
        ax.plot(ang + ang[:1], r + r[:1], "-o", color=color, lw=2, ms=5, label=key)
        if key == label_key:
            ax.fill(ang + ang[:1], r + r[:1], color=color, alpha=0.15)
            for a, v in zip(ang, r, strict=True):
                if math.isnan(v):
                    continue
                ax.annotate(
                    f"{v:.1f}",
                    (a, v),
                    textcoords="offset points",
                    xytext=(-16 * math.sin(a), 16 * math.cos(a)),
                    ha="center",
                    va="center",
                    fontsize=11,
                    fontweight="bold",
                    color=color,
                )
    ax.set_theta_zero_location("N")
    ax.set_thetalim(0, 2 * math.pi)
    ax.set_xticks(ang)
    ax.set_xticklabels([NAMES[d] for d in DIRS], fontsize=13)
    ax.tick_params(axis="x", pad=8)
    ax.set_ylim(0, rmax)
    ax.set_yticks(range(2, int(rmax) + 1, 2))
    ax.set_yticklabels([f"{i}" for i in range(2, int(rmax) + 1, 2)], fontsize=8)
    ax.set_rlabel_position(22)
    ax.grid(color="#ddd")
    ax.set_title(title, fontsize=13, pad=26)
    ax.legend(loc="lower right", bbox_to_anchor=(1.18, -0.06), fontsize=9, title="指令")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--accel", nargs=2, metavar=("BAG", "TRIALS"), required=True)
    ap.add_argument("--decel", nargs=2, metavar=("BAG", "TRIALS"), required=True)
    ap.add_argument("--v0", type=float, default=2.0)
    ap.add_argument("--robot-id", type=int, default=8)
    ap.add_argument("--date", default="", help="図の注記に入れる日付")
    ap.add_argument("--out", default="orion8_motion_radar.png")
    args = ap.parse_args()
    rows = collect(*args.accel, args.v0, args.robot_id) + collect(
        *args.decel, args.v0, args.robot_id
    )

    def mean(sel, col):
        g = collections.defaultdict(list)
        for r in rows:
            k = sel(r)
            if k is not None and not math.isnan(r[col]):
                g[k].append(r[col])
        return {k: float(np.mean(v)) for k, v in g.items()}

    # 加速の指令ごと（減速は 4 固定の試験）/ 減速の指令ごと（a_up は 4 固定の試験）
    acc = {
        c: mean(lambda r, c=c: (r[0]) if r[1] == c and r[2] == 4.0 else None, 3)
        for c in (4.0, 6.0, 8.0)
    }
    dec = {
        c: mean(lambda r, c=c: (r[0]) if r[2] == c and r[1] == 4.0 else None, 4)
        for c in (4.0, 6.0, 8.0, 10.0)
    }
    lag_a = mean(lambda r: r[0] if r[1] == 4.0 and r[2] == 4.0 else None, 5)
    lag_d = mean(lambda r: r[0] if r[1] == 4.0 and r[2] == 4.0 else None, 6)
    # ある方向・指令の試行が全て無効（速度が届かない等）だと集計にキーが無い。欠測は NaN で残し、
    # 他の方向の結果は出力する（表は「—」、レーダーは線を切る）。
    for series in (*acc.values(), *dec.values(), lag_a, lag_d):
        for d in DIRS:
            series.setdefault(d, float("nan"))
    hd = collections.defaultdict(float)
    for r in rows:
        hd[r[0]] = max(hd[r[0]], r[7])
    for d in DIRS:
        print(
            NAMES[d],
            *(f"加速{c:g}:{acc[c][d]:.2f}" for c in acc),
            *(f"減速{c:g}:{dec[c][d]:.2f}" for c in dec),
        )

    fig = plt.figure(figsize=(18, 13))
    gs = fig.add_gridspec(2, 3, height_ratios=[1.35, 1])
    rmax = 10
    radar(
        fig.add_subplot(gs[0, 0], projection="polar"),
        {f"{c:g} m/s²": (acc[c], ACCEL_COLORS[c]) for c in acc},
        rmax,
        "加速: 達成した加速度 [m/s²]",
        "8 m/s²",
    )
    radar(
        fig.add_subplot(gs[0, 1], projection="polar"),
        {f"{c:g} m/s²": (dec[c], DECEL_COLORS[c]) for c in dec},
        rmax,
        "減速: 達成した減速度 [m/s²]",
        "10 m/s²",
    )
    radar(
        fig.add_subplot(gs[0, 2], projection="polar"),
        {
            "加速（指令 8）": (acc[8.0], ACCEL_COLORS[8.0]),
            "減速（指令 10）": (dec[10.0], DECEL_COLORS[10.0]),
        },
        rmax,
        "加速と減速の比較（最大指令）",
        "",
    )
    ax = fig.add_subplot(gs[1, :])
    ax.axis("off")
    head = [
        "方向",
        *[f"加速\n指令{c:g}" for c in acc],
        *[f"減速\n指令{c:g}" for c in dec],
    ]
    head += ["加速の遅れ\n[ms]", "制動の遅れ\n[ms]", "向きずれ最大\n[°]"]
    cells = [
        [
            NAMES[d],
            *[_fmt(acc[c][d], "{:.1f}") for c in acc],
            *[_fmt(dec[c][d], "{:.1f}") for c in dec],
            _fmt(lag_a[d] * 1e3, "{:.0f}"),
            _fmt(lag_d[d] * 1e3, "{:.0f}"),
            f"{hd[d]:.1f}",
        ]
        for d in DIRS
    ]
    tb = ax.table(cellText=cells, colLabels=head, loc="center", cellLoc="center")
    tb.auto_set_font_size(False)
    tb.set_fontsize(12)
    tb.scale(1, 1.9)
    fig.suptitle(
        f"{args.robot_id}番機の加減速性能（レーダーは外側ほど高性能。加速・減速とも「達成した加速度 [m/s²]」）",
        fontsize=17,
        y=0.985,
    )
    fig.text(
        0.5,
        0.012,
        "機体座標の並進方向別（前＝機体の前方）、初速 2.0 m/s、各方向・各指令 n=2 の平均。Vision 速度の 0.4→1.2 m/s 通過時間から算出。"
        f"遅れ = 理想ランプへの最良適合遅れ（指令 4）。{args.date}",
        ha="center",
        fontsize=10,
        color="#555",
    )
    fig.tight_layout(rect=(0, 0.03, 1, 0.96), w_pad=4)
    fig.savefig(args.out, dpi=130)
    print(args.out)


if __name__ == "__main__":
    main()
