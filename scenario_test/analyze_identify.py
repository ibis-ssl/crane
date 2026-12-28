#!/usr/bin/env python3
"""identify_brake.py の bag と trials JSON から、方向別の遅れ・追従誤差・制動時間を集計する。

Vision（Tracker）速度を使う。Main の odom / mouse 速度はスケールが不明で使わない。
制動の超過時間 = 実際に速度が 0.1 m/s を下回るまでの時間 - (理想ランプが 0 になるまでの時間 + 遅れ)。
減速度が機体の上限を超えると、この超過時間が増える。
"""

import argparse
import collections
import functools
import json
import math
from pathlib import Path

import numpy as np
from bag_loader import load_vision_rows


def ideal(
    t: np.ndarray, *, v0: float, a_up: float, hold: float, a_dn: float
) -> np.ndarray:
    tu = v0 / a_up
    th = tu + hold
    return np.where(
        t < tu, a_up * t, np.where(t < th, v0, np.maximum(0.0, v0 - a_dn * (t - th)))
    )


def best_lag(t, v, fn, lo, hi):
    best = None
    for lag in np.arange(0.0, 0.6, 0.01):
        m = (t >= lo) & (t < hi)
        e = math.sqrt(np.mean((v[m] - fn(t[m] - lag)) ** 2))
        if best is None or e < best[1]:
            best = (lag, e)
    return best


def trial_window(w, sp, tr, v0, hold, a_up_default):
    """1 試行ぶんの Vision 速度（試行開始を 0 秒）と、理想ランプ・遅れ（加速側・制動側）を返す。

    戻り値: (tt, vv, tb, a, au, fn, (遅れ加速, 誤差), (遅れ制動, 誤差))。tb は制動開始の時刻。
    """
    a, au = tr["decel"], tr.get("a_up", a_up_default)
    t0 = tr["t_start"]
    tb = tr["t_brake_start"] - t0
    m = (w[:, 0] >= t0) & (w[:, 0] <= t0 + tb + v0 / a + 1.6)
    tt, vv = w[m, 0] - t0, sp[m]
    fn = functools.partial(ideal, v0=v0, a_up=au, hold=hold, a_dn=a)
    la = best_lag(tt, vv, fn, 0, tb + 0.1)
    ld = best_lag(tt, vv, fn, tb, tb + v0 / a + 0.9)
    return tt, vv, tb, a, au, fn, la, ld


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--trials-json", default="/tmp/identify_trials.json")
    ap.add_argument("--robot-id", type=int, default=8)
    ap.add_argument("--v0", type=float, default=1.5)
    ap.add_argument("--hold", type=float, default=0.15)
    args = ap.parse_args()
    with open(args.trials_json) as f:
        trials = json.load(f)
    w = load_vision_rows(Path(args.bag), args.robot_id)
    sp = np.hypot(w[:, 2], w[:, 3])
    rows = []
    for tr in trials:
        if not tr.get("ok", True):
            continue  # 中止・Vision ロストした試行は使わない
        tt, vv, tb, a, au, _, la, ld = trial_window(w, sp, tr, args.v0, args.hold, 3.0)
        # 実際に 0.1 m/s を下回るまで（ピーク後）
        ip = int(np.argmax(vv))
        below = np.where(vv[ip:] < 0.1)[0]
        t_stop = tt[ip + below[0]] if len(below) else np.nan
        excess = t_stop - (tb + args.v0 / a + ld[0])
        # 実効加速度: 速度が 0.2*v0〜0.8*v0 の区間の傾き（直線近似）。遅れの影響を受けない
        lo, hi = 0.2 * args.v0, 0.8 * args.v0
        seg = (np.arange(len(vv)) <= ip) & (vv >= lo) & (vv <= hi)
        eff_a = np.polyfit(tt[seg], vv[seg], 1)[0] if seg.sum() >= 4 else np.nan
        # 加速側: 速度が 0.9*v0 に達する時刻の、理想ランプ（0.9*v0/a_up）に対する遅れ
        up = np.where(vv >= 0.9 * args.v0)[0]
        rise = (tt[up[0]] - 0.9 * args.v0 / au) if len(up) else np.nan
        rows.append(
            (
                tr["body_dir_deg"],
                au,
                a,
                la[0],
                ld[0],
                ld[1],
                vv.max(),
                excess,
                tr["max_heading_dev_deg"],
                rise,
                eff_a,
            )
        )
    print(
        "方向[deg] a_up  a_dn | 遅れ加速 遅れ制動[ms] | 制動RMS誤差 | ピーク[m/s] | 停止の超過[ms] | 向きずれ[deg] | 90%到達の遅れ[ms]"
    )
    for r in sorted(rows, key=lambda x: (x[1], x[2], x[0])):
        print(
            f"{r[0]:6.0f} {r[1]:5.1f} {r[2]:5.1f} | {r[3] * 1e3:6.0f} {r[4] * 1e3:6.0f} |"
            f" {r[5]:6.3f} | {r[6]:5.2f} | {r[7] * 1e3:6.0f} | {r[8]:5.1f} | {r[9] * 1e3:6.0f}"
        )
    by_dir = collections.defaultdict(list)
    for r in rows:
        by_dir[(round(r[0]), r[1], r[2])].append(r)
    print(
        "\n方向別の平均（方向[deg] a_up a_dn n | ピーク[m/s] 90%到達の遅れ[ms] 制動RMS 向きずれ平均/最大[deg] | 実効加速度[m/s²]）"
    )
    for k in sorted(by_dir, key=lambda x: (x[1], x[2], x[0])):
        x = np.array(by_dir[k])
        print(
            f"{k[0]:5d} {k[1]:5.1f} {k[2]:5.1f} n={len(x)} | {x[:, 6].mean():5.2f}"
            f" {np.nanmean(x[:, 9]) * 1e3:6.0f} {x[:, 5].mean():6.3f} {x[:, 8].mean():5.1f}/{x[:, 8].max():4.1f}"
            f" | 実効加速度 {np.nanmean(x[:, 10]):4.2f}"
        )
    by = collections.defaultdict(list)
    for r in rows:
        by[(r[1], r[2])].append(r)
    print(
        "\n(a_up, a_dn) 平均: 遅れ加速 遅れ制動[ms]  制動RMS  ピーク  停止超過[ms]  90%到達遅れ[ms]"
    )
    for k in sorted(by):
        x = np.array(by[k])
        print(
            f"{k}: {x[:, 3].mean() * 1e3:5.0f} {x[:, 4].mean() * 1e3:5.0f}  {x[:, 5].mean():.3f}"
            f"  {x[:, 6].mean():.2f}  {np.nanmean(x[:, 7]) * 1e3:5.0f}  {np.nanmean(x[:, 9]) * 1e3:5.0f}"
        )


if __name__ == "__main__":
    main()
