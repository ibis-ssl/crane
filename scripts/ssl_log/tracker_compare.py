"""同じログに入っている複数のトラッカーを、生 Vision を基準に比べる.

crane は届いた最新のフレームをその時点の位置として使い、フレームの時刻は使わない。
そこで主な指標は、受信した時刻の軸で「最後に届いたフレームの位置」と「その時刻の
生検出の補間位置」との差にする。生検出も誤差と欠測を持つので、真値ではない。
"""

from __future__ import annotations

import json
from collections import defaultdict
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .proto_loader import load_proto_modules
from .reader import iter_messages

_MSG_VISION_2014 = 4
_MSG_TRACKER_2020 = 5

GRID_SEC = 0.01  # 評価する間隔。crane の world_model の周期（16 ms）より細かくする
MERGE_SEC = 0.005  # この間隔以内の検出は、複数カメラの同じ撮影とみなして平均する
MAX_REFERENCE_GAP_SEC = 0.05  # 生検出の間隔がこれより空いた区間は補間しない
MAX_REFERENCE_SPEED = 8.0  # 前後の両方からこれより速く離れた検出は誤認識とみなす [m/s]
HOLD_SEC = 0.15  # crane が最後の位置を使い続ける時間（robot_vision_hold_sec の既定）
MOVING_SPEED = 0.5  # 移動中とみなす速さ [m/s]
VELOCITY_WINDOW_SEC = 0.04  # 基準の速度を求める差分の幅（片側）
LAG_GRID_SEC = np.arange(-0.05, 0.3001, 0.002)
MIN_SAMPLES = 50
CLOCK_WINDOW_SEC = 2.0  # 時計のずれを推定する区間の長さ
RECOVERY_WINDOW_SEC = 0.2

RobotKey = tuple[str, int]


@dataclass
class Track:
    """1 台・1 送信元の時系列. recv はログの受信時刻、stamp はフレームの時刻 [s]."""

    recv: np.ndarray
    stamp: np.ndarray
    xy: np.ndarray
    v: np.ndarray


@dataclass
class Detections:
    """1 台の生検出. capture は撮影時刻（Vision の時計）、recv はログの受信時刻 [s]."""

    recv: np.ndarray
    capture: np.ndarray
    xy: np.ndarray


@dataclass
class ComparisonInput:
    detections: dict[RobotKey, Detections]
    tracks: dict[str, dict[RobotKey, Track]]
    frame_age: dict[str, np.ndarray]
    vision_recv: np.ndarray
    vision_transport: np.ndarray  # 受信時刻 − 送信時刻 [s]


def _team_name(team: int) -> str | None:
    return {1: "yellow", 2: "blue"}.get(team)


def load_comparison_input(
    path: Path, time_range: tuple[float, float] | None = None
) -> ComparisonInput:
    """ログから生検出と全トラッカーの機体の時系列を読む."""
    SSL_WrapperPacket, TrackerWrapperPacket, _ = load_proto_modules()
    raw: dict[RobotKey, list] = defaultdict(list)
    tracked: dict[str, dict[RobotKey, list]] = defaultdict(lambda: defaultdict(list))
    ages: dict[str, list[float]] = defaultdict(list)
    names: dict[str, str] = {}
    transport: list[tuple[float, float]] = []
    start_ns: int | None = None

    for ts_ns, msg_id, payload in iter_messages(path):
        start_ns = ts_ns if start_ns is None else start_ns
        elapsed = (ts_ns - start_ns) / 1e9
        if time_range is not None:
            if elapsed < time_range[0]:
                continue
            if elapsed > time_range[1]:
                break
        recv = ts_ns / 1e9
        if msg_id == _MSG_VISION_2014:
            detection = SSL_WrapperPacket.FromString(payload).detection
            if not detection.t_capture:
                continue
            transport.append((recv, recv - detection.t_sent))
            for team, robots in (
                ("yellow", detection.robots_yellow),
                ("blue", detection.robots_blue),
            ):
                for r in robots:
                    if not r.HasField("robot_id"):
                        continue
                    raw[(team, r.robot_id)].append(
                        (recv, detection.t_capture, r.x / 1000.0, r.y / 1000.0)
                    )
        elif msg_id == _MSG_TRACKER_2020:
            packet = TrackerWrapperPacket.FromString(payload)
            if not packet.HasField("tracked_frame"):
                continue
            if packet.source_name:
                names[packet.uuid] = packet.source_name
            frame = packet.tracked_frame
            ages[packet.uuid].append(recv - frame.timestamp)
            for r in frame.robots:
                team = _team_name(r.robot_id.team)
                if team is not None:
                    tracked[packet.uuid][(team, r.robot_id.id)].append(
                        (
                            recv,
                            frame.timestamp,
                            r.pos.x,
                            r.pos.y,
                            r.vel.x if r.HasField("vel") else np.nan,
                            r.vel.y if r.HasField("vel") else np.nan,
                        )
                    )

    detections = {}
    for key, rows in raw.items():
        a = np.array(rows)
        detections[key] = Detections(a[:, 0], a[:, 1], a[:, 2:4])
    # 起動し直した送信元は UUID が変わる。crane と同じく、名前が同じなら続きとして扱う
    merged: dict[str, dict[RobotKey, list]] = defaultdict(lambda: defaultdict(list))
    merged_ages: dict[str, list[float]] = defaultdict(list)
    for uuid, values in ages.items():
        name = names.get(uuid, uuid)
        merged_ages[name] += values
        for key, rows in tracked[uuid].items():
            merged[name][key] += rows
    tracks = {}
    for name, robots in merged.items():
        tracks[name] = {}
        for key, rows in robots.items():
            a = np.array(rows)
            a = a[np.argsort(a[:, 0], kind="stable")]
            tracks[name][key] = Track(a[:, 0], a[:, 1], a[:, 2:4], a[:, 4:6])
    return ComparisonInput(
        detections,
        tracks,
        {name: np.array(values) for name, values in merged_ages.items()},
        *np.array(transport).reshape(-1, 2).T,
    )


class ClockOffset:
    """ログの時計 − Vision の時計. 送受信の時刻差の下限から求める.

    有線の伝送は 1 ms 未満なので、差の下限を時計のずれとみなす。Vision の PC の時計は
    走行中にも動く（12-20 の記録では 40 分で 20 ms 以上）ので、区間ごとに求める。
    """

    def __init__(self, recv: np.ndarray, transport: np.ndarray):
        window = ((recv - recv[0]) // CLOCK_WINDOW_SEC).astype(int)
        used = np.unique(window)
        self.t = np.array([recv[window == w].mean() for w in used])
        self.offset = np.array([np.percentile(transport[window == w], 1) for w in used])

    def at(self, recv: np.ndarray) -> np.ndarray:
        return np.interp(recv, self.t, self.offset)


class Reference:
    """生検出を撮影時刻の順に並べ、欠測でない区間だけ線形補間する基準位置."""

    def __init__(self, capture: np.ndarray, xy: np.ndarray):
        order = np.argsort(capture, kind="stable")
        t, p = capture[order], xy[order]
        group = np.concatenate([[0], np.cumsum(np.diff(t) > MERGE_SEC)])
        count = np.bincount(group)
        self.t = np.bincount(group, t) / count
        self.xy = np.stack(
            [np.bincount(group, p[:, i]) / count for i in range(2)], axis=1
        )
        if len(self.t) >= 3:
            step = np.linalg.norm(np.diff(self.xy, axis=0), axis=1) / np.diff(self.t)
            isolated = (step[:-1] > MAX_REFERENCE_SPEED) & (
                step[1:] > MAX_REFERENCE_SPEED
            )
            keep = np.concatenate([[True], ~isolated, [True]])
            self.t, self.xy = self.t[keep], self.xy[keep]

    def at(self, t: np.ndarray) -> np.ndarray:
        """時刻 t の位置. 欠測中と範囲外は NaN."""
        if len(self.t) < 2:
            return np.full((len(t), 2), np.nan)
        out = np.stack([np.interp(t, self.t, self.xy[:, i]) for i in range(2)], axis=1)
        right = np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1)
        gap = self.t[right] - self.t[right - 1]
        invalid = (t < self.t[0]) | (t > self.t[-1]) | (gap > MAX_REFERENCE_GAP_SEC)
        out[invalid] = np.nan
        return out

    def velocity_at(self, t: np.ndarray) -> np.ndarray:
        w = VELOCITY_WINDOW_SEC
        return (self.at(t + w) - self.at(t - w)) / (2 * w)


def hold_latest(track: Track, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """時刻 t までに届いた最新のフレームの位置と速度. 古すぎるときは NaN."""
    index = np.searchsorted(track.recv, t, side="right") - 1
    valid = index >= 0
    valid &= t - track.recv[np.maximum(index, 0)] <= HOLD_SEC
    xy = np.where(valid[:, None], track.xy[index], np.nan)
    v = np.where(valid[:, None], track.v[index], np.nan)
    return xy, v


def _summary(errors: np.ndarray) -> dict[str, float | int | None]:
    e = errors[np.isfinite(errors)]
    if len(e) == 0:
        return {"n": 0, "p50": None, "p95": None, "max": None}
    p50, p95 = np.percentile(e, [50, 95])
    return {"n": len(e), "p50": float(p50), "p95": float(p95), "max": float(e.max())}


def _best_lag(
    values: np.ndarray, reference: Callable[[float], np.ndarray]
) -> tuple[float | None, float | None]:
    """values が「lag だけ前の基準」に最も合う lag と、そのときの誤差の RMS.

    reference(lag) は、values の各行に対応する lag だけ前の基準を返す。
    """
    # 長いログでもメモリに収まるよう、lag ごとの基準は同時に持たない。
    # lag ごとに使える点が変わらないよう、全ての lag で基準がある点だけで比べる
    common = np.isfinite(values).all(axis=1)
    for lag in LAG_GRID_SEC:
        common &= np.isfinite(reference(lag)).all(axis=1)
    if common.sum() < MIN_SAMPLES:
        return None, None
    rms = [
        np.sqrt(((reference(lag)[common] - values[common]) ** 2).sum(axis=1).mean())
        for lag in LAG_GRID_SEC
    ]
    best = int(np.argmin(rms))
    if best in (0, len(LAG_GRID_SEC) - 1):
        return None, None  # 探索範囲の端は、遅れを決められていない
    return float(LAG_GRID_SEC[best]), float(rms[best])


def find_losses(detections: Detections, min_sec: float) -> list[tuple[float, float]]:
    """受信時刻で見た生検出の欠測区間（最後の検出、復帰した検出）."""
    recv = np.sort(detections.recv)
    index = np.flatnonzero(np.diff(recv) >= min_sec)
    return [(float(recv[i]), float(recv[i + 1])) for i in index]


def evaluate_loss(track: Track, begin: float, end: float) -> dict | None:
    """欠測中に外挿した時間と距離、復帰したときの位置の飛び."""
    before = np.searchsorted(track.recv, begin, side="right") - 1
    if before < 0 or begin - track.recv[before] > HOLD_SEC:
        return None
    during = np.flatnonzero((track.recv > begin) & (track.recv < end))
    duration = distance = 0.0
    if len(during) > 0:
        last = during[-1]
        duration = float(track.recv[last] - begin)
        distance = float(np.linalg.norm(track.xy[last] - track.xy[before]))
    jump = None
    after = np.flatnonzero(
        (track.recv >= end) & (track.recv <= end + RECOVERY_WINDOW_SEC)
    )
    if len(after) > 0:
        # 直前の出力から、その速度で進んだ位置とのずれ
        i = np.concatenate([[after[0] - 1], after])
        dt = np.diff(track.recv[i])[:, None]
        step = track.xy[i[1:]] - track.xy[i[:-1]] - np.nan_to_num(track.v[i[:-1]]) * dt
        jump = float(np.linalg.norm(step, axis=1).max())
    return {"duration": duration, "distance": distance, "recovery_jump": jump}


def compare(
    data: ComparisonInput,
    robots: list[int] | None = None,
    team: str | None = None,
    loss_min_sec: float = 0.1,
) -> dict:
    """送信元ごとの指標を返す. 長さは m、時間は s."""
    if len(data.vision_transport) == 0:
        raise ValueError("生 Vision がログに無いため、比較の基準を作れません")
    clock = ClockOffset(data.vision_recv, data.vision_transport)
    sources = sorted(data.tracks)
    keys = [
        k
        for k in sorted(data.detections)
        if (robots is None or k[1] in robots)
        and (team is None or k[0] == team)
        and all(k in data.tracks[s] for s in sources)
    ]
    result: dict = {
        "clock_offset_range": [float(clock.offset.min()), float(clock.offset.max())],
        "robots": [f"{team}{number}" for team, number in keys],
        "sources": {},
    }
    if not sources or not keys:
        raise ValueError("全ての送信元と生 Vision に共通する機体がありません")

    # 送信元の間で条件を揃えるため、全ての送信元が位置を持つ時刻だけを評価する
    collected: dict[str, dict[str, list]] = {s: defaultdict(list) for s in sources}
    references: list[tuple[Reference, np.ndarray]] = []  # 機体ごとの基準と移動中の時刻
    for key in keys:
        detections = data.detections[key]
        t = np.arange(detections.recv.min(), detections.recv.max(), GRID_SEC)
        held = {s: hold_latest(data.tracks[s][key], t) for s in sources}
        both = np.all([np.isfinite(held[s][0][:, 0]) for s in sources], axis=0)
        t = t[both]
        corrected = Reference(
            detections.capture + clock.at(detections.recv), detections.xy
        )
        uncorrected = Reference(detections.capture, detections.xy)
        truth = corrected.at(t)
        moving = np.linalg.norm(corrected.velocity_at(t), axis=1) >= MOVING_SPEED
        references.append((corrected, t[moving]))
        for s in sources:
            out = collected[s]
            xy, v = held[s][0][both], held[s][1][both]
            error = np.linalg.norm(xy - truth, axis=1)
            out["receive_all"].append(error)
            out["receive_moving"].append(error[moving])
            raw_error = np.linalg.norm(xy - uncorrected.at(t), axis=1)
            out["receive_moving_uncorrected"].append(raw_error[moving])
            out["moving_xy"].append(xy[moving])
            out["moving_v"].append(v[moving])

            track = data.tracks[s][key]
            # フレームの時刻は、送信元によって Vision の時計（Duck）かログの時計（ER-Force）
            for name, reference in (
                ("frame_moving", corrected),
                ("frame_moving_uncorrected", uncorrected),
            ):
                speed = np.linalg.norm(reference.velocity_at(track.stamp), axis=1)
                frame_error = np.linalg.norm(
                    track.xy - reference.at(track.stamp), axis=1
                )
                out[name].append(frame_error[speed >= MOVING_SPEED])
        for begin, end in find_losses(detections, loss_min_sec):
            losses = {
                s: evaluate_loss(data.tracks[s][key], begin, end) for s in sources
            }
            if all(value is not None for value in losses.values()):
                for s in sources:
                    collected[s]["losses"].append(losses[s])

    for s in sources:
        out = collected[s]
        position_lag, position_rms = _best_lag(
            np.concatenate(out["moving_xy"]),
            lambda lag: np.concatenate([ref.at(t - lag) for ref, t in references]),
        )
        velocity_lag, velocity_rms = _best_lag(
            np.concatenate(out["moving_v"]),
            lambda lag: np.concatenate(
                [ref.velocity_at(t - lag) for ref, t in references]
            ),
        )
        losses = out["losses"]
        result["sources"][s] = {
            "frame_age": _summary(data.frame_age[s]),
            "receive_error_moving": _summary(np.concatenate(out["receive_moving"])),
            "receive_error_moving_uncorrected": _summary(
                np.concatenate(out["receive_moving_uncorrected"])
            ),
            "receive_error_all": _summary(np.concatenate(out["receive_all"])),
            "frame_error_moving": _summary(np.concatenate(out["frame_moving"])),
            "frame_error_moving_uncorrected": _summary(
                np.concatenate(out["frame_moving_uncorrected"])
            ),
            "position_lag": position_lag,
            "position_rms_at_lag": position_rms,
            "velocity_lag": velocity_lag,
            "velocity_rms_at_lag": velocity_rms,
            "loss_extrapolation_sec": _summary(
                np.array([x["duration"] for x in losses])
            ),
            "loss_extrapolation_distance": _summary(
                np.array([x["distance"] for x in losses])
            ),
            "recovery_jump": _summary(
                np.array(
                    [
                        x["recovery_jump"]
                        for x in losses
                        if x["recovery_jump"] is not None
                    ]
                )
            ),
        }
    return result


# (結果の項目, 表示名, 表示する単位への倍率)
_ROWS = [
    ("receive_error_moving", "位置誤差 受信時刻・移動中 [mm] (主指標)", 1e3),
    ("receive_error_moving_uncorrected", "  同上 時計の補正なし [mm]", 1e3),
    ("receive_error_all", "位置誤差 受信時刻・全体 [mm]", 1e3),
    ("frame_error_moving", "位置誤差 フレーム時刻・移動中 [mm] (参考)", 1e3),
    ("frame_error_moving_uncorrected", "  同上 時計の補正なし [mm]", 1e3),
    ("frame_age", "受信時刻 − フレーム時刻 [ms]", 1e3),
    ("loss_extrapolation_sec", "欠測中に出力を続けた時間 [ms]", 1e3),
    ("loss_extrapolation_distance", "欠測中に進んだ距離 [mm]", 1e3),
    ("recovery_jump", "復帰時の位置の飛び [mm]", 1e3),
]
_LAG_ROWS = [
    ("position_lag", "position_rms_at_lag", "位置の実効遅れ", "mm"),
    ("velocity_lag", "velocity_rms_at_lag", "速度の実効遅れ", "mm/s"),
]


def format_result(result: dict) -> str:
    lines = [
        "=== TRACKER COMPARE ===",
        "基準は生 Vision の補間位置で、真値ではない",
        "全ての送信元が位置を持つ時刻だけを比べる",
        f"機体: {', '.join(result['robots'])}",
        "ログの時計 − Vision の時計（推定）: "
        + " 〜 ".join(f"{x * 1e3:.1f}" for x in result["clock_offset_range"])
        + " ms",
    ]
    for key, title, scale in _ROWS:
        lines.append(f"\n{title}")
        for source, metrics in result["sources"].items():
            m = metrics[key]
            if m["n"] == 0:
                lines.append(f"  {source:<24} データなし")
                continue
            values = " / ".join(f"{m[q] * scale:.1f}" for q in ("p50", "p95", "max"))
            lines.append(f"  {source:<24} p50/p95/最大 {values}  (n={m['n']})")
    for lag_key, rms_key, title, unit in _LAG_ROWS:
        lines.append(f"\n{title}（基準をずらして最も合う時間）[ms]")
        for source, metrics in result["sources"].items():
            if metrics[lag_key] is None:
                lines.append(f"  {source:<24} 決められない")
                continue
            lines.append(
                f"  {source:<24} {metrics[lag_key] * 1e3:.0f}"
                f"  (残る誤差 RMS {metrics[rms_key] * 1e3:.1f} {unit})"
            )
    return "\n".join(lines)


def run_tracker_compare(
    path: Path,
    robots: list[int] | None,
    team: str | None,
    time_range: tuple[float, float] | None,
    loss_min_sec: float,
    fmt: str,
) -> None:
    result = compare(
        load_comparison_input(path, time_range), robots, team, loss_min_sec
    )
    if fmt == "json":
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        print(format_result(result))
