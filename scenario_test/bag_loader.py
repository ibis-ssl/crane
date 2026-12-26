"""走行試験の解析スクリプトが共有する rosbag（mcap）の読み込み。

`measure_motion_bench.py`・`measure_figure_eight.py`・`analyze_identify.py` が使う。
対象機 1 台について /world_model・/sent_robot_commands・/cm4_diagnostics・/robot_feedback を
1 回の走査で取り出す。bag は毎分 100 MB 超になるので、必要なトピックだけ読む。
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# /cm4_diagnostics.flags のビット
FLAG_PATH_ACTIVE = 2
FLAG_PATH_REJECTED = 4
FLAG_BUILD_DIRTY = 64
VOLTAGE_MIN_VALID_V = 5.0  # これ以下の電圧は未接続の値として捨てる

REQUIRED_TOPICS = ("/world_model", "/sent_robot_commands")
OPTIONAL_TOPICS = ("/cm4_diagnostics", "/robot_feedback")


def stamp_s(stamp) -> float:
    """builtin_interfaces/Time を秒にする。"""
    return stamp.sec + stamp.nanosec * 1e-9


def iter_messages(
    bag_path: Path, topics: tuple[str, ...]
) -> Iterator[tuple[str, object]]:
    """bag の指定トピック（bag にあるものだけ）を (トピック名, メッセージ) で順に返す。

    圧縮 bag（message / file 方式）も読める。記録した後に型が変わったトピックは、
    bag に埋め込まれた型定義で読む。
    """
    import rosbag2_py
    from crane_mcap_tools.embedded_schema import make_decoders

    reader = rosbag2_py.SequentialCompressionReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    decoders = make_decoders(reader, set(topics))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(decoders)))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, decoders[topic](data)


def bag_topics(bag_path: Path) -> set[str]:
    import rosbag2_py

    reader = rosbag2_py.SequentialCompressionReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    return {t.name for t in reader.get_all_topics_and_types()}


@dataclass
class RunData:
    """対象機 1 台の走行記録。t は先頭を 0 にした秒、t0_abs が先頭の絶対時刻。"""

    t: np.ndarray
    xy: np.ndarray  # (N,2) 位置（Tracker）
    v: np.ndarray  # (N,2) 速度（Tracker）
    path_ratio: float  # /sent_robot_commands で path_valid が立っている割合
    reasons: dict[int, int] = field(default_factory=dict)
    flags_path_active: float = 0.0
    path_rejected: int = 0
    build_dirty: bool = False
    voltage_mean: float | None = None
    voltage_min: float | None = None
    t0_abs: float = 0.0
    diag: list[tuple[float, int]] = field(default_factory=list)  # (時刻, reason)
    a: np.ndarray | None = None  # (N,2) 加速度（Tracker）
    # (M,2) CM4 が Main へ出した速度指令の大きさ（絶対時刻, m/s）。約 20 Hz
    cmd: np.ndarray | None = None
    # (K,5) 4 輪の回転数の帰還（絶対時刻, rps x 4）。約 125 Hz
    wheels: np.ndarray | None = None


def load_run(bag_path: Path, robot_id: int) -> RunData:
    """bag から対象機の位置・速度・加速度と、CM4 診断・電圧の要約を取り出す。"""
    have = bag_topics(bag_path)
    for need in REQUIRED_TOPICS:
        if need not in have:
            raise SystemExit(f"{bag_path}: トピック {need} がありません")
    ts, xy, v, a = [], [], [], []
    path_flags: list[bool] = []
    reasons: dict[int, int] = {}
    diag: list[tuple[float, int]] = []
    n_active = n_rej = 0
    dirty = False
    volts: list[float] = []
    cmd: list[tuple[float, float]] = []
    wheels: list[tuple[float, ...]] = []
    for topic, m in iter_messages(bag_path, REQUIRED_TOPICS + OPTIONAL_TOPICS):
        if topic == "/world_model":
            for r in m.robot_info_ours:
                if r.id == robot_id:
                    ts.append(stamp_s(m.header.stamp))
                    xy.append((r.pose.x, r.pose.y))
                    v.append((r.velocity.x, r.velocity.y))
                    a.append((r.acceleration.x, r.acceleration.y))
        elif topic == "/sent_robot_commands":
            for c in m.robot_commands:
                if c.robot_id == robot_id and len(c.position_target_mode) > 0:
                    # path_valid が無い版の型で記録した bag では、割合の集計から外す
                    path_valid = getattr(c.position_target_mode[0], "path_valid", None)
                    if path_valid is not None:
                        path_flags.append(bool(path_valid))
        elif topic == "/cm4_diagnostics":
            if m.robot_id == robot_id:
                diag.append((stamp_s(m.header.stamp), m.reason))
                cmd.append((stamp_s(m.header.stamp), m.output_velocity_r))
                reasons[m.reason] = reasons.get(m.reason, 0) + 1
                n_active += bool(m.flags & FLAG_PATH_ACTIVE)
                n_rej += bool(m.flags & FLAG_PATH_REJECTED)
                dirty |= bool(m.flags & FLAG_BUILD_DIRTY)
        elif topic == "/robot_feedback":
            for f in m.feedback:
                if f.robot_id == robot_id and len(f.values) >= 10:
                    # 同じ帰還が続けて配信されることがあるので、受信時刻が進んだものだけ残す
                    ts_fb = stamp_s(f.received_stamp)
                    if not wheels or ts_fb > wheels[-1][0]:
                        wheels.append((ts_fb, *f.values[6:10]))
                if (
                    f.robot_id == robot_id
                    and len(f.voltage) > 0
                    and f.voltage[0] > VOLTAGE_MIN_VALID_V
                ):
                    volts.append(float(f.voltage[0]))
    if not ts:
        raise SystemExit(f"{bag_path}: robot_id={robot_id} の world_model がありません")
    t = np.array(ts)
    return RunData(
        t - t[0],
        np.array(xy),
        np.array(v),
        float(np.mean(path_flags)) if path_flags else 0.0,
        reasons,
        n_active / len(diag) if diag else 0.0,
        n_rej,
        dirty,
        float(np.mean(volts)) if volts else None,
        float(np.min(volts)) if volts else None,
        float(ts[0]),
        diag,
        np.array(a),
        np.array(cmd) if cmd else None,
        np.array(wheels) if wheels else None,
    )


def load_vision_rows(bag_path: Path, robot_id: int) -> np.ndarray:
    """/world_model から対象機の (時刻, x, vx, vy) を並べた (N,4) を返す。"""
    rows: list[tuple[float, float, float, float]] = []
    for _, m in iter_messages(bag_path, ("/world_model",)):
        ts = stamp_s(m.header.stamp)
        rows.extend(
            (ts, x.pose.x, x.velocity.x, x.velocity.y)
            for x in m.robot_info_ours
            if x.id == robot_id
        )
    return np.array(rows)
