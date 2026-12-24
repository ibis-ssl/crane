"""tracker_compare が、既知の遅れ・時計のずれ・外挿を正しく測れることを固定する."""

from __future__ import annotations

import gzip
import struct

import numpy as np
import pytest

from ssl_log.reader import iter_messages
from ssl_log.tracker_compare import (
    ClockOffset,
    ComparisonInput,
    Detections,
    Reference,
    Track,
    compare,
    evaluate_loss,
    find_losses,
)

KEY = ("yellow", 8)
T0 = 1_766_000_000.0


def path(t):
    """速さが変わる往復運動."""
    phase = 2 * np.pi * (t - T0) / 3.0
    return np.stack([1.5 * np.sin(phase), 0.5 * np.sin(2 * phase)], axis=1)


def velocity(t):
    return (path(t + 1e-4) - path(t - 1e-4)) / 2e-4


def make_input(lags, clock_offset):
    """lags の分だけ古い位置を出す送信元と、時計が clock_offset(t) ずれた Vision."""
    vision_t = T0 + np.arange(0, 60, 1 / 60)
    recv = vision_t + 0.005
    offset = clock_offset(recv)
    tracks = {}
    for name, (lag, rate) in lags.items():
        t = T0 + np.arange(0.2, 59.8, 1 / rate)
        tracks[name] = {KEY: Track(t, t - lag, path(t - lag), velocity(t - lag))}
    return ComparisonInput(
        detections={KEY: Detections(recv, vision_t - offset, path(vision_t))},
        tracks=tracks,
        frame_age={name: np.full(10, lag) for name, (lag, _) in lags.items()},
        vision_recv=recv,
        # 撮影の 4.8 ms 後に送信し、0.2 ms で届く
        vision_transport=recv - (vision_t + 0.0048 - offset),
    )


@pytest.mark.parametrize(
    "clock_offset",
    [lambda t: np.zeros_like(t), lambda t: -0.01 * (t - T0) / 60 + 0.005],
    ids=["same-clock", "drifting-clock"],
)
def test_recovers_effective_lag_despite_clock_offset(clock_offset):
    result = compare(
        make_input({"fast": (0.02, 1000), "slow": (0.08, 200)}, clock_offset)
    )

    for name, lag, rate in (("fast", 0.02, 1000), ("slow", 0.08, 200)):
        metrics = result["sources"][name]
        # 次のフレームが届くまで保持するぶん、実効遅れは最大 1 周期長くなる
        upper = lag + 1 / rate + 0.003
        assert lag - 0.002 <= metrics["position_lag"] <= upper
        assert lag - 0.002 <= metrics["velocity_lag"] <= upper
        # 評価の時刻と配信の時刻が並ぶと 1 周期（5 ms）ぶれる。最高 3.8 m/s で約 2 cm
        assert metrics["position_rms_at_lag"] < 0.02
    fast, slow = (
        result["sources"][n]["receive_error_moving"]["p95"] for n in ("fast", "slow")
    )
    assert slow > 3 * fast


def test_clock_offset_follows_drift():
    recv = T0 + np.arange(0, 100, 0.01)
    clock = ClockOffset(recv, 0.0002 + 0.001 * (recv - T0) / 10)
    assert clock.at(np.array([T0 + 50.0]))[0] == pytest.approx(0.0052, abs=0.0005)


def test_reference_drops_isolated_misdetection_and_gaps():
    t = T0 + np.arange(0, 1, 0.01)
    xy = np.zeros((100, 2))
    xy[50] = [3.0, 0.0]  # 別の機体への ID の誤認識
    keep = (t < T0 + 0.695) | (t > T0 + 0.905)
    reference = Reference(t[keep], xy[keep])

    assert np.allclose(reference.at(t[45:55]), 0.0)
    assert np.isnan(reference.at(np.array([T0 + 0.8]))).all()
    assert np.isnan(reference.at(np.array([T0 - 0.1, T0 + 2.0]))).all()


def test_loss_metrics_measure_extrapolation_and_jump():
    detections = Detections(
        np.array([0.0, 0.01, 0.51, 0.52]), np.zeros(4), np.zeros((4, 2))
    )
    assert find_losses(detections, 0.1) == [(0.01, 0.51)]

    recv = np.arange(0.0, 0.6, 0.01)
    x = np.where(recv < 0.505, 2.0 * recv, 0.0)  # 2 m/s で外挿し、復帰で 0 へ戻る
    track = Track(
        recv,
        recv,
        np.stack([x, np.zeros_like(x)], axis=1),
        np.tile([2.0, 0.0], (len(recv), 1)),
    )
    loss = evaluate_loss(track, 0.01, 0.505)
    assert loss["duration"] == pytest.approx(0.49)
    assert loss["distance"] == pytest.approx(0.98)
    assert loss["recovery_jump"] == pytest.approx(1.02)

    stopped = Track(recv[:1] - 1.0, recv[:1], track.xy[:1], track.v[:1])
    assert evaluate_loss(stopped, 0.01, 0.505) is None


def test_missing_vision_is_an_error():
    data = make_input({"a": (0.0, 100)}, np.zeros_like)
    data.vision_transport = np.array([])
    with pytest.raises(ValueError, match="生 Vision"):
        compare(data)


def test_reader_uses_unfinished_gzip(tmp_path):
    message = struct.pack(">qii", 123, 4, 3) + b"abc"
    raw = b"SSL_LOG_FILE" + struct.pack(">i", 1) + message * 50_000
    log = tmp_path / "a.log.gz.partial"
    log.write_bytes(gzip.compress(raw)[:-20])

    messages = list(iter_messages(log))

    assert 0 < len(messages) <= 50_000
    assert messages[0] == (123, 4, b"abc")
