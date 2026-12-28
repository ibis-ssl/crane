# Copyright (c) 2026 ibis-ssl
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""FeedbackWatcher がイベントを EventLog へ流す経路を、ループバックの UDP で固定する。

購読パケットが実機の CM4 へ飛ばないよう、購読先をループバックのソケットに差し替える。
"""

import socket
import time
from typing import Any

import pytest
from crane_packet_forge.events import EventLog
from crane_packet_forge.feedback import FeedbackWatcher

from crane_packet_forge import feedback
from crane_packet_forge import layout as L


def _feedback_packet() -> bytes:
    data = bytearray(L.FEEDBACK_SIZE)
    data[feedback._OFF["SYNC_0"]], data[feedback._OFF["SYNC_1"]] = L.FEEDBACK_SYNC
    # 温度・電圧が全て 0 だと BOOT_LIKE になるので、温度を 1 つ入れておく
    data[feedback._OFF["TEMP_MOTOR_0"]] = 30
    data[feedback._OFF["CRC"]] = feedback.crc8(bytes(data[feedback._OFF["COUNTER"] :]))
    return bytes(data)


def test_watch_start_and_rate_events_reach_event_log(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    records: list[dict[str, Any]] = []
    log = EventLog(quiet=True, sink=records.append)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as cm4:
        cm4.bind(("127.0.0.1", 0))
        cm4.settimeout(1.0)
        monkeypatch.setattr(
            feedback, "subscribe_endpoint", lambda _robot_id: cm4.getsockname()
        )
        watcher = FeedbackWatcher(3, interface_ip="127.0.0.1", log=log)
        try:
            watcher.start()
            # 購読パケットの送信元へ返す（実際の CM4 と同じ）
            _data, subscriber = cm4.recvfrom(64)
            for _ in range(2):
                cm4.sendto(_feedback_packet(), subscriber)
                time.sleep(1.1)
        finally:
            watcher.stop()

    kinds = [r["kind"] for r in records]
    assert kinds[0] == "WATCH_START"
    assert records[0]["robot_id"] == 3
    assert records[0]["port"] == subscriber[1]
    assert "BOOT_LIKE" not in kinds
    rate = next(r for r in records if r["kind"] == "RATE")
    assert rate["robot_id"] == 3
    assert rate["bad_sync"] == 0
