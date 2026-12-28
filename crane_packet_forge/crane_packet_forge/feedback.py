# Copyright (c) 2026 ibis-ssl
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""128 バイトのロボットフィードバックを購読 unicast で受ける。

feedback は multicast をやめ、CM4 の購読ポート（既定 192.168.20.(100+id):12360）へ
購読パケット(6B)を送った相手の送信元 ip:port へ unicast で届く
(specs/common/feedback_subscription.md)。このツールは外部ツールとして自分専用の
ソケットで購読し、crane_robot_receiver とは独立に受ける。購読は TTL 5 秒のリースで、
1 秒ごとに更新する。止めれば CM4 側が自動で配信をやめる。
127.0.0.1:50100+id（CM4 内の位置制御用 loopback）を bind してはいけない。
cm4-sim とパケットを奪い合い、「位置制御が効かない」ように見える。
"""

from __future__ import annotations

import math
import socket
import struct
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from dataclasses import field as dc_field

from . import layout as L

_OFF = L.FEEDBACK_OFFSETS

# RobotFeedback.msg の VALUES_* の並び
_VALUES_OFFSETS = (
    _OFF["MOUSE_ODOM_X"],
    _OFF["MOUSE_ODOM_Y"],
    _OFF["MOUSE_VEL_X"],
    _OFF["MOUSE_VEL_Y"],
    _OFF["OUTPUT_VEL_X"],
    _OFF["OUTPUT_VEL_Y"],
    *(_OFF["MOTOR_FEEDBACK_0"] + i * L.FLOAT_SIZE for i in range(4)),
    _OFF["LOCAL_ODOM_SPEED_MVF_X"],
    _OFF["LOCAL_ODOM_SPEED_MVF_Y"],
    _OFF["LOCAL_ODOM_SPEED_MVF_W"],
    _OFF["MOUSE_QUALITY"],
)


def crc8(data: bytes) -> int:
    """CRC-8/ATM（多項式 0x07、初期値 0、反転なし）。"123456789" → 0xF4。"""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def multicast_endpoint(robot_id: int) -> tuple[str, int]:
    return (
        f"{L.MULTICAST_IP_BASE}.{robot_id + L.IP_OCTET_OFFSET}",
        L.FEEDBACK_PORT_BASE + robot_id,
    )


SUBSCRIBE_PORT = 12360
SUBSCRIBE_TTL_S = 5
SUBSCRIBE_RENEW_S = 1.0
CM4_IP_BASE = "192.168.20"


def build_subscribe_packet(ttl_s: int = SUBSCRIBE_TTL_S) -> bytes:
    """購読パケット(6B)。ttl_s=0 は解除。"""
    if not 0 <= ttl_s <= 60:
        raise ValueError("ttl_s must be 0..60")
    body = bytes((1, ttl_s, 0))
    return b"\xab\x5b" + bytes((crc8(body),)) + body


def subscribe_endpoint(robot_id: int) -> tuple[str, int]:
    return f"{CM4_IP_BASE}.{robot_id + L.IP_OCTET_OFFSET}", SUBSCRIBE_PORT


def open_feedback_socket(interface_ip: str | None = None) -> socket.socket:
    """購読 unicast の受信ソケット。同じソケットから購読を送るので送信元ポートが返送先になる。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((interface_ip or "", 0))
    sock.settimeout(0.5)
    return sock


def _f32(data: bytes, offset: int) -> float:
    return struct.unpack_from("<f", data, offset)[0]


def _u16(data: bytes, offset: int) -> int:
    return struct.unpack_from("<H", data, offset)[0]


def _decode_steering_angle(data: bytes, offset: int) -> float | None:
    """ステア現在角度（上位バイト先行、±10π rad、0xFFFF は未校正・未取得で None）。"""
    raw = struct.unpack_from(">H", data, offset)[0]
    if raw == L.STEERING_ANGLE_INVALID:
        return None
    return (raw - 32767.0) * (10.0 * math.pi) / 32767.0


@dataclass
class Feedback:
    """crane_robot_receiver の RobotFeedback と同じ読み方をした 128B。"""

    counter: int
    yaw_angle: float
    diff_angle: float
    voltage: tuple[float, float]
    temperature: tuple[int, ...]
    motor_current: tuple[float, ...]
    ball_detection: tuple[int, ...]
    kick_state: int
    error_id: int
    error_info: int
    error_value: float
    odom: tuple[float, float]
    odom_speed: tuple[float, float]
    mouse_odom: tuple[float, float]
    mouse_vel: tuple[float, float]
    steering_angle: tuple[float | None, ...]
    steering_motor_temperature: tuple[int, ...]
    values: tuple[float, ...]
    sync_valid: bool
    boot_like: bool
    machine_type: str = "unknown"

    def to_json(self) -> dict[str, object]:
        # 未取得の4WS帰還をJSONのnullにし、NaNをWebクライアントへ渡さない。
        def finite(value):
            return (
                None if isinstance(value, float) and not math.isfinite(value) else value
            )

        fields = {
            "counter": self.counter,
            "yaw_angle": self.yaw_angle,
            "diff_angle": self.diff_angle,
            "voltage": list(self.voltage),
            "temperature": list(self.temperature),
            "motor_current": list(self.motor_current),
            "ball_detection": list(self.ball_detection),
            "kick_state": self.kick_state,
            "error_id": self.error_id,
            "error_info": self.error_info,
            "error_value": self.error_value,
            "odom": list(self.odom),
            "odom_speed": list(self.odom_speed),
            "mouse_odom": list(self.mouse_odom),
            "mouse_vel": list(self.mouse_vel),
            "steering_angle": list(self.steering_angle),
            "steering_motor_temperature": list(self.steering_motor_temperature),
            "values": list(self.values),
            "machine_type": self.machine_type,
            "sync_valid": self.sync_valid,
            "boot_like": self.boot_like,
        }
        return {
            key: [finite(x) for x in value]
            if isinstance(value, list)
            else finite(value)
            for key, value in fields.items()
        }


def decode_feedback(data: bytes) -> Feedback:
    if len(data) != L.FEEDBACK_SIZE:
        raise ValueError(f"フィードバックは {L.FEEDBACK_SIZE} バイト: {len(data)}")

    # sync_valid は同期バイトと CRC-8/ATM の両方が合っていること
    sync = (data[_OFF["SYNC_0"]], data[_OFF["SYNC_1"]])
    machine = {L.FEEDBACK_SYNC: "orion", L.FEEDBACK_SYNC_4WS: "4ws"}.get(
        sync, "unknown"
    )
    sync_valid = (
        machine != "unknown" and crc8(data[_OFF["COUNTER"] :]) == data[_OFF["CRC"]]
    )
    # RobotFeedback.msg の TEMP_*（モーター 4、FET、コイル 2）の並び
    temperature = (
        *(data[_OFF["TEMP_MOTOR_0"] + i] for i in range(4)),
        data[_OFF["TEMP_FET"]],
        data[_OFF["TEMP_COIL_0"]],
        data[_OFF["TEMP_COIL_1"]],
    )
    voltage = (_f32(data, _OFF["VOLTAGE_0"]), _f32(data, _OFF["VOLTAGE_1"]))
    steering_angle = tuple(
        _decode_steering_angle(data, _OFF["STEERING_ANGLE_0"] + 2 * i) for i in range(4)
    )
    steering_motor_temperature = tuple(
        data[_OFF["TEMP_STEERING_MOTOR_0"] + i] for i in range(4)
    )
    values = tuple(_f32(data, offset) for offset in _VALUES_OFFSETS)

    return Feedback(
        counter=data[_OFF["COUNTER"]],
        yaw_angle=_f32(data, _OFF["YAW_ANGLE"]),
        diff_angle=_f32(data, _OFF["DIFF_ANGLE"]),
        voltage=voltage,
        temperature=temperature,
        motor_current=tuple(
            data[_OFF["MOTOR_CURRENT_0"] + i] / L.MOTOR_CURRENT_SCALE for i in range(4)
        ),
        ball_detection=(*(data[_OFF[f"BALL_DETECTION_{i}"]] for i in range(3)), 0),
        kick_state=data[_OFF["KICK_STATE"]] * L.KICK_STATE_SCALE,
        error_id=_u16(data, _OFF["ERROR_ID"]),
        error_info=_u16(data, _OFF["ERROR_INFO"]),
        error_value=_f32(data, _OFF["ERROR_VALUE"]),
        odom=(_f32(data, _OFF["ODOM_X"]), _f32(data, _OFF["ODOM_Y"])),
        odom_speed=(_f32(data, _OFF["ODOM_SPEED_X"]), _f32(data, _OFF["ODOM_SPEED_Y"])),
        mouse_odom=(_f32(data, _OFF["MOUSE_ODOM_X"]), _f32(data, _OFF["MOUSE_ODOM_Y"])),
        mouse_vel=(_f32(data, _OFF["MOUSE_VEL_X"]), _f32(data, _OFF["MOUSE_VEL_Y"])),
        steering_angle=steering_angle,
        steering_motor_temperature=steering_motor_temperature,
        values=values,
        machine_type=machine,
        sync_valid=sync_valid,
        # 温度と電圧が全て 0 のパケットは G474 のリセット直後の値
        boot_like=all(t == 0 for t in temperature)
        and voltage[0] == 0.0
        and voltage[1] == 0.0,
    )


@dataclass
class WatchStats:
    received: int = 0
    bad_sync: int = 0
    last_rx: float | None = None
    last_feedback: Feedback | None = None
    silent_since: float | None = None
    _second_count: int = 0
    _second_bad: int = 0
    _second_start: float = dc_field(default_factory=time.time)

    def rate(self) -> float:
        elapsed = time.time() - self._second_start
        return self._second_count / elapsed if elapsed > 0 else 0.0


class FeedbackWatcher:
    """1 機体ぶんのフィードバックを購読する背景スレッド。

    無音・復帰・リセット直後を検出して on_event へ渡す。購読は専用ソケットで
    行うので、crane_robot_receiver の購読とは競合しない。
    """

    SILENCE_S = 1.5

    def __init__(
        self,
        robot_id: int,
        *,
        interface_ip: str | None = None,
        on_event: Callable[[str, str, dict], None] | None = None,
    ) -> None:
        self.robot_id = robot_id
        self.cm4_host, self.cm4_port = subscribe_endpoint(robot_id)
        self.port = 0  # 受信ポート（start() 後に確定）
        self._interface_ip = interface_ip
        self._on_event = on_event or (lambda kind, message, fields: None)
        self.stats = WatchStats()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sock: socket.socket | None = None

    def start(self) -> None:
        self._sock = open_feedback_socket(self._interface_ip)
        self.port = self._sock.getsockname()[1]
        self._subscribe()
        self._thread = threading.Thread(
            target=self._run, name=f"feedback-{self.robot_id}", daemon=True
        )
        self._thread.start()
        self._on_event(
            "WATCH_START",
            f"robot {self.robot_id}: {self.cm4_host}:{self.cm4_port} を購読（受信 UDP {self.port}）",
            {
                "robot_id": self.robot_id,
                "cm4_host": self.cm4_host,
                "cm4_port": self.cm4_port,
                "port": self.port,
            },
        )

    def _subscribe(self, ttl_s: int = SUBSCRIBE_TTL_S) -> None:
        if self._sock is None:
            return
        try:
            self._sock.sendto(
                build_subscribe_packet(ttl_s), (self.cm4_host, self.cm4_port)
            )
        except OSError:
            pass  # 経路が無い間は次の更新で再試行する

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        if self._sock:
            self._subscribe(0)  # 解除
            self._sock.close()
            self._sock = None

    def _run(self) -> None:
        assert self._sock is not None
        last_rate_report = time.time()
        next_renew = time.time() + SUBSCRIBE_RENEW_S
        while not self._stop.is_set():
            if time.time() >= next_renew:
                self._subscribe()
                next_renew = time.time() + SUBSCRIBE_RENEW_S
            try:
                data, _addr = self._sock.recvfrom(2048)
            except TimeoutError:
                self._check_silence()
                continue
            except OSError:
                break

            now = time.time()
            if len(data) != L.FEEDBACK_SIZE:
                self.stats.bad_sync += 1
                continue

            feedback = decode_feedback(data)
            if not feedback.sync_valid:
                # 同期バイトまたは CRC が不正。
                self.stats.bad_sync += 1
                self.stats._second_bad += 1
                continue

            if self.stats.silent_since is not None:
                self._on_event(
                    "RESUME",
                    f"robot {self.robot_id}: {now - self.stats.silent_since:.2f}s の無音から復帰",
                    {
                        "robot_id": self.robot_id,
                        "silence_s": round(now - self.stats.silent_since, 3),
                    },
                )
                self.stats.silent_since = None
            if feedback.boot_like:
                self._on_event(
                    "BOOT_LIKE",
                    f"robot {self.robot_id}: 温度・電圧が全て 0（G474 リセット直後）",
                    {"robot_id": self.robot_id},
                )

            self.stats.received += 1
            self.stats._second_count += 1
            self.stats.last_rx = now
            self.stats.last_feedback = feedback

            if now - last_rate_report >= 1.0:
                self._on_event(
                    "RATE",
                    f"robot {self.robot_id}: {self.stats.rate():.0f} pkt/s bad_sync={self.stats._second_bad}",
                    {
                        "robot_id": self.robot_id,
                        "rate": round(self.stats.rate(), 1),
                        "bad_sync": self.stats._second_bad,
                        "counter": feedback.counter,
                        "voltage": list(feedback.voltage),
                    },
                )
                last_rate_report = now
                self.stats._second_count = 0
                self.stats._second_bad = 0
                self.stats._second_start = now

    def _check_silence(self) -> None:
        now = time.time()
        if self.stats.last_rx is None:
            return
        if (
            self.stats.silent_since is None
            and now - self.stats.last_rx > self.SILENCE_S
        ):
            self.stats.silent_since = self.stats.last_rx
            self._on_event(
                "SILENCE",
                f"robot {self.robot_id}: {self.SILENCE_S}s 以上パケットが来ない",
                {"robot_id": self.robot_id, "last_rx": round(self.stats.last_rx, 3)},
            )
