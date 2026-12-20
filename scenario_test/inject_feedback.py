#!/usr/bin/env python3
"""合成したロボット feedback パケットを crane_robot_receiver へ注入するツール。

128 バイトのパケットレイアウトの正本は実機ファームウェア
(G474_Orion_main の `Core/Src/ai_comm.c` sendRobotInfo()) であり、
`crane_robot_receiver/include/crane_robot_receiver/robot_feedback_protocol.hpp`
はその crane 側の対応表である。
注入するパケットは crane の受信側ではなく実機の送信側に合わせること。

cm4_sim がまだ無くても、crane 側の feedback 受信経路だけを検証できる。

新構成（CM4 in the loop）の検証::

    # 端末1: crane を起動する（sim:=true は購読 unicast、受信 50900+id）
    ros2 launch crane_bringup crane.launch.xml sim:=true
    # 端末2
    python3 scenario_test/inject_feedback.py --robot-id 0
    # 端末3
    ros2 topic echo /robot_feedback --once

既定の送信先は 127.0.0.1:50900+id（sim の crane 受信ポート）。実機構成のポートへ送るときは --port-base 50100。

crane_robot_receiver は受信から 100ms より古いデータを配列に入れないので、
--rate は既定の 125Hz のまま流し続けること。
"""

from __future__ import annotations

import argparse
import math
import socket
import struct
import sys
import time

PACKET_SIZE = 128

# --- パケットオフセット（正本は ibis-ssl/specs の common/feedback_packet.md） ---
SYNC_0 = 0
SYNC_1 = 1
CRC = 2  # CRC-8/ATM。対象は byte 3..127
COUNTER = 3
ERROR_ID = 5
YAW_ANGLE = 13
BALL_DETECTION_0 = 17
DIFF_ANGLE = 20
VOLTAGE_0 = 24
KICK_STATE = 28
TEMP_FET = 29
VOLTAGE_1 = 32
MOUSE_ODOM_X = 36
MOUSE_ODOM_Y = 40
MOUSE_VEL_X = 44
MOUSE_VEL_Y = 48
MOTOR_CURRENT_0 = 56
TEMP_MOTOR_0 = 60
STEERING_ANGLE_0 = 100
TEMP_STEERING_MOTOR_0 = 108
ODOM_X = 112
ODOM_Y = 116
ODOM_SPEED_X = 120
ODOM_SPEED_Y = 124

SYNC_0_VALUE = 0xAB
SYNC_1_ORION = 0xEA
SYNC_1_4WS = 0xEB
SYNC_1_VALUE = SYNC_1_ORION


def crc8(data: bytes) -> int:
    """CRC-8/ATM（多項式 0x07、初期値 0、反転なし）。"""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def put_float(buf: bytearray, offset: int, value: float) -> None:
    """受信側は memcpy で読むのでネイティブ（リトルエンディアン）の float32。"""
    struct.pack_into("<f", buf, offset, value)


def build_packet(
    counter: int,
    x: float,
    y: float,
    yaw: float,
    vx: float,
    vy: float,
    machine_type: str = "orion",
) -> bytes:
    buf = bytearray(PACKET_SIZE)
    buf[SYNC_0] = SYNC_0_VALUE
    buf[SYNC_1] = SYNC_1_4WS if machine_type == "4ws" else SYNC_1_ORION
    buf[COUNTER] = counter & 0xFF

    put_float(buf, YAW_ANGLE, yaw)
    put_float(buf, VOLTAGE_0, 24.0)
    put_float(buf, VOLTAGE_1, 24.0)
    put_float(buf, DIFF_ANGLE, 0.0)

    put_float(buf, ODOM_X, x)
    put_float(buf, ODOM_Y, y)
    put_float(buf, ODOM_SPEED_X, vx)
    put_float(buf, ODOM_SPEED_Y, vy)

    put_float(buf, MOUSE_ODOM_X, x)
    put_float(buf, MOUSE_ODOM_Y, y)
    put_float(buf, MOUSE_VEL_X, vx)
    put_float(buf, MOUSE_VEL_Y, vy)

    buf[BALL_DETECTION_0] = 0
    buf[KICK_STATE] = 0
    # error_id = 0（エラーなし）
    buf[ERROR_ID] = 0
    for i in range(4):
        buf[MOTOR_CURRENT_0 + i] = 5  # 0.5A 相当（scale 10）
    for i in range(4):
        buf[TEMP_MOTOR_0 + i] = 30
    buf[TEMP_FET] = 30
    for i in range(4):
        # 0 rad の符号化値 0x7FFF（上位バイト先行）
        buf[STEERING_ANGLE_0 + 2 * i] = 0x7F
        buf[STEERING_ANGLE_0 + 2 * i + 1] = 0xFF
        buf[TEMP_STEERING_MOTOR_0 + i] = 30 if machine_type == "4ws" else 0

    # CRC は全ペイロードの確定後に書く
    buf[CRC] = crc8(bytes(buf[COUNTER:]))
    return bytes(buf)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--robot-id",
        type=int,
        action="append",
        default=None,
        help="対象ロボットID（複数指定可）。既定は 0",
    )
    parser.add_argument(
        "--multicast-base",
        default="224.5.20",
        help="multicast アドレスのベース (default: 224.5.20)",
    )
    parser.add_argument(
        "--ip-offset",
        type=int,
        default=100,
        help="最終オクテットのオフセット (default: 100)",
    )
    parser.add_argument(
        "--port-base",
        type=int,
        default=50900,
        help="ポートのベース (default: 50900 = sim の crane 受信ポート基準。実機構成は 50100)",
    )
    parser.add_argument(
        "--multicast",
        action="store_true",
        help="旧方式: multicast で送る。feedback は購読 unicast に移行したので crane は受信しない",
    )
    parser.add_argument(
        "--rate", type=float, default=125.0, help="送信レート Hz (default: 125)"
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=10.0,
        help="送信時間 秒 (0: Ctrl-C まで, default: 10)",
    )
    parser.add_argument("--ttl", type=int, default=1, help="multicast TTL (default: 1)")
    parser.add_argument(
        "--multicast-if",
        default="127.0.0.1",
        help="multicast 送出インタフェースの IP (default: 127.0.0.1)。"
        "既定ではループバックに固定し Wi-Fi/LAN への漏洩を防ぐ。"
        "実機ネットワークへ流したい場合はそのインタフェースの IP を指定する",
    )
    parser.add_argument(
        "--moving",
        action="store_true",
        help="位置を円運動させる（静止値ではなく変化を見たいとき）",
    )
    parser.add_argument(
        "--machine-type",
        choices=("orion", "4ws"),
        default="orion",
        help="機種別同期バイトの指定 (orion=0xEA, 4ws=0xEB, default: orion)",
    )
    args = parser.parse_args()

    robot_ids = args.robot_id if args.robot_id else [0]

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if args.multicast:
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, args.ttl)
        # 同一ホストの受信プロセスへ届かせる
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        # 送出インタフェースを明示する。指定しないと OS の既定ルート（Wi-Fi に
        # なりうる）が選ばれ、224.5.20.x が AP へ漏れる。ルーティング設定に
        # 依存せずソケット単位で固定するため、発生源での封じ込めになる。
        sock.setsockopt(
            socket.IPPROTO_IP,
            socket.IP_MULTICAST_IF,
            socket.inet_aton(args.multicast_if),
        )

    targets = []
    for rid in robot_ids:
        if not args.multicast:
            addr = "127.0.0.1"
        else:
            addr = f"{args.multicast_base}.{rid + args.ip_offset}"
        targets.append((rid, addr, args.port_base + rid))

    cast_kind = "multicast" if args.multicast else "unicast"
    for rid, addr, port in targets:
        print(f"robot {rid} -> {addr}:{port} ({cast_kind})")
    duration_text = "infinite" if args.duration == 0 else f"{args.duration:.1f} s"
    print(f"rate={args.rate:.1f} Hz duration={duration_text}")

    period = 1.0 / args.rate if args.rate > 0 else 0.008
    started = time.time()
    counter = 0
    sent = 0

    try:
        while True:
            now = time.time()
            elapsed = now - started
            if args.duration and elapsed >= args.duration:
                break

            if args.moving:
                x = 2.0 * math.cos(elapsed)
                y = 2.0 * math.sin(elapsed)
                vx = -2.0 * math.sin(elapsed)
                vy = 2.0 * math.cos(elapsed)
                yaw = math.atan2(vy, vx)
            else:
                x, y, vx, vy, yaw = -1.0, 0.5, 0.0, 0.0, 0.0

            packet = build_packet(
                counter, x, y, yaw, vx, vy, machine_type=args.machine_type
            )
            for _rid, addr, port in targets:
                sock.sendto(packet, (addr, port))
                sent += 1
            counter += 1

            sleep_for = period - (time.time() - now)
            if sleep_for > 0:
                time.sleep(sleep_for)
    except KeyboardInterrupt:
        print("\n(中断)")
    finally:
        sock.close()

    print(f"送信パケット数: {sent} ({time.time() - started:.1f} 秒)")
    print("crane 側で `ros2 topic echo /robot_feedback --once` を確認してください。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
