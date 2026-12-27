#!/usr/bin/env python3
"""走行試験をシミュレータで行うための準備: 対象機だけをフィールドに残し、開始位置へ置く。

実機の試験はほかの機体がいないコートで行うので、残りの機体は取り除き、ボールは遠くへ置く。
--referee では配置はせず、実機の試験と同じ審判の信号（FORCE_START、対象チームが +x 側）を流し続ける。

FORCE_START が実機のネットワークへ出ないよう、lo 以外のインターフェースがある環境では何も送らずに終わる。
scripts/sim_bench/run_isolated.sh から使うこと。
"""

import argparse
import math
import socket
import sys
import time

from rcst.proto import ssl_gc_referee_message_pb2 as referee_proto
from rcst.proto import ssl_simulation_control_pb2 as sim_control
from rcst.proto import ssl_vision_detection_pb2  # noqa: F401  proto の依存を先に読む

SIM_CONTROL_PORT = 10300
ROBOTS_PER_TEAM = 11
REFEREE_ADDRESS = ("224.5.23.1", 11003)


def build(robot_id: int, team: str, x: float, y: float, theta_deg: float, ball):
    command = sim_control.SimulatorCommand()
    teams = {"yellow": 1, "blue": 2}  # RobotId.team
    for name, value in teams.items():
        for i in range(ROBOTS_PER_TEAM):
            tele = command.control.teleport_robot.add()
            tele.id.id = i
            tele.id.team = value
            if name == team and i == robot_id:
                tele.present = True
                tele.x, tele.y = x, y
                tele.orientation = math.radians(theta_deg)
                tele.v_x = tele.v_y = tele.v_angular = 0.0
            else:
                tele.present = False
    command.control.teleport_ball.x, command.control.teleport_ball.y = ball
    command.control.teleport_ball.vx = command.control.teleport_ball.vy = 0.0
    return command


def send_referee(team: str) -> None:
    """審判の信号を 20 Hz で流し続ける。止められるまで戻らない。"""
    message = referee_proto.Referee()
    message.stage = referee_proto.Referee.NORMAL_FIRST_HALF
    message.command = referee_proto.Referee.FORCE_START
    message.command_counter = 1
    message.command_timestamp = int(time.time() * 1e6)
    for name, info in (("yellow", message.yellow), ("blue", message.blue)):
        info.name = "ibis" if name == team else "Unknown"
        info.score = info.red_cards = info.yellow_cards = 0
        info.timeouts, info.timeout_time, info.goalkeeper = 4, 300000000, 0
        info.max_allowed_bots = ROBOTS_PER_TEAM
    message.blue_team_on_positive_half = team == "blue"
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        while True:
            message.packet_timestamp = int(time.time() * 1e6)
            sock.sendto(message.SerializeToString(), REFEREE_ADDRESS)
            time.sleep(0.05)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--robot-id", type=int, default=8)
    ap.add_argument("--team", choices=["yellow", "blue"], default="yellow")
    ap.add_argument("--x", type=float, default=0.9)
    ap.add_argument("--y", type=float, default=0.45)
    ap.add_argument("--theta-deg", type=float, default=0.0)
    ap.add_argument("--ball", type=float, nargs=2, default=[-1.0, -0.7])
    ap.add_argument("--referee", action="store_true", help="審判の信号を流し続ける")
    args = ap.parse_args()
    external = [name for _, name in socket.if_nameindex() if name != "lo"]
    if external:
        sys.exit(
            f"error: 外部のインターフェース {external} があるので送信しません。"
            "scripts/sim_bench/run_isolated.sh から実行してください"
        )
    if args.referee:
        send_referee(args.team)
    packet = build(args.robot_id, args.team, args.x, args.y, args.theta_deg, args.ball)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.sendto(packet.SerializeToString(), ("127.0.0.1", SIM_CONTROL_PORT))
    print(f"配置: {args.team} {args.robot_id} -> ({args.x}, {args.y})", file=sys.stderr)


if __name__ == "__main__":
    main()
