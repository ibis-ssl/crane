#!/usr/bin/env python3
"""機体の減速性能の同定: mode 3 の速度指令に厳密な等減速度のランプを与え、機体が追従できるかを測る。

制御則（CM4 の位置制御）を通さずに、指令（Main への速度）と実際の車速の関係だけを見る。
走行軸（既定 x。y=0 付近にカーペットの切れ目があるので、y=+0.45 のレーンを使う）へ v0 まで加速 → 短く保持 → 減速度 a で 0 までランプ、を a を変えて繰り返す。
指令と実速度は bag（/cm4_diagnostics の出力速度、/robot_feedback の odom_speed・mouse_vel、/world_model）から解析する。

使い方（crane を ROBOT_TEST セッションで起動した状態で。coordinator が対象機へ指令を出さないこと。
実機の一連の実行は run_identify.sh、集計は analyze_identify.py、図は plot_motion_radar.py）:
  identify_brake.py --robot-id 8 --v0 2.0 --a-up 4 6 8 --decels 4 6 8 10 \
      --headings 0 45 90 135 180 -135 -90 -45 --repeat 2 --start-side 1 --one-way
機体の向きを --headings で固定して x 軸を走るので、機体座標の方向（前後左右・斜め）別に測れる。

加速度上限（Main へ送る ACCELERATION_LIMIT）は launch の robot_acceleration.* で決まるので、
同定の間は ramp の最大値以上にしておく（例: acceleration:=8 deceleration_high:=8 deceleration_low:=8）。
安全: フィールド境界の外へ出そうなら即停止して終了する。
"""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node

from crane_msgs.msg import NamedFloat, RobotCommand, RobotCommands, WorldModel

# 既定はフィールド 2.29 x 1.63 m（壁は x=±1.145, y=±0.815）の SSL Div B 相当。別の広さは
# --x-limit / --y-limit / --start-x で変える。壁の手前 0.115 m を超えたら中止する。
# Tracker の遅れで検知は約 0.4 s 遅れるので、試験は端から 0.05 m の位置から始め、
# 予定の停止位置が反対側の限界より 0.19 m 以上手前になるようにする（a=2, v0=1.5 で走行 1.16 m）
X_LIMIT = 1.145 - 0.125
Y_LIMIT = 0.815 - 0.115
START_Y = 0.65
START_X = 0.9  # 開始端。Vision が悪い側があるなら、良い側の端から走る（--start-side）
HEADING_ABORT_DEG = 20.0  # 向きが基準からこれ以上ずれたら中止
MOVE_LAG_SEC = 0.25  # 位置合わせの移動で、指令から実速度が追従するまでの遅れ [s]


class BrakeIdentifier(Node):
    def __init__(self, robot_id: int, rate_hz: float, accel_limit: float):
        super().__init__("identify_brake")
        self.robot_id = robot_id
        self.x_limit = X_LIMIT
        self.y_limit = Y_LIMIT
        self.heading_abort_deg = HEADING_ABORT_DEG
        self.freeze_sec = (
            0.5  # 姿勢が変わらないまま、これ以上経ったら Vision の固まりとみなす
        )
        self.dt = 1.0 / rate_hz
        self.accel_limit = accel_limit
        self.pub = self.create_publisher(RobotCommands, "/robot_commands", 10)
        self.create_subscription(WorldModel, "/world_model", self._on_wm, 1)
        self.create_subscription(RobotCommands, "/robot_commands", self._on_cmds, 50)
        self.foreign_t = 0.0  # 自分以外が自機へ指令を出した最後の時刻
        self.pose = None  # (x, y, theta, vx, vy)
        self.available = False  # ビジョン・feedback ともに有効
        self.heading_ref = None  # 試験中に保つ機体の向き [rad]（フィールド座標）
        self.heading_aborted = (
            False  # 向きのずれで中止したとき True（次の向きへ進める）
        )
        self.max_heading_dev = 0.0  # 直近の run_profile での向きの最大ずれ [rad]
        self.aborted = False
        self.vision_lost = False  # 走行中に Vision が固まって停止したとき True

    def _on_cmds(self, m: RobotCommands) -> None:
        """自分（mode 3）以外が、自機を動かそうとする指令を出したら時刻を残す。

        coordinator は静止した機体へ「現在位置に留まる」位置指令（mode 1）を出し続けるので、
        目標が指令の現在位置の近く（0.15 m 以内）の保持指令は無視する。
        """
        for c in m.robot_commands:
            if c.robot_id != self.robot_id:
                continue
            mode = c.control_mode
            if mode == RobotCommand.POLAR_VELOCITY_TARGET_MODE:
                continue
            moving = True
            if mode == RobotCommand.POSITION_TARGET_MODE:
                if c.position_target_mode:
                    tg = c.position_target_mode[0]
                    # 指令が持つ現在位置と比べる（こちらの姿勢と比べると、動いている間は遅れ分で誤検知する）
                    d = math.hypot(
                        tg.target_x - c.current_pose.x, tg.target_y - c.current_pose.y
                    )
                    moving = d > 0.15
            elif mode == RobotCommand.SIMPLE_VELOCITY_TARGET_MODE:
                v = c.simple_velocity_target_mode
                moving = bool(v) and math.hypot(v[0].target_vx, v[0].target_vy) > 0.05
            if moving:
                self.foreign_t = time.time()

    def wait_vision(self, timeout: float = 15.0) -> bool:
        """Vision の姿勢が更新され、自機が有効に戻るまで待つ（0.5 s 続けて更新されたら復帰）。"""
        self.vision_lost = False
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.send(0.0, 0.0, stop=True)
            fresh = time.time() - getattr(self, "pose_change_t", 0.0) < 0.2
            if fresh and self.available:
                ok_since = getattr(self, "_vision_ok_since", None) or time.time()
                self._vision_ok_since = ok_since
                if time.time() - ok_since > 0.5:
                    self._vision_ok_since = None
                    return True
            else:
                self._vision_ok_since = None
            time.sleep(self.dt)
        return False

    def wait_quiet(self, quiet_sec: float = 2.0, timeout: float = 25.0) -> bool:
        """他の指令源が quiet_sec 続けて止むまで待つ。止まらなければ False（動かさない）。"""
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if (
                time.time() - max(self.foreign_t, t0) > quiet_sec
                and self.foreign_t != 0.0
            ):
                return True
            if self.foreign_t == 0.0 and time.time() - t0 > quiet_sec + 1.0:
                return True  # そもそも他の指令源がいない
        return False

    def _on_wm(self, m: WorldModel) -> None:
        for r in m.robot_info_ours:
            if r.id == self.robot_id:
                self.pose_t = time.time()  # world_model を受けた時刻
                new_xy = (
                    round(r.pose.x, 4),
                    round(r.pose.y, 4),
                    round(r.pose.theta, 4),
                )
                if new_xy != getattr(self, "_last_xy", None):
                    self._last_xy = new_xy
                    self.pose_change_t = time.time()  # 値が変わった時刻（固まり検知用）
                self.pose = (
                    r.pose.x,
                    r.pose.y,
                    r.pose.theta,
                    r.velocity.x,
                    r.velocity.y,
                )
                self.available = bool(r.available_vision and r.available_feedback)

    def wait_pose(self, timeout: float = 10.0) -> bool:
        """自機がビジョン・feedback とも有効になるまで待つ。無効のまま指令は送らない。"""
        t0 = time.time()
        while (
            not (self.pose is not None and self.available)
            and time.time() - t0 < timeout
        ):
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.pose is not None and self.available

    def send(self, speed: float, theta: float, stop: bool = False) -> None:
        """極座標の速度指令を 1 フレーム送る。"""
        x, y, th, vx, vy = self.pose
        c = RobotCommand()
        c.robot_id = self.robot_id
        c.control_mode = RobotCommand.POLAR_VELOCITY_TARGET_MODE
        c.current_pose.x, c.current_pose.y, c.current_pose.theta = x, y, th
        c.current_velocity.x, c.current_velocity.y = vx, vy
        c.target_theta = float(self.heading_ref if self.heading_ref is not None else th)
        c.stop_flag = stop
        c.omega_limit = 3.0  # 向きを変えるときも急に回さない [rad/s]
        c.local_planner_config.final_planned_max_velocity = NamedFloat(
            name="identify", value=3.0
        )
        c.local_planner_config.final_planned_max_acceleration = NamedFloat(
            name="identify", value=float(self.accel_limit)
        )
        from crane_msgs.msg import PolarVelocityTargetMode

        p = PolarVelocityTargetMode()
        p.target_velocity_r = float(speed)
        p.target_velocity_theta = float(theta)
        c.polar_velocity_target_mode.append(p)
        msg = RobotCommands()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.robot_commands.append(c)
        self.pub.publish(msg)

    def set_heading(self, heading: float, timeout: float = 8.0) -> bool:
        """その場で機体を heading [rad] へ向ける（3° 以内が 0.5 s 続くまで待つ）。

        120° 以上回すときは、180° 付近で回る向きが曖昧にならないよう 90° 手前を経由する。
        """
        gap = math.remainder(heading - self.pose[2], 2 * math.pi)
        if abs(gap) > math.radians(120) and timeout > 0:
            mid = self.pose[2] + math.copysign(math.pi / 2, gap)
            if not self.set_heading(math.remainder(mid, 2 * math.pi), timeout):
                return False
        self.heading_ref = heading
        t0 = time.time()
        ok_since = None
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.0)
            self.send(0.0, 0.0)
            err = abs(math.remainder(self.pose[2] - heading, 2 * math.pi))
            if err < math.radians(3.0):
                ok_since = ok_since or time.time()
                if time.time() - ok_since > 0.5:
                    return True
            else:
                ok_since = None
            time.sleep(self.dt)
        return False

    def in_bounds(self) -> bool:
        x, y = self.pose[0], self.pose[1]
        return abs(x) <= self.x_limit and abs(y) <= self.y_limit

    def run_profile(self, profile, theta: float, label: str) -> bool:
        """profile(t) -> 指令速度 [m/s]（正）を、フィールド座標の向き theta へ送る。

        終わったら True。境界逸脱で False（停止指令を出す）。
        """
        t0 = time.time()
        self.max_heading_dev = 0.0
        self.last_t0 = t0
        next_t = t0
        self.get_logger().info(
            f"[{label}] 開始 (x={self.pose[0]:+.2f}, y={self.pose[1]:+.2f})"
        )
        while True:
            now = time.time()
            t = now - t0
            v = profile(t)
            if v is None:
                return True
            rclpy.spin_once(self, timeout_sec=0.0)
            if time.time() - self.foreign_t < 0.3:
                self.get_logger().error("他の指令源が自機へ指令を出しています。中止")
                for _ in range(30):
                    self.send(0.0, theta, stop=True)
                    time.sleep(self.dt)
                self.aborted = True
                return False
            if (
                v > 0.3
                and time.time() - getattr(self, "pose_change_t", time.time())
                > self.freeze_sec
            ):
                # 動かしているのに姿勢が全く変わらない = Vision が固まっている。試験は無効
                self.get_logger().warning(
                    f"Vision の姿勢が {self.freeze_sec} s 以上固まっています。停止して回復を待ちます"
                )
                for _ in range(30):
                    self.send(0.0, theta, stop=True)
                    time.sleep(self.dt)
                self.vision_lost = True
                return False
            if self.heading_ref is not None:
                dev = abs(math.remainder(self.pose[2] - self.heading_ref, 2 * math.pi))
                self.max_heading_dev = max(self.max_heading_dev, dev)
                if dev > math.radians(self.heading_abort_deg):
                    self.get_logger().error(f"向きのずれ {math.degrees(dev):.0f}° 中止")
                    for _ in range(30):
                        self.send(0.0, theta, stop=True)
                        time.sleep(self.dt)
                    self.heading_aborted = True
                    return False
            if not self.in_bounds():
                self.get_logger().error(
                    f"境界逸脱 pose=({self.pose[0]:.2f},{self.pose[1]:.2f}) 中止"
                )
                for _ in range(30):
                    self.send(0.0, theta, stop=True)
                    time.sleep(self.dt)
                self.aborted = True
                return False
            self.send(v, theta)
            next_t += self.dt
            time.sleep(max(0.0, next_t - time.time()))

    def ramp_profile(self, v0: float, a_up: float, hold: float, a_dn: float):
        t_up = v0 / a_up
        t_hold_end = t_up + hold
        t_dn = v0 / a_dn

        def f(t: float):
            if t < t_up:
                return a_up * t
            if t < t_hold_end:
                return v0
            if t < t_hold_end + t_dn:
                return v0 - a_dn * (t - t_hold_end)
            if (
                t < t_hold_end + t_dn + 0.8
            ):  # 停止後の静止時間（実速度が 0 になるのを待つ）
                return 0.0
            return None

        return f


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--robot-id", type=int, default=8)
    ap.add_argument(
        "--x-limit", type=float, default=X_LIMIT, help="x の中止境界 |x| [m]"
    )
    ap.add_argument(
        "--y-limit", type=float, default=Y_LIMIT, help="y の中止境界 |y| [m]"
    )
    ap.add_argument(
        "--start-x", type=float, default=START_X, help="走行の開始端 |x| [m]"
    )
    ap.add_argument(
        "--heading-abort-deg",
        type=float,
        default=HEADING_ABORT_DEG,
        help="向きが基準からこれ以上ずれたら中止 [deg]",
    )
    ap.add_argument(
        "--move-lag",
        type=float,
        default=MOVE_LAG_SEC,
        help="位置合わせの移動で指令から実速度が追従するまでの遅れ [s]",
    )
    ap.add_argument(
        "--freeze-sec",
        type=float,
        default=0.5,
        help="Vision の固まりとみなす時間 [s]。ノイズの無いシミュレータでは静止中に姿勢が変わらないので延ばす",
    )
    ap.add_argument("--v0", type=float, default=1.5, help="ランプ前の巡航速度 [m/s]")
    ap.add_argument(
        "--a-up",
        type=float,
        nargs="+",
        default=[3.0],
        help="加速ランプの加速度 [m/s^2]（複数指定で加速性能を段階的に測る）",
    )
    ap.add_argument("--hold", type=float, default=0.15, help="巡航の保持時間 [s]")
    ap.add_argument("--decels", type=float, nargs="+", default=[2, 3, 4, 5])
    ap.add_argument(
        "--headings",
        type=float,
        nargs="+",
        default=[0.0, 90.0, 45.0],
        help="機体の向き [deg]（フィールド座標）。+x 走行は機体の -heading 方向への並進になる",
    )
    ap.add_argument(
        "--start-side",
        type=int,
        choices=[-1, 0, 1],
        default=0,
        help="開始端の x の符号。0 は今いる側。+1 なら +x 端から -x 向きに走る",
    )
    ap.add_argument(
        "--one-way",
        action="store_true",
        help="毎回同じ端から同じ向きにだけ走る（往復せず、試験後に開始端へ戻る）",
    )
    ap.add_argument("--trials-json", default="/tmp/identify_trials.json")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--rate-hz", type=float, default=100.0)
    ap.add_argument(
        "--axis",
        choices=["x", "y"],
        default="x",
        help="走行軸。y=0 にカーペットの切れ目があるので x が既定",
    )
    ap.add_argument(
        "--lane",
        type=float,
        default=0.45,
        help="走行軸と直交する座標（x 走行なら y）[m]。切れ目 y=0 を避ける",
    )
    ap.add_argument(
        "--accel-limit", type=float, default=8.0, help="Main へ送る加速度上限"
    )
    args = ap.parse_args()

    rclpy.init()
    node = BrakeIdentifier(args.robot_id, args.rate_hz, args.accel_limit)
    node.x_limit, node.y_limit = args.x_limit, args.y_limit
    node.heading_abort_deg = args.heading_abort_deg
    node.freeze_sec = args.freeze_sec
    if not node.wait_pose():
        print(
            "自機がビジョン・feedback とも有効になりません。指令は送らずに終了します",
            file=sys.stderr,
        )
        sys.exit(1)
    # coordinator 等が 8番機を動かしている間は、こちらからは何も送らず待つ（暴走対策）
    if not node.wait_quiet():
        print(
            "他の指令源が止まりません。指令は送らずに終了します"
            "（ROBOT_TEST セッションに入っているか確認）",
            file=sys.stderr,
        )
        sys.exit(1)
    import json

    trials: list[dict] = []

    def dump() -> None:
        with open(args.trials_json, "w") as f:
            json.dump(trials, f, ensure_ascii=False, indent=1)

    def move_to_x(target: float, tag: str) -> bool:
        """x 座標を target へ静かに寄せる（1.5 m/s² の台形、最高 0.7 m/s）。向きは参照のまま。"""
        for _ in range(8):
            gap = target - node.pose[0]
            if abs(gap) < 0.06:
                return True
            g = abs(gap)
            v = min(0.7, math.sqrt(g * 1.5))
            hold = (
                max(0.0, g - v * v / 1.5 - v * args.move_lag) / v
            )  # 指令の遅れ分を手前で止める
            theta = 0.0 if gap > 0 else math.pi
            if not node.run_profile(node.ramp_profile(v, 1.5, hold, 1.5), theta, tag):
                if node.vision_lost and node.wait_vision():
                    continue
                node.aborted = True
                return False
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.05)
        return True

    def move_to_lane(target: float) -> bool:
        for _ in range(8):
            gap = target - node.pose[1]
            if abs(gap) < 0.06:
                return True
            g = abs(gap)
            v = min(0.7, math.sqrt(g * 1.5))
            hold = (
                max(0.0, g - v * v / 1.5 - v * args.move_lag) / v
            )  # 指令の遅れ分を手前で止める
            theta = math.pi / 2 if gap > 0 else -math.pi / 2
            if not node.run_profile(
                node.ramp_profile(v, 1.5, hold, 1.5), theta, "lane"
            ):
                if node.vision_lost and node.wait_vision():
                    continue
                node.aborted = True
                return False
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.05)
        return True

    node.heading_ref = node.pose[2]  # まず今の向きを保ったままレーンへ寄せる
    if not move_to_lane(args.lane):
        sys.exit(2)
    side = float(args.start_side) or (-1.0 if node.pose[0] < 0 else 1.0)  # 開始端（x）
    idx = 0
    for hdeg in args.headings:
        if not node.set_heading(math.radians(hdeg)):
            print(f"向き {hdeg}° に合わせられません。中止します", file=sys.stderr)
            break
        for a, a_up in [(d, u) for u in args.a_up for d in args.decels]:
            for _ in range(args.repeat):
                # 試験の両方向（+x と -x）を交互に走る。機体の向きが固定なので、
                # +x と -x は機体座標で互いに逆向きの並進になる
                if not move_to_lane(args.lane) or not move_to_x(
                    side * args.start_x, "position"
                ):
                    node.aborted = True
                    break
                theta = math.pi if side > 0 else 0.0
                prof = node.ramp_profile(args.v0, a_up, args.hold, a)
                t_start = time.time()
                ok = node.run_profile(
                    prof, theta, f"h={hdeg:.0f}° up={a_up} decel={a} #{idx}"
                )
                trials.append(
                    {
                        "i": idx,
                        "heading_deg": hdeg,
                        "decel": a,
                        "a_up": a_up,
                        "global_theta": theta,
                        "body_dir_deg": math.degrees(
                            math.remainder(theta - math.radians(hdeg), 2 * math.pi)
                        ),
                        "t_start": t_start,
                        "t_brake_start": t_start + args.v0 / a_up + args.hold,
                        "max_heading_dev_deg": math.degrees(node.max_heading_dev),
                        "ok": ok,
                    }
                )
                trials[-1]["vision_lost"] = node.vision_lost
                dump()
                idx += 1
                if not ok:
                    if node.vision_lost and node.wait_vision():
                        continue  # この試行は無効。回復したら続ける（位置合わせから）
                    break
                if not args.one_way:
                    side = -side  # 試験後は反対の端側に居る
                for _ in range(20):
                    rclpy.spin_once(node, timeout_sec=0.05)
            if node.heading_aborted:
                # 向きが外れた。この向きの残りは打ち切り、次の向きへ進む
                node.heading_aborted = False
                break
            if node.aborted:
                break
        if node.aborted:
            break
    # 終了時は必ず停止指令を数フレーム送る
    for _ in range(30):
        node.send(0.0, 0.0, stop=True)
        time.sleep(node.dt)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
