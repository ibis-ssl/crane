#!/usr/bin/env python3
"""PassPlan と役割割当を JSONL へ記録する sidecar プロセス。

なぜ別プロセスなのか
--------------------
シナリオテストの venv (`scenario_test_env`) は `include-system-site-packages = false`
なので、pytest 側から rclpy は import できない。venv を作り直して ROS を見せる案は、
rcst が `protobuf<=3.20` を pin しているのに対し ROS 2 Jazzy が別の protobuf を
持ち込むため衝突しうる。

一方 bag による後追い解析も使えない。`scripts/scenario_test/run_test.sh` は
**pytest が終わってから** crane を停止するので、テスト実行中に bag は閉じていない。

そこで「システム python + ROS 環境で走る別プロセスが JSONL を書き、pytest は素の
ファイル I/O で読む」形にする。venv には一切触らず、pytest 内でリアルタイムに
assert できる。`inject_feedback.py` / `dump_ibis_packets.py` と同じ「ROS 外チャネル」系統。

何を記録するのか
----------------
攻撃セッションが `/pass_plan` で配信する「確定したパス」と、その終わり方（中断の理由）、
実際の役割割当を残す。

時刻は `time.time()`（壁時計）で打つ。pytest 側のキック検出も同じ壁時計を使うので、
キック時点の計画スナップショットをそのまま突き合わせられる。
"""

import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from robocup_ssl_msgs.msg import TrackedFrame

from crane_msgs.msg import (
    PassPlan,
    RobotCommands,
    RobotSelectResults,
    WorldModel,
)

STATE_NAMES = {
    PassPlan.STATE_INACTIVE: "INACTIVE",
    PassPlan.STATE_COMMITTED: "COMMITTED",
    PassPlan.STATE_KICKED: "KICKED",
    PassPlan.STATE_COMPLETED: "COMPLETED",
    PassPlan.STATE_ABORTED: "ABORTED",
}

# 役割割当のうち、PassPlan の成立に直接関わるもの。
WATCHED_SESSIONS = ("attacker_skill",)
# ボールを記録し始める速度 [m/s]。静止中は書かない（JSONL が膨れる）。
BALL_LOG_MIN_SPEED = 0.3
# 静止中でも、最後の記録からこれだけ動いたら書く [m]（小突きを残す）
BALL_LOG_MIN_MOVE = 0.02
# ロボットの位置を記録する間隔 [s]
ROBOT_LOG_INTERVAL = 0.1
# slack を記録する間隔 [s]。/world_model は高レートなので間引く。
SLACK_LOG_INTERVAL = 0.1


def _finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


def _in_box(x: float, y: float, box: tuple) -> bool:
    """box = (min_x, min_y, max_x, max_y)。境界は内側として扱う。"""
    min_x, min_y, max_x, max_y = box
    return min_x <= x <= max_x and min_y <= y <= max_y


class PassPlanRecorder(Node):
    def __init__(self, out_path: str):
        super().__init__("pass_plan_recorder")
        # ノードが生きている間ずっと書き続ける。destroy_node() で閉じる。
        self._out = open(out_path, "a", buffering=1, encoding="utf-8")  # noqa: SIM115
        self._last_plan_key = None
        self._world_model_seen = False
        self._last_assign_key = None

        # /world_model は depth 1 で publish される（world_model_publisher.cpp）。
        # 記録側は最新値だけ見られればよいので合わせる。
        world_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            WorldModel, "/world_model", self._on_world_model, world_qos
        )
        self.create_subscription(PassPlan, "/pass_plan", self._on_pass_plan, 10)
        self.create_subscription(
            RobotSelectResults, "/robot_select_results", self._on_select_results, 10
        )
        # Tracker のキック検出。crane 本体は tracked_frame を内部で parse するだけで
        # ROS には出さないので、robocup_ssl_comm の tracker_node を併走させて拾う
        # （起動は pass_plan_log._RecorderProcess）。
        self.create_subscription(
            TrackedFrame, "/tracked_frame", self._on_tracked_frame, 10
        )
        # スキルが指令に載せる planning factor（スキル名 → 状態名など）。
        # ロボットがどの状態で動いていたかを、指令から読み取る。
        self.create_subscription(
            RobotCommands, "/control_targets", self._on_control_targets, 10
        )
        self._last_factors: dict = {}
        self._last_kick_commands: dict = {}
        self._last_ball_pos = (math.inf, math.inf)
        self._last_situation = None
        self._last_robots_time = 0.0
        self._last_slack_time = 0.0
        self._last_kick_stamp = None
        self._emit({"kind": "meta", "event": "recorder_started"})

    # ─── 出力 ────────────────────────────────────────────────────────────────

    def _emit(self, record: dict) -> None:
        record["t"] = time.time()
        self._out.write(json.dumps(record, ensure_ascii=False) + "\n")

    # ─── /world_model ────────────────────────────────────────────────────────

    def _on_world_model(self, msg: WorldModel) -> None:
        if not self._world_model_seen:
            self._world_model_seen = True
            self._emit({"kind": "meta", "event": "world_model_observed"})
        self._record_situation(msg)
        self._record_robots(msg)
        self._record_ball(msg)
        self._record_slack(msg)

    # ─── /pass_plan ──────────────────────────────────────────────────────────

    def _on_pass_plan(self, plan: PassPlan) -> None:
        # 高レートで届くので、変化したときだけ書く
        point = plan.receive_point
        key = (
            int(plan.plan_id),
            int(plan.state),
            int(plan.kicker_id),
            int(plan.receiver_id),
            round(float(point.x), 3),
            round(float(point.y), 3),
            round(float(plan.kick_speed), 2),
        )
        if key == self._last_plan_key:
            return
        self._last_plan_key = key
        self._emit(
            {
                "kind": "plan",
                "plan_id": int(plan.plan_id),
                "state": int(plan.state),
                "state_name": STATE_NAMES.get(
                    int(plan.state), f"UNKNOWN({plan.state})"
                ),
                "end_reason": plan.end_reason,
                "kicker_id": int(plan.kicker_id),
                "receiver_id": int(plan.receiver_id),
                "receive_point": {"x": float(point.x), "y": float(point.y)},
                "kick_speed": float(plan.kick_speed),
                "score": float(plan.score),
                "ball_travel_time": float(plan.ball_travel_time),
                "receiver_travel_time": float(plan.receiver_travel_time),
            }
        )

    def _record_situation(self, msg: WorldModel) -> None:
        """play_switcher が決めた試合状況を、変化したときだけ記録する。"""
        situation = msg.play_situation
        if situation.command.value == self._last_situation:
            return
        self._last_situation = situation.command.value
        self._emit(
            {
                "kind": "situation",
                "name": situation.command.name,
                "reason": situation.reason_text,
            }
        )

    def _record_robots(self, msg: WorldModel) -> None:
        """crane の見ているロボットとボールの位置を、一定の間隔で記録する。"""
        now = time.time()
        if now - self._last_robots_time < ROBOT_LOG_INTERVAL:
            return
        self._last_robots_time = now

        def positions(robots) -> dict:
            return {
                int(r.id): (round(float(r.pose.x), 3), round(float(r.pose.y), 3))
                for r in robots
                if r.available_tracker or r.available_vision
            }

        ball = msg.ball_info.position
        self._emit(
            {
                "kind": "robots",
                "ball": (round(float(ball.x), 3), round(float(ball.y), 3)),
                "ours": positions(msg.robot_info_ours),
                "theirs": positions(msg.robot_info_theirs),
            }
        )

    def _record_ball(self, msg: WorldModel) -> None:
        """動いている間のボール速度を記録する。キック初速の較正に使う。

        pytest 側は vision の位置差分でしか速度を測れず、0.08 秒窓の差分では
        減速度の推定が 0.7 設定に対して 1.3〜2.9 とばらついた。world_model の
        ball_info はこれより素性が良い。tracker がボールを見えている間は
        tracker の推定値がそのまま入り（world_model_data_provider.cpp の
        updateBallInfo）、見えていないときだけ vision 由来になる。

        静止中は、位置が変わったときだけ書く（JSONL が膨れる）。しきい値は
        「転がっている」と言える下限に置く。
        """
        ball = msg.ball_info
        speed = math.hypot(float(ball.velocity.x), float(ball.velocity.y))
        position = (float(ball.position.x), float(ball.position.y))
        moved = math.dist(position, self._last_ball_pos)
        if speed < BALL_LOG_MIN_SPEED and moved < BALL_LOG_MIN_MOVE:
            return
        self._last_ball_pos = position
        self._emit(
            {
                "kind": "ball",
                "ros_time": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                "x": round(float(ball.position.x), 4),
                "y": round(float(ball.position.y), 4),
                "z": round(float(ball.position.z), 4),
                "speed": round(speed, 4),
                "detected": bool(ball.detected),
                "command": int(msg.play_situation.command.value),
            }
        )

    def _record_slack(self, msg: WorldModel) -> None:
        """動いているボールに対する、味方と敵の slack（先着の余裕）を記録する。

        min は「先に着ける最初の点」、max は「余裕が最大の点」。
        valid は項目のあるビルドでだけ記録する。無いビルドでは None にする。
        その場合、先に着ける点がないロボットは slack 0 として配信されている。
        """
        ball = msg.ball_info
        if (
            math.hypot(float(ball.velocity.x), float(ball.velocity.y))
            < BALL_LOG_MIN_SPEED
        ):
            return
        now = time.time()
        if now - self._last_slack_time < SLACK_LOG_INTERVAL:
            return
        self._last_slack_time = now

        def point(p) -> dict:
            valid = getattr(p, "valid", None)
            return {
                "valid": None if valid is None else bool(valid),
                "slack": round(float(p.slack_time), 3),
                "x": round(float(p.x), 3),
                "y": round(float(p.y), 3),
            }

        def team(slacks) -> dict:
            return {
                int(s.id): {"min": point(s.min), "max": point(s.max)} for s in slacks
            }

        self._emit(
            {
                "kind": "slack",
                "ours": team(msg.game_analysis.our_slack),
                "theirs": team(msg.game_analysis.their_slack),
            }
        )

    # ─── /control_targets ────────────────────────────────────────────────────

    def _on_control_targets(self, msg: RobotCommands) -> None:
        """各ロボットの planning factor とキック指令を、変化したときだけ記録する。"""
        for command in msg.robot_commands:
            self._record_kick_command(command)
            factors = {f.name: f.value for f in command.planning_factors}
            robot_id = int(command.robot_id)
            if self._last_factors.get(robot_id) == factors:
                continue
            self._last_factors[robot_id] = factors
            self._emit({"kind": "factors", "robot": robot_id, "factors": factors})

    def _record_kick_command(self, command) -> None:
        config = command.local_planner_config
        kick = {
            "armed": bool(config.kick_power_override or command.kick_power > 0.0),
            "chip": bool(command.chip_enable),
            "power": round(float(command.kick_power), 2),
            "speed": round(float(config.target_kick_ball_speed), 2),
            "chip_distance": round(float(config.target_chip_distance), 2),
        }
        robot_id = int(command.robot_id)
        if self._last_kick_commands.get(robot_id) == kick:
            return
        self._last_kick_commands[robot_id] = kick
        self._emit({"kind": "kick_command", "robot": robot_id, **kick})

    # ─── /tracked_frame ──────────────────────────────────────────────────────

    def _on_tracked_frame(self, msg: TrackedFrame) -> None:
        """Tracker が検出したキックを記録する。

        pytest 側の自前検出は「ボール速度がしきい値を越えた」「一番近い味方が
        居る」「そのロボットから離れていく」の合成で、しきい値の置き方次第で
        ドリブルの小突きを拾ったり、実際のパスを取り逃したりする。Tracker は
        蹴ったロボットの ID・初速・キック時刻をそのまま持っているので、
        推定を挟まずに済む。

        ただしこの情報を出すかどうかは tracked_frame の生成側（autoref）次第
        なので、来ない可能性を前提に「来たら記録する」だけにして、判定を
        これに依存させない。両方を出力して突き合わせてから乗り換える。
        """
        # has_field の既定値は 255（全ビット立ち）なので、フラグだけでは
        # 「生成側が入れた」ことを意味しない。実値でも守る。
        if not msg.has_field & msg.KICKED_BALL_FIELD_SET:
            return
        kicked = msg.kicked_ball
        stamp = float(kicked.start_timestamp)
        if stamp <= 0.0 or stamp == self._last_kick_stamp:
            return
        self._last_kick_stamp = stamp
        has_robot = bool(kicked.has_field & kicked.ROBOT_ID_FIELD_SET)
        self._emit(
            {
                "kind": "tracker_kick",
                "start_timestamp": stamp,
                "x": round(float(kicked.pos.x), 4),
                "y": round(float(kicked.pos.y), 4),
                "vx": round(float(kicked.vel.x), 4),
                "vy": round(float(kicked.vel.y), 4),
                # z が立っていればチップ。直進パスと区別できる。
                "vz": round(float(kicked.vel.z), 4),
                "speed": round(math.hypot(float(kicked.vel.x), float(kicked.vel.y)), 4),
                "robot_id": int(kicked.robot_id.id) if has_robot else None,
                "team": int(kicked.robot_id.team.value) if has_robot else None,
            }
        )

    # ─── /robot_select_results ───────────────────────────────────────────────

    def _on_select_results(self, msg: RobotSelectResults) -> None:
        """役割割当。確定したパスの 2 台がそろったかを直接答える。"""
        sessions = {r.name: [int(i) for i in r.selected_robots] for r in msg.results}
        key = tuple(sorted((name, tuple(ids)) for name, ids in sessions.items()))
        if key == self._last_assign_key:
            return
        self._last_assign_key = key
        self._emit(
            {
                "kind": "assign",
                "watched": {name: sessions.get(name, []) for name in WATCHED_SESSIONS},
                "sessions": sessions,
            }
        )

    def destroy_node(self) -> bool:
        self._emit({"kind": "meta", "event": "recorder_stopped"})
        self._out.close()
        return super().destroy_node()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, help="JSONL の出力先")
    args = parser.parse_args()

    rclpy.init()
    node = PassPlanRecorder(args.out)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
