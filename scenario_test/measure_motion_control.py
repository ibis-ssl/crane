#!/usr/bin/env python3
"""走行制御の定量ベンチマークスクリプト（直線・角回り・折り返し経路の計測と A/B 比較）。

前提:
  - erforce-sim と cm4-sim が起動済みであること
  - motion_benchmark.launch.xml（world_model_publisher / local_planner / ibis_sender / game_controller）が起動済みであること
"""

import argparse
import json
import math
import time
from collections.abc import Callable
from dataclasses import asdict, dataclass

import rclpy
from rclpy.node import Node
from rcst.communication import Communication

from crane_msgs.msg import PositionTargetMode, RobotCommand, RobotCommands


@dataclass
class TrialMetrics:
    scenario: str
    trial: int
    start_pos: list[float]
    goal_pos: list[float]
    overshoot_m: float
    settling_time_5cm_s: float | None
    final_error_m: float
    peak_speed_mps: float
    min_obstacle_dist_m: float
    corner_overshoot_m: float
    reverse_steps: int
    duration_s: float


def compute_5cm_settling_time(
    samples: list[tuple[float, float, float, float, float]],
    goal: tuple[float, float],
    move_start_t: float | None,
) -> float | None:
    """目標から 5 cm 以内に入り、以後出なくなるまでの経過時間 [s] を返す。"""
    if move_start_t is None or not samples:
        return None
    dists = [math.hypot(x - goal[0], y - goal[1]) for (_, x, y, _, _) in samples]
    # 末尾から逆順に 0.05 m を超える最後の点を探す
    last_outside_idx = -1
    for i in range(len(dists) - 1, -1, -1):
        if dists[i] > 0.05:
            last_outside_idx = i
            break
    if last_outside_idx == len(dists) - 1:
        return None
    settled_t = samples[last_outside_idx + 1][0]
    return max(0.0, settled_t - move_start_t)


class TargetPublisher(Node):
    def __init__(self) -> None:
        super().__init__("motion_benchmark_target_pub")
        self.pub = self.create_publisher(RobotCommands, "/control_targets", 10)

    def publish_target(
        self,
        robot_id: int,
        target_x: float,
        target_y: float,
        target_theta: float = 0.0,
        tolerance: float = 0.01,
        max_velocity: float = 6.0,
    ) -> None:
        msg = RobotCommands()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.is_yellow = True

        cmd = RobotCommand()
        cmd.robot_id = robot_id
        cmd.control_mode = RobotCommand.POSITION_TARGET_MODE
        cmd.target_theta = float(target_theta)
        cmd.local_planner_config.terminal_velocity = 0.0

        ptm = PositionTargetMode()
        ptm.target_x = float(target_x)
        ptm.target_y = float(target_y)
        ptm.position_tolerance = float(tolerance)
        ptm.speed_limit_at_target = 0.0
        cmd.position_target_mode.append(ptm)

        msg.robot_commands.append(cmd)
        self.pub.publish(msg)


def setup_straight_3m(
    comm: Communication,
) -> tuple[
    tuple[float, float],
    tuple[float, float],
    list[tuple[float, float]],
    Callable[[float, float], float],
]:
    start = (-1.5, 0.0)
    goal = (1.5, 0.0)
    obstacles: list[tuple[float, float]] = []
    comm.send_empty_world()
    comm.send_ball(-4.0, -2.5, 0.0)
    comm.send_yellow_robot(0, start[0], start[1], 0.0)

    def corner_metric(_x: float, _y: float) -> float:
        return 0.0

    return start, goal, obstacles, corner_metric


def setup_corner_90deg(
    comm: Communication,
) -> tuple[
    tuple[float, float],
    tuple[float, float],
    list[tuple[float, float]],
    Callable[[float, float], float],
]:
    # (-2.0, -0.6) から (+0.6, +1.2) へ移動。y = 0.2 に障害物壁を置き、x = +0.6 付近で 90 度近く曲がらせる。
    start = (-2.0, -0.6)
    goal = (0.6, 1.2)
    obstacles = [(-2.0, 0.2), (-1.5, 0.2), (-1.0, 0.2), (-0.5, 0.2), (0.0, 0.2)]
    comm.send_empty_world()
    comm.send_ball(-4.0, -2.5, 0.0)
    comm.send_yellow_robot(0, start[0], start[1], 0.0)
    for idx, (ox, oy) in enumerate(obstacles):
        comm.send_blue_robot(idx, ox, oy, 0.0)

    # 角を曲がるときに goal_x (0.6) を超えて +x 側へ飛び出した量を測る
    def corner_metric(x: float, y: float) -> float:
        return max(0.0, x - goal[0]) if y < goal[1] - 0.1 else 0.0

    return start, goal, obstacles, corner_metric


def setup_hairpin_150deg(
    comm: Communication,
) -> tuple[
    tuple[float, float],
    tuple[float, float],
    list[tuple[float, float]],
    Callable[[float, float], float],
]:
    # (-1.6, -0.5) から (-1.6, +0.5) へ移動。y = 0.0 の壁 (x = -1.8..-0.2) の右端を折り返す。
    start = (-1.6, -0.5)
    goal = (-1.6, 0.5)
    obstacles = [(-1.8, 0.0), (-1.4, 0.0), (-1.0, 0.0), (-0.6, 0.0), (-0.2, 0.0)]
    comm.send_empty_world()
    comm.send_ball(-4.0, -2.5, 0.0)
    comm.send_yellow_robot(0, start[0], start[1], 0.0)
    for idx, (ox, oy) in enumerate(obstacles):
        comm.send_blue_robot(idx, ox, oy, 0.0)

    # 折り返し先端 (x ≈ 0.1) より先 (+x 側) への飛び出し量を測る
    def corner_metric(x: float, _y: float) -> float:
        return max(0.0, x - 0.1)

    return start, goal, obstacles, corner_metric


SCENARIOS = {
    "straight_3m": setup_straight_3m,
    "corner_90deg": setup_corner_90deg,
    "hairpin_150deg": setup_hairpin_150deg,
}


def run_trial(
    comm: Communication,
    node: TargetPublisher,
    scenario_name: str,
    trial_idx: int,
    duration_s: float,
) -> TrialMetrics:
    start, goal, obstacles, corner_metric = SCENARIOS[scenario_name](comm)
    comm.change_referee_command("FORCE_START", 0.2)
    # 初期位置安定のため少し現在位置を目標として送る
    t_prep = time.monotonic()
    while time.monotonic() - t_prep < 0.4:
        node.publish_target(0, start[0], start[1], 0.0)
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(0.02)

    samples: list[tuple[float, float, float, float, float]] = []
    t0 = time.monotonic()
    move_start_t: float | None = None
    prev_pos: tuple[float, float] | None = None
    prev_t: float | None = None

    goal_dir_x = goal[0] - start[0]
    goal_dir_y = goal[1] - start[1]
    goal_dist = math.hypot(goal_dir_x, goal_dir_y)
    ux = goal_dir_x / goal_dist if goal_dist > 1e-6 else 1.0
    uy = goal_dir_y / goal_dist if goal_dist > 1e-6 else 0.0

    max_along_overshoot = 0.0
    peak_speed = 0.0
    min_obs_dist = 999.0
    max_corner_overshoot = 0.0
    reverse_steps = 0

    while True:
        now = time.monotonic()
        elapsed = now - t0
        if elapsed >= duration_s:
            break

        node.publish_target(0, goal[0], goal[1], 0.0)
        rclpy.spin_once(node, timeout_sec=0.0)

        world = comm.observer.get_world()
        yellow = world.get_yellow_robots().get(0)
        if yellow is not None:
            vx = 0.0
            vy = 0.0
            if prev_pos is not None and prev_t is not None and (now - prev_t) > 1e-4:
                dt = now - prev_t
                vx = (yellow.x - prev_pos[0]) / dt
                vy = (yellow.y - prev_pos[1]) / dt
            speed = math.hypot(vx, vy)
            if speed > 0.05 and move_start_t is None:
                move_start_t = elapsed
            peak_speed = max(peak_speed, speed)

            # 直線進行方向の行き過ぎ量（目標を通り過ぎた射影）
            along = (yellow.x - goal[0]) * ux + (yellow.y - goal[1]) * uy
            max_along_overshoot = max(max_along_overshoot, along)

            for ox, oy in obstacles:
                d = math.hypot(yellow.x - ox, yellow.y - oy)
                min_obs_dist = min(min_obs_dist, d)

            max_corner_overshoot = max(
                max_corner_overshoot, corner_metric(yellow.x, yellow.y)
            )

            # 直線移動での逆走（目標方向と逆向きに 0.1 m/s 以上動いた）をカウント
            if scenario_name == "straight_3m" and (vx * ux + vy * uy) < -0.15:
                reverse_steps += 1

            samples.append((elapsed, yellow.x, yellow.y, vx, vy))
            prev_pos = (yellow.x, yellow.y)
            prev_t = now

        time.sleep(0.016)  # ~62 Hz

    final_err = (
        math.hypot(samples[-1][1] - goal[0], samples[-1][2] - goal[1])
        if samples
        else float("nan")
    )
    settling = compute_5cm_settling_time(samples, goal, move_start_t)
    return TrialMetrics(
        scenario=scenario_name,
        trial=trial_idx,
        start_pos=list(start),
        goal_pos=list(goal),
        overshoot_m=round(max_along_overshoot, 4),
        settling_time_5cm_s=round(settling, 4) if settling is not None else None,
        final_error_m=round(final_err, 4),
        peak_speed_mps=round(peak_speed, 4),
        min_obstacle_dist_m=round(min_obs_dist, 4) if obstacles else -1.0,
        corner_overshoot_m=round(max_corner_overshoot, 4),
        reverse_steps=reverse_steps,
        duration_s=duration_s,
    )


def summarize(results: list[dict]) -> dict:
    by_scenario: dict[str, list[dict]] = {}
    for r in results:
        by_scenario.setdefault(r["scenario"], []).append(r)

    summary = {}
    for sc, items in by_scenario.items():
        settle_vals = [
            x["settling_time_5cm_s"]
            for x in items
            if x["settling_time_5cm_s"] is not None
        ]
        obs_vals = [
            x["min_obstacle_dist_m"] for x in items if x["min_obstacle_dist_m"] >= 0
        ]
        summary[sc] = {
            "trials": len(items),
            "avg_overshoot_m": round(
                sum(x["overshoot_m"] for x in items) / len(items), 4
            ),
            "max_overshoot_m": round(max(x["overshoot_m"] for x in items), 4),
            "avg_settling_time_5cm_s": (
                round(sum(settle_vals) / len(settle_vals), 4) if settle_vals else None
            ),
            "avg_final_error_m": round(
                sum(x["final_error_m"] for x in items) / len(items), 4
            ),
            "avg_peak_speed_mps": round(
                sum(x["peak_speed_mps"] for x in items) / len(items), 4
            ),
            "avg_corner_overshoot_m": round(
                sum(x["corner_overshoot_m"] for x in items) / len(items), 4
            ),
            "min_obstacle_dist_m": round(min(obs_vals), 4) if obs_vals else -1.0,
            "total_reverse_steps": sum(x["reverse_steps"] for x in items),
        }
    return summary


def compare_files(before_path: str, after_path: str) -> None:
    with open(before_path, encoding="utf-8") as f:
        before = json.load(f)["summary"]
    with open(after_path, encoding="utf-8") as f:
        after = json.load(f)["summary"]

    print(f"=== A/B COMPARISON: {before_path} vs {after_path} ===")
    for sc in sorted(set(before.keys()) & set(after.keys())):
        b = before[sc]
        a = after[sc]
        print(f"\n[{sc}]")
        for key in (
            "avg_overshoot_m",
            "max_overshoot_m",
            "avg_settling_time_5cm_s",
            "avg_corner_overshoot_m",
            "avg_final_error_m",
            "min_obstacle_dist_m",
            "avg_peak_speed_mps",
        ):
            bv = b.get(key)
            av = a.get(key)
            diff_str = ""
            if isinstance(bv, (int, float)) and isinstance(av, (int, float)):
                diff_str = f" (diff: {av - bv:+.4f})"
            print(f"  {key:26s}: {bv} -> {av}{diff_str}")


def main() -> None:
    parser = argparse.ArgumentParser(description="走行制御の定量ベンチマーク")
    parser.add_argument("--trials", type=int, default=3, help="シナリオごとの試行回数")
    parser.add_argument(
        "--scenarios",
        nargs="+",
        default=["straight_3m", "corner_90deg", "hairpin_150deg"],
        choices=sorted(SCENARIOS.keys()),
    )
    parser.add_argument(
        "--duration", type=float, default=5.0, help="1試行の計測時間 [s]"
    )
    parser.add_argument("--out", default="", help="出力 JSON パス")
    parser.add_argument(
        "--compare",
        nargs=2,
        metavar=("BEFORE_JSON", "AFTER_JSON"),
        help="2つの結果JSONを比較",
    )
    args = parser.parse_args()

    if args.compare:
        compare_files(args.compare[0], args.compare[1])
        return

    rclpy.init()
    node = TargetPublisher()
    comm = Communication(vision_port=10020, referee_port=11003)
    comm.start_thread()
    results: list[dict] = []
    try:
        for sc in args.scenarios:
            for t in range(args.trials):
                m = run_trial(comm, node, sc, t + 1, args.duration)
                d = asdict(m)
                results.append(d)
                print(
                    f"[{sc} #{t + 1}] overshoot={m.overshoot_m:.3f}m, "
                    f"settle5cm={m.settling_time_5cm_s}s, "
                    f"corner_ov={m.corner_overshoot_m:.3f}m, "
                    f"min_obs={m.min_obstacle_dist_m:.3f}m, "
                    f"final_err={m.final_error_m:.3f}m"
                )
    finally:
        comm.change_referee_command("HALT", 0.1)
        comm.stop_thread()
        node.destroy_node()
        rclpy.shutdown()

    summary = summarize(results)
    print("\n=== MOTION BENCHMARK SUMMARY ===")
    print(json.dumps(summary, indent=2, ensure_ascii=False))

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(
                {"summary": summary, "results": results},
                f,
                indent=2,
                ensure_ascii=False,
            )
        print(f"結果を保存しました: {args.out}")


if __name__ == "__main__":
    main()
