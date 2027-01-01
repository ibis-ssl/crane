"""測定用: 転がってくる球を止めずに打ったときの、向きと速さの誤差（develop には入れない）。"""

import json
import math
import os
import time

from field_helpers import ATTACKING_SIDE, DEFENDED_SIDE, Field
from moving_ball_helpers import wait_for_robots
from pass_helpers import KICKOFF_DELAY

ROBOT_X = 1.5
ROLL = 2.5  # 球を置く点から機体まで [m]
CASES = [
    (angle, side, robot_id, speed)
    for robot_id in (1, 2)  # 1: 3.9 m/s, 2: 5.5 m/s
    for angle in (30, 45, 55, 65)
    for side in (1, -1)
    for speed in (2.5, 3.2)
]


def trial(field: Field, log, angle, side, robot_id, speed, offset):
    comm = field.comm
    comm.change_referee_command("STOP", 1.0)
    field.send_empty_world()
    rx, ry = ROBOT_X * ATTACKING_SIDE, 0.0
    a = math.radians(angle) * side
    ux, uy = math.cos(a) * ATTACKING_SIDE, math.sin(a)  # 機体から見た、球の来る側
    px, py = -uy * offset, ux * offset  # 球の線からずらして置く
    field.send_yellow_robot(robot_id, rx + px, ry + py, math.atan2(uy, ux))
    # 1 台だけだと、crane はその機体をキーパーにする
    keeper = (field.from_goal_line(DEFENDED_SIDE, 0.3), 0.0)
    field.send_yellow_robot(0, *keeper, 0.0)
    sx, sy = rx + ux * ROLL, ry + uy * ROLL
    field.send_ball(sx, sy)
    wait_for_robots(field, {0: keeper, robot_id: (rx + px, ry + py)})
    comm.change_referee_command("FORCE_START", KICKOFF_DELAY)
    field.send_ball(sx, sy, -ux * speed, -uy * speed)
    get = comm.observer.get_world
    samples = []
    end = time.time() + 4.0
    while time.time() < end:
        w = get()
        b = w.get_ball()
        r = w.get_yellow_robots().get(robot_id)
        t = w.get_timestamp()
        if r and (not samples or t > samples[-1][0]):
            samples.append((t, b.x, b.y, r.x, r.y, r.orientation, time.time()))
        time.sleep(0.003)
    out = {
        "angle": angle,
        "side": side,
        "robot": robot_id,
        "roll": speed,
        "offset": offset,
        "kicked": False,
    }
    d = [math.hypot(s[1] - s[3], s[2] - s[4]) for s in samples]
    # 最も近づいた瞬間の前後を、機体から見た球の位置で残す（前が +x、左が +y）[mm]
    m = next(
        (
            k
            for k, x in enumerate(d)
            if x < 0.13 and math.hypot(samples[k][1] - sx, samples[k][2] - sy) > 0.5
        ),
        None,
    )
    if m is None and d:
        m = min(range(len(d)), key=d.__getitem__)
    if m is not None:
        rel = []
        for t, bx, by, x, y, th, _ in samples[max(0, m - 6) : m + 5]:
            c, n = math.cos(th), math.sin(th)
            dx, dy = bx - x, by - y
            rel.append(
                (
                    round((t - samples[m][0]) * 1000),
                    round(1000 * (c * dx + n * dy)),
                    round(1000 * (-n * dx + c * dy)),
                    round(math.degrees(th)),
                    round(x, 2),
                    round(y, 2),
                )
            )
        out["rel"] = rel
        time.sleep(0.2)
        wall = samples[m][6]
        out["log"] = [
            (
                kind,
                round(q["t"] - wall, 2),
                {a: b for a, b in q.items() if a not in ("t", "kind", "robot")},
            )
            for kind in ("factors", "kick_command")
            for q in log.between(kind, wall - 1.2, wall + 0.3)
            if q.get("robot", robot_id) == robot_id
        ][-14:]
    # 最初に触れた後、機体から 0.25〜1.2 m 離れる間の球の向きと速さ
    i = next(
        (
            k
            for k, x in enumerate(d)
            if x < 0.13 and math.hypot(samples[k][1] - sx, samples[k][2] - sy) > 0.5
        ),
        None,
    )
    if i is None:
        out["why"] = f"触れず（最接近 {min(d, default=9):.2f} m）"
        return out
    k0 = next((k for k in range(i, len(d)) if d[k] > 0.25), None)
    k1 = next((k for k in range(k0 or 0, len(d)) if d[k] > 1.2), None) if k0 else None
    if k0 is None or k1 is None:
        out["why"] = "離れず（止めた）"
        return out
    A, B, c = samples[k0], samples[k1], samples[i]
    vx, vy = (B[1] - A[1]) / (B[0] - A[0]), (B[2] - A[2]) / (B[0] - A[0])
    goal = math.atan2(-A[2], field.half_length * ATTACKING_SIDE - A[1])
    err = math.degrees(math.remainder(math.atan2(vy, vx) - goal, 2 * math.pi))
    # 球の来た側へずれる向きを正にする
    toward = math.copysign(1.0, side * ATTACKING_SIDE)
    out.update(
        kicked=True,
        err=round(err * toward, 1),
        out_speed=round(math.hypot(vx, vy), 2),
        hold=round(A[0] - c[0], 3),
        contact=(round(c[1], 2), round(c[2], 2)),
    )
    return out


def test_redirect(field: Field, pass_plan_log):
    field.comm.change_referee_command("HALT", 0.1)
    field.send_empty_world()
    time.sleep(3.0)
    shard = int(os.environ.get("BENCH_SHARD", "0"))
    offset = (0.0, 0.1, -0.1, 0.2)[shard]
    for repeat in range(2):
        for index, case in enumerate(CASES):
            if index % (len(CASES) // 2) == 0:
                field.comm.change_referee_command("HALT", 0.1)
                field.send_empty_world()
                time.sleep(3.0)
            try:
                result = trial(field, pass_plan_log, *case, offset)
            except AssertionError as e:
                result = {"case": case, "kicked": False, "why": str(e)[:80]}
            result["repeat"] = repeat
            print(
                "REDIRECT_RESULT " + json.dumps(result, ensure_ascii=False), flush=True
            )
