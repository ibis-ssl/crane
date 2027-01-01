"""転がる球を 1 台で受け、ゴールへ向きを変えて蹴るまでの時間を測る（比較試験用。マージしない）。"""

import json
import math
import time

from field_helpers import ATTACKING_SIDE, DEFENDED_SIDE
from moving_ball_helpers import wait_for_robots
from pass_helpers import KICKOFF_DELAY

ROUNDS = 4
ANGLES = (60, 90, 135, -60, -90, -135)


def test_turn(field):
    comm = field.comm
    comm.change_referee_command("HALT", 0.1)
    field.send_empty_world()
    time.sleep(3.0)
    goal = (field.from_goal_line(ATTACKING_SIDE), 0.0)
    for _ in range(ROUNDS):
        for angle in ANGLES:
            robot = (0.0, 0.0)
            direction = math.atan2(
                goal[1] - robot[1], goal[0] - robot[0]
            ) + math.radians(angle)
            unit = (math.cos(direction), math.sin(direction))
            start = (robot[0] + 2.4 * unit[0], robot[1] + 2.4 * unit[1])
            comm.change_referee_command("STOP", 1.0)
            field.send_empty_world()
            keeper = (field.from_goal_line(DEFENDED_SIDE, 0.3), 0.0)
            field.send_yellow_robot(0, *keeper, 0.0)
            field.send_yellow_robot(1, *robot, direction)
            field.send_ball(*start)
            wait_for_robots(field, {0: keeper, 1: robot})
            comm.change_referee_command("FORCE_START", KICKOFF_DELAY)
            # 試合が動き出すと機体は止まった球へ向かうので、転がす瞬間に元の位置へ戻す
            field.send_yellow_robot(1, *robot, direction)
            field.send_ball(*start, -3.0 * unit[0], -3.0 * unit[1])
            trace = []
            last = None
            began = time.time()
            while time.time() - began < 5.0:
                world = comm.observer.get_world()
                t = world.get_timestamp()
                if t != last:
                    last = t
                    ball = world.get_ball()
                    r = world.get_yellow_robots().get(1)
                    if r is not None:
                        trace.append(
                            [
                                round(v, 4)
                                for v in (t, ball.x, ball.y, r.x, r.y, r.orientation)
                            ]
                        )
                    if (
                        abs(ball.x) > field.half_length + 0.05
                        or abs(ball.y) > field.half_width + 0.05
                    ):
                        break
                time.sleep(0.003)
            print(
                "TURN_RESULT "
                + json.dumps({"angle": angle, "goal": goal, "trace": trace})
            )
