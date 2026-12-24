"""measure_kick_bench.py の判定を、作った軌跡で確かめる（ROS 不要）。"""

import numpy as np
from measure_kick_bench import BALL_RADIUS, ROBOT_RADIUS, evaluate

DT = 0.01
TOUCH = ROBOT_RADIUS + BALL_RADIUS


def run(xy, theta=0.0, ball_v=(0.0, 0.0), kick_angle=0.0):
    xy = np.asarray(xy, float)
    n = len(xy)
    t = np.arange(n) * DT
    robot = np.column_stack((xy, np.full(n, theta)))
    ball_v = np.tile(ball_v, (n, 1))
    ball = ball_v * t[:, None]
    return evaluate(t, robot, np.gradient(xy, DT, axis=0), ball, ball_v, kick_angle)


def line(start, end, seconds=1.0):
    return np.linspace(start, end, int(seconds / DT))


def test_kick_when_front_reaches_ball():
    r = run(line((-0.5, 0.0), (-0.05, 0.0)))
    assert r["result"] == "KICK"
    assert abs(r["time_s"] - (0.5 - TOUCH) / 0.45) < 0.03


def test_moving_ball_uses_relative_speed():
    # ボールと同じ 0.3 m/s で横に動きながら、後ろから近づく
    assert run(line((-0.3, 0.0), (0.0, 0.3)), ball_v=(0.0, 0.3))["result"] == "KICK"
    # 止まっている機体に、ボールが横から当たる
    still = np.tile((-0.1, 0.12), (100, 1))
    assert run(still, ball_v=(0.0, 0.3))["result"] == "BAD_TOUCH"


def test_bad_touches():
    assert run(line((-0.1, -0.4), (-0.1, 0.4)))["result"] == "BAD_TOUCH"  # 横から
    assert run(line((0.5, 0.0), (-0.5, 0.0)))["result"] == "BAD_TOUCH"  # 前から
    approach = line((-0.5, 0.0), (0.0, 0.0))
    assert run(approach, theta=np.radians(10))["result"] == "BAD_TOUCH"
    assert run(line((-0.5, 0.03), (0.0, 0.03)))["result"] == "BAD_TOUCH"


def test_never_touching_is_timeout():
    a = np.linspace(0, np.pi, 100)
    r = run(np.column_stack((0.15 * np.cos(a), 0.15 * np.sin(a))))
    assert r["result"] == "TIMEOUT"
    assert "time_s" not in r
