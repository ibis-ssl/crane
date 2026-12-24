"""measure_kick_bench.py の判定を、作った軌跡で確かめる（ROS 不要）。"""

import numpy as np
from measure_kick_bench import BALL_RADIUS, KICKER_DISTANCE, evaluate

DT = 0.01
BEHIND = KICKER_DISTANCE + BALL_RADIUS + 0.01  # 隙間 1 cm


def run(xy, theta=0.0, ball_v=(0.0, 0.0), kick_angle=0.0):
    xy = np.asarray(xy, float)
    n = len(xy)
    t = np.arange(n) * DT
    robot = np.column_stack((xy, np.full(n, theta)))
    ball_v = np.tile(ball_v, (n, 1))
    ball = ball_v * t[:, None]
    return evaluate(t, robot, np.gradient(xy, DT, axis=0), ball, ball_v, kick_angle)


def approach(start, end, seconds, hold=0.3):
    n = int(seconds / DT)
    path = np.linspace(start, end, n)
    return np.vstack((path, np.tile(end, (int(hold / DT), 1))))


def test_kickable_when_arriving_behind_ball():
    r = run(approach((-0.5, 0.0), (-BEHIND, 0.0), 1.0))
    assert 0.8 < r["time_s"] <= 1.05
    assert r["contact_mm"] == 0.0


def test_moving_ball_uses_relative_state():
    xy = np.column_stack((-BEHIND + 0.3 * np.arange(50) * DT, np.zeros(50)))
    assert run(xy, ball_v=(0.3, 0.0))["time_s"] == 0.0
    # 動くボールの横で止まっていても蹴れない
    assert run(np.tile((-BEHIND, 0.0), (50, 1)), ball_v=(0.0, 0.3))["time_s"] is None


def test_passing_across_is_not_kickable():
    y = np.arange(-0.4, 0.4, 1.0 * DT)
    assert run(np.column_stack((np.full_like(y, -BEHIND), y)))["time_s"] is None


def test_wrong_heading_is_not_kickable():
    xy = np.tile((-BEHIND, 0.0), (50, 1))
    assert run(xy, theta=np.radians(10))["time_s"] is None


def test_running_through_ball_is_contact():
    r = run(approach((0.5, 0.0), (-0.5, 0.0), 1.0), theta=np.pi)
    assert r["contact_mm"] > 50
    # 0.15 m 離れて回れば接触ではない
    a = np.linspace(0, np.pi, 100)
    r = run(np.column_stack((0.15 * np.cos(a), 0.15 * np.sin(a))))
    assert r["contact_mm"] == 0.0
