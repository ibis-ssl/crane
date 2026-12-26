"""手元の比較用（コミットしない）。機体 1 台に Receive だけをさせ、触れた後 1.2 秒まで追う。"""
import json, math, time
from field_helpers import ATTACKING_SIDE, Field
from moving_ball_helpers import wait_for_robots
from pass_helpers import CONTACT_DIST, KICKOFF_DELAY, _BallSpeedEstimator

# label: (機体の位置, ボールの開始点, 初速)。原点の近くで完結させる
CASES = {
    "front_slow": ((0.0, 0.0), (2.0, 0.0), (-1.5, 0.0)),
    "front_fast": ((0.0, 0.0), (3.0, 0.0), (-4.0, 0.0)),
    "front_off03": ((0.0, 0.3), (2.5, 0.0), (-2.5, 0.0)),
    "front_off08": ((0.0, 0.8), (3.0, 0.0), (-2.5, 0.0)),
    "cross_slow": ((0.0, 1.0), (2.0, 0.0), (-2.0, 0.0)),
    "cross_fast": ((-0.5, 1.2), (3.0, 0.0), (-3.5, 0.0)),
    "diag": ((0.0, 0.0), (2.0, 1.5), (-2.0, -1.0)),
    "behind_slow": ((1.0, 0.3), (0.5, 0.0), (-1.2, 0.0)),
    "behind_fast": ((1.2, 0.2), (0.6, 0.0), (-2.0, 0.0)),
}

def _trial(field: Field, label):
    # 相手ゴールの向き（+x）へ転がす
    robot, ball0, vel = ((-x, y) for x, y in CASES[label])
    comm = field.comm
    comm.change_referee_command("STOP", 0.5)
    field.send_empty_world()
    field.send_yellow_robot(0, -3.9, 0.0, 0.0)
    field.send_yellow_robot(1, *robot, math.atan2(ball0[1]-robot[1], ball0[0]-robot[0]))
    field.send_ball(*ball0)
    wait_for_robots(field, {1: robot})
    comm.change_referee_command("FORCE_START", 0.05)
    # 合図が届くまで動かさず、置き直してから転がす
    field.send_yellow_robot(1, *robot, math.atan2(ball0[1]-robot[1], ball0[0]-robot[0]))
    field.send_ball(ball0[0], ball0[1], *vel)
    world = comm.observer.get_world
    t0 = time.time()
    while time.time()-t0 < 2.0:
        b = world().get_ball()
        if 0.05 < math.hypot(b.x-ball0[0], b.y-ball0[1]) < 0.6: break
        time.sleep(0.004)
    else:
        return {"label": label, "error": "no ball"}
    r0 = world().get_yellow_robots().get(1)
    start = [round(r0.x-robot[0], 3), round(r0.y-robot[1], 3)] if r0 else None
    be, re = _BallSpeedEstimator(), _BallSpeedEstimator()
    t0 = time.time(); touch = None; out = {"label": label, "min_d": 9.0, "start": start}; tr = []
    while time.time()-t0 < 6.0:
        w = world(); b = w.get_ball(); r = w.get_yellow_robots().get(1); t = w.get_timestamp(); el = time.time()-t0
        if r is None: time.sleep(0.004); continue
        be.update(t, b.x, b.y); re.update(t, r.x, r.y)
        d = math.hypot(r.x-b.x, r.y-b.y); out["min_d"] = min(out["min_d"], d)
        bv, rv = be.velocity(), re.velocity()
        if not tr or el-tr[-1][0] >= 0.1: tr.append((round(el,2), round(b.x,2), round(b.y,2), round(r.x,2), round(r.y,2)))
        if touch is None and d <= CONTACT_DIST:
            touch = el; out.update(t=round(el,2), rel=round(math.hypot(bv[0]-rv[0], bv[1]-rv[1]),2), ball=round(math.hypot(*bv),2))
        if touch is not None and el-touch >= 1.2:
            out.update(after_d=round(d,3), after_v=round(math.hypot(*bv),2)); break
        time.sleep(0.004)
    out["held"] = bool(touch is not None and out.get("after_d", 9) < 0.16)
    out["min_d"] = round(out["min_d"],3); out["trace"] = tr
    return out

def test_receive_bench(field: Field, pass_plan_log):
    _trial(field, "front_off08")  # 起動直後は別の役割が付くので、1 回目は捨てる
    for label in CASES:
        started = time.time(); out = _trial(field, label)
        mine = [f for f in pass_plan_log.records("factors") if f["robot"] == 1 and f["t"] <= time.time()]
        # 試行中に機体 1 が取った状態。始まる前から続いている状態も含める
        before = [f for f in mine if f["t"] < started + 0.8][-1:]
        during = [f for f in mine if f["t"] >= started + 0.8]
        out["states"] = sorted({str(f["factors"].get("attacker", "/".join(sorted(f["factors"])))) for f in before + during})
        out["approach"] = sorted({f["factors"].get("Receive::approach", "") for f in during})
        print("RX_RESULT " + json.dumps(out))
