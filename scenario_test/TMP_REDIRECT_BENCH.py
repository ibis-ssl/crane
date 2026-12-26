"""手元の比較用（マージしない）。来たボールを相手ゴール（+x）へ蹴り返せるかを見る。"""
import json, math, time
from field_helpers import Field
from moving_ball_helpers import wait_for_robots
from pass_helpers import CONTACT_DIST, _BallSpeedEstimator

GOAL_HALF = 0.5
# label: (機体の位置, ボールの開始点, 初速)。どれも機体から見たボールとゴールの角度は 45 度以内
CASES = {
    "front_slow": ((0.0, 0.0), (2.0, 0.0), (-2.0, 0.0)),
    "front_fast": ((0.0, 0.0), (3.0, 0.0), (-4.0, 0.0)),
    "front_off03": ((0.0, 0.3), (2.5, 0.0), (-2.5, 0.0)),
    "front_off08": ((0.0, 0.8), (3.0, 0.0), (-2.5, 0.0)),
    "diag30": ((0.0, 0.0), (2.2, 1.27), (-2.4, -1.39)),
    "diag30_fast": ((0.0, 0.0), (2.6, 1.5), (-3.5, -2.02)),
    "diag43": ((0.0, 0.0), (1.9, 1.77), (-2.0, -1.86)),
    "diag-30": ((0.0, 0.0), (2.2, -1.27), (-2.4, 1.39)),
    "diag-43": ((0.0, 0.0), (1.9, -1.77), (-2.0, 1.86)),
    "diag43_fast": ((0.0, 0.0), (2.1, 1.96), (-2.8, -2.61)),
    "diag15": ((0.0, 0.0), (2.4, 0.64), (-2.4, -0.64)),
}

def _trial(field: Field, label):
    robot, ball0, vel = CASES[label]
    GOAL = (field.half_length, 0.0)  # 相手ゴール中央
    comm = field.comm
    comm.change_referee_command("STOP", 0.5)
    field.send_empty_world()
    field.send_yellow_robot(0, -3.9, 0.0, 0.0)
    th = math.atan2(ball0[1]-robot[1], ball0[0]-robot[0])
    field.send_yellow_robot(1, *robot, th)
    field.send_ball(*ball0)
    wait_for_robots(field, {1: robot})
    comm.change_referee_command("FORCE_START", 0.05)
    field.send_yellow_robot(1, *robot, th)
    field.send_ball(ball0[0], ball0[1], *vel)
    world = comm.observer.get_world
    t0 = time.time()
    while time.time()-t0 < 2.0:
        b = world().get_ball()
        if 0.05 < math.hypot(b.x-ball0[0], b.y-ball0[1]) < 0.6: break
        time.sleep(0.004)
    else:
        return {"label": label, "error": "no ball"}
    # 置き直した時点で機体が動いていなかったかを残す
    r0 = world().get_yellow_robots().get(1)
    start = [round(r0.x-robot[0], 3), round(r0.y-robot[1], 3)] if r0 else None
    be, re = _BallSpeedEstimator(), _BallSpeedEstimator()
    t0 = time.time(); kick = None; out = {"label": label, "min_d": 9.0, "touched": False, "start": start}; tr = []
    while time.time()-t0 < 5.0:
        w = world(); b = w.get_ball(); r = w.get_yellow_robots().get(1); t = w.get_timestamp(); el = time.time()-t0
        if r is None: time.sleep(0.004); continue
        be.update(t, b.x, b.y); re.update(t, r.x, r.y)
        d = math.hypot(r.x-b.x, r.y-b.y); out["min_d"] = min(out["min_d"], d)
        out["touched"] = out["touched"] or d <= CONTACT_DIST
        bv, rv = be.velocity(), re.velocity()
        if not tr or el-tr[-1][0] >= 0.1: tr.append((round(el,2), round(b.x,2), round(b.y,2), round(r.x,2), round(r.y,2)))
        # 来た向きと逆へ 1 m/s 以上で離れていったら、返したとみなす
        n = math.hypot(*vel)
        if kick is None and el > 0.2 and -(bv[0]*vel[0]+bv[1]*vel[1])/n > 1.0:
            kick = (el, t); out["t"] = round(el, 2)
        # 速度の差分窓が、返した後だけになってから測る
        if kick is not None and el-kick[0] >= 0.15:
            sp = math.hypot(*bv); out["v"] = round(sp, 2)
            aim = math.atan2(GOAL[1]-b.y, GOAL[0]-b.x); go = math.atan2(bv[1], bv[0])
            out["err_deg"] = round(math.degrees(math.atan2(math.sin(go-aim), math.cos(go-aim))), 1)
            if bv[0] > 0.1:
                out["y_goal"] = round(b.y + bv[1]/bv[0]*(GOAL[0]-b.x), 2)
            break
        time.sleep(0.004)
    out["returned"] = kick is not None
    out["on_goal"] = abs(out.get("y_goal", 9)) < GOAL_HALF
    out["min_d"] = round(out["min_d"],3); out["trace"] = tr
    return out

def test_redirect_bench(field: Field, pass_plan_log):
    _trial(field, "front_off08")  # 起動直後は別の役割が付くので、1 回目は捨てる
    for label in CASES:
        started = time.time(); out = _trial(field, label)
        mine = [f for f in pass_plan_log.records("factors") if f["robot"] == 1 and f["t"] <= time.time()]
        before = [f for f in mine if f["t"] < started + 0.8][-1:]
        during = [f for f in mine if f["t"] >= started + 0.8]
        out["states"] = sorted({str(f["factors"].get("attacker", "/".join(sorted(f["factors"])))) for f in before + during})
        out["approach"] = sorted({f["factors"].get("Receive::approach", "") for f in during})
        print("RX_RESULT " + json.dumps(out))
