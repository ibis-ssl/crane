# dump.py <bag> <出力 json.gz>: 攻撃側が KICK 状態の間（と前後 1 秒）の時系列を、小さなファイルに抜き出す
# world: [t, 球x,y,vx,vy,検出, 味方{id:[x,y,theta,vx,vy]}, 相手{id:[x,y,vx,vy]}, 試合状況]
# skill: スキルの出力(/control_targets) / plan: 計画後(/robot_commands)
import sys,json,gzip; from pathlib import Path; from bag_loader import iter_messages,stamp_s
r3=lambda v:round(float(v),3); W=[];A=[];C=[]; base=None; act={}
def cmd(ts,c):
    p=c.position_target_mode[0] if c.position_target_mode else None; q=c.local_planner_config; v=c.polar_velocity_target_mode[0] if c.polar_velocity_target_mode else None
    return [r3(ts-base),c.robot_id,dict(tgt=[r3(p.target_x),r3(p.target_y)] if p else None,vtx=[[r3(a),r3(b)] for a,b in zip(p.path_vertex_x,p.path_vertex_y)] if p else [],end=r3(p.speed_limit_at_target) if p else 0,tv=r3(q.terminal_velocity),th=r3(c.target_theta),kick=r3(c.kick_power),chip=bool(c.chip_enable),drib=r3(c.dribble_power),nocol=bool(q.disable_collision_avoidance),noball=bool(q.disable_ball_avoidance),nocrash=bool(q.disable_crash_avoidance),stop=bool(c.stop_flag),polar=[r3(v.target_velocity_r),r3(v.target_velocity_theta)] if v else None,vmax={x.name:r3(x.value) for x in q.max_velocity_factors},f={x.name:x.value for x in c.planning_factors})]
for t,m in iter_messages(Path(sys.argv[1]),('/world_model','/robot_commands','/control_targets')):
    ts=stamp_s(m.header.stamp)
    if t=='/world_model':
        if base is None: base=ts
        b=m.ball_info; W.append([r3(ts-base),r3(b.position.x),r3(b.position.y),r3(b.velocity.x),r3(b.velocity.y),int(b.detected),{r.id:[r3(r.pose.x),r3(r.pose.y),r3(r.pose.theta),r3(r.velocity.x),r3(r.velocity.y)] for r in m.robot_info_ours if r.available_vision},{r.id:[r3(r.pose.x),r3(r.pose.y),r3(r.velocity.x),r3(r.velocity.y)] for r in m.robot_info_theirs if r.available_vision},m.play_situation.command.value])
    elif base is not None:
        for c in m.robot_commands:
            if t=='/robot_commands' and any(x.name=='attacker' and x.value=='KICK' for x in c.planning_factors): act[c.robot_id]=ts
            if ts-act.get(c.robot_id,-9)<1.0: (C if t=='/robot_commands' else A).append(cmd(ts,c))
T=sorted({a[0] for a in C}); keep=[];i=0
for w in W:
    while i+1<len(T) and T[i]<w[0]-1: i+=1
    if T and abs(T[i]-w[0])<=1: keep.append(w)
json.dump(dict(world=keep,skill=A,plan=C),gzip.open(sys.argv[2],'wt'),separators=(',',':'))
print('world',len(keep),'skill',len(A),'plan',len(C))
