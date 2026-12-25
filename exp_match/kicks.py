# kicks.py <bag> <出力json>: 対戦の記録から、攻撃側のキックの成否を測る。
# 結果を見る前（2026-12-25 15:30）に決めた定義。LineKick と KickOld で同じ計算をする
# 追記（15:45、LineKick の結果を見る前）: キックオフ（simple_kickoff）も場面に含め、種類を分けて出す
#  場面: 味方 1 台が attacker の KICK 状態で、ボールが 0.6 m 以内かつ 1.0 m/s 以下になってから、状態が 0.3 s 以上途切れるまで
#  キック: ボールの速さが 0.1 s で 1.0 m/s 以上増え、その機体が最も近く 0.2 m 以内。向きの誤差は指令の向きとの差
import sys,json,math,numpy as np; from pathlib import Path; from bag_loader import iter_messages,stamp_s
W=[];S={};cmd=[];play=[]
for t,m in iter_messages(Path(sys.argv[1]),('/world_model','/robot_commands')):
    if t=='/world_model':
        b=m.ball_info; W.append((stamp_s(m.header.stamp),b.position.x,b.position.y,b.velocity.x,b.velocity.y,{r.id:(r.pose.x,r.pose.y) for r in m.robot_info_ours if r.available_vision},[(r.pose.x,r.pose.y) for r in m.robot_info_theirs if r.available_vision],m.play_situation.command.value,0))
    else:
        ts=stamp_s(m.header.stamp)
        for c in m.robot_commands:
            f={x.name:x.value for x in c.planning_factors} if c.planning_factors else {}
            kind='attacker' if f.get('attacker')=='KICK' else 'kickoff' if 'simple_kickoff' in f and f.get('simple_kickoff')=='RUNNING' else None
            if kind: cmd.append((ts,(c.robot_id,kind),c.target_theta,c.kick_power,c.dribble_power))
T=np.array([w[0] for w in W]); B=np.array([w[1:5] for w in W]); sp=np.hypot(B[:,2],B[:,3])
near=lambda i,p:math.hypot(p[0]-B[i,0],p[1]-B[i,1])
by={}
for c in cmd: by.setdefault(c[1],[]).append(c)
E=[]
for (rid,kind),cs in by.items():
    seg=[]
    for c in cs+[(1e18,)]:
        if seg and c[0]-seg[-1][0]>.3:
            ct=np.array([x[0] for x in seg]); i0,i1=np.searchsorted(T,(ct[0],ct[-1]+.25)); start=None; kick=None
            for i in range(i0,min(i1,len(T)-1)):
                r=W[i][5].get(rid)
                if r is None: continue
                if start is None and near(i,r)<.6 and sp[i]<1.0: start=i
                if start is None: continue
                j=np.searchsorted(T,T[i]+.1)
                if j<len(T) and sp[j]-sp[i]>1.0 and near(i,r)<.2 and all(near(i,o)>near(i,r) for o in W[i][6]) and all(near(i,q)>=near(i,r) for q in W[i][5].values()):
                    c0=seg[max(0,np.searchsorted(ct,T[i])-1)]; k=min(np.searchsorted(T,T[i]+.15),len(T)-1)
                    e=(math.degrees(math.atan2(B[k,3],B[k,2])-c0[2])+180)%360-180
                    kick=dict(time=T[i]-T[start],err=e,speed=float(sp[k]),powered=any(x[3]>0 for x in seg if T[i]-.15<=x[0]<=T[i]+.1)); break
            if start is not None: E.append(dict(kind=kind,t=T[start]-T[0],robot=rid,dur=float(ct[-1]-T[start]),kick=kick,cmd=W[start][7]))
            seg=[]
        if len(c)>1: seg.append(c)
kc=np.array([w[7]==12 for w in W]); json.dump(dict(dur=float(T[-1]-T[0]),kickoff_sec=float(np.sum(np.diff(T)[kc[:-1]])),ours=E),open(sys.argv[2],'w'))
