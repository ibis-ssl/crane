# ratio.py <bag>: 味方機の「指令の速さ」と「実際の速さ」を 60 秒ごとに比べる。相手の速さと位置の更新も出す
import sys,math,collections,numpy as np; from pathlib import Path; from bag_loader import iter_messages,stamp_s
base=None;w=None;R=collections.defaultdict(list);O=collections.defaultdict(list);N=collections.Counter();k=0
for t,m in iter_messages(Path(sys.argv[1]),('/world_model','/sent_robot_commands')):
    ts=stamp_s(m.header.stamp)
    if t=='/world_model':
        base=base or ts; w={r.id:math.hypot(r.velocity.x,r.velocity.y) for r in m.robot_info_ours if r.available_vision}; b=int((ts-base)//60); N[b]+=1; O[b].append(max((math.hypot(r.velocity.x,r.velocity.y) for r in m.robot_info_theirs if r.available_vision),default=0))
    elif w:
        k+=1
        if k%3: continue
        for c in m.robot_commands:
            if c.polar_velocity_target_mode and c.robot_id in w and c.polar_velocity_target_mode[0].target_velocity_r>.5: R[int((ts-base)//60)].append((min(c.polar_velocity_target_mode[0].target_velocity_r,3),w[c.robot_id]))
a=[x for v in R.values() for x in v]; print(sys.argv[1][-11:],'全体 指令%.2f 実際%.2f 比%.2f |'%(*np.mean(a,0),np.mean(a,0)[1]/np.mean(a,0)[0]),'1分ごとの比',' '.join('%.2f'%(np.mean(R[b],0)[1]/np.mean(R[b],0)[0]) if len(R[b])>20 else '--' for b in sorted(N)),'| 相手の最高速',' '.join('%.1f'%np.percentile(O[b],99) for b in sorted(N)))
