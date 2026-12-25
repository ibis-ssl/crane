# ratio.py <bag>: 指令の出し方の内訳と、味方機の実際の速さを調べる
# 速度指令(mode 3)は指令 0.5 m/s 超のとき、位置指令(mode 4)は目標まで 0.5 m 超のときを対象にする
import sys,math,collections,numpy as np; from pathlib import Path; from bag_loader import iter_messages,stamp_s
w=None;V=[];P=[];M=collections.Counter();k=0
for t,m in iter_messages(Path(sys.argv[1]),('/world_model','/sent_robot_commands')):
    if t=='/world_model':
        w={r.id:(r.pose.x,r.pose.y,math.hypot(r.velocity.x,r.velocity.y)) for r in m.robot_info_ours if r.available_vision}
    elif w:
        k+=1
        if k%3: continue
        for c in m.robot_commands:
            if c.robot_id not in w: continue
            x,y,v=w[c.robot_id]; M[c.control_mode]+=1
            if c.polar_velocity_target_mode and c.polar_velocity_target_mode[0].target_velocity_r>.5: V.append((min(c.polar_velocity_target_mode[0].target_velocity_r,3),v))
            elif c.position_target_mode and not c.polar_velocity_target_mode:
                q=c.position_target_mode[0]
                if math.hypot(q.target_x-x,q.target_y-y)>.5 and not c.stop_flag: P.append(v)
print('指令モードの内訳',dict(M))
if V: a=np.mean(V,0); print('速度指令 %d件 指令%.2f 実際%.2f 比%.2f'%(len(V),*a,a[1]/a[0]))
if P: print('位置指令(目標まで0.5m超) %d件 実際の速さ 平均%.2f 中央%.2f 90%%%.2f'%(len(P),np.mean(P),*np.percentile(P,(50,90))))
