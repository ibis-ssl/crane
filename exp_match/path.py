# path.py <bag>: CM4 の経路追従が実際に働いていたかを、診断の flags で数える
import sys,collections; from pathlib import Path; from bag_loader import iter_messages
C=collections.Counter(); n=0
for t,m in iter_messages(Path(sys.argv[1]),('/cm4_diagnostics',)):
    n+=1; C['経路追従中']+=bool(m.flags&2); C['経路を拒否']+=bool(m.flags&4); C['角で減速']+=bool(m.flags&16); C['mode%d'%m.control_mode]+=1
print('CM4 診断',n,'件',dict(C))
