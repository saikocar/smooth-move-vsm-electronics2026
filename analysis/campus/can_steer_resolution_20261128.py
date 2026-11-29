"""2026-11-28: determines the physical resolution of the measured steering angle in CAN 502 from the values that occur: spacing of the grid of values taken by angle_actual (int16, 1 unit = 0.051 deg) and transitions between neighbouring values.
Usage: python3 can_steer_resolution_20261128.py <bag directory of the vehicle computer running VSM> (first 3 files, 30 min)"""
import sys,glob,numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores,get_typestore,get_types_from_msg
ts=get_typestore(Stores.ROS1_NOETIC); V=[]
for f in sorted(glob.glob(sys.argv[1]+'/rotary_*.bag'))[:3]:
    with Reader(f) as r:
        add={}
        for c in r.connections:
            if c.msgtype not in ts.types: add.update(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef,'data') else c.msgdef,c.msgtype))
        if add: ts.register(add)
        cs=[c for c in r.connections if c.topic=='/microbus/can_receive502']
        if cs and not V: print(cs[0].msgdef.data if hasattr(cs[0].msgdef,'data') else cs[0].msgdef)
        for c,t,raw in r.messages(connections=cs):
            m=ts.deserialize_ros1(raw,c.msgtype); V.append((t*1e-9,m.angle_deg,m.angle_actual,m.tire_angle))
V=np.array(V); print('n',len(V))
for k,nm in ((1,'angle_deg'),(2,'angle_actual'),(3,'tire_angle')):
    u=np.unique(V[:,k]); d=np.diff(u)
    print(nm,'distinct',len(u),'range',u.min(),u.max(),'min gap',d.min() if len(d) else None,'median gap',np.median(d) if len(d) else None)
    print('  sample',u[:12])
# ratio of angle_deg to angle_actual
m=V[:,2]!=0; print('angle_deg/angle_actual', np.unique(np.round(V[m,1]/V[m,2],5))[:8])
# hold times of angle_deg
ch=np.flatnonzero(np.diff(V[:,1])!=0); dt=np.diff(V[ch,0]); print('hold time between changes: median %.3f p10 %.3f'%(np.median(dt),np.percentile(dt,10)))
st=np.diff(V[:,2])[np.diff(V[:,2])!=0]; vals,cnt=np.unique(np.abs(st),return_counts=True); print('raw step sizes',list(zip(vals[:8],cnt[:8])))
u=np.unique(V[:,2]); g=np.diff(u); print('grid gaps counts',dict(zip(*np.unique(g,return_counts=True))))
# grid fit: are levels on k*44.5 + c ?
k=np.round((u-u[0])/44.5); print('max residual from 44.5-count grid', np.abs(u-u[0]-k*44.5).max())
# flicker: A->B->A within 0.05 s
x=V[:,2]; t=V[:,0]; ch=np.flatnonzero(np.diff(x)!=0)
rev=sum(1 for a,b in zip(ch[:-1],ch[1:]) if x[b+1]==x[a] and t[b+1]-t[a+1]<0.05)
print('changes',len(ch),'immediate reversals(<50ms)',rev)
# standstill-like: periods where cmd unknown; use 1 s windows with range of values
w=np.floor((t-t[0])); import collections
rng=collections.defaultdict(list)
for wi,xi in zip(w,x): rng[wi].append(xi)
spans=np.array([max(v)-min(v) for v in rng.values()]); print('1-s windows with 0 change %.0f%%, with exactly one level jump %.0f%%'%(100*np.mean(spans==0),100*np.mean((spans>0)&(spans<=45))))
