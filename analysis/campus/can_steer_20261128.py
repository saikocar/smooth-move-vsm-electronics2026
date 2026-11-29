"""2026-11-28: resolution and noise of the measured steering angle (angle_deg) in CAN 502, and the steering-wheel rate after the handover compared with the command."""
import sys, glob, math, numpy as np, pandas as pd
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg
D=sys.argv[1]; ev=pd.read_csv(sys.argv[2])
ts=get_typestore(Stores.ROS1_NOETIC); M=[]; C=[]
for f in sorted(glob.glob(D+'/rotary_*.bag')):
    with Reader(f) as r:
        add={}
        for c in r.connections:
            if c.msgtype not in ts.types: add.update(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef,'data') else c.msgdef, c.msgtype))
        if add: ts.register(add)
        cs=[c for c in r.connections if c.topic in ('/microbus/can_receive502','/ctrl_cmd')]
        for c,t,raw in r.messages(connections=cs):
            m=ts.deserialize_ros1(raw,c.msgtype)
            if c.topic=='/ctrl_cmd': C.append((t*1e-9, math.degrees(m.cmd.steering_angle)*20))
            else: M.append((t*1e-9, m.angle_deg, m.angle_actual, m.tire_angle))
M=np.array(sorted(M)); C=np.array(sorted(C))
da=np.diff(M[:,1]); nz=np.abs(da[np.abs(da)>1e-9])
print('messages',len(M),'period median %.4f s'%np.median(np.diff(M[:,0])))
print('angle_deg smallest steps', np.round(np.sort(np.unique(np.round(nz,4)))[:6],4))
ia=np.diff(M[:,2]); print('angle_actual smallest steps', np.sort(np.unique(np.abs(ia[ia!=0])))[:5])
# relation between tyre angle and steering-wheel angle (for the command: steering-wheel angle = tyre angle x 20)
ci=np.interp(M[:,0], C[:,0], C[:,1]); ok=np.abs(ci)<400
a,b=np.polyfit(ci[ok], M[ok,1], 1); print('angle_deg ~ %.3f * cmd_wheel + %.2f'%(a,b))
def rate(t,x,w):  # least-squares slope over a window of width w s
    out=np.full(len(t),np.nan)
    for i in range(len(t)):
        m=(t>=t[i]-w)&(t<=t[i]); 
        if m.sum()>=3: out[i]=abs(np.polyfit(t[m]-t[i],x[m],1)[0])
    return out
rows=[]
for _,e in ev[ev.lap.notna()].iterrows():
    t0=e.t; m=(M[:,0]>=t0-1.5)&(M[:,0]<=t0+2.5)
    if m.sum()<10: continue
    tt=M[m,0]; x=M[m,1]/a  # convert to steering-wheel angle
    r01=rate(tt,x,0.1); r03=rate(tt,x,0.3)
    w=(tt>=t0-0.05)&(tt<=t0+1.0)
    cm=(C[:,0]>=t0-0.5)&(C[:,0]<=t0+1.5); ct=C[cm,0]; cx=C[cm,1]
    k=np.searchsorted(ct,ct-0.1); okk=k<np.arange(len(ct)); cr=np.full(len(ct),np.nan); cr[okk]=np.abs((cx[okk]-cx[k[okk]])/(ct[okk]-ct[k[okk]]))
    cw=(ct>=t0-0.05)&(ct<=t0+1.0)
    # the measurement lags, so use 0.05 s before to 2 s after the handover
    w2=(tt>=t0-0.05)&(tt<=t0+2.0)
    rows.append(dict(time=e.time,to=e.to,lap=e.lap,law=e.law,param=e.param,offset_cm=e.offset_cm,route=e.route,
        cmd=np.nanmax(cr[cw]) if cw.any() else np.nan, meas01=np.nanmax(r01[w2]), meas03=np.nanmax(r03[w2])))
R=pd.DataFrame(rows); R.to_csv('can_steer_events.csv',index=False)
# noise: spread of the measurement while the command is nearly constant (0.1 s difference rate < 2 deg/s for 1 s)
cr_all=np.abs(np.gradient(C[:,1],C[:,0]))
print(R.groupby(['to']).apply(lambda g: pd.Series(dict(n=len(g), corr01=np.corrcoef(g.cmd,g.meas01)[0,1], corr03=np.corrcoef(g.cmd,g.meas03)[0,1], ratio03=np.median(g.meas03/g.cmd)))).round(2))
