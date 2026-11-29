"""Computes per-handover metrics from the rosbags of the roundabout tests on the university campus (2026-11-07/08).
Input: directory of small rosbags (output of record_smooth_move_rotary.sh) and the log of offset injection times inject_log.txt.
Output: for each handover, direction, method (Smooth Move / direct), injected offset, difference just before the handover (directly from the poses: lateral, heading),
      lateral jump of the position seen by the controller (maximum lateral displacement between consecutive /current_pose), maximum steering-wheel rate in the 1 s after the handover,
      and the distribution over ordinary 1 s windows. Computed as in handover_steer_rate.py (Tokoname).
Usage: <venv>/bin/python campus_events.py BAGDIR [BAGDIR ...]"""
import sys, os, glob, math, re
import numpy as np, pandas as pd
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg
TOP=['/ndt_pose','/RTK_gnss_pose','/current_pose','/localizer_select','/localizer_select_num','/ctrl_cmd','/microbus/can_receive501','/current_velocity']
PRE=0.3
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def load(dirs):
    ts=get_typestore(Stores.ROS1_NOETIC); R={t:[] for t in TOP}; inj=[]
    for d in dirs:
        for f in sorted(glob.glob(os.path.join(d,'*.bag'))):
            with Reader(f) as r:
                add={}
                for c in r.connections:
                    if c.msgtype not in ts.types: add.update(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef,'data') else c.msgdef, c.msgtype))
                if add: ts.register(add)
                cs=[c for c in r.connections if c.topic in TOP]
                for c,t,raw in r.messages(connections=cs):
                    m=ts.deserialize_ros1(raw,c.msgtype); tt=t*1e-9; tp=c.topic
                    if tp in ('/ndt_pose','/RTK_gnss_pose','/current_pose'):
                        R[tp].append((tt,m.pose.position.x,m.pose.position.y,yaw(m.pose.orientation)))
                    elif tp in ('/localizer_select','/localizer_select_num'): R[tp].append((tt,m.data))
                    elif tp=='/ctrl_cmd': R[tp].append((tt,math.degrees(m.cmd.steering_angle)*20))
                    elif tp=='/microbus/can_receive501': R[tp].append((tt,int(m.steer_auto)))
                    elif tp=='/current_velocity': R[tp].append((tt,m.twist.linear.x))
        lg=os.path.join(d,'inject_log.txt')
        if os.path.exists(lg):
            for line in open(lg):
                mm=re.match(r'(\d+):(\d+):(\d+) position_y_correct=(-?[\d.]+)',line)
                if mm: inj.append((d,tuple(map(int,mm.groups()[:3])),float(mm.group(4))))
    return {k:np.array(v) if v else np.zeros((0,2)) for k,v in R.items()}, inj
def at(a,t):
    i=np.searchsorted(a[:,0],t)-1; return a[max(i,0)]
def main(dirs):
    R,inj=load(dirs)
    cmd=R['/ctrl_cmd']; s=cmd[:,0]; c=cmd[:,1]
    k=np.searchsorted(s,s-0.1); ok=k<np.arange(len(s)); rate=np.full(len(s),np.nan)
    rate[ok]=np.abs((c[ok]-c[k[ok]])/(s[ok]-s[k[ok]]))
    sel=R['/localizer_select_num']; sel=sel[np.isin(sel[:,1],[0,1])]
    sw=[(sel[i,0],int(sel[i,1])) for i in range(1,len(sel)) if sel[i,1]!=sel[i-1,1]]
    cmdsel=R['/localizer_select'][:,0] if len(R['/localizer_select']) else np.array([])
    # injected offsets (time -> value). Times are local time of the vehicle computer
    import datetime as dt
    injt=[]
    for d,(h,m,se),v in inj:
        day=os.path.basename(os.path.normpath(d)); ymd=re.search(r'(\d{8})',day)
        base=dt.datetime.strptime(ymd.group(1) if ymd else '20261107','%Y%m%d')
        injt.append((base.replace(hour=h,minute=m,second=se).timestamp(),v))
    injt.sort()
    rows=[]
    cp=R['/current_pose']
    for t0,to in sw:
        # the difference is measured 0.3 s before the handover: the version from the evening of 2026-11-07 switches after the correction, so at the moment of the handover the two positions already coincide
        g=at(R['/RTK_gnss_pose'],t0-PRE); n=at(R['/ndt_pose'],t0-PRE)
        yr=g[3]; dx=n[1]-g[1]; dy=n[2]-g[2]
        dd=-math.sin(yr)*dx+math.cos(yr)*dy           # leftward offset of the LiDAR/NDT position relative to GNSS
        dpsi=math.degrees((n[3]-g[3]+math.pi)%(2*math.pi)-math.pi)
        smooth=bool(len(cmdsel)) and np.any(np.abs(cmdsel-t0)<1.0)
        w=(cp[:,0]>=t0-0.1)&(cp[:,0]<=t0+0.3); P=cp[w]
        steps=[abs(-math.sin(P[i-1,3])*(P[i,1]-P[i-1,1])+math.cos(P[i-1,3])*(P[i,2]-P[i-1,2])) for i in range(1,len(P))]
        ww=(s>=t0-0.05)&(s<=t0+1.0)
        off=[v for (ti,v) in injt if ti<=t0]; off=off[-1] if off else 0.0
        rows.append(dict(time=dt.datetime.fromtimestamp(t0).strftime('%m-%d %H:%M:%S'),t=t0,to='GNSS' if to==1 else 'LiDAR/NDT',
            method='Smooth Move' if smooth else 'direct',offset_cm=round(-off*100),dd_cm=round(dd*100,1),dpsi_deg=round(dpsi,2),
            step_cm=round(max(steps)*100,1) if steps else np.nan,rate_max=round(np.nanmax(rate[ww])) if ww.any() else np.nan))
    E=pd.DataFrame(rows)
    au=R['/microbus/can_receive501']; v=R['/current_velocity']; B=[]
    for t in np.arange(s[0]+0.2,s[-1]-1.1,0.5):
        if len(E) and np.min(np.abs(E.t.values-(t+0.05)))<2: continue
        if len(au) and at(au,t)[1]==0: continue
        if len(v) and at(v,t)[1]<1.0: continue
        w=(s>=t)&(s<=t+1.05)
        if w.any(): B.append(np.nanmax(rate[w]))
    B=np.array(B)
    return E,B
if __name__=='__main__':
    E,B=main(sys.argv[1:])
    pd.set_option('display.width',200); print(E.drop(columns='t').to_string(index=False))
    if len(B): print('ordinary 1-s windows n=%d median %.0f p90 %.0f max %.0f'%(len(B),np.median(B),np.percentile(B,90),B.max()))
    E.to_csv(os.path.join(os.path.dirname(os.path.abspath(__file__)),'campus_events.csv'),index=False)
