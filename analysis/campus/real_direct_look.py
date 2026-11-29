# Plots the inputs and outputs of the controller around a direct handover on the campus (2026-11-07 17:01:06, 20 cm, to GNSS)
import sys, glob, math
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg
T0=float(sys.argv[1]); D=sys.argv[2]
TOP=['/ctrl_raw_mpc','/ctrl_cmd','/difference_to_waypoint_distance','/current_velocity','/microbus/can_receive502','/closest_waypoint','/current_pose']
ts=get_typestore(Stores.ROS1_NOETIC); rows=[]
for f in sorted(glob.glob(D+'/*.bag')):
    with Reader(f) as r:
        if r.end_time*1e-9 < T0-2 or r.start_time*1e-9 > T0+2: continue
        add={}
        for c in r.connections:
            if c.msgtype not in ts.types: add.update(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef,'data') else c.msgdef, c.msgtype))
        if add: ts.register(add)
        cs=[c for c in r.connections if c.topic in TOP]
        for c,t,raw in r.messages(connections=cs, start=int((T0-1.0)*1e9), stop=int((T0+1.2)*1e9)):
            m=ts.deserialize_ros1(raw,c.msgtype); tt=t*1e-9-T0; tp=c.topic
            if tp in ('/ctrl_raw_mpc','/ctrl_cmd'): v=round(math.degrees(m.cmd.steering_angle)*20,1)
            elif tp=='/difference_to_waypoint_distance': v=(round(m.baselink_distance,3), round(math.degrees(m.baselink_angular),2))
            elif tp=='/current_velocity': v=round(m.twist.linear.x*3.6,1)
            elif tp=='/microbus/can_receive502': v=(m.angle_actual, round(m.angle_deg,1))
            elif tp=='/closest_waypoint': v=m.data
            elif tp=='/current_pose': v=(round(m.pose.position.x,3), round(m.pose.position.y,3))
            rows.append((round(tt,3),tp,v))
rows.sort()
last={}
for tt,tp,v in rows:
    if -0.4<tt<0.8 and tp in ('/ctrl_raw_mpc','/difference_to_waypoint_distance','/microbus/can_receive502','/closest_waypoint'):
        if last.get(tp)!=v: print(tt,tp,v); last[tp]=v
print('speed', [v for tt,tp,v in rows if tp=='/current_velocity'][:3])
