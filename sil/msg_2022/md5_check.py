# -*- coding: utf-8 -*-
# Inside the container: python md5_check.py <WaypointParam.msg>  ... compares with the md5 expected by the vehicle executables
import sys, os, genmsg, genmsg.msg_loader, genmsg.gentools
sp = {'std_msgs': ['/opt/ros/melodic/share/std_msgs/msg'], 'geometry_msgs': ['/opt/ros/melodic/share/geometry_msgs/msg'],
      'autoware_msgs': ['/src_ros1/autoware/messages/autoware_msgs/msg']}
ctx = genmsg.MsgContext.create_default()
spec = genmsg.msg_loader.load_msg_from_file(ctx, sys.argv[1], 'autoware_msgs/WaypointParam')
genmsg.msg_loader.load_depends(ctx, spec, sp)
print(genmsg.gentools.compute_md5(ctx, spec))
