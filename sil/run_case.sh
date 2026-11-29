#!/bin/bash
# Runs one case inside the container. Arguments are passed to roslaunch as they are (e.g. compensation:=true dd:=0.1 out_csv:=/out/x.csv)
source /ws/devel/setup.bash
export ROS_HOME=/out/ros_home; mkdir -p $ROS_HOME
timeout 330 roslaunch sil_driver sil.launch "$@" &
LPID=$!
roscore_pid=""
wait $LPID
