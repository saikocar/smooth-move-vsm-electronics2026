#!/bin/bash
# Inside the container: /src_ros1 = ROS 1 source of the vehicle software (snapshot-20260925), /sil = this sil folder, /ws = workspace
set -e
A=/src_ros1/autoware
mkdir -p /ws/src && cd /ws/src
for p in common/autoware_build_flags common/amathutils_lib common/autoware_health_checker common/ros_observer common/vehicle_sim_model \
         messages/autoware_msgs messages/autoware_config_msgs messages/autoware_can_msgs messages/tablet_socket_msgs messages/autoware_system_msgs \
         core_planning/mpc_follower core_planning/lookahead_ratio_magn core_planning/twist_filter core_planning/twist_gate core_planning/cmd_selector \
         simulation/wf_simulator; do
  ln -sfn $A/$p $(basename $p)
done
ln -sfn /sil/sil_connector sil_connector
ln -sfn /sil/sil_driver sil_driver
ln -sfn /sil/sil_vehicle_bin sil_vehicle_bin
source /opt/ros/melodic/setup.bash
cd /ws && catkin config --extend /opt/ros/melodic --cmake-args -DCMAKE_BUILD_TYPE=Release >/dev/null
catkin build --no-status --summarize 2>&1 | tail -40
