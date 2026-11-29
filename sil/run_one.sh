#!/bin/bash
# On the host: runs one case in the container. $1 = name, the rest are roslaunch arguments
N=$1; shift
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
podman run --rm --name sil_$N -v "${SRC_ROS1:?set SRC_ROS1 to the ROS 1 source of the vehicle software}":/src_ros1:ro -v $PWD/sil:/sil:ro -v $PWD/vehicle_bin:/vb:ro \
  -v $PWD/ws:/ws -v $PWD/out:/out sil-smooth-move:melodic bash /sil/run_case.sh out_csv:=/out/$N.csv "$@" > out/$N.stdout 2>&1
