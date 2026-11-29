#!/bin/bash
# Handover used before Smooth Move (direct, by fusion_select in the route). Names dir<k>_yc.._dd<tag>_dpsi..
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-6}
L=()
for yc in 0.1 0.0; do
  for dd in 0.0 0.05 0.10 0.20 0.30 0.40 0.50; do L+=("dir1_yc${yc}_dd${dd}_dpsi0 switch_mode:=route_direct dd:=$dd dpsi_deg:=0.0 gnss_yaw_correction_deg:=$yc"); done
  for ps in 0.25 0.5 1.0 2.0 3.0; do L+=("dir1_yc${yc}_dd0.0_dpsi${ps} switch_mode:=route_direct dd:=0.0 dpsi_deg:=$ps gnss_yaw_correction_deg:=$yc"); done
  for k in 1 2 3; do for dd in 0.05 0.10 0.20; do L+=("dirneg${k}_yc${yc}_ddm${dd} switch_mode:=route_direct dd:=-$dd dpsi_deg:=0.0 gnss_yaw_correction_deg:=$yc"); done; done
done
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/dir_progress.txt'
echo ALLDONE >> out/sweep_logs/dir_progress.txt
