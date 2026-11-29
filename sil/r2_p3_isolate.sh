#!/bin/bash
# Second review round (2026-11-24): isolating why, at a heading difference of 3 deg, only the Tokoname version of VSM gives steering-wheel rates of 70-85 deg/s. Run on the host (outside the container).
#  Switches the two changes of the 2026-11-07 version on and off (difference measured directly from the poses / wait for the corrected position). The Tokoname version is also compared. Heading 3 deg, no GNSS heading rotation, 2 runs each.
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-8}
B="gnss_yaw_correction_deg:=0.0 dd:=0.0 dpsi_deg:=3.0"
L=()
for k in 1 2; do
 for pd in true false; do for w in true false; do
  L+=("r2p3_v2_pd${pd}_w${w}_${k} $B smooth_type:=localizer_smooth_transition_v2 use_pose_diff:=$pd wait_corrected_pose:=$w"); done; done
 L+=("r2p3_v1_${k} $B smooth_type:=localizer_smooth_transition")
done
echo "${#L[@]} runs" > out/sweep_logs/r2p3_progress.txt
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/r2p3_progress.txt'
echo ALLDONE >> out/sweep_logs/r2p3_progress.txt
