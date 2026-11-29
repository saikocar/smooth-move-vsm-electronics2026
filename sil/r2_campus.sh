#!/bin/bash
# Second review round (2026-11-24): the lap of the campus test (2026-11-08, Table 4) in the simulator. Run on the host (outside the container).
#  Route: lap around the roundabout on the campus with the start point moved (sentankei_smooth_move_mgrs_loop26_b120.csv)
#        LiDAR/NDT->GNSS on the straight on the west side (7 km/h), GNSS->LiDAR/NDT inside the roundabout circle (8 km/h)
#  Difference: lateral 0-40 cm (added to GNSS on the vehicle, to NDT here; only the difference between the two matters at the handover), heading 0.9 deg (size of the difference measured on the vehicle).
#      The heading difference adds to the lateral one (in the direct handover on the vehicle on 2026-11-07 17:01 the step seen by the controller had the same sign in lateral and heading;
#      combining dd>0 with dpsi>0 in the simulator gives the same response: at 4.9 km/h, 17.6 cm lateral and 0.88 deg, 84 deg against 96 deg on the vehicle)
#  Smooth Move: the 2026-11-07 version used on the vehicle on 2026-11-08 (measures the difference directly from the two poses and waits for the corrected position before switching)
#  Methods: VSM and direct handover, 3 runs each
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-8}
R=/sil/route/sentankei_smooth_move_mgrs_loop26_b120.csv
L=()
for k in 1 2 3; do for m in "switch_mode:=route_direct|direct" "smooth_type:=localizer_smooth_transition_v2|vsm"; do for dd in 0.0 0.10 0.20 0.30 0.40; do
  L+=("r2camp_${m#*|}_dd${dd}_${k} ${m%|*} dd:=$dd dpsi_deg:=0.9 route_csv:=$R start_wp:=3 end_wp:=188"); done; done; done
echo "${#L[@]} runs" > out/sweep_logs/r2camp_progress.txt
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/r2camp_progress.txt'
echo ALLDONE >> out/sweep_logs/r2camp_progress.txt
