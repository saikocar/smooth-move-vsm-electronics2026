#!/bin/bash
# Preparation of the vehicle tests (2026-11-26): on the campus lap (same route and same direction of the difference as r2_campus.sh), selects the limit of the jerk-limited recovery law (clothoid). Run on the host (outside the container).
#  On the campus the speed is 7-8 km/h, about 1/4 of Tokoname (about 30 km/h). For the same correction profile, the steering-wheel rate grows inversely with the square of the vehicle speed
#  (curvature = second derivative of the correction over distance = second derivative over time / v^2), so j = 0.4-0.8, which was gentle at Tokoname, corresponds to 1/16 of that, 0.025-0.05, on the campus.
#  Compared with the VSM (0.1 m/s) runs of r2_campus.sh. Runs with difference 0 give the baseline.
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-4}
R=/sil/route/sentankei_smooth_move_mgrs_loop26_b120.csv
B="smooth_type:=localizer_smooth_transition_v2 route_csv:=$R start_wp:=3 end_wp:=188"
L=()
for k in 1 2 3; do for j in 0.0125 0.025 0.05 0.1 0.2; do for dd in 0.10 0.20 0.40; do
  L+=("r2campj_jerk${j}_dd${dd}_${k} $B recovery_mode:=jerk rate_d:=0.4 rate_psi_deg:=0.4 smooth_acc_d:=0.4 smooth_acc_psi_deg:=0.4 jerk_d:=$j jerk_psi_deg:=$j dd:=$dd dpsi_deg:=0.9"); done; done; done
mkdir -p out/sweep_logs; echo "${#L[@]} runs" > out/sweep_logs/r2campj_progress.txt
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/r2campj_progress.txt'
echo ALLDONE >> out/sweep_logs/r2campj_progress.txt
