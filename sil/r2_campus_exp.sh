#!/bin/bash
# Additional vehicle tests (2026-11-28): on the campus lap, tries the exponential law of earlier work (Hasegawa 2023, Tanifuji 2025; first-order lag with time constant tau). Run on the host (outside the container).
#  tau = 5 s corresponds to the weight beta = 0.1 of Hasegawa 2023; tau = 2 s is the same as in the Tokoname simulation (Figure 13). Compared with VSM from r2_campus.sh and the clothoid law (r2_campus_jerk.sh).
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-4}
R=/sil/route/sentankei_smooth_move_mgrs_loop26_b120.csv
B="smooth_type:=localizer_smooth_transition_v2 route_csv:=$R start_wp:=3 end_wp:=188"
L=()
for k in 1 2 3; do for t in 2 5; do for dd in 0.10 0.40; do
  L+=("r2campe_exp${t}_dd${dd}_${k} $B recovery_mode:=exponential recovery_tau_s:=$t dd:=$dd dpsi_deg:=0.9"); done; done; done
mkdir -p out/sweep_logs; echo "${#L[@]} runs" > out/sweep_logs/r2campe_progress.txt
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/r2campe_progress.txt'
echo ALLDONE >> out/sweep_logs/r2campe_progress.txt
