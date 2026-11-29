#!/bin/bash
# Second review round (2026-11-24): comparison of recovery laws (for the figure of the trade-off between rate and time). Run on the host (outside the container).
#  Node: the 2026-11-07 version (the version used on the vehicle on the campus) with the selectable recovery law. Tokoname route, 30 km/h, no GNSS heading rotation. 1 run each.
#  fixed rate r / smooth (quintic polynomial, rate limit 0.4 and acceleration limit a) / jerk-limited (clothoid, rate and acceleration limit 0.4 and jerk limit j) / exponential tau / fixed time T
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-8}
B="smooth_type:=localizer_smooth_transition_v2 gnss_yaw_correction_deg:=0.0"
M=()
for r in 0.05 0.1 0.2 0.4; do M+=("recovery_mode:=rate rate_d:=$r rate_psi_deg:=$r|rate$r"); done
for a in 0.05 0.1 0.2 0.4; do M+=("recovery_mode:=smooth rate_d:=0.4 rate_psi_deg:=0.4 smooth_acc_d:=$a smooth_acc_psi_deg:=$a|smooth$a"); done
for j in 0.05 0.1 0.2 0.4 0.8 1.6 3.2; do M+=("recovery_mode:=jerk rate_d:=0.4 rate_psi_deg:=0.4 smooth_acc_d:=0.4 smooth_acc_psi_deg:=0.4 jerk_d:=$j jerk_psi_deg:=$j|jerk$j"); done
for t in 1 2 4 8; do M+=("recovery_mode:=exponential recovery_tau_s:=$t|exp$t"); M+=("recovery_mode:=fixed_time recovery_time_s:=$t|fixed$t"); done
D=("dd:=0.05 dpsi_deg:=0.0|d05" "dd:=0.10 dpsi_deg:=0.0|d10" "dd:=0.20 dpsi_deg:=0.0|d20" "dd:=0.40 dpsi_deg:=0.0|d40" "dd:=0.0 dpsi_deg:=1.0|p1" "dd:=0.0 dpsi_deg:=3.0|p3")
L=()
for m in "${M[@]}"; do for d in "${D[@]}"; do L+=("r2prof_${m#*|}_${d#*|} $B ${m%|*} ${d%|*}"); done; done
mkdir -p out/sweep_logs; echo "${#L[@]} runs" > out/sweep_logs/r2prof_progress.txt
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/r2prof_progress.txt'
echo ALLDONE >> out/sweep_logs/r2prof_progress.txt
