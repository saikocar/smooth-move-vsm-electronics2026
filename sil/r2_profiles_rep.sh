#!/bin/bash
# Second review round (2026-11-24): runs the main points of r2_profiles.sh 2 more times each (the first run is the one from r2_profiles.sh). Run on the host (outside the container).
#  Output: out/r2prof_<law><value>_<difference>_r<run>.csv. Runs with difference 0 (no correction) are the reference for the ordinary steering-wheel rate at that location.
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-8}
B="smooth_type:=localizer_smooth_transition_v2 gnss_yaw_correction_deg:=0.0"
M=()
for r in 0.05 0.1 0.2 0.4; do M+=("recovery_mode:=rate rate_d:=$r rate_psi_deg:=$r|rate$r"); done
for j in 0.2 0.4 0.8 1.6; do M+=("recovery_mode:=jerk rate_d:=0.4 rate_psi_deg:=0.4 smooth_acc_d:=0.4 smooth_acc_psi_deg:=0.4 jerk_d:=$j jerk_psi_deg:=$j|jerk$j"); done
for t in 1 2 4 8; do M+=("recovery_mode:=exponential recovery_tau_s:=$t|exp$t"); M+=("recovery_mode:=fixed_time recovery_time_s:=$t|fixed$t"); done
D=("dd:=0.10 dpsi_deg:=0.0|d10" "dd:=0.40 dpsi_deg:=0.0|d40" "dd:=0.0 dpsi_deg:=3.0|p3")
L=()
for k in 2 3; do for m in "${M[@]}"; do for d in "${D[@]}"; do L+=("r2prof_${m#*|}_${d#*|}_r$k $B ${m%|*} ${d%|*}"); done; done; done
for k in 1 2 3; do L+=("r2prof_rate0.1_d00_r$k $B recovery_mode:=rate rate_d:=0.1 rate_psi_deg:=0.1 dd:=0.0 dpsi_deg:=0.0"); done
mkdir -p out/sweep_logs; echo "${#L[@]} runs" > out/sweep_logs/r2prep_progress.txt
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/r2prep_progress.txt'
echo ALLDONE >> out/sweep_logs/r2prep_progress.txt
