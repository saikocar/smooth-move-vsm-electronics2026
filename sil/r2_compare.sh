#!/bin/bash
# Second review round (2026-11-24). Run on the host (outside the container). Tokoname route, 30 km/h, Tokoname settings (GNSS heading 0.1 deg)
#  A: comparison of recovery laws (direct handover / VSM fixed rate / linear interpolation over a fixed time T=1,2,4 s / exponential tau=1,2 s) x difference x 2 runs
#  B: sweep of the recovery rate (VSM, lateral 0.05-0.4 m/s, heading 0.05-0.4 deg/s)
#  C: lateral and heading differences at the same time (VSM and direct handover)
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
YC=${YC:-0.1}   # GNSS heading rotation (Tokoname setting 0.1; 0 to compare the methods alone)
PF=${PF:-r2}   # name prefix (r2y0 when YC=0)
export YC PF
P=${P:-8}
L=()
DIFFS=("dd:=0.05 dpsi_deg:=0.0|d05" "dd:=0.10 dpsi_deg:=0.0|d10" "dd:=0.20 dpsi_deg:=0.0|d20" "dd:=0.40 dpsi_deg:=0.0|d40" "dd:=0.0 dpsi_deg:=1.0|p1" "dd:=0.0 dpsi_deg:=3.0|p3")
METH=("switch_mode:=route_direct|direct" "recovery_mode:=rate|vsm" "recovery_mode:=fixed_time recovery_time_s:=1.0|ft1" "recovery_mode:=fixed_time recovery_time_s:=2.0|ft2" "recovery_mode:=fixed_time recovery_time_s:=4.0|ft4" "recovery_mode:=exponential recovery_tau_s:=1.0|ex1" "recovery_mode:=exponential recovery_tau_s:=2.0|ex2")
for k in 1 2; do for d in "${DIFFS[@]}"; do for m in "${METH[@]}"; do
  L+=("${PF}A_${m#*|}_${d#*|}_${k} ${m%|*} ${d%|*}"); done; done; done
for r in 0.05 0.1 0.2 0.4; do for dd in 0.10 0.20 0.40; do L+=("${PF}B_rd${r}_dd${dd} rate_d:=$r dd:=$dd dpsi_deg:=0.0"); done
  for p in 1.0 3.0; do L+=("${PF}B_rp${r}_p${p} rate_psi_deg:=$r dd:=0.0 dpsi_deg:=$p"); done; done
for m in "switch_mode:=route_direct|direct" "recovery_mode:=rate|vsm"; do for dd in 0.20 0.40; do for p in -3.0 -1.0 1.0 3.0; do
  L+=("${PF}C_${m#*|}_dd${dd}_p${p} ${m%|*} dd:=$dd dpsi_deg:=$p"); done; done; done
mkdir -p out/sweep_logs
echo "${#L[@]} runs" > out/sweep_logs/${PF}_progress.txt
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n gnss_yaw_correction_deg:=$YC "$@"; echo done $n >> out/sweep_logs/${PF}_progress.txt'
echo ALLDONE >> out/sweep_logs/${PF}_progress.txt
