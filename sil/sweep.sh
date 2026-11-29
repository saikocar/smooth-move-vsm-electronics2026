#!/bin/bash
# On the host (outside the container): with/without correction x size of the difference x with/without the 0.1 deg GNSS heading rotation. P runs in parallel
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-8}
jobs_list=()
for yc in 0.1 0.0; do
 for comp in true false; do
  for dd in 0.0 0.05 0.10 0.20 0.30 0.40 0.50 0.60 0.80; do jobs_list+=("yc${yc}_comp${comp}_dd${dd}_dpsi0 compensation:=$comp dd:=$dd dpsi_deg:=0.0 gnss_yaw_correction_deg:=$yc"); done
  for ps in 0.25 0.5 1.0 2.0 3.0; do jobs_list+=("yc${yc}_comp${comp}_dd0.0_dpsi${ps} compensation:=$comp dd:=0.0 dpsi_deg:=$ps gnss_yaw_correction_deg:=$yc"); done
 done
done
mkdir -p out/sweep_logs
printf '%s\n' "${jobs_list[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/progress.txt'
echo ALLDONE >> out/sweep_logs/progress.txt
