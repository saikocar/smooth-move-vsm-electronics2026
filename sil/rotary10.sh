#!/bin/bash
# Estimate for a planned test: 10 km/h, difference ±20 cm (and ±10 cm), Smooth Move and the direct handover used before it, no GNSS heading rotation. 3 runs each
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-6}
L=()
for k in 1 2; do for mode in smooth route_direct; do for dd in 0.05 -0.05 0.10 -0.10 0.20 -0.20; do
  t=${dd/-/m}; L+=("ok10_${k}_${mode}_dd${t} switch_mode:=$mode speed_kmh:=10 dd:=$dd dpsi_deg:=0.0 gnss_yaw_correction_deg:=0.0"); done; done; done
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/ok10_progress.txt'
echo ALLDONE >> out/sweep_logs/ok10_progress.txt
