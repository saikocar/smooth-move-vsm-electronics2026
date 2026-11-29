#!/bin/bash
# Difference with the opposite sign (same direction as at the Tokoname entry: Δd = d_L - d_G > 0). Names neg<k>_yc.._comp.._ddm<|dd|>
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-6}
L=()
for k in 1 2 3; do for yc in 0.1 0.0; do for comp in true false; do for dd in 0.05 0.10 0.20; do
  L+=("neg${k}_yc${yc}_comp${comp}_ddm${dd} compensation:=$comp dd:=-$dd dpsi_deg:=0.0 gnss_yaw_correction_deg:=$yc"); done; done; done; done
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/neg_progress.txt'
echo ALLDONE >> out/sweep_logs/neg_progress.txt
