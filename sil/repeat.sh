#!/bin/bash
# Repetitions (r1-r3) to see the spread at differences similar to Tokoname. Names rep<k>_yc.._comp.._dd.._dpsi..
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-6}
L=()
for k in 1 2 3; do for yc in 0.1 0.0; do for comp in true false; do for dd in 0.0 0.05 0.10 0.20; do
  L+=("rep${k}_yc${yc}_comp${comp}_dd${dd}_dpsi0 compensation:=$comp dd:=$dd dpsi_deg:=0.0 gnss_yaw_correction_deg:=$yc"); done; done; done; done
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/repeat_progress.txt'
echo ALLDONE >> out/sweep_logs/repeat_progress.txt
