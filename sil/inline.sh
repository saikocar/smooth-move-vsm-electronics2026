#!/bin/bash
# Check of the exit handover with the GNSS correction applied as on the vehicle (one node applies the correction and publishes 4 topics at once). Names inl<k>_yc.._comp.._dd<tag>
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-6}
L=()
for k in 1 2; do for yc in 0.0 0.1; do for comp in true false; do for dd in 0.50 0.20 -0.10; do
  t=${dd/-/m}; L+=("inl${k}_yc${yc}_comp${comp}_dd${t} gnss_inline:=true compensation:=$comp dd:=$dd dpsi_deg:=0.0 gnss_yaw_correction_deg:=$yc"); done; done; done; done
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/inl_progress.txt'
echo ALLDONE >> out/sweep_logs/inl_progress.txt
