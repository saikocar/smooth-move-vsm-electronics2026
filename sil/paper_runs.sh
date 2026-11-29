#!/bin/bash
# For the figures of the article: Tokoname settings (GNSS heading 0.1 deg), lateral difference in the same direction as at Tokoname (dd<0 in the driver node), heading difference in both directions.
# Smooth Move and the handover used before Smooth Move (direct, by fusion_select in the route). Names pap_<mode>_dd<tag>_dpsi<tag>
cd "${SIL_WORK:?set SIL_WORK to the SIL work directory, see README}"
P=${P:-6}
L=()
for mode in smooth route_direct; do
  for dd in 0.0 0.05 0.077 0.10 0.20 0.30 0.40 0.50; do L+=("pap_${mode}_ddm${dd}_dpsi0 switch_mode:=$mode dd:=-$dd dpsi_deg:=0.0 gnss_yaw_correction_deg:=0.1"); done
  for ps in 0.25 0.5 1.0 2.0 3.0; do
    L+=("pap_${mode}_dd0_dpsi${ps} switch_mode:=$mode dd:=0.0 dpsi_deg:=$ps gnss_yaw_correction_deg:=0.1")
    L+=("pap_${mode}_dd0_dpsim${ps} switch_mode:=$mode dd:=0.0 dpsi_deg:=-$ps gnss_yaw_correction_deg:=0.1")
  done
done
printf '%s\n' "${L[@]}" | xargs -P $P -I{} bash -c 'set -- {}; n=$1; shift; [ -f out/$n.csv ] || bash sil/run_one.sh $n "$@"; echo done $n >> out/sweep_logs/pap_progress.txt'
echo ALLDONE >> out/sweep_logs/pap_progress.txt
