#!/usr/bin/env bash
# The 56 closed-loop runs of steps 5C to 5E in mixed traffic: 20 vehicles = the ego + 13 self driving
# + 6 human driven (half of them silent), on-board sensor on, attackers may be self driving cars.
# About 5 h. Existing bags are skipped, so it can be started again after an interruption.
#
#   m6_seed{1..4}_{intent,status}                                    5C honest                       8
#   m6_seed{1..4}_{intent_shift,const_pos_offset,ghost_sybil}_{0.1,0.3}   5D attacked               24
#   m6l_seed{1..4}_{intent_shift,const_speed_offset}_1.0             5D lures, every sender lies     8
#   m6s_*  standoff rule OFF (it is on in all other runs), same 13 cases as batch s5                13
#   m6e_*  5E, 120 s: honest, intent_equivocation 0.1 and 0.3. Every car receives in all runs here.  3
#
# Then: ./dev.sh python3 tools/check_fleet.py bags/<bag> --silent 0.5
cd "$(dirname "$0")/.." || exit 1
export VEHICLES=19 CAVS=13 SILENT=0.5 SENSOR=true ATTACK_CAVS=true ARCHIVE=1
X=/ws/src/cav_v2x/config/experiments; R=tools/run_experiment.sh
PREFIX=m6 ATTACKS=none FRACS=0.0 TAG=intent $R
PREFIX=m6 ATTACKS=none FRACS=0.0 TAG=status CFG=$X/status_only.yaml $R
PREFIX=m6 $R
PREFIX=m6l ATTACKS="intent_shift const_speed_offset" FRACS=1.0 CFG=$X/lure_speed.yaml $R
PREFIX=m6s ATTACKS=none FRACS=0.0 TAG=honest CFG=$X/standoff_off.yaml $R
SEEDS=4 PREFIX=m6s ATTACKS=const_pos_offset FRACS=0.1 CFG=$X/standoff_off.yaml $R
PREFIX=m6s ATTACKS=ghost_sybil CFG=$X/standoff_off.yaml $R
export DUR=120 SEEDS=1 PREFIX=m6e          # with CPU samples in /tmp/m6e_cpu_<fraction>.log
for f in 0.0 0.1 0.3; do
  tools/cpu_sampler.sh /tmp/m6e_cpu_$f.log &
  if [ $f = 0.0 ]; then ATTACKS=none FRACS=$f TAG=honest $R; else ATTACKS=intent_equivocation FRACS=$f $R; fi
  wait
done
echo "SERIES DONE: $(ls -d bags/m6_* bags/m6l_* bags/m6s_* bags/m6e_* | wc -l) of 56 bags"
