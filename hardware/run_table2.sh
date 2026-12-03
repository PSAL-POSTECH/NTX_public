#!/bin/bash
# run_table2.sh - Table II (logic area and power of NTX) and timing at 2.0 GHz.
#   ./run_table2.sh             E1 synthesizes the RTL (about 15 min), then E2 analyzes the timing of
#                               that netlist (about 50 min) and E3 the power (about 10 min) in parallel
#   ./run_table2.sh --prebuilt  E1 and E2 use the netlist shipped in prebuilt/ instead of synthesizing
#   RUN_GLS=1 ./run_table2.sh   E3 records a new VCD by gate-level simulation (adds about 6 h)
#   Writes results/table2.txt and results/table2.csv; logs are in results/log_*.txt.
set -uo pipefail
cd "$(dirname "$0")"
mkdir -p results
PB=${1:-}
t0=$(date +%s)
stamp() { echo "[$(date '+%F %T')] $*"; }

stamp "E1 logic area"
./run_synth.sh $PB > results/log_e1_synth.txt 2>&1 || { stamp "E1 failed, see results/log_e1_synth.txt"; exit 1; }
stamp "E1 done; E2 timing and E3 power"
GLS=""; [ "${RUN_GLS:-0}" = 1 ] && GLS=--gls
( ./run_sta.sh   $PB      > results/log_e2_sta.txt   2>&1; stamp "E2 timing done (exit $?)" ) &
( ./run_power.sh $GLS $PB > results/log_e3_power.txt 2>&1; stamp "E3 power done (exit $?)" ) &
wait

python3 scripts/table2.py results | tee results/table2.txt
stamp "all done in $(( ($(date +%s) - t0) / 60 )) min"
