#!/bin/bash
# run_sta.sh - E2: timing at 2.0 GHz.
#   ./run_sta.sh                       the netlist written by run_synth.sh
#   ./run_sta.sh --prebuilt            the netlist shipped in prebuilt/ (no synthesis needed)
#   NTX_NETLIST=<file> ./run_sta.sh    any other netlist
#   Requires OPENROAD (OpenROAD binary), ASAP7 and python3; about 50 min and 10 GB of RAM.
set -euo pipefail
cd "$(dirname "$0")"
: "${OPENROAD:?set OPENROAD to the OpenROAD binary}"
: "${ASAP7:?set ASAP7 to the directory containing asap7sc7p5t_28/}"
mkdir -p results
. scripts/netlist.sh
pick_netlist "${1:-}"
python3 scripts/prep_sta_netlist.py "$NL" synth/out/ntx_top_sta.v
echo "[E2] OpenROAD timing analysis and repair (about 50 min)"
ASAP7=$ASAP7 NETLIST=synth/out/ntx_top_sta.v BBDIR=synth/sram_bb \
    "$OPENROAD" -no_init -exit scripts/sta.tcl > results/sta.log 2>&1
grep -E "^(repair pass|SETUP|HOLD|Design area)" results/sta.log | tee results/sta.txt
