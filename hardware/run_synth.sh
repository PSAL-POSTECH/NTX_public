#!/bin/bash
# run_synth.sh - E1: logic synthesis and logic area (Table II).
#   ./run_synth.sh             synthesizes the RTL with Yosys (about 15 min)
#   ./run_synth.sh --prebuilt  no synthesis: reports the area of the netlist shipped in prebuilt/
#   Requires YOSYS (Yosys 0.63), ASAP7 (directory containing asap7sc7p5t_28/) and python3.
#   Writes results/area_breakdown.txt.
set -euo pipefail
cd "$(dirname "$0")"
: "${ASAP7:?set ASAP7 to the directory containing asap7sc7p5t_28/}"
LIB=$ASAP7/asap7sc7p5t_28/LIB/NLDM/asap7sc7p5t_FULL_RVT_TT_merged.lib
mkdir -p results synth/out
. scripts/netlist.sh
if [ "${1:-}" = "--prebuilt" ] || [ -n "${NTX_NETLIST:-}" ]; then
    pick_netlist "${1:-}"
else
    : "${YOSYS:?set YOSYS to a Yosys 0.63 binary}"
    echo "[E1] Logic synthesis (about 15 min)"
    sed "s#ASAP7_DIR#$ASAP7#g" synth/synth.ys.in > synth/synth.ys
    (cd synth && "$YOSYS" -q -l out/synth.log -s synth.ys > /dev/null)
    NL=synth/out/ntx_top_mapped.v
fi
python3 scripts/area_breakdown.py "$NL" "$LIB" | tee results/area_breakdown.txt
