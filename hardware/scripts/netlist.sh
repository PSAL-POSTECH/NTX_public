# netlist.sh - sourced by run_synth.sh, run_sta.sh and run_power.sh to choose the netlist.
#   NTX_NETLIST=<file>  a netlist given by the user (e.g. synthesized elsewhere)
#   --prebuilt          the netlist we synthesized, shipped in prebuilt/ (no synthesis needed)
#   (default)           the netlist written by ./run_synth.sh (synth/out/ntx_top_mapped.v)
pick_netlist() {
    mkdir -p synth/out
    if [ -n "${NTX_NETLIST:-}" ]; then
        NL=$NTX_NETLIST
        [ -f "$NL" ] || { echo "NTX_NETLIST=$NL does not exist"; exit 1; }
    elif [ "${1:-}" = "--prebuilt" ]; then
        gunzip -c prebuilt/ntx_top_mapped.v.gz > synth/out/ntx_top_prebuilt.v
        NL=synth/out/ntx_top_prebuilt.v
    else
        NL=synth/out/ntx_top_mapped.v
        [ -f "$NL" ] || { echo "run ./run_synth.sh first (it writes $NL), or pass --prebuilt"; exit 1; }
    fi
    echo "netlist: $NL"
}
