#!/bin/bash
# run_power.sh - E3: logic power at 2.0 GHz (Table II).
#   ./run_power.sh                    switching activity from the VCD shipped in prebuilt/, applied to
#                                     the netlist shipped in prebuilt/ (the VCD was recorded on it);
#                                     about 10 min
#   ./run_power.sh --gls [--prebuilt] records a new VCD by gate-level simulation of the netlist
#                                     written by run_synth.sh (or prebuilt/, or NTX_NETLIST=<file>);
#                                     about 6 h on one core, 12 GB of RAM, 6 GB of disk
#   Requires OPENROAD, ASAP7 and python3 (and IVERILOG_DIR with --gls).
#
#   The VCD covers WLEN cycles (default 400) of this workload: 64 cores, 16 packets each
#   in each direction, 1518 B packets, RX and TX at the same time, 10-cycle host-memory read
#   latency. With --gls:
#   1. RTL simulation of the workload. It checks every packet and reports the cycles in which
#      RX and TX were both active.
#   2. Gate-level simulation of the same workload, recording a VCD of the WLEN cycles centered
#      in the window where RX and TX overlap.
#   3. OpenROAD report_power on that VCD (scripts/power.tcl); the VCD is deleted unless KEEP_VCD=1.
set -euo pipefail
cd "$(dirname "$0")"
: "${OPENROAD:?set OPENROAD to the OpenROAD binary}"
: "${ASAP7:?set ASAP7 to the directory containing asap7sc7p5t_28/}"
WLEN=${WLEN:-400}
W=results/power; mkdir -p $W synth/out
. scripts/netlist.sh
GLS=0; PB=""
for a in "$@"; do case $a in --gls) GLS=1 ;; --prebuilt) PB=--prebuilt ;; *) echo "unknown option $a"; exit 1 ;; esac; done

report() {   # $1 = netlist, $2 = VCD
    echo "[E3] OpenROAD report_power (about 10 min)"
    python3 scripts/prep_sta_netlist.py "$1" synth/out/ntx_top_pwr.v
    ASAP7=$ASAP7 NETLIST=synth/out/ntx_top_pwr.v BBDIR=synth/sram_bb POWER_VCD=$2 PWR_SCOPE=tb_rx_v2_top/dut \
        "$OPENROAD" -no_init -exit scripts/power.tcl > $W/power.log 2>&1
    python3 scripts/power_summary.py $W/power.log | tee results/power.txt
}

if [ $GLS = 0 ]; then
    [ -f prebuilt/ntx_power.vcd.gz ] || { echo "prebuilt/ntx_power.vcd.gz is missing; use --gls"; exit 1; }
    [ -z "${NTX_NETLIST:-}" ] || echo "[E3] note: NTX_NETLIST is ignored; the shipped VCD belongs to the prebuilt netlist"
    NTX_NETLIST="" pick_netlist --prebuilt
    gunzip -c prebuilt/ntx_power.vcd.gz > $W/ntx.vcd
    report "$NL" $W/ntx.vcd
    rm -f $W/ntx.vcd
    exit 0
fi

: "${IVERILOG_DIR:?set IVERILOG_DIR to the directory with iverilog and vvp}"
pick_netlist "$PB"
P="-Ptb_rx_v2_top.NC=64 -Ptb_rx_v2_top.PER_BATCH=16 -Ptb_rx_v2_top.RD_LAT=10"
CELLS=$ASAP7/asap7sc7p5t_28/Verilog

echo "[E3] 1/3 RTL simulation of the power workload (about 5 min)"
"$IVERILOG_DIR/iverilog" -g2012 -o $W/rtl.vvp $P $(cat sim/files.txt) > $W/rtl.cmp 2>&1
"$IVERILOG_DIR/vvp" -n $W/rtl.vvp +DO_TX > $W/rtl.log 2>&1; rm -f $W/rtl.vvp
grep -m1 '^RESULT' $W/rtl.log | grep -o '\(PASS\|FAIL\) errors=[0-9]*'
grep -q 'PASS errors=0' $W/rtl.log || { echo "[E3] RTL simulation did not PASS"; exit 1; }
read RF RL TF TL < <(grep -m1 '^ACTIVE' $W/rtl.log | sed -E 's/.*rx_first=([0-9]+) rx_last=([0-9]+) tx_first=([0-9]+) tx_last=([0-9]+).*/\1 \2 \3 \4/')
OS=$(( RF > TF ? RF : TF )); OE=$(( RL < TL ? RL : TL ))
[ $((OE - OS)) -ge $WLEN ] || { echo "[E3] RX/TX overlap [$OS,$OE] is shorter than $WLEN cycles"; exit 1; }
WS=$(( OS + (OE - OS - WLEN) / 2 ))
echo "[E3] RX active [$RF,$RL], TX active [$TF,$TL] -> VCD window [$WS,$((WS + WLEN))]"

echo "[E3] 2/3 gate-level simulation up to the end of the window (about 6 h)"
SRAMS=$(grep -E '_sram\.v$|fake_nic_dense\.v$|tb/' sim/files.txt)
"$IVERILOG_DIR/iverilog" -g2012 -DGL_SIM -s tb_rx_v2_top -o $W/gls.vvp $P \
    $CELLS/asap7sc7p5t_SEQ_RVT_TT_220101.v $CELLS/asap7sc7p5t_SIMPLE_RVT_TT_201020.v \
    $CELLS/asap7sc7p5t_INVBUF_RVT_TT_201020.v $CELLS/asap7sc7p5t_AO_RVT_TT_201020.v \
    $CELLS/asap7sc7p5t_OA_RVT_TT_201020.v $SRAMS $NL > $W/gls.cmp 2>&1 \
    || { echo "[E3] gate-level compile failed, see $W/gls.cmp"; exit 1; }
"$IVERILOG_DIR/vvp" -n $W/gls.vvp +DO_TX +VCD=$W/ntx.vcd +VCD_START=$WS +VCD_CYCLES=$WLEN > $W/gls.log 2>&1
rm -f $W/gls.vvp
grep -E 'VCD dump start|VCD window done' $W/gls.log

report "$NL" $W/ntx.vcd
[ "${KEEP_VCD:-0}" = 1 ] || rm -f $W/ntx.vcd
