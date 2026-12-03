#!/bin/bash
# MacSwap, NTX, 4 cores: gem5 run script for one offered load.
#
# Usage:
#   configs/macswap/ntx-4c.sh --num-nics 1 --num-queues 4 --script dpdk-testpmd-4core-6lcore.sh --freq 3GHz \
#       --packet-rate <packets per second> --packet-size <bytes> --outdir <directory>
# Optional environment:
#   DEBUG_FLAGS="--debug-flags=LoadgenLatency"   print the latency of every packet to simout
#   NTX_REL_MAX_TICK=<ticks>                     shorter run, for a functional check only
#   NTX_GEM5_DIR, NTX_RESOURCES                  use another gem5 tree or resources directory
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
GEM5_DIR=${NTX_GEM5_DIR:-$ROOT/gem5}
RES=${NTX_RESOURCES:-$ROOT/resources}
KERNEL=$RES/kernel/vmlinux
BOOTLOADER=$RES/kernel/boot.arm64
DISK=$RES/disks/ntx-macswap-mq/rootfs.ext2
CKPT_DIR=$RES/ckpts/macswap-ntx-4c
GUEST_SCRIPT_DIR=$ROOT/configs/guest
REL_MAX_TICK=${NTX_REL_MAX_TICK:-57021000000}

CACHE_CONFIG="--caches --l2cache --l3cache --l3_size 16MB --l3_assoc 16 --ddio-enabled --l1i_size=64kB --l1i_assoc=8 \
--l1d_size=64kB --l1d_assoc=8 --l2_size=1MB --l2_assoc=8 --cacheline_size=64"
CPU_CONFIG="--param=system.l3.mshrs=736 --param=system.cpu[0:5].l2cache.mshrs=46 --param=system.cpu[0:5].dcache.mshrs=20 --param=system.cpu[0:5].icache.mshrs=20 \
  --param=system.l3.tgts_per_mshr=12 --param=system.cpu[0:5].l2cache.tgts_per_mshr=12 --param=system.cpu[0:5].dcache.tgts_per_mshr=20 --param=system.cpu[0:5].icache.tgts_per_mshr=20 \
  --param=system.l3.data_latency=30 --param=system.l3.response_latency=30 --param=system.l3.tag_latency=30 --param=system.l3.ddio_way_part=4 \
  --param=system.cpu[0:5].l2cache.clusivity='mostly_incl' \
  --param=system.switch_cpus[0:5].decodeWidth=8 --param=system.l3.is_llc=True \
  --param=system.switch_cpus[0:5].numROBEntries=512 --param=system.switch_cpus[0:5].numIQEntries=512 \
  --param=system.switch_cpus[0:5].LQEntries=248 --param=system.switch_cpus[0:5].SQEntries=248 \
  --param=system.switch_cpus[0:5].numPhysIntRegs=256 --param=system.switch_cpus[0:5].numPhysFloatRegs=256 --param=system.switch_cpus[0:5].numPhysVecRegs=256 --param=system.switch_cpus[0:5].numPhysVecPredRegs=64 \
  --param=system.switch_cpus[0:5].branchPred.BTBEntries=16384 --param=system.switch_cpus[0:5].issueWidth=8 \
  --param=system.switch_cpus[0:5].commitWidth=8 --param=system.switch_cpus[0:5].dispatchWidth=8 \
  --param=system.switch_cpus[0:5].fetchWidth=8 --param=system.switch_cpus[0:5].wbWidth=8 \
  --param=system.switch_cpus[0:5].squashWidth=8 --param=system.switch_cpus[0:5].renameWidth=8 \
  --param=system.cpu[0:4].dcache.enable_dta=True --param=system.cpu[0:4].l2cache.enable_dta=True --param=system.l3.enable_dta=True --param=system.cpu[0:4].toL2Bus.enable_dta=True --param=system.membus.enable_dta=True"

usage() {
  echo "usage: $0 --num-nics 1 --num-queues 4 --script dpdk-testpmd-4core-6lcore.sh --freq 3GHz" \
       "--packet-rate <packets per second> --packet-size <bytes> --outdir <directory>" >&2
  exit 1
}

num_nics="" num_queues="" GUEST_SCRIPT="" PACKET_RATE="" PACKET_SIZE="" Freq="" RUNDIR=""
TEMP=$(getopt -o 'h' --long num-nics:,num-queues:,script:,packet-rate:,packet-size:,freq:,outdir:,help \
       -n "$(basename "$0")" -- "$@") || usage
eval set -- "$TEMP"
while true; do
  case "$1" in
    --num-nics) num_nics=$2; shift 2 ;;
    --num-queues) num_queues=$2; shift 2 ;;
    --script) GUEST_SCRIPT=$2; shift 2 ;;
    --packet-rate) PACKET_RATE=$2; shift 2 ;;
    --packet-size) PACKET_SIZE=$2; shift 2 ;;
    --freq) Freq=$2; shift 2 ;;
    --outdir) RUNDIR=$2; shift 2 ;;
    -h | --help) usage ;;
    --) shift; break ;;
    *) usage ;;
  esac
done
for v in num_nics num_queues GUEST_SCRIPT PACKET_RATE PACKET_SIZE Freq RUNDIR; do
  [ -n "${!v}" ] || usage
done
# The checkpoint was taken with this NIC count, queue count and guest script.
if [ "$num_nics" != 1 ] || [ "$num_queues" != 4 ] || [ "$GUEST_SCRIPT" != dpdk-testpmd-4core-6lcore.sh ]; then
  echo "$0: this configuration needs --num-nics 1 --num-queues 4 --script dpdk-testpmd-4core-6lcore.sh" >&2
  exit 1
fi

CPUTYPE="O3_ARM_v7a_3"
GEM5TYPE="opt"
LOADGENMODE="Static"
DEBUG_FLAGS=${DEBUG_FLAGS:-}
CONFIGARGS="$CACHE_CONFIG $CPU_CONFIG  --cpu-clock=$Freq -r 1 --loadgen-start=9356494393767 --rel-max-tick=$REL_MAX_TICK --packet-rate=$PACKET_RATE --packet-size=$PACKET_SIZE --loadgen-mode=$LOADGENMODE \
  --warmup-dpdk 11000000"

run_simulation() {
  echo "Running command:"
  echo "$GEM5_DIR/build/ARM/gem5.$GEM5TYPE" $DEBUG_FLAGS --outdir="$RUNDIR" \
  "$GEM5_DIR"/configs/example/fs.py --cpu-type=$CPUTYPE \
  --kernel="$KERNEL" --disk="$DISK" --bootloader="$BOOTLOADER" --root=/dev/sda \
  --num-cpus=$(($num_queues+2)) --mem-type=DDR4_2400_16x4 --mem-channels=4 --mem-size=8192MB --script="$GUEST_SCRIPT_DIR/$GUEST_SCRIPT" \
  --num-nics="$num_nics" --num-loadgens="$num_nics" --num-queues="$num_queues" --is-m2func --enable-dta --num-dta-worker=64 --num-dta-queue="$num_queues" --etherlink-speed="400Gbps" --dta-m2func-range=2560 \
  --checkpoint-dir="$CKPT_DIR" $CONFIGARGS

  "$GEM5_DIR/build/ARM/gem5.$GEM5TYPE" $DEBUG_FLAGS --outdir="$RUNDIR" \
  "$GEM5_DIR"/configs/example/fs.py --cpu-type=$CPUTYPE \
  --kernel="$KERNEL" --disk="$DISK" --bootloader="$BOOTLOADER" --root=/dev/sda \
  --num-cpus=$(($num_queues+2)) --mem-type=DDR4_2400_16x4 --mem-channels=4 --mem-size=8192MB --script="$GUEST_SCRIPT_DIR/$GUEST_SCRIPT" \
  --num-nics="$num_nics" --num-loadgens="$num_nics" --num-queues="$num_queues" --is-m2func --enable-dta --num-dta-worker=64 --num-dta-queue="$num_queues" --etherlink-speed="400Gbps" --dta-m2func-range=2560 \
  --checkpoint-dir="$CKPT_DIR" $CONFIGARGS
}

mkdir -p "$RUNDIR"
run_simulation > "$RUNDIR/simout"
