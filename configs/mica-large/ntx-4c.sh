#!/bin/bash
# MICA large GET95, NTX, 4 cores: gem5 run script for one request rate.
#
# Usage:
#   configs/mica-large/ntx-4c.sh --num-nics 1 --num-queues 4 --script mica_dpdk.sh --freq 3GHz \
#       --packet-rate <requests per second> --outdir <directory>
# Optional environment:
#   NTX_REL_MAX_TICK=<ticks>                     stop after this many ticks, for a functional check only
#   DEBUG_FLAGS="--debug-flags=..."              gem5 debug flags
#   NTX_GEM5_DIR, NTX_RESOURCES                  use another gem5 tree or resources directory
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
GEM5_DIR=${NTX_GEM5_DIR:-$ROOT/gem5}
RES=${NTX_RESOURCES:-$ROOT/resources}
KERNEL=$RES/kernel/vmlinux
BOOTLOADER=$RES/kernel/boot.arm64
DISK=$RES/disks/ntx-mica-large-4q/rootfs.ext2
CKPT_DIR=$RES/ckpts/mica-large-ntx-4c
GUEST_SCRIPT_DIR=$ROOT/configs/guest

# MICA request generator
MICA_KEY_LENGTH=128
MICA_VALUE_LENGTH=1024
MICA_GET_RATIO=0.95
MICA_MAX_PACKETS=2500000
CACHE_CONFIG="--caches --l2cache --l3cache --l3_size 16MB --l3_assoc 16 --ddio-enabled --l1i_size=64kB --l1i_assoc=8 \
--l1d_size=64kB --l1d_assoc=8 --l2_size=1MB --l2_assoc=8 --cacheline_size=64 \
--use-udp-dst-port"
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
  --param=system.switch_cpus[0:5].squashWidth=8 --param=system.switch_cpus[0:5].renameWidth=8"

usage() {
  echo "usage: $0 --num-nics 1 --num-queues 4 --script mica_dpdk.sh --freq 3GHz" \
       "--packet-rate <requests per second> --outdir <directory>" >&2
  exit 1
}

num_nics="" num_queues="" GUEST_SCRIPT="" PACKET_RATE="" FREQ="" RUNDIR=""
TEMP=$(getopt -o 'h' --long num-nics:,num-queues:,script:,packet-rate:,freq:,outdir:,help \
       -n "$(basename "$0")" -- "$@") || usage
eval set -- "$TEMP"
while true; do
  case "$1" in
    --num-nics) num_nics=$2; shift 2 ;;
    --num-queues) num_queues=$2; shift 2 ;;
    --script) GUEST_SCRIPT=$2; shift 2 ;;
    --packet-rate) PACKET_RATE=$2; shift 2 ;;
    --freq) FREQ=$2; shift 2 ;;
    --outdir) RUNDIR=$2; shift 2 ;;
    -h | --help) usage ;;
    --) shift; break ;;
    *) usage ;;
  esac
done
for v in num_nics num_queues GUEST_SCRIPT PACKET_RATE FREQ RUNDIR; do
  [ -n "${!v}" ] || usage
done
# The checkpoint was taken with this NIC count, queue count and guest script.
if [ "$num_nics" != 1 ] || [ "$num_queues" != 4 ] || [ "$GUEST_SCRIPT" != mica_dpdk.sh ]; then
  echo "$0: this configuration needs --num-nics 1 --num-queues 4 --script mica_dpdk.sh" >&2
  exit 1
fi
# MICA loadgen: num_partitions = num_queues
MICA_LOADGEN_ARGS="--loadgen-type=Mica --mica-num-partitions=$num_queues --mica-key-length=$MICA_KEY_LENGTH --mica-value-length=$MICA_VALUE_LENGTH --mica-get-ratio=$MICA_GET_RATIO --mica-max-packets=$MICA_MAX_PACKETS"
((INCR_INTERVAL = PACKET_RATE / 10))
LOADGENREPLAYMODE="ConstThroughput"
CPUTYPE="O3_ARM_v7a_3"
GEM5TYPE="opt"
DEBUG_FLAGS=${DEBUG_FLAGS:-}
CONFIGARGS="$CACHE_CONFIG $CPU_CONFIG  --cpu-clock=$FREQ -r 1 \
  --loadgen-start=104581758737584 --packet-rate=$PACKET_RATE \
  --loadgen-replymode=$LOADGENREPLAYMODE --loadgen-increment-interva=$INCR_INTERVAL \
  $MICA_LOADGEN_ARGS"
# A tick limit for a functional check only; a measurement replays the whole request trace.
if [ -n "${NTX_REL_MAX_TICK:-}" ]; then
  CONFIGARGS="$CONFIGARGS --rel-max-tick=$NTX_REL_MAX_TICK"
fi

run_simulation() {
  echo "Running command:"
  echo "$GEM5_DIR/build/ARM/gem5.$GEM5TYPE" $DEBUG_FLAGS --outdir="$RUNDIR" \
  "$GEM5_DIR"/configs/example/fs.py --cpu-type=$CPUTYPE \
  --kernel="$KERNEL" --disk="$DISK" --bootloader="$BOOTLOADER" --root=/dev/sda \
  --num-cpus=$(($num_queues+2)) --mem-type=DDR4_2400_16x4 --mem-channels=4 --mem-size=32768MB --script="$GUEST_SCRIPT_DIR/$GUEST_SCRIPT" \
  --num-nics="$num_nics" --num-loadgens="$num_nics" --num-queues="$num_queues" --is-m2func --enable-dta --num-dta-worker=64 --num-dta-queue="$num_queues" --etherlink-speed="400Gbps" --dta-m2func-range=2560 --tx-m2func-mode=2 \
  --checkpoint-dir="$CKPT_DIR" $CONFIGARGS

  "$GEM5_DIR/build/ARM/gem5.$GEM5TYPE" $DEBUG_FLAGS --outdir="$RUNDIR" \
  "$GEM5_DIR"/configs/example/fs.py --cpu-type=$CPUTYPE \
  --kernel="$KERNEL" --disk="$DISK" --bootloader="$BOOTLOADER" --root=/dev/sda \
  --num-cpus=$(($num_queues+2)) --mem-type=DDR4_2400_16x4 --mem-channels=4 --mem-size=32768MB --script="$GUEST_SCRIPT_DIR/$GUEST_SCRIPT" \
  --num-nics="$num_nics" --num-loadgens="$num_nics" --num-queues="$num_queues" --is-m2func --enable-dta --num-dta-worker=64 --num-dta-queue="$num_queues" --etherlink-speed="400Gbps" --dta-m2func-range=2560 --tx-m2func-mode=2 \
  --checkpoint-dir="$CKPT_DIR" $CONFIGARGS
}

mkdir -p "$RUNDIR"
run_simulation > "$RUNDIR/simout"
