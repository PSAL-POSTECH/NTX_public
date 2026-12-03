# Copyright (c) 2013-2020 ARM Limited
# All rights reserved.
#
# The license below extends only to copyright in the software and shall
# not be construed as granting a license to any other intellectual
# property including but not limited to intellectual property relating
# to a hardware implementation of the functionality of the software
# licensed hereunder.  You may use the software subject to the license
# terms below provided that you ensure that this notice is replicated
# unmodified and in its entirety in all distributions of the software,
# modified or unmodified, in source code or in binary form.
#
# Copyright (c) 2006-2008 The Regents of The University of Michigan
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are
# met: redistributions of source code must retain the above copyright
# notice, this list of conditions and the following disclaimer;
# redistributions in binary form must reproduce the above copyright
# notice, this list of conditions and the following disclaimer in the
# documentation and/or other materials provided with the distribution;
# neither the name of the copyright holders nor the names of its
# contributors may be used to endorse or promote products derived from
# this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import argparse

import m5
from m5.defines import buildEnv
from m5.objects import *

from common.Benchmarks import *
from common import ObjectList

vio_9p_help = """\
Enable the Virtio 9P device and set the path to share. The default 9p path is
m5ou5/9p/share, and it can be changed by setting VirtIO9p.root with --param. A
sample guest mount command is: "mount -t 9p -o
trans=virtio,version=9p2000.L,aname=<host-full-path> gem5 /mnt/9p" where
"<host-full-path>" is the full path being shared on the host, and "gem5" is a
fixed mount tag. This option requires the diod 9P server to be installed in the
host PATH or selected with with: VirtIO9PDiod.diod.
"""


class ListCpu(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        ObjectList.cpu_list.print()
        sys.exit(0)


class ListBp(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        ObjectList.bp_list.print()
        sys.exit(0)


class ListHWP(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        ObjectList.hwp_list.print()
        sys.exit(0)


class ListRP(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        ObjectList.rp_list.print()
        sys.exit(0)


class ListIndirectBP(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        ObjectList.indirect_bp_list.print()
        sys.exit(0)


class ListMem(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        ObjectList.mem_list.print()
        sys.exit(0)


class ListPlatform(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        ObjectList.platform_list.print()
        sys.exit(0)

# Add the very basic options that work also in the case of the no ISA
# being used, and consequently no CPUs, but rather various types of
# testers and traffic generators.


def addNoISAOptions(parser):
    parser.add_argument("--perf-io", type=str, default="False")
    parser.add_argument("--num-nics", type=int, default=1)
    parser.add_argument("--num-queues", type=int, default=1)
    parser.add_argument("--num-wire-interfaces", type=int, default=1)
    parser.add_argument("--etherlink-speed", type=str, default="100Gbps")
    parser.add_argument("--num-dma-engines", type=int, default=1)
    parser.add_argument("--num-desc-dma-engines", type=int, default=None)
    parser.add_argument("--enable-flit-packing", action="store_true", default=None)  # None: on with --enable-dta
    parser.add_argument("--is-m2func", action="store_true", default=False)
    # JM - to notify this is for dpdk setup step or not. Because during dpdk setup step, we need to use RDT, TDT as normal DPDK
    parser.add_argument("--is-dpdk-setup-step", action="store_true", default=False)
    parser.add_argument("--enable-dta", action="store_true", default=False)
    parser.add_argument("--num-dta-worker", type=int, default=16)
    parser.add_argument("--num-dta-queue", type=int, default=1)
    parser.add_argument("--cxl-req-threshold", type=int, default=128)
    parser.add_argument("--enable-zero-copy", action="store_true", default=False)
    parser.add_argument("--all-offload", action="store_true", default=False)
    parser.add_argument("--dta-m2func-range", type=int, default=2560)
    parser.add_argument("--cont-buffer-base-addr", type=lambda x: int(x, 0), default=0x20203bf00)
    parser.add_argument("--cont-buffer-size", type=int, default=409600)
    parser.add_argument("--num-cxl-wr-max", type=int, default=512) # Max number of CXL.mem WR requests (flow control)
    parser.add_argument("--num-cxl-rd-max", type=int, default=512) # Max number of CXL.mem RD requests (flow control)
    parser.add_argument("--cxl-req-queue-max-size", type=int, default=512) # Max CXL.mem request queue size (send buffer)
    parser.add_argument("--no-write-ack", action="store_true", default=False) # DTA TX writes posted (no CXL.mem write-ack); frees the iobus response layer
    parser.add_argument("--disable-pri", action="store_true", default=False) # Disable Proactive Receive Initiating (PRI) for ablation study
    parser.add_argument("--flexible-burst", action="store_true", default=False) # NTX flexible burst (DTA completion_info_flexible). Default off = fixed burst. Needs the flexible2 guest image (*-flexible-* run scripts)
    parser.add_argument("--packet-blockio-init", action="store_true", default=True)
    parser.add_argument("--no-packet-blockio-init", dest="packet_blockio_init", action="store_false")
    parser.add_argument("--prefetch-drop-if-cached", action="store_true", default=True)
    parser.add_argument("--no-prefetch-drop-if-cached", dest="prefetch_drop_if_cached", action="store_false")
    parser.add_argument("--tx-m2func-mode", type=int, default=0) # TX M2func mode: 0=batched, 1=non-batched, 2=multi-mmio-direct
    parser.add_argument("--use-udp-dst-port", action="store_true", default=False)
    # BlueFlame
    parser.add_argument("--enable-blue-flame", action="store_true", default=False)
    # NicMem
    parser.add_argument("--nicmem-enable", action="store_true", default=False)
    # SmartNIC
    parser.add_argument("--smart-nic-enable", action="store_true", default=False)
    parser.add_argument("--smart-nic-hit-percent", type=int, default=0,
                        help="SmartNIC cache hit percentage (0-100, deterministic via key_hash)")
    parser.add_argument("--smart-nic-latency", type=str, default='70ns',
                        help="SmartNIC processing latency for cache hits")
    parser.add_argument("--smart-nic-response-interval", type=str, default='5556ps',
                        help="Min interval between SmartNIC outputs (e.g. '5556ps'=180Mpps, '20ns'=50Mpps, '0ns'=unlimited)")
    # NIC Push RX (CXL.cache WrCur/GO_WritePull)
    parser.add_argument("--nic-push-rx-enable", action="store_true", default=False,
                        help="Enable NIC Push RX mode (NIC pushes RX data to DTA via WrCur/GO_WritePull/Data)")
    parser.add_argument("--nic-push-rx-pri", dest="nic_push_rx_pri",
                        action="store_true", default=True,
                        help="Enable proactive WrCur pre-send (PRI-style speculative WrCur). Default ON; only effective when --nic-push-rx-enable. Disable with --no-nic-push-rx-pri.")
    parser.add_argument("--no-nic-push-rx-pri", dest="nic_push_rx_pri",
                        action="store_false",
                        help="Disable proactive WrCur pre-send. Falls back to demand-driven (only when RxFifo has packets).")
    parser.add_argument("--nic-push-rx-wrcur-max", type=int, default=512,
                        help="NIC-wide cap on (in-flight WrCur + queued GO_WritePull credits). "
                             "Divided across queues at runtime (per-queue limit = value / num_queues), "
                             "mirroring DTA::makeCXLRDReq's numCXLRDMAX / numDTAQueues. Default 512 to "
                             "match DTA-side numCXLRDMAX.")
    parser.add_argument("--nic-push-rx-wrcur-pkt-size", type=int, default=16,
                        help="Physical IOXBar packet size (B) for WrCur (8 or 16; logical payload is 10B)")
    # NIC PRI pre-queued read timeout
    parser.add_argument("--pri-timeout", type=int, default=0,
                        help="NIC PRI pre-queued read timeout in ns. A held CXL read "
                             "expires with an invalid (PriTimeout) response this long "
                             "after arrival, only once the loadgen has started "
                             "(0 = hold forever, current behavior)")
    # NTX-side adaptive PRI budget-check frequency
    parser.add_argument("--pri-freq-adapt", action="store_true", default=False,
                        help="Enable adaptive PRI check interval on the NTX "
                             "(default off = legacy fixed-frequency checks)")
    parser.add_argument("--pri-interval-base", type=int, default=1,
                        help="Adaptive PRI check interval floor in ns (default 1 = NTX clock)")
    parser.add_argument("--pri-interval-max", type=int, default=10000,
                        help="Adaptive PRI check interval ceiling in ns (default 10us)")
    parser.add_argument("--pri-lower-scheme", type=str, default="L-mult",
                        help="Interval-raising scheme on timeout-invalid: L-mult | L-add")
    parser.add_argument("--pri-raise-scheme", type=str, default="R-reset",
                        help="Interval-lowering scheme on valid RX data: R-reset | R-mult | R-add")
    parser.add_argument("--pri-delta", type=int, default=100,
                        help="Additive step in ns for L-add/R-add")
    parser.add_argument("--pri-epoch-ns", type=int, default=0,
                        help="Epoch length in ns for L-epoch (not implemented yet)")
    parser.add_argument("--pri-check-burst", type=int, default=1,
                        help="Issue passes per gated PRI check (adaptive mode only; "
                             "each pass issues at most 1 read per queue). Use 2 for "
                             "single-queue 64B line-rate runs")
    # Dynamic shared PRI read budget across queues
    parser.add_argument("--dta-shared-rd-budget", action="store_true", default=False,
                        help="Re-allocate the PRI read budget across DTA queues by "
                             "demand each epoch (shared-budget model; default off = "
                             "static per-queue partition)")
    parser.add_argument("--dta-rd-budget-floor", type=int, default=8,
                        help="Min per-queue read cap under shared budget")
    parser.add_argument("--dta-rd-budget-epoch-ns", type=int, default=10000,
                        help="Shared-budget re-allocation period in ns")
    # For all loadgens:
    parser.add_argument("--num-loadgens", type=int, default=0)
    parser.add_argument("--loadgen-type", type=str, default="Simple")
    parser.add_argument("--packet-rate", type=int, default=1)
    parser.add_argument("--loadgen-start", type=int, default=1)
    parser.add_argument("--loadgen-stop", type=int, default=m5.MaxTick)
    # For Simple loadgen:
    parser.add_argument("--loadgen-mode", type=str, default="Static")
    parser.add_argument("--packet-size", type=int, default=128)
    # For Pcap loadgen:
    parser.add_argument("--loadgen-stack", type=str, default="KernelStack")
    parser.add_argument("--loadgen_pcap_filename", type=str, default="")
    parser.add_argument("--loadgen-replymode", type=str, default="ReplyAndAdjustThroughput")
    parser.add_argument("--loadgen-port-filter", type=int, default=1)
    parser.add_argument("--loadgen-increment-interval", type=int, default=1)
    parser.add_argument("--loadgen-nitrosketch-mode", action="store_true", default=False)
    parser.add_argument("--loadgen-pcap-num-parts", type=int, default=1,
                        help="Number of pcap part files (e.g. 10 for pt1..pt10, 0=auto-detect)")
    parser.add_argument("--loadgen-force-pkt-size", type=int, default=0,
                        help="Force packet size in bytes (0=use pcap orig_len, min 64B, nitrosketch only)")
    parser.add_argument("--loadgen-target-bandwidth", type=float, default=0.0,
                        help="Target TX bandwidth in Gbps for NitroSketch mode (0=use packet_rate)")

    # For reduce-scatter iteration latency measurement:
    parser.add_argument("--rs-dataset-size", type=int, default=0,
                        help="Reduce-scatter dataset size in bytes (0 = disabled)")
    parser.add_argument("--rs-warmup-packets", type=int, default=1024,
                        help="Number of warmup packets before RS measurement starts")

    # Piecewise-constant rate schedule (Simple loadgen, Static mode only):
    parser.add_argument("--loadgen-rate-schedule", type=str, default="",
                        help="Comma-separated 'dur_ns:pps' segments, e.g. "
                             "'50000:1000000,100000:595000000' (empty = disabled)")
    parser.add_argument("--loadgen-schedule-repeat", action="store_true", default=False,
                        help="Cycle through the rate schedule repeatedly (ON/OFF burst)")
    parser.add_argument("--loadgen-stats-interval-ns", type=int, default=0,
                        help="Period of fixed-interval loadgen TX/RX timeline log in ns "
                             "(0 = disabled)")

    # For Mica loadgen:
    parser.add_argument("--mica-num-partitions", type=int, default=1)
    parser.add_argument("--mica-key-length", type=int, default=128)
    parser.add_argument("--mica-value-length", type=int, default=1024)
    parser.add_argument("--mica-get-ratio", type=float, default=0.95)
    parser.add_argument("--mica-max-packets", type=int, default=5000000)

    parser.add_argument("-n", "--num-cpus", type=int, default=1)
    parser.add_argument("--sys-voltage", action="store", type=str,
                        default='1.0V',
                        help="""Top-level voltage for blocks running at system
                      power supply""")
    parser.add_argument("--sys-clock", action="store", type=str,
                        default='1GHz',
                        help="""Top-level clock for blocks running at system
                      speed""")

    # Memory Options
    parser.add_argument("--list-mem-types",
                        action=ListMem, nargs=0,
                        help="List available memory types")
    parser.add_argument("--mem-type", default="DDR3_1600_8x8",
                        choices=ObjectList.mem_list.get_names(),
                        help="type of memory to use")
    parser.add_argument("--mem-channels", type=int, default=1,
                        help="number of memory channels")
    parser.add_argument("--mem-ranks", type=int, default=None,
                        help="number of memory ranks per channel")
    parser.add_argument(
        "--mem-size", action="store", type=str, default="512MB",
        help="Specify the physical memory size (single memory)")
    parser.add_argument("--enable-dram-powerdown", action="store_true",
                        help="Enable low-power states in DRAMInterface")
    parser.add_argument("--mem-channels-intlv", type=int, default=0,
                        help="Memory channels interleave")

    parser.add_argument("--memchecker", action="store_true")

    # Cache Options
    parser.add_argument("--external-memory-system", type=str,
                        help="use external ports of this port_type for caches")
    parser.add_argument("--tlm-memory", type=str,
                        help="use external port for SystemC TLM cosimulation")
    parser.add_argument("--caches", action="store_true")
    parser.add_argument("--l2cache", action="store_true")
    parser.add_argument("--l3cache", action="store_true")     # SHIN. Add an L3 option
    parser.add_argument("--num-dirs", type=int, default=1)
    parser.add_argument("--num-l2caches", type=int, default=1)
    parser.add_argument("--num-l3caches", type=int, default=1)
    parser.add_argument("--l1d_size", type=str, default="64kB")
    parser.add_argument("--l1i_size", type=str, default="32kB")
    parser.add_argument("--l2_size", type=str, default="2MB")
    parser.add_argument("--l3_size", type=str, default="16MB")
    parser.add_argument("--l1d_assoc", type=int, default=2)
    parser.add_argument("--l1i_assoc", type=int, default=2)
    parser.add_argument("--l2_assoc", type=int, default=8)
    parser.add_argument("--l3_assoc", type=int, default=16)
    parser.add_argument("--cacheline_size", type=int, default=64)
    # JM. For Multi-port L3 cache
    parser.add_argument("--l3_multiport", action="store_true", default=True)
    parser.add_argument("--l3_cpu_side_ports_connection_count", type=int, default=16)
    # JM. For Multi-port IO cache & DTA
    parser.add_argument("--iocache_multiport", action="store_true", default=True)
    parser.add_argument("--iocache_mem_side_ports_connection_count", type=int, default=4)
    parser.add_argument("--dta_job_ports_connection_count", type=int, default=None)  # None: 2 with --enable-dta, else 1

    # Enable Ruby
    parser.add_argument("--ruby", action="store_true")

    # Run duration options
    parser.add_argument("-m", "--abs-max-tick", type=int, default=m5.MaxTick,
                        metavar="TICKS", help="Run to absolute simulated tick "
                        "specified including ticks from a restored checkpoint")
    parser.add_argument(
        "--rel-max-tick", type=int, default=None, metavar="TICKS",
        help="Simulate for specified number of"
        " ticks relative to the simulation start tick (e.g. if "
        "restoring a checkpoint)")
    parser.add_argument("--maxtime", type=float, default=None,
                        help="Run to the specified absolute simulated time in "
                        "seconds")
    parser.add_argument(
        "-P", "--param", action="append", default=[],
        help="Set a SimObject parameter relative to the root node. "
        "An extended Python multi range slicing syntax can be used "
        "for arrays. For example: "
        "'system.cpu[0,1,3:8:2].max_insts_all_threads = 42' "
        "sets max_insts_all_threads for cpus 0, 1, 3, 5 and 7 "
        "Direct parameters of the root object are not accessible, "
        "only parameters of its children.")

# Add common options that assume a non-NULL ISA.


def addCommonOptions(parser):
    # start by adding the base options that do not assume an ISA
    addNoISAOptions(parser)

    # system options
    parser.add_argument("--list-cpu-types",
                        action=ListCpu, nargs=0,
                        help="List available CPU types")
    parser.add_argument("--cpu-type", default="AtomicSimpleCPU",
                        choices=ObjectList.cpu_list.get_names(),
                        help="type of cpu to run with")
    parser.add_argument("--list-bp-types",
                        action=ListBp, nargs=0,
                        help="List available branch predictor types")
    parser.add_argument("--list-indirect-bp-types",
                        action=ListIndirectBP, nargs=0,
                        help="List available indirect branch predictor types")
    parser.add_argument("--bp-type", default=None,
                        choices=ObjectList.bp_list.get_names(),
                        help="""
                        type of branch predictor to run with
                        (if not set, use the default branch predictor of
                        the selected CPU)""")
    parser.add_argument("--indirect-bp-type", default=None,
                        choices=ObjectList.indirect_bp_list.get_names(),
                        help="type of indirect branch predictor to run with")

    parser.add_argument("--list-rp-types",
                        action=ListRP, nargs=0,
                        help="List available replacement policy types")

    parser.add_argument("--list-hwp-types",
                        action=ListHWP, nargs=0,
                        help="List available hardware prefetcher types")
    parser.add_argument("--l1i-hwp-type", default=None,
                        choices=ObjectList.hwp_list.get_names(),
                        help="""
                        type of hardware prefetcher to use with the L1
                        instruction cache.
                        (if not set, use the default prefetcher of
                        the selected cache)""")
    parser.add_argument("--l1d-hwp-type", default=None,
                        choices=ObjectList.hwp_list.get_names(),
                        help="""
                        type of hardware prefetcher to use with the L1
                        data cache.
                        (if not set, use the default prefetcher of
                        the selected cache)""")
    parser.add_argument("--l2-hwp-type", default=None,
                        choices=ObjectList.hwp_list.get_names(),
                        help="""
                        type of hardware prefetcher to use with the L2 cache.
                        (if not set, use the default prefetcher of
                        the selected cache)""")
    parser.add_argument("--checker", action="store_true")
    parser.add_argument("--cpu-clock", action="store", type=str,
                        default='2GHz',
                        help="Clock for blocks running at CPU speed")
    parser.add_argument("--cxl-clock", action="store", type=str,
                        default='8GHz',
                        help="Clock for blocks running at CXL speed (system.iobus)")
    parser.add_argument("--ntx-clock", action="store", type=str,
                        default='1GHz',
                        help="Clock for the NTX/DTA (system.ntx_clk_domain), separate from system.clk_domain; default 1GHz")
    parser.add_argument("--iocache-clock", action="store", type=str,
                        default='1GHz',
                        help="Clock for the iocache (system.iocache_clk_domain), separate from system.clk_domain; default 1GHz")
    parser.add_argument("--iommu-rt-latency-ns", action="store", type=float,
                        default=None,
                        help="IOMMU round-trip (IOTLB) translation latency in ns, "
                             "added to the iocache tag_latency after conversion to "
                             "iocache-clock cycles (ceil). Charged on the request path "
                             "(BaseCache::access(), for both hits and misses), modelling "
                             "every NTX host-memory access taking an IOMMU lookup when there "
                             "is no device IOTLB. Default 0 = on-die IOTLB. NOTE: passing "
                             "this flag explicitly (any value, incl. 0) also turns off "
                             "the default TBU model (see --tbu-model).")
    parser.add_argument("--iommu-rt-latency-per-packet-ns", action="store",
                        type=float, default=None,
                        help="Per-packet IOMMU model: IOMMU round-trip latency in "
                             "ns charged ONCE per packet/transfer (on the first "
                             "cache-line, flagged Request::IOMMU_PACKET_MARK by the "
                             "NIC/NTX producer), instead of once per cache-line like "
                             "--iommu-rt-latency-ns. Converted to iocache-clock cycles "
                             "(ceil) and applied in BaseCache::access(). >0 enables "
                             "per-packet mode. Default 0 = off. "
                             "MUTUALLY EXCLUSIVE with --iommu-rt-latency-ns "
                             "(fatal if both > 0). NOTE: passing this flag explicitly "
                             "(any value, incl. 0) also turns off the default TBU "
                             "model (see --tbu-model).")
    parser.add_argument("--iommu-rt-granularity-bytes", action="store",
                        type=int, default=0,
                        help="Per-packet IOMMU model: granularity in bytes at which the "
                             "per-packet IOMMU round-trip is charged within a transfer. "
                             "0 (default) = once per whole transfer/packet (standard "
                             "per-packet mode). >0 = charge once per this many bytes, e.g. "
                             "256 charges the round-trip once per 256B (4 cache lines) "
                             "instead of once per packet. Only meaningful with "
                             "--iommu-rt-latency-per-packet-ns > 0 or an explicit "
                             "--tbu-model (custom TBU window G). NOTE: passing this "
                             "flag >0 also turns off the default TBU model.")
    # SMMU TBU/TCU address-translation model. Tri-state:
    #   (flag absent)    = AUTO  -> resolved in fs.py: ON with the defaults below,
    #                      EXCEPT when --iommu-rt-latency-ns or
    #                      --iommu-rt-latency-per-packet-ns is explicitly present
    #                      (any value, incl. 0), --iommu-rt-granularity-bytes > 0,
    #                      or this is the --is-dpdk-setup-step checkpoint run.
    #   --tbu-model      = force ON
    #   --no-tbu-model   = force OFF
    # Mutually exclusive (3-way) with the two IOMMU latency flags above (fatal in fs.py).
    parser.add_argument("--tbu-model", action="store_true", default=None,
                        help="Enable the SMMU TBU (uTLB+MTLB) / TCU (walker+"
                             "walk-cache) address-translation model. Uses the hook "
                             "points of the per-packet IOMMU model but applies a "
                             "dynamic hit/miss-aware Delta instead of a flat per-packet "
                             "latency. Default AUTO = ON (1GB page, 2GHz anchor, 22us "
                             "warmup) unless an --iommu-rt-* flag is explicitly passed "
                             "or this is the dpdk-setup/checkpoint step; use "
                             "--no-tbu-model to force off. Mutually exclusive with "
                             "--iommu-rt-latency-ns and --iommu-rt-latency-per-packet-ns.")
    parser.add_argument("--no-tbu-model", dest="tbu_model", action="store_false",
                        help="Force the TBU/TCU translation model OFF. Overrides the "
                             "AUTO-ON default.")
    parser.add_argument("--tbu-utlb-entries", action="store", type=int, default=32,
                        help="TBU uTLB entries (fully associative). Default 32. "
                             "0 = uTLB disabled / always miss.")
    parser.add_argument("--tbu-mtlb-entries", action="store", type=int, default=2048,
                        help="TBU MTLB entries (set associative). "
                             "Default 2048 = gem5 SMMUv3 tlb_entries default. "
                             "0 = MTLB disabled / always miss.")
    parser.add_argument("--tbu-mtlb-assoc", action="store", type=int, default=4,
                        help="TBU MTLB associativity. Default 4. 0 = fully "
                             "associative.")
    parser.add_argument("--tbu-page-size-bytes", action="store", type=int,
                        default=1073741824,
                        help="Modelled page size in bytes -- 4096 (4 KB), "
                             "2097152 (2 MB) or 1073741824 (1 GB). Default 1073741824 "
                             "(1 GB). Sets the TBU leaf level (L3/L2/L1) and tag "
                             "granularity only (does not change the guest mapping).")
    parser.add_argument("--tbu-clock-ghz", action="store", type=float, default=2.0,
                        help="TBU/TCU clock anchor in GHz. The cycle-anchored "
                             "knobs derive their DEFAULTS from this clock (uTLB hit = "
                             "1 cyc, MTLB hit = 4 cyc, TBU<->TCU hop = 8 cyc one-way, "
                             "MTLB lookup port = 1/cycle -- all gem5 SMMUv3 cycle "
                             "defaults); an explicitly set ns/GHz knob always wins. "
                             "Match this to the NTX/NIC clock (e.g. 1 for 1 GHz runs). "
                             "Default 2. t_mem / entries / slots are clock-independent.")
    parser.add_argument("--tbu-utlb-hit-ns", action="store", type=float,
                        default=None,
                        help="uTLB-hit charge in ns. Default: derived = "
                             "1 cycle / tbu-clock-ghz (gem5 SMMUv3 utlb_lat; 0.5 ns "
                             "@ 2 GHz). 0 = free hits (lower bound; real hits are "
                             "pipelined).")
    parser.add_argument("--tbu-mtlb-hit-ns", action="store", type=float,
                        default=None,
                        help="uTLB-miss + MTLB-hit total charge in ns. "
                             "Default: derived = 4 cycles / tbu-clock-ghz (gem5 "
                             "utlb_lat 1 + tlb_lat 3; 2.0 ns @ 2 GHz). Also precedes "
                             "the TBU->TCU hop on the miss path (the lookups that "
                             "discover the miss).")
    parser.add_argument("--tbu-charge-metadata", action="store_true", default=False,
                        help="Also charge TBU translation on NTX metadata "
                             "host writes (RX descriptor writeback / completion-info "
                             "writes, TX batched completion writes), one consult per "
                             "256B metadata window per queue (RB DMA-window parity; "
                             "consecutive writes share the ring page). Misses stall "
                             "only that queue's metadata stream (non-blocking for "
                             "payload workers); pipelined hits cost nothing. "
                             "Default off (packet data only).")
    parser.add_argument("--tbu-upstream-wait", action="store_true", default=False,
                        help="Serve RB translation waits upstream of the "
                        "iocache (TBU admission stage: parked requests hold no "
                        "MSHR/write-buffer entry; single charge). Default off = "
                        "consumer-side charging inside the cache pipeline")
    parser.add_argument("--tbu-hit-serialized", action="store_true", default=False,
                        help="Charge TLB HITs as serialized in-path latency "
                             "(gem5 SMMUv3-style utlb_lat/tlb_lat) instead of the "
                             "default pipelined-hit accounting (no issue stall; LTI "
                             "discipline, TRM pipelined MTLB). Conservative "
                             "sensitivity variant. Port queue wait and walks always "
                             "charge in both modes.")
    parser.add_argument("--tbu-lookup-ghz", action="store", type=float, default=None,
                        help="MTLB lookup-port rate in GHz (serialises MTLB "
                             "accesses at 1/f). Default: derived = tbu-clock-ghz "
                             "(1 lookup/cycle). 0 = serialization off.")
    parser.add_argument("--tbu-xlate-slots", action="store", type=int, default=64,
                        help="TBU outstanding-translation slots (gem5 SMMUv3 "
                             "xlate_slots; per-interface default 16, SMMU-wide 64 -- "
                             "MMU-700 actual depth is licensee-configurable). A "
                             "transaction (one per G-window) holds a slot from TBU "
                             "entry until its translation resolves; hazard-merged "
                             "windows hold slots for the residual walk. Default 64. "
                             "0 = unlimited.")
    parser.add_argument("--tcu-walkers", action="store", type=int, default=16,
                        help="TCU concurrent walk slots (PTW_SLOTS). "
                             "Default 16 = gem5 SMMUv3 ptw_slots default.")
    parser.add_argument("--tcu-tmem-ns", action="store", type=float, default=50.0,
                        help="Per-level PTE fetch latency t_mem in ns "
                             "(walk latency = k * t_mem). Default 50.")
    parser.add_argument("--tcu-hop-ns", action="store", type=float, default=None,
                        help="ONE-WAY TBU<->TCU link latency in ns, paid per "
                             "TCU visit in both directions (request before the walker "
                             "queue -- overlaps walker queueing -- and response after "
                             "the walk). Default: derived = 8 cycles / tbu-clock-ghz "
                             "(gem5 SMMUv3 ifc_smmu_lat = smmu_ifc_lat = 8 cycles; "
                             "4 ns @ 2 GHz). 0 = disabled.")
    parser.add_argument("--tcu-walkcache-entries", action="store", type=int,
                        default=348,
                        help="TCU walk-cache L2 slots (dominant level). "
                             "Default 348 = gem5 SMMUv3 walk_S1L2 default (L0/L1 are "
                             "fixed 4/28 = walk_S1L0/walk_S1L1). 0 = walk cache "
                             "disabled / every walk is a full k=leaf+1 walk.")
    parser.add_argument("--tcu-fixed-walk-ns", action="store", type=float,
                        default=0.0,
                        help="Verify-only override -- use a constant walk "
                             "latency (ns) instead of k * t_mem. Default 0 = derive "
                             "from k.")
    parser.add_argument("--tbu-warmup-ns", action="store", type=float,
                        default=22000.0,
                        help="Penalty-free warmup window in ns, anchored at the "
                             "first consult (fills caches without charging). Default "
                             "22000 = 2x the 11us --warmup-dpdk window (the AUTO-ON "
                             "default; explicit 0 disables).")
    parser.add_argument("--tcu-disable-merge", action="store_true", default=False,
                        help="Verify-only -- disable TBU hazarding (the in-flight "
                             "walk merge AND the RB same-page hazard gating) so every miss "
                             "issues an independent walk and no line waits on another's "
                             "walk. TLB refill on walk completion is preserved. "
                             "Default off.")
    parser.add_argument("--nic-clock", action="store", type=str,
                        default='1GHz',
                        help="Clock for the NIC/i8254x (system.nic_clk_domain), separate from system.clk_domain; default 1GHz")
    parser.add_argument("--smt", action="store_true", default=False,
                        help="""
                      Only used if multiple programs are specified. If true,
                      then the number of threads per cpu is same as the
                      number of programs.""")
    parser.add_argument("--smt-model", action="store_true", default=False,
                        help="""
                      Only used if multiple programs are specified. If true,
                      then the number of threads per cpu is same as the
                      number of programs.""")
    parser.add_argument(
        "--elastic-trace-en", action="store_true",
        help="""Enable capture of data dependency and instruction
                      fetch traces using elastic trace probe.""")
    # Trace file paths input to trace probe in a capture simulation and input
    # to Trace CPU in a replay simulation
    parser.add_argument("--inst-trace-file", action="store", type=str,
                        help="""Instruction fetch trace file input to
                      Elastic Trace probe in a capture simulation and
                      Trace CPU in a replay simulation""", default="")
    parser.add_argument("--data-trace-file", action="store", type=str,
                        help="""Data dependency trace file input to
                      Elastic Trace probe in a capture simulation and
                      Trace CPU in a replay simulation""", default="")

    parser.add_argument("-l", "--lpae", action="store_true")
    parser.add_argument("-V", "--virtualisation", action="store_true")

    # dist-gem5 options
    parser.add_argument("--dist", action="store_true",
                        help="Parallel distributed gem5 simulation.")
    parser.add_argument(
        "--dist-sync-on-pseudo-op", action="store_true",
        help="Use a pseudo-op to start dist-gem5 synchronization.")
    parser.add_argument(
        "--is-switch", action="store_true",
        help="Select the network switch simulator process for a"
        "distributed gem5 run")
    parser.add_argument("--dist-rank", default=0, action="store", type=int,
                        help="Rank of this system within the dist gem5 run.")
    parser.add_argument(
        "--dist-size", default=0, action="store", type=int,
        help="Number of gem5 processes within the dist gem5 run.")
    parser.add_argument(
        "--dist-server-name", default="127.0.0.1", action="store", type=str,
        help="Name of the message server host\nDEFAULT: localhost")
    parser.add_argument("--dist-server-port",
                        default=2200,
                        action="store", type=int,
                        help="Message server listen port\nDEFAULT: 2200")
    parser.add_argument(
        "--dist-sync-repeat", default="0us", action="store", type=str,
        help="Repeat interval for synchronisation barriers among "
        "dist-gem5 processes\nDEFAULT: --ethernet-linkdelay")
    parser.add_argument(
        "--dist-sync-start", default="10000000000t", action="store",
        type=str,
        help="Time to schedule the first dist synchronisation barrier\n"
        "DEFAULT:10000000000t")
    parser.add_argument("--ethernet-linkspeed", default="100Gbps",
                        action="store", type=str,
                        help="Link speed in bps\nDEFAULT: 10Gbps")
    parser.add_argument("--ethernet-linkdelay", default="10us",
                        action="store", type=str,
                        help="Link delay in seconds\nDEFAULT: 10us")

 

    # Run duration options
    parser.add_argument("-I", "--maxinsts", action="store", type=int,
                        default=None, help="""Total number of instructions to
                                            simulate (default: run forever)""")
    parser.add_argument("--work-item-id", action="store", type=int,
                        help="the specific work id for exit & checkpointing")
    parser.add_argument("--num-work-ids", action="store", type=int,
                        help="Number of distinct work item types")
    parser.add_argument("--work-begin-cpu-id-exit", action="store", type=int,
                        help="exit when work starts on the specified cpu")
    parser.add_argument("--work-end-exit-count", action="store", type=int,
                        help="exit at specified work end count")
    parser.add_argument("--work-begin-exit-count", action="store", type=int,
                        help="exit at specified work begin count")
    parser.add_argument("--init-param", action="store", type=int, default=0,
                        help="""Parameter available in simulation with m5
                              initparam""")
    parser.add_argument("--init-param-drive", action="store", type=int, default=1)

    parser.add_argument(
        "--initialize-only", action="store_true", default=False,
        help="""Exit after initialization. Do not simulate time.
                              Useful when gem5 is run as a library.""")

    # Simpoint options
    parser.add_argument("--simpoint-profile", action="store_true",
                        help="Enable basic block profiling for SimPoints")
    parser.add_argument("--simpoint-interval", type=int, default=10000000,
                        help="SimPoint interval in num of instructions")
    parser.add_argument(
        "--take-simpoint-checkpoints", action="store", type=str,
        help="<simpoint file,weight file,interval-length,warmup-length>")
    parser.add_argument("--restore-simpoint-checkpoint", action="store_true",
                        default=False,
                        help="restore from a simpoint checkpoint taken with " +
                        "--take-simpoint-checkpoints")

    # Checkpointing options
    # Note that performing checkpointing via python script files will override
    # checkpoint instructions built into binaries.
    parser.add_argument(
        "--take-checkpoints", action="store", type=str,
        help="<M,N> take checkpoints at tick M and every N ticks thereafter")
    parser.add_argument(
        "--max-checkpoints", action="store", type=int,
        help="the maximum number of checkpoints to drop", default=5)
    parser.add_argument(
        "--checkpoint-dir", action="store", type=str,
        help="Place all checkpoints in this absolute directory")
    parser.add_argument("-r", "--checkpoint-restore", action="store", type=int,
                        help="restore from checkpoint <N>")
    parser.add_argument("--checkpoint-at-end", action="store_true",
                        help="take a checkpoint at end of run")
    parser.add_argument(
        "--work-begin-checkpoint-count", action="store", type=int,
        help="checkpoint at specified work begin count")
    parser.add_argument(
        "--work-end-checkpoint-count", action="store", type=int,
        help="checkpoint at specified work end count")
    parser.add_argument(
        "--work-cpus-checkpoint-count", action="store", type=int,
        help="checkpoint and exit when active cpu count is reached")
    parser.add_argument("--restore-with-cpu", action="store",
                        default="AtomicSimpleCPU",
                        choices=ObjectList.cpu_list.get_names(),
                        help="cpu type for restoring from a checkpoint")

    # CPU Switching - default switch model goes from a checkpoint
    # to a timing simple CPU with caches to warm up, then to detailed CPU for
    # data measurement
    parser.add_argument(
        "--repeat-switch", action="store", type=int, default=None,
        help="switch back and forth between CPUs with period <N>")
    parser.add_argument(
        "-s", "--standard-switch", action="store", type=int, default=None,
        help="switch from timing to Detailed CPU after warmup period of <N>")
    parser.add_argument("-p", "--prog-interval", type=str,
                        help="CPU Progress Interval")

    # Fastforwarding and simpoint related materials
    parser.add_argument(
        "-W", "--warmup-insts", action="store", type=int, default=None,
        help="Warmup period in total instructions (requires --standard-switch)")
    parser.add_argument(
        "--bench", action="store", type=str, default=None,
        help="base names for --take-checkpoint and --checkpoint-restore")
    parser.add_argument(
        "-F", "--fast-forward", action="store", type=str, default=None,
        help="Number of instructions to fast forward before switching")
    parser.add_argument(
        "-S", "--simpoint", action="store_true", default=False,
        help="""Use workload simpoints as an instruction offset for
                --checkpoint-restore or --take-checkpoint.""")
    parser.add_argument(
        "--at-instruction", action="store_true", default=False,
        help="""Treat value of --checkpoint-restore or --take-checkpoint as a
                number of instructions.""")
    parser.add_argument("--spec-input", default="ref",
                        choices=["ref", "test", "train", "smred", "mdred",
                                 "lgred"],
                        help="Input set size for SPEC CPU2000 benchmarks.")
    parser.add_argument("--arm-iset", default="arm",
                        choices=["arm", "thumb", "aarch64"],
                        help="ARM instruction set.")
    parser.add_argument(
        "--stats-root", action="append", default=[],
        help="If given, dump only stats of objects under the given SimObject. "
        "SimObjects are identified with Python notation as in: "
        "system.cpu[0].mmu. All elements of an array can be selected at "
        "once with: system.cpu[:].mmu. If given multiple times, dump stats "
        "that are present under any of the roots. If not given, dump all "
        "stats. ")

    parser.add_argument(
        "--warmup-dpdk", action="store", type=int, default=0,
        help="Warmup period in ticks (requires --standard-switch)")
    
    # SHIN. DDIO(and IDIO) related
    parser.add_argument("--ddio-disabled", action="store_true",
                      help="DDIO is disabled")

    parser.add_argument("--ddio-enabled", action="store_true",
                      help="Enable DDIO")
    parser.add_argument("--ddio-way-part", action="store", type=int,
        help="way partion of ddio - if set to 0 ddio can use the entire llc", default=0)
    parser.add_argument("--iocache_size", type=str, default="1kB")
    parser.add_argument("--iocache_assoc", type=int, default=16)

    # SHIN. DDIO pass to MLC/LLC/Mem
    parser.add_argument("--mlc-adaptive-ddio", action="store_true", help="Enable MLC/LLC/Mem bypass")
    parser.add_argument("--disable-snoop-filter", action="store_true")

    # SHIN. Adaptive DDIO test option
    parser.add_argument("--do-not-pass-to-mlc", action="store_true", default=False,
                        help="For testing. Do not send to MLC from DdioBridge")
    parser.add_argument("--snoop-via-memside", action="store_true", default=False,
                        help="For testing. Using memsideport for snooping on DdioBridge")
    parser.add_argument("--normal-dma-mode", action="store_true", default=False,
                        help="For testing. Ignore all masterport except memside")

    # SHIN. AdpativeDDIO test option
    # parser.add_argument("--ddio-flag", action="store", type=int, help="DDIO path test option")
    parser.add_argument("--tracefile0", action="store", type=str, default='', help = "For timer")
    parser.add_argument("--tracefile1", action="store", type=str, default='', help = "For timer")
    parser.add_argument("--tracefile2", action="store", type=str, default='', help = "For timer")
    parser.add_argument("--tracefile3", action="store", type=str, default='', help = "For timer")

    parser.add_argument("--use-loadgenerator", action="store_true", help="Enable Usegen")


    # SHIN. Run APP option
    #parser.add_argument("--workloads", action="store", type=int, help="App option")

    # # SHIN. WordCount Text
    # parser.add_argument("--wordcount0", action="store", type=str, default='', help = "For WordCount")
    # parser.add_argument("--wordcount1", action="store", type=str, default='', help = "For WordCount")
    # parser.add_argument("--wordcount2", action="store", type=str, default='', help = "For WordCount")
    # parser.add_argument("--wordcount3", action="store", type=str, default='', help = "For WordCount")

    # # SHIN. Key-Value Store
    # parser.add_argument("--keyvalue0", action="store", type=str, default='', help = "For Key-Value Store")
    # parser.add_argument("--keyvalue1", action="store", type=str, default='', help = "For Key-Value Store")
    # parser.add_argument("--keyvalue2", action="store", type=str, default='', help = "For Key-Value Store")
    # parser.add_argument("--keyvalue3", action="store", type=str, default='', help = "For Key-Value Store")

    # parser.add_argument("--searchtree0", action="store", type=str, default='', help = "For Loading SearchTree of Key-Value Store")
    # parser.add_argument("--searchtree1", action="store", type=str, default='', help = "For Loading SearchTree of Key-Value Store")
    # parser.add_argument("--searchtree2", action="store", type=str, default='', help = "For Loading SearchTree of Key-Value Store")
    # parser.add_argument("--searchtree3", action="store", type=str, default='', help = "For Loading SearchTree of Key-Value Store")

    # # SHIN. Workload RPS
    # parser.add_argument("--rps0", action="store", type=int, help="Workload RPS")
    # parser.add_argument("--rps1", action="store", type=int, help="Workload RPS")
    # parser.add_argument("--rps2", action="store", type=int, help="Workload RPS")
    # parser.add_argument("--rps3", action="store", type=int, help="Workload RPS")

    # # SHIN. WarmUp RPS
    # parser.add_argument("--rps0warmup", action="store", type=int, help="Warmup RPS")
    # parser.add_argument("--rps1warmup", action="store", type=int, help="Warmup RPS")
    # parser.add_argument("--rps2warmup", action="store", type=int, help="Warmup RPS")
    # parser.add_argument("--rps3warmup", action="store", type=int, help="Warmup RPS")

    # # SHIN. WarmUp Time
    # parser.add_argument("--warmuptime0", action="store", type=int, help="Warmup Time")
    # parser.add_argument("--warmuptime1", action="store", type=int, help="Warmup Time")
    # parser.add_argument("--warmuptime2", action="store", type=int, help="Warmup Time")
    # parser.add_argument("--warmuptime3", action="store", type=int, help="Warmup Time")

    # SHIN. Dynamic
    parser.add_argument("--ddio_option_app0", action="store", type=int, help="Ddio Options")
    parser.add_argument("--ddio_option_app1", action="store", type=int, help="Ddio Options")
    parser.add_argument("--ddio_option_app2", action="store", type=int, help="Ddio Options")
    parser.add_argument("--ddio_option_app3", action="store", type=int, help="Ddio Options")
    parser.add_argument("--dynamic_ddio", action="store", type=int, help="Ddio Options")

    parser.add_argument("--window_size", action="store", type=int, help="Window size for Forworad select (us)")
    parser.add_argument("--threshhold_otf", action="store", type=float, help="Thresh hold for bypass cache")
    parser.add_argument("--threshhold_gradchange", action="store", type=float, help="Thresh hold for bypass cache")
    parser.add_argument("--threshhold_abs", action="store", type=float, help="Thresh hold for bypass cache")

    # SHIN. Pesudo SMT
    parser.add_argument("--share-l2", action="store", type=int, help="Enable MLC/LLC/Mem bypass")

    # SHIN. Prefetcher hint
    parser.add_argument("--send-prefetch-hint", action="store", type=int, help="Enable MLC Prefetchermode")
    parser.add_argument("--send-header-only", action="store", type=int, help="Send Hint Only")


def addSEOptions(parser):
    # Benchmark options
    parser.add_argument("-c", "--cmd", default="",
                        help="The binary to run in syscall emulation mode.")
    parser.add_argument("-o", "--options", default="",
                        help="""The options to pass to the binary, use " "
                              around the entire string""")
    parser.add_argument("-e", "--env", default="",
                        help="Initialize workload environment from text file.")
    parser.add_argument("-i", "--input", default="",
                        help="Read stdin from a file.")
    parser.add_argument("--output", default="",
                        help="Redirect stdout to a file.")
    parser.add_argument("--errout", default="",
                        help="Redirect stderr to a file.")
    parser.add_argument("--chroot", action="store", type=str, default=None,
                        help="The chroot option allows a user to alter the "
                        "search path for processes running in SE mode. "
                        "Normally, the search path would begin at the "
                        "root of the filesystem (i.e. /). With chroot, "
                        "a user can force the process to begin looking at"
                        "some other location (i.e. /home/user/rand_dir)."
                        "The intended use is to trick sophisticated "
                        "software which queries the __HOST__ filesystem "
                        "for information or functionality. Instead of "
                        "finding files on the __HOST__ filesystem, the "
                        "process will find the user's replacment files.")
    parser.add_argument("--interp-dir", action="store", type=str,
                        default=None,
                        help="The interp-dir option is used for "
                        "setting the interpreter's path. This will "
                        "allow to load the guest dynamic linker/loader "
                        "itself from the elf binary. The option points to "
                        "the parent folder of the guest /lib in the "
                        "host fs")

    parser.add_argument("--redirects", action="append", type=str,
                        default=[],
                        help="A collection of one or more redirect paths "
                        "to be used in syscall emulation."
                        "Usage: gem5.opt [...] --redirects /dir1=/path/"
                        "to/host/dir1 --redirects /dir2=/path/to/host/dir2")
    parser.add_argument("--wait-gdb", default=False, action='store_true',
                        help="Wait for remote GDB to connect.")


def addFSOptions(parser):
    from common.FSConfig import os_types

    # Simulation options
    parser.add_argument(
        "--timesync", action="store_true",
        help="Prevent simulated time from getting ahead of real time")

    # System options
    parser.add_argument("--kernel", action="store", type=str)
    parser.add_argument("--os-type", action="store",
                        choices=os_types[str(buildEnv['TARGET_ISA'])],
                        default="linux",
                        help="Specifies type of OS to boot")
    parser.add_argument("--script", action="store", type=str)
    parser.add_argument("--drivenode-script", action="store", type=str, 
        help="specifies the script to be loaded in the drive_system for "
        "dual mode gem5")
    parser.add_argument(
        "--frame-capture", action="store_true",
        help="Stores changed frame buffers from the VNC server to compressed "
        "files in the gem5 output directory")

    if buildEnv['TARGET_ISA'] == "arm":
        parser.add_argument(
            "--bare-metal", action="store_true",
            help="Provide the raw system without the linux specific bits")
        parser.add_argument("--list-machine-types",
                            action=ListPlatform, nargs=0,
                            help="List available platform types")
        parser.add_argument("--machine-type", action="store",
                            choices=ObjectList.platform_list.get_names(),
                            default="VExpress_GEM5_V1")
        parser.add_argument(
            "--dtb-filename", action="store", type=str,
            help="Specifies device tree blob file to use with device-tree-"
            "enabled kernels")
        parser.add_argument(
            "--enable-security-extensions", action="store_true",
            help="Turn on the ARM Security Extensions")
        parser.add_argument(
            "--enable-context-switch-stats-dump", action="store_true",
            help="Enable stats dump at context "
            "switches and dump tasks file (required for Streamline)")
        parser.add_argument("--vio-9p", action="store_true", help=vio_9p_help)
        parser.add_argument(
            "--bootloader", action='append',
            help="executable file that runs before the --kernel")

    # Benchmark options
    parser.add_argument(
        "--dual", action="store_true",
        help="Simulate two systems attached with an ethernet link")
    parser.add_argument(
        "-b", "--benchmark", action="store", type=str, dest="benchmark",
        help="Specify the benchmark to run. Available benchmarks: %s" %
        DefinedBenchmarks)

    # Metafile options
    parser.add_argument(
        "--etherdump", action="store", type=str, dest="etherdump",
        help="Specify the filename to dump a pcap capture of the"
        "ethernet traffic")

    # Disk Image Options
    parser.add_argument("--disk-image", action="append", type=str,
                        default=[], help="Path to the disk images to use.")
    parser.add_argument("--root-device", action="store", type=str,
                        default=None, help="OS device name for root partition")

    # Command line options
    parser.add_argument("--command-line", action="store", type=str,
                        default=None,
                        help="Template for the kernel command line.")
    parser.add_argument(
        "--command-line-file", action="store", default=None, type=str,
        help="File with a template for the kernel command line")
