# Copyright (c) 2012-2013, 2015, 2018 ARM Limited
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
# Copyright (c) 2005-2007 The Regents of The University of Michigan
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

from m5.params import *
from m5.proxy import *
from m5.SimObject import SimObject

from m5.objects.ClockedObject import ClockedObject
from m5.objects.Compressors import BaseCacheCompressor
from m5.objects.Prefetcher import BasePrefetcher
from m5.objects.ReplacementPolicies import *
from m5.objects.Tags import *

# Enum for cache clusivity, currently mostly inclusive or mostly
# exclusive.
class Clusivity(Enum): vals = ['mostly_incl', 'mostly_excl']

class WriteAllocator(SimObject):
    type = 'WriteAllocator'
    cxx_header = "mem/cache/cache.hh"
    cxx_class = 'gem5::WriteAllocator'

    # Control the limits for when the cache introduces extra delays to
    # allow whole-line write coalescing, and eventually switches to a
    # write-no-allocate policy.
    coalesce_limit = Param.Unsigned(2, "Consecutive lines written before "
                                    "delaying for coalescing")
    no_allocate_limit = Param.Unsigned(12, "Consecutive lines written before"
                                       " skipping allocation")

    delay_threshold = Param.Unsigned(8, "Number of delay quanta imposed on an "
                                     "MSHR with write requests to allow for "
                                     "write coalescing")

    block_size = Param.Int(Parent.cache_line_size, "block size in bytes")

class DTA(ClockedObject):
    type = 'DTA'
    cxx_header = "mem/cache/base.hh"
    cxx_class = 'gem5::DTA'
    
    sys = Param.System(Parent.any, "System this DTA belongs to")
    
    enable_dta = Param.Bool(False, "Enable DTA")
    dta_rx_job_addr = Param.Addr(0x400028C0, "DTA RX Job Address")
    dta_tx_job_addr = Param.Addr(0x400038C0, "DTA TX Job Address")
    dta_m2func_range = Param.Addr(2560, "Range of DTA M2function")
    num_dta_worker = Param.Int(16, "Number of DTA worker")
    num_dta_queue = Param.Int(1, "Number of DTA queue")
    dta_m2func_range_per_queue = Param.Addr(640, "Range of DTA M2function per queue")
    enable_zero_copy = Param.Bool(True, "Enable zero copy")
    cxl_req_threshold = Param.Int(128, "CXL request threshold")
    cache_line_size = Param.Int(64, "Cache line size")
    cxl_clk_period = Param.Tick(0, "CXL clock period in ps (0=disabled, 63=16GHz, 125=8GHz)")
    all_offload = Param.Bool(False, "All offload") 
    DTAContiguousBufferBaseAddr = Param.Addr(0x20203bf00, "DTA Contiguous Buffer Base Address")
    DTAContiguousBufferSize = Param.Addr(409600, "Size of DTA Contiguous Buffer")
    
    enable_flit_packing = Param.Bool(False, "Enable flit packing")
    
    ddio_enabled = Param.Bool(True, "Enabled DDIO?")
    nicmem_enable = Param.Bool(False, "Enable NicMem mode for DTA")
    num_cxl_wr_max = Param.Int(512, "Max CXL.mem WR requests (flow control)")
    num_cxl_rd_max = Param.Int(512, "Max CXL.mem RD requests (flow control)")
    cxl_req_queue_max_size = Param.Int(512, "Max CXL.mem request queue size (send buffer)")
    tx_no_write_ack = Param.Bool(False, "DTA TX writes are posted (no CXL.mem write-ack); frees the iobus response layer")
    enable_pri = Param.Bool(True, "Enable Proactive Receive Initiating (PRI) for RX CXL RD prefetch")
    completion_info_flexible = Param.Bool(False, "Flexible burst completion info. "
        "False (default) = fixed burst. "
        "True = flexible burst: TX batch size from the job's free threshold, RX descriptor "
        "write-back tracking (checkRXJobCompletionFlexible), PRI slack 1024. Must match the "
        "guest DPDK image (flexible2 image = flexible, otherwise fixed)")

    # NTX-side adaptive PRI budget-check frequency.
    # Gates only the makeCXLRDReq call cadence; budget (num_cxl_rd_max) and
    # the send path (sendRequestToNIC) are untouched.
    pri_freq_adapt_enable = Param.Bool(False, "Enable adaptive PRI check interval. "
        "False = legacy: makeCXLRDReq on every tick/cxlSendTick")
    pri_interval_base = Param.UInt64(1, "Adaptive PRI check interval floor in ns (NTX clock)")
    pri_interval_max = Param.UInt64(10000, "Adaptive PRI check interval ceiling in ns")
    pri_lower_scheme = Param.String("L-mult", "Rate-lowering scheme on timeout-invalid "
        "(interval up): L-mult (I*=2) | L-add (I+=pri_delta)")
    pri_raise_scheme = Param.String("R-reset", "Rate-raising scheme on valid RX data "
        "(interval down): R-reset (I=base) | R-mult (I/=2) | R-add (I-=pri_delta)")
    pri_delta = Param.UInt64(100, "Additive step in ns for L-add/R-add")
    pri_epoch_ns = Param.UInt64(0, "Epoch length in ns for L-epoch (not implemented yet)")
    pri_check_burst = Param.UInt32(1, "Issue passes per gated check (each pass issues "
        "at most 1 read per queue). Single-queue 64B line-rate configs need 2 to keep "
        "the 1ns base cadence sufficient")

    # Dynamic shared PRI read budget across DTA queues (paper model).
    # Default off = static partition (num_cxl_rd_max / num_dta_queue).
    dta_shared_rd_budget = Param.Bool(False, "Re-allocate the PRI read budget "
        "across queues proportional to demand each epoch (shared-budget model) "
        "instead of a static per-queue partition")
    dta_rd_budget_floor = Param.UInt32(8, "Min per-queue read cap under shared "
        "budget (first-packet proactivity floor)")
    dta_rd_budget_epoch_ns = Param.UInt64(10000, "Shared-budget re-allocation "
        "period in ns")
    tx_m2func_mode = Param.UInt32(0, "TX M2func mode: 0=batched, 1=non-batched, 2=multi-mmio-direct, 3=reduce-scatter-NTX(4-packed-descs+per-slot-data)")

    # NIC Push RX (CXL.cache WrCur/GO_WritePull) - DTA side
    nic_push_rx_enable = Param.Bool(False, "Enable NIC Push RX mode (DTA receives WrCur+Data writes from NIC)")
    dta_push_rx_ctrl_addr = Param.Addr(0x400048C0, "DTA Push RX Control (WrCur target) base address")
    dta_push_rx_data_addr = Param.Addr(0x400058C0, "DTA Push RX Data (Data write target) base address")
    dta_push_rx_range_per_queue = Param.Addr(640, "Per-queue address range size for Push RX channels")
    push_rx_buffer_capacity = Param.UInt32(1536, "DTA-wide cap on pending data flits across all queues for push RX (GO_WritePull credit budget). Divided across queues at runtime (per-queue capacity = push_rx_buffer_capacity / num_dta_queue). Default 1536 = 64 * 24.")

    # SMMU TBU/TCU address-translation model (NTX producer side). With
    # tbu_model=False the C++ object is not constructed and no SMMUv3 stats are
    # registered. Mutually exclusive with the per-cache-line / per-packet IOMMU
    # modes (enforced 3-way in fs.py).
    tbu_model = Param.Bool(False, "Enable the SMMU TBU/TCU translation model")
    tbu_utlb_entries = Param.Unsigned(32, "TBU uTLB entries (fully associative)")
    tbu_mtlb_entries = Param.Unsigned(2048, "TBU MTLB entries (set associative; gem5 SMMUv3 tlb_entries default 2048)")
    tbu_mtlb_assoc = Param.Unsigned(4, "TBU MTLB associativity (0 = fully associative; gem5 default 4)")
    tbu_page_size_bytes = Param.UInt64(2097152, "Modelled page size in bytes: 4096 (4KB), 2097152 (2MB) or 1073741824 (1GB)")
    tbu_utlb_hit_ns = Param.Float(0.5, "uTLB-hit charge in ns (gem5 SMMUv3 utlb_lat 1 cycle @ 2GHz)")
    tbu_mtlb_hit_ns = Param.Float(2.0, "uTLB-miss + MTLB-hit total charge in ns (gem5 utlb_lat 1 + tlb_lat 3 = 4 cycles @ 2GHz); also precedes the TCU hop on the miss path")
    tbu_hit_pipelined = Param.Bool(True, "True (default): a TLB HIT charges no issue stall (lookup overlaps the burst egress pipeline; LTI/TRM pipelined MTLB). False: serialized gem5-SMMUv3-style accounting. Port queue wait and walks always charge")
    tbu_lookup_ghz = Param.Float(2.0, "MTLB lookup-port rate in GHz (0 = serialization off)")
    tcu_walkers = Param.Unsigned(16, "TCU concurrent walk slots (gem5 SMMUv3 ptw_slots default 16)")
    tcu_tmem_ns = Param.Float(50.0, "Per-level PTE fetch latency t_mem in ns")
    tcu_hop_ns = Param.Float(4.0, "ONE-WAY TBU<->TCU link latency in ns, paid per TCU visit in both directions (gem5 SMMUv3 ifc_smmu_lat/smmu_ifc_lat = 8 cycles @ 2GHz). 0 = disabled")
    tbu_xlate_slots = Param.Unsigned(64, "TBU outstanding-translation slots (gem5 SMMUv3 xlate_slots; per-interface default 16, SMMU-wide 64). A transaction holds a slot from TBU entry until its translation resolves. 0 = unlimited")
    tbu_charge_metadata = Param.Bool(False, "Charge the TBU translation on NTX metadata host writes too (RX descriptor writeback / completion-info writes, TX batched completion writes) at the same 256B-window granularity as the RB DMA marking. Only meaningful on the DTA with tbu_model on. Default off")
    tbu_upstream_wait = Param.Bool(False, "Serve the RB translation wait UPSTREAM of the cache (TBU transaction-tracker/admission-stage semantics): a parked request holds no MSHR/write-buffer entry and no downstream site charges the delta again. Only meaningful on the iocache with tbu_model on (the DTA is already producer-side). Default off = consumer-side charging")
    tcu_walkcache_entries = Param.Unsigned(348, "TCU walk-cache L2 slots (gem5 SMMUv3 walk_S1L2 default 348; L0/L1 fixed 4/28)")
    tcu_fixed_walk_ns = Param.Float(0.0, "Verify-only: override k*t_mem with a constant walk latency in ns (0 = derive from k)")
    tbu_warmup_ns = Param.Float(0.0, "Penalty-free warmup window in ns (anchored at first consult)")
    tcu_disable_merge = Param.Bool(False, "Verify-only: disable TBU-hazard walk merge (flat-Delta A/B for degenerate-equivalence, section 7.2)")

class BaseCache(ClockedObject):
    type = 'BaseCache'
    abstract = True
    cxx_header = "mem/cache/base.hh"
    cxx_class = 'gem5::BaseCache'

    size = Param.MemorySize("Capacity")
    assoc = Param.Unsigned("Associativity")

    tag_latency = Param.Cycles("Tag lookup latency")
    data_latency = Param.Cycles("Data access latency")
    response_latency = Param.Cycles("Latency for the return path on a miss");

    # Per-packet IOMMU round-trip mode: extra latency (in cache cycles)
    # charged ONCE per packet/transfer, on the request carrying the
    # Request::IOMMU_PACKET_MARK flag, in BaseCache::access(). 0 = off (default).
    # Mutually exclusive with the per-cache-line mode (which instead inflates
    # tag_latency in the Python config).
    iommu_rt_per_packet_latency = Param.Cycles(0,
        "Per-packet IOMMU round-trip latency in cache cycles, charged "
        "once per IOMMU_PACKET_MARK request; 0 = off")
    # Granularity (bytes) at which producers mark a transfer for the
    # per-packet IOMMU charge. 0 = once per whole transfer/packet; >0 = once per
    # this many bytes (e.g. 256 = once per 256B = 4 cache lines). Only meaningful
    # when iommu_rt_per_packet_latency > 0.
    iommu_rt_granularity_bytes = Param.Unsigned(0,
        "Per-packet IOMMU granularity in bytes (0 = per transfer; "
        ">0 = charge once per this many bytes of a transfer)")

    # SMMU TBU/TCU address-translation model (RB / NIC-DMA consumer side). With
    # tbu_model=False the C++ object is not constructed and no SMMUv3 stats are
    # registered. Mutually exclusive with the per-cache-line / per-packet IOMMU
    # modes (enforced 3-way in fs.py).
    tbu_model = Param.Bool(False, "Enable the SMMU TBU/TCU translation model")
    tbu_utlb_entries = Param.Unsigned(32, "TBU uTLB entries (fully associative)")
    tbu_mtlb_entries = Param.Unsigned(2048, "TBU MTLB entries (set associative; gem5 SMMUv3 tlb_entries default 2048)")
    tbu_mtlb_assoc = Param.Unsigned(4, "TBU MTLB associativity (0 = fully associative; gem5 default 4)")
    tbu_page_size_bytes = Param.UInt64(2097152, "Modelled page size in bytes: 4096 (4KB), 2097152 (2MB) or 1073741824 (1GB)")
    tbu_utlb_hit_ns = Param.Float(0.5, "uTLB-hit charge in ns (gem5 SMMUv3 utlb_lat 1 cycle @ 2GHz)")
    tbu_mtlb_hit_ns = Param.Float(2.0, "uTLB-miss + MTLB-hit total charge in ns (gem5 utlb_lat 1 + tlb_lat 3 = 4 cycles @ 2GHz); also precedes the TCU hop on the miss path")
    tbu_hit_pipelined = Param.Bool(True, "True (default): a TLB HIT charges no issue stall (lookup overlaps the burst egress pipeline; LTI/TRM pipelined MTLB). False: serialized gem5-SMMUv3-style accounting. Port queue wait and walks always charge")
    tbu_lookup_ghz = Param.Float(2.0, "MTLB lookup-port rate in GHz (0 = serialization off)")
    tcu_walkers = Param.Unsigned(16, "TCU concurrent walk slots (gem5 SMMUv3 ptw_slots default 16)")
    tcu_tmem_ns = Param.Float(50.0, "Per-level PTE fetch latency t_mem in ns")
    tcu_hop_ns = Param.Float(4.0, "ONE-WAY TBU<->TCU link latency in ns, paid per TCU visit in both directions (gem5 SMMUv3 ifc_smmu_lat/smmu_ifc_lat = 8 cycles @ 2GHz). 0 = disabled")
    tbu_xlate_slots = Param.Unsigned(64, "TBU outstanding-translation slots (gem5 SMMUv3 xlate_slots; per-interface default 16, SMMU-wide 64). A transaction holds a slot from TBU entry until its translation resolves. 0 = unlimited")
    tbu_charge_metadata = Param.Bool(False, "Charge the TBU translation on NTX metadata host writes too (RX descriptor writeback / completion-info writes, TX batched completion writes) at the same 256B-window granularity as the RB DMA marking. Only meaningful on the DTA with tbu_model on. Default off")
    tbu_upstream_wait = Param.Bool(False, "Serve the RB translation wait UPSTREAM of the cache (TBU transaction-tracker/admission-stage semantics): a parked request holds no MSHR/write-buffer entry and no downstream site charges the delta again. Only meaningful on the iocache with tbu_model on (the DTA is already producer-side). Default off = consumer-side charging")
    tcu_walkcache_entries = Param.Unsigned(348, "TCU walk-cache L2 slots (gem5 SMMUv3 walk_S1L2 default 348; L0/L1 fixed 4/28)")
    tcu_fixed_walk_ns = Param.Float(0.0, "Verify-only: override k*t_mem with a constant walk latency in ns (0 = derive from k)")
    tbu_warmup_ns = Param.Float(0.0, "Penalty-free warmup window in ns (anchored at first consult)")
    tcu_disable_merge = Param.Bool(False, "Verify-only: disable TBU-hazard walk merge (flat-Delta A/B for degenerate-equivalence, section 7.2)")

    warmup_percentage = Param.Percent(0,
        "Percentage of tags to be touched to warm up the cache")

    max_miss_count = Param.Counter(0,
        "Number of misses to handle before calling exit")

    mshrs = Param.Unsigned("Number of MSHRs (max outstanding requests)")
    demand_mshr_reserve = Param.Unsigned(1, "MSHRs reserved for demand access")
    tgts_per_mshr = Param.Unsigned("Max number of accesses per MSHR")
    write_buffers = Param.Unsigned(8, "Number of write buffers")

    is_read_only = Param.Bool(False, "Is this cache read only (e.g. inst)")

    prefetcher = Param.BasePrefetcher(NULL,"Prefetcher attached to cache")
    prefetch_on_access = Param.Bool(False,
         "Notify the hardware prefetcher on every access (not just misses)")
    prefetch_on_pf_hit = Param.Bool(False,
        "Notify the hardware prefetcher on hit on prefetched lines")

    tags = Param.BaseTags(BaseSetAssoc(), "Tag store")
    replacement_policy = Param.BaseReplacementPolicy(LRURP(),
        "Replacement policy")

    compressor = Param.BaseCacheCompressor(NULL, "Cache compressor.")
    replace_expansions = Param.Bool(True, "Apply replacement policy to " \
        "decide which blocks should be evicted on a data expansion")
    # When a block passes from uncompressed to compressed, it may become
    # co-allocatable with another existing entry of the same superblock,
    # so try move the block to co-allocate it
    move_contractions = Param.Bool(True, "Try to co-allocate blocks that "
        "contract")

    sequential_access = Param.Bool(False,
        "Whether to access tags and data sequentially")

    cpu_side = ResponsePort("Upstream port closer to the CPU and/or device")
    mem_side = RequestPort("Downstream port closer to memory")
    cpu_side_smt = ResponsePort("Upstream port closer to the CPU and/or device")
    mem_side_smt = RequestPort("Downstream port closer to memory")
    cpu_side_ports = VectorResponsePort("Upstream ports closer to the CPU and/or device")
    mem_side_ports = VectorRequestPort("Downstream ports closer to memory")
    io_side_port = RequestPort("Downstream port closer to NIC")
    job_port = ResponsePort("Upstream port for DTA job")
    job_ports = VectorResponsePort("Upstream ports for DTA job")

    addr_ranges = VectorParam.AddrRange([AllMemory],
         "Address range for the CPU-side port (to allow striping)")

    system = Param.System(Parent.any, "System we belong to")

    # Determine if this cache sends out writebacks for clean lines, or
    # simply clean evicts. In cases where a downstream cache is mostly
    # exclusive with respect to this cache (acting as a victim cache),
    # the clean writebacks are essential for performance. In general
    # this should be set to True for anything but the last-level
    # cache.
    writeback_clean = Param.Bool(False, "Writeback clean lines")

    # Control whether this cache should be mostly inclusive or mostly
    # exclusive with respect to upstream caches. The behaviour on a
    # fill is determined accordingly. For a mostly inclusive cache,
    # blocks are allocated on all fill operations. Thus, L1 caches
    # should be set as mostly inclusive even if they have no upstream
    # caches. In the case of a mostly exclusive cache, fills are not
    # allocating unless they came directly from a non-caching source,
    # e.g. a table walker. Additionally, on a hit from an upstream
    # cache a line is dropped for a mostly exclusive cache.
    clusivity = Param.Clusivity('mostly_incl',
                                "Clusivity with upstream cache")

    # The write allocator enables optimizations for streaming write
    # accesses by first coalescing writes and then avoiding allocation
    # in the current cache. Typically, this would be enabled in the
    # data cache.
    write_allocator = Param.WriteAllocator(NULL, "Write allocator")

    # SHIN. For MLC ddio
    is_mlc = Param.Bool(False)
    mlc_idx = Param.Int(-1)
    is_iocache = Param.Bool(False)
    send_header_only = Param.Bool(False)
    mlc_ddio = Param.Bool(False)

    # SHIN. baseline from malian
    ddio_enabled = Param.Bool(True, "Enabled DDIO?")
    ddio_disabled = Param.Bool(False, "Disabled DDIO?")
    is_llc = Param.Bool(False, "Is this cache the llc?")
    ddio_way_part = Param.Int(-1, "way partitioning for ddio; "
                                  "-1 means all sets can be used")

    # JM. For Multi-port L3 cache
    is_multiport = Param.Bool(False, "Is this cache multiport?")
    cpu_side_ports_connection_count = Param.Int(1, "Number of CPU-side ports")
    mem_side_ports_connection_count = Param.Int(1, "Number of memory-side ports")
    job_ports_connection_count = Param.Int(1, "Number of job ports")
    iocache_distribute_req = Param.Bool(False,
        "Distribute IOCache mem_side requests across multiple ports (round-robin)")
    
    # JM. for DTA
    enable_dta = Param.Bool(False, "Enable DTA")
    dta_rx_job_addr = Param.Addr(0x400028C0, "DTA RX Job Address")
    dta_tx_job_addr = Param.Addr(0x400038C0, "DTA TX Job Address")
    dta_m2func_range = Param.Addr(2560, "Range of DTA M2function")
    dta = Param.DTA(NULL, "DTA")

    # JM. NIC Push RX
    nic_push_rx_enable = Param.Bool(False, "Enable NIC Push RX mode (IOCache exposes nic_rx_push_port)")
    dta_push_rx_ctrl_addr = Param.Addr(0x400048C0, "DTA Push RX Control base address (WrCur target)")
    dta_push_rx_data_addr = Param.Addr(0x400058C0, "DTA Push RX Data base address (Data write target)")
    dta_push_rx_range_per_queue = Param.Addr(640, "Per-queue address range for Push RX channels")
    nic_rx_push_port = ResponsePort("Port for receiving NIC Push RX (WrCur control + Data writes)")
    

class Cache(BaseCache):
    type = 'Cache'
    cxx_header = 'mem/cache/cache.hh'
    cxx_class = 'gem5::Cache'

    # SHIN
    is_mlc = False
    mlc_idx = -1
    is_iocache = False
    send_header_only = False
    mlc_ddio = False
    
    # JM
    is_multiport = False
    cpu_side_ports_connection_count = 1
    mem_side_ports_connection_count = 1
    job_ports_connection_count = 1
    iocache_distribute_req = False
    
    # JM
    enable_dta = False
    # TODO - JM
    dta_rx_job_addr = 0x400028C0
    dta_tx_job_addr = 0x400038C0
    dta_m2func_range = 2560
    

class NoncoherentCache(BaseCache):
    type = 'NoncoherentCache'
    cxx_header = 'mem/cache/noncoherent_cache.hh'
    cxx_class = 'gem5::NoncoherentCache'

    # This is typically a last level cache and any clean
    # writebacks would be unnecessary traffic to the main memory.
    writeback_clean = False

