# Copyright (c) 2010-2013, 2016, 2019-2020 ARM Limited
# Copyright (c) 2020 Barkhausen Institut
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
# Copyright (c) 2012-2014 Mark D. Hill and David A. Wood
# Copyright (c) 2009-2011 Advanced Micro Devices, Inc.
# Copyright (c) 2006-2007 The Regents of The University of Michigan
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
import math
import sys

import m5
from m5.defines import buildEnv
from m5.objects import *
from m5.util import addToPath, fatal, warn
from m5.util.fdthelper import *

addToPath('../')

from ruby import Ruby

from common.FSConfig import *
from common.SysPaths import *
from common.Benchmarks import *
from common import Simulation
from common import CacheConfig
from common import CpuConfig
from common import MemConfig
from common import ObjectList
from common.Caches import *
from common import Options

def cmd_line_template():
    if args.command_line and args.command_line_file:
        print("Error: --command-line and --command-line-file are "
              "mutually exclusive")
        sys.exit(1)
    if args.command_line:
        return args.command_line
    if args.command_line_file:
        return open(args.command_line_file).read().strip()
    return None

def build_test_system(np):
    cmdline = cmd_line_template()
    if buildEnv['TARGET_ISA'] == "mips":
        test_sys = makeLinuxMipsSystem(test_mem_mode, bm[0], cmdline=cmdline)
    elif buildEnv['TARGET_ISA'] == "sparc":
        test_sys = makeSparcSystem(test_mem_mode, bm[0], cmdline=cmdline)
    elif buildEnv['TARGET_ISA'] == "riscv":
        test_sys = makeBareMetalRiscvSystem(test_mem_mode, bm[0],
                                            cmdline=cmdline)
    elif buildEnv['TARGET_ISA'] == "x86":
        test_sys = makeLinuxX86System(test_mem_mode, np, bm[0], args.ruby,
                                      cmdline=cmdline)
    elif buildEnv['TARGET_ISA'] == "arm":
        # Parse "--loadgen-rate-schedule" ("dur_ns:pps,dur_ns:pps,...")
        # into separate duration/rate lists (empty = schedule disabled).
        _sched_durations = []
        _sched_rates = []
        if args.loadgen_rate_schedule:
            for _seg in args.loadgen_rate_schedule.split(','):
                _seg = _seg.strip()
                if not _seg:
                    continue  # tolerate a trailing/duplicated comma
                try:
                    _dur, _rate = _seg.split(':')
                    _dur, _rate = int(_dur), int(_rate)
                except ValueError:
                    fatal("--loadgen-rate-schedule: bad segment '%s' "
                          "(expected 'dur_ns:pps,dur_ns:pps,...')", _seg)
                if _dur <= 0 or _rate < 0:
                    fatal("--loadgen-rate-schedule: segment '%s' needs "
                          "dur_ns > 0 and pps >= 0", _seg)
                _sched_durations.append(_dur)
                _sched_rates.append(_rate)
        if (_sched_durations or args.loadgen_stats_interval_ns) and \
                args.loadgen_type != "Simple":
            fatal("--loadgen-rate-schedule/--loadgen-stats-interval-ns are "
                  "only supported by the Simple loadgen (got --loadgen-type=%s)",
                  args.loadgen_type)
        if args.loadgen_type == "Simple":
            test_sys = makeArmSystem(
                test_mem_mode,
                args.machine_type,
                np,
                bm[0],
                args.dtb_filename,
                bare_metal=args.bare_metal,
                cmdline=cmdline,
                external_memory=args.external_memory_system,
                ruby=args.ruby,
                security=args.enable_security_extensions,
                vio_9p=args.vio_9p,
                bootloader=args.bootloader,
                num_nics=args.num_nics,
                num_qs=args.num_queues,
                m2func=args.is_m2func,
                dpdk_setup=args.is_dpdk_setup_step,
                _enable_dta=args.enable_dta,
                _num_dma_engines=args.num_dma_engines,
                _iommu_per_packet=(args.iommu_rt_latency_per_packet_ns > 0 or args.tbu_model),
                _iommu_granularity_bytes=(args.iommu_rt_granularity_bytes
                    if args.iommu_rt_granularity_bytes > 0
                    else (256 if args.tbu_model else 0)),
                _num_desc_dma_engines=args.num_desc_dma_engines,
                _enable_flit_packing=args.enable_flit_packing,
                _etherlink_speed=args.etherlink_speed,
                _cxl_freq=args.cxl_clock,
                _use_UDP_dst_port_as_queue_id=args.use_udp_dst_port,
                _enable_blue_flame=args.enable_blue_flame,
                _nicmem_enable=args.nicmem_enable,
                _smart_nic_enable=args.smart_nic_enable,
                _smart_nic_hit_percent=args.smart_nic_hit_percent,
                _smart_nic_latency=args.smart_nic_latency,
                _smart_nic_response_interval=args.smart_nic_response_interval,
                _nic_push_rx_enable=args.nic_push_rx_enable,
                _nic_push_rx_pri=args.nic_push_rx_pri,
                _nic_push_rx_wrcur_max=args.nic_push_rx_wrcur_max,
                _num_wire_interfaces=args.num_wire_interfaces,
                _nic_push_rx_wrcur_pkt_size=args.nic_push_rx_wrcur_pkt_size,
                _pri_timeout=args.pri_timeout,
                # Loadgens.
                num_loadgens=args.num_loadgens,
                load_generator_type="Simple",
                loadgen_start=args.loadgen_start,
                loadgen_stop=args.loadgen_stop,
                packet_rate=args.packet_rate,
                packet_size=args.packet_size,
                loadgen_mode=args.loadgen_mode,
                rs_dataset_size=args.rs_dataset_size,
                rs_warmup_packets=args.rs_warmup_packets,
                rate_schedule_durations=_sched_durations,
                rate_schedule_rates=_sched_rates,
                rate_schedule_repeat=args.loadgen_schedule_repeat,
                loadgen_stats_interval_ns=args.loadgen_stats_interval_ns
            )
        elif args.loadgen_type == "Pcap":
            test_sys = makeArmSystem(
                test_mem_mode,
                args.machine_type,
                np,
                bm[0],
                args.dtb_filename,
                bare_metal=args.bare_metal,
                cmdline=cmdline,
                external_memory=args.external_memory_system,
                ruby=args.ruby,
                security=args.enable_security_extensions,
                vio_9p=args.vio_9p,
                bootloader=args.bootloader,
                num_nics=args.num_nics,
                num_qs=args.num_queues,
                m2func=args.is_m2func,
                dpdk_setup=args.is_dpdk_setup_step,
                _enable_dta=args.enable_dta,
                _num_dma_engines=args.num_dma_engines,
                _iommu_per_packet=(args.iommu_rt_latency_per_packet_ns > 0 or args.tbu_model),
                _iommu_granularity_bytes=(args.iommu_rt_granularity_bytes
                    if args.iommu_rt_granularity_bytes > 0
                    else (256 if args.tbu_model else 0)),
                _num_desc_dma_engines=args.num_desc_dma_engines,
                _enable_flit_packing=args.enable_flit_packing,
                _etherlink_speed=args.etherlink_speed,
                _cxl_freq=args.cxl_clock,
                _use_UDP_dst_port_as_queue_id=args.use_udp_dst_port,
                _enable_blue_flame=args.enable_blue_flame,
                _nicmem_enable=args.nicmem_enable,
                _smart_nic_enable=args.smart_nic_enable,
                _smart_nic_hit_percent=args.smart_nic_hit_percent,
                _smart_nic_latency=args.smart_nic_latency,
                _smart_nic_response_interval=args.smart_nic_response_interval,
                _nic_push_rx_enable=args.nic_push_rx_enable,
                _nic_push_rx_pri=args.nic_push_rx_pri,
                _nic_push_rx_wrcur_max=args.nic_push_rx_wrcur_max,
                _num_wire_interfaces=args.num_wire_interfaces,
                _nic_push_rx_wrcur_pkt_size=args.nic_push_rx_wrcur_pkt_size,
                _pri_timeout=args.pri_timeout,
                # Loadgens.
                num_loadgens=args.num_loadgens,
                loadgen_stack_mode=args.loadgen_stack,
                load_generator_type="Pcap",
                loadgen_pcap_filename=args.loadgen_pcap_filename,
                loadgen_start=args.loadgen_start,
                loadgen_stop=args.loadgen_stop,
                loadgen_replay_mode=args.loadgen_replymode,
                loadgen_packet_rate=args.packet_rate,
                loadgen_increment_interval=args.loadgen_increment_interval,
                loadgen_port_filter=args.loadgen_port_filter,
                loadgen_nitrosketch_mode=args.loadgen_nitrosketch_mode,
                loadgen_pcap_num_parts=args.loadgen_pcap_num_parts,
                loadgen_force_pkt_size=args.loadgen_force_pkt_size,
                loadgen_target_bandwidth=args.loadgen_target_bandwidth
            )
        elif args.loadgen_type == "Mica":
            test_sys = makeArmSystem(
                test_mem_mode,
                args.machine_type,
                np,
                bm[0],
                args.dtb_filename,
                bare_metal=args.bare_metal,
                cmdline=cmdline,
                external_memory=args.external_memory_system,
                ruby=args.ruby,
                security=args.enable_security_extensions,
                vio_9p=args.vio_9p,
                bootloader=args.bootloader,
                num_nics=args.num_nics,
                num_qs=args.num_queues,
                m2func=args.is_m2func,
                dpdk_setup=args.is_dpdk_setup_step,
                _enable_dta=args.enable_dta,
                _num_dma_engines=args.num_dma_engines,
                _iommu_per_packet=(args.iommu_rt_latency_per_packet_ns > 0 or args.tbu_model),
                _iommu_granularity_bytes=(args.iommu_rt_granularity_bytes
                    if args.iommu_rt_granularity_bytes > 0
                    else (256 if args.tbu_model else 0)),
                _num_desc_dma_engines=args.num_desc_dma_engines,
                _enable_flit_packing=args.enable_flit_packing,
                _etherlink_speed=args.etherlink_speed,
                _cxl_freq=args.cxl_clock,
                _use_UDP_dst_port_as_queue_id=args.use_udp_dst_port,
                _enable_blue_flame=args.enable_blue_flame,
                _nicmem_enable=args.nicmem_enable,
                _smart_nic_enable=args.smart_nic_enable,
                _smart_nic_hit_percent=args.smart_nic_hit_percent,
                _smart_nic_latency=args.smart_nic_latency,
                _smart_nic_response_interval=args.smart_nic_response_interval,
                _nic_push_rx_enable=args.nic_push_rx_enable,
                _nic_push_rx_pri=args.nic_push_rx_pri,
                _nic_push_rx_wrcur_max=args.nic_push_rx_wrcur_max,
                _num_wire_interfaces=args.num_wire_interfaces,
                _nic_push_rx_wrcur_pkt_size=args.nic_push_rx_wrcur_pkt_size,
                _pri_timeout=args.pri_timeout,
                # Loadgens.
                num_loadgens=args.num_loadgens,
                load_generator_type="Mica",
                loadgen_start=args.loadgen_start,
                loadgen_stop=args.loadgen_stop,
                loadgen_replay_mode=args.loadgen_replymode,
                loadgen_packet_rate=args.packet_rate,
                loadgen_increment_interval=args.loadgen_increment_interval,
                mica_num_partitions=args.mica_num_partitions,
                mica_key_length=args.mica_key_length,
                mica_value_length=args.mica_value_length,
                mica_get_ratio=args.mica_get_ratio,
                mica_max_packets=args.mica_max_packets
            )
        else:
            fatal("Unknown type of the load generator")
        if args.enable_context_switch_stats_dump:
            test_sys.enable_context_switch_stats_dump = True
    else:
        fatal("Incapable of building %s full system!", buildEnv['TARGET_ISA'])

    # Set the cache line size for the entire system
    test_sys.cache_line_size = args.cacheline_size

    # Create a top-level voltage domain
    test_sys.voltage_domain = VoltageDomain(voltage = args.sys_voltage)

    # Create a source clock for the system and set the clock period
    test_sys.clk_domain = SrcClockDomain(clock =  args.sys_clock,
            voltage_domain = test_sys.voltage_domain)

    # Create a CPU voltage domain
    test_sys.cpu_voltage_domain = VoltageDomain()

    # Create a source clock for the CPUs and set the clock period
    test_sys.cpu_clk_domain = SrcClockDomain(clock = args.cpu_clock,
                                             voltage_domain =
                                             test_sys.cpu_voltage_domain)
    # L3 bus clock domain (default = sys_clock for backward compatibility)
    # Override with --param=system.l3_clk_domain.clock=XGHz for higher tol3bus bandwidth
    test_sys.l3_clk_domain = SrcClockDomain(clock = args.sys_clock,
                                            voltage_domain = VoltageDomain())
    # NTX (DTA) and iocache clock domains -- split out from system.clk_domain so the
    # device-side NTX/iocache clocks scale independently of the host/system clock
    # (--ntx-clock / --iocache-clock). Default = 1GHz.
    test_sys.ntx_clk_domain = SrcClockDomain(clock = args.ntx_clock,
                                             voltage_domain = VoltageDomain())
    test_sys.iocache_clk_domain = SrcClockDomain(clock = args.iocache_clock,
                                                 voltage_domain = VoltageDomain())

    # --- IOMMU round-trip latency on the iocache request path ---------------------
    # NTX assumes a device-side IOTLB (backed by the system IOMMU). Without a device
    # IOTLB, every untranslated NTX host-memory access takes an IOMMU round-trip
    # (--iommu-rt-latency-ns). Physically the IOMMU sits at the IIO/root complex,
    # exactly where the iocache models host-LLC access, so the latency is added to
    # the iocache. Translation precedes the cache lookup, hence it is folded into
    # tag_latency, which BaseCache::access() charges on the REQUEST path for BOTH
    # hits (request_time) and misses (forward_time = forwardLatency, which is also
    # derived from tag_latency) -- never response_latency. The added latency is a
    # detour on top of the existing iocache->LLC path (L0). ns -> iocache-clock
    # cycles (ceil).
    _iocache_clk_ghz = (float(args.iocache_clock.replace('GHz', '').strip())
                        if 'GHz' in args.iocache_clock else 1.0)
    _iocache_clk_period_ns = 1.0 / _iocache_clk_ghz
    _iocache_iommu_cycles = (int(math.ceil(args.iommu_rt_latency_ns / _iocache_clk_period_ns))
                             if args.iommu_rt_latency_ns > 0 else 0)
    # RB baseline (ring buffer; no NTX/DTA): default 0 is the conservative, NTX-unfavorable
    # assumption. It MAY carry the same IOMMU latency for the equal-penalty comparison
    # (PCIe/CXL NIC ring-buffer DMA also traverses the IOMMU).

    # Per-packet mode: charge the IOMMU round-trip ONCE per packet / DMA transfer
    # (on the first cache-line, flagged Request::IOMMU_PACKET_MARK by the NIC/NTX
    # producer) instead of once per cache-line. This does NOT inflate tag_latency;
    # it sets the iocache's iommu_rt_per_packet_latency param and enables
    # producer-side marking on the NIC. Per-cache-line (above) / per-packet (flat
    # Delta) / tbu (dynamic TBU/TCU model) are mutually exclusive; at most one may
    # be active.
    _iommu_modes_on = ((1 if args.iommu_rt_latency_ns > 0 else 0)
                       + (1 if args.iommu_rt_latency_per_packet_ns > 0 else 0)
                       + (1 if args.tbu_model else 0))
    if _iommu_modes_on > 1:
        fatal("[EXP-18/21] --iommu-rt-latency-ns (legacy, per-cache-line), "
              "--iommu-rt-latency-per-packet-ns (per-packet) and --tbu-model "
              "(EXP-21 TBU/TCU) are mutually exclusive; enable at most one.")

    # Effective lookup window G (bytes). Reuses --iommu-rt-granularity-bytes;
    # when unset in tbu mode it defaults to 256 (the modelled burst/MPS granularity),
    # otherwise it is args.iommu_rt_granularity_bytes. Drives both the iocache (NTX
    # DTA reads it via iommuGranularityBytes()) and the RB DmaPort mark granularity.
    _iommu_eff_gran = (args.iommu_rt_granularity_bytes
                       if args.iommu_rt_granularity_bytes > 0
                       else (256 if args.tbu_model else 0))

    # TBU/TCU clock anchor. The cycle-anchored latencies (gem5 SMMUv3 cycle
    # defaults: uTLB hit = utlb_lat 1 cyc, MTLB hit = utlb_lat+tlb_lat 4 cyc, hop =
    # ifc_smmu_lat 8 cyc one-way, MTLB lookup port = 1 lookup/cycle) derive their
    # DEFAULTS from --tbu-clock-ghz; an explicitly set ns/GHz knob always wins.
    # Match the clock to the NTX/NIC clock of the run (2 GHz default, 1 for 1 GHz
    # runs). t_mem (memory ns), entries and slot counts are clock-independent.
    # Unconditional (not gated on tbu_model): the clock-derived defaults below
    # are computed regardless, so clk<=0 would raise a raw ZeroDivisionError.
    if args.tbu_clock_ghz <= 0:
        fatal("[EXP-21] --tbu-clock-ghz must be > 0 (got %g)", args.tbu_clock_ghz)
    _tbu_f = args.tbu_clock_ghz
    _tbu_utlb_hit_ns = (args.tbu_utlb_hit_ns if args.tbu_utlb_hit_ns is not None
                        else 1.0 / _tbu_f)   # 1 cycle
    _tbu_mtlb_hit_ns = (args.tbu_mtlb_hit_ns if args.tbu_mtlb_hit_ns is not None
                        else 4.0 / _tbu_f)   # 4 cycles
    _tcu_hop_ns = (args.tcu_hop_ns if args.tcu_hop_ns is not None
                   else 8.0 / _tbu_f)        # 8 cycles one-way
    _tbu_lookup_ghz = (args.tbu_lookup_ghz if args.tbu_lookup_ghz is not None
                       else _tbu_f)          # 1 lookup/cycle

    # TBU/TCU model parameters, forwarded to every DTA and IOCache instantiation.
    # Empty dict when the model is off (the Param defaults apply). The producer-side
    # marking (RB DmaPort) is driven by the shared _iommu_per_packet flag below, and
    # the lookup window G by _iommu_granularity_bytes (--iommu-rt-granularity-bytes).
    _tbu_kwargs = dict(
        tbu_model=args.tbu_model,
        tbu_utlb_entries=args.tbu_utlb_entries,
        tbu_mtlb_entries=args.tbu_mtlb_entries,
        tbu_mtlb_assoc=args.tbu_mtlb_assoc,
        tbu_page_size_bytes=args.tbu_page_size_bytes,
        tbu_utlb_hit_ns=_tbu_utlb_hit_ns,
        tbu_mtlb_hit_ns=_tbu_mtlb_hit_ns,
        tbu_hit_pipelined=not args.tbu_hit_serialized,
        tbu_lookup_ghz=_tbu_lookup_ghz,
        tbu_xlate_slots=args.tbu_xlate_slots,
        tbu_charge_metadata=args.tbu_charge_metadata,
        tbu_upstream_wait=args.tbu_upstream_wait,
        tcu_walkers=args.tcu_walkers,
        tcu_tmem_ns=args.tcu_tmem_ns,
        tcu_hop_ns=_tcu_hop_ns,
        tcu_walkcache_entries=args.tcu_walkcache_entries,
        tcu_fixed_walk_ns=args.tcu_fixed_walk_ns,
        tbu_warmup_ns=args.tbu_warmup_ns,
        tcu_disable_merge=args.tcu_disable_merge,
    ) if args.tbu_model else {}
    # Flexible burst (--flexible-burst), forwarded to every DTA instantiation. Same convention as
    # _tbu_kwargs: empty dict when off -> nothing is passed, so fixed-burst runs keep the Param default.
    _dta_flex_kwargs = dict(completion_info_flexible=True) if args.flexible_burst else {}
    _iocache_iommu_pp_cycles = (
        int(math.ceil(args.iommu_rt_latency_per_packet_ns / _iocache_clk_period_ns))
        if args.iommu_rt_latency_per_packet_ns > 0 else 0)
    _iommu_per_packet_enable = args.iommu_rt_latency_per_packet_ns > 0
    # -----------------------------------------------------------------------------
    # NIC (i8254x) clock domain -- split from system.clk_domain so --nic-clock scales the
    # NIC tick (TX m2func reassembly / drain, RX flit-packing, TX->wire re-arm quantization)
    # independently. Default 1GHz (the prior baseline; NICs used to inherit system.clk_domain).
    test_sys.nic_clk_domain = SrcClockDomain(clock = args.nic_clock,
                                             voltage_domain = VoltageDomain())
    if hasattr(test_sys, 'nics'):
        for _nic in test_sys.nics:
            _nic.clk_domain = test_sys.nic_clk_domain

    if buildEnv['TARGET_ISA'] == 'riscv':
        test_sys.workload.bootloader = args.kernel
    elif args.kernel is not None:
        test_sys.workload.object_file = binary(args.kernel)

    if args.script is not None:
        test_sys.readfile = args.script

    if args.lpae:
        test_sys.have_lpae = True

    if args.virtualisation:
        test_sys.have_virtualization = True

    test_sys.init_param = args.init_param

    # For now, assign all the CPUs to the same clock domain
    test_sys.cpu = [TestCPUClass(clk_domain=test_sys.cpu_clk_domain, cpu_id=i)
                    for i in range(np)]

    if args.ruby:
        bootmem = getattr(test_sys, '_bootmem', None)
        Ruby.create_system(args, True, test_sys, test_sys.iobus,
                           test_sys._dma_ports, bootmem)

        # Create a seperate clock domain for Ruby
        test_sys.ruby.clk_domain = SrcClockDomain(clock = args.ruby_clock,
                                        voltage_domain = test_sys.voltage_domain)

        # Connect the ruby io port to the PIO bus,
        # assuming that there is just one such port.
        test_sys.iobus.master = test_sys.ruby._io_port.slave

        for (i, cpu) in enumerate(test_sys.cpu):
            #
            # Tie the cpu ports to the correct ruby system ports
            #
            cpu.clk_domain = test_sys.cpu_clk_domain
            cpu.createThreads()
            cpu.createInterruptController()

            test_sys.ruby._cpu_ports[i].connectCpuPorts(cpu)
    # else:
    #     if args.caches or args.l2cache or args.l3cache:
    #         if args.perf_io:
    #             test_sys.iocache = PerfIOCache(addr_ranges = test_sys.mem_ranges, is_iocache = True, send_header_only = args.send_header_only)
    #         else:
    #             test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges, is_iocache = True, send_header_only = args.send_header_only)
            
    #         # By default the IOCache runs at the system clock
    #     #if args.caches or args.l3cache:     # SHIN. For L3
    #         # By default the IOCache runs at the system clock
    #         #test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges)

    #         #test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges, is_iocache = True, send_header_only = args.send_header_only)
    #         test_sys.iocache.cpu_side = test_sys.iobus.master
    #         #test_sys.iocache.mem_side = test_sys.membus.slave

    #         CacheConfig.config_cache(args, test_sys)

    #         # mlc ddio
    #         if args.mlc_adaptive_ddio:
    #             if not args.ddio_enabled:
    #                 fatal("Cannot use IDIO w/o DDIO")
    #             test_sys.ddio_xbar = DdioBridge(do_not_pass_to_mlc = 0,
    #                                             snoop_via_memside = 0,
    #                                             normal_DMA_mode = 0,
    #                                             ddio_option_app0 = 0,
    #                                             ddio_option_app1 = 0,
    #                                             ddio_option_app2 = 0,
    #                                             ddio_option_app3 = 0,
    #                                             dynamic_ddio = 0,
    #                                             window_size = 0,
    #                                             threshhold_otf = 0,
    #                                             threshhold_gradchange = 0,
    #                                             threshhold_abs = 0,
    #                                             mlc_share = 0,
    #                                             send_prefetch_hint = args.send_prefetch_hint,
    #                                             send_header_only = args.send_header_only)

    #             test_sys.iocache.mem_side = test_sys.ddio_xbar.cpuside
    #             test_sys.ddio_xbar.llcside = test_sys.tol3bus.slave
    #             test_sys.ddio_xbar.memside = test_sys.membus.slave

                

    #             #if options.share_l2 == 0:
    #             for i in range(0, args.num_cpus):
    #                 test_sys.ddio_xbar.mlcside = test_sys.cpu[i].toL2Bus.slave
    #                 #test_sys.cpu[i].l2cache.otfport = test_sys.ddio_xbar.otfport

    #             #test_sys.l3.otfport = test_sys.ddio_xbar.otfport
    #             #else:
    #             #    for i in range(0, options.num_cpus / 2):
    #             #        test_sys.ddio_xbar.mlcside = test_sys.cpu[i*2].toL2Bus.slave
    #             #        test_sys.cpu[i*2].l2cache.otfport = test_sys.ddio_xbar.otfport

    #         elif args.ddio_enabled:
    #             test_sys.ddio_xbar = DdioBridge(do_not_pass_to_mlc = 1,
    #                                             snoop_via_memside = 0,
    #                                             normal_DMA_mode = 0,
    #                                             ddio_option_app0 = 0,
    #                                             ddio_option_app1 = 0,
    #                                             ddio_option_app2 = 0,
    #                                             ddio_option_app3 = 0,
    #                                             dynamic_ddio = 0,
    #                                             window_size = 0,
    #                                             threshhold_otf = 0,
    #                                             threshhold_gradchange = 0,
    #                                             threshhold_abs = 0,
    #                                             mlc_share = 0,
    #                                             send_prefetch_hint = args.send_prefetch_hint,
    #                                             send_header_only = args.send_header_only)

    #             test_sys.iocache.mem_side = test_sys.ddio_xbar.cpuside
    #             test_sys.ddio_xbar.llcside = test_sys.tol3bus.slave
    #             test_sys.ddio_xbar.memside = test_sys.membus.slave

    #             #test_sys.l3.otfport = test_sys.ddio_xbar.otfport

    #             #if options.share_l2 == 0:
    #             for i in range(0, options.num_cpus):
    #                 test_sys.ddio_xbar.mlcside = test_sys.cpu[i].toL2Bus.slave
    #                 test_sys.cpu[i].l2cache.otfport = test_sys.ddio_xbar.otfport
    #             #else:
    #             #    for i in range(0, options.num_cpus / 2):
    #             #        test_sys.ddio_xbar.mlcside = test_sys.cpu[i*2].toL2Bus.slave
    #             #        test_sys.cpu[i*2].l2cache.otfport = test_sys.ddio_xbar.otfport
    #         else:
    #             test_sys.iocache.mem_side = test_sys.membus.slave

    #     elif args.caches or args.l2cache:
    #         # By default the IOCache runs at the system clock
    #         test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges,
    #                                     is_iocache = True,
    #                                     ddio_disabled = args.ddio_disabled,
    #                                     size = args.iocache_size,
    #                                     assoc = args.iocache_assoc, tag_latency = 2,
    #                                     data_latency = 2, response_latency = 2,
    #                                     write_buffers = 64)

    #         test_sys.iocache.cpu_side = test_sys.iobus.master
    #         test_sys.iocache.mem_side = test_sys.membus.slave

    #     else:
    #         CacheConfig.config_cache(args, test_sys)
    #         if not args.external_memory_system:
    #             test_sys.iobridge = Bridge(delay='50ns', ranges = test_sys.mem_ranges)
    #             test_sys.iobridge.slave = test_sys.iobus.master
    #             test_sys.iobridge.master = test_sys.membus.slave
    else:
    # -        if options.caches or options.l2cache:
        CacheConfig.config_cache(args, test_sys)
        if args.caches and args.l3cache and args.ddio_enabled:
            # By default the IOCache runs at the system clock
    # -     test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges)
            if args.enable_dta: # JM
                # Convert CXL frequency string to clock period in ps
                # 0 = disabled (1GHz default), 125 = 8GHz, 63 = 16GHz
                _cxl_clk_period = 0
                if args.cxl_clock != '1GHz':
                    _cxl_ghz = float(args.cxl_clock.replace('GHz', ''))
                    if _cxl_ghz > 1.0:
                        _cxl_clk_period = int(round(1000.0 / _cxl_ghz))
                # More than 4 queues: the DTA job-submit window moves to the uniform
                # 16-queue layout. Must match the NIC (i8254xGBe.cc), the DPDK
                # NTX_UNIFORM_16Q macros, and the L3/L3XBar in CacheConfig.py.
                if args.num_dta_queue > 4:
                    _dta_rx_job_addr = 0x40010000
                    _dta_tx_job_addr = 0x40014000
                else:
                    _dta_rx_job_addr = 0x400028C0
                    _dta_tx_job_addr = 0x400038C0
                test_sys.dta = DTA(clk_domain=test_sys.ntx_clk_domain,
                                   enable_dta=args.enable_dta,
                                   num_dta_worker=args.num_dta_worker,
                                   num_dta_queue=args.num_dta_queue,
                                   dta_rx_job_addr=_dta_rx_job_addr,
                                   dta_tx_job_addr=_dta_tx_job_addr,
                                   dta_m2func_range=args.dta_m2func_range,
                                   enable_zero_copy=args.enable_zero_copy,
                                   all_offload=args.all_offload,
                                   enable_flit_packing=args.enable_flit_packing,
                                   cxl_req_threshold=args.cxl_req_threshold,
                                   cxl_clk_period=_cxl_clk_period,
                                   DTAContiguousBufferBaseAddr=args.cont_buffer_base_addr,
                                   DTAContiguousBufferSize=args.cont_buffer_size,
                                   cache_line_size=test_sys.cache_line_size,
                                   ddio_enabled=True,
                                   nicmem_enable=args.nicmem_enable,
                                   num_cxl_wr_max=args.num_cxl_wr_max,
                                   num_cxl_rd_max=args.num_cxl_rd_max,
                                   cxl_req_queue_max_size=args.cxl_req_queue_max_size,
                                   enable_pri=not args.disable_pri,
                                   pri_freq_adapt_enable=args.pri_freq_adapt,
                                   pri_interval_base=args.pri_interval_base,
                                   pri_interval_max=args.pri_interval_max,
                                   pri_lower_scheme=args.pri_lower_scheme,
                                   pri_raise_scheme=args.pri_raise_scheme,
                                   pri_delta=args.pri_delta,
                                   pri_epoch_ns=args.pri_epoch_ns,
                                   pri_check_burst=args.pri_check_burst,
                                   dta_shared_rd_budget=args.dta_shared_rd_budget,
                                   dta_rd_budget_floor=args.dta_rd_budget_floor,
                                   dta_rd_budget_epoch_ns=args.dta_rd_budget_epoch_ns,
                                   tx_no_write_ack=args.no_write_ack,
                                   tx_m2func_mode=args.tx_m2func_mode,
                                   nic_push_rx_enable=args.nic_push_rx_enable,
                                   **_tbu_kwargs, **_dta_flex_kwargs)
                test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges,
                                           is_iocache = True,
                                           ddio_enabled = True,
                                           assoc = 16, tag_latency = 2 + _iocache_iommu_cycles, iommu_rt_per_packet_latency = _iocache_iommu_pp_cycles, iommu_rt_granularity_bytes = _iommu_eff_gran, **_tbu_kwargs,
                                           data_latency = 2, response_latency = 2,
                                           write_buffers = 64,
                                           enable_dta=args.enable_dta,
                                           dta=test_sys.dta, clk_domain=test_sys.iocache_clk_domain,
                                           dta_rx_job_addr = _dta_rx_job_addr,
                                           dta_tx_job_addr = _dta_tx_job_addr,
                                           dta_m2func_range = args.dta_m2func_range,
                                           is_multiport = args.iocache_multiport,
                                           mem_side_ports_connection_count = args.iocache_mem_side_ports_connection_count,
                                           job_ports_connection_count = args.dta_job_ports_connection_count,
                                           nic_push_rx_enable=args.nic_push_rx_enable)
                if args.iocache_multiport:
                    for i in range(0, args.dta_job_ports_connection_count):
                        test_sys.iocache.job_ports[i] = test_sys.tol3bus.mem_side_ports
                else:
                    test_sys.iocache.job_port = test_sys.tol3bus.mem_side_ports
                test_sys.iocache.io_side_port = test_sys.iobus.cpu_side_ports
                if args.nic_push_rx_enable:
                    # IOCache exposes a ResponsePort for NIC-pushed WrCur+Data writes
                    test_sys.iocache.nic_rx_push_port = test_sys.iobus.mem_side_ports
            else:
                test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges,
                                        is_iocache = True,
                                        ddio_enabled = True,
                                        assoc = 16, tag_latency = 2 + _iocache_iommu_cycles, iommu_rt_per_packet_latency = _iocache_iommu_pp_cycles, iommu_rt_granularity_bytes = _iommu_eff_gran, **_tbu_kwargs,
                                        data_latency = 2, response_latency = 2,
                                        write_buffers = 64,
                                        dta_m2func_range = args.dta_m2func_range,
                                        enable_dta=args.enable_dta,
                                        is_multiport = args.iocache_multiport,
                                        mem_side_ports_connection_count = args.iocache_mem_side_ports_connection_count,
                                        job_ports_connection_count = args.dta_job_ports_connection_count)

                test_sys.iocache.cpu_side = test_sys.iobus.master

            if args.iocache_multiport:
                for i in range(0, args.iocache_mem_side_ports_connection_count):
                    test_sys.iocache.mem_side_ports[i] = test_sys.tol3bus.slave
            else:
                test_sys.iocache.mem_side = test_sys.tol3bus.slave
        elif args.caches and args.l2cache and args.ddio_enabled:
            # By default the IOCache runs at the system clock
            test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges,
                                    is_iocache = True,
                                    ddio_enabled = True,
                                    assoc = 16, tag_latency = 2 + _iocache_iommu_cycles, iommu_rt_per_packet_latency = _iocache_iommu_pp_cycles, iommu_rt_granularity_bytes = _iommu_eff_gran, **_tbu_kwargs,
                                    data_latency = 2, response_latency = 2,
                                    write_buffers = 64,
                                    enable_dta=args.enable_dta)

            test_sys.iocache.cpu_side = test_sys.iobus.master
            test_sys.iocache.mem_side = test_sys.tol2bus.slave
        elif args.caches or args.l2cache:
            if args.enable_dta: # JM
                # Convert CXL frequency string to clock period in ps
                # 0 = disabled (1GHz default), 125 = 8GHz, 63 = 16GHz
                _cxl_clk_period = 0
                if args.cxl_clock != '1GHz':
                    _cxl_ghz = float(args.cxl_clock.replace('GHz', ''))
                    if _cxl_ghz > 1.0:
                        _cxl_clk_period = int(round(1000.0 / _cxl_ghz))
                # More than 4 queues: the DTA job-submit window moves to the uniform
                # 16-queue layout. Must match the NIC (i8254xGBe.cc), the DPDK
                # NTX_UNIFORM_16Q macros, and the L3/L3XBar in CacheConfig.py.
                if args.num_dta_queue > 4:
                    _dta_rx_job_addr = 0x40010000
                    _dta_tx_job_addr = 0x40014000
                else:
                    _dta_rx_job_addr = 0x400028C0
                    _dta_tx_job_addr = 0x400038C0
                test_sys.dta = DTA(clk_domain=test_sys.ntx_clk_domain,
                                   enable_dta=args.enable_dta,
                                   num_dta_worker=args.num_dta_worker,
                                   num_dta_queue=args.num_dta_queue,
                                   dta_rx_job_addr=_dta_rx_job_addr,
                                   dta_tx_job_addr=_dta_tx_job_addr,
                                   dta_m2func_range=args.dta_m2func_range,
                                   enable_zero_copy=args.enable_zero_copy,
                                   all_offload=args.all_offload,
                                   enable_flit_packing=args.enable_flit_packing,
                                   cxl_req_threshold=args.cxl_req_threshold,
                                   cxl_clk_period=_cxl_clk_period,
                                   DTAContiguousBufferBaseAddr=args.cont_buffer_base_addr,
                                   DTAContiguousBufferSize=args.cont_buffer_size,
                                   cache_line_size=test_sys.cache_line_size,
                                   ddio_enabled=True,
                                   nicmem_enable=args.nicmem_enable,
                                   num_cxl_wr_max=args.num_cxl_wr_max,
                                   num_cxl_rd_max=args.num_cxl_rd_max,
                                   cxl_req_queue_max_size=args.cxl_req_queue_max_size,
                                   enable_pri=not args.disable_pri,
                                   pri_freq_adapt_enable=args.pri_freq_adapt,
                                   pri_interval_base=args.pri_interval_base,
                                   pri_interval_max=args.pri_interval_max,
                                   pri_lower_scheme=args.pri_lower_scheme,
                                   pri_raise_scheme=args.pri_raise_scheme,
                                   pri_delta=args.pri_delta,
                                   pri_epoch_ns=args.pri_epoch_ns,
                                   pri_check_burst=args.pri_check_burst,
                                   dta_shared_rd_budget=args.dta_shared_rd_budget,
                                   dta_rd_budget_floor=args.dta_rd_budget_floor,
                                   dta_rd_budget_epoch_ns=args.dta_rd_budget_epoch_ns,
                                   tx_no_write_ack=args.no_write_ack,
                                   tx_m2func_mode=args.tx_m2func_mode,
                                   nic_push_rx_enable=args.nic_push_rx_enable,
                                   **_tbu_kwargs, **_dta_flex_kwargs)
                    # By default the IOCache runs at the system clock
                test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges,
                                           is_iocache = True,
                                           ddio_disabled = args.ddio_disabled,
                                           assoc = 16, tag_latency = 2 + _iocache_iommu_cycles, iommu_rt_per_packet_latency = _iocache_iommu_pp_cycles, iommu_rt_granularity_bytes = _iommu_eff_gran, **_tbu_kwargs,
                                           data_latency = 2, response_latency = 2,
                                           write_buffers = 64,
                                           enable_dta=args.enable_dta,
                                           dta=test_sys.dta, clk_domain=test_sys.iocache_clk_domain,
                                           dta_rx_job_addr = _dta_rx_job_addr,
                                           dta_tx_job_addr = _dta_tx_job_addr,
                                           dta_m2func_range = args.dta_m2func_range,
                                           is_multiport = args.iocache_multiport,
                                           mem_side_ports_connection_count = args.iocache_mem_side_ports_connection_count,
                                           job_ports_connection_count = args.dta_job_ports_connection_count,
                                           nic_push_rx_enable=args.nic_push_rx_enable)
                if args.iocache_multiport:
                    for i in range(0, args.dta_job_ports_connection_count):
                        test_sys.iocache.job_ports[i] = test_sys.tol3bus.mem_side_ports
                else:
                    test_sys.iocache.job_port = test_sys.tol3bus.mem_side_ports
                test_sys.iocache.io_side_port = test_sys.iobus.cpu_side_ports
                if args.nic_push_rx_enable:
                    test_sys.iocache.nic_rx_push_port = test_sys.iobus.mem_side_ports
            else:
                test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges,
                                        is_iocache = True,
                                        ddio_disabled = args.ddio_disabled,
                                        assoc = 16, tag_latency = 2 + _iocache_iommu_cycles, iommu_rt_per_packet_latency = _iocache_iommu_pp_cycles, iommu_rt_granularity_bytes = _iommu_eff_gran, **_tbu_kwargs,
                                        data_latency = 2, response_latency = 2,
                                        write_buffers = 64,
                                        dta_m2func_range = args.dta_m2func_range,
                                        enable_dta=args.enable_dta,
                                        is_multiport = args.iocache_multiport,
                                        mem_side_ports_connection_count = args.iocache_mem_side_ports_connection_count,
                                        job_ports_connection_count = args.dta_job_ports_connection_count)

                test_sys.iocache.cpu_side = test_sys.iobus.master

            if args.iocache_multiport:
                for i in range(0, args.iocache_mem_side_ports_connection_count):
                    test_sys.iocache.mem_side_ports[i] = test_sys.membus.slave
            else:
                test_sys.iocache.mem_side = test_sys.membus.slave

            #     # By default the IOCache runs at the system clock
            #     test_sys.iocache = IOCache(addr_ranges = test_sys.mem_ranges,
            #                                 is_iocache = True,
            #                                 ddio_disabled = args.ddio_disabled,
            #                                 size = args.iocache_size,
            #                                 assoc = args.iocache_assoc, tag_latency = 2,
            #                                 data_latency = 2, response_latency = 2,
            #                                 write_buffers = 64,
            #                                 enable_dta=args.enable_dta)

            # test_sys.iocache.cpu_side = test_sys.iobus.master
            # test_sys.iocache.mem_side = test_sys.membus.slave
        elif not args.external_memory_system:
            test_sys.iobridge = Bridge(delay='50ns', ranges = test_sys.mem_ranges)
            test_sys.iobridge.slave = test_sys.iobus.master
            test_sys.iobridge.master = test_sys.membus.slave

        # Sanity check
        if args.simpoint_profile:
            if not ObjectList.is_noncaching_cpu(TestCPUClass):
                fatal("SimPoint generation should be done with atomic cpu")
            if np > 1:
                fatal("SimPoint generation not supported with more than one CPUs")

        for i in range(np):
            if args.simpoint_profile:
                test_sys.cpu[i].addSimPointProbe(args.simpoint_interval)
            if args.checker:
                test_sys.cpu[i].addCheckerCpu()
            if not ObjectList.is_kvm_cpu(TestCPUClass):
                if args.bp_type:
                    bpClass = ObjectList.bp_list.get(args.bp_type)
                    test_sys.cpu[i].branchPred = bpClass()
                if args.indirect_bp_type:
                    IndirectBPClass = ObjectList.indirect_bp_list.get(
                        args.indirect_bp_type)
                    test_sys.cpu[i].branchPred.indirectBranchPred = \
                        IndirectBPClass()
            test_sys.cpu[i].createThreads()

        # If elastic tracing is enabled when not restoring from checkpoint and
        # when not fast forwarding using the atomic cpu, then check that the
        # TestCPUClass is DerivO3CPU or inherits from DerivO3CPU. If the check
        # passes then attach the elastic trace probe.
        # If restoring from checkpoint or fast forwarding, the code that does this for
        # FutureCPUClass is in the Simulation module. If the check passes then the
        # elastic trace probe is attached to the switch CPUs.
        if args.elastic_trace_en and args.checkpoint_restore == None and \
            not args.fast_forward:
            CpuConfig.config_etrace(TestCPUClass, test_sys.cpu, args)

        #CacheConfig.config_cache(args, test_sys)

        MemConfig.config_mem(args, test_sys)

    if ObjectList.is_kvm_cpu(TestCPUClass) or \
        ObjectList.is_kvm_cpu(FutureClass):
        # Assign KVM CPUs to their own event queues / threads. This
        # has to be done after creating caches and other child objects
        # since these mustn't inherit the CPU event queue.
        for i,cpu in enumerate(test_sys.cpu):
            # Child objects usually inherit the parent's event
            # queue. Override that and use the same event queue for
            # all devices.
            for obj in cpu.descendants():
                obj.eventq_index = 0
            cpu.eventq_index = i + 1
        test_sys.kvm_vm = KvmVM()

    return test_sys

def build_drive_system(np):
    # driver system CPU is always simple, so is the memory
    # Note this is an assignment of a class, not an instance.
    DriveCPUClass = AtomicSimpleCPU
    drive_mem_mode = 'atomic'
    DriveMemClass = SimpleMemory

    cmdline = cmd_line_template()
    if buildEnv['TARGET_ISA'] == 'mips':
        drive_sys = makeLinuxMipsSystem(drive_mem_mode, bm[1], cmdline=cmdline)
    elif buildEnv['TARGET_ISA'] == 'sparc':
        drive_sys = makeSparcSystem(drive_mem_mode, bm[1], cmdline=cmdline)
    elif buildEnv['TARGET_ISA'] == 'x86':
        drive_sys = makeLinuxX86System(drive_mem_mode, np, bm[1],
                                       cmdline=cmdline)
    elif buildEnv['TARGET_ISA'] == 'arm':
        drive_sys = makeArmSystem(drive_mem_mode, args.machine_type, np,
                                  bm[1], args.dtb_filename, cmdline=cmdline, bootloader=args.bootloader)

    # Create a top-level voltage domain
    drive_sys.voltage_domain = VoltageDomain(voltage = args.sys_voltage)

    # Create a source clock for the system and set the clock period
    drive_sys.clk_domain = SrcClockDomain(clock =  args.sys_clock,
            voltage_domain = drive_sys.voltage_domain)

    # Create a CPU voltage domain
    drive_sys.cpu_voltage_domain = VoltageDomain()

    # Create a source clock for the CPUs and set the clock period
    drive_sys.cpu_clk_domain = SrcClockDomain(clock = args.cpu_clock,
                                              voltage_domain =
                                              drive_sys.cpu_voltage_domain)

    drive_sys.cpu = DriveCPUClass(clk_domain=drive_sys.cpu_clk_domain,
                                  cpu_id=0)
    drive_sys.cpu.createThreads()
    drive_sys.cpu.createInterruptController()
    drive_sys.cpu.connectAllPorts(drive_sys.membus)
    if args.kernel is not None:
        drive_sys.workload.object_file = binary(args.kernel)

    if ObjectList.is_kvm_cpu(DriveCPUClass):
        drive_sys.kvm_vm = KvmVM()

    drive_sys.iobridge = Bridge(delay='50ns',
                                ranges = drive_sys.mem_ranges)
    drive_sys.iobridge.slave = drive_sys.iobus.master
    drive_sys.iobridge.master = drive_sys.membus.slave

    # Create the appropriate memory controllers and connect them to the
    # memory bus
    drive_sys.mem_ctrls = [DriveMemClass(range = r)
                           for r in drive_sys.mem_ranges]
    for i in range(len(drive_sys.mem_ctrls)):
        drive_sys.mem_ctrls[i].port = drive_sys.membus.master

    drive_sys.init_param = args.init_param

    return drive_sys

# Add args
parser = argparse.ArgumentParser()
Options.addCommonOptions(parser)
Options.addFSOptions(parser)

# Add the ruby specific and protocol specific args
if '--ruby' in sys.argv:
    Ruby.define_options(parser)

args = parser.parse_args()

# Defaults that depend on the NIC: NTX (--enable-dta) or ring buffer.
if args.num_desc_dma_engines is None:
    args.num_desc_dma_engines = 1 if args.enable_dta else 16
if args.enable_flit_packing is None:
    args.enable_flit_packing = args.enable_dta
if args.dta_job_ports_connection_count is None:
    args.dta_job_ports_connection_count = 2 if args.enable_dta else 1

# --- --tbu-model AUTO resolution ----------------------------------------------
# --tbu-model is tri-state: None = AUTO (flag absent), True = forced ON
# (--tbu-model), False = forced OFF (--no-tbu-model). AUTO resolves to ON with
# the Options.py defaults (1GB page, 2GHz TBU clock anchor, 22us warmup,
# pipelined hits), EXCEPT when:
#   (a) --iommu-rt-latency-ns or --iommu-rt-latency-per-packet-ns was passed
#       EXPLICITLY (any value, incl. 0), or --iommu-rt-granularity-bytes > 0
#       (combine it with an explicit --tbu-model for a custom TBU window), or
#   (b) this is the DPDK-setup / checkpoint-taking step (--is-dpdk-setup-step),
#       OR a PURE atomic-mode run (AtomicSimpleCPU with no switch-target CPU,
#       i.e. a checkpoint-taking run; the TBU charge sites live exclusively on
#       the timing path anyway): checkpoints carry no TBU state.
#       NOTE a -r N measure run also STARTS atomic (--restore-with-cpu default)
#       but has a FutureClass switch target -> it stays TBU-ON; see the
#       _pure_atomic definition below.
# The two IOMMU latency flags use a None default purely to detect "explicitly
# passed"; normalize them back to 0.0 here.
# This must run BEFORE build_test_system() (first args.tbu_model consumer) but
# AFTER setCPUClass (test_mem_mode is the atomic-run signal).
_legacy_iommu_explicit = (args.iommu_rt_latency_ns is not None
                          or args.iommu_rt_latency_per_packet_ns is not None
                          or args.iommu_rt_granularity_bytes > 0)
if args.iommu_rt_latency_ns is None:
    args.iommu_rt_latency_ns = 0.0
if args.iommu_rt_latency_per_packet_ns is None:
    args.iommu_rt_latency_per_packet_ns = 0.0

# system under test can be any CPU
(TestCPUClass, test_mem_mode, FutureClass) = Simulation.setCPUClass(args)

# Default of the AUTO case: True = runs without --tbu-model / --no-tbu-model
# get the TBU model, False = they run without it. An explicit --tbu-model /
# --no-tbu-model on the command line always wins.
_TBU_AUTO_DEFAULT_ON = True

# PURE atomic run = atomic mem mode AND no future (switch-target) CPU class.
# A measure run restoring with -r N + --cpu-type=O3 starts atomic (the default
# --restore-with-cpu is AtomicSimpleCPU) and then switches to O3/timing, so it
# has FutureClass set and MUST get TBU-ON; only checkpoint-taking / plain
# atomic boots (FutureClass None) auto-disable.
_pure_atomic = (test_mem_mode == 'atomic' and FutureClass is None)
if args.tbu_model is None:
    args.tbu_model = (_TBU_AUTO_DEFAULT_ON
                      and not (_legacy_iommu_explicit or args.is_dpdk_setup_step
                               or _pure_atomic))

# Match the memories with the CPUs, based on the options for the test system
TestMemClass = Simulation.setMemClass(args)

if args.benchmark:
    try:
        bm = Benchmarks[args.benchmark]
    except KeyError:
        print("Error benchmark %s has not been defined." % args.benchmark)
        print("Valid benchmarks are: %s" % DefinedBenchmarks)
        sys.exit(1)
else:
    if args.dual:
        bm = [SysConfig(disks=args.disk_image, rootdev=args.root_device,
                        mem=args.mem_size, os_type=args.os_type),
              SysConfig(disks=args.disk_image, rootdev=args.root_device,
                        mem=args.mem_size, os_type=args.os_type)]
    else:
        bm = [SysConfig(disks=args.disk_image, rootdev=args.root_device,
                        mem=args.mem_size, os_type=args.os_type)]

np = args.num_cpus

test_sys = build_test_system(np)

if len(bm) == 2:
    drive_sys = build_drive_system(np)
    root = makeDualRoot(True, test_sys, drive_sys, args.etherdump)
elif len(bm) == 1 and args.dist:
    # This system is part of a dist-gem5 simulation
    root = makeDistRoot(test_sys,
                        args.dist_rank,
                        args.dist_size,
                        args.dist_server_name,
                        args.dist_server_port,
                        args.dist_sync_repeat,
                        args.dist_sync_start,
                        args.ethernet_linkspeed,
                        args.ethernet_linkdelay,
                        args.etherdump,
                        args.num_cpus);      # SHIN. Easy loadgen on/off
elif len(bm) == 1:
    root = Root(full_system=True, system=test_sys)
else:
    print("Error I don't know how to create more than 2 systems.")
    sys.exit(1)

if ObjectList.is_kvm_cpu(TestCPUClass) or \
    ObjectList.is_kvm_cpu(FutureClass):
    # Required for running kvm on multiple host cores.
    # Uses gem5's parallel event queue feature
    # Note: The simulator is quite picky about this number!
    root.sim_quantum = int(1e9) # 1 ms

if args.timesync:
    root.time_sync_enable = True

if args.packet_blockio_init:
    root.packet_blockio_init = True

if args.prefetch_drop_if_cached:
    root.prefetch_drop_if_cached = True

if args.frame_capture:
    VncServer.frame_capture = True

if buildEnv['TARGET_ISA'] == "arm" and not args.bare_metal \
        and not args.dtb_filename:
    if args.machine_type not in ["VExpress_GEM5",
                                    "VExpress_GEM5_V1",
                                    "VExpress_GEM5_V2",
                                    "VExpress_GEM5_Foundation"]:
        warn("Can only correctly generate a dtb for VExpress_GEM5_* " \
             "platforms, unless custom hardware models have been equipped "\
             "with generation functionality.")

    # Generate a Device Tree
    for sysname in ('system', 'testsys', 'drivesys'):
        if hasattr(root, sysname):
            sys = getattr(root, sysname)
            sys.workload.dtb_filename = \
                os.path.join(m5.options.outdir, '%s.dtb' % sysname)
            sys.generateDtb(sys.workload.dtb_filename)

Simulation.setWorkCountOptions(test_sys, args)
Simulation.run(args, root, test_sys, FutureClass)
