/*
 * Copyright (c) 2012-2013, 2018-2019 ARM Limited
 * All rights reserved.
 *
 * The license below extends only to copyright in the software and shall
 * not be construed as granting a license to any other intellectual
 * property including but not limited to intellectual property relating
 * to a hardware implementation of the functionality of the software
 * licensed hereunder.  You may use the software subject to the license
 * terms below provided that you ensure that this notice is replicated
 * unmodified and in its entirety in all distributions of the software,
 * modified or unmodified, in source code or in binary form.
 *
 * Copyright (c) 2003-2005 The Regents of The University of Michigan
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met: redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer;
 * redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution;
 * neither the name of the copyright holders nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/**
 * @file
 * Definition of BaseCache functions.
 */

#include "mem/cache/base.hh"

#include "base/compiler.hh"
#include "base/logging.hh"
#include "debug/Cache.hh"
#include "debug/CacheComp.hh"
#include "debug/CachePort.hh"
#include "debug/CacheRepl.hh"
#include "debug/CacheVerbose.hh"
#include "debug/HWPrefetch.hh"
#include "debug/Cache.hh"
#include "mem/cache/compressors/base.hh"
#include "mem/cache/dta_tbu_model.hh" // SMMU TBU/TCU translation model
#include "mem/cache/mshr.hh"
#include "mem/cache/prefetch/base.hh"
#include "mem/cache/queue_entry.hh"
#include "mem/cache/tags/compressed_tags.hh"
#include "mem/cache/tags/super_blk.hh"
#include "params/BaseCache.hh"
#include "params/WriteAllocator.hh"
#include "params/DTA.hh"
#include "sim/cur_tick.hh"
#include "sim/load_gen_start.hh"


#include "arch/arm/mmu.hh"

// SHIN. debug IDIO
#include "debug/AdaptiveDdioOtf.hh"
#include "debug/AdaptiveDdioCache.hh"
#include "base.hh"
#include "base/ntx_log.hh"

#define printf(...) ::gem5::ntxLogPrintf(__VA_ARGS__)

// DTA RX/TX contiguous buffer
#define DTA_CONTIGUOUS_BUFFER 0 // 0: no contiguous buffer, 1: contiguous buffer
#define DTA_NO_METADATA 0 // 0: metadata in contiguous buffer mode, 1: no metadata in contiguous buffer mode
#define DTA_PKTLEN_BUFFER 1 // 0: no pktlen buffer, 1: pktlen buffer - used when NO_METADATA is 1
#define DTA_TX_WHOLE_DATA_M2FUNC 0 // 0: Host send only first 64B through M2func, 1: Host sends whole data through M2func

#define DTA_TX_FLOW_CONTROL 1 // 0: no flow control, 1: flow control - used for TX requests to NIC

// DTA TX writes can be made POSTED (fire-and-forget, no CXL.mem write-ack) at
// runtime via the --no-write-ack CLI flag (DTA param tx_no_write_ack -> DTA::txNoWriteAck).
// The TX completion (TXCompleteMap/n_sent) is set at worker push time, NOT on the ack, so
// dropping the ack does not stall TX; it frees the shared iobus respLayer of the write-ack
// traffic. With it on, the NIC deletes the packet during the send (recvTimingReq), so the
// sender must not dereference pkt afterward, and the numCXLWRSent flow control is bypassed
// for writes (see DTA::sendRequestToNIC).

namespace gem5
{

BaseCache::CacheResponsePort::CacheResponsePort(const std::string &_name,
                                          BaseCache *_cache,
                                          const std::string &_label)
    : QueuedResponsePort(_name, _cache, queue),
      queue(*_cache, *this, true, _label),
      blocked(false), mustSendRetry(false),
      sendRetryEvent([this]{ processSendRetry(); }, _name)
{
}

BaseCache::BaseCache(const BaseCacheParams &p, unsigned blk_size)
    : ClockedObject(p),
      mlc_idx(p.mlc_idx), isMLC(p.is_mlc), isIOCache(p.is_iocache), send_header_only(p.send_header_only), 
      enableDTA(p.enable_dta), // TODO - JM
      DTARXJobAddr(p.dta_rx_job_addr), // TODO - JM
      DTATXJobAddr(p.dta_tx_job_addr), // TODO - JM
      DTARange(p.dta_m2func_range), // TODO - JM
      dta(p.dta),
      cpuSidePort (p.name + ".cpu_side_port", this, "CpuSidePort"),
      memSidePort(p.name + ".mem_side_port", this, "MemSidePort"),
      mshrQueue("MSHRs", p.mshrs, 0, p.demand_mshr_reserve, p.name),
      writeBuffer("write buffer", p.write_buffers, p.mshrs, p.name),
      tags(p.tags),
      compressor(p.compressor),
      prefetcher(p.prefetcher),
      writeAllocator(p.write_allocator),
      writebackClean(p.writeback_clean),
      tempBlockWriteback(nullptr),
      writebackTempBlockAtomicEvent([this]{ writebackTempBlockAtomic(); },
                                    name(), false,
                                    EventBase::Delayed_Writeback_Pri),
      blkSize(blk_size),
      lookupLatency(p.tag_latency),
      iommuRtPerPacketLatency(p.iommu_rt_per_packet_latency),
      iommuRtGranularityBytes(p.iommu_rt_granularity_bytes),
      dataLatency(p.data_latency),
      forwardLatency(p.tag_latency),
      fillLatency(p.data_latency),
      responseLatency(p.response_latency),
      sequentialAccess(p.sequential_access),
      numTarget(p.tgts_per_mshr),
      forwardSnoops(true),
      clusivity(p.clusivity),
      isReadOnly(p.is_read_only),
      replaceExpansions(p.replace_expansions),
      moveContractions(p.move_contractions),
      blocked(0),
      order(0),
      noTargetMSHR(nullptr),
      missCount(p.max_miss_count),
      addrRanges(p.addr_ranges.begin(), p.addr_ranges.end()),
      system(p.system),
      stats(*this),
      ddioEnabled(p.ddio_enabled), ddioDisabled(p.ddio_disabled),
      ddioWayPart(p.ddio_way_part),
      isLLC(p.is_llc), mlc_ddio(p.mlc_ddio), isMultiPort(p.is_multiport),
      iocacheDistributeReq(p.iocache_distribute_req),
      nextDistributePortIdx(0), currentSendPortIdx(0)
{
    // the MSHR queue has no reserve entries as we check the MSHR
    // queue on every single allocation, whereas the write queue has
    // as many reserve entries as we have MSHRs, since every MSHR may
    // eventually require a writeback, and we do not check the write
    // buffer before committing to an MSHR

    // forward snoops is overridden in init() once we can query
    // whether the connected requestor is actually snooping or not

    tempBlock = new TempCacheBlk(blkSize);

    tags->tagsInit();
    if (prefetcher)
        prefetcher->setCache(this);

    fatal_if(compressor && !dynamic_cast<CompressedTags*>(tags),
        "The tags of compressed cache %s must derive from CompressedTags",
        name());
    warn_if(!compressor && dynamic_cast<CompressedTags*>(tags),
        "Compressed cache %s does not have a compression algorithm", name());
    if (compressor)
        compressor->setCache(this);

    // Construct the SMMU TBU/TCU translation model (RB consumer side) only when the
    // TBU model is enabled; otherwise no object is created and no SMMUv3 stats are
    // registered.
    if (p.tbu_model) {
        DTATBUModelParams tp;
        tp.enable           = true;
        tp.utlbEntries      = p.tbu_utlb_entries;
        tp.mtlbEntries      = p.tbu_mtlb_entries;
        tp.mtlbAssoc        = p.tbu_mtlb_assoc;
        tp.pageSizeBytes    = p.tbu_page_size_bytes;
        tp.utlbHitNs        = p.tbu_utlb_hit_ns;
        tp.mtlbHitNs        = p.tbu_mtlb_hit_ns;
        tp.hitPipelined     = p.tbu_hit_pipelined;
        tp.lookupGhz        = p.tbu_lookup_ghz;
        tp.walkers          = p.tcu_walkers;
        tp.tmemNs           = p.tcu_tmem_ns;
        tp.tcuHopNs         = p.tcu_hop_ns;
        tp.xlateSlots       = p.tbu_xlate_slots;
        tp.walkcacheEntries = p.tcu_walkcache_entries;
        tp.fixedWalkNs      = p.tcu_fixed_walk_ns;
        tp.warmupNs         = p.tbu_warmup_ns;
        tp.disableMerge     = p.tcu_disable_merge;
        tbuModel = new DTATBUModel(tp, this, "tbu");
        tbuUpstreamWait = p.tbu_upstream_wait;
    }

    if (isLLC && enableDTA) {
        assert(isMultiPort);
    }
    
    if (isLLC && isMultiPort) {
        for (int i = 0; i < p.cpu_side_ports_connection_count; ++i) {
            std::string portName = csprintf("%s.cpu_side_port[%d]", name(), i);
            cpuSidePortList.emplace_back(new CpuSidePort(
                portName, this, "CpuSidePort", i));

        }
        // JM. split the address ranges for each port - split evenly
        int num_ports = cpuSidePortList.size();
        int num_ranges = addrRanges.size();
        if (num_ranges == 1) {
            // split the existing addrRange into num_ports
            AddrRange range = *addrRanges.begin();
            Addr start = range.start();
            Addr end = range.end();
            Addr size = range.size();
            Addr port_size = size / num_ports;
            Addr accum_size = 0;
            
            // JM - if enable DTA, we have to delete the range of DTARXJobAddr, DTATXJobAddr from the addrRanges
            if (enableDTA) {
                Addr dta_rx_end = DTARXJobAddr + DTARange;
                Addr dta_tx_end = DTATXJobAddr + DTARange;
                AddrRange dta_rx_range(DTARXJobAddr, dta_rx_end);
                AddrRange dta_tx_range(DTATXJobAddr, dta_tx_end);

                // Extract the range of DTARXJobAddr, DTATXJobAddr from the addrRanges
                AddrRangeList adjusted_ranges;
                assert(DTARXJobAddr < DTATXJobAddr);
                if (start < DTARXJobAddr) {
                    AddrRange adjusted_range(start, DTARXJobAddr);
                    adjusted_ranges.push_back(adjusted_range);
                }
                if (DTARXJobAddr < DTATXJobAddr) {
                    AddrRange adjusted_range(dta_rx_end, DTATXJobAddr);
                    adjusted_ranges.push_back(adjusted_range);
                }
                if (end > dta_tx_end) {
                    AddrRange adjusted_range(dta_tx_end, end);
                    adjusted_ranges.push_back(adjusted_range);
                }

                // Split the adjusted ranges
                Addr adjusted_size = 0;
                for (const auto& r : adjusted_ranges) {
                    adjusted_size += r.size();
                }

                port_size = adjusted_size / num_ports;

                for (int i = 0; i < num_ports - 1; i++) {
                    AddrRangeList new_ranges;
                    Addr remaining = port_size;
                    while (!adjusted_ranges.empty() && remaining > 0) {
                        AddrRange &current = adjusted_ranges.front();
                        Addr current_size = current.size();
                        if (current_size > remaining) {
                            // Split the current range
                            AddrRange new_range(current.start(), current.start() + remaining);
                            new_ranges.push_back(new_range);
                            current = AddrRange(current.start() + remaining, current.end());
                            remaining = 0;
                        } else {
                            new_ranges.push_back(current);
                            adjusted_ranges.pop_front();
                            remaining -= current_size;
                        }
                    }

                    printf("L3 cpu_side_port %d: ", i);
                    for (const auto& r : new_ranges) {
                        printf("%s ", r.to_string().c_str());
                    }
                    printf("\n");
                    addrRangesList.push_back(new_ranges);
                }
                // The last port - combine the remaining ranges
                AddrRangeList new_ranges;
                for (const auto& r : adjusted_ranges) {
                    new_ranges.push_back(r);
                }
                assert(new_ranges.size() > 0);
                printf("L3 cpu_side_port %d: ", num_ports - 1);
                for (const auto& r : new_ranges) {
                    printf("%s ", r.to_string().c_str());
                }
                printf("\n");
                addrRangesList.push_back(new_ranges);
                assert(addrRangesList.size() == num_ports);
            } else {
                for (int i = 0; i < num_ports - 1; i++) {
                    AddrRange new_range(start + accum_size, start + accum_size + port_size);
                    AddrRangeList new_ranges;
                    new_ranges.push_back(new_range);
                    accum_size += port_size;
                    printf("L3 cpu_side_port %d: %s\n", i, new_range.to_string().c_str());
                    addrRangesList.push_back(new_ranges);
                }
                AddrRange new_range(start + accum_size, end);
                AddrRangeList new_ranges;
                new_ranges.push_back(new_range);
                printf("L3 cpu_side_port %d: %s\n", num_ports - 1, new_range.to_string().c_str());
                addrRangesList.push_back(new_ranges);
                assert(addrRangesList.size() == num_ports);
            }
        } else {
            panic("L3 cache %s does not support multiple address ranges\n", name());
        }
    }

    if (isIOCache && isMultiPort) {
        for (int i = 0; i < p.mem_side_ports_connection_count; ++i) {
            std::string portName = csprintf("%s.mem_side_port[%d]", name(), i);
            memSidePortList.emplace_back(new MemSidePort(
                portName, this, "MemSidePort", i));
        }
        if (iocacheDistributeReq) {
            portWaitingOnRetry.resize(p.mem_side_ports_connection_count, false);
            printf("IOCache %s: distribute mode enabled with %d ports\n",
                   name(), p.mem_side_ports_connection_count);
        }
    }
    
    if (isIOCache && enableDTA) {
        if (isMultiPort) {
            // Make JobPort
            // Have to split the job port address ranges
            Addr jobPortRXAddrStart = p.dta_rx_job_addr;
            Addr jobPortTXAddrStart = p.dta_tx_job_addr;
            Addr jobPortRange = p.dta_m2func_range;
            Addr jobRangePerPort = jobPortRange / p.job_ports_connection_count;
            if (jobRangePerPort < 640) {
                fatal("IOCache %s: JobPort range per port is too small (%llu), must be at least 640 bytes\n",
                      name(), jobRangePerPort);
            }
            printf("IOCache %s: JobPort range per port is %llu bytes\n",
                   name().c_str(), jobRangePerPort);
            for (int i = 0; i < p.job_ports_connection_count; ++i) {
                std::string portName = csprintf("%s.job_ports[%d]", name(), i);
                Addr jobPortRXAddr = jobPortRXAddrStart + i * jobRangePerPort;
                Addr jobPortTXAddr = jobPortTXAddrStart + i * jobRangePerPort;
                jobPortList.emplace_back(new JobPort(
                    portName, this, "JobPort", jobPortRXAddr, jobPortTXAddr, jobRangePerPort, i
                ));
                AddrRangeList jobPortRangeList;
                jobPortRangeList.push_back(AddrRange(jobPortRXAddr, jobPortRXAddr + jobRangePerPort));
                jobPortRangeList.push_back(AddrRange(jobPortTXAddr, jobPortTXAddr + jobRangePerPort));
                jobPortMap[i] = jobPortRangeList;
                printf("IOCache %s: JobPort %d RX addr: 0x%llx, TX addr: 0x%llx\n",
                       name().c_str(), i, jobPortRXAddr, jobPortTXAddr);
            }
            printf("IOCache jobPortMap:\n");
            for (const auto& p : jobPortMap) {
                printf("JobPort %d: ", p.first);
                for (const auto& r : p.second) {
                    printf("%s ", r.to_string().c_str());
                }
                printf("\n");
            }

        } else {
            jobPort = new JobPort(p.name + ".job_port", this, "JobPort", p.dta_rx_job_addr, p.dta_tx_job_addr, p.dta_m2func_range, 0);
        }
        ioSidePort = new IoSidePort(p.name + ".io_side_port", this, "IoSidePort");
        assert(dta != NULL);
        dta->setIOCache(this);
        printf("IOCache %s is enabled with DTA\n", name().c_str());

        // NIC Push RX port (only on IOCache when push mode enabled)
        nicPushRxEnable = p.nic_push_rx_enable;
        nicPushRxCtrlAddr = p.dta_push_rx_ctrl_addr;
        nicPushRxDataAddr = p.dta_push_rx_data_addr;
        nicPushRxRangePerQueue = p.dta_push_rx_range_per_queue;
        if (nicPushRxEnable) {
            uint32_t nq = (uint32_t)dta->getNumDTAQueues();
            nicRxPushPort = new NicRxPushPort(
                p.name + ".nic_rx_push_port", this, "NicRxPushPort",
                nicPushRxCtrlAddr, nicPushRxDataAddr, nicPushRxRangePerQueue, nq);
            printf("IOCache %s: NIC Push RX port enabled (numQueues=%u)\n",
                   name().c_str(), nq);
        }
    } else {
        jobPort = nullptr;
        ioSidePort = nullptr;
        assert(dta == NULL);
        printf("IOCache %s is not enabled with DTA\n", name().c_str());
    }
}

BaseCache::~BaseCache()
{
    delete tempBlock;
}

void
BaseCache::CacheResponsePort::setBlocked()
{
    assert(!blocked);
    DPRINTF(CachePort, "Port is blocking new requests\n");
    blocked = true;
    // if we already scheduled a retry in this cycle, but it has not yet
    // happened, cancel it
    if (sendRetryEvent.scheduled()) {
        owner.deschedule(sendRetryEvent);
        DPRINTF(CachePort, "Port descheduled retry\n");
        mustSendRetry = true;
    }
}

void
BaseCache::CacheResponsePort::clearBlocked()
{
    assert(blocked);
    DPRINTF(CachePort, "Port is accepting new requests\n");
    blocked = false;
    if (mustSendRetry) {
        // @TODO: need to find a better time (next cycle?)
        owner.schedule(sendRetryEvent, curTick() + 1);
    }
}

void
BaseCache::CacheResponsePort::processSendRetry()
{
    DPRINTF(CachePort, "Port is sending retry\n");

    // reset the flag and call retry
    mustSendRetry = false;
    sendRetryReq();
}

Addr
BaseCache::regenerateBlkAddr(CacheBlk* blk)
{
    if (blk != tempBlock) {
        return tags->regenerateBlkAddr(blk);
    } else {
        return tempBlock->getAddr();
    }
}

void
BaseCache::init()
{
    if (isLLC && isMultiPort) {
        bool fullyConnected = true;
        for (const auto& cpu_port : cpuSidePortList) {
            if (!cpu_port->isConnected()) {
                fullyConnected = false;
                break;
            }
        }
        fullyConnected = fullyConnected && memSidePort.isConnected();
        if (!fullyConnected) {
            fatal("Not all CPU-side ports are connected to cache %s\n", name());
        }
        for (const auto& cpu_port : cpuSidePortList) {
            cpu_port->sendRangeChange();
            forwardSnoops = forwardSnoops || cpu_port->isSnooping();
        }
    } else if (isIOCache) {
        if (enableDTA) {
            if (!ioSidePort->isConnected()) {
                fatal("DTA %s is not connected to IOBus (NIC)\n", name());
            }
            if (isMultiPort) {
                for (const auto& job_port : jobPortList) {
                    if (!job_port->isConnected()) {
                        fatal("DTA %s is not connected to JobPort %s\n", name(), job_port->name());
                    }
                    job_port->sendRangeChange();
                }
                for (const auto& mem_port : memSidePortList) {
                    if (!mem_port->isConnected()) {
                        fatal("DTA %s is not connected to Memory port %s\n", name(), mem_port->name());
                    }
                }
            } else {
                if (!jobPort->isConnected()) {
                    fatal("DTA %s is not connected to Host\n", name());
                }
                if (!memSidePort.isConnected()) {
                    fatal("DTA %s is not connected to Memory\n", name());
                }
                jobPort->sendRangeChange();
            }
            // NIC Push RX: tell IOXBar about our ctrl + data address ranges so
            // its findPort()/gotAllAddrRanges check passes.
            if (nicPushRxEnable) {
                if (!nicRxPushPort) {
                    fatal("IOCache %s: nic_push_rx_enable=true but nicRxPushPort not constructed\n", name());
                }
                if (!nicRxPushPort->isConnected()) {
                    fatal("IOCache %s: nic_rx_push_port is not connected (wire it to iobus.mem_side_ports)\n", name());
                }
                nicRxPushPort->sendRangeChange();
            }
            forwardSnoops = false; // IOCache does not forward snoops from memSidePort to the JobPort (Same L3XBar connected to both)
        } else {
            if (isMultiPort) {
                for (const auto& mem_port : memSidePortList) {
                    if (!mem_port->isConnected()) {
                        fatal("Cache %s is not connected to Memory port %s\n", name(), mem_port->name());
                    }
                }
            } else {
                if (!memSidePort.isConnected()) {
                    fatal("Cache %s is not connected to Memory port\n", name());
                }
            }
            // CPU port is not multi
            if (!cpuSidePort.isConnected()) {
                fatal("Cache %s is not connected to CPU port\n", name());
            }
            cpuSidePort.sendRangeChange();
            forwardSnoops = cpuSidePort.isSnooping();
        }
    } else {
        if (!cpuSidePort.isConnected() || !memSidePort.isConnected())
            fatal("Cache ports on %s are not connected\n", name());
        cpuSidePort.sendRangeChange();
        forwardSnoops = cpuSidePort.isSnooping();
    }
}

Port &
BaseCache::getPort(const std::string &if_name, PortID idx)
{
    if (if_name == "mem_side") {
        if (isIOCache && isMultiPort) {
            if (idx < memSidePortList.size()) {
                return *memSidePortList[idx];
            } else {
                panic("IOCache %s does not have a Memory-side port with index %d\n",
                      name(), idx);
            }
        } else {
            return memSidePort;
        }
    } else if (if_name == "mem_side_ports") {
        if (isIOCache && isMultiPort) {
            if (idx < memSidePortList.size()) {
                return *memSidePortList[idx];
            } else {
                panic("IOCache %s does not have a Memory-side port with index %d\n",
                      name(), idx);
            }
        } else {
            return memSidePort;
        }
    } else if (if_name == "cpu_side") {
        if (isLLC && isMultiPort) {
            if (idx < cpuSidePortList.size()) {
                return *cpuSidePortList[idx];
            } else {
                panic("L3 cache %s does not have a CPU-side port with index %d\n",
                      name(), idx);
            }
        } else {
            return cpuSidePort;
        }
    }  else if (if_name == "cpu_side_ports") { 
        if (isLLC && isMultiPort) {
            if (idx < cpuSidePortList.size()) {
                return *cpuSidePortList[idx];
            } else {
                panic("L3 cache %s does not have a CPU-side port with index %d\n",
                      name(), idx);
            }
        } else {
            if (isIOCache && enableDTA) {
                panic("IOCache %s does not have a CPU-side port\n", name());
            } else {
                return cpuSidePort;
            }
        }
    } else if (if_name == "io_side_port") {
        return *ioSidePort;
    } else if (if_name == "nic_rx_push_port") {
        assert(isIOCache && enableDTA && nicPushRxEnable);
        assert(nicRxPushPort);
        return *nicRxPushPort;
    } else if (if_name == "job_port") {
        if (isIOCache && enableDTA && isMultiPort) {
            panic("IOCache %s with isMultiPort==true does not have a job_port. Use job_ports!\n", name());
        }
        return *jobPort;
    } else if (if_name == "job_ports") {
        assert(isIOCache && enableDTA);
        if (isMultiPort) {
            if (idx < jobPortList.size()) {
                return *jobPortList[idx];
            } else {
                panic("IOCache %s does not have a Job port with index %d\n",
                      name(), idx);
            }
        } else {
            panic("IOCache %s with isMultiPort==false does not have a job_ports. Use job_port!\n", name());
        }
    } 
    else {
        return ClockedObject::getPort(if_name, idx);
    }
}

bool
BaseCache::inRange(Addr addr) const
{
    for (const auto& r : addrRanges) {
        if (r.contains(addr)) {
            return true;
       }
    }
    return false;
}

void
BaseCache::handleTimingReqHit(PacketPtr pkt, CacheBlk *blk, Tick request_time, PortID cpu_side_port_id)
{
    if (pkt->needsResponse()) {
        // These delays should have been consumed by now
        assert(pkt->headerDelay == 0);
        assert(pkt->payloadDelay == 0);

        pkt->makeTimingResponse();

        // In this case we are considering request_time that takes
        // into account the delay of the xbar, if any, and just
        // lat, neglecting responseLatency, modelling hit latency
        // just as the value of lat overriden by access(), which calls
        // the calculateAccessLatency() function.
        if (isLLC && isMultiPort) {
            assert(cpu_side_port_id != InvalidPortID);
            assert(cpu_side_port_id < cpuSidePortList.size());
            cpuSidePortList[cpu_side_port_id]->schedTimingResp(pkt, request_time);
        } else if (isIOCache && pkt->isFromDTA()) {
            // This packet is from DTA, send it to DTA
            // Find the worker by using sender state
            assert(dta != nullptr);
            dta->recvTimingRespfromCache(pkt, request_time);
        } else {
            cpuSidePort.schedTimingResp(pkt, request_time);
        }
    } else {
        DPRINTF(Cache, "%s satisfied %s, no response needed\n", __func__,
                pkt->print());

        // queue the packet for deletion, as the sending cache is
        // still relying on it; if the block is found in access(),
        // CleanEvict and Writeback messages will be deleted
        // here as well
        pendingDelete.reset(pkt);
    }
}

void
BaseCache::handleTimingReqMiss(PacketPtr pkt, MSHR *mshr, CacheBlk *blk,
                               Tick forward_time, Tick request_time)
{
    if (writeAllocator && //writeAllocator is null in IOCache
        pkt && pkt->isWrite() && !pkt->req->isUncacheable()) {
        writeAllocator->updateMode(pkt->getAddr(), pkt->getSize(),
                                   pkt->getBlockAddr(blkSize));
    }

    if (mshr) {
        /// MSHR hit
        /// @note writebacks will be checked in getNextMSHR()
        /// for any conflicting requests to the same block

        //@todo remove hw_pf here

        // Coalesce unless it was a software prefetch (see above).
        if (pkt) {
            assert(!pkt->isWriteback());
            // CleanEvicts corresponding to blocks which have
            // outstanding requests in MSHRs are simply sunk here
            if (pkt->cmd == MemCmd::CleanEvict) {
                pendingDelete.reset(pkt);
            } else if (pkt->cmd == MemCmd::WriteClean) {
                // A WriteClean should never coalesce with any
                // outstanding cache maintenance requests.

                // We use forward_time here because there is an
                // uncached memory write, forwarded to WriteBuffer.
                allocateWriteBuffer(pkt, forward_time);
            } else {
                DPRINTF(Cache, "%s coalescing MSHR for %s\n", __func__,
                        pkt->print());

                assert(pkt->req->requestorId() < system->maxRequestors());
                stats.cmdStats(pkt).mshrHits[pkt->req->requestorId()]++;

                // We use forward_time here because it is the same
                // considering new targets. We have multiple
                // requests for the same address here. It
                // specifies the latency to allocate an internal
                // buffer and to schedule an event to the queued
                // port and also takes into account the additional
                // delay of the xbar.
                mshr->allocateTarget(pkt, forward_time, order++,
                                     allocOnFill(pkt->cmd));
                if (mshr->getNumTargets() == numTarget) {
                    noTargetMSHR = mshr;
                    setBlocked(Blocked_NoTargets);
                    // need to be careful with this... if this mshr isn't
                    // ready yet (i.e. time > curTick()), we don't want to
                    // move it ahead of mshrs that are ready
                    // mshrQueue.moveToFront(mshr);
                }
            }
        }
    } else {
        // no MSHR
        assert(pkt->req->requestorId() < system->maxRequestors());
        stats.cmdStats(pkt).mshrMisses[pkt->req->requestorId()]++;
        if (prefetcher && pkt->isDemand())
            prefetcher->incrDemandMhsrMisses();

        if (pkt->isEviction() || pkt->cmd == MemCmd::WriteClean) {
            // We use forward_time here because there is an
            // writeback or writeclean, forwarded to WriteBuffer.
            allocateWriteBuffer(pkt, forward_time);
        } else {
            if (blk && blk->isValid()) {
                // If we have a write miss to a valid block, we
                // need to mark the block non-readable.  Otherwise
                // if we allow reads while there's an outstanding
                // write miss, the read could return stale data
                // out of the cache block... a more aggressive
                // system could detect the overlap (if any) and
                // forward data out of the MSHRs, but we don't do
                // that yet.  Note that we do need to leave the
                // block valid so that it stays in the cache, in
                // case we get an upgrade response (and hence no
                // new data) when the write miss completes.
                // As long as CPUs do proper store/load forwarding
                // internally, and have a sufficiently weak memory
                // model, this is probably unnecessary, but at some
                // point it must have seemed like we needed it...
                assert((pkt->needsWritable() &&
                    !blk->isSet(CacheBlk::WritableBit)) ||
                    pkt->req->isCacheMaintenance());
                blk->clearCoherenceBits(CacheBlk::ReadableBit);
            }
            // Here we are using forward_time, modelling the latency of
            // a miss (outbound) just as forwardLatency, neglecting the
            // lookupLatency component.
            allocateMissBuffer(pkt, forward_time);
        }
    }
}

// tbuEffDelta (below): consult-or-memoize the TBU translation Delta (in cache cycles) for a
// marked RB request. DTATBUModel::consult mutates state exactly once per request;
// every later effForwardLatency / lat charge site of the SAME request re-reads the
// memoized value. The memo entry is released when the request is satisfied (a hit,
// end of recvTimingReq) or when its fill response completes (recvTimingResp).
// tbuPruneMemo: bound tbuDeltaMemo against paths that never reach an explicit erase
// (coalesced MSHR secondary targets, uncacheable-write early return). An entry whose
// RequestPtr use_count()==1 is held only by the memo -> the request has completed
// everywhere else and will never be consulted again, so it is safe to drop.
void
BaseCache::tbuPruneMemo() const
{
    for (auto it = tbuDeltaMemo.begin(); it != tbuDeltaMemo.end();) {
        if (it->first.use_count() <= 1)
            it = tbuDeltaMemo.erase(it);
        else
            ++it;
    }
}

Cycles
BaseCache::tbuEffDelta(PacketPtr pkt, bool mayConsult) const
{
    auto it = tbuDeltaMemo.find(pkt->req);
    if (it != tbuDeltaMemo.end())
        return it->second;
    // Memo miss on the response path (mayConsult=false): this request was never
    // charged on the request path -- e.g. a DTA-originated fill, whose packet
    // isFromDTA flag was lost in the downstream miss-packet copy. Do NOT consult
    // (producer-side contract) and do not create a memo entry.
    if (!mayConsult)
        return Cycles(0);
    // First observation of this request.
    //  - Marked (window-start) line: consult the model once -- may start a walk,
    //    occupy the lookup port / a walker, and fill the TLBs on completion.
    //  - Non-marked line: do NOT consult; only wait out an in-flight walk of its
    //    page (TBU hazarding). This releases the WHOLE granularity window at the
    //    walk-completion time, mirroring the NTX producer-side model where the
    //    worker issues the window only after the translation stall -- no line
    //    bypasses a pending translation (a marked-line-only charge would let the
    //    remaining G/64-1 lines sail through, favouring RB).
    const Tick deltaTicks = pkt->req->isIommuPacketMark()
        ? tbuModel->consult(pkt->req->getPaddr(), curTick())
        : tbuModel->hazardWait(pkt->req->getPaddr(), curTick());
    const Tick period = clockPeriod();
    // Round up to whole cache cycles so the round-trip is never dropped.
    const Cycles delta(period > 0 ? (deltaTicks + period - 1) / period : 0);
    if (tbuDeltaMemo.size() >= 8192)   // backstop against missed-erase paths
        tbuPruneMemo();
    tbuDeltaMemo[pkt->req] = delta;
    return delta;
}

// NTX producer-side per-worker TBU translation stall. Mirrors the charge-once /
// per-window contract of DTA::iommuStallCheck, but the per-window Delta is dynamic
// (uTLB/MTLB hit vs TCU walk from DTATBUModel::consult). The lookup window G is the
// iocache's iommuGranularityBytes() (reused knob). @p addr is the host address of
// this cache line (page tag); @p offsetInTransfer selects the G-window boundary.
bool
DTA::tbuStallCheck(Tick &ctxStallUntil, Addr addr, Addr offsetInTransfer)
{
    if (tbuModel == nullptr || ioCache == nullptr)
        return false;
    const unsigned g = ioCache->iommuGranularityBytes();
    const bool firstOfWindow = (g == 0) ? (offsetInTransfer == 0)
                                        : (offsetInTransfer % g == 0);
    if (!firstOfWindow)
        return false;
    if (ctxStallUntil == 0) {                  // begin the translation for this window
        const Tick delta = tbuModel->consult(addr, curTick());
        if (delta == 0)
            return false;                      // uTLB hit + Delta_hit==0 -> proceed now
        ctxStallUntil = curTick() + delta;     // consulted exactly once
        return true;
    }
    if (curTick() < ctxStallUntil)             // still waiting
        return true;
    ctxStallUntil = 0;                         // wait done -> proceed (charged once)
    return false;
}

// --tbu-charge-metadata: translation check for a per-queue metadata write
// stream (RX descriptor writeback / completion-info writes, TX batched completion
// writes). Per-transfer window semantics, matching the RB descriptor engines'
// DmaPort marking (dma_device: gen.complete() % G == 0 -- window boundaries
// relative to the START of each transfer, at least one consult per transfer):
// the CALLER decides which writes open a translation window (each G=256B
// boundary within a job's descriptor-writeback burst; every standalone 64B
// completion write, which is its own transfer) and calls this only for
// window-opening writes. Contract mirrors tbuStallCheck: consult exactly once
// per window, stall until the returned delta elapses; a miss stalls only the
// calling queue's metadata stream (same-page hazarding in the TBU model makes
// that exact).
bool
DTA::tbuMetaStallCheck(Tick &stallUntil, Addr addr)
{
    if (tbuModel == nullptr || !tbuChargeMetadata)
        return false;
    if (stallUntil != 0) {
        if (curTick() < stallUntil)
            return true;                    // still translating this window
        stallUntil = 0;                     // done -> proceed (charged once)
        return false;
    }
    const Tick delta = tbuModel->consult(addr, curTick());
    if (delta == 0)
        return false;                       // pipelined hit -> no stall
    stallUntil = curTick() + delta;
    return true;
}

// --tbu-charge-metadata: flush TX completion writes parked on a metadata
// translation miss (the TX completion call sites have no retry path). Runs as a
// one-shot event scheduled at stall expiry; preserves order; re-arms if the next
// parked write (its own transfer -> its own consult) misses again.
void
DTA::DTAQueue::flushTxMetaRetry()
{
    while (!txMetaRetryQueue.empty()) {
        auto &e = txMetaRetryQueue.front();
        if (globalDTA->tbuMetaStallCheck(txMetaTbuStallUntil,
                                         e.first->getAddr())) {
            auto *ev = new EventFunctionWrapper(
                [this]{ flushTxMetaRetry(); },
                globalDTA->name() + ".txMetaFlush", true);
            globalDTA->schedule(*ev, txMetaTbuStallUntil);
            return;
        }
        globalDTA->pushIOCacheRequestQueuePriority(e.first, e.second);
        txMetaRetryQueue.pop_front();
    }
}

// Build the NTX-side TBU/TCU model from the DTA params. Separated from the
// (inline) DTA ctor because it needs the full DTATBUModel type.
void
DTA::buildTbuModel(const DTAParams &p)
{
    DTATBUModelParams tp;
    tp.enable           = true;
    tp.utlbEntries      = p.tbu_utlb_entries;
    tp.mtlbEntries      = p.tbu_mtlb_entries;
    tp.mtlbAssoc        = p.tbu_mtlb_assoc;
    tp.pageSizeBytes    = p.tbu_page_size_bytes;
    tp.utlbHitNs        = p.tbu_utlb_hit_ns;
    tp.mtlbHitNs        = p.tbu_mtlb_hit_ns;
    tp.hitPipelined     = p.tbu_hit_pipelined;
    tp.lookupGhz        = p.tbu_lookup_ghz;
    tp.walkers          = p.tcu_walkers;
    tp.tmemNs           = p.tcu_tmem_ns;
    tp.tcuHopNs         = p.tcu_hop_ns;
    tp.xlateSlots       = p.tbu_xlate_slots;
    tp.walkcacheEntries = p.tcu_walkcache_entries;
    tp.fixedWalkNs      = p.tcu_fixed_walk_ns;
    tp.warmupNs         = p.tbu_warmup_ns;
    tp.disableMerge     = p.tcu_disable_merge;
    tbuModel = new DTATBUModel(tp, this, "tbu");
}

// --tbu-upstream-wait: inject a parked (translation-complete) request.
// recvTimingReqInternal expects the port-level precondition "cache not blocked";
// while blocked, retry next cycle. FIFO order among same-tick releases/retries is
// preserved by event-queue insertion order (same-page window lines resolve to the
// same walk-completion edge, so a window is still released as a unit, in order).
void
BaseCache::tbuAdmitRelease(PacketPtr pkt, PortID cpu_side_port_id)
{
    if (isBlocked()) {
        auto *ev = new EventFunctionWrapper(
            [this, pkt, cpu_side_port_id]{
                tbuAdmitRelease(pkt, cpu_side_port_id);
            },
            name() + ".tbuAdmitRetry", true);
        schedule(*ev, clockEdge(Cycles(1)));
        return;
    }
    recvTimingReqInternal(pkt, cpu_side_port_id);
}

void
BaseCache::recvTimingReq(PacketPtr pkt, PortID cpu_side_port_id)
{
    // --tbu-upstream-wait: TBU admission stage. Serve the translation
    // wait UPSTREAM of the cache -- consult (marked) or hazard-wait (unmarked)
    // exactly once here, park the request for the returned delta WITHOUT
    // allocating any MSHR/write-buffer entry (the wait lives in the TBU
    // transaction tracker, whose capacity the model's xlate slots already bound),
    // then inject it with a zeroed memo so no downstream site (forward_time,
    // lat, doWritebacks, fill/eviction path) charges the delta again. This is
    // the MMU-600-faithful placement, symmetric with the NTX producer-side
    // worker stall. Off (default): the delta is charged at the cache (consumer side).
    if (tbuUpstreamWait && tbuModel && pkt->req && !pkt->isFromDTA()) {
        const Cycles delta = tbuEffDelta(pkt);
        if (delta > Cycles(0)) {
            tbuDeltaMemo[pkt->req] = Cycles(0);
            auto *ev = new EventFunctionWrapper(
                [this, pkt, cpu_side_port_id]{
                    tbuAdmitRelease(pkt, cpu_side_port_id);
                },
                name() + ".tbuAdmit", true);
            schedule(*ev, clockEdge(delta));
            return;
        }
    }
    recvTimingReqInternal(pkt, cpu_side_port_id);
}

void
BaseCache::recvTimingReqInternal(PacketPtr pkt, PortID cpu_side_port_id)
{
    // anything that is merely forwarded pays for the forward latency and
    // the delay provided by the crossbar
    // effForwardLatency adds the per-packet IOMMU detour for a marked request
    // (else == forwardLatency); it lands in forward_time -> write-buffer/forward
    // timing.
    Tick forward_time = clockEdge(effForwardLatency(pkt)) + pkt->headerDelay;

    Cycles lat;
    CacheBlk *blk = nullptr;
    bool satisfied = false;
    {
        PacketList writebacks;
        // Note that lat is passed by reference here. The function
        // access() will set the lat value.

        // SHIN. base DDIO
        satisfied = access(pkt, blk, lat, writebacks, pkt->isBlockIO() && ddioEnabled);

        // Per-packet IOMMU round trip: charge the IOMMU detour ONCE on a marked
        // request (Request::IOMMU_PACKET_MARK): (a) lat += delta here (the
        // lookupLatency term), and (b) forwardLatency -> effForwardLatency(pkt) at
        // every forwardLatency use (forward_time at the top, doWritebacks below,
        // and the fill/eviction path in recvTimingResp). forward_time was already
        // computed with effForwardLatency above, so delta is not added to it here.
        // The forwardLatency term gates write-buffer occupancy, the binding
        // resource of this streaming (~100% miss) iocache. A request takes exactly
        // one path, so the detour is charged once. Only when the iocache parameter
        // is > 0 (default 0). NTX/DTA requests are charged the IOMMU round trip on
        // the producer side (per worker, see DTA::iommuStallCheck), not here, so
        // they are skipped (!isFromDTA); RB requests (from the NIC DMA) are
        // charged here.
        if (iommuRtPerPacketLatency > 0 && pkt->req &&
            pkt->req->isIommuPacketMark() && !pkt->isFromDTA()) {
            lat = lat + iommuRtPerPacketLatency;
            stats.iommuRtPerPacketApplies++;
        }

        // TBU model: charge the dynamic translation delta on the request/hit path
        // too (lat is the lookupLatency term), as for the per-packet IOMMU, for ALL
        // non-DTA lines (marked = consult delta, non-marked = hazard-gating wait),
        // so even a cache-hitting line cannot bypass its page's in-flight walk.
        // The delta was memoized when forward_time was computed above, so this
        // re-reads it (no second consult). iommuRtPerPacketApplies is left
        // untouched in TBU mode.
        if (tbuModel && pkt->req && !pkt->isFromDTA()) {
            lat = lat + tbuEffDelta(pkt);
        }

        // After the evicted blocks are selected, they must be forwarded
        // to the write buffer to ensure they logically precede anything
        // happening below
        doWritebacks(writebacks, clockEdge(lat + effForwardLatency(pkt)));
    }

    // A request satisfied here (a hit) has no fill response, so release its
    // memoized TBU Delta now; a miss keeps its entry until recvTimingResp.
    if (tbuModel && satisfied && pkt->req)
        tbuDeltaMemo.erase(pkt->req);

    // Per-packet IOMMU round trip: charged earlier (right after access(), before
    // doWritebacks) so the detour also delays write-buffer sends; `lat` and
    // `forward_time` already include it for marked requests.

    // Here we charge the headerDelay that takes into account the latencies
    // of the bus, if the packet comes from it.
    // The latency charged is just the value set by the access() function.
    // In case of a hit we are neglecting response latency.
    // In case of a miss we are neglecting forward latency.
    Tick request_time = clockEdge(lat);
    // Here we reset the timing of the packet.
    pkt->headerDelay = pkt->payloadDelay = 0;

    if(isMLC && pkt->isPrefetchHintPkt()){
        ppDdioHint->notify(pkt);
    }

    if (satisfied) {
        // notify before anything else as later handleTimingReqHit might turn
        // the packet in a response
        ppHit->notify(pkt);

        if (prefetcher && blk && blk->wasPrefetched()) {
            DPRINTF(Cache, "Hit on prefetch for addr %#x (%s)\n",
                    pkt->getAddr(), pkt->isSecure() ? "s" : "ns");
            blk->clearPrefetched();
        }

        handleTimingReqHit(pkt, blk, request_time, cpu_side_port_id);

        // SHIN.
        if(isIOCache){
            if(pkt->cmd==MemCmd::WriteReq || pkt->cmd==MemCmd::WriteLineReq){
                // Not Works
                blk->setDdioPrefetchDestination(pkt->getDdioPrefetchDestination());
                
                if(pkt->isDdioHeader()) blk->setDdioHeader();

                DPRINTF(AdaptiveDdioCache, "recvTimingReq qid %d, pkt %s\n", pkt->getDdioPrefetchDestination(), pkt->print());
            }
        }
    } else {
        handleTimingReqMiss(pkt, blk, forward_time, request_time); //make MSHR and send request

        ppMiss->notify(pkt);
    }

    if (prefetcher) {
        // track time of availability of next prefetch, if any
        Tick next_pf_time = prefetcher->nextPrefetchReadyTime();
        if (next_pf_time != MaxTick) {
            schedMemSideSendEvent(next_pf_time);
        }
    }
}

void
BaseCache::handleUncacheableWriteResp(PacketPtr pkt)
{
    Tick completion_time = clockEdge(responseLatency) +
        pkt->headerDelay + pkt->payloadDelay;

    // Reset the bus additional time as it is now accounted for
    pkt->headerDelay = pkt->payloadDelay = 0;

    if (isLLC && isMultiPort) {
        assert(pkt->cpu_side_port_id != InvalidPortID);
        assert(pkt->cpu_side_port_id < cpuSidePortList.size());
        cpuSidePortList[pkt->cpu_side_port_id]->schedTimingResp(pkt,
                                                                completion_time);
    } else if (isIOCache && pkt->isFromDTA()) {
        // This packet is from DTA, send it to DTA
        // Find the worker by using sender state
        assert(dta != nullptr);
        dta->recvTimingRespfromCache(pkt, completion_time);
    } else {
        assert(!(isIOCache && enableDTA));
        cpuSidePort.schedTimingResp(pkt, completion_time); 
    }
}

void
BaseCache::recvTimingResp(PacketPtr pkt)
{
    assert(pkt->isResponse());

    // all header delay should be paid for by the crossbar, unless
    // this is a prefetch response from above
    panic_if(pkt->headerDelay != 0 && pkt->cmd != MemCmd::HardPFResp,
             "%s saw a non-zero packet delay\n", name());

    const bool is_error = pkt->isError();

    if (is_error) {
        DPRINTF(Cache, "%s: Cache received %s with error\n", __func__,
                pkt->print());
    }

    DPRINTF(Cache, "%s: Handling response %s\n", __func__,
            pkt->print());

    // if this is a write, we should be looking at an uncacheable
    // write
    if (pkt->isWrite()) {
        assert(pkt->req->isUncacheable());
        handleUncacheableWriteResp(pkt);
        return;
    }

    // we have dealt with any (uncacheable) writes above, from here on
    // we know we are dealing with an MSHR due to a miss or a prefetch
    MSHR *mshr = dynamic_cast<MSHR*>(pkt->popSenderState());
    assert(mshr);

    if (mshr == noTargetMSHR) {
        // we always clear at least one target
        clearBlocked(Blocked_NoTargets);
        noTargetMSHR = nullptr;
    }

    // Initial target is used just for stats
    const QueueEntry::Target *initial_tgt = mshr->getTarget();
    const Tick miss_latency = curTick() - initial_tgt->recvTime;
    if (pkt->req->isUncacheable()) {
        assert(pkt->req->requestorId() < system->maxRequestors());
        stats.cmdStats(initial_tgt->pkt)
            .mshrUncacheableLatency[pkt->req->requestorId()] += miss_latency;
    } else {
        assert(pkt->req->requestorId() < system->maxRequestors());
        stats.cmdStats(initial_tgt->pkt)
            .mshrMissLatency[pkt->req->requestorId()] += miss_latency;
    }

    PacketList writebacks;

    bool is_fill = !mshr->isForward &&
        (pkt->isRead() || pkt->cmd == MemCmd::UpgradeResp ||
         mshr->wasWholeLineWrite);

    // make sure that if the mshr was due to a whole line write then
    // the response is an invalidation
    assert(!mshr->wasWholeLineWrite || pkt->isInvalidate());

    CacheBlk *blk = tags->findBlock(pkt->getAddr(), pkt->isSecure());

    if(isIOCache){
        if(blk){
            blk->setDdioPrefetchDestination(pkt->getDdioPrefetchDestination());
            if(pkt->isDdioHeader()) blk->setDdioHeader();

            // Not works
            if(pkt->getDdioPrefetchDestination() != -1){
                blk->setDdioPrefetchDestination(pkt->getDdioPrefetchDestination());
            }
            DPRINTF(AdaptiveDdioOtf, "recvTimingResp qid %d, pkt %s\n", blk->getDdioPrefetchDestination(), pkt->print());
            

            if(blk->getDdioPrefetchDestination()!=-1)
            {
                DPRINTF(AdaptiveDdioCache, "Set MLC id %d, blk %s, pkt %s\n", blk->getDdioPrefetchDestination(), blk->print(), pkt->print());
            }
        }
        else{
        }
    }


    if (is_fill && !is_error) {
        DPRINTF(Cache, "Block for addr %#llx being updated in Cache\n",
                pkt->getAddr());

        const bool allocate = (writeAllocator && mshr->wasWholeLineWrite) ?
            writeAllocator->allocate() : mshr->allocOnFill();

        // SHIN.
        if(pkt->getDdioPrefetchDestination() == -1){
            pkt->setDdioPrefetchDestination(mshr->qid_from_dev);
            if(mshr->is_ddio_pkt) pkt->setDdioPkt();
            if(mshr->is_header) pkt->setDdioHeader();
        }

        // SHIN. ported from base
        blk = handleFill(pkt, blk, writebacks, allocate,
                            mshr->wasBlockIO && ddioEnabled);


        assert(blk != nullptr);
        ppFill->notify(pkt);
    }

    if (blk && blk->isValid() && pkt->isClean() && !pkt->isInvalidate()) {
        // The block was marked not readable while there was a pending
        // cache maintenance operation, restore its flag.
        blk->setCoherenceBits(CacheBlk::ReadableBit);

        // This was a cache clean operation (without invalidate)
        // and we have a copy of the block already. Since there
        // is no invalidation, we can promote targets that don't
        // require a writable copy
        mshr->promoteReadable();
    }

    if (blk && blk->isSet(CacheBlk::WritableBit) &&
        !pkt->req->isCacheInvalidate()) {
        // If at this point the referenced block is writable and the
        // response is not a cache invalidate, we promote targets that
        // were deferred as we couldn't guarrantee a writable copy
        mshr->promoteWritable();
    }

    // For DTA's DMA request, the response will be sent to the DTA inside serviceMSHRTargets()
    serviceMSHRTargets(mshr, pkt, blk);

    if (mshr->promoteDeferredTargets()) {
        // avoid later read getting stale data while write miss is
        // outstanding.. see comment in timingAccess()
        if (blk) {
            blk->clearCoherenceBits(CacheBlk::ReadableBit);
        }
        mshrQueue.markPending(mshr);
        schedMemSideSendEvent(clockEdge() + pkt->payloadDelay);
    } else {
        // while we deallocate an mshr from the queue we still have to
        // check the isFull condition before and after as we might
        // have been using the reserved entries already
        const bool was_full = mshrQueue.isFull();
        mshrQueue.deallocate(mshr);
        if (was_full && !mshrQueue.isFull()) {
            clearBlocked(Blocked_NoMSHRs);
        }

        // Request the bus for a prefetch if this deallocation freed enough
        // MSHRs for a prefetch to take place
        if (prefetcher && mshrQueue.canPrefetch() && !isBlocked()) {
            Tick next_pf_time = std::max(prefetcher->nextPrefetchReadyTime(),
                                         clockEdge());
            if (next_pf_time != MaxTick)
                schedMemSideSendEvent(next_pf_time);
        }
    }

    // if we used temp block, check to see if its valid and then clear it out
    if (blk == tempBlock && tempBlock->isValid()) {
        evictBlock(blk, writebacks);
    }

    // Fill/eviction path: the dirty block evicted to make room for this (marked)
    // fill is written back via the write buffer at forward_time; effForwardLatency
    // adds the per-packet IOMMU detour, so these evictions hold write buffers
    // longer (the dominant write-buffer pressure of this streaming iocache).
    // responsePath=true -> TBU memo read only (a request never charged on the
    // request path, e.g. a DTA fill whose packet flag was lost in the miss-packet
    // copy, gets 0 here instead of consulting the model).
    const Tick forward_time =
        clockEdge(effForwardLatency(pkt, /*responsePath*/true)) + pkt->headerDelay;
    // copy writebacks to write buffer
    doWritebacks(writebacks, forward_time);

    // This fill response is the terminal for a (marked) missed RB request
    // -> release its memoized TBU Delta (effForwardLatency above re-read it). The
    // shared_ptr key + use_count prune (tbuEffDelta) covers coalesced/uncacheable
    // targets whose own req never reaches this exact site.
    if (tbuModel && pkt->req)
        tbuDeltaMemo.erase(pkt->req);

    DPRINTF(CacheVerbose, "%s: Leaving with %s\n", __func__, pkt->print());
    delete pkt;
}


Tick
BaseCache::recvAtomic(PacketPtr pkt)
{
    // should assert here that there are no outstanding MSHRs or
    // writebacks... that would mean that someone used an atomic
    // access in timing mode

    // We use lookupLatency here because it is used to specify the latency
    // to access.
    Cycles lat = lookupLatency;

    CacheBlk *blk = nullptr;
    PacketList writebacks;
    bool satisfied = access(pkt, blk, lat, writebacks);

    if (pkt->isClean() && blk && blk->isSet(CacheBlk::DirtyBit)) {
        // A cache clean opearation is looking for a dirty
        // block. If a dirty block is encountered a WriteClean
        // will update any copies to the path to the memory
        // until the point of reference.
        DPRINTF(CacheVerbose, "%s: packet %s found block: %s\n",
                __func__, pkt->print(), blk->print());
        PacketPtr wb_pkt = writecleanBlk(blk, pkt->req->getDest(), pkt->id, pkt->cpu_side_port_id);
        writebacks.push_back(wb_pkt);
        pkt->setSatisfied();
    }

    // handle writebacks resulting from the access here to ensure they
    // logically precede anything happening below
    doWritebacksAtomic(writebacks);
    assert(writebacks.empty());

    if (!satisfied) {
        lat += handleAtomicReqMiss(pkt, blk, writebacks);
    }

    // Note that we don't invoke the prefetcher at all in atomic mode.
    // It's not clear how to do it properly, particularly for
    // prefetchers that aggressively generate prefetch candidates and
    // rely on bandwidth contention to throttle them; these will tend
    // to pollute the cache in atomic mode since there is no bandwidth
    // contention.  If we ever do want to enable prefetching in atomic
    // mode, though, this is the place to do it... see timingAccess()
    // for an example (though we'd want to issue the prefetch(es)
    // immediately rather than calling requestMemSideBus() as we do
    // there).

    // do any writebacks resulting from the response handling
    doWritebacksAtomic(writebacks);

    // if we used temp block, check to see if its valid and if so
    // clear it out, but only do so after the call to recvAtomic is
    // finished so that any downstream observers (such as a snoop
    // filter), first see the fill, and only then see the eviction
    if (blk == tempBlock && tempBlock->isValid()) {
        // the atomic CPU calls recvAtomic for fetch and load/store
        // sequentuially, and we may already have a tempBlock
        // writeback from the fetch that we have not yet sent
        if (tempBlockWriteback) {
            // if that is the case, write the prevoius one back, and
            // do not schedule any new event
            writebackTempBlockAtomic();
        } else {
            // the writeback/clean eviction happens after the call to
            // recvAtomic has finished (but before any successive
            // calls), so that the response handling from the fill is
            // allowed to happen first
            schedule(writebackTempBlockAtomicEvent, curTick());
        }

        tempBlockWriteback = evictBlock(blk);
    }

    if (pkt->needsResponse()) {
        pkt->makeAtomicResponse();
    }

    return lat * clockPeriod();
}

void
BaseCache::functionalAccess(PacketPtr pkt, bool from_cpu_side)
{
    Addr blk_addr = pkt->getBlockAddr(blkSize);
    bool is_secure = pkt->isSecure();
    CacheBlk *blk = tags->findBlock(pkt->getAddr(), is_secure);
    MSHR *mshr = mshrQueue.findMatch(blk_addr, is_secure);

    pkt->pushLabel(name());

    CacheBlkPrintWrapper cbpw(blk);

    // Note that just because an L2/L3 has valid data doesn't mean an
    // L1 doesn't have a more up-to-date modified copy that still
    // needs to be found.  As a result we always update the request if
    // we have it, but only declare it satisfied if we are the owner.

    // see if we have data at all (owned or otherwise)
    bool have_data = blk && blk->isValid()
        && pkt->trySatisfyFunctional(&cbpw, blk_addr, is_secure, blkSize,
                                     blk->data);

    // data we have is dirty if marked as such or if we have an
    // in-service MSHR that is pending a modified line
    bool have_dirty =
        have_data && (blk->isSet(CacheBlk::DirtyBit) ||
                      (mshr && mshr->inService && mshr->isPendingModified()));

    bool done = have_dirty ||
        // cpuSidePort.trySatisfyFunctional(pkt) ||
        mshrQueue.trySatisfyFunctional(pkt) ||
        writeBuffer.trySatisfyFunctional(pkt);// ||
    
    if (isLLC && isMultiPort) {
        for (const auto& cpu_port : cpuSidePortList) {
            done = done || cpu_port->trySatisfyFunctional(pkt);
        }
    } else if (isIOCache && enableDTA) {
        if (isMultiPort) {
            for (const auto& job_port : jobPortList) {
                done = done || job_port->trySatisfyFunctional(pkt);
            }
        } else {
            // TODO - JM: have to check   
            done = done || jobPort->trySatisfyFunctional(pkt);
        }
    } else {
        done = done || cpuSidePort.trySatisfyFunctional(pkt);
    }

    if (isIOCache && isMultiPort) {
        for (const auto& mem_port : memSidePortList) {
            done = done || mem_port->trySatisfyFunctional(pkt);
        }
    } else {
        done = done || memSidePort.trySatisfyFunctional(pkt);
    }

    DPRINTF(CacheVerbose, "%s: %s %s%s%s\n", __func__,  pkt->print(),
            (blk && blk->isValid()) ? "valid " : "",
            have_data ? "data " : "", done ? "done " : "");

    // We're leaving the cache, so pop cache->name() label
    pkt->popLabel();

    if (done) {
        pkt->makeResponse();
    } else {
        PortID cpu_port_id = isLLC && isMultiPort ? pkt->cpu_side_port_id : InvalidPortID;

        // if it came as a request from the CPU side then make sure it
        // continues towards the memory side
        if (from_cpu_side) {
            if (isIOCache && enableDTA) {
                assert(0 && "If this happen, we need to implement the DTA functional access");
            }
            if (isIOCache && isMultiPort) {
                // Always use the first port
                memSidePortList[0]->sendFunctional(pkt);
            } else {
                memSidePort.sendFunctional(pkt);
            }
        } else {
            if (isLLC && isMultiPort) {
                assert(cpu_port_id != InvalidPortID);
                assert(cpu_port_id < cpuSidePortList.size());
                if (cpuSidePortList[cpu_port_id]->isSnooping()) {
                    cpuSidePortList[cpu_port_id]->sendFunctionalSnoop(pkt);
                }
            } else if (isIOCache && enableDTA) {
                assert(0 && "If this happen, we need to implement the DTA functional access");
            } else if (cpuSidePort.isSnooping()) {
                // if it came from the memory side, it must be a snoop request
                // and we should only forward it if we are forwarding snoops
                cpuSidePort.sendFunctionalSnoop(pkt);
            }
        }
    }
}

void
BaseCache::updateBlockData(CacheBlk *blk, const PacketPtr cpkt,
    bool has_old_data)
{
    DataUpdate data_update(regenerateBlkAddr(blk), blk->isSecure());
    if (ppDataUpdate->hasListeners()) {
        if (has_old_data) {
            data_update.oldData = std::vector<uint64_t>(blk->data,
                blk->data + (blkSize / sizeof(uint64_t)));
        }
    }

    // Actually perform the data update
    if (cpkt) {
        cpkt->writeDataToBlock(blk->data, blkSize);
    }

    if (ppDataUpdate->hasListeners()) {
        if (cpkt) {
            data_update.newData = std::vector<uint64_t>(blk->data,
                blk->data + (blkSize / sizeof(uint64_t)));
        }
        ppDataUpdate->notify(data_update);
    }
}

void
BaseCache::cmpAndSwap(CacheBlk *blk, PacketPtr pkt)
{
    assert(pkt->isRequest());

    uint64_t overwrite_val;
    bool overwrite_mem;
    uint64_t condition_val64;
    uint32_t condition_val32;

    int offset = pkt->getOffset(blkSize);
    uint8_t *blk_data = blk->data + offset;

    assert(sizeof(uint64_t) >= pkt->getSize());

    // Get a copy of the old block's contents for the probe before the update
    DataUpdate data_update(regenerateBlkAddr(blk), blk->isSecure());
    if (ppDataUpdate->hasListeners()) {
        data_update.oldData = std::vector<uint64_t>(blk->data,
            blk->data + (blkSize / sizeof(uint64_t)));
    }

    overwrite_mem = true;
    // keep a copy of our possible write value, and copy what is at the
    // memory address into the packet
    pkt->writeData((uint8_t *)&overwrite_val);
    pkt->setData(blk_data);

    if (pkt->req->isCondSwap()) {
        if (pkt->getSize() == sizeof(uint64_t)) {
            condition_val64 = pkt->req->getExtraData();
            overwrite_mem = !std::memcmp(&condition_val64, blk_data,
                                         sizeof(uint64_t));
        } else if (pkt->getSize() == sizeof(uint32_t)) {
            condition_val32 = (uint32_t)pkt->req->getExtraData();
            overwrite_mem = !std::memcmp(&condition_val32, blk_data,
                                         sizeof(uint32_t));
        } else
            panic("Invalid size for conditional read/write\n");
    }

    if (overwrite_mem) {
        std::memcpy(blk_data, &overwrite_val, pkt->getSize());
        blk->setCoherenceBits(CacheBlk::DirtyBit);

        if (ppDataUpdate->hasListeners()) {
            data_update.newData = std::vector<uint64_t>(blk->data,
                blk->data + (blkSize / sizeof(uint64_t)));
            ppDataUpdate->notify(data_update);
        }
    }
}

std::pair<QueueEntry*, bool>
BaseCache::getNextQueueEntry()
{
    // Check both MSHR queue and write buffer for potential requests,
    // note that null does not mean there is no request, it could
    // simply be that it is not ready
    // Return <entry, bool> bool: true if entry is an MSHR, false if it is a write buffer entry
    MSHR *miss_mshr  = mshrQueue.getNext();
    WriteQueueEntry *wq_entry = writeBuffer.getNext();

    // Almost same as above, but we will do round-robin when WQ is full
    // Above case can starve MSHR requests if WQ is continually full
    bool sched_wq = false;
    bool sched_mshr = false;
    if (wq_entry && !miss_mshr) {
        sched_wq = true;
    } else if (miss_mshr && !wq_entry) {
        sched_mshr = true;
    } else if (wq_entry && miss_mshr) {
        // If we have both, we will consider if wq is full or not
        // And then, we will check the mshrScheduled flag. 
        // We will do round-robin when WQ is full
        // If WQ is not full, we will always prefer MSHR
        if (writeBuffer.isFull()) {
            if (isIOCache || isLLC) {
                // If iocache or LLC, we will not do round-robin
                sched_wq = true;
            } else {
                // Do round-robin
                if (mshrScheduled) {
                    sched_wq = true;
                } else {
                    sched_mshr = true;
                }
            }
        } else {
            sched_mshr = true;
        }
    }
    assert(!(sched_wq && sched_mshr));
    if (sched_wq) {
        // Do the same as above.
        // need to search MSHR queue for conflicting earlier miss.
        MSHR *conflict_mshr = mshrQueue.findPending(wq_entry);

        if (conflict_mshr && conflict_mshr->order < wq_entry->order) {
            // Service misses in order until conflict is cleared.
            return std::make_pair(conflict_mshr, true);

            // @todo Note that we ignore the ready time of the conflict here
        }

        // No conflicts; issue write
        return std::make_pair(wq_entry, false);
    } else if (sched_mshr) {
        // need to check for conflicting earlier writeback
        WriteQueueEntry *conflict_mshr = writeBuffer.findPending(miss_mshr);
        if (conflict_mshr) {
            // not sure why we don't check order here... it was in the
            // original code but commented out.

            // The only way this happens is if we are
            // doing a write and we didn't have permissions
            // then subsequently saw a writeback (owned got evicted)
            // We need to make sure to perform the writeback first
            // To preserve the dirty data, then we can issue the write

            // should we return wq_entry here instead?  I.e. do we
            // have to flush writes in order?  I don't think so... not
            // for Alpha anyway.  Maybe for x86?
            return std::make_pair(conflict_mshr, false);

            // @todo Note that we ignore the ready time of the conflict here
        }

        // No conflicts; issue read
        return std::make_pair(miss_mshr, true);
    }

    // fall through... no pending requests.  Try a prefetch.
    assert(!miss_mshr && !wq_entry);
    if (prefetcher && mshrQueue.canPrefetch() && !isBlocked()) {
        // If we have a miss queue slot, we can try a prefetch
        PacketPtr pkt = prefetcher->getPacket();
        if (pkt) {
            Addr pf_addr = pkt->getBlockAddr(blkSize);
            if (tags->findBlock(pf_addr, pkt->isSecure())) {
                DPRINTF(HWPrefetch, "Prefetch %#x has hit in cache, "
                        "dropped.\n", pf_addr);
                prefetcher->pfHitInCache();
                // free the request and packet
                delete pkt;
            } else if (mshrQueue.findMatch(pf_addr, pkt->isSecure())) {
                DPRINTF(HWPrefetch, "Prefetch %#x has hit in a MSHR, "
                        "dropped.\n", pf_addr);
                prefetcher->pfHitInMSHR();
                // free the request and packet
                delete pkt;
            } else if (writeBuffer.findMatch(pf_addr, pkt->isSecure())) {
                DPRINTF(HWPrefetch, "Prefetch %#x has hit in the "
                        "Write Buffer, dropped.\n", pf_addr);
                prefetcher->pfHitInWB();
                // free the request and packet
                delete pkt;
            } else {
                // Update statistic on number of prefetches issued
                // (hwpf_mshr_misses)
                assert(pkt->req->requestorId() < system->maxRequestors());
                stats.cmdStats(pkt).mshrMisses[pkt->req->requestorId()]++;

                // allocate an MSHR and return it, note
                // that we send the packet straight away, so do not
                // schedule the send
                return std::make_pair(
                    allocateMissBuffer(pkt, curTick(), false), true);
            }
        }
    }

    // Just send true
    return std::make_pair(nullptr, true);
}

bool
BaseCache::handleEvictions(std::vector<CacheBlk*> &evict_blks,
    PacketList &writebacks)
{
    bool replacement = false;
    for (const auto& blk : evict_blks) {
        if (blk->isValid()) {
            replacement = true;

            const MSHR* mshr =
                mshrQueue.findMatch(regenerateBlkAddr(blk), blk->isSecure());
            if (mshr) {
                // Must be an outstanding upgrade or clean request on a block
                // we're about to replace
                assert((!blk->isSet(CacheBlk::WritableBit) &&
                    mshr->needsWritable()) || mshr->isCleaning());
                DPRINTF(CacheRepl, "Cannot evict block %s, "
                        "outstanding MSHR %s\n", blk->print(), mshr->print());
                return false;
            }
        }
    }

    // The victim will be replaced by a new entry, so increase the replacement
    // counter if a valid block is being replaced
    if (replacement) {
        stats.replacements++;

        // Evict valid blocks associated to this victim block
        for (auto& blk : evict_blks) {
            if (blk->isValid()) {
                evictBlock(blk, writebacks);
            }
        }
    }

    return true;
}

bool
BaseCache::updateCompressionData(CacheBlk *&blk, const uint64_t* data,
                                 PacketList &writebacks)
{
    // tempBlock does not exist in the tags, so don't do anything for it.
    if (blk == tempBlock) {
        return true;
    }

    // The compressor is called to compress the updated data, so that its
    // metadata can be updated.
    Cycles compression_lat = Cycles(0);
    Cycles decompression_lat = Cycles(0);
    const auto comp_data =
        compressor->compress(data, compression_lat, decompression_lat);
    std::size_t compression_size = comp_data->getSizeBits();

    // Get previous compressed size
    CompressionBlk* compression_blk = static_cast<CompressionBlk*>(blk);
    GEM5_VAR_USED const std::size_t prev_size = compression_blk->getSizeBits();

    // If compressed size didn't change enough to modify its co-allocatability
    // there is nothing to do. Otherwise we may be facing a data expansion
    // (block passing from more compressed to less compressed state), or a
    // data contraction (less to more).
    bool is_data_expansion = false;
    bool is_data_contraction = false;
    const CompressionBlk::OverwriteType overwrite_type =
        compression_blk->checkExpansionContraction(compression_size);
    std::string op_name = "";
    if (overwrite_type == CompressionBlk::DATA_EXPANSION) {
        op_name = "expansion";
        is_data_expansion = true;
    } else if ((overwrite_type == CompressionBlk::DATA_CONTRACTION) &&
        moveContractions) {
        op_name = "contraction";
        is_data_contraction = true;
    }

    // If block changed compression state, it was possibly co-allocated with
    // other blocks and cannot be co-allocated anymore, so one or more blocks
    // must be evicted to make room for the expanded/contracted block
    std::vector<CacheBlk*> evict_blks;
    if (is_data_expansion || is_data_contraction) {
        std::vector<CacheBlk*> evict_blks;
        bool victim_itself = false;
        CacheBlk *victim = nullptr;
        if (replaceExpansions || is_data_contraction) {
            victim = tags->findVictim(regenerateBlkAddr(blk),
                blk->isSecure(), compression_size, evict_blks);

            // It is valid to return nullptr if there is no victim
            if (!victim) {
                return false;
            }

            // If the victim block is itself the block won't need to be moved,
            // and the victim should not be evicted
            if (blk == victim) {
                victim_itself = true;
                auto it = std::find_if(evict_blks.begin(), evict_blks.end(),
                    [&blk](CacheBlk* evict_blk){ return evict_blk == blk; });
                evict_blks.erase(it);
            }

            // Print victim block's information
            DPRINTF(CacheRepl, "Data %s replacement victim: %s\n",
                op_name, victim->print());
        } else {
            // If we do not move the expanded block, we must make room for
            // the expansion to happen, so evict every co-allocated block
            const SuperBlk* superblock = static_cast<const SuperBlk*>(
                compression_blk->getSectorBlock());
            for (auto& sub_blk : superblock->blks) {
                if (sub_blk->isValid() && (blk != sub_blk)) {
                    evict_blks.push_back(sub_blk);
                }
            }
        }

        // Try to evict blocks; if it fails, give up on update
        if (!handleEvictions(evict_blks, writebacks)) {
            return false;
        }

        DPRINTF(CacheComp, "Data %s: [%s] from %d to %d bits\n",
                op_name, blk->print(), prev_size, compression_size);

        if (!victim_itself && (replaceExpansions || is_data_contraction)) {
            // Move the block's contents to the invalid block so that it now
            // co-allocates with the other existing superblock entry
            tags->moveBlock(blk, victim);
            blk = victim;
            compression_blk = static_cast<CompressionBlk*>(blk);
        }
    }

    // Update the number of data expansions/contractions
    if (is_data_expansion) {
        stats.dataExpansions++;
    } else if (is_data_contraction) {
        stats.dataContractions++;
    }

    compression_blk->setSizeBits(compression_size);
    compression_blk->setDecompressionLatency(decompression_lat);

    return true;
}

void
BaseCache::satisfyRequest(PacketPtr pkt, CacheBlk *blk, bool, bool)
{
    assert(pkt->isRequest());

    assert(blk && blk->isValid());
    // Occasionally this is not true... if we are a lower-level cache
    // satisfying a string of Read and ReadEx requests from
    // upper-level caches, a Read will mark the block as shared but we
    // can satisfy a following ReadEx anyway since we can rely on the
    // Read requestor(s) to have buffered the ReadEx snoop and to
    // invalidate their blocks after receiving them.
    // assert(!pkt->needsWritable() || blk->isSet(CacheBlk::WritableBit));
    assert(pkt->getOffset(blkSize) + pkt->getSize() <= blkSize);

    // Check RMW operations first since both isRead() and
    // isWrite() will be true for them
    if (pkt->cmd == MemCmd::SwapReq) {
        if (pkt->isAtomicOp()) {
            // Get a copy of the old block's contents for the probe before
            // the update
            DataUpdate data_update(regenerateBlkAddr(blk), blk->isSecure());
            if (ppDataUpdate->hasListeners()) {
                data_update.oldData = std::vector<uint64_t>(blk->data,
                    blk->data + (blkSize / sizeof(uint64_t)));
            }

            // extract data from cache and save it into the data field in
            // the packet as a return value from this atomic op
            int offset = tags->extractBlkOffset(pkt->getAddr());
            uint8_t *blk_data = blk->data + offset;
            pkt->setData(blk_data);

            // execute AMO operation
            (*(pkt->getAtomicOp()))(blk_data);

            // Inform of this block's data contents update
            if (ppDataUpdate->hasListeners()) {
                data_update.newData = std::vector<uint64_t>(blk->data,
                    blk->data + (blkSize / sizeof(uint64_t)));
                ppDataUpdate->notify(data_update);
            }

            // set block status to dirty
            blk->setCoherenceBits(CacheBlk::DirtyBit);
        } else {
            cmpAndSwap(blk, pkt);
        }
    } else if (pkt->isWrite()) {
        // we have the block in a writable state and can go ahead,
        // note that the line may be also be considered writable in
        // downstream caches along the path to memory, but always
        // Exclusive, and never Modified
        assert(blk->isSet(CacheBlk::WritableBit));
        // Write or WriteLine at the first cache with block in writable state
        if (blk->checkWrite(pkt)) {
            updateBlockData(blk, pkt, true);
        }
        // Always mark the line as dirty (and thus transition to the
        // Modified state) even if we are a failed StoreCond so we
        // supply data to any snoops that have appended themselves to
        // this cache before knowing the store will fail.
        blk->setCoherenceBits(CacheBlk::DirtyBit);
        DPRINTF(CacheVerbose, "%s for %s (write)\n", __func__, pkt->print());
    } else if (pkt->isRead()) {
        if (pkt->isLLSC()) {
            blk->trackLoadLocked(pkt);
        }

        // all read responses have a data payload
        assert(pkt->hasRespData());
        pkt->setDataFromBlock(blk->data, blkSize);
    } else if (pkt->isUpgrade()) {
        // sanity check
        assert(!pkt->hasSharers());

        if (blk->isSet(CacheBlk::DirtyBit)) {
            // we were in the Owned state, and a cache above us that
            // has the line in Shared state needs to be made aware
            // that the data it already has is in fact dirty
            pkt->setCacheResponding();
            blk->clearCoherenceBits(CacheBlk::DirtyBit);
        }
    } else if (pkt->isClean()) {
        blk->clearCoherenceBits(CacheBlk::DirtyBit);
    } else {
        assert(pkt->isInvalidate());
        // SHIN
        invalidateBlock(blk, isLLCisMLCIOInvalid(pkt));
        DPRINTF(CacheVerbose, "%s for %s (invalidation)\n", __func__,
                pkt->print());
    }
}

/////////////////////////////////////////////////////
//
// Access path: requests coming in from the CPU side
//
/////////////////////////////////////////////////////
Cycles
BaseCache::calculateTagOnlyLatency(const uint32_t delay,
                                   const Cycles lookup_lat) const
{
    // A tag-only access has to wait for the packet to arrive in order to
    // perform the tag lookup.
    return ticksToCycles(delay) + lookup_lat;
}

Cycles
BaseCache::calculateAccessLatency(const CacheBlk* blk, const uint32_t delay,
                                  const Cycles lookup_lat) const
{
    Cycles lat(0);

    if (blk != nullptr) {
        // As soon as the access arrives, for sequential accesses first access
        // tags, then the data entry. In the case of parallel accesses the
        // latency is dictated by the slowest of tag and data latencies.
        if (sequentialAccess) {
            lat = ticksToCycles(delay) + lookup_lat + dataLatency;
        } else {
            lat = ticksToCycles(delay) + std::max(lookup_lat, dataLatency);
        }

        // Check if the block to be accessed is available. If not, apply the
        // access latency on top of when the block is ready to be accessed.
        const Tick tick = curTick() + delay;
        const Tick when_ready = blk->getWhenReady();
        if (when_ready > tick &&
            ticksToCycles(when_ready - tick) > lat) {
            lat += ticksToCycles(when_ready - tick);
        }
    } else {
        // In case of a miss, we neglect the data access in a parallel
        // configuration (i.e., the data access will be stopped as soon as
        // we find out it is a miss), and use the tag-only latency.
        lat = calculateTagOnlyLatency(delay, lookup_lat);
    }

    return lat;
}

bool
BaseCache::access(PacketPtr pkt, CacheBlk *&blk, Cycles &lat,
                  PacketList &writebacks, bool is_ddio)
{
    // sanity check
    assert(pkt->isRequest());

    chatty_assert(!(isReadOnly && pkt->isWrite()),
                  "Should never see a write in a read-only cache %s\n",
                  name());

    // Access block in the tags
    Cycles tag_latency(0);
    blk = tags->accessBlock(pkt, tag_latency);

    DPRINTF(Cache, "%s for %s %s\n", __func__, pkt->print(),
            blk ? "hit " + blk->print() : "miss");

    if (pkt->req->isCacheMaintenance()) {
        // A cache maintenance operation is always forwarded to the
        // memory below even if the block is found in dirty state.

        // We defer any changes to the state of the block until we
        // create and mark as in service the mshr for the downstream
        // packet.

        // Calculate access latency on top of when the packet arrives. This
        // takes into account the bus delay.
        lat = calculateTagOnlyLatency(pkt->headerDelay, tag_latency);

        return false;
    }

    if (pkt->isEviction()) {
        // We check for presence of block in above caches before issuing
        // Writeback or CleanEvict to write buffer. Therefore the only
        // possible cases can be of a CleanEvict packet coming from above
        // encountering a Writeback generated in this cache peer cache and
        // waiting in the write buffer. Cases of upper level peer caches
        // generating CleanEvict and Writeback or simply CleanEvict and
        // CleanEvict almost simultaneously will be caught by snoops sent out
        // by crossbar.
        WriteQueueEntry *wb_entry = writeBuffer.findMatch(pkt->getAddr(),
                                                          pkt->isSecure());
        if (wb_entry) {
            assert(wb_entry->getNumTargets() == 1);
            PacketPtr wbPkt = wb_entry->getTarget()->pkt;
            assert(wbPkt->isWriteback());

            // SHIN. ADQ
            if(isIOCache){
                if(pkt->cmd == MemCmd::WriteReq || pkt->cmd == MemCmd::WriteLineReq){
                    wbPkt->setDdioPrefetchDestination(pkt->getDdioPrefetchDestination());
                    if(pkt->isDdioPkt()) wbPkt->setDdioPkt();
                    if(pkt->isDdioHeader()) wbPkt->setDdioHeader();
                }
            }

            if (pkt->isCleanEviction()) {
                // The CleanEvict and WritebackClean snoops into other
                // peer caches of the same level while traversing the
                // crossbar. If a copy of the block is found, the
                // packet is deleted in the crossbar. Hence, none of
                // the other upper level caches connected to this
                // cache have the block, so we can clear the
                // BLOCK_CACHED flag in the Writeback if set and
                // discard the CleanEvict by returning true.
                wbPkt->clearBlockCached();

                // A clean evict does not need to access the data array
                lat = calculateTagOnlyLatency(pkt->headerDelay, tag_latency);

                return true;
            } else {
                assert(pkt->cmd == MemCmd::WritebackDirty);
                // Dirty writeback from above trumps our clean
                // writeback... discard here
                // Note: markInService will remove entry from writeback buffer.
                markInService(wb_entry);
                delete wbPkt;
            }
        }
    }

    // The critical latency part of a write depends only on the tag access
    if (pkt->isWrite()) {
        lat = calculateTagOnlyLatency(pkt->headerDelay, tag_latency);
    }

    // Writeback handling is special case.  We can write the block into
    // the cache without having a writeable copy (or any copy at all).
    if (pkt->isWriteback()) {
        assert(blkSize == pkt->getSize());

        // we could get a clean writeback while we are having
        // outstanding accesses to a block, do the simple thing for
        // now and drop the clean writeback so that we do not upset
        // any ordering/decisions about ownership already taken
        if (pkt->cmd == MemCmd::WritebackClean &&
            mshrQueue.findMatch(pkt->getAddr(), pkt->isSecure())) {
            DPRINTF(Cache, "Clean writeback %#llx to block with MSHR, "
                    "dropping\n", pkt->getAddr());

            // A writeback searches for the block, then writes the data.
            // As the writeback is being dropped, the data is not touched,
            // and we just had to wait for the time to find a match in the
            // MSHR. As of now assume a mshr queue search takes as long as
            // a tag lookup for simplicity.
            return true;
        }

        const bool has_old_data = blk && blk->isValid();
        if (!blk) {
            // need to do a replacement
            blk = allocateBlock(pkt, writebacks);
            if (!blk) {
                // no replaceable block available: give up, fwd to next level.
                incMissCount(pkt);
                return false;
            }

            blk->setCoherenceBits(CacheBlk::ReadableBit);
        } else if (compressor) {
            // This is an overwrite to an existing block, therefore we need
            // to check for data expansion (i.e., block was compressed with
            // a smaller size, and now it doesn't fit the entry anymore).
            // If that is the case we might need to evict blocks.
            if (!updateCompressionData(blk, pkt->getConstPtr<uint64_t>(),
                writebacks)) {
                invalidateBlock(blk);
                return false;
            }
        }

        // only mark the block dirty if we got a writeback command,
        // and leave it as is for a clean writeback
        if (pkt->cmd == MemCmd::WritebackDirty) {
            // TODO: the coherent cache can assert that the dirty bit is set
            blk->setCoherenceBits(CacheBlk::DirtyBit);
        }
        // if the packet does not have sharers, it is passing
        // writable, and we got the writeback in Modified or Exclusive
        // state, if not we are in the Owned or Shared state
        if (!pkt->hasSharers()) {
            blk->setCoherenceBits(CacheBlk::WritableBit);
        }
        // nothing else to do; writeback doesn't expect response
        assert(!pkt->needsResponse());

        updateBlockData(blk, pkt, has_old_data);
        DPRINTF(Cache, "%s new state is %s\n", __func__, blk->print());
        incHitCount(pkt);

        // When the packet metadata arrives, the tag lookup will be done while
        // the payload is arriving. Then the block will be ready to access as
        // soon as the fill is done
        blk->setWhenReady(clockEdge(fillLatency) + pkt->headerDelay +
            std::max(cyclesToTicks(tag_latency), (uint64_t)pkt->payloadDelay));

        // SHIN
        if(isIOCache){
            if(pkt->getDdioPrefetchDestination() != -1){
                // Not Works
                blk->setDdioPrefetchDestination(pkt->getDdioPrefetchDestination());
                
            }
        }

        return true;
    } else if (pkt->cmd == MemCmd::CleanEvict) {
        // A CleanEvict does not need to access the data array
        lat = calculateTagOnlyLatency(pkt->headerDelay, tag_latency);

        if (blk) {
            // Found the block in the tags, need to stop CleanEvict from
            // propagating further down the hierarchy. Returning true will
            // treat the CleanEvict like a satisfied write request and delete
            // it.
            return true;
        }
        // We didn't find the block here, propagate the CleanEvict further
        // down the memory hierarchy. Returning false will treat the CleanEvict
        // like a Writeback which could not find a replaceable block so has to
        // go to next level.
        return false;
    } else if (pkt->cmd == MemCmd::WriteClean) {
        // WriteClean handling is a special case. We can allocate a
        // block directly if it doesn't exist and we can update the
        // block immediately. The WriteClean transfers the ownership
        // of the block as well.
        assert(blkSize == pkt->getSize());

        const bool has_old_data = blk && blk->isValid();
        if (!blk) {
            if (pkt->writeThrough()) {
                // if this is a write through packet, we don't try to
                // allocate if the block is not present
                return false;
            } else {
                // a writeback that misses needs to allocate a new block
                // SHIN Ported from base
                blk = allocateBlock(pkt, writebacks, is_ddio);

                if (!blk) {
                    // no replaceable block available: give up, fwd to
                    // next level.
                    incMissCount(pkt);
                    return false;
                }

                blk->setCoherenceBits(CacheBlk::ReadableBit);
            }
        } else if (compressor) {
            // This is an overwrite to an existing block, therefore we need
            // to check for data expansion (i.e., block was compressed with
            // a smaller size, and now it doesn't fit the entry anymore).
            // If that is the case we might need to evict blocks.
            if (!updateCompressionData(blk, pkt->getConstPtr<uint64_t>(),
                writebacks)) {
                invalidateBlock(blk);
                return false;
            }
        }

        // at this point either this is a writeback or a write-through
        // write clean operation and the block is already in this
        // cache, we need to update the data and the block flags
        assert(blk);
        // TODO: the coherent cache can assert that the dirty bit is set
        if (!pkt->writeThrough()) {
            blk->setCoherenceBits(CacheBlk::DirtyBit);
        }
        // nothing else to do; writeback doesn't expect response
        assert(!pkt->needsResponse());

        updateBlockData(blk, pkt, has_old_data);
        DPRINTF(Cache, "%s new state is %s\n", __func__, blk->print());

        incHitCount(pkt);

        // When the packet metadata arrives, the tag lookup will be done while
        // the payload is arriving. Then the block will be ready to access as
        // soon as the fill is done
        blk->setWhenReady(clockEdge(fillLatency) + pkt->headerDelay +
            std::max(cyclesToTicks(tag_latency), (uint64_t)pkt->payloadDelay));

        // SHIN
        if(isIOCache){
            if(pkt->getDdioPrefetchDestination() != -1){
                blk->setDdioPrefetchDestination(pkt->getDdioPrefetchDestination());
                if(pkt->isDdioPkt()) blk->setDdioPkt();
                if(pkt->isDdioHeader()) blk->setDdioHeader();
            }
        }

        // If this a write-through packet it will be sent to cache below
        return !pkt->writeThrough();
    } else if (blk && (pkt->needsWritable() ?
            blk->isSet(CacheBlk::WritableBit) :
            blk->isSet(CacheBlk::ReadableBit))) {
        // OK to satisfy access
        incHitCount(pkt);

        // Calculate access latency based on the need to access the data array
        if (pkt->isRead()) {
            lat = calculateAccessLatency(blk, pkt->headerDelay, tag_latency);

            // When a block is compressed, it must first be decompressed
            // before being read. This adds to the access latency.
            if (compressor) {
                lat += compressor->getDecompressionLatency(blk);
            }
        } else {
            lat = calculateTagOnlyLatency(pkt->headerDelay, tag_latency);
        }

        satisfyRequest(pkt, blk);
        maintainClusivity(pkt->fromCache(), blk);

        return true;
    }

    // Can't satisfy access normally... either no block (blk == nullptr)
    // or have block but need writable

    incMissCount(pkt);

    lat = calculateAccessLatency(blk, pkt->headerDelay, tag_latency);

    if (!blk && pkt->isLLSC() && pkt->isWrite()) {
        // complete miss on store conditional... just give up now
        pkt->req->setExtraData(0);
        return true;
    }

    return false;
}

void
BaseCache::maintainClusivity(bool from_cache, CacheBlk *blk)
{
    if (from_cache && blk && blk->isValid() &&
        !blk->isSet(CacheBlk::DirtyBit) && clusivity == enums::mostly_excl) {
        // if we have responded to a cache, and our block is still
        // valid, but not dirty, and this cache is mostly exclusive
        // with respect to the cache above, drop the block
        invalidateBlock(blk);
    }
}

CacheBlk*
BaseCache::handleFill(PacketPtr pkt, CacheBlk *blk, PacketList &writebacks,
                      bool allocate, bool is_ddio)      // SHIN
{
    assert(pkt->isResponse());
    Addr addr = pkt->getAddr();
    bool is_secure = pkt->isSecure();
    const bool has_old_data = blk && blk->isValid();
    const std::string old_state = blk ? blk->print() : "";

    // When handling a fill, we should have no writes to this line.
    assert(addr == pkt->getBlockAddr(blkSize));
    assert(!writeBuffer.findMatch(addr, is_secure));

    if (!blk) {
        // better have read new data...
        assert(pkt->hasData() || pkt->cmd == MemCmd::InvalidateResp);

        // need to do a replacement if allocating, otherwise we stick
        // with the temporary storage
        // SHIN
        blk = allocate ? allocateBlock(pkt, writebacks, is_ddio) : nullptr;

        if (!blk) {
            // No replaceable block or a mostly exclusive
            // cache... just use temporary storage to complete the
            // current request and then get rid of it
            blk = tempBlock;
            tempBlock->insert(addr, is_secure);
            DPRINTF(Cache, "using temp block for %#llx (%s)\n", addr,
                    is_secure ? "s" : "ns");
        }
    } else {
        // existing block... probably an upgrade
        // don't clear block status... if block is already dirty we
        // don't want to lose that
    }

    // Block is guaranteed to be valid at this point
    assert(blk->isValid());
    assert(blk->isSecure() == is_secure);
    assert(regenerateBlkAddr(blk) == addr);

    blk->setCoherenceBits(CacheBlk::ReadableBit);

    // sanity check for whole-line writes, which should always be
    // marked as writable as part of the fill, and then later marked
    // dirty as part of satisfyRequest
    if (pkt->cmd == MemCmd::InvalidateResp) {
        assert(!pkt->hasSharers());
    }

    // here we deal with setting the appropriate state of the line,
    // and we start by looking at the hasSharers flag, and ignore the
    // cacheResponding flag (normally signalling dirty data) if the
    // packet has sharers, thus the line is never allocated as Owned
    // (dirty but not writable), and always ends up being either
    // Shared, Exclusive or Modified, see Packet::setCacheResponding
    // for more details
    if (!pkt->hasSharers()) {
        // we could get a writable line from memory (rather than a
        // cache) even in a read-only cache, note that we set this bit
        // even for a read-only cache, possibly revisit this decision
        blk->setCoherenceBits(CacheBlk::WritableBit);

        // check if we got this via cache-to-cache transfer (i.e., from a
        // cache that had the block in Modified or Owned state)
        if (pkt->cacheResponding()) {
            // we got the block in Modified state, and invalidated the
            // owners copy
            blk->setCoherenceBits(CacheBlk::DirtyBit);

            chatty_assert(!isReadOnly, "Should never see dirty snoop response "
                          "in read-only cache %s\n", name());

        }
    }

    DPRINTF(Cache, "Block addr %#llx (%s) moving from %s to %s\n",
            addr, is_secure ? "s" : "ns", old_state, blk->print());

    // if we got new data, copy it in (checking for a read response
    // and a response that has data is the same in the end)
    if (pkt->isRead()) {
        // sanity checks
        assert(pkt->hasData());
        assert(pkt->getSize() == blkSize);

        updateBlockData(blk, pkt, has_old_data);
    }
    // The block will be ready when the payload arrives and the fill is done
    blk->setWhenReady(clockEdge(fillLatency) + pkt->headerDelay +
                      pkt->payloadDelay);

    // SHIN. Set ADQ
    if(isIOCache)
    {
        if(pkt->getDdioPrefetchDestination() != -1)
        {
            blk->setDdioPrefetchDestination(pkt->getDdioPrefetchDestination());
            if(pkt->isDdioHeader()) blk->setDdioHeader();
            
            if(pkt->isDdioPkt())
            {
                blk->setDdioPkt();
            }
        }
    }

    return blk;
}

CacheBlk*
BaseCache::allocateBlock(const PacketPtr pkt, PacketList &writebacks, bool is_ddio) // SHIN
{
    // Get address
    const Addr addr = pkt->getAddr();

    // Get secure bit
    const bool is_secure = pkt->isSecure();

    // Block size and compression related access latency. Only relevant if
    // using a compressor, otherwise there is no extra delay, and the block
    // is fully sized
    std::size_t blk_size_bits = blkSize*8;
    Cycles compression_lat = Cycles(0);
    Cycles decompression_lat = Cycles(0);

    // If a compressor is being used, it is called to compress data before
    // insertion. Although in Gem5 the data is stored uncompressed, even if a
    // compressor is used, the compression/decompression methods are called to
    // calculate the amount of extra cycles needed to read or write compressed
    // blocks.
    if (compressor && pkt->hasData()) {
        const auto comp_data = compressor->compress(
            pkt->getConstPtr<uint64_t>(), compression_lat, decompression_lat);
        blk_size_bits = comp_data->getSizeBits();
    }

    // Find replacement victim
    std::vector<CacheBlk*> evict_blks;
    // SHIN. Change for DDIO/IDIO
    // CacheBlk *victim = tags->findVictim(addr, is_secure, blk_size_bits,
    //                                     evict_blks);
    CacheBlk *victim;

    if (is_ddio) {
        victim = tags->findVictimWayPart(addr, is_secure, evict_blks, ddioWayPart);
    } else {
        victim = tags->findVictim(addr, is_secure, blk_size_bits, evict_blks);
    }

    // It is valid to return nullptr if there is no victim
    if (!victim) {
        DPRINTF(CacheRepl, "Cannot find victim for %s\n", pkt->print());
        return nullptr;
    }

    // Print victim block's information
    DPRINTF(CacheRepl, "Replacement victim: %s\n", victim->print());

    // Try to evict blocks; if it fails, give up on allocation
    if (!handleEvictions(evict_blks, writebacks)) {
        DPRINTF(CacheRepl, "Cannot evict blocks for %s\n", pkt->print());
        return nullptr;
    }

    // Insert new block at victimized entry
    tags->insertBlock(pkt, victim);

    // If using a compressor, set compression data. This must be done after
    // insertion, as the compression bit may be set.
    if (compressor) {
        compressor->setSizeBits(victim, blk_size_bits);
        compressor->setDecompressionLatency(victim, decompression_lat);
    }

    // SHIN
    victim->setDdioPrefetchDestination(pkt->getDdioPrefetchDestination());

    return victim;
}

void
BaseCache::invalidateBlock(CacheBlk *blk, bool is_llc_inv) // SHIN.
{
    // If block is still marked as prefetched, then it hasn't been used
    if (blk->wasPrefetched()) {
        prefetcher->prefetchUnused();
    }

    // Notify that the data contents for this address are no longer present
    updateBlockData(blk, nullptr, blk->isValid());

    // If handling a block present in the Tags, let it do its invalidation
    // process, which will update stats and invalidate the block itself
    if (blk != tempBlock) {
        // SHIN
        if (is_llc_inv)
            tags->invalidateDDIO(blk);
        else
            tags->invalidate(blk);
    } else {
        tempBlock->invalidate();
    }
}

void
BaseCache::evictBlock(CacheBlk *blk, PacketList &writebacks)
{
    PacketPtr pkt = evictBlock(blk);
    if (pkt) {
        writebacks.push_back(pkt);
    }
}

PacketPtr
BaseCache::writebackBlk(CacheBlk *blk)
{
    chatty_assert(!isReadOnly || writebackClean,
                  "Writeback from read-only cache");
    assert(blk && blk->isValid() &&
        (blk->isSet(CacheBlk::DirtyBit) || writebackClean));

    stats.writebacks[Request::wbRequestorId]++;

    RequestPtr req = std::make_shared<Request>(
        regenerateBlkAddr(blk), blkSize, 0, Request::wbRequestorId);

    if (blk->isSecure())
        req->setFlags(Request::SECURE);

    req->taskId(blk->getTaskId());

    PacketPtr pkt =
        new Packet(req, blk->isSet(CacheBlk::DirtyBit) ?
                   MemCmd::WritebackDirty : MemCmd::WritebackClean);
    
    // SHIN
    if(isIOCache){
        // SHIN. Adpative-DDIO ADQ
        pkt->setDdioPrefetchDestination(blk->getDdioPrefetchDestination());
        pkt->setBlockIO();
        
        
        if(blk->isDdioPkt()) pkt->setDdioPkt();
        if(blk->isDdioHeader()) pkt->setDdioHeader();

        blk->setDdioPrefetchDestination(-1);
        
    }

    DPRINTF(Cache, "Create Writeback %s writable: %d, dirty: %d\n",
        pkt->print(), blk->isSet(CacheBlk::WritableBit),
        blk->isSet(CacheBlk::DirtyBit));

    if (blk->isSet(CacheBlk::WritableBit)) {
        // not asserting shared means we pass the block in modified
        // state, mark our own block non-writeable
        blk->clearCoherenceBits(CacheBlk::WritableBit);
    } else {
        // we are in the Owned state, tell the receiver
        pkt->setHasSharers();
    }

    // make sure the block is not marked dirty
    blk->clearCoherenceBits(CacheBlk::DirtyBit);

    pkt->allocate();
    pkt->setDataFromBlock(blk->data, blkSize);

    // SHIN
    if (isIOCache)
        pkt->setBlockIO();

    // When a block is compressed, it must first be decompressed before being
    // sent for writeback.
    if (compressor) {
        pkt->payloadDelay = compressor->getDecompressionLatency(blk);
    }

    return pkt;
}

PacketPtr
BaseCache::writecleanBlk(CacheBlk *blk, Request::Flags dest, PacketId id, PortID cpu_side_port_id)
{
    RequestPtr req = std::make_shared<Request>(
        regenerateBlkAddr(blk), blkSize, 0, Request::wbRequestorId);

    if (blk->isSecure()) {
        req->setFlags(Request::SECURE);
    }
    req->taskId(blk->getTaskId());

    PacketPtr pkt = new Packet(req, MemCmd::WriteClean, blkSize, id, cpu_side_port_id);

    if (dest) {
        req->setFlags(dest);
        pkt->setWriteThrough();
    }

    DPRINTF(Cache, "Create %s writable: %d, dirty: %d\n", pkt->print(),
            blk->isSet(CacheBlk::WritableBit), blk->isSet(CacheBlk::DirtyBit));

    if (blk->isSet(CacheBlk::WritableBit)) {
        // not asserting shared means we pass the block in modified
        // state, mark our own block non-writeable
        blk->clearCoherenceBits(CacheBlk::WritableBit);
    } else {
        // we are in the Owned state, tell the receiver
        pkt->setHasSharers();
    }

    // make sure the block is not marked dirty
    blk->clearCoherenceBits(CacheBlk::DirtyBit);

    pkt->allocate();
    pkt->setDataFromBlock(blk->data, blkSize);

    // SHIN
    if (isIOCache)
        pkt->setBlockIO();

    // When a block is compressed, it must first be decompressed before being
    // sent for writeback.
    if (compressor) {
        pkt->payloadDelay = compressor->getDecompressionLatency(blk);
    }

    return pkt;
}


void
BaseCache::memWriteback()
{
    tags->forEachBlk([this](CacheBlk &blk) { writebackVisitor(blk); });
}

void
BaseCache::memInvalidate()
{
    tags->forEachBlk([this](CacheBlk &blk) { invalidateVisitor(blk); });
}

bool
BaseCache::isDirty() const
{
    return tags->anyBlk([](CacheBlk &blk) {
        return blk.isSet(CacheBlk::DirtyBit); });
}

bool
BaseCache::coalesce() const
{
    return writeAllocator && writeAllocator->coalesce();
}

void
BaseCache::writebackVisitor(CacheBlk &blk)
{
    if (blk.isSet(CacheBlk::DirtyBit)) {
        assert(blk.isValid());

        RequestPtr request = std::make_shared<Request>(
            regenerateBlkAddr(&blk), blkSize, 0, Request::funcRequestorId);

        request->taskId(blk.getTaskId());
        if (blk.isSecure()) {
            request->setFlags(Request::SECURE);
        }

        Packet packet(request, MemCmd::WriteReq);
        // SHIN
        if (isIOCache)
            packet.setBlockIO();

        packet.dataStatic(blk.data);

        if (isIOCache && isMultiPort) {
            // Always use the first port
            memSidePortList[0]->sendFunctional(&packet);
        } else {
            memSidePort.sendFunctional(&packet);
        }

        blk.clearCoherenceBits(CacheBlk::DirtyBit);
    }
}

void
BaseCache::invalidateVisitor(CacheBlk &blk)
{
    if (blk.isSet(CacheBlk::DirtyBit))
        warn_once("Invalidating dirty cache lines. " \
                  "Expect things to break.\n");

    if (blk.isValid()) {
        assert(!blk.isSet(CacheBlk::DirtyBit));
        invalidateBlock(&blk);
    }
}

Tick
BaseCache::nextQueueReadyTime() const
{
    Tick nextReady = std::min(mshrQueue.nextReadyTime(),
                              writeBuffer.nextReadyTime());

    // Don't signal prefetch ready time if no MSHRs available
    // Will signal once enoguh MSHRs are deallocated
    if (prefetcher && mshrQueue.canPrefetch() && !isBlocked()) {
        nextReady = std::min(nextReady,
                             prefetcher->nextPrefetchReadyTime());
    }

    return nextReady;
}


bool
BaseCache::sendMSHRQueuePacket(MSHR* mshr)
{
    assert(mshr);

    // use request from 1st target
    PacketPtr tgt_pkt = mshr->getTarget()->pkt;

    DPRINTF(Cache, "%s: MSHR %s\n", __func__, tgt_pkt->print());

    // if the cache is in write coalescing mode or (additionally) in
    // no allocation mode, and we have a write packet with an MSHR
    // that is not a whole-line write (due to incompatible flags etc),
    // then reset the write mode
    if (writeAllocator && writeAllocator->coalesce() && tgt_pkt->isWrite()) {
        if (!mshr->isWholeLineWrite()) {
            // if we are currently write coalescing, hold on the
            // MSHR as many cycles extra as we need to completely
            // write a cache line
            if (writeAllocator->delay(mshr->blkAddr)) {
                Tick delay = blkSize / tgt_pkt->getSize() * clockPeriod();
                DPRINTF(CacheVerbose, "Delaying pkt %s %llu ticks to allow "
                        "for write coalescing\n", tgt_pkt->print(), delay);
                mshrQueue.delay(mshr, delay);
                return false;
            } else {
                writeAllocator->reset();
            }
        } else {
            writeAllocator->resetDelay(mshr->blkAddr);
        }
    }

    CacheBlk *blk = tags->findBlock(mshr->blkAddr, mshr->isSecure);

    // either a prefetch that is not present upstream, or a normal
    // MSHR request, proceed to get the packet to send downstream
    PacketPtr pkt = createMissPacket(tgt_pkt, blk, mshr->needsWritable(),
                                     mshr->isWholeLineWrite());

    mshr->isForward = (pkt == nullptr);

    if (mshr->isForward) {
        // not a cache block request, but a response is expected
        // make copy of current packet to forward, keep current
        // copy for response handling
        pkt = new Packet(tgt_pkt, false, true);
        assert(!pkt->isWrite());
    }

    // play it safe and append (rather than set) the sender state,
    // as forwarded packets may already have existing state
    pkt->pushSenderState(mshr);

    if (pkt->isClean() && blk && blk->isSet(CacheBlk::DirtyBit)) {
        // A cache clean opearation is looking for a dirty block. Mark
        // the packet so that the destination xbar can determine that
        // there will be a follow-up write packet as well.
        pkt->setSatisfied();
    }

    bool success = false;
    if (isIOCache && isMultiPort) {
        if (iocacheDistributeReq) {
            success = memSidePortList[currentSendPortIdx]->sendTimingReq(pkt);
        } else {
            success = memSidePortList[0]->sendTimingReq(pkt);
        }
    } else {
        success = memSidePort.sendTimingReq(pkt);
    }

    if (!success) {
        // we are awaiting a retry, but we
        // delete the packet and will be creating a new packet
        // when we get the opportunity
        delete pkt;

        // note that we have now masked any requestBus and
        // schedSendEvent (we will wait for a retry before
        // doing anything), and this is so even if we do not
        // care about this packet and might override it before
        // it gets retried
        return true;
    } else {
        // As part of the call to sendTimingReq the packet is
        // forwarded to all neighbouring caches (and any caches
        // above them) as a snoop. Thus at this point we know if
        // any of the neighbouring caches are responding, and if
        // so, we know it is dirty, and we can determine if it is
        // being passed as Modified, making our MSHR the ordering
        // point
        bool pending_modified_resp = !pkt->hasSharers() &&
            pkt->cacheResponding();
        markInService(mshr, pending_modified_resp);

        if (pkt->isClean() && blk && blk->isSet(CacheBlk::DirtyBit)) {
            // A cache clean opearation is looking for a dirty
            // block. If a dirty block is encountered a WriteClean
            // will update any copies to the path to the memory
            // until the point of reference.
            DPRINTF(CacheVerbose, "%s: packet %s found block: %s\n",
                    __func__, pkt->print(), blk->print());
            PacketPtr wb_pkt = writecleanBlk(blk, pkt->req->getDest(),
                                             pkt->id, pkt->cpu_side_port_id);
            PacketList writebacks;
            writebacks.push_back(wb_pkt);
            doWritebacks(writebacks, 0);
        }

        return false;
    }
}

bool
BaseCache::sendWriteQueuePacket(WriteQueueEntry* wq_entry)
{
    assert(wq_entry);

    // always a single target for write queue entries
    PacketPtr tgt_pkt = wq_entry->getTarget()->pkt;

    DPRINTF(Cache, "%s: write %s\n", __func__, tgt_pkt->print());
    
    bool success = false;
    if (isIOCache && isMultiPort) {
        if (iocacheDistributeReq) {
            success = memSidePortList[currentSendPortIdx]->sendTimingReq(tgt_pkt);
        } else {
            success = memSidePortList[0]->sendTimingReq(tgt_pkt);
        }
    } else {
        success = memSidePort.sendTimingReq(tgt_pkt);
    }
    // forward as is, both for evictions and uncacheable writes
    if (!success) {
        // note that we have now masked any requestBus and
        // schedSendEvent (we will wait for a retry before
        // doing anything), and this is so even if we do not
        // care about this packet and might override it before
        // it gets retried
        return true;
    } else {
        markInService(wq_entry);
        return false;
    }
}

void
BaseCache::serialize(CheckpointOut &cp) const
{
    bool dirty(isDirty());

    if (dirty) {
        warn("*** The cache still contains dirty data. ***\n");
        warn("    Make sure to drain the system using the correct flags.\n");
        warn("    This checkpoint will not restore correctly " \
             "and dirty data in the cache will be lost!\n");
    }

    // Since we don't checkpoint the data in the cache, any dirty data
    // will be lost when restoring from a checkpoint of a system that
    // wasn't drained properly. Flag the checkpoint as invalid if the
    // cache contains dirty data.
    bool bad_checkpoint(dirty);
    SERIALIZE_SCALAR(bad_checkpoint);
}

void
BaseCache::unserialize(CheckpointIn &cp)
{
    bool bad_checkpoint;
    UNSERIALIZE_SCALAR(bad_checkpoint);
    if (bad_checkpoint) {
        fatal("Restoring from checkpoints with dirty caches is not "
              "supported in the classic memory system. Please remove any "
              "caches or drain them properly before taking checkpoints.\n");
    }
}


BaseCache::CacheCmdStats::CacheCmdStats(BaseCache &c,
                                        const std::string &name)
    : statistics::Group(&c, name.c_str()), cache(c),
      ADD_STAT(hits, statistics::units::Count::get(),
               ("number of " + name + " hits").c_str()),
      ADD_STAT(misses, statistics::units::Count::get(),
               ("number of " + name + " misses").c_str()),
      ADD_STAT(missLatency, statistics::units::Tick::get(),
               ("number of " + name + " miss ticks").c_str()),
      ADD_STAT(accesses, statistics::units::Count::get(),
               ("number of " + name + " accesses(hits+misses)").c_str()),
      ADD_STAT(missRate, statistics::units::Ratio::get(),
               ("miss rate for " + name + " accesses").c_str()),
      ADD_STAT(avgMissLatency, statistics::units::Rate<
                    statistics::units::Tick, statistics::units::Count>::get(),
               ("average " + name + " miss latency").c_str()),
      ADD_STAT(mshrHits, statistics::units::Count::get(),
               ("number of " + name + " MSHR hits").c_str()),
      ADD_STAT(mshrMisses, statistics::units::Count::get(),
               ("number of " + name + " MSHR misses").c_str()),
      ADD_STAT(mshrUncacheable, statistics::units::Count::get(),
               ("number of " + name + " MSHR uncacheable").c_str()),
      ADD_STAT(mshrMissLatency, statistics::units::Tick::get(),
               ("number of " + name + " MSHR miss ticks").c_str()),
      ADD_STAT(mshrUncacheableLatency, statistics::units::Tick::get(),
               ("number of " + name + " MSHR uncacheable ticks").c_str()),
      ADD_STAT(mshrMissRate, statistics::units::Ratio::get(),
               ("mshr miss rate for " + name + " accesses").c_str()),
      ADD_STAT(avgMshrMissLatency, statistics::units::Rate<
                    statistics::units::Tick, statistics::units::Count>::get(),
               ("average " + name + " mshr miss latency").c_str()),
      ADD_STAT(avgMshrUncacheableLatency, statistics::units::Rate<
                    statistics::units::Tick, statistics::units::Count>::get(),
               ("average " + name + " mshr uncacheable latency").c_str())
{
}

void
BaseCache::CacheCmdStats::regStatsFromParent()
{
    using namespace statistics;

    statistics::Group::regStats();
    System *system = cache.system;
    const auto max_requestors = system->maxRequestors();

    hits
        .init(max_requestors)
        .flags(total | nozero | nonan)
        ;
    for (int i = 0; i < max_requestors; i++) {
        hits.subname(i, system->getRequestorName(i));
    }

    // Miss statistics
    misses
        .init(max_requestors)
        .flags(total | nozero | nonan)
        ;
    for (int i = 0; i < max_requestors; i++) {
        misses.subname(i, system->getRequestorName(i));
    }

    // Miss latency statistics
    missLatency
        .init(max_requestors)
        .flags(total | nozero | nonan)
        ;
    for (int i = 0; i < max_requestors; i++) {
        missLatency.subname(i, system->getRequestorName(i));
    }

    // access formulas
    accesses.flags(total | nozero | nonan);
    accesses = hits + misses;
    for (int i = 0; i < max_requestors; i++) {
        accesses.subname(i, system->getRequestorName(i));
    }

    // miss rate formulas
    missRate.flags(total | nozero | nonan);
    missRate = misses / accesses;
    for (int i = 0; i < max_requestors; i++) {
        missRate.subname(i, system->getRequestorName(i));
    }

    // miss latency formulas
    avgMissLatency.flags(total | nozero | nonan);
    avgMissLatency = missLatency / misses;
    for (int i = 0; i < max_requestors; i++) {
        avgMissLatency.subname(i, system->getRequestorName(i));
    }

    // MSHR statistics
    // MSHR hit statistics
    mshrHits
        .init(max_requestors)
        .flags(total | nozero | nonan)
        ;
    for (int i = 0; i < max_requestors; i++) {
        mshrHits.subname(i, system->getRequestorName(i));
    }

    // MSHR miss statistics
    mshrMisses
        .init(max_requestors)
        .flags(total | nozero | nonan)
        ;
    for (int i = 0; i < max_requestors; i++) {
        mshrMisses.subname(i, system->getRequestorName(i));
    }

    // MSHR miss latency statistics
    mshrMissLatency
        .init(max_requestors)
        .flags(total | nozero | nonan)
        ;
    for (int i = 0; i < max_requestors; i++) {
        mshrMissLatency.subname(i, system->getRequestorName(i));
    }

    // MSHR uncacheable statistics
    mshrUncacheable
        .init(max_requestors)
        .flags(total | nozero | nonan)
        ;
    for (int i = 0; i < max_requestors; i++) {
        mshrUncacheable.subname(i, system->getRequestorName(i));
    }

    // MSHR miss latency statistics
    mshrUncacheableLatency
        .init(max_requestors)
        .flags(total | nozero | nonan)
        ;
    for (int i = 0; i < max_requestors; i++) {
        mshrUncacheableLatency.subname(i, system->getRequestorName(i));
    }

    // MSHR miss rate formulas
    mshrMissRate.flags(total | nozero | nonan);
    mshrMissRate = mshrMisses / accesses;

    for (int i = 0; i < max_requestors; i++) {
        mshrMissRate.subname(i, system->getRequestorName(i));
    }

    // mshrMiss latency formulas
    avgMshrMissLatency.flags(total | nozero | nonan);
    avgMshrMissLatency = mshrMissLatency / mshrMisses;
    for (int i = 0; i < max_requestors; i++) {
        avgMshrMissLatency.subname(i, system->getRequestorName(i));
    }

    // mshrUncacheable latency formulas
    avgMshrUncacheableLatency.flags(total | nozero | nonan);
    avgMshrUncacheableLatency = mshrUncacheableLatency / mshrUncacheable;
    for (int i = 0; i < max_requestors; i++) {
        avgMshrUncacheableLatency.subname(i, system->getRequestorName(i));
    }
}

BaseCache::CacheStats::CacheStats(BaseCache &c)
    : statistics::Group(&c), cache(c),

    ADD_STAT(demandHits, statistics::units::Count::get(),
             "number of demand (read+write) hits"),
    ADD_STAT(overallHits, statistics::units::Count::get(),
             "number of overall hits"),
    ADD_STAT(demandMisses, statistics::units::Count::get(),
             "number of demand (read+write) misses"),
    ADD_STAT(overallMisses, statistics::units::Count::get(),
             "number of overall misses"),
    ADD_STAT(demandMissLatency, statistics::units::Tick::get(),
             "number of demand (read+write) miss ticks"),
    ADD_STAT(overallMissLatency, statistics::units::Tick::get(),
             "number of overall miss ticks"),
    ADD_STAT(demandAccesses, statistics::units::Count::get(),
             "number of demand (read+write) accesses"),
    ADD_STAT(overallAccesses, statistics::units::Count::get(),
             "number of overall (read+write) accesses"),
    ADD_STAT(demandMissRate, statistics::units::Ratio::get(),
             "miss rate for demand accesses"),
    ADD_STAT(overallMissRate, statistics::units::Ratio::get(),
             "miss rate for overall accesses"),
    ADD_STAT(demandAvgMissLatency, statistics::units::Rate<
                statistics::units::Cycle, statistics::units::Count>::get(),
             "average overall miss latency"),
    ADD_STAT(overallAvgMissLatency, statistics::units::Rate<
                statistics::units::Cycle, statistics::units::Count>::get(),
             "average overall miss latency"),
    ADD_STAT(blockedCycles, statistics::units::Cycle::get(),
            "number of cycles access was blocked"),
    ADD_STAT(blockedCauses, statistics::units::Count::get(),
            "number of times access was blocked"),
    ADD_STAT(avgBlocked, statistics::units::Rate<
                statistics::units::Cycle, statistics::units::Count>::get(),
             "average number of cycles each access was blocked"),
    ADD_STAT(writebacks, statistics::units::Count::get(),
             "number of writebacks"),
    ADD_STAT(demandMshrHits, statistics::units::Count::get(),
             "number of demand (read+write) MSHR hits"),
    ADD_STAT(overallMshrHits, statistics::units::Count::get(),
             "number of overall MSHR hits"),
    ADD_STAT(demandMshrMisses, statistics::units::Count::get(),
             "number of demand (read+write) MSHR misses"),
    ADD_STAT(overallMshrMisses, statistics::units::Count::get(),
            "number of overall MSHR misses"),
    ADD_STAT(overallMshrUncacheable, statistics::units::Count::get(),
             "number of overall MSHR uncacheable misses"),
    ADD_STAT(demandMshrMissLatency, statistics::units::Tick::get(),
             "number of demand (read+write) MSHR miss ticks"),
    ADD_STAT(overallMshrMissLatency, statistics::units::Tick::get(),
             "number of overall MSHR miss ticks"),
    ADD_STAT(overallMshrUncacheableLatency, statistics::units::Tick::get(),
             "number of overall MSHR uncacheable ticks"),
    ADD_STAT(demandMshrMissRate, statistics::units::Ratio::get(),
             "mshr miss ratio for demand accesses"),
    ADD_STAT(overallMshrMissRate, statistics::units::Ratio::get(),
             "mshr miss ratio for overall accesses"),
    ADD_STAT(demandAvgMshrMissLatency, statistics::units::Rate<
                statistics::units::Cycle, statistics::units::Count>::get(),
             "average overall mshr miss latency"),
    ADD_STAT(overallAvgMshrMissLatency, statistics::units::Rate<
                statistics::units::Cycle, statistics::units::Count>::get(),
             "average overall mshr miss latency"),
    ADD_STAT(overallAvgMshrUncacheableLatency, statistics::units::Rate<
                statistics::units::Cycle, statistics::units::Count>::get(),
             "average overall mshr uncacheable latency"),
    ADD_STAT(replacements, statistics::units::Count::get(),
             "number of replacements"),
    ADD_STAT(dataExpansions, statistics::units::Count::get(),
             "number of data expansions"),
    ADD_STAT(dataContractions, statistics::units::Count::get(),
             "number of data contractions"),
    ADD_STAT(iommuRtPerPacketApplies, statistics::units::Count::get(),
             "per-packet IOMMU round-trip charges (one per marked "
             "packet/transfer; 0 unless per-packet mode enabled)"),
    cmd(MemCmd::NUM_MEM_CMDS)
{
    for (int idx = 0; idx < MemCmd::NUM_MEM_CMDS; ++idx)
        cmd[idx].reset(new CacheCmdStats(c, MemCmd(idx).toString()));
}

void
BaseCache::CacheStats::regStats()
{
    using namespace statistics;

    statistics::Group::regStats();

    System *system = cache.system;
    const auto max_requestors = system->maxRequestors();

    for (auto &cs : cmd)
        cs->regStatsFromParent();

// These macros make it easier to sum the right subset of commands and
// to change the subset of commands that are considered "demand" vs
// "non-demand"
#define SUM_DEMAND(s)                                                   \
    (cmd[MemCmd::ReadReq]->s + cmd[MemCmd::WriteReq]->s +               \
     cmd[MemCmd::WriteLineReq]->s + cmd[MemCmd::ReadExReq]->s +         \
     cmd[MemCmd::ReadCleanReq]->s + cmd[MemCmd::ReadSharedReq]->s)

// should writebacks be included here?  prior code was inconsistent...
#define SUM_NON_DEMAND(s)                                       \
    (cmd[MemCmd::SoftPFReq]->s + cmd[MemCmd::HardPFReq]->s +    \
     cmd[MemCmd::SoftPFExReq]->s)

    demandHits.flags(total | nozero | nonan);
    demandHits = SUM_DEMAND(hits);
    for (int i = 0; i < max_requestors; i++) {
        demandHits.subname(i, system->getRequestorName(i));
    }

    overallHits.flags(total | nozero | nonan);
    overallHits = demandHits + SUM_NON_DEMAND(hits);
    for (int i = 0; i < max_requestors; i++) {
        overallHits.subname(i, system->getRequestorName(i));
    }

    demandMisses.flags(total | nozero | nonan);
    demandMisses = SUM_DEMAND(misses);
    for (int i = 0; i < max_requestors; i++) {
        demandMisses.subname(i, system->getRequestorName(i));
    }

    overallMisses.flags(total | nozero | nonan);
    overallMisses = demandMisses + SUM_NON_DEMAND(misses);
    for (int i = 0; i < max_requestors; i++) {
        overallMisses.subname(i, system->getRequestorName(i));
    }

    demandMissLatency.flags(total | nozero | nonan);
    demandMissLatency = SUM_DEMAND(missLatency);
    for (int i = 0; i < max_requestors; i++) {
        demandMissLatency.subname(i, system->getRequestorName(i));
    }

    overallMissLatency.flags(total | nozero | nonan);
    overallMissLatency = demandMissLatency + SUM_NON_DEMAND(missLatency);
    for (int i = 0; i < max_requestors; i++) {
        overallMissLatency.subname(i, system->getRequestorName(i));
    }

    demandAccesses.flags(total | nozero | nonan);
    demandAccesses = demandHits + demandMisses;
    for (int i = 0; i < max_requestors; i++) {
        demandAccesses.subname(i, system->getRequestorName(i));
    }

    overallAccesses.flags(total | nozero | nonan);
    overallAccesses = overallHits + overallMisses;
    for (int i = 0; i < max_requestors; i++) {
        overallAccesses.subname(i, system->getRequestorName(i));
    }

    demandMissRate.flags(total | nozero | nonan);
    demandMissRate = demandMisses / demandAccesses;
    for (int i = 0; i < max_requestors; i++) {
        demandMissRate.subname(i, system->getRequestorName(i));
    }

    overallMissRate.flags(total | nozero | nonan);
    overallMissRate = overallMisses / overallAccesses;
    for (int i = 0; i < max_requestors; i++) {
        overallMissRate.subname(i, system->getRequestorName(i));
    }

    demandAvgMissLatency.flags(total | nozero | nonan);
    demandAvgMissLatency = demandMissLatency / demandMisses;
    for (int i = 0; i < max_requestors; i++) {
        demandAvgMissLatency.subname(i, system->getRequestorName(i));
    }

    overallAvgMissLatency.flags(total | nozero | nonan);
    overallAvgMissLatency = overallMissLatency / overallMisses;
    for (int i = 0; i < max_requestors; i++) {
        overallAvgMissLatency.subname(i, system->getRequestorName(i));
    }

    blockedCycles.init(NUM_BLOCKED_CAUSES);
    blockedCycles
        .subname(Blocked_NoMSHRs, "no_mshrs")
        .subname(Blocked_NoWBBuffers, "no_wb_buffers")
        .subname(Blocked_NoTargets, "no_targets")
        ;


    blockedCauses.init(NUM_BLOCKED_CAUSES);
    blockedCauses
        .subname(Blocked_NoMSHRs, "no_mshrs")
        .subname(Blocked_NoWBBuffers, "no_wb_buffers")
        .subname(Blocked_NoTargets, "no_targets")
        ;

    avgBlocked
        .subname(Blocked_NoMSHRs, "no_mshrs")
        .subname(Blocked_NoWBBuffers, "no_wb_buffers")
        .subname(Blocked_NoTargets, "no_targets")
        ;
    avgBlocked = blockedCycles / blockedCauses;

    writebacks
        .init(max_requestors)
        .flags(total | nozero | nonan)
        ;
    for (int i = 0; i < max_requestors; i++) {
        writebacks.subname(i, system->getRequestorName(i));
    }

    demandMshrHits.flags(total | nozero | nonan);
    demandMshrHits = SUM_DEMAND(mshrHits);
    for (int i = 0; i < max_requestors; i++) {
        demandMshrHits.subname(i, system->getRequestorName(i));
    }

    overallMshrHits.flags(total | nozero | nonan);
    overallMshrHits = demandMshrHits + SUM_NON_DEMAND(mshrHits);
    for (int i = 0; i < max_requestors; i++) {
        overallMshrHits.subname(i, system->getRequestorName(i));
    }

    demandMshrMisses.flags(total | nozero | nonan);
    demandMshrMisses = SUM_DEMAND(mshrMisses);
    for (int i = 0; i < max_requestors; i++) {
        demandMshrMisses.subname(i, system->getRequestorName(i));
    }

    overallMshrMisses.flags(total | nozero | nonan);
    overallMshrMisses = demandMshrMisses + SUM_NON_DEMAND(mshrMisses);
    for (int i = 0; i < max_requestors; i++) {
        overallMshrMisses.subname(i, system->getRequestorName(i));
    }

    demandMshrMissLatency.flags(total | nozero | nonan);
    demandMshrMissLatency = SUM_DEMAND(mshrMissLatency);
    for (int i = 0; i < max_requestors; i++) {
        demandMshrMissLatency.subname(i, system->getRequestorName(i));
    }

    overallMshrMissLatency.flags(total | nozero | nonan);
    overallMshrMissLatency =
        demandMshrMissLatency + SUM_NON_DEMAND(mshrMissLatency);
    for (int i = 0; i < max_requestors; i++) {
        overallMshrMissLatency.subname(i, system->getRequestorName(i));
    }

    overallMshrUncacheable.flags(total | nozero | nonan);
    overallMshrUncacheable =
        SUM_DEMAND(mshrUncacheable) + SUM_NON_DEMAND(mshrUncacheable);
    for (int i = 0; i < max_requestors; i++) {
        overallMshrUncacheable.subname(i, system->getRequestorName(i));
    }


    overallMshrUncacheableLatency.flags(total | nozero | nonan);
    overallMshrUncacheableLatency =
        SUM_DEMAND(mshrUncacheableLatency) +
        SUM_NON_DEMAND(mshrUncacheableLatency);
    for (int i = 0; i < max_requestors; i++) {
        overallMshrUncacheableLatency.subname(i, system->getRequestorName(i));
    }

    demandMshrMissRate.flags(total | nozero | nonan);
    demandMshrMissRate = demandMshrMisses / demandAccesses;
    for (int i = 0; i < max_requestors; i++) {
        demandMshrMissRate.subname(i, system->getRequestorName(i));
    }

    overallMshrMissRate.flags(total | nozero | nonan);
    overallMshrMissRate = overallMshrMisses / overallAccesses;
    for (int i = 0; i < max_requestors; i++) {
        overallMshrMissRate.subname(i, system->getRequestorName(i));
    }

    demandAvgMshrMissLatency.flags(total | nozero | nonan);
    demandAvgMshrMissLatency = demandMshrMissLatency / demandMshrMisses;
    for (int i = 0; i < max_requestors; i++) {
        demandAvgMshrMissLatency.subname(i, system->getRequestorName(i));
    }

    overallAvgMshrMissLatency.flags(total | nozero | nonan);
    overallAvgMshrMissLatency = overallMshrMissLatency / overallMshrMisses;
    for (int i = 0; i < max_requestors; i++) {
        overallAvgMshrMissLatency.subname(i, system->getRequestorName(i));
    }

    overallAvgMshrUncacheableLatency.flags(total | nozero | nonan);
    overallAvgMshrUncacheableLatency =
        overallMshrUncacheableLatency / overallMshrUncacheable;
    for (int i = 0; i < max_requestors; i++) {
        overallAvgMshrUncacheableLatency.subname(i,
            system->getRequestorName(i));
    }

    dataExpansions.flags(nozero | nonan);
    dataContractions.flags(nozero | nonan);
}

void
BaseCache::regProbePoints()
{
    ppHit = new ProbePointArg<PacketPtr>(this->getProbeManager(), "Hit");
    ppMiss = new ProbePointArg<PacketPtr>(this->getProbeManager(), "Miss");
    ppFill = new ProbePointArg<PacketPtr>(this->getProbeManager(), "Fill");
    ppDdioHint = new ProbePointArg<PacketPtr>(this->getProbeManager(), "DdioHint"); // SHIN
    ppDataUpdate =
        new ProbePointArg<DataUpdate>(this->getProbeManager(), "Data Update");
}

///////////////
//
// CpuSidePort
//
///////////////
bool
BaseCache::CpuSidePort::recvTimingSnoopResp(PacketPtr pkt)
{
    // Snoops shouldn't happen when bypassing caches
    assert(!cache->system->bypassCaches());

    assert(pkt->isResponse());

    // Express snoop responses from requestor to responder, e.g., from L1 to L2
    cache->recvTimingSnoopResp(pkt);
    return true;
}

bool
BaseCache::CpuSidePort::isTimingReqAcceptable(PacketPtr pkt)
{
    // Just check only the packet is acceptable or not.
    // Not setting mustSendRetry here.
    if (cache->system->bypassCaches() || pkt->isExpressSnoop()) {
        // always let express snoop packets through even if blocked
        return true;
    } else if (blocked || mustSendRetry) {
        // either already committed to send a retry, or blocked
        return false;
    }
    // not blocked, so we can send the packet
    return true;
}

bool
BaseCache::CpuSidePort::tryTiming(PacketPtr pkt)
{
    if (cache->system->bypassCaches() || pkt->isExpressSnoop()) {
        // always let express snoop packets through even if blocked
        return true;
    } else if (blocked || mustSendRetry) {
        // either already committed to send a retry, or blocked
        mustSendRetry = true;
        return false;
    }
    mustSendRetry = false;
    return true;
}

bool
BaseCache::CpuSidePort::recvTimingReq(PacketPtr pkt)
{
    assert(pkt->isRequest());

    if (cache->system->bypassCaches()) {
        // Just forward the packet if caches are disabled.
        // @todo This should really enqueue the packet rather
        if (cache->isIOCache && cache->isMultiPort) {
            // Always use the first port for IO cache
            GEM5_VAR_USED bool success = cache->memSidePortList[0]->sendTimingReq(pkt);
            assert(success);
        } else {
            GEM5_VAR_USED bool success = cache->memSidePort.sendTimingReq(pkt);
            assert(success);
        }
        return true;
    } else if (tryTiming(pkt)) {
        if (cache->isLLC && cache->isMultiPort) {
            assert(id != InvalidPortID);
            if (pkt->cpu_side_port_id == InvalidPortID) {
                pkt->cpu_side_port_id = id;
            } else {
                assert(pkt->cpu_side_port_id == id);
            }
            cache->recvTimingReq(pkt, id);
        } else {
            if (cache->isIOCache) {
            }
            cache->recvTimingReq(pkt);
        }
        return true;
    }
    return false;
}

Tick
BaseCache::CpuSidePort::recvAtomic(PacketPtr pkt)
{
    if (cache->system->bypassCaches()) {
        if (cache->isIOCache && cache->isMultiPort) {
            // Always use the first port for IO cache
            return cache->memSidePortList[0]->sendAtomic(pkt);
        } else {
            // Forward the request if the system is in cache bypass mode.
            return cache->memSidePort.sendAtomic(pkt);
        }
    } else {
        return cache->recvAtomic(pkt);
    }
}

void
BaseCache::CpuSidePort::recvFunctional(PacketPtr pkt)
{
    if (cache->system->bypassCaches()) {
        if (cache->isIOCache && cache->isMultiPort) {
            // Always use the first port for IO cache
            cache->memSidePortList[0]->sendFunctional(pkt);
        } else {
            // The cache should be flushed if we are in cache bypass mode,
            // so we don't need to check if we need to update anything.
            cache->memSidePort.sendFunctional(pkt);
        }
        return;
    }

    if (cache->isLLC && cache->isMultiPort) {
        // JM - set cpu_port_id in pkt
        assert(id != InvalidPortID);
        if (pkt->cpu_side_port_id == InvalidPortID) {
            pkt->cpu_side_port_id = id;
        } else {
            assert(pkt->cpu_side_port_id == id);
        }
    }

    // functional request
    cache->functionalAccess(pkt, true);
}

AddrRangeList
BaseCache::CpuSidePort::getAddrRanges() const
{   
    // JM - multiport cache
    if (cache->isLLC && cache->isMultiPort) {
        assert(id != InvalidPortID);
        return cache->getAddrRanges(id);
    } else {
        // JM - single port cache. InvalidPortID is meaningless
        return cache->getAddrRanges(InvalidPortID);
    }
}


BaseCache::
CpuSidePort::CpuSidePort(const std::string &_name, BaseCache *_cache,
                         const std::string &_label, PortID _id)
    : CacheResponsePort(_name, _cache, _label), cache(_cache), id(_id)
{
}

///////////////
//
// MemSidePort
//
///////////////
bool
BaseCache::MemSidePort::recvTimingResp(PacketPtr pkt)
{
    cache->recvTimingResp(pkt);
    return true;
}

// Express snooping requests to memside port
void
BaseCache::MemSidePort::recvTimingSnoopReq(PacketPtr pkt)
{
    // Snoops shouldn't happen when bypassing caches
    assert(!cache->system->bypassCaches());

    if (cache->isIOCache && cache->isMultiPort) {
        // If this is an IO cache with multiple ports,
        // recvTimingSnoopReq only when port id is 0
        // To prevent multiple ports from receiving the same snoop request
        if (id != 0) {
            // If this is not the first port, just return
            return;
        } else {
            cache->recvTimingSnoopReq(pkt);
        }
    } else {
        // handle snooping requests
        cache->recvTimingSnoopReq(pkt);
    }
}

Tick
BaseCache::MemSidePort::recvAtomicSnoop(PacketPtr pkt)
{
    // Snoops shouldn't happen when bypassing caches
    assert(!cache->system->bypassCaches());
    if (cache->isIOCache && cache->isMultiPort) {
        // If this is an IO cache with multiple ports,
        // recvAtomicSnoop only when port id is 0
        // To prevent multiple ports from receiving the same snoop request
        if (id != 0) {
            // If this is not the first port, just return
            return 0;
        } else {
            return cache->recvAtomicSnoop(pkt);
        }
    } else {
        return cache->recvAtomicSnoop(pkt);
    }
}

void
BaseCache::MemSidePort::recvFunctionalSnoop(PacketPtr pkt)
{
    // Snoops shouldn't happen when bypassing caches
    assert(!cache->system->bypassCaches());

    if (cache->isIOCache && cache->isMultiPort) {
        // If this is an IO cache with multiple ports,
        // recvFunctionalSnoop only when port id is 0
        // To prevent multiple ports from receiving the same snoop request
        if (id != 0) {
            // If this is not the first port, just return
            return;
        } else {
            // If this is the first port, handle functional snoop
            // requests
            cache->functionalAccess(pkt, false);
        }
    } else {
        // functional snoop (note that in contrast to atomic we don't have
        // a specific functionalSnoop method, as they have the same
        // behaviour regardless)
        cache->functionalAccess(pkt, false);
    }
}

void
BaseCache::CacheReqPacketQueue::sendDeferredPacket()
{
    // === IOCache distribute mode: round-robin across multiple mem_side ports ===
    if (cache.isIOCache && cache.iocacheDistributeReq) {
        // port 1~7에서 retry 해제로 호출된 경우 → port 0에 위임
        if (ownerPortId != InvalidPortID && ownerPortId != 0) {
            cache.portWaitingOnRetry[ownerPortId] = false;
            cache.memSidePortList[0]->schedSendEvent(cache.clockEdge());
            return;
        }

        // [Patch 1] port 0 자신의 retry 상태 클리어 (recvReqRetry로 호출된 경우)
        if (ownerPortId == 0) {
            cache.portWaitingOnRetry[0] = false;
        }

        // port 0에서 실행: available port에 대해 request 분배
        uint32_t numPorts = cache.memSidePortList.size();
        bool anySent = false;
        bool anyEntryRemaining = true;

        for (uint32_t attempt = 0; attempt < numPorts && anyEntryRemaining;
             attempt++) {
            uint32_t portIdx = cache.nextDistributePortIdx;

            // 이 port가 retry 대기 중이면 skip
            if (cache.portWaitingOnRetry[portIdx]) {
                cache.nextDistributePortIdx = (portIdx + 1) % numPorts;
                continue;
            }

            // 다음 전송할 entry 가져오기
            std::pair<QueueEntry*, bool> entryPair =
                cache.getNextQueueEntry();
            QueueEntry* entry = entryPair.first;
            bool isMSHREntry = entryPair.second;

            if (!entry) {
                anyEntryRemaining = false;
                break;
            }

            // snoop conflict 체크
            if (checkConflictingSnoop(entry->getTarget()->pkt)) {
                break;
            }

            // 이 entry를 portIdx로 전송
            cache.currentSendPortIdx = portIdx;
            bool retry = entry->sendPacket(cache);

            if (retry) {
                cache.portWaitingOnRetry[portIdx] = true;
                // Sync with PacketQueue::waitingOnRetry so retry() passes
                cache.memSidePortList[portIdx]->reqQueueSetWaitingOnRetry(true);
                cache.nextDistributePortIdx = (portIdx + 1) % numPorts;
                break;  // [Patch 2] entry 중복 전송 방지 — 같은 entry 재선택 방지
            }

            anySent = true;
            cache.mshrScheduled = isMSHREntry;
            cache.nextDistributePortIdx = (portIdx + 1) % numPorts;
        }

        // 아직 보낼 entry가 있으면 다음 cycle 스케줄
        if (anySent && anyEntryRemaining) {
            schedSendEvent(cache.nextQueueReadyTime());
        }
        return;
    }
    // === END IOCache distribute mode ===

    // sanity check
    assert(!waitingOnRetry);

    // there should never be any deferred request packets in the
    // queue, instead we resly on the cache to provide the packets
    // from the MSHR queue or write queue
    assert(deferredPacketReadyTime() == MaxTick);

    // check for request packets (requests & writebacks)
    std::pair<QueueEntry*, bool> entryPair = cache.getNextQueueEntry();
    QueueEntry* entry = entryPair.first;
    bool isMSHREntry = entryPair.second;

    if (!entry) {
        // can happen if e.g. we attempt a writeback and fail, but
        // before the retry, the writeback is eliminated because
        // we snoop another cache's ReadEx.
    } else {
        // let our snoop responses go first if there are responses to
        // the same addresses
        if (checkConflictingSnoop(entry->getTarget()->pkt)) {
            return;
        }
        waitingOnRetry = entry->sendPacket(cache);
    }

    // if we succeeded and are not waiting for a retry, schedule the
    // next send considering when the next queue is ready, note that
    // snoop responses have their own packet queue and thus schedule
    // their own events
    if (!waitingOnRetry) {
        // If success, update mshrScheduled variable
        if (isMSHREntry) {
            cache.mshrScheduled = true;
        } else {
            cache.mshrScheduled = false;
        }
        schedSendEvent(cache.nextQueueReadyTime());
    }
}

BaseCache::MemSidePort::MemSidePort(const std::string &_name,
                                    BaseCache *_cache,
                                    const std::string &_label, 
                                    PortID _id)
    : CacheRequestPort(_name, _cache, _reqQueue, _snoopRespQueue),
      _reqQueue(*_cache, *this, _snoopRespQueue, _label, _id),
      _snoopRespQueue(*_cache, *this, true, _label), cache(_cache),
        id(_id)
{
}

void
WriteAllocator::updateMode(Addr write_addr, unsigned write_size,
                           Addr blk_addr)
{
    // check if we are continuing where the last write ended
    if (nextAddr == write_addr) {
        delayCtr[blk_addr] = delayThreshold;
        // stop if we have already saturated
        if (mode != WriteMode::NO_ALLOCATE) {
            byteCount += write_size;
            // switch to streaming mode if we have passed the lower
            // threshold
            if (mode == WriteMode::ALLOCATE &&
                byteCount > coalesceLimit) {
                mode = WriteMode::COALESCE;
                DPRINTF(Cache, "Switched to write coalescing\n");
            } else if (mode == WriteMode::COALESCE &&
                       byteCount > noAllocateLimit) {
                // and continue and switch to non-allocating mode if we
                // pass the upper threshold
                mode = WriteMode::NO_ALLOCATE;
                DPRINTF(Cache, "Switched to write-no-allocate\n");
            }
        }
    } else {
        // we did not see a write matching the previous one, start
        // over again
        byteCount = write_size;
        mode = WriteMode::ALLOCATE;
        resetDelay(blk_addr);
    }
    nextAddr = write_addr + write_size;
}

///////////////
//
// IOSidePort
//
///////////////
bool
BaseCache::IoSidePort::recvTimingResp(PacketPtr pkt)
{
    // Call the DTA function to handle the response from NIC
    assert((cache->dta) != nullptr);
    cache->dta->recvTimingRespfromNIC(pkt);
    return true;
}

void
BaseCache::IoSidePort::recvReqRetry()
{
    // call the dta's sendTimingReqToNIC function to retry sending the request to NIC
    assert((cache->dta) != nullptr);
    assert(waitingOnRetry);
    waitingOnRetry = false;
    cache->dta->sendRequestToNIC();
}


///////////////
//
// JobPort
//
///////////////
void 
BaseCache::JobPort::recvFunctional(PacketPtr pkt)
{
    recvAtomic(pkt); // Just throw away the latency returned from recvAtomic
}

bool
BaseCache::JobPort::recvTimingReq(PacketPtr pkt)
{
    assert(pkt->isRequest());
    // Job submission from CPU will be write request
    if (pkt->isRXJobReq() || pkt->isTXJobReq()) {
        assert((cache->dta) != nullptr);
        return cache->dta->recvTimingReq(pkt);
    } else {
        panic("Invalid packet comes to DTA Job Port!\n");
    }
}

gem5::Tick 
BaseCache::JobPort::recvAtomic(PacketPtr pkt)
{
    // Because pkt will be write request, we will return immediately
    // We will ignore the job request from CPU in atomic mode
    assert(pkt->isRequest());
    if (pkt->isRead()) {
        unsigned pktSize = pkt->getSize();
        if (pktSize == sizeof(uint64_t)) {
            uint8_t data[sizeof(uint64_t)];
            memset(data, 0, sizeof(uint64_t));
            pkt->setData(data);
        } else if (pktSize == sizeof(uint32_t)) {
            uint8_t data[sizeof(uint32_t)];
            memset(data, 0, sizeof(uint32_t));
            pkt->setData(data);
        } else if (pktSize == sizeof(uint16_t)) {
            uint8_t data[sizeof(uint16_t)];
            memset(data, 0, sizeof(uint16_t));
            pkt->setData(data);
        } else if (pktSize == sizeof(uint8_t)) {
            uint8_t data[sizeof(uint8_t)];
            memset(data, 0, sizeof(uint8_t));
            pkt->setData(data);
        } else {
            panic("Invalid size of the packet. The size is %d\n", pktSize);
        }
    } else if (pkt->isWrite()) {
        // Just set extra data to 1 to indicate always success to send job request
        printf("The job request is received in atomic mode. We will always set 1 to the extra data\n");
        pkt->req->setExtraData(1);
    } else {
        panic("Invalid packet comes to DTA Job Port!\n");
    }
    pkt->makeAtomicResponse();

    gem5::Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
    pkt->headerDelay = pkt->payloadDelay = 0;
    const gem5::Tick delay = receive_delay + gem5::Tick(1);      // Just assume 1 cycle is needed to send the response

    return delay;
}


///////////////
//
// NicRxPushPort - receives NIC-pushed CXL.cache WrCur (control) and Data writes.
//
///////////////
void
BaseCache::NicRxPushPort::recvFunctional(PacketPtr pkt)
{
    recvAtomic(pkt);
}

bool
BaseCache::NicRxPushPort::recvTimingReq(PacketPtr pkt)
{
    assert(pkt->isRequest());
    Addr addr = pkt->getAddr();
    if (inCtrlRange(addr)) {
        // WrCur control: hand to DTA, which decides when to GO_WritePull (delayed if no space)
        assert(cache->dta != nullptr);
        cache->dta->recvWrCur(pkt, this);
        return true;
    } else if (inDataRange(addr)) {
        // Pushed RX Data: process and ACK
        assert(cache->dta != nullptr);
        cache->dta->recvPushRxData(pkt, this);
        return true;
    } else {
        panic("NicRxPushPort: address 0x%lx outside ctrl[0x%lx,..) and data[0x%lx,..) ranges\n",
              (unsigned long)addr, (unsigned long)ctrlBase, (unsigned long)dataBase);
    }
    return false;
}

gem5::Tick
BaseCache::NicRxPushPort::recvAtomic(PacketPtr pkt)
{
    // Atomic mode is only used during DPDK setup; just ack immediately.
    assert(pkt->isRequest());
    pkt->makeAtomicResponse();
    gem5::Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
    pkt->headerDelay = pkt->payloadDelay = 0;
    return receive_delay + gem5::Tick(1);
}


///////////////
//           //
//    DTA    //
//           //
///////////////

bool 
DTA::recvTimingReq(PacketPtr pkt)
{
    // TODO-MultiQ Have to check pkt's address to find the dedicated queue
    // Receive job request from CPU
    if (!isDTAEnabled()) {
        return false;
    }   
    if (pkt->isRead()) {
        // Have to make response packet and send it to CPU
        // TODO: Make m2func to respond to CPU. Now just return 0
        unsigned pktSize = pkt->getSize();
        if (pktSize == sizeof(uint64_t)) {
            uint8_t data[sizeof(uint64_t)];
            memset(data, 0, sizeof(uint64_t));
            pkt->setData(data);
        } else if (pktSize == sizeof(uint32_t)) {
            uint8_t data[sizeof(uint32_t)];
            memset(data, 0, sizeof(uint32_t));
            pkt->setData(data);
        } else if (pktSize == sizeof(uint16_t)) {
            uint8_t data[sizeof(uint16_t)];
            memset(data, 0, sizeof(uint16_t));
            pkt->setData(data);
        } else if (pktSize == sizeof(uint8_t)) {
            uint8_t data[sizeof(uint8_t)];
            memset(data, 0, sizeof(uint8_t));
            pkt->setData(data);
        } else {
            panic("Invalid size of the packet. The size is %d\n", pktSize);
        }
        pkt->makeResponse();
        Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
        pkt->headerDelay = pkt->payloadDelay = 0;
        const Tick delay = receive_delay + clockPeriod() * 1;      // Just assume 1 cycle is needed to send the response
        assert(ioCache != nullptr);
        ioCache->sendTimingResptoHost(pkt, curTick() + delay);
        DPRINTF(DDIO, "Responded Read job request to CPU\n");
        return true;
    }
    if (pkt->isRXJobReq()) {
        // Get the queue ID from pkt's addr
        int32_t dtaQueueID = getDTAQueueFromRXAddr(pkt->getAddr());
        if (dtaQueueID == -1) {
            printf("[ERROR] Invalid DTA queue ID from RX job request address: %lx, size: %lu\n", pkt->getAddr(), pkt->getSize());
            assert(0);
        }
        if (dtaQueues[dtaQueueID]->rxJobSubmissionQueue.size() >= dtaQueues[dtaQueueID]->submissionQueueMaxSize) {
            // Make response packet and send it to CPU
            pkt->makeResponse();
            // Set extra Data to 0 to indicate fail to push job request
            pkt->req->setExtraData(0);
            Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
            pkt->headerDelay = pkt->payloadDelay = 0;
            const Tick delay = receive_delay + clockPeriod() * 1;      // Just assume 1 cycle is needed to send the response

            assert(ioCache != nullptr);
            ioCache->sendTimingResptoHost(pkt, curTick() + delay);
            DPRINTF(DDIO, "Responded Failed RX job request to CPU\n");

            return true;
        } else {
            // Have to check the second uint64_t value of the packet is less than the 1024 if the rxContext is not valid
            // Because, checkpoint can be made during sending the job packet from the DPDK.
            // Have to begin with the new job request if the rxContext is not valid
            bool isValidJob = true; // If there is no initialization stage RXContext, we don't need to check the second uint64_t value
            if (allOffload) {
                isValidJob = true;
            } else if (dtaQueues[dtaQueueID]->validRXJobRequestCount > 0) {
                // Once we have received at least one valid RX job (i.e., past checkpoint recovery),
                // always queue all packets. The nb_pkts>1024 filter was only needed to discard
                // stale mid-job MMIOs replayed after checkpoint restore. During normal operation,
                // addr MMIOs (containing IOVA addresses > 1024) must NOT be discarded.
                isValidJob = true;
            } else {
                if (dtaQueues[dtaQueueID]->getInitializationStageRXContextID() == -1) {
                    // If there are no intialization stage RXContext, we have to check the second uint64_t value to filter-out the mid-job packet
                    // Check the packet's second uint64_t value
                    uint8_t *data = pkt->getPtr<uint8_t>();
                    // Parse the job request from CPU
                    data = reinterpret_cast<uint8_t*>(data) + sizeof(Addr);
                    uint64_t nb_pkts_64bit = *(uint64_t*)data;
                    if (nb_pkts_64bit > 1024) {
                        isValidJob = false;
                        dtaQueues[dtaQueueID]->invalidRXJobRequestCount += 1;
                        printf("[LOG], %llu, DTA_RX[%d]_FILTER_DISCARD_CHECKPOINT_RECOVERY, addr: %lx, nb_pkts_64bit: %lu\n",
                               curTick(), dtaQueueID, pkt->getAddr(), nb_pkts_64bit);
                    } else {
                        isValidJob = true;
                        dtaQueues[dtaQueueID]->validRXJobRequestCount += 1;
                    }
                }
            }

            if (isValidJob) {
                // Only do this when the received packet is the valid job
                
                // Instead of copy packet, we have to make a new packet to deep copy the data
                Addr addr = pkt->getAddr();
                uint64_t size = pkt->getSize();
                uint8_t *data = pkt->getPtr<uint8_t>();
                // Make new request & packet
                RequestPtr req = std::make_shared<Request>(addr, size, 0, 0);
                PacketPtr pkt_copy = new Packet(req, MemCmd::WriteReq);
                pkt_copy->allocate(); // Allocate the data buffer
                pkt_copy->setData(data, size);
                pkt_copy->setRXJobReq();
                assert(pkt_copy->isRXJobReq());
                dtaQueues[dtaQueueID]->rxJobSubmissionQueue.push_back(pkt_copy);
                // Restart the clock if it is not running
                rxTick = true;
                if (!tickEvent.scheduled()) {
                    restartClock();
                }
                DPRINTF(DDIO, "Received RX job request from CPU\n");

                uint64_t currentRxJobSubmissionQueueTotalLength = 0;
                for (int queue_id = 0; queue_id < numDTAQueues; queue_id++) {
                    currentRxJobSubmissionQueueTotalLength += dtaQueues[queue_id]->rxJobSubmissionQueue.size();
                }
                if (currentRxJobSubmissionQueueTotalLength > rxJobSubmissionQueueLengthMax) {
                    rxJobSubmissionQueueLengthMax = currentRxJobSubmissionQueueTotalLength;
                }
            } else {
            }

            // Make response packet and send it to CPU
            pkt->makeResponse();
            // Set extra Data to 1 to indicate success to push job request
            pkt->req->setExtraData(1);
            Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
            pkt->headerDelay = pkt->payloadDelay = 0;
            const Tick delay = receive_delay + clockPeriod() * 1;      // Just assume 1 cycle is needed to send the response

            assert(ioCache != nullptr);
            ioCache->sendTimingResptoHost(pkt, curTick() + delay);
            DPRINTF(DDIO, "Responded RX job request to CPU\n");

            return true;
        }
    } else if (pkt->isTXJobReq()) {
        // Get the queue ID from pkt's addr
        int32_t dtaQueueID = getDTAQueueFromTXAddr(pkt->getAddr());
        if (dtaQueueID == -1) {
            printf("[ERROR] Invalid DTA queue ID from TX job request address: %lx, size: %lu\n", pkt->getAddr(), pkt->getSize());
            assert(0);
        }
        if (dtaQueues[dtaQueueID]->txJobSubmissionQueue.size() >= dtaQueues[dtaQueueID]->submissionQueueMaxSize) {
            // Make response packet and send it to CPU
            pkt->makeResponse();
            // Set extra Data to 0 to indicate fail to push job request
            pkt->req->setExtraData(0);
            Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
            pkt->headerDelay = pkt->payloadDelay = 0;
            const Tick delay = receive_delay + clockPeriod() * 1;      // Just assume 1 cycle is needed to send the response

            assert(ioCache != nullptr);
            ioCache->sendTimingResptoHost(pkt, curTick() + delay);
            DPRINTF(DDIO, "Responded Failed TX job request to CPU\n");

            return true;
        } else {
            if (allOffload) {
                assert(0 && "TX job request is not supported in all offload mode");
            }
            // Check if this is new batch job
            if (dtaQueues[dtaQueueID]->getInitializationStageTXContextID() == -1) {
            }
            /// Instead of copy packet, we have to make a new packet to deep copy the data
            Addr addr = pkt->getAddr();
            uint64_t size = pkt->getSize();
            uint8_t *data = pkt->getPtr<uint8_t>();
            // Make new request & packet
            RequestPtr req = std::make_shared<Request>(addr, size, 0, 0);
            PacketPtr pkt_copy = new Packet(req, MemCmd::WriteReq);
            pkt_copy->allocate(); // Allocate the data buffer
            pkt_copy->setData(data, size);
            pkt_copy->setTXJobReq();
            assert(pkt_copy->isTXJobReq());
            dtaQueues[dtaQueueID]->txJobSubmissionQueue.push_back(pkt_copy);
            // Restart the clock if it is not running
            txTick = true;
            if (!tickEvent.scheduled()) {
                restartClock();
            }
            DPRINTF(DDIO, "Received TX job request from CPU\n");

            // Make response packet and send it to CPU
            pkt->makeResponse();
            // Set extra Data to 1 to indicate success to push job request
            pkt->req->setExtraData(1);
            Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
            pkt->headerDelay = pkt->payloadDelay = 0;
            const Tick delay = receive_delay + clockPeriod() * 1;      // Just assume 1 cycle is needed to send the response

            assert(ioCache != nullptr);
            ioCache->sendTimingResptoHost(pkt, curTick() + delay);
            DPRINTF(DDIO, "Responded TX job request to CPU\n");

            uint64_t currentTxJobSubmissionQueueTotalLength = 0;
            for (int queue_id = 0; queue_id < numDTAQueues; queue_id++) {
                currentTxJobSubmissionQueueTotalLength += dtaQueues[queue_id]->txJobSubmissionQueue.size();
            }
            if (currentTxJobSubmissionQueueTotalLength > txJobSubmissionQueueLengthMax) {
                txJobSubmissionQueueLengthMax = currentTxJobSubmissionQueueTotalLength;
            }

            return true;
        }
    } else {
        panic("Invalid packet comes to DTA!\n");
    }
}

bool 
DTA::DTAQueue::checkSubmissionQueue() {
    // Check the submission queue and set the context if the context is not valid
    assert(globalDTA->isDTAEnabled());
    // If checkRXJobQueue is true, first check RXJobSubmissionQueue. If it is empty, check TXJobSubmissionQueue
    // If checkRXJobQueue is false, check TXJobSubmissionQueue. If it is empty, check RXJobSubmissionQueue
    bool scheduleRXJob = false;
    bool scheduleTXJob = false;
    
    bool canScheduleRXJob = (!rxJobSubmissionQueue.empty()) &&
                            (hasNonActiveRXContext() || (getInitializationStageRXContextID() != -1));
    bool canScheduleTXJob = (!txJobSubmissionQueue.empty()) &&
                            (hasNonActiveTXContext() || (getInitializationStageTXContextID() != -1));
    // Decide which job to schedule
    if (checkRXJobQueue) {
        // Priority to RX job
        if (canScheduleRXJob) {
            scheduleRXJob = true;
        } else if (canScheduleTXJob) {
            scheduleTXJob = true;
        }
    } else {
        // Priority to TX job
        if (canScheduleTXJob) {
            scheduleTXJob = true;
        } else if (canScheduleRXJob) {
            scheduleRXJob = true;
        }
    }

    // Set Next turn (RX or TX) - checkRXJobQueue
    if (scheduleRXJob) {
        // Current turn is RX. Next turn is TX
        checkRXJobQueue = false;
    } else if (scheduleTXJob) {
        // Current turn is TX. Next turn is RX
        checkRXJobQueue = true;
    } else {
        // Both queues cannot be scheduled (empty or context is already used)
        return false;
    }

    if (scheduleRXJob) {
        assert(!rxJobSubmissionQueue.empty());
        PacketPtr pkt = rxJobSubmissionQueue.front();
        assert(pkt->isRXJobReq());
        assert(hasNonActiveRXContext() || (getInitializationStageRXContextID() != -1));
        
        bool successParsing = parseJobRequestAndSetContext(pkt);
        if (successParsing) {
            rxJobSubmissionQueue.pop_front();
            delete pkt; // This is the copy of the original packet
            return true; // Need tick
        } else {
            return true; // Need tick
        }
    } else if (scheduleTXJob) {
        assert(!txJobSubmissionQueue.empty());
        PacketPtr pkt = txJobSubmissionQueue.front();
        assert(pkt->isTXJobReq());
        assert(hasNonActiveTXContext() || (getInitializationStageTXContextID() != -1));
        bool successParsing = parseJobRequestAndSetContext(pkt);
        if (successParsing) {
            txJobSubmissionQueue.pop_front();
            delete pkt; // This is the copy of the original packet
            return true; // Need tick
        } else {
            return true; // Need tick
        }
    } else {
        return true; // Need tick
    }
}

bool
DTA::DTAQueue::parseJobRequestAndSetContext(PacketPtr pkt)
{
    // Parse Job request from CPU and make a new context
    assert(globalDTA->isDTAEnabled());
    if (pkt->isRXJobReq()) {
        int rx_context_id = -1;
        if (pkt->getAddr() == M2funcRXAddr) {
            // Get non-active RX context ID
            rx_context_id = getNonActiveRXContextID();
        } else {
            // Get intialization stage RX context ID
            rx_context_id = getInitializationStageRXContextID();
            if (rx_context_id == -1) {
                // If there is no initialization stage RX context, we drop the packet
                printf("[LOG], %llu, DTA_RX[%d]_JOB_REQ_RECV_FAIL_NO_INIT_CONTEXT. addr: 0x%lx\n", curTick(), DTAQueueID, pkt->getAddr());
                return true;
            }
        }
        if (rx_context_id == -1) {
            DPRINTF(DDIO, "DTA::parseJobRequestAndSetContext - RX Context ID is -1. Not enough RXContextList\n");
            return false;
        } else {
            if (!isActiveRXContext(rx_context_id)) {
                pushRXContextIDQueue((uint64_t)rx_context_id);
                DPRINTF(DDIO, "Parsing RX job request 0th packet from CPU with addr: 0x%lx, size: %lu\n", pkt->getAddr(), pkt->getSize());
                globalDTA->global_rx_job_id += 1;
                globalDTA->global_job_id += 1;
                dtaRXContextList[rx_context_id].rx_job_id = globalDTA->global_rx_job_id;
                dtaRXContextList[rx_context_id].global_job_id = globalDTA->global_job_id;
                
                dtaRXContextList[rx_context_id].valid = true;
                dtaRXContextList[rx_context_id].completion_stage = false;
                uint32_t n_job_packet_received = 0;
                uint8_t *data = pkt->getPtr<uint8_t>();
                // Parse the job request from CPU
                dtaRXContextList[rx_context_id].completion_addr =  *(Addr*)data;
                data = reinterpret_cast<uint8_t*>(data) + sizeof(Addr);
                uint64_t nb_pkts_64bit = *(uint64_t*)data;
                dtaRXContextList[rx_context_id].nb_pkts = (uint32_t)nb_pkts_64bit;
                data = reinterpret_cast<uint8_t*>(data) + sizeof(uint64_t);
                // If multi buffer is enabled, we will not write to completion addr, we will only write to descriptor addr. 
                // Host also sends job's first 64 bits as descriptor addr
                dtaRXContextList[rx_context_id].desc_addr = dtaRXContextList[rx_context_id].completion_addr;

                // For the RX completion buffer use case (even for the multi-buffer)
                // This can be known by check next data is not 0
                Addr next_data = *(Addr*)data;
                if (next_data != 0) {
                    // If next data is not 0, parsing order is different
                    // [0] is descriptor addr, [1] is nb_pkts, [2] is completion addr
                    dtaRXContextList[rx_context_id].completion_addr = next_data;
                    data = reinterpret_cast<uint8_t*>(data) + sizeof(Addr);
                }
                dtaRXContextList[rx_context_id].n_recv = 0;
                dtaRXContextList[rx_context_id].mbuf_addr_head = 0;
                dtaRXContextList[rx_context_id].lastDTARXWorker = -1;
                dtaRXContextList[rx_context_id].n_mbuf_addr_received = 0;
                dtaRXContextList[rx_context_id].n_extra_cxl_req_needed = 0;
                dtaRXContextList[rx_context_id].n_extra_cxl_req_received = 0;
                dtaRXContextList[rx_context_id].n_desc_write_completed = 0;
                dtaRXContextList[rx_context_id].n_cacheline_idx_write_completed = 0;
                dtaRXContextList[rx_context_id].RXDescMap.clear();
                dtaRXContextList[rx_context_id].RXCompleteMap.clear();
                dtaRXContextList[rx_context_id].currExpectDesc = true; // Always set as true first
                dtaRXContextList[rx_context_id].eth_pkt_needed_size = 0;
                dtaRXContextList[rx_context_id].eth_pkt_received_size = 0;
                dtaRXContextList[rx_context_id].pkt_size = 0;
                if (globalDTA->completionInfoFlexible) {
                dtaRXContextList[rx_context_id].lastRXDescWriteTick = 0;
                dtaRXContextList[rx_context_id].n_desc_write_req_sent = 0;
                dtaRXContextList[rx_context_id].n_desc_write_resp_received = 0;
                dtaRXContextList[rx_context_id].prev_completion_write_value = 0;
                dtaRXContextList[rx_context_id].rx_desc_write_in_flight.clear();
                dtaRXContextList[rx_context_id].completion_write_in_flight.clear();
                }

                n_job_packet_received = std::min(dtaRXContextList[rx_context_id].nb_pkts, globalDTA->rxFirstJobPacketNumMbufAddr);
                for (uint32_t i = 0; i < n_job_packet_received; i++) {
                    Addr temp_mbuf_addr = *(Addr*)data;
                    dtaRXContextList[rx_context_id].mbuf_addr[i] = temp_mbuf_addr;
                    dtaRXContextList[rx_context_id].RXCompleteMap[temp_mbuf_addr] = false;
                    data += sizeof(Addr);
                    dtaRXContextList[rx_context_id].n_mbuf_addr_received += 1;
                }     

                #if DTA_CONTIGUOUS_BUFFER == 1
                // If contiguous buffer is enabled, we will check completion_addr is again at the base point or not, to decide the rxContiguousBufferRXTail should move to 0
                if (getRXCompletionRingBaseAddr() == 0) {
                    // Set RXCompletionRingBaseAddr
                    setRXCompletionRingBaseAddr(dtaRXContextList[rx_context_id].completion_addr);
                }

                #endif
                      
                DPRINTF(DDIO, "Parsed RX job request from CPU\n");
                DPRINTF(DDIO, "dtaRXContextList[%d].completion_addr: %lx\n", rx_context_id, dtaRXContextList[rx_context_id].completion_addr);
                DPRINTF(DDIO, "dtaRXContextList[%d].desc_addr: %lx\n", rx_context_id, dtaRXContextList[rx_context_id].desc_addr);
                DPRINTF(DDIO, "dtaRXContextList[%d].nb_pkts: %d\n", rx_context_id, dtaRXContextList[rx_context_id].nb_pkts);
                DPRINTF(DDIO, "dtaRXContextList[%d].mempool_cache_addr: %lx\n", rx_context_id, dtaRXContextList[rx_context_id].mempool_cache_addr);
                DPRINTF(DDIO, "dtaRXContextList[%d].n_mbuf_addr_received: %d\n", rx_context_id, dtaRXContextList[rx_context_id].n_mbuf_addr_received);
                for (uint32_t i = 0; i < dtaRXContextList[rx_context_id].n_mbuf_addr_received; i++) {
                    DPRINTF(DDIO, "dtaRXContextList[%d].mbuf_addr[%d]: %lx\n", rx_context_id, i, dtaRXContextList[rx_context_id].mbuf_addr[i]);
                }

                // Make the Request to initialize
                PacketPtr wr_pkt;
                uint8_t *wr_data;
                // If multi buffer is enabled, we will not write to completion addr, we will only write to descriptor addr.
                RequestPtr req = std::make_shared<Request>(dtaRXContextList[rx_context_id].desc_addr, globalDTA->cacheLineSize, 0, globalDTA->requestorId);
                req->taskId(context_switch_task_id::DMA);
                wr_pkt = new Packet(req, MemCmd::WriteReq);
                // Make the data
                wr_data = new uint8_t[globalDTA->cacheLineSize];
                memset(wr_data, 0, globalDTA->cacheLineSize);
                
                wr_pkt->allocate();
                wr_pkt->setData(wr_data);
                wr_pkt->setFromDTA();
                wr_pkt->setDTAQueueID(DTAQueueID);
                wr_pkt->setGlobalJobID(globalDTA->global_job_id);

                delete[] wr_data;

                assert(globalDTA->ioCache != nullptr);
                globalDTA->pushIOCacheRequestQueue(wr_pkt);

            } else {
                // This job request packet is the next part of the previous job request packet
                // This packet only contains the mbuf address
                // Have to use the nb_pkts that is received from the first packet
                uint32_t n_job_packet_received = 0;
                uint32_t packet_index = 0;
                // Calculate the index of the job request packet
                // Can calculate the index of the job request packet using the number of packets that are received (n_mbuf_addr_received)
                packet_index = 1 + int((dtaRXContextList[rx_context_id].n_mbuf_addr_received - globalDTA->rxFirstJobPacketNumMbufAddr) / globalDTA->restJobPacketNumMbufAddr);
                DPRINTF(DDIO, "Parsing RX job request %dth packet from CPU with addr: 0x%lx, size: %lu\n", packet_index, pkt->getAddr(), pkt->getSize());
                
                uint8_t *data = pkt->getPtr<uint8_t>();
                // Parse the job request from CPU
                n_job_packet_received = std::min(globalDTA->restJobPacketNumMbufAddr, dtaRXContextList[rx_context_id].nb_pkts - dtaRXContextList[rx_context_id].n_mbuf_addr_received);
                for (uint32_t i = 0; i < n_job_packet_received; i++) {
                    Addr temp_mbuf_addr = *(Addr*)data;
                    // Sanity check
                    if (temp_mbuf_addr < 0x10000000) {
                        // This case, the parsing should consider the packet's address to know the actual order of packet!!!!!!!!!
                        printf("=======================Parse Error!!!!!!!!!!! with RX job ID: %llu, temp_mbuf_addr: %lx, n_mbuf_addr_received: %d, nb_pkts: %d\n",
                               dtaRXContextList[rx_context_id].rx_job_id, temp_mbuf_addr, dtaRXContextList[rx_context_id].n_mbuf_addr_received, dtaRXContextList[rx_context_id].nb_pkts);
                        assert(0 && "Parse Error!!!!!!!!!!!");
                    }
                    dtaRXContextList[rx_context_id].mbuf_addr[dtaRXContextList[rx_context_id].n_mbuf_addr_received] = temp_mbuf_addr;
                    dtaRXContextList[rx_context_id].RXCompleteMap[temp_mbuf_addr] = false;
                    data += sizeof(Addr);
                    dtaRXContextList[rx_context_id].n_mbuf_addr_received += 1;
                }
                assert(dtaRXContextList[rx_context_id].n_mbuf_addr_received <= dtaRXContextList[rx_context_id].nb_pkts);
                    
                DPRINTF(DDIO, "Parsed RX job request %dth packet from CPU, %ld/%ld mbuf addresses are received\n", packet_index, dtaRXContextList[rx_context_id].n_mbuf_addr_received, dtaRXContextList[rx_context_id].nb_pkts); 
            }
            return true;
        }
    } else if (pkt->isTXJobReq()) {
        // Mode 2: Multi-MMIO direct mode
        if (globalDTA->txM2funcMode == 2) {
            Addr offset_from_base = pkt->getAddr() - M2funcTXAddr;

            int tx_context_id;
            if (offset_from_base == 0) {
                // Phase 1: Need a new (non-active) context
                tx_context_id = getParsingTargetTXContextID();
                if (tx_context_id == -1) {
                    DPRINTF(DDIO, "Mode2: Not enough TXContextList for Phase 1\n");
                    return false;
                }
            } else {
                // Phase 2: Use the context established by the most recent Phase 1
                tx_context_id = currentTXMode2ContextID;
                if (tx_context_id == -1) {
                    DPRINTF(DDIO, "Mode2: No active context for Phase 2 (offset=%lu)\n", offset_from_base);
                    return false;
                }
            }

            if (offset_from_base == 0) {
                // Phase 1: Batch metadata (64B at offset 0)
                if (!isActiveTXContext(tx_context_id)) {
                    pushTXContextIDQueue((uint64_t)tx_context_id);
                    // Track current context for Phase 2 writes
                    currentTXMode2ContextID = tx_context_id;
                    globalDTA->global_tx_job_id += 1;
                    globalDTA->global_job_id += 1;
                    dtaTXContextList[tx_context_id].tx_job_id = globalDTA->global_tx_job_id;
                    dtaTXContextList[tx_context_id].global_job_id = globalDTA->global_job_id;
                    dtaTXContextList[tx_context_id].valid = true;

                    uint8_t *data = pkt->getPtr<uint8_t>();
                    // Parse: [0] desc_addr (=FREE_THRESH), [1] completion_addr, [2] nb_pkts, [3] dma_offset (=0)
                    dtaTXContextList[tx_context_id].desc_addr = *(Addr*)data;
                    data += sizeof(Addr);
                    dtaTXContextList[tx_context_id].completion_addr = *(Addr*)data;
                    data += sizeof(Addr);
                    uint64_t nb_pkts_64bit = *(uint64_t*)data;
                    dtaTXContextList[tx_context_id].nb_pkts = (uint32_t)nb_pkts_64bit;
                    data += sizeof(uint64_t);
                    dtaTXContextList[tx_context_id].dma_offset = *(uint64_t*)data;

                    dtaTXContextList[tx_context_id].n_mbuf_addr_received = 0;
                    dtaTXContextList[tx_context_id].n_mbuf_data_received = 0;
                    dtaTXContextList[tx_context_id].n_mbuf_payload_m2func_received = 0;
                    dtaTXContextList[tx_context_id].n_sent = 0;
                    dtaTXContextList[tx_context_id].n_tx_pkt_received = 0;
                    dtaTXContextList[tx_context_id].descPayloadDMAAssigned.clear();
                    dtaTXContextList[tx_context_id].descPayloadDMAWaiting.clear();
                    dtaTXContextList[tx_context_id].descWaitingMbufAddr.clear();
                    dtaTXContextList[tx_context_id].TXCompleteMap.clear();
                    dtaTXContextList[tx_context_id].n_desc_ready = 0;

                    // Mode 2: Pre-populate mbuf_addr[] and TXCompleteMap with fake addresses
                    // Use (i + 1) as fake address to avoid 0 (checkTXJobCompletion asserts != 0)
                    for (uint32_t i = 0; i < dtaTXContextList[tx_context_id].nb_pkts; i++) {
                        Addr fake_addr = (Addr)(i + 1);
                        dtaTXContextList[tx_context_id].mbuf_addr[i] = fake_addr;
                        dtaTXContextList[tx_context_id].TXCompleteMap[fake_addr] = false;
                    }
                    dtaTXContextList[tx_context_id].n_mbuf_addr_received = dtaTXContextList[tx_context_id].nb_pkts;

                    #if DTA_CONTIGUOUS_BUFFER == 1
                    if (getTXCompletionRingBaseAddr() == 0) {
                        setTXCompletionRingBaseAddr(dtaTXContextList[tx_context_id].completion_addr);
                    }
                    #endif

                    // Use desc_addr as batch size (same as flexible burst (completionInfoFlexible) in mode 0)
                    if (globalDTA->completionInfoFlexible &&
                        dtaTXContextList[tx_context_id].desc_addr <= 64) {
                        updateTXBatchSize(dtaTXContextList[tx_context_id].desc_addr);
                        dtaTXContextList[tx_context_id].desc_addr = 0;
                    }

                    DPRINTF(DDIO, "Mode2: Parsed TX batch metadata. nb_pkts=%u, completion_addr=%lx\n",
                            dtaTXContextList[tx_context_id].nb_pkts, dtaTXContextList[tx_context_id].completion_addr);
                }
            } else if (offset_from_base == 64) {
                // Phase 2a: New packet start (TXDescriptor 8B + first 56B data at offset 64)
                if (!hasFreeTXWorker()) {
                    DPRINTF(DDIO, "Mode2: No free DTATXWorker\n");
                    return false;
                }

                uint8_t *data = pkt->getPtr<uint8_t>();
                TXDescriptor _desc = *(TXDescriptor*)data;
                data += sizeof(TXDescriptor);

                if (_desc.dtalen > 1600) {
                    printf("[LOG], %llu, DTA_TX, TX_MODE2_DESC_SIZE_ERROR. dtalen: %u\n", curTick(), _desc.dtalen);
                    assert(_desc.dtalen <= 1600);
                }

                uint64_t tx_pkt_id = dtaTXContextList[tx_context_id].n_tx_pkt_received;
                // Use fake_addr = tx_pkt_id + 1 (non-zero) to match mbuf_addr[] and TXCompleteMap
                // notifyWorkerCompletion uses baseAddr to update TXCompleteMap and erase descPayloadDMAAssigned
                Addr fake_addr = (Addr)(tx_pkt_id + 1);
                assert(dtaTXContextList[tx_context_id].descPayloadDMAAssigned.find(fake_addr)
                       == dtaTXContextList[tx_context_id].descPayloadDMAAssigned.end());
                dtaTXContextList[tx_context_id].descPayloadDMAAssigned[fake_addr] = _desc;

                DTATXWorker *targetWorker = getFreeTXWorker();
                assert(targetWorker != nullptr);
                assert(targetWorker->isFree());
                targetWorker->allocateWorker(fake_addr, (uint64_t)_desc.dtalen, tx_context_id,
                    DTAQueue::DTATXWorker::workerState::PAYLOAD_PROCESSING,
                    &(dtaTXContextList[tx_context_id].descPayloadDMAAssigned[fake_addr]));
                targetWorker->adjustOffset(_desc.dtalen);

                // Give first data chunk (pkt->getSize() - sizeof(TXDescriptor) bytes)
                assert(!targetWorker->isDMAComplete());
                uint64_t payload_size = targetWorker->getDMASize();
                uint64_t received = targetWorker->getDMAReceivedSize();
                uint64_t data_size = std::min((uint64_t)(pkt->getSize() - sizeof(TXDescriptor)),
                                              payload_size - received);
                if (data_size > 0) {
                    targetWorker->handleM2funcCompletion(data, data_size);
                }

                if (targetWorker->isDMAComplete()) {
                    dtaTXContextList[tx_context_id].n_tx_pkt_received += 1;
                }
            } else if (offset_from_base >= 128) {
                // Phase 2b: Data continuation chunk (64B at offset >= 128)
                uint64_t target_idx = dtaTXContextList[tx_context_id].n_tx_pkt_received;
                Addr fake_addr = (Addr)(target_idx + 1);  // Must match fake_addr used in offset 64 handler
                DTATXWorker *targetWorker = findDTATXWorkerWithMbufAddr(fake_addr);
                if (!targetWorker) {
                    // Worker not found — this is trailing padding after packet completion
                    // (total_size is 256B-aligned but dtalen+8 may be smaller, causing
                    //  extra MMIO writes beyond the actual payload)
                    DPRINTF(DDIO, "Mode2: No worker for fake_addr=%lu (target_idx=%lu) — trailing padding, silently consuming\n", fake_addr, target_idx);
                    return true;
                }

                if (targetWorker->isDMAComplete()) {
                    // Worker already completed in this tick — trailing padding
                    return true;
                }

                uint8_t *data = pkt->getPtr<uint8_t>();
                uint64_t payload_size = targetWorker->getDMASize();
                uint64_t received = targetWorker->getDMAReceivedSize();
                uint64_t data_size = std::min((uint64_t)pkt->getSize(), payload_size - received);
                if (data_size > 0) {
                    targetWorker->handleM2funcCompletion(data, data_size);
                }

                if (targetWorker->isDMAComplete()) {
                    dtaTXContextList[tx_context_id].n_tx_pkt_received += 1;
                }
            } else {
                printf("[LOG], %llu, DTA_TX, TX_MODE2_INVALID_OFFSET: %lu\n", curTick(), offset_from_base);
                assert(0 && "Mode2: Invalid MMIO offset");
            }
            return true;
        } else if (globalDTA->txM2funcMode == 3) {
        // Mode 3: Fused reduce-scatter NTX (4 packed descs + per-slot data chunks)
        {
            Addr offset_from_base = pkt->getAddr() - M2funcTXAddr;

            int tx_context_id;
            if (offset_from_base == 0) {
                // Phase 1: Need a fresh context
                tx_context_id = getParsingTargetTXContextID();
                if (tx_context_id == -1) {
                    DPRINTF(DDIO, "Mode3: Not enough TXContextList for Phase 1\n");
                    return false;
                }
            } else {
                // Phase 2: Reuse context established by most recent Phase 1
                tx_context_id = currentTXMode2ContextID;
                if (tx_context_id == -1) {
                    DPRINTF(DDIO, "Mode3: No active context for Phase 2 (offset=%lu)\n", offset_from_base);
                    return false;
                }
            }

            if (offset_from_base == 0) {
                // Phase 1: Batch metadata (64B at offset 0) — identical to Mode 2
                if (!isActiveTXContext(tx_context_id)) {
                    pushTXContextIDQueue((uint64_t)tx_context_id);
                    currentTXMode2ContextID = tx_context_id;
                    globalDTA->global_tx_job_id += 1;
                    globalDTA->global_job_id += 1;
                    dtaTXContextList[tx_context_id].tx_job_id = globalDTA->global_tx_job_id;
                    dtaTXContextList[tx_context_id].global_job_id = globalDTA->global_job_id;
                    dtaTXContextList[tx_context_id].valid = true;

                    uint8_t *data = pkt->getPtr<uint8_t>();
                    // Parse: [0] desc_addr (=FREE_THRESH), [1] completion_addr, [2] nb_pkts, [3] dma_offset (=0)
                    dtaTXContextList[tx_context_id].desc_addr = *(Addr*)data;
                    data += sizeof(Addr);
                    dtaTXContextList[tx_context_id].completion_addr = *(Addr*)data;
                    data += sizeof(Addr);
                    uint64_t nb_pkts_64bit = *(uint64_t*)data;
                    dtaTXContextList[tx_context_id].nb_pkts = (uint32_t)nb_pkts_64bit;
                    data += sizeof(uint64_t);
                    dtaTXContextList[tx_context_id].dma_offset = *(uint64_t*)data;

                    dtaTXContextList[tx_context_id].n_mbuf_addr_received = 0;
                    dtaTXContextList[tx_context_id].n_mbuf_data_received = 0;
                    dtaTXContextList[tx_context_id].n_mbuf_payload_m2func_received = 0;
                    dtaTXContextList[tx_context_id].n_sent = 0;
                    dtaTXContextList[tx_context_id].n_tx_pkt_received = 0;
                    dtaTXContextList[tx_context_id].descPayloadDMAAssigned.clear();
                    dtaTXContextList[tx_context_id].descPayloadDMAWaiting.clear();
                    dtaTXContextList[tx_context_id].descWaitingMbufAddr.clear();
                    dtaTXContextList[tx_context_id].n_desc_ready = 0;

                    // Pre-populate mbuf_addr[] and TXCompleteMap with fake addresses (same as mode 2)
                    for (uint32_t i = 0; i < dtaTXContextList[tx_context_id].nb_pkts; i++) {
                        Addr fake_addr = (Addr)(i + 1);
                        dtaTXContextList[tx_context_id].mbuf_addr[i] = fake_addr;
                        dtaTXContextList[tx_context_id].TXCompleteMap[fake_addr] = false;
                    }
                    dtaTXContextList[tx_context_id].n_mbuf_addr_received = dtaTXContextList[tx_context_id].nb_pkts;

                    #if DTA_CONTIGUOUS_BUFFER == 1
                    if (getTXCompletionRingBaseAddr() == 0) {
                        setTXCompletionRingBaseAddr(dtaTXContextList[tx_context_id].completion_addr);
                    }
                    #endif

                    if (globalDTA->completionInfoFlexible &&
                        dtaTXContextList[tx_context_id].desc_addr <= 64) {
                        updateTXBatchSize(dtaTXContextList[tx_context_id].desc_addr);
                        dtaTXContextList[tx_context_id].desc_addr = 0;
                    }

                    // Mode 3: all descriptors arrive via MMIO (Phase 2a), not DMA.
                    // Force desc_addr=0 to prevent allocateDescriptorWorker() from
                    // DMA-fetching descriptors. DPDK sends DEFAULT_TX_FREE_THRESH here
                    // (batch size info), which is not a valid DMA address.
                    dtaTXContextList[tx_context_id].desc_addr = 0;

                    DPRINTF(DDIO, "Mode3: Parsed TX batch metadata. nb_pkts=%u, completion_addr=%lx\n",
                            dtaTXContextList[tx_context_id].nb_pkts, dtaTXContextList[tx_context_id].completion_addr);
                }
            } else if (offset_from_base == 64) {
                // Phase 2a: 4 packed descriptors {buf_iova=0 (8B), TXDescriptor (8B)} x4
                // One MMIO write carries all 4 descriptors in 64B.
                uint8_t *data = pkt->getPtr<uint8_t>();
                uint64_t base_pkt_id = dtaTXContextList[tx_context_id].n_tx_pkt_received;
                uint32_t n_descs = std::min((uint32_t)4,
                    dtaTXContextList[tx_context_id].nb_pkts - (uint32_t)base_pkt_id);

                // Check enough free workers before parsing any descriptors
                if (countFreeTXWorkers() < n_descs) {
                    DPRINTF(DDIO, "Mode3: Not enough free DTATXWorkers (%u < %u)\n",
                            countFreeTXWorkers(), n_descs);
                    return false;
                }

                for (uint32_t p = 0; p < n_descs; p++) {
                    Addr buf_iova = *(Addr*)data;  // Should be 0 (no DMA needed)
                    data += sizeof(Addr);
                    TXDescriptor _desc = *(TXDescriptor*)data;
                    data += sizeof(TXDescriptor);

                    (void)buf_iova;  // Suppress unused warning; buf_iova=0 signals no-DMA

                    if (_desc.dtalen > 1600) {
                        printf("[LOG], %llu, DTA_TX, TX_MODE3_DESC_SIZE_ERROR. p=%u, dtalen: %u\n",
                               curTick(), p, _desc.dtalen);
                        assert(_desc.dtalen <= 1600);
                    }

                    uint64_t tx_pkt_id = base_pkt_id + p;
                    Addr fake_addr = (Addr)(tx_pkt_id + 1);

                    if (dtaTXContextList[tx_context_id].descPayloadDMAAssigned.find(fake_addr)
                           != dtaTXContextList[tx_context_id].descPayloadDMAAssigned.end()) {
                        printf("[ERROR], %llu, DTA_TX[%d], TX_MODE3_FAKE_ADDR_COLLISION, "
                               "context_id: %d, job_id: %lu, p: %u, base_pkt_id: %lu, "
                               "fake_addr: %lu, n_tx_pkt_received: %lu, nb_pkts: %u, n_sent: %u\n",
                               curTick(), DTAQueueID, tx_context_id,
                               dtaTXContextList[tx_context_id].tx_job_id,
                               p, base_pkt_id, fake_addr,
                               dtaTXContextList[tx_context_id].n_tx_pkt_received,
                               dtaTXContextList[tx_context_id].nb_pkts,
                               dtaTXContextList[tx_context_id].n_sent);
                        printf("[ERROR]   descPayloadDMAAssigned entries (%lu):",
                               dtaTXContextList[tx_context_id].descPayloadDMAAssigned.size());
                        for (auto &kv : dtaTXContextList[tx_context_id].descPayloadDMAAssigned)
                            printf(" %lu", kv.first);
                        printf("\n");
                        printf("[ERROR]   TX workers:\n");
                        for (int w = 0; w < numDTATXWorker; w++)
                            printf("[ERROR]     W[%d]: free=%d dmaComplete=%d ctx=%d\n",
                                   w, dtaTXWorkerList[w]->isFree(),
                                   dtaTXWorkerList[w]->isDMAComplete(),
                                   dtaTXWorkerList[w]->getTxContextID());
                        fflush(stdout);
                    }
                    assert(dtaTXContextList[tx_context_id].descPayloadDMAAssigned.find(fake_addr)
                           == dtaTXContextList[tx_context_id].descPayloadDMAAssigned.end());
                    dtaTXContextList[tx_context_id].descPayloadDMAAssigned[fake_addr] = _desc;

                    DTATXWorker *worker = getFreeTXWorker();
                    assert(worker != nullptr);
                    worker->allocateWorker(fake_addr, (uint64_t)_desc.dtalen, tx_context_id,
                        DTAQueue::DTATXWorker::workerState::PAYLOAD_PROCESSING,
                        &(dtaTXContextList[tx_context_id].descPayloadDMAAssigned[fake_addr]));
                    // Mark all bytes as coming via M2func (no DMA needed)
                    worker->adjustOffset(_desc.dtalen);
                }
            } else if (offset_from_base >= 128 && offset_from_base <= 320) {
                // Phase 2b: Per-slot data chunks.
                // Slot is determined by MMIO address: (offset_from_base - 128) / 64
                //   128 -> slot 0 (pkt 0), 192 -> slot 1 (pkt 1), ..., 320 -> slot 3 (pkt 3)
                uint32_t slot = (uint32_t)((offset_from_base - 128) / 64);
                assert(slot < 4);

                uint64_t base_pkt_id = dtaTXContextList[tx_context_id].n_tx_pkt_received;
                uint64_t tx_pkt_id = base_pkt_id + slot;
                Addr fake_addr = (Addr)(tx_pkt_id + 1);

                DTATXWorker *targetWorker = findDTATXWorkerWithMbufAddrAndContext(fake_addr, tx_context_id);
                if (!targetWorker || targetWorker->isDMAComplete()) {
                    // Worker not yet allocated or already done — trailing padding, silently consume
                    return true;
                }

                uint8_t *data = pkt->getPtr<uint8_t>();
                uint64_t payload_size = targetWorker->getDMASize();
                uint64_t received = targetWorker->getDMAReceivedSize();
                uint64_t data_size = std::min((uint64_t)pkt->getSize(), payload_size - received);
                if (data_size > 0) {
                    targetWorker->handleM2funcCompletion(data, data_size);
                }

                if (targetWorker->isDMAComplete()) {
                    // Check if all slots in this batch are complete before advancing n_tx_pkt_received
                    uint32_t n_slots = std::min((uint32_t)4,
                        dtaTXContextList[tx_context_id].nb_pkts - (uint32_t)base_pkt_id);
                    bool all_complete = true;
                    for (uint32_t s = 0; s < n_slots; s++) {
                        Addr fa = (Addr)(base_pkt_id + s + 1);
                        DTATXWorker *w = findDTATXWorkerWithMbufAddrAndContext(fa, tx_context_id);
                        if (w) {
                            // Worker still active: check DMA completion flag
                            if (!w->isDMAComplete()) {
                                all_complete = false;
                                break;
                            } else {
                            }
                        } else {
                            // Worker not found: may have already been freed by DTAWork() after
                            // completion. TXCompleteMap is set to true inside
                            // notifyWorkerCompletion() *before* freeWorker(), so it is the
                            // authoritative source once the worker is gone.
                            auto it = dtaTXContextList[tx_context_id].TXCompleteMap.find(fa);
                            if (it == dtaTXContextList[tx_context_id].TXCompleteMap.end() ||
                                !it->second) {
                                all_complete = false;
                                break;
                            } else {
                            }
                        }
                    }
                    if (all_complete) {
                        dtaTXContextList[tx_context_id].n_tx_pkt_received += n_slots;
                    }
                }
            } else {
                printf("[LOG], %llu, DTA_TX, TX_MODE3_INVALID_OFFSET: %lu\n", curTick(), offset_from_base);
                assert(0 && "Mode3: Invalid MMIO offset");
            }
            return true;
        }
        } else if (globalDTA->txM2funcMode == 0) {
        // Batched TX mode
        int tx_context_id = getParsingTargetTXContextID();
        if (tx_context_id == -1) {
            DPRINTF(DDIO, "DTA::parseJobRequestAndSetContext - TX Context ID is -1. Not enough TXContextList\n");
            return false;
        } else {
            if (!isActiveTXContext(tx_context_id)) {
                pushTXContextIDQueue((uint64_t)tx_context_id);
                DPRINTF(DDIO, "Parsing TX job request 0th packet from CPU with addr: 0x%lx, size: %lu\n", pkt->getAddr(), pkt->getSize());
                globalDTA->global_tx_job_id += 1;
                globalDTA->global_job_id += 1;
                dtaTXContextList[tx_context_id].tx_job_id = globalDTA->global_tx_job_id;
                dtaTXContextList[tx_context_id].global_job_id = globalDTA->global_job_id;
                dtaTXContextList[tx_context_id].valid = true;
                uint32_t n_job_packet_received = 0;
                uint8_t *data = pkt->getPtr<uint8_t>();
                // Parse the job request from CPU
                // 1. Descriptor address: where the descriptors of batch are stored
                // 2. Completion address: where the completion info will be stored by DTA after the job is done
                // 3. Number of packets: number of packets in the batch
                // 4. mbuf address: the address of the mbufs in the batch (only for not zero-copy mode)
                dtaTXContextList[tx_context_id].desc_addr =  *(Addr*)data;
                data = reinterpret_cast<uint8_t*>(data) + sizeof(Addr);
                dtaTXContextList[tx_context_id].completion_addr =  *(Addr*)data;
                data = reinterpret_cast<uint8_t*>(data) + sizeof(Addr);
                uint64_t nb_pkts_64bit = *(uint64_t*)data;
                dtaTXContextList[tx_context_id].nb_pkts = (uint32_t)nb_pkts_64bit;
                data = reinterpret_cast<uint8_t*>(data) + sizeof(uint64_t);
                dtaTXContextList[tx_context_id].dma_offset = *(uint64_t*)data;

                dtaTXContextList[tx_context_id].n_mbuf_addr_received = 0;
                dtaTXContextList[tx_context_id].n_mbuf_data_received = 0;
                dtaTXContextList[tx_context_id].n_mbuf_payload_m2func_received = 0;
                dtaTXContextList[tx_context_id].n_sent = 0;
                dtaTXContextList[tx_context_id].descPayloadDMAAssigned.clear();
                dtaTXContextList[tx_context_id].descPayloadDMAWaiting.clear();
                dtaTXContextList[tx_context_id].descWaitingMbufAddr.clear();
                dtaTXContextList[tx_context_id].TXCompleteMap.clear();
                dtaTXContextList[tx_context_id].n_desc_ready = 0; 

                n_job_packet_received = std::min(dtaTXContextList[tx_context_id].nb_pkts, globalDTA->txFirstJobPacketNumMbufAddr);
                for (uint32_t i = 0; i < n_job_packet_received; i++) {
                    Addr temp_mbuf_addr = *(Addr*)data;
                    dtaTXContextList[tx_context_id].mbuf_addr[i] = temp_mbuf_addr;
                    dtaTXContextList[tx_context_id].TXCompleteMap[temp_mbuf_addr] = false;
                    data += sizeof(Addr);
                    dtaTXContextList[tx_context_id].n_mbuf_addr_received += 1;
                }

                #if DTA_CONTIGUOUS_BUFFER == 1
                if (getTXCompletionRingBaseAddr() == 0) {
                    // Set TXCompletionRingBaseAddr
                    setTXCompletionRingBaseAddr(dtaTXContextList[tx_context_id].completion_addr);
                }

                #endif

                if (globalDTA->completionInfoFlexible &&
                    dtaTXContextList[tx_context_id].desc_addr <= 64) {
                    // In this case, desc_addr part is not desc address. It is free threshold for the TX job.
                    // Set updateTXBatchSize
                    updateTXBatchSize(dtaTXContextList[tx_context_id].desc_addr);
                    dtaTXContextList[tx_context_id].desc_addr = 0;
                }
                
                DPRINTF(DDIO, "Parsed TX job request from CPU\n");
            } else {
                // If zeroCopy is true, the TX job request will only send once with descriptor address, completion address, and number of packets.
                // Zerocopy will reuse the mbuf address that is used in RX job request
                assert(!globalDTA->zeroCopy);
                // This job request packet is the next part of the previous job request packet
                // This packet only contains the mbuf address
                // Have to use the nb_pkts that is received from the first packet
                uint32_t n_job_packet_received = 0;
                uint32_t packet_index = 0;
                if (dtaTXContextList[tx_context_id].desc_addr == 0 || dtaTXContextList[tx_context_id].desc_addr == 64) {
                    // This case, host will send desc through m2func.
                    // It has mbuf_addr & desc pair
                    // Also, if dtaTXContextList[tx_context_id].dma_offset is > 0, it means the part of mbuf data will be sent through m2func
                    // It has the pattern of 1 descriptor packet + 4 mbuf data packets ...
                    // So, the first packet will be the descriptor packet
                    bool isDescPacket = true;
                    if (dtaTXContextList[tx_context_id].dma_offset == 0) {
                        // In this case, the packet is always descriptor packet
                        isDescPacket = true;
                    } else {
                        Addr m2func_desc_addr_offset = 64;
                        Addr m2func_data_addr_offset = 64 * 2;
                        if (pkt->getAddr() == M2funcTXAddr + m2func_desc_addr_offset) {
                            // This address is for TX descriptor packet
                            isDescPacket = true;
                        } else if (pkt->getAddr() >= M2funcTXAddr + m2func_data_addr_offset) {
                            // This address is for TX mbuf data packet
                            isDescPacket = false;
                        } else {
                            // This case, the packet is not descriptor packet
                            assert(0 && "The packet address is not valid");
                        }
                    }
                    if (isDescPacket) {
                        uint32_t descAddrJobPacketNum = globalDTA->flitSize / (sizeof(Addr) + sizeof(TXDescriptor)); // 4 mbuf & desc per job packet
                        #if DTA_CONTIGUOUS_BUFFER == 1
                        #if DTA_TX_WHOLE_DATA_M2FUNC == 0
                        // if contiguous buffer mode, address is not included in job packet.
                        // all job packet's data is tx descriptor
                        descAddrJobPacketNum = globalDTA->flitSize / sizeof(TXDescriptor); // 8 desc per job packet
                        #else
                        // whole data m2func mode: one job packet contains 1 desc only for now
                        descAddrJobPacketNum = 1; // 1 desc per job packet
                        #endif
                        #endif
                        packet_index = 1 + int((dtaTXContextList[tx_context_id].n_mbuf_addr_received)/descAddrJobPacketNum);
                        DPRINTF(DDIO, "Parsing TX job request %dth packet from CPU with addr: 0x%lx, size: %lu\n", packet_index, pkt->getAddr(), pkt->getSize());
                        uint8_t *data = pkt->getPtr<uint8_t>();
                        #if DTA_CONTIGUOUS_BUFFER == 0
                        // Parse the job request from CPU
                        n_job_packet_received = std::min(descAddrJobPacketNum, dtaTXContextList[tx_context_id].nb_pkts - dtaTXContextList[tx_context_id].n_mbuf_addr_received);
                        for (uint32_t i = 0; i < n_job_packet_received; i++) {
                            Addr mbuf_addr = *(Addr*)data;
                            // Sanity check
                            if (mbuf_addr < 0x10000000) {
                                // This case, the parsing should consider the packet's address to know the actual order of packet!!!!!!!!!
                                printf("=======================Parse Error!!!!!!!!!!! with TX job ID: %llu, mbuf_addr: %lx, n_mbuf_addr_received: %d, nb_pkts: %d\n",
                                       dtaTXContextList[tx_context_id].tx_job_id, mbuf_addr, dtaTXContextList[tx_context_id].n_mbuf_addr_received, dtaTXContextList[tx_context_id].nb_pkts);
                                assert(0 && "Parse Error!!!!!!!!!!!");
                            }
                            dtaTXContextList[tx_context_id].mbuf_addr[dtaTXContextList[tx_context_id].n_mbuf_addr_received] = mbuf_addr;
                            dtaTXContextList[tx_context_id].TXCompleteMap[mbuf_addr] = false;
                            data += sizeof(Addr);
                            TXDescriptor _desc = *(TXDescriptor*)data;
                            data += sizeof(TXDescriptor);
                            if (_desc.dtalen > 2048) {
                                printf("[LOG], %llu, DTA_TX, TX_DESC_SIZE_ERROR. dtalen: %u\n", curTick(), _desc.dtalen);
                                assert(_desc.dtalen <= 2048);
                            }
                            assert(dtaTXContextList[tx_context_id].descWaitingMbufAddr.size() == 0);
                            assert(dtaTXContextList[tx_context_id].descPayloadDMAWaiting.find(mbuf_addr) == dtaTXContextList[tx_context_id].descPayloadDMAWaiting.end());
                            dtaTXContextList[tx_context_id].descPayloadDMAWaiting[mbuf_addr] = _desc;
                            
                            dtaTXContextList[tx_context_id].n_mbuf_addr_received += 1;
                            dtaTXContextList[tx_context_id].n_desc_ready += 1;
                        }
                        #elif DTA_CONTIGUOUS_BUFFER == 1
                        // if n_mbuf_addr_received == 0 && current completion address is at the completion base address, adjust the txContiguousBufferTXTail to 0
                        if (dtaTXContextList[tx_context_id].n_mbuf_addr_received == 0 && 
                            getTXCompletionRingBaseAddr() == dtaTXContextList[tx_context_id].completion_addr) {
                            // Set TXContiguousBufferTXTail to 0
                            setTXContiguousBufferTXTail(0);
                        }
                        assert(getContiguousBufferBaseAddr() > 0);
                        // Parse the job request from CPU
                        n_job_packet_received = std::min(descAddrJobPacketNum, dtaTXContextList[tx_context_id].nb_pkts - dtaTXContextList[tx_context_id].n_mbuf_addr_received);
                        for (uint32_t i = 0; i < n_job_packet_received; i++) {
                            TXDescriptor _desc = *(TXDescriptor*)data;
                            data += sizeof(TXDescriptor);
                            // Calculate the mbuf address using contiguousBufferBaseAddr & txContiguousBufferTXTail
                            Addr mbuf_size = _desc.dtalen;
                            Addr prevTail = getTXContiguousBufferTXTail();
                            Addr mbuf_addr = getContiguousBufferBaseAddr() + prevTail;
                            dtaTXContextList[tx_context_id].mbuf_addr[dtaTXContextList[tx_context_id].n_mbuf_addr_received] = mbuf_addr;
                            dtaTXContextList[tx_context_id].TXCompleteMap[mbuf_addr] = false;
                            assert(dtaTXContextList[tx_context_id].descWaitingMbufAddr.size() == 0);
                            assert(dtaTXContextList[tx_context_id].descPayloadDMAWaiting.find(mbuf_addr) == dtaTXContextList[tx_context_id].descPayloadDMAWaiting.end());
                            dtaTXContextList[tx_context_id].descPayloadDMAWaiting[mbuf_addr] = _desc;
                            
                            dtaTXContextList[tx_context_id].n_mbuf_addr_received += 1;
                            dtaTXContextList[tx_context_id].n_desc_ready += 1;
                            // Update the txContiguousBufferTXTail
                            assert(prevTail + mbuf_size <= getContiguousBufferSize());
                            setTXContiguousBufferTXTail(prevTail + mbuf_size);
                        }
                        #endif
                    } else {
                        // This is mbuf data packet
                        // The mbuf data packet will be sent through m2func
                        // Have to find corresponding DTATXWorker to give the mbuf data
                        if (dtaTXContextList[tx_context_id].dma_offset == 64) {
                            assert(dtaTXContextList[tx_context_id].n_mbuf_addr_received > dtaTXContextList[tx_context_id].n_mbuf_data_received);
                            uint32_t target_idx = dtaTXContextList[tx_context_id].n_mbuf_data_received;
                            uint64_t mbuf_data_size = dtaTXContextList[tx_context_id].dma_offset;
                            Addr target_mbuf_addr = dtaTXContextList[tx_context_id].mbuf_addr[target_idx];
                            assert(target_mbuf_addr != 0);
                            DPRINTF(DDIO, "Parsing TX mbuf data packet from CPU with addr: 0x%lx, size: %lu, target mbuf addr: %#lx\n", pkt->getAddr(), pkt->getSize(), target_mbuf_addr);
                            // Find the corresponding DTATXWorker
                            DTATXWorker * target_worker = findDTATXWorkerWithMbufAddr(target_mbuf_addr);
                            if (target_worker) {
                                // Find the corresponding DTATXWorker
                                // Send the mbuf data to the DTATXWorker
                                uint8_t *data = pkt->getPtr<uint8_t>();
                                #if DTA_CONTIGUOUS_BUFFER == 1 && DTA_TX_WHOLE_DATA_M2FUNC == 1
                                // Calculate the received mbuf data size
                                uint64_t payload_size = target_worker->getDMASize();
                                uint64_t received_mbuf_data_size = dtaTXContextList[tx_context_id].n_mbuf_payload_m2func_received;
                                mbuf_data_size = std::min((uint64_t)(pkt->getSize()), (payload_size - received_mbuf_data_size));
                                if (mbuf_data_size == 0) {
                                    printf("[LOG], %llu, DTA_TX, TX_MBUF_DATA_SIZE_ERROR. mbuf_data_size: %lu, payload_size: %lu, received_mbuf_data_size: %lu\n", 
                                           curTick(), mbuf_data_size, payload_size, received_mbuf_data_size);
                                    assert(mbuf_data_size > 0);
                                }
                                // Adjust the n_mbuf_payload_m2func_received & Check if it reaches the payload size. If it reaches, adjust the n_mbuf_data_received & reset n_mbuf_payload_m2func_received
                                dtaTXContextList[tx_context_id].n_mbuf_payload_m2func_received += mbuf_data_size;
                                if (dtaTXContextList[tx_context_id].n_mbuf_payload_m2func_received >= payload_size) {
                                    // Reset the n_mbuf_payload_m2func_received
                                    dtaTXContextList[tx_context_id].n_mbuf_data_received += 1;
                                    dtaTXContextList[tx_context_id].n_mbuf_payload_m2func_received = 0;
                                }

                                #else
                                dtaTXContextList[tx_context_id].n_mbuf_data_received += 1;
                                #endif
                                target_worker->handleM2funcCompletion(data, mbuf_data_size);
                                
                                DPRINTF(DDIO, "Find the corresponding DTATXWorker with mbuf addr: %#lx, n_mbuf_data_received: %u, n_mbuf_addr_received: %u\n", target_mbuf_addr, dtaTXContextList[tx_context_id].n_mbuf_data_received, dtaTXContextList[tx_context_id].n_mbuf_addr_received);
                            } else {
                                // Have to wait for the DTATXWorker to be assigned
                                DPRINTF(DDIO, "Cannot find the corresponding DTATXWorker with mbuf addr: %#lx, n_mbuf_data_received: %u, n_mbuf_addr_received: %u\n", target_mbuf_addr, dtaTXContextList[tx_context_id].n_mbuf_data_received, dtaTXContextList[tx_context_id].n_mbuf_addr_received);
                                return false;
                            }
                        } else if (dtaTXContextList[tx_context_id].dma_offset < 64) {
                            // This case, multiple mbuf data is packed into one packet
                            // The number of mbuf data: pkt->getSize() / dtaTXContextList[tx_context_id].dma_offset
                            uint32_t n_mbuf_data = pkt->getSize() / dtaTXContextList[tx_context_id].dma_offset;
                            uint32_t mbuf_data_size = dtaTXContextList[tx_context_id].dma_offset;
                            uint8_t *data = pkt->getPtr<uint8_t>();
                            // Before give data to target_worker, we have to check all target_workers are not null
                            bool all_target_workers_assigned = true;
                            // worker check for-loop
                            uint32_t start_target_idx = dtaTXContextList[tx_context_id].n_mbuf_data_received;
                            for (uint32_t idx = 0; idx < n_mbuf_data; idx ++) {
                                uint32_t target_idx = start_target_idx + idx;
                                uint64_t target_mbuf_addr = dtaTXContextList[tx_context_id].mbuf_addr[target_idx];
                                assert(target_mbuf_addr != 0);
                                DTAQueue::DTATXWorker * target_worker = findDTATXWorkerWithMbufAddr(target_mbuf_addr);
                                if (!target_worker) {
                                    // No target worker.
                                    all_target_workers_assigned = false;
                                    DPRINTF(DDIO, "Cannot find the corresponding DTATXWorker with mbuf addr: %#lx, n_mbuf_data_received: %u, n_mbuf_addr_received: %u\n", target_mbuf_addr, dtaTXContextList[tx_context_id].n_mbuf_data_received, dtaTXContextList[tx_context_id].n_mbuf_addr_received);
                                    break;
                                }
                            }
                            if (all_target_workers_assigned) {
                                // All target workers are assigned
                                for (uint32_t idx = 0; idx < n_mbuf_data; idx ++) {
                                    uint32_t target_idx = start_target_idx + idx;
                                    uint64_t target_mbuf_addr = dtaTXContextList[tx_context_id].mbuf_addr[target_idx];
                                    assert(target_mbuf_addr != 0);
                                    DTAQueue::DTATXWorker * target_worker = findDTATXWorkerWithMbufAddr(target_mbuf_addr);
                                    assert(target_worker);
                                    
                                    // Send the mbuf data to the DTATXWorker
                                    target_worker->handleM2funcCompletion(data, mbuf_data_size);
                                    data += mbuf_data_size;
                                    dtaTXContextList[tx_context_id].n_mbuf_data_received += 1;
                                    DPRINTF(DDIO, "Find the corresponding DTATXWorker with mbuf addr: %#lx, n_mbuf_data_received: %u, n_mbuf_addr_received: %u\n", target_mbuf_addr, dtaTXContextList[tx_context_id].n_mbuf_data_received, dtaTXContextList[tx_context_id].n_mbuf_addr_received);
                                }
                            } else {
                                // No target worker.
                                return false;
                            }
                        }
                    }
                } else {
                    // Calculate the index of the job request packet
                    // Can calculate the index of the job request packet using the number of packets that are received (n_mbuf_addr_received)
                    packet_index = 1 + int((dtaTXContextList[tx_context_id].n_mbuf_addr_received - globalDTA->txFirstJobPacketNumMbufAddr) / globalDTA->restJobPacketNumMbufAddr);
                    DPRINTF(DDIO, "Parsing TX job request %dth packet from CPU with addr: 0x%lx, size: %lu\n", packet_index, pkt->getAddr(), pkt->getSize());

                    uint8_t *data = pkt->getPtr<uint8_t>();
                    // Parse the job request from CPU
                    n_job_packet_received = std::min(globalDTA->restJobPacketNumMbufAddr, dtaTXContextList[tx_context_id].nb_pkts - dtaTXContextList[tx_context_id].n_mbuf_addr_received);
                    for (uint32_t i = 0; i < n_job_packet_received; i++) {
                        Addr mbuf_addr = *(Addr*)data;
                        dtaTXContextList[tx_context_id].mbuf_addr[dtaTXContextList[tx_context_id].n_mbuf_addr_received] = mbuf_addr;
                        dtaTXContextList[tx_context_id].TXCompleteMap[mbuf_addr] = false;
                        data += sizeof(Addr);
                        // Check dtaTXContextList[tx_context_id].descWaitingMbufAddr with n_mbuf_addr_received to move the TXDesc to the dtaTXContextList[tx_context_id].descPayloadDMAWaiting
                        if (dtaTXContextList[tx_context_id].descWaitingMbufAddr.find(dtaTXContextList[tx_context_id].n_mbuf_addr_received) != dtaTXContextList[tx_context_id].descWaitingMbufAddr.end()) {
                            assert(dtaTXContextList[tx_context_id].descPayloadDMAWaiting.find(mbuf_addr) == dtaTXContextList[tx_context_id].descPayloadDMAWaiting.end());
                            TXDescriptor _desc = dtaTXContextList[tx_context_id].descWaitingMbufAddr[dtaTXContextList[tx_context_id].n_mbuf_addr_received];
                            dtaTXContextList[tx_context_id].descPayloadDMAWaiting[mbuf_addr] = _desc;
                            dtaTXContextList[tx_context_id].descWaitingMbufAddr.erase(dtaTXContextList[tx_context_id].n_mbuf_addr_received);
                        }
                        dtaTXContextList[tx_context_id].n_mbuf_addr_received += 1;
                    }
                    assert(dtaTXContextList[tx_context_id].n_mbuf_addr_received <= dtaTXContextList[tx_context_id].nb_pkts);
                    DPRINTF(DDIO, "Parsed TX job request %dth packet from CPU, %ld/%ld mbuf addresses are received\n", packet_index, dtaTXContextList[tx_context_id].n_mbuf_addr_received, dtaTXContextList[tx_context_id].nb_pkts);
                }
            }
        }
            return true;
        } else if (globalDTA->txM2funcMode == 1) {
        // Non-batched TX mode
        int tx_context_id = getParsingTargetTXContextID();
        if (tx_context_id == -1) {
            DPRINTF(DDIO, "Not enough TXContextList\n");
            return false;
        } else {
            if (!isActiveTXContext(tx_context_id)) {
                // First received TX job request.
                // Initialize the TX context
                // But, not using pkt's data because the pkt's data does not contain the TX job request data - only TX desc & ethernet data
                pushTXContextIDQueue((uint64_t)tx_context_id);
                DPRINTF(DDIO, "Parsing TX job request 0th packet from CPU with addr: 0x%lx, size: %lu\n", pkt->getAddr(), pkt->getSize());
                globalDTA->global_tx_job_id += 1;
                globalDTA->global_job_id += 1;
                dtaTXContextList[tx_context_id].tx_job_id = globalDTA->global_tx_job_id;
                dtaTXContextList[tx_context_id].global_job_id = globalDTA->global_job_id;
                dtaTXContextList[tx_context_id].valid = true;
                dtaTXContextList[tx_context_id].desc_addr = 0;
                dtaTXContextList[tx_context_id].completion_addr = 0;
                dtaTXContextList[tx_context_id].nb_pkts = 0;
                dtaTXContextList[tx_context_id].dma_offset = 0;
                dtaTXContextList[tx_context_id].n_mbuf_addr_received = 0;
                dtaTXContextList[tx_context_id].n_mbuf_data_received = 0;
                dtaTXContextList[tx_context_id].n_mbuf_payload_m2func_received = 0;
                dtaTXContextList[tx_context_id].n_sent = 0;
                dtaTXContextList[tx_context_id].n_tx_pkt_received = 0;
                dtaTXContextList[tx_context_id].descPayloadDMAAssigned.clear();
                dtaTXContextList[tx_context_id].descPayloadDMAWaiting.clear();
                dtaTXContextList[tx_context_id].descWaitingMbufAddr.clear();
                dtaTXContextList[tx_context_id].TXCompleteMap.clear();
                dtaTXContextList[tx_context_id].n_desc_ready = 0; 
            }
            // Then, parse the TX job request packet
            bool isDescPacket = true;
            Addr m2func_desc_addr_offset = 64;
            Addr m2func_data_addr_offset = 64 * 2;
            if (pkt->getAddr() == M2funcTXAddr + m2func_desc_addr_offset) {
                // This address is for TX descriptor packet
                isDescPacket = true;
            } else if (pkt->getAddr() >= M2funcTXAddr + m2func_data_addr_offset) {
                // This address is for TX mbuf data packet
                isDescPacket = false;
            } else {
                // This case, the packet is not descriptor packet
                assert(0 && "The packet address is not valid");
            }
            if (isDescPacket) {
                // First, have to check there are free workers. If no free worker, just return false
                if (!hasFreeTXWorker()) {
                    // No free worker, just return false
                    DPRINTF(DDIO, "No free DTATXWorker to handle the TX job request\n");
                    return false;
                }
                uint32_t descAddrJobPacketNum = 1; // 1 desc per job packet
                uint8_t *data = pkt->getPtr<uint8_t>();
                // First extract TXDescriptor from data
                TXDescriptor _desc = *(TXDescriptor*)data;
                data += sizeof(TXDescriptor);
                if (_desc.dtalen > 1600) {
                    printf("[LOG], %llu, DTA_TX, TX_DESC_SIZE_ERROR. dtalen: %u\n", curTick(), _desc.dtalen);
                    assert(_desc.dtalen <= 1600);
                }
                // Instead of using mbuf_addr, just use index as mbuf_addr
                uint64_t tx_pkt_id = dtaTXContextList[tx_context_id].n_tx_pkt_received;
                assert(dtaTXContextList[tx_context_id].descPayloadDMAAssigned.find(tx_pkt_id) == dtaTXContextList[tx_context_id].descPayloadDMAAssigned.end());
                dtaTXContextList[tx_context_id].descPayloadDMAAssigned[tx_pkt_id] = _desc;

                // Allocate worker here & parsing left part and push to worker
                DTATXWorker * targetWorker = getFreeTXWorker();
                assert(targetWorker != nullptr);
                assert(targetWorker->isFree());
                targetWorker->allocateWorker(tx_pkt_id, (uint64_t)_desc.dtalen, tx_context_id,
                    DTAQueue::DTATXWorker::workerState::PAYLOAD_PROCESSING, &(dtaTXContextList[tx_context_id].descPayloadDMAAssigned[tx_pkt_id]));
                // Adjust offset, as data will be sent through m2func
                targetWorker->adjustOffset(_desc.dtalen);
                // Give left part of the TX job request to the target worker
                assert(!targetWorker->isDMAComplete());
                // Calculate the received mbuf data size
                uint64_t payload_size = targetWorker->getDMASize();
                uint64_t received_data_size = targetWorker->getDMAReceivedSize();
                uint64_t mbuf_data_size = std::min((uint64_t)(pkt->getSize() - sizeof(TXDescriptor)), (payload_size - received_data_size));
                if (mbuf_data_size == 0) {
                    printf("[LOG], %llu, DTA_TX, TX_DESC_REQ_PARSE_SIZE_ERROR. mbuf_data_size: %lu, payload_size: %lu, received_data_size: %lu\n", 
                           curTick(), mbuf_data_size, payload_size, received_data_size);
                    assert(mbuf_data_size > 0);
                }
                targetWorker->handleM2funcCompletion(data, mbuf_data_size);

                // Check if target worker is complete or not. If complete, update n_tx_pkt_received
                if (targetWorker->isDMAComplete()) {
                    // If the target worker is complete, update n_tx_pkt_received
                    dtaTXContextList[tx_context_id].n_tx_pkt_received += 1;
                    DPRINTF(DDIO, "TX job request is complete with tx_context_id: %d, n_tx_pkt_received: %u\n", tx_context_id, dtaTXContextList[tx_context_id].n_tx_pkt_received);
                } else {
                }

            } else {
                // This is mbuf data packet
                // The mbuf data packet will be sent through m2func
                // Have to find corresponding DTATXWorker to give the mbuf data
                uint64_t target_idx = dtaTXContextList[tx_context_id].n_tx_pkt_received;
                DTATXWorker * targetWorker = findDTATXWorkerWithMbufAddr(target_idx);
                assert(targetWorker != nullptr);
                if (targetWorker) {
                    // Send the mbuf data to the DTATXWorker
                    uint8_t *data = pkt->getPtr<uint8_t>();
                    assert(!targetWorker->isDMAComplete());
                    // Calculate the received mbuf data size
                    uint64_t payload_size = targetWorker->getDMASize();
                    uint64_t received_mbuf_data_size = targetWorker->getDMAReceivedSize();
                    uint64_t mbuf_data_size = std::min((uint64_t)(pkt->getSize()), (payload_size - received_mbuf_data_size));
                    if (mbuf_data_size == 0) {
                        printf("[LOG], %llu, DTA_TX, TX_MBUF_DATA_SIZE_ERROR. mbuf_data_size: %lu, payload_size: %lu, received_mbuf_data_size: %lu\n", 
                               curTick(), mbuf_data_size, payload_size, received_mbuf_data_size);
                        assert(mbuf_data_size > 0);
                    }
                    targetWorker->handleM2funcCompletion(data, mbuf_data_size);

                    // Check if target worker is complete or not. If complete, update n_tx_pkt_received
                    if (targetWorker->isDMAComplete()) {
                        // If the target worker is complete, update n_tx_pkt_received
                        dtaTXContextList[tx_context_id].n_tx_pkt_received += 1;
                        DPRINTF(DDIO, "TX job request is complete with tx_context_id: %d, n_tx_pkt_received: %u\n", tx_context_id, dtaTXContextList[tx_context_id].n_tx_pkt_received);
                    } else {
                    }
                } else {
                    // Have to wait for the DTATXWorker to be assigned
                    DPRINTF(DDIO, "Cannot find the corresponding DTATXWorker with mbuf addr: %#lx, n_tx_pkt_received: %u\n", target_idx, dtaTXContextList[tx_context_id].n_tx_pkt_received);
                    return false;
                }
            }
        }
            return true;
        } else {
            printf("[LOG], %llu, DTA_TX, INVALID_TX_M2FUNC_MODE: %u\n", curTick(), globalDTA->txM2funcMode);
            assert(0 && "Invalid txM2funcMode");
        }
    } else {
        assert(0 && "The packet is not a job request");
    }
}


// Request Sender part
bool 
DTA::sendTimingReqToNIC(PacketPtr pkt) 
{   
    // Send M2func RD/WR request to DTA
    assert(isDTAEnabled());
    assert(ioCache != nullptr);
    return ioCache->sendTimingReqtoNIC(pkt);
}

void
DTA::sendAtomicReqToNIC(PacketPtr pkt)
{
    // Send M2func RD/WR request to DTA
    assert(isDTAEnabled());
    assert(ioCache != nullptr);
    ioCache->sendAtomicReqtoNIC(pkt);

    recvTimingRespfromNIC(pkt);
}

void
DTA::sendRequestToNIC()
{
    // Send the request to NIC - internally call sendTimingReqToNIC
    assert(isDTAEnabled());
    assert(ioCache != nullptr);
    
    // Check the CXL.mem RD/WR request queue
    if (ioCache->isIOPortWaitingOnRetry()) {
        // Do nothing for now. Just wait for the retry request
        return;
    } 
    if (cxlReqQueue.empty()) {
        // No request to send
        return;
    }
    if (ioCache->system->isTimingMode()) {
        PacketPtr pkt = cxlReqQueue.front();
        bool pktIsRead  = pkt->isRead();
        bool pktIsWrite = pkt->isWrite();
        unsigned _pktSize = pkt->getSize(); // capture before send (posted write freed by NIC during send)
        // Posted TX write (no CXL.mem write-ack) when --no-write-ack is set.
        // The NIC then deletes the packet during the send, so pkt must not be dereferenced
        // afterward (handled below via the captured _pktSize / pktIsWrite).
        if (txNoWriteAck && pktIsWrite) pkt->setNoResponse();
        #if DTA_TX_FLOW_CONTROL == 1
        // numCXLWRSent flow control is released by the write-ack; posted writes get no ack,
        // so skip it for them (TX completion is tracked via TXCompleteMap at worker push
        // time, independent of the ack).
        if (!txNoWriteAck && pktIsWrite) {
            if (numCXLWRSent >= numCXLWRMAX) {
                return;
            }
        }
        #endif
        bool success = sendTimingReqToNIC(pkt);
        if (success) {
            if (pktIsRead) {
                // CXL RD request to read the RX data from the NIC
                numSentM2funcRXReq++;
                allocDTARequest(pkt);
            } else if (pktIsWrite) {
                // CXL WR request to write the TX data to the NIC
                numSentM2funcTXReq++;
                // NOTE: with --no-write-ack (txNoWriteAck), pkt may already be freed by the
                // NIC; use the captured _pktSize and do not dereference pkt here.
                DPRINTF(DDIO, "[LOG], %llu, DTA TX request with size %u B sent to NIC. numSentM2funcTXReq: %llu\n",
                    curTick(), _pktSize, numSentM2funcTXReq);
                #if DTA_TX_FLOW_CONTROL == 1
                if (!txNoWriteAck) {
                    numCXLWRSent += 1;
                }
                #endif
            }
            cxlReqQueue.pop_front();
        } else {
            // Have to skip the request
            ioCache->setIOPortWaitingOnRetry();
        }
    } else if (ioCache->system->isAtomicMode()) {
        while (!cxlReqQueue.empty()) {
            // Send every request in the queue to send in zero time
            PacketPtr pkt = cxlReqQueue.front();
            if (pkt->isRead()) {
                // CXL RD request to read the RX data from the NIC
                numSentM2funcRXReq++;
                allocDTARequest(pkt);
            } else if (pkt->isWrite()) {
                // CXL WR request to write the TX data to the NIC
                numSentM2funcTXReq++;
            }
            cxlReqQueue.pop_front();
            sendAtomicReqToNIC(pkt);
        }
    }
    
}

// Dynamic shared PRI read budget. Each epoch, re-allocate the 512
// outstanding-read budget across queues proportional to recent demand (valid
// responses), with a per-queue floor for proactivity. Busy queues get a
// larger cap (a shared pool that flows to where packets arrive); idle/light
// queues get ~floor, so they hold few speculative reads. When demand is zero
// everywhere (deep idle) it falls back to the static even split so the pool
// stays proactively provisioned.
void
DTA::reallocRdBudget()
{
    uint64_t totalDemand = 0;
    for (uint32_t q = 0; q < numDTAQueues; q++)
        totalDemand += dtaQueues[q]->rdDemandWin;

    const uint32_t evenSplit = numCXLRDMAX / numDTAQueues;
    if (totalDemand == 0) {
        for (uint32_t q = 0; q < numDTAQueues; q++) {
            dtaQueues[q]->dynRdCap = evenSplit;
            dtaQueues[q]->rdDemandWin = 0;
        }
        return;
    }
    // floor reserved per queue, remainder distributed by demand share.
    const uint64_t reserved = (uint64_t)rdBudgetFloor * numDTAQueues;
    const uint64_t distributable =
        (numCXLRDMAX > reserved) ? (numCXLRDMAX - reserved) : 0;
    for (uint32_t q = 0; q < numDTAQueues; q++) {
        uint64_t share = distributable * dtaQueues[q]->rdDemandWin / totalDemand;
        dtaQueues[q]->dynRdCap = rdBudgetFloor + (uint32_t)share;
        dtaQueues[q]->rdDemandWin = 0;
    }
}

void
DTA::makeCXLRDReq()
{
    //Check threshold to determine whether to send the RD request to NIC
    uint64_t numCXLRDMAX_per_queue = numCXLRDMAX / numDTAQueues;
    uint64_t currentSentCXLRDReq = 0;
    // Calculate currentSentCXLRDReq
    for (uint32_t dta_queue_id = 0; dta_queue_id < numDTAQueues; dta_queue_id++) {
        currentSentCXLRDReq += dtaQueues[dta_queue_id]->num_free_request_in_NIC;
    }
    // Refresh the dynamic per-queue caps once per epoch.
    if (sharedRdBudget && curTick() - lastRdBudgetTick >= rdBudgetEpoch) {
        reallocRdBudget();
        lastRdBudgetTick = curTick();
    }
    for (uint32_t dta_queue_id = 0; dta_queue_id < numDTAQueues; dta_queue_id++) {
        bool hasRXContext = dtaQueues[dta_queue_id]->hasRXContextIDQueue();
        if (hasRXContext) {
            uint64_t rx_context_ptr = dtaQueues[dta_queue_id]->topRXContextIDQueue();
            // Per-queue cap: the dynamic shared-budget allocation when enabled,
            // else the static even split.
            uint64_t perQueueCap = sharedRdBudget ?
                dtaQueues[dta_queue_id]->dynRdCap : numCXLRDMAX_per_queue;
            if (dtaQueues[dta_queue_id]->checkThreshold(rx_context_ptr) && (dtaQueues[dta_queue_id]->num_free_request_in_NIC < perQueueCap)) { // flexible & fixed
                PacketPtr pkt = dtaQueues[dta_queue_id]->createDTARequest(rx_context_ptr);
                if (cxlReqQueue.size() < cxlReqQueueMaxSize) {
                    cxlReqQueue.push_back(pkt);
                    assert(dtaQueues[dta_queue_id]->dtaRXContextList[rx_context_ptr].valid);
                    dtaQueues[dta_queue_id]->num_free_request_in_NIC++;
                    currentSentCXLRDReq++;
                } else {
                    // Drop the packet
                    delete pkt;
                }
            }
        }
    }
}

// Adaptive PRI budget-check frequency: gate wrapper used by the two periodic
// call sites (tick / cxlSendTick). With pri_freq_adapt_enable=false the call
// is unconditional.
void
DTA::makeCXLRDReqGated()
{
    if (!priFreqAdaptEnable) {
        makeCXLRDReq();
        return;
    }
    if (curTick() < nextPriCheckTick)
        return;
    // Per check, up to priCheckBurst issue passes (each pass issues at most
    // one read per queue). Default 1 = plan section 2.2. Single-queue 64B
    // line-rate configs need ~1.2 Greq/s while one pass per ns gives exactly
    // numDTAQueues Greq/s, so 1-queue runs use --pri-check-burst=2 to keep
    // the base cadence sufficient (the per-queue window still bounds total
    // outstanding reads).
    for (uint32_t i = 0; i < priCheckBurst; i++)
        makeCXLRDReq();
    nextPriCheckTick = curTick() + priCheckInterval;
    priArmCheckEvent();
}

// On a timeout-invalid response: lower the check rate (interval up).
void
DTA::priApplyLower()
{
    if (!priFreqAdaptEnable)
        return;
    const Tick old = priCheckInterval;
    switch (priLowerScheme) {
      case PriLowerScheme::LMult:
        priCheckInterval = std::min(priCheckInterval * 2, priIntervalMax);
        break;
      case PriLowerScheme::LAdd:
        priCheckInterval = std::min(priCheckInterval + priDelta, priIntervalMax);
        break;
    }
    // Re-anchor only when the interval actually grew. At saturation
    // (I already at I_max) the anchor from the last gated check stays, so
    // the throttled steady-state period is exactly I_max — re-anchoring on
    // every invalid would stretch it to I_max + T + RTT and break the
    // analytic R_egress = numDTAQueues / I_max.
    if (priCheckInterval != old) {
        nextPriCheckTick = curTick() + priCheckInterval;
        priArmCheckEvent();
    }
}

// On a valid RX data response: raise the check rate (interval down) to
// restore outstanding reads up to the budget quickly.
void
DTA::priApplyRaise()
{
    if (!priFreqAdaptEnable || priCheckInterval == priIntervalBase)
        return;
    switch (priRaiseScheme) {
      case PriRaiseScheme::RReset:
        priCheckInterval = priIntervalBase;
        break;
      case PriRaiseScheme::RMult:
        priCheckInterval = std::max(priCheckInterval / 2, priIntervalBase);
        break;
      case PriRaiseScheme::RAdd:
        priCheckInterval = (priCheckInterval > priIntervalBase + priDelta) ?
            priCheckInterval - priDelta : priIntervalBase;
        break;
    }
    // Re-anchor so the recovered cadence applies now, not after the previous
    // (long) deferral expires.
    nextPriCheckTick = curTick() + priCheckInterval;
    priArmCheckEvent();
}

// Keep the gated check alive when the DTA tick goes idle: while the interval
// is throttled above base, schedule a wake-up at nextPriCheckTick. At base
// the tick/cxlSendTick cadence (or the response-arrival restartClock) covers
// every check, so no extra event load is added on the hot path.
void
DTA::priArmCheckEvent()
{
    // Always clear a stale arm first: a raise back to base would otherwise
    // leave a far-future wakeup from the throttled phase pending.
    if (priCheckEvent.scheduled())
        deschedule(priCheckEvent);
    if (priCheckInterval <= priIntervalBase)
        return;
    schedule(priCheckEvent, std::max(nextPriCheckTick, curTick() + 1));
}

void
DTA::priCheckKick()
{
    if (!isDTAEnabled() || nicPushRxEnable)
        return;
    // Restart the DTA tick; the gate in makeCXLRDReqGated passes since
    // curTick() >= nextPriCheckTick by construction.
    if (!tickEvent.scheduled())
        restartClock();
}
// ---------------------------------------------------------------------------

// Request Tracker: track the sent request to NIC and track the response is coming or not
void
DTA::allocDTARequest(PacketPtr pkt)
{
    // Allocate new DTA request tracker entry
    assert(isDTAEnabled());
    assert(dtaRequestTracker.find(pkt->req) == dtaRequestTracker.end());
    dtaRequestTracker[pkt->req] = false;
}

bool 
DTA::findDTARequest(PacketPtr pkt)
{
    // Find the DTA request tracker entry
    assert(isDTAEnabled());
    if (dtaRequestTracker.find(pkt->req) != dtaRequestTracker.end()) {
        return true;
    } else {
        return false;
    }
}

void 
DTA::freeDTARequest(PacketPtr pkt) 
{
    // Free the DTA request tracker entry 
    assert(isDTAEnabled());
    RequestPtr req = pkt->req;
    assert(dtaRequestTracker.find(req) != dtaRequestTracker.end());
    dtaRequestTracker.erase(req);

    if (!enableFlitPacking) {
        // Get target queue ID
        if (M2funcRXAddrQueueMap.find(pkt->getAddr()) == M2funcRXAddrQueueMap.end()) {
            printf("Error: Cannot find the target queue ID for the RX address: %lx\n", pkt->getAddr());
            panic("Error: Cannot find the target queue ID for the RX address: %lx\n", pkt->getAddr());
        }
        uint32_t targetQueueID = M2funcRXAddrQueueMap[pkt->getAddr()];
        if (dtaQueues[targetQueueID]->hasRXContextIDQueue()) {
            uint64_t rx_context_ptr = dtaQueues[targetQueueID]->topRXContextIDQueue();

            if (dtaQueues[targetQueueID]->dtaRXContextList[rx_context_ptr].valid) {
                if (dtaQueues[targetQueueID]->dtaRXContextList[rx_context_ptr].rx_job_id == pkt->getJobID()) {
                    // The request is the response for the RX job
                    // Increase the number of free request in NIC
                    dtaQueues[targetQueueID]->num_free_request_in_NIC--;
                }
            }
        }
    }
}

void 
DTA::sendIOCacheRequest()
{
    // check the iocache request queue
    // try send request to iocache
    // Have to check iocache is blocked or not
    // If full, have to wait for the retry
    unsigned int maxIOCacheReqPerCycle = 1;
    if (cxlClkPeriod == 125) {
        maxIOCacheReqPerCycle = 4;  // 8GHz: backward compatible
    } else if (cxlClkPeriod >= 62 && cxlClkPeriod < 125) {
        maxIOCacheReqPerCycle = 8;  // 16GHz
    } else if (cxlClkPeriod > 0 && cxlClkPeriod < 62) {
        maxIOCacheReqPerCycle = 16;  // 32GHz+
    }
    if (!hasIOCacheRequestQueue())
        return;

    for (unsigned int sent = 0; sent < maxIOCacheReqPerCycle; ++sent) {
        if (ioCache->isBlocked()) {
            break;
        }
        if (!hasIOCacheRequestQueue())
            break;
        PacketPtr pkt = ioCacheRequestQueue.front();
        // The NTX per-packet IOMMU round trip is charged PER-WORKER on the
        // packet-data DMA path, before the request is enqueued (see
        // DTA::iommuStallCheck in DTARX/TXWorker::DTAWork), so different workers'
        // translations overlap. Nothing to do at this shared send queue.
        bool success = ioCache->recvTimingReqfromDTA(pkt);
        if (success) {
            ioCacheRequestQueue.pop_front();
        } else {
            break;
        }
    }
}

void
DTA::recvTimingRespfromNIC(PacketPtr pkt)
{   
    // Receive M2func RD/WR response from NIC - it can be RD/WR response
    assert(isDTAEnabled());
    assert(pkt->isResponse());
    // Get target queue ID
    if (pkt->isRead()) {
        if (M2funcRXAddrQueueMap.find(pkt->getAddr()) == M2funcRXAddrQueueMap.end()) {
            printf("Error: Cannot find the target queue ID for the RX address: %lx\n", pkt->getAddr());
            panic("Error: Cannot find the target queue ID for the RX address: %lx\n", pkt->getAddr());
        }
        uint32_t targetQueueID = M2funcRXAddrQueueMap[pkt->getAddr()];
        // NIC pri_timeout-expired invalid response. This is a PRI
        // rate-control signal only: drop the response without touching any
        // job/context state (no completion write, no context clear/pop) so
        // the NTX just perceives a very slow response. Returning the window
        // slot below lets the periodic makeCXLRDReq re-issue a read for
        // whichever context is at the queue head. The tracker entry is
        // erased directly (not via freeDTARequest, whose !enableFlitPacking
        // path would decrement num_free_request_in_NIC a second time).
        // This path only exists when pri_timeout is enabled.
        if (pkt->isPriTimeout()) {
            assert(pkt->isRXFifoEmpty());
            if (findDTARequest(pkt)) {
                dtaRequestTracker.erase(pkt->req);
            }
            assert(dtaQueues[targetQueueID]->num_free_request_in_NIC > 0);
            dtaQueues[targetQueueID]->num_free_request_in_NIC--;
            // This is the rate signal: lower the check rate.
            priApplyLower();
            // Keep the refill loop alive: the freed slot is re-issued by the
            // (gated) periodic check, which needs the clock running.
            if (!tickEvent.scheduled())
                restartClock();
            delete pkt;
            return;
        }
        // Any valid RX data response (matching or speculative job) raises the
        // check rate back toward base. Zeroed responses (isRXFifoEmpty without
        // PriTimeout, pre-loadgen handshake) adapt nothing.
        if (!pkt->isRXFifoEmpty()) {
            // Per-queue demand signal for shared-budget re-allocation
            // (functional, so unconditional). A valid response == this queue
            // actually consumed a pre-queued read for a real packet.
            dtaQueues[targetQueueID]->rdDemandWin++;
            if (priFreqAdaptEnable)
                priApplyRaise();
        }
        if (dtaQueues[targetQueueID]->hasRXContextIDQueue() &&
            dtaQueues[targetQueueID]->dtaRXContextList[dtaQueues[targetQueueID]->topRXContextIDQueue()].valid && 
            dtaQueues[targetQueueID]->dtaRXContextList[dtaQueues[targetQueueID]->topRXContextIDQueue()].rx_job_id == pkt->getJobID()) {
            // TODO - maybe we have to disable checking the job id is same as current RX job id - after the load gen is started & job is correctly working - to handle packed flit.
            // For packed flit, job can be different. 
            uint64_t rx_context_ptr = dtaQueues[targetQueueID]->topRXContextIDQueue();
            if (findDTARequest(pkt)) {
                freeDTARequest(pkt);
                assert(pkt->isRead());
                // Push to the worker waiting queue
                // Check the packet data - contain only 0s
                uint8_t* data = pkt->getPtr<uint8_t>();
                bool allZero = false;
                // Now use pkt's isRXFifoEmpty() flag to know whether rx fifo is empty or not (load-gen is not started yet)
                if (pkt->isRXFifoEmpty()) {
                    allZero = true;
                }
        
                if (allZero) {
                    DPRINTF(DDIO, "DTA receive response from NIC. But the packet data is all 0s\n");
                    printf("[NO_ETH_RX_PACKET]: DTA receive response from NIC. But the packet data is all 0s pkt's job id: %llu\n", pkt->getJobID());
                    delete pkt;
                    // Have to write -1 to the completion address to notify the host that the packet is not received
                    // Make the Request
                    // Make the data
                    
                    PacketPtr wr_pkt;
                    uint8_t *data;
                    // If multi buffer is enabled, we have to write empty descriptors to the desc_addr
                    RequestPtr req = std::make_shared<Request>(dtaQueues[targetQueueID]->dtaRXContextList[rx_context_ptr].desc_addr, cacheLineSize, 0, requestorId);
                    req->taskId(context_switch_task_id::DMA);
                    wr_pkt = new Packet(req, MemCmd::WriteReq);
                    // Make the data
                    data = new uint8_t[cacheLineSize];
                    memset(data, 0, cacheLineSize);
                    
                    wr_pkt->allocate();
                    wr_pkt->setData(data);
                    wr_pkt->setFromDTA();
                    wr_pkt->setDTAQueueID(targetQueueID);
                    wr_pkt->setGlobalJobID(dtaQueues[targetQueueID]->dtaRXContextList[rx_context_ptr].global_job_id);

                    delete[] data;

                    assert(ioCache != nullptr);
                    pushIOCacheRequestQueue(wr_pkt);

                    //decrement the number of free request in NIC
                    dtaQueues[targetQueueID]->num_free_request_in_NIC--;

                    // Reset the RX context
                    dtaQueues[targetQueueID]->clearDTARXContext(rx_context_ptr);

                    // Pop the RX context ID queue
                    dtaQueues[targetQueueID]->popRXContextIDQueue();

                    return;
                    
                } else {
                    DPRINTF(DDIO, "[LOG], %llu, FlitPacking_recvTimingRespFromNIC, RXJobID: %d, RXContextID: %d, Push the packet to the workerWaitingQueue\n",
                        curTick(), dtaQueues[targetQueueID]->dtaRXContextList[rx_context_ptr].rx_job_id, rx_context_ptr);
                    dtaQueues[targetQueueID]->workerWaitingQueue.push_back(std::pair<PacketPtr, uint64_t>(pkt, 0)); /*PacketUsedOffset*/

                    if (!enableFlitPacking) {
                        if (pkt->isDdioHeader()) {
                            // Only increase the n_recv when the packet is the header of the ethernet packet
                            // If not, it means one ethernet packet is not fully received from NIC (partially received in CXL flit size unit)
                            dtaQueues[targetQueueID]->dtaRXContextList[rx_context_ptr].n_recv++; 
                        } else {
                            // This is the continuation of the previous packet
                            dtaQueues[targetQueueID]->dtaRXContextList[rx_context_ptr].n_extra_cxl_req_received++;
                        }     
                    }

                    // If tickEvent is not running, start the clock
                    rxTick = true;
                    if (rxTick && !tickEvent.scheduled()) {
                        restartClock();
                    }  
                }
            } else {
                panic("Error: DTA receive response. But cannot find the DTA request\n");
            }
            
        } else {
            // Also, for the RX, this can happen when there are no ethernet packets to receive from the NIC. DTARXContext is already cleared from the previous CXL resp with all 0s
            // Check the findDTARequest function
            if (pkt->isRXFifoEmpty()) {
            // If the RX FIFO is empty, it means there are no packets to receive from the NIC
            // This is the case when the RX job is not started yet, or the RX job is already completed
                // Decrement the number of free request in NIC
                dtaQueues[targetQueueID]->num_free_request_in_NIC--;
                delete pkt;
            } else {
                dtaQueues[targetQueueID]->workerWaitingQueue.push_back(std::pair<PacketPtr, uint64_t>(pkt, 0)); /*PacketUsedOffset*/

                assert(enableFlitPacking);

                if (findDTARequest(pkt)) {
                    freeDTARequest(pkt);
                }

                // If tickEvent is not running, start the clock
                rxTick = true;
                if (rxTick && !tickEvent.scheduled()) {
                    restartClock();
                }  
            }
        }
    } else if (pkt->isWrite()) {
        // Nothing to do now. But we can add some stats here.
        // This is the response for the TX packet write request, which is sent to the NIC
        #if DTA_TX_FLOW_CONTROL == 1
        if (numCXLWRSent > 0) {
            numCXLWRSent--;
        }
        #endif
        delete pkt;
    } else {
        // This is the response for the completion status request
        // Nothing to do now. Just delete the packet
        delete pkt;
    }


}


// =====================================================================
// NIC Push RX (CXL.cache WrCur / GO_WritePull) — DTA side
// =====================================================================

int32_t
DTA::getDTAQueueFromPushAddr(Addr addr, bool isCtrl) const
{
    const auto& m = isCtrl ? pushRxCtrlAddrQueueMap : pushRxDataAddrQueueMap;
    for (auto &it : m) {
        Addr base = it.first;
        if (addr >= base && addr < (base + pushRxRangePerQueue))
            return (int32_t)it.second;
    }
    return -1;
}

void
DTA::recvWrCur(PacketPtr pkt, BaseCache::NicRxPushPort* port)
{
    assert(isDTAEnabled());
    assert(nicPushRxEnable);
    assert(port != nullptr);

    int32_t q = getDTAQueueFromPushAddr(pkt->getAddr(), /*isCtrl=*/true);
    if (q < 0) {
        panic("DTA::recvWrCur: ctrl addr 0x%lx does not map to any queue\n",
              (unsigned long)pkt->getAddr());
    }

    DTAQueue* dq = dtaQueues[q];
    // Admission control counts both:
    //   - outstanding (granted GO_WritePull but data not yet arrived)
    //   - already-buffered flits sitting in workerWaitingQueue
    // against the same pushRxBufferCapacity. This makes backpressure naturally
    // trigger when the worker pipeline can't keep up (e.g. RXContext not yet
    // valid, or workers stuck waiting on mbuf addresses), preventing
    // workerWaitingQueue from growing unboundedly.
    uint32_t inUse = dq->pushRxOutstanding + (uint32_t)dq->workerWaitingQueue.size();
    if (inUse < dq->pushRxBufferCapacity) {
        // Capacity available: grant a credit by sending GO_WritePull immediately.
        dq->pushRxOutstanding++;
        // GO_WritePull is a WriteResp (cmd flipped from WriteReq via makeResponse()).
        // WriteResp has no HasData attribute, so we do NOT call setData(). Queue ID
        // is recovered by the NIC from the response address (ctrl range), and the
        // mere arrival of the response is the credit token.
        pkt->makeResponse();
        Tick rdelay = pkt->headerDelay + pkt->payloadDelay;
        pkt->headerDelay = pkt->payloadDelay = 0;
        port->schedResp(pkt, curTick() + rdelay);
    } else {
        // No capacity: park the WrCur. Backpressure is implemented by NOT responding yet.
        dq->pendingWrCurQueue.push_back(std::make_pair(pkt, port));
    }
}

void
DTA::recvPushRxData(PacketPtr pkt, BaseCache::NicRxPushPort* port)
{
    assert(isDTAEnabled());
    assert(nicPushRxEnable);
    assert(port != nullptr);

    int32_t q = getDTAQueueFromPushAddr(pkt->getAddr(), /*isCtrl=*/false);
    if (q < 0) {
        panic("DTA::recvPushRxData: data addr 0x%lx does not map to any queue\n",
              (unsigned long)pkt->getAddr());
    }

    DTAQueue* dq = dtaQueues[q];

    // Pushed RX data is fire-and-forget: NIC marks it isNoResponse(), so we
    // do not send a WriteResp back. Just consume payload and free the packet.
    // (Admission was already granted earlier via GO_WritePull on the ctrl channel.)

    // 1) Build a worker-input packet (ReadResp-shaped, mirroring the payload
    //    layout used by recvTimingRespfromNIC) so DTARXWorker::processDTAResponsePacked
    //    can consume it unchanged.
    RequestPtr workReq = std::make_shared<Request>(pkt->getAddr(), pkt->getSize(), 0,
                                                   requestorId);
    PacketPtr workPkt = new Packet(workReq, MemCmd::ReadResp);
    workPkt->allocate();
    if (pkt->hasData()) {
        workPkt->setData(pkt->getConstPtr<uint8_t>());
    }
    if (pkt->isDdioHeader()) workPkt->setDdioHeader();
    workPkt->setDTAQueueID((uint32_t)q);
    workPkt->setRealRespSize(pkt->getRealReqSize() ? pkt->getRealReqSize()
                                                   : pkt->getSize());

    // 2) Push to worker waiting queue and trigger DTARXStateMachine via tick
    dq->workerWaitingQueue.push_back(std::make_pair(workPkt, (uint64_t)0));
    rxTick = true;
    if (!tickEvent.scheduled())
        restartClock();

    // 3) Decrement outstanding and try to drain any parked WrCur (sends GO_WritePull)
    assert(dq->pushRxOutstanding > 0);
    dq->pushRxOutstanding--;
    dq->tryDrainPendingWrCur();

    // 4) Free the original WriteReq packet (no response sent).
    delete pkt;
}

void
DTA::DTAQueue::tryDrainPendingWrCur()
{
    // Match the admission rule in DTA::recvWrCur: count outstanding +
    // workerWaitingQueue against pushRxBufferCapacity.
    while (!pendingWrCurQueue.empty() &&
           (pushRxOutstanding + (uint32_t)workerWaitingQueue.size())
               < pushRxBufferCapacity) {
        auto front = pendingWrCurQueue.front();
        pendingWrCurQueue.pop_front();
        PacketPtr wrCurPkt = front.first;
        BaseCache::NicRxPushPort* port = front.second;
        pushRxOutstanding++;

        // GO_WritePull = WriteResp from a WriteReq; no HasData, so don't setData.
        // Queue ID is recovered at the NIC from the response address (ctrl range).
        wrCurPkt->makeResponse();
        Tick rdelay = wrCurPkt->headerDelay + wrCurPkt->payloadDelay;
        wrCurPkt->headerDelay = wrCurPkt->payloadDelay = 0;
        port->schedResp(wrCurPkt, curTick() + rdelay);
    }
}


void
DTA::recvTimingRespfromCache(PacketPtr pkt, gem5::Tick when)
{
    // Receive DMA response from the cache
    assert(isDTAEnabled());
    assert(when >= curTick());
    auto it = DMARespWaitingQueue.end();
    while (it != DMARespWaitingQueue.begin()) {
        --it;
        if (it->tick <= when) {
            DMARespWaitingQueue.emplace(++it, when, pkt);
            return;
        }
    }
    
    // If the queue is empty or, this new packet should be the first one, explicitly call the schedDMACompletionEvent
    DMARespWaitingQueue.emplace_front(when, pkt);
    schedDMACompletionEvent(when);

}

void 
DTA::schedDMACompletionEvent(gem5::Tick when)
{
    if (when != MaxTick) {
        when = (when > (curTick() + 1)) ? when : (curTick() + 1);
        if (!dmaCompletionEvent.scheduled()) {
            schedule(dmaCompletionEvent, when);
        } else {
            reschedule(dmaCompletionEvent, when);
        }
    }
}

void
DTA::handleDMACompletion()
{   
    // Pop the packet from the DMARespWaitingQueue
    // This function is scheduled by the Event
    assert(isDTAEnabled());
    assert(DMARespWaitingQueue.size() > 0);
    WaitingPacket wp = DMARespWaitingQueue.front();
    DMARespWaitingQueue.pop_front();
    PacketPtr pkt = wp.pkt;
    if (pkt->isRXDMA()) {
        // RX DMA response - write response
        int dtaQueueID = pkt->getDTAQueueID();
        assert(dtaQueueID >= 0 && dtaQueueID < numDTAQueues);
        int workerID = pkt->getWorkerID();
        assert(workerID >= 0 && workerID < dtaQueues[dtaQueueID]->numDTARXWorker);

        DTAQueue::DTARXWorker* worker = dtaQueues[dtaQueueID]->dtaRXWorkerList[workerID];
        if (worker->isDeleting()) {
            // We will drop the packet & free the worker
            // This can happen when load gen is not started
            DPRINTF(DDIO, "[LOG], %llu, DTA, RXContextID: %d, Worker[%d] is deleting. Drop the packet and free the worker\n", curTick(), worker->getRxContextID(), workerID);
            worker->freeWorker();
        } else {
            assert(worker->getState() != DTAQueue::DTARXWorker::workerState::IDLE);
            worker->handleDMACompletion(pkt);
        }

        delete pkt;
    } else if (pkt->isTXDMA()) {
        // TX DMA response - read response
        int dtaQueueID = pkt->getDTAQueueID();
        assert(dtaQueueID >= 0 && dtaQueueID < numDTAQueues);
        int workerID = pkt->getWorkerID();
        assert(workerID >= 0 && workerID < dtaQueues[dtaQueueID]->numDTATXWorker);

        DTAQueue::DTATXWorker* worker = dtaQueues[dtaQueueID]->dtaTXWorkerList[workerID];
        assert(worker->getState() != DTAQueue::DTATXWorker::workerState::IDLE);
        worker->handleDMACompletion(pkt);

        delete pkt;
    }
    else if (completionInfoFlexible && pkt->isRXDescWB()) {
        int dtaQueueID = pkt->getDTAQueueID();
        assert(dtaQueueID >= 0 && dtaQueueID < numDTAQueues);
        uint64_t global_job_id = pkt->getGlobalJobID();
        uint64_t cacheLineSizeLog2 = 6;
        assert(1 << cacheLineSizeLog2 == cacheLineSize);
        Addr cacheLineAddr = (pkt->getAddr() >> cacheLineSizeLog2) << cacheLineSizeLog2; // Align to cache line size
        
        if (dtaQueues[dtaQueueID]->hasRXContextIDQueue()) {
            // Check the RX job completion
            uint64_t rx_context_ptr = dtaQueues[dtaQueueID]->topRXContextIDQueue();
            if (dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].valid && 
                dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].global_job_id == global_job_id) {
                // Check if request's address is in rx_desc_write_in_flight or completion_write_in_flight
                // If it is in rx_desc_write_in_flight or completion_write_in_flight, delete from the in-flight list to allow next write request
                
                if (dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight.find(cacheLineAddr) != 
                    dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight.end()) {
                    // Update the resp received count (only when n_desc_write_req_sent > 0)
                    if (dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].n_desc_write_req_sent > 0) {
                        // Only update the count when the request is sent
                        dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].n_desc_write_resp_received += 1;
                    } else {
                        // Just print the log
                    }
                    // Remove from the rx_desc_write_in_flight
                    dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight.erase(cacheLineAddr);
                } else if (dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].completion_write_in_flight.find(cacheLineAddr) != 
                    dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].completion_write_in_flight.end()) {
                    // Remove from the completion_write_in_flight
                    dtaQueues[dtaQueueID]->dtaRXContextList[rx_context_ptr].completion_write_in_flight.erase(cacheLineAddr);
                } else {
                    // This can happen when the context is deleted when send final write completion
                }
            } else {
            }
        } else {
        }
        delete pkt;
    }
    else {
        // This can be the response to the request of the completion status
        delete pkt;
    }

    // Schedule the next event if there is any packet in the queue
    Tick nextTick = DMARespWaitingQueue.empty()? MaxTick : DMARespWaitingQueue.front().tick;
    schedDMACompletionEvent(nextTick);
}

void 
DTA::pushIOCacheRequestQueuePriority(PacketPtr pkt, uint64_t jobID)
{
    DPRINTF(DDIO, "[LOG], %llu, Write_completion_info with global jobID: %lu. Want to go first\n",
     curTick(), jobID);
    std::vector<uint64_t> bypassedJobIDs;
    for (const auto& queuedPkt : ioCacheRequestQueue) {
        uint64_t queuedID = queuedPkt->getGlobalJobID();
        if (queuedID > jobID) {
            bypassedJobIDs.push_back(queuedID);
        }
    }

    auto it = std::find_if(
        ioCacheRequestQueue.begin(),
        ioCacheRequestQueue.end(),
        [jobID](const PacketPtr& queuedPkt) {
            return queuedPkt->getGlobalJobID() > jobID;
        }
    );

    ioCacheRequestQueue.insert(it, pkt);
}

void 
DTA::tick()
{   
    if (isDTAEnabled()) {
        if (cxlClkPeriod == 0) {
            sendRequestToNIC();
            // In NIC Push RX mode, NIC initiates RX writes to DTA — do not pull.
            if (!nicPushRxEnable)
                makeCXLRDReqGated();
        }
        sendIOCacheRequest();

        if (enableFlitPacking) {
            for (uint32_t dta_queue_id = 0; dta_queue_id < numDTAQueues; dta_queue_id++) {
                dtaQueues[dta_queue_id]->packTXWrapper();
            }
        }

        if (rxTick) { // Check multiqueue 
            for (uint32_t dta_queue_id = 0; dta_queue_id < numDTAQueues; dta_queue_id++) {
                rxTick |= dtaQueues[dta_queue_id]->DTARXStateMachine();
            }
        }
        if (txTick) {
            for (uint32_t dta_queue_id = 0; dta_queue_id < numDTAQueues; dta_queue_id++) {
                txTick |= dtaQueues[dta_queue_id]->DTATXStateMachine();
            }
        }
        
        for (uint32_t dta_queue_id = 0; dta_queue_id < numDTAQueues; dta_queue_id++) {
            dtaQueues[dta_queue_id]->checkSubmissionQueue();
        }

        if (rxTick || txTick || (hasIOCacheRequestQueue()) ||
            (cxlReqQueue.size() > 0) || 
            hasAnyTXCxlReq()) {
            schedule(tickEvent, curTick() + clockPeriod());

            if (cxlClkPeriod > 0) {
                if (!cxlSendTickEvent.scheduled()) {
                    schedule(cxlSendTickEvent, curTick() + cxlClkPeriod);
                }
            }
        }
    }
}

void
DTA::cxlSendTick()
{
    if (cxlClkPeriod > 0) {
        if (isDTAEnabled()) {
            sendRequestToNIC();
            // In NIC Push RX mode, NIC initiates RX writes to DTA — do not pull.
            if (!nicPushRxEnable)
                makeCXLRDReqGated();

            if (cxlReqQueue.size() > 0 ||
                hasAnyTXCxlReq()) {
                if (!cxlSendTickEvent.scheduled()) {
                    schedule(cxlSendTickEvent, curTick() + cxlClkPeriod);
                }
            }
        }
    }
}

void
DTA::restartClock()
{
    assert(isDTAEnabled());
    if (!tickEvent.scheduled()) {
        schedule(tickEvent, clockEdge(Cycles(1)));
    }
    if (cxlClkPeriod > 0) {
        if (!cxlSendTickEvent.scheduled()) {
            schedule(cxlSendTickEvent, clockEdge(Cycles(1)));
        }
    }
}

bool 
DTA::DTAQueue::checkThreshold(uint64_t rx_context_ptr)
{
    // Check the threshold for the number of requests that is sent to NIC, but the response is not received yet - If true, have to send new request
    // When PRI enabled and numCXLRDMAX is large (high-latency CXL), bypass threshold and rely on hard flow control limits
    // (numCXLRDMAX_per_queue and cxlReqQueueMaxSize) for maximum latency hiding
    if (globalDTA->enablePRI && globalDTA->numCXLRDMAX > 512) {
        return true;
    }
    if (dtaRXContextList[rx_context_ptr].valid) {
        if (!globalDTA->enableFlitPacking) {
            // num_free_request_in_NIC should be smaller and equal to the (dtaRXContextList[rx_context_ptr].n_mbuf_addr_received - dtaRXContextList[rx_context_ptr].n_recv)
            // Also, have to consider the extra CXL requests that are needed to receive the remaining part of the ethernet packet (dtaRXContextList[rx_context_ptr].n_extra_cxl_req_needed - dtaRXContextList[rx_context_ptr].n_extra_cxl_req_received)
            // Because, if the number of requests is greater, then even though the response is coming, the mbuf address is not yet received from the host!
            uint32_t num_extra_cxl_req_needed = 0;
            if (dtaRXContextList[rx_context_ptr].n_extra_cxl_req_needed >= dtaRXContextList[rx_context_ptr].n_extra_cxl_req_received) {
                num_extra_cxl_req_needed = dtaRXContextList[rx_context_ptr].n_extra_cxl_req_needed - dtaRXContextList[rx_context_ptr].n_extra_cxl_req_received;
            } else {
                // This can happen, when worker is not enough to parse the RX descriptor data
            }
            assert(dtaRXContextList[rx_context_ptr].n_mbuf_addr_received >= dtaRXContextList[rx_context_ptr].n_recv);
            uint32_t num_cxl_req_needed = dtaRXContextList[rx_context_ptr].n_mbuf_addr_received - dtaRXContextList[rx_context_ptr].n_recv;
            // No PRI: only 1 descriptor fetch at a time (demand-driven), but allow multiple for known packet data
            if (!globalDTA->enablePRI) {
                num_cxl_req_needed = std::min(num_cxl_req_needed, (uint32_t)1);
            }
            if (num_free_request_in_NIC < (num_cxl_req_needed + num_extra_cxl_req_needed)) {
                return true; // Send new request
            } else {
                return false; // Do not send new request
            }
        } else {
            // If flit packing is enabled, we have to consider the bytes that are needed to calculate the flit size
            // allow inflight slack (PRI: proactive pre-send, no PRI: demand-driven only)
            uint32_t slack = 0;
            if (globalDTA->enablePRI) {
                if (globalDTA->completionInfoFlexible) {
                    slack = 1024;
                }

                #if DTA_CONTIGUOUS_BUFFER == 0
                if (dtaRXContextList[rx_context_ptr].n_mbuf_addr_received >= 8) {
                    if (workerWaitingQueue.size() < 64) {
                        slack = 512;
                    }
                }
                #elif DTA_CONTIGUOUS_BUFFER == 1
                if (workerWaitingQueue.size() < 64) {
                    slack = 512;
                }
                #endif
            }
            uint32_t num_extra_cxl_req_needed = 0;
            if (dtaRXContextList[rx_context_ptr].eth_pkt_needed_size >= dtaRXContextList[rx_context_ptr].eth_pkt_received_size) {
                uint64_t needed_size = dtaRXContextList[rx_context_ptr].eth_pkt_needed_size - dtaRXContextList[rx_context_ptr].eth_pkt_received_size;
                num_extra_cxl_req_needed = (needed_size + globalDTA->flitSize - 1) / globalDTA->flitSize;
            } else {
                // This can happen, when worker is not enough to parse the RX descriptor data
            }
            #if DTA_CONTIGUOUS_BUFFER == 0
            assert(dtaRXContextList[rx_context_ptr].n_mbuf_addr_received >= dtaRXContextList[rx_context_ptr].n_recv);
            uint32_t num_cxl_req_needed = dtaRXContextList[rx_context_ptr].n_mbuf_addr_received - dtaRXContextList[rx_context_ptr].n_recv;
            #elif DTA_CONTIGUOUS_BUFFER == 1
            assert(dtaRXContextList[rx_context_ptr].nb_pkts >= dtaRXContextList[rx_context_ptr].n_recv);
            uint32_t num_cxl_req_needed = dtaRXContextList[rx_context_ptr].nb_pkts - dtaRXContextList[rx_context_ptr].n_recv;
            #endif
            // No PRI: only 1 descriptor fetch at a time (demand-driven),
            // but num_extra_cxl_req_needed (packet data after knowing pkt_size) is unchanged
            if (!globalDTA->enablePRI) {
                num_cxl_req_needed = std::min(num_cxl_req_needed, (uint32_t)1);
            }
            if (num_free_request_in_NIC < (num_cxl_req_needed + num_extra_cxl_req_needed + slack)) {
                DPRINTF(DDIO, "[LOG], %llu, FlitPacking_RXCheckThreshold: RXContextID: %llu, RXJobID: %llu, eth_pkt_needed_size: %llu, eth_pkt_received_size: %llu, num_extra_cxl_req_needed: %llu, n_mbuf_addr_received: %llu, n_recv: %llu, num_cxl_req_needed: %llu, num_free_request_in_NIC: %llu, Decide to send more CXL req\n",
                    curTick(), rx_context_ptr, dtaRXContextList[rx_context_ptr].rx_job_id, dtaRXContextList[rx_context_ptr].eth_pkt_needed_size, dtaRXContextList[rx_context_ptr].eth_pkt_received_size, num_extra_cxl_req_needed, dtaRXContextList[rx_context_ptr].n_mbuf_addr_received, dtaRXContextList[rx_context_ptr].n_recv, num_cxl_req_needed, num_free_request_in_NIC);
                return true; // Send new request
            } else {
                DPRINTF(DDIO, "[LOG], %llu, FlitPacking_RXCheckThreshold: RXContextID: %llu, RXJobID: %llu, eth_pkt_needed_size: %llu, eth_pkt_received_size: %llu, num_extra_cxl_req_needed: %llu, n_mbuf_addr_received: %llu, n_recv: %llu, num_cxl_req_needed: %llu, num_free_request_in_NIC: %llu, Do not send more CXL req\n",
                    curTick(), rx_context_ptr, dtaRXContextList[rx_context_ptr].rx_job_id, dtaRXContextList[rx_context_ptr].eth_pkt_needed_size, dtaRXContextList[rx_context_ptr].eth_pkt_received_size, num_extra_cxl_req_needed, dtaRXContextList[rx_context_ptr].n_mbuf_addr_received, dtaRXContextList[rx_context_ptr].n_recv, num_cxl_req_needed, num_free_request_in_NIC);
                return false; // Do not send new request
            }
        }
    } else {
        return false; // Do not send new request
    }
}


bool
DTA::DTAQueue::checkRXJobCompletion(uint64_t rx_context_ptr)
{   
    // Check dtaRXContextList[rx_context_ptr]'s RXCompleteMap
    // Check the dtaRXContextList[rx_context_ptr]'s n_recv and nb_pkts
    if (dtaRXContextList[rx_context_ptr].valid) {
        if (!dtaRXContextList[rx_context_ptr].completion_stage) {
            // First check n_recv == nb_pkts -> All the packets are received from the NIC
            // If above condition met, then Check the RXCompleteMap -> All the packets are DMAed to the memory
            assert(dtaRXContextList[rx_context_ptr].nb_pkts != 0);
            bool allPacketsReceived = (dtaRXContextList[rx_context_ptr].n_recv == dtaRXContextList[rx_context_ptr].nb_pkts);
            bool allPacketsDMAed = true;
            uint32_t numPacketsNotDMAed = 0;
            if (allPacketsReceived) {
                for (uint32_t i = 0; i < dtaRXContextList[rx_context_ptr].nb_pkts; i++) {
                    if (dtaRXContextList[rx_context_ptr].RXCompleteMap[dtaRXContextList[rx_context_ptr].mbuf_addr[i]] == false) {
                        allPacketsDMAed = false;
                        numPacketsNotDMAed++;
                    }
                }
                DPRINTF(DDIO, "DTA RX completion checker: All packets received from the NIC, %d/%d packets are DMAed to the memory\n", (dtaRXContextList[rx_context_ptr].nb_pkts - numPacketsNotDMAed), dtaRXContextList[rx_context_ptr].nb_pkts);
            }

            if (allPacketsReceived && allPacketsDMAed) {
                dtaRXContextList[rx_context_ptr].completion_stage = true; // Now, we can start the write completion info to the completion address
                DPRINTF(DDIO, "DTA RX completion checker: All packets received from the NIC and DMAed to the memory. Now, start the completion stage\n");
            }

        }
        
        if (dtaRXContextList[rx_context_ptr].completion_stage) {
            // All the packets are received from the NIC and DMAed to the memory
            // Send the completion id to the completion address
            DPRINTF(DDIO, "DTA RX completion checker: All packets received from the NIC and DMAed to the memory. So write completion status to the completion address\n");
            
            // Firstly, write the rx descriptors to the completion address. Making the cache line and write the descriptors to the cache line
            // Then, write the completion id to the completion address
            // The write process should be done 1 cache line at a time
            // Therefore, this have to check the all descriptors are written to the memory
            // If all descriptors are written to the memory, then write the completion id to the completion address

            #if DTA_CONTIGUOUS_BUFFER == 1
            #if DTA_NO_METADATA == 1 && DTA_PKTLEN_BUFFER == 0
            // For now, we skip writing RX descriptor writeback
            dtaRXContextList[rx_context_ptr].n_desc_write_completed = dtaRXContextList[rx_context_ptr].nb_pkts; // All the descriptors are written to the memory
            dtaRXContextList[rx_context_ptr].n_cacheline_idx_write_completed = uint32_t((dtaRXContextList[rx_context_ptr].nb_pkts + (globalDTA->cacheLineSize/sizeof(RXDescriptor) - 1)) / (globalDTA->cacheLineSize/sizeof(RXDescriptor)));
            #endif
            #endif

            if (dtaRXContextList[rx_context_ptr].n_desc_write_completed < dtaRXContextList[rx_context_ptr].nb_pkts) {
                // Per-worker IOMMU: descriptor writeback is NOT charged the
                // IOMMU round trip; the latency is modelled per-worker
                // on the packet-data DMA path (DTARX/TXWorker::DTAWork). See
                // DTA::iommuStallCheck.
                // --tbu-charge-metadata: the descriptor-writeback stream IS
                // translated (device->host write): one consult per 256B window
                // WITHIN this job's writeback burst (window boundaries relative to
                // the transfer start = RB DmaPort-marking parity; g==0 degenerates
                // to once per job = RB's per-transfer marking). A miss stalls only
                // this queue's metadata stream (retried next tick via the
                // return-true contract); payload workers proceed. Pipelined hits
                // cost nothing.
                if (globalDTA->tbuChargeMetadata && globalDTA->tbuModel != nullptr
                    && globalDTA->ioCache != nullptr) {
                    const uint32_t lineIdx =
                        dtaRXContextList[rx_context_ptr].n_cacheline_idx_write_completed;
                    const unsigned g = globalDTA->ioCache->iommuGranularityBytes();
                    const unsigned lpw = (g == 0) ? 0
                        : std::max<unsigned>(1, g / globalDTA->cacheLineSize);
                    const bool windowStart =
                        (lpw == 0) ? (lineIdx == 0) : (lineIdx % lpw == 0);
                    Addr metaAddr = dtaRXContextList[rx_context_ptr].desc_addr +
                        (lineIdx * globalDTA->cacheLineSize);
                    if (windowStart &&
                        globalDTA->tbuMetaStallCheck(rxMetaTbuStallUntil,
                                                     metaAddr)) {
                        return true; // metadata translation in progress
                    }
                }
                // 1. Write the descriptors to the memory
                // Packing the descriptors
                uint32_t num_desc_to_write_in_one_cache_line = globalDTA->cacheLineSize / sizeof(RXDescriptor);
                #if DTA_CONTIGUOUS_BUFFER == 1 && DTA_NO_METADATA == 1 && DTA_PKTLEN_BUFFER == 1
                // Not write whole RX descriptor, only writeback pkt length (pkt length should be 64-bit)
                num_desc_to_write_in_one_cache_line = globalDTA->cacheLineSize / sizeof(uint64_t); // 8 pkts in one cache line
                #endif
                uint32_t num_desc_to_write = std::min(num_desc_to_write_in_one_cache_line, dtaRXContextList[rx_context_ptr].nb_pkts - dtaRXContextList[rx_context_ptr].n_desc_write_completed);

                // Make the data
                uint8_t *data = new uint8_t[globalDTA->cacheLineSize];
                memset(data, 0, globalDTA->cacheLineSize);
                #if DTA_CONTIGUOUS_BUFFER == 1 && DTA_NO_METADATA == 1 && DTA_PKTLEN_BUFFER == 1
                uint64_t pktlen_buffer[globalDTA->cacheLineSize / sizeof(uint64_t)];
                for (uint32_t i = 0; i < num_desc_to_write; i++) {
                    pktlen_buffer[i] = 0; // Initialize the pktlen_buffer
                }
                for (uint32_t i = dtaRXContextList[rx_context_ptr].n_desc_write_completed; i < dtaRXContextList[rx_context_ptr].n_desc_write_completed + num_desc_to_write; i++) {
                    assert(dtaRXContextList[rx_context_ptr].RXDescMap.find(dtaRXContextList[rx_context_ptr].mbuf_addr[i]) != dtaRXContextList[rx_context_ptr].RXDescMap.end());
                    assert(dtaRXContextList[rx_context_ptr].RXDescMap[dtaRXContextList[rx_context_ptr].mbuf_addr[i]] != nullptr);
                    RXDescriptor *desc = dtaRXContextList[rx_context_ptr].RXDescMap[dtaRXContextList[rx_context_ptr].mbuf_addr[i]];
                    pktlen_buffer[i - dtaRXContextList[rx_context_ptr].n_desc_write_completed] = desc->pkt_len;
                }
                // Copy the pktlen_buffer to the data
                memcpy(data, pktlen_buffer, globalDTA->cacheLineSize);
                // Print the pktlen_buffer for debugging
                printf("[LOG], %llu, DTA RX completion checker: Writeback pktlen_buffer: ", curTick());
                uint64_t *data_u64 = reinterpret_cast<uint64_t*>(data);
                for (uint32_t i = 0; i < globalDTA->cacheLineSize / sizeof(uint64_t); i++) {
                    printf("%llu ", data_u64[i]);
                }
                printf("\n");
                #else
                for (uint32_t i = dtaRXContextList[rx_context_ptr].n_desc_write_completed; i < dtaRXContextList[rx_context_ptr].n_desc_write_completed + num_desc_to_write; i++) {
                    assert(dtaRXContextList[rx_context_ptr].RXDescMap.find(dtaRXContextList[rx_context_ptr].mbuf_addr[i]) != dtaRXContextList[rx_context_ptr].RXDescMap.end());
                    assert(dtaRXContextList[rx_context_ptr].RXDescMap[dtaRXContextList[rx_context_ptr].mbuf_addr[i]] != nullptr);
                    RXDescriptor *desc = dtaRXContextList[rx_context_ptr].RXDescMap[dtaRXContextList[rx_context_ptr].mbuf_addr[i]];
                    uint32_t data_offset = (i - dtaRXContextList[rx_context_ptr].n_desc_write_completed) * sizeof(RXDescriptor);
                    memcpy(data + data_offset, desc, sizeof(RXDescriptor));
                }                
                #endif

                // Make the Request
                Addr writeAddress = dtaRXContextList[rx_context_ptr].desc_addr + (dtaRXContextList[rx_context_ptr].n_cacheline_idx_write_completed * globalDTA->cacheLineSize);
                RequestPtr req = std::make_shared<Request>(writeAddress, globalDTA->cacheLineSize, 0, globalDTA->requestorId);
                req->taskId(context_switch_task_id::DMA);
                PacketPtr pkt = new Packet(req, MemCmd::WriteReq);
                pkt->allocate();
                pkt->setData(data);
                pkt->setFromDTA();
                pkt->setDTAQueueID(DTAQueueID);
                pkt->setGlobalJobID(dtaRXContextList[rx_context_ptr].global_job_id);

                delete[] data;

                // Send the packet through iocache (The name may be confused, because of the term "recv", but in the point of view of iocache, it receives the packet from DTA)
                assert(globalDTA->ioCache != nullptr);
                globalDTA->pushIOCacheRequestQueuePriority(pkt, dtaRXContextList[rx_context_ptr].global_job_id);

                dtaRXContextList[rx_context_ptr].n_desc_write_completed += num_desc_to_write;
                assert(dtaRXContextList[rx_context_ptr].n_desc_write_completed <= dtaRXContextList[rx_context_ptr].nb_pkts);
                dtaRXContextList[rx_context_ptr].n_cacheline_idx_write_completed += 1;
                DPRINTF(DDIO, "DTA RX completion stage: Write the %d/%d descriptors to the memory at the %dth cache line (addr: %x)\n", 
                        dtaRXContextList[rx_context_ptr].n_desc_write_completed, dtaRXContextList[rx_context_ptr].nb_pkts, dtaRXContextList[rx_context_ptr].n_cacheline_idx_write_completed, writeAddress);
                if (dtaRXContextList[rx_context_ptr].n_desc_write_completed == dtaRXContextList[rx_context_ptr].nb_pkts) {
                    // All the descriptors are written to the memory
                    DPRINTF(DDIO, "DTA RX completion checker: All the descriptors are written to the memory\n");
                }
                return true; // Need tick - Maybe need to write the next cache line

            } else {
                // 2. Write the completion id to the completion address
                // All the descriptors are written to the memory
                // Write the completion id to the completion address
                DPRINTF(DDIO, "DTA RX completion checker: All the descriptors are written to the memory. Now, write the completion id to the completion address\n");
                assert(dtaRXContextList[rx_context_ptr].n_desc_write_completed == dtaRXContextList[rx_context_ptr].nb_pkts);
                #if DTA_CONTIGUOUS_BUFFER == 1 && DTA_NO_METADATA == 1 && DTA_PKTLEN_BUFFER == 1
                assert(dtaRXContextList[rx_context_ptr].n_cacheline_idx_write_completed == uint32_t((dtaRXContextList[rx_context_ptr].nb_pkts + (globalDTA->cacheLineSize/sizeof(uint64_t) - 1)) / (globalDTA->cacheLineSize/sizeof(uint64_t))));
                #else
                assert(dtaRXContextList[rx_context_ptr].n_cacheline_idx_write_completed == uint32_t((dtaRXContextList[rx_context_ptr].nb_pkts + (globalDTA->cacheLineSize/sizeof(RXDescriptor) - 1)) / (globalDTA->cacheLineSize/sizeof(RXDescriptor))));
                #endif

                if (dtaRXContextList[rx_context_ptr].completion_addr != dtaRXContextList[rx_context_ptr].desc_addr) {
                    // --tbu-charge-metadata: completion-info write is a
                    // translated device->host write too. It is a standalone 64B
                    // transfer to its own ring page, so it ALWAYS opens a window
                    // (per transfer, as RB); retried next tick on a miss.
                    if (globalDTA->tbuMetaStallCheck(rxMetaTbuStallUntil,
                                                     dtaRXContextList[rx_context_ptr].completion_addr)) {
                        return true; // metadata translation in progress
                    }
                    // If completion address is not same as descriptor address, then write the completion id to the completion address
                    // Make the Request
                    RequestPtr req = std::make_shared<Request>(dtaRXContextList[rx_context_ptr].completion_addr, globalDTA->cacheLineSize, 0, globalDTA->requestorId);
                    req->taskId(context_switch_task_id::DMA);
                    PacketPtr pkt = new Packet(req, MemCmd::WriteReq);
                    // Make the data
                    uint8_t *data = new uint8_t[globalDTA->cacheLineSize];
                    memset(data, 0, globalDTA->cacheLineSize);
                    #if DTA_CONTIGUOUS_BUFFER == 0
                    int64_t completion_id = dtaRXContextList[rx_context_ptr].n_recv;
                    memcpy(data, &completion_id, sizeof(int64_t));
                    #elif DTA_CONTIGUOUS_BUFFER == 1
                    rx_completion_info_entry rx_completion_info = {
                        .nb_completed = (int64_t)dtaRXContextList[rx_context_ptr].n_recv,
                        .pkt_size = (int64_t)dtaRXContextList[rx_context_ptr].pkt_size,
                        .rsv2 = 0,
                        .rsv3 = 0,
                        .rsv4 = 0,
                        .rsv5 = 0,
                        .rsv6 = 0,
                        .rsv7 = 0
                    };
                    memcpy(data, &rx_completion_info, sizeof(rx_completion_info_entry));
                    #endif
                    pkt->allocate();
                    pkt->setData(data);
                    pkt->setFromDTA();
                    pkt->setGlobalJobID(dtaRXContextList[rx_context_ptr].global_job_id);
                    delete[] data;
                    assert(globalDTA->ioCache != nullptr);
                    globalDTA->pushIOCacheRequestQueuePriority(pkt, dtaRXContextList[rx_context_ptr].global_job_id);
                } else {
                }

                // Reset the RX context
                clearDTARXContext(rx_context_ptr);

                // Pop the RX context ID queue
                popRXContextIDQueue();
                return false; // No need tick

            }
        } else {
            return true; // Need tick
        }

    } else {
        return false;
    }
}

bool
DTA::DTAQueue::checkRXJobCompletionFlexible(uint64_t rx_context_ptr)
{
    if (dtaRXContextList[rx_context_ptr].valid) {
        bool is_same_completion_cacheline_in_flight = false;
        // Check if same completion cacheline is in flight
        uint64_t cacheLineSizeLog2 = 6;
        assert(1 << cacheLineSizeLog2 == globalDTA->cacheLineSize);
        Addr completion_cachline_addr = (dtaRXContextList[rx_context_ptr].completion_addr >> cacheLineSizeLog2) << cacheLineSizeLog2; // Align to cache line size
        // Find from completion_write_in_flight map.
        // If completion_cachline_addr is in the map, then it means same completion cacheline is in flight
        if (dtaRXContextList[rx_context_ptr].completion_write_in_flight.find(completion_cachline_addr) != dtaRXContextList[rx_context_ptr].completion_write_in_flight.end()) {
            is_same_completion_cacheline_in_flight = true;
        }
        bool worker_waiting_queue_empty = true;
        if (globalDTA->numDTAQueues > 1) {
            worker_waiting_queue_empty = workerWaitingQueue.empty();
        }
        bool canWriteCompletion = true;
        if (worker_waiting_queue_empty || dtaRXContextList[rx_context_ptr].n_desc_write_completed % 64 == 0) {
            // If worker waiting queue is empty, then we can write completion
            canWriteCompletion = true;
        } else {
            canWriteCompletion = false;
        }
        if (dtaRXContextList[rx_context_ptr].n_desc_write_req_sent == dtaRXContextList[rx_context_ptr].n_desc_write_resp_received &&
            dtaRXContextList[rx_context_ptr].completion_addr != dtaRXContextList[rx_context_ptr].desc_addr &&
            dtaRXContextList[rx_context_ptr].n_desc_write_completed > dtaRXContextList[rx_context_ptr].prev_completion_write_value &&
            !is_same_completion_cacheline_in_flight && canWriteCompletion) {
            // If the burst is equal to the number of descriptors written, then we can write the completion id to the completion address
            // Make the Request
            RequestPtr req = std::make_shared<Request>(dtaRXContextList[rx_context_ptr].completion_addr, globalDTA->cacheLineSize, 0, globalDTA->requestorId);
            req->taskId(context_switch_task_id::DMA);
            PacketPtr pkt = new Packet(req, MemCmd::WriteReq);
            // Make the data
            uint8_t *data = new uint8_t[globalDTA->cacheLineSize];
            memset(data, 0, globalDTA->cacheLineSize);
            int64_t completion_id = dtaRXContextList[rx_context_ptr].n_desc_write_completed;
            memcpy(data, &completion_id, sizeof(int64_t));
            pkt->allocate();
            pkt->setData(data);
            pkt->setFromDTA();
            pkt->setRXDescWB();
            pkt->setDTAQueueID(DTAQueueID);
            pkt->setGlobalJobID(dtaRXContextList[rx_context_ptr].global_job_id);
            delete[] data;
            assert(globalDTA->ioCache != nullptr);
            globalDTA->pushIOCacheRequestQueuePriority(pkt, dtaRXContextList[rx_context_ptr].global_job_id);

            dtaRXContextList[rx_context_ptr].prev_completion_write_value = dtaRXContextList[rx_context_ptr].n_desc_write_completed;
            // Add the completion cacheline address to the completion_write_in_flight map
            assert(dtaRXContextList[rx_context_ptr].completion_write_in_flight.find(completion_cachline_addr) == dtaRXContextList[rx_context_ptr].completion_write_in_flight.end());
            dtaRXContextList[rx_context_ptr].completion_write_in_flight[completion_cachline_addr] = false; // false means not written yet

            if (dtaRXContextList[rx_context_ptr].n_desc_write_completed == dtaRXContextList[rx_context_ptr].nb_pkts) {
                // All the packets are received and DMAed to the memory
                // Reset the RX context
                clearDTARXContext(rx_context_ptr);

                // Pop the RX context ID queue
                popRXContextIDQueue();
                return false; // No need tick
            }
            return true; // Need tick - completion write is in flight
        } else {
        }
        assert(dtaRXContextList[rx_context_ptr].nb_pkts != 0);
        uint32_t numPacketsDMAed = 0;
        for (uint32_t i = 0; i < dtaRXContextList[rx_context_ptr].nb_pkts; i++) {
            if (dtaRXContextList[rx_context_ptr].RXCompleteMap[dtaRXContextList[rx_context_ptr].mbuf_addr[i]] == true) {
                numPacketsDMAed++;
            } else {
                break;
            }
        }
        uint32_t num_desc_to_write_in_one_cache_line = globalDTA->cacheLineSize / sizeof(RXDescriptor);
        uint32_t burst = 0;

        if (numPacketsDMAed > 0) {
            // If any in-flight write is not completed, then we have to wait for the previous write to complete
            if (!dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight.empty()) {
                // If any in-flight write is not completed, then we have to wait for the previous write to complete
                return true; // Need tick - wait for the previous write to complete
            }

            // Round down to the nearest multiple of 4
            burst = (numPacketsDMAed) & (~(num_desc_to_write_in_one_cache_line - 1));

            if (burst <= dtaRXContextList[rx_context_ptr].n_desc_write_completed) {
                // If burst is less than or equal to n_desc_write_completed, then we have to check timer
                if (dtaRXContextList[rx_context_ptr].lastRXDescWriteTick == 0) {
                    // If lastRXDescWriteTick is 0, then this is the first time we are checking the descriptors
                    dtaRXContextList[rx_context_ptr].lastRXDescWriteTick = curTick();
                }
                Tick timeElapsed = curTick() - dtaRXContextList[rx_context_ptr].lastRXDescWriteTick;
                if (timeElapsed >= 8000) {
                    dtaRXContextList[rx_context_ptr].lastRXDescWriteTick = curTick(); // Reset the lastRXDescWriteTick
                    burst = numPacketsDMAed; // Use the number of packets DMAed as the burst size
                } else {
                    return true; // Need tick - wait for more descriptors to write
                }
            } else {
                dtaRXContextList[rx_context_ptr].lastRXDescWriteTick = curTick(); // Reset the lastRXDescWriteTick
            }

        }
        if (burst > 0 && burst > dtaRXContextList[rx_context_ptr].n_desc_write_completed) {
            
            uint32_t num_desc_to_write = burst - dtaRXContextList[rx_context_ptr].n_desc_write_completed;
            while (num_desc_to_write > 0) {
                // Make cache line size aligned write until num_desc_to_write is 0
                uint32_t desc_start_idx = (dtaRXContextList[rx_context_ptr].n_desc_write_completed >> 2) << 2; // 4 descriptors per cache line. This is to handle the case when smaller than 4 descriptors. Especially for when next 2 descriptors want to be written within one cacheline, prev. 2 descriptors should be used (which are already written to io$)
                uint32_t real_offset_within_cacheline = dtaRXContextList[rx_context_ptr].n_desc_write_completed % num_desc_to_write_in_one_cache_line;
                // If real_offset_within_cacheline is not 0, then we need to write the previous descriptors to fill the cache line
                uint32_t desc_end_idx = std::min(desc_start_idx + num_desc_to_write_in_one_cache_line, desc_start_idx + real_offset_within_cacheline + num_desc_to_write);
                uint32_t num_new_desc_write = desc_end_idx - desc_start_idx - real_offset_within_cacheline;

                // Per-worker IOMMU: descriptor writeback is NOT charged the
                // IOMMU round trip; it is modelled per worker on the
                // packet-data DMA path (DTARX/TXWorker::DTAWork).
                // Start making one cacheline with the descriptors
                uint8_t *data = new uint8_t[globalDTA->cacheLineSize];
                memset(data, 0, globalDTA->cacheLineSize);
                for (uint32_t i = desc_start_idx; i < desc_end_idx; i++) {
                    assert(dtaRXContextList[rx_context_ptr].RXDescMap.find(dtaRXContextList[rx_context_ptr].mbuf_addr[i]) != dtaRXContextList[rx_context_ptr].RXDescMap.end());
                    assert(dtaRXContextList[rx_context_ptr].RXDescMap[dtaRXContextList[rx_context_ptr].mbuf_addr[i]] != nullptr);
                    RXDescriptor *desc = dtaRXContextList[rx_context_ptr].RXDescMap[dtaRXContextList[rx_context_ptr].mbuf_addr[i]];
                    uint32_t data_offset = (i - desc_start_idx) * sizeof(RXDescriptor);
                    memcpy(data + data_offset, desc, sizeof(RXDescriptor));
                }

                // Make the Request
                Addr writeAddress = dtaRXContextList[rx_context_ptr].desc_addr + (dtaRXContextList[rx_context_ptr].n_cacheline_idx_write_completed * globalDTA->cacheLineSize);
                RequestPtr req = std::make_shared<Request>(writeAddress, globalDTA->cacheLineSize, 0, globalDTA->requestorId);
                req->taskId(context_switch_task_id::DMA);
                PacketPtr pkt = new Packet(req, MemCmd::WriteReq);
                pkt->allocate();
                pkt->setData(data);
                pkt->setFromDTA();
                pkt->setRXDescWB();
                pkt->setDTAQueueID(DTAQueueID);
                pkt->setGlobalJobID(dtaRXContextList[rx_context_ptr].global_job_id);

                delete[] data;

                // Send the packet through iocache (The name may be confused, because of the term "recv", but in the point of view of iocache, it receives the packet from DTA)
                assert(globalDTA->ioCache != nullptr);
                globalDTA->pushIOCacheRequestQueuePriority(pkt, dtaRXContextList[rx_context_ptr].global_job_id);

                // Update desc_write_completed and n_cacheline_idx_write_completed
                dtaRXContextList[rx_context_ptr].n_desc_write_completed += num_new_desc_write;
                assert(dtaRXContextList[rx_context_ptr].n_desc_write_completed <= dtaRXContextList[rx_context_ptr].nb_pkts);
                dtaRXContextList[rx_context_ptr].n_cacheline_idx_write_completed = (dtaRXContextList[rx_context_ptr].n_desc_write_completed >> 2); // 4 descriptors per cache line
                dtaRXContextList[rx_context_ptr].n_desc_write_req_sent += 1;

                // Update the rx_desc_write_in_flight map
                assert(dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight.find(writeAddress) == dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight.end());
                dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight[writeAddress] = false; // false means not written yet

                num_desc_to_write -= num_new_desc_write;
            } 
            return true;
        } else {
            return true; // Need tick - Not enough packets to write
        }
    } else {
        return false;
    }
}

void 
DTA::DTAQueue::updateTXSentInBatch(Addr completionAddr, uint64_t global_job_id, uint64_t n_sent)
{
    // if current txSentInBatch is 0, have to set the completion address with argument completionAddr
    if (txSentInBatch == 0) {
        txCurrentBatchCompletionAddr = completionAddr;
        txCurrentBatchGlobalJobID = global_job_id;
        assert(txCurrentBatchCompletionAddr != 0);
    } 
    if (txCurrentBatchCompletionAddr != completionAddr) {
        printf("[LOG], %llu, DTA_TX[%u]_UPDATE_TX_SENT_IN_BATCH: txCurrentBatchCompletionAddr: %lx, completionAddr: %lx, txCurrentBatchGlobalJobID: %llu, global_job_id: %llu\n",
            curTick(), DTAQueueID, txCurrentBatchCompletionAddr, completionAddr, txCurrentBatchGlobalJobID, global_job_id);
    }
    assert(txCurrentBatchCompletionAddr == completionAddr);
    // Update the txSentInBatch
    txSentInBatch += n_sent;
    
    // if txSentInBatch is equal to the txBatchSize, send write request to iocache & reset txSentInBatch
    if (txSentInBatch == txBatchSize) {
         // Write the last completion id to the completion address
        // Make the Request
        PacketPtr pkt;
        uint8_t *data;
        RequestPtr req = std::make_shared<Request>(txCurrentBatchCompletionAddr, globalDTA->cacheLineSize, 0, globalDTA->requestorId);
        req->taskId(context_switch_task_id::DMA);
        // Per-packet IOMMU: TX completion IOMMU latency not modelled here (void fn
        // -- no per-context wait possible; the per-context IOMMU stall is on the RX
        // descriptor writes, the dominant NTX host access in MULTI_BUFFER mode).
        // --tbu-charge-metadata: a translation miss PARKS the built write in
        // txMetaRetryQueue (flushed by a one-shot event at stall expiry,
        // order-preserving) so this void path never blocks.
        pkt = new Packet(req, MemCmd::WriteReq);
        // Make the data
        data = new uint8_t[globalDTA->cacheLineSize];
        memset(data, 0, globalDTA->cacheLineSize);
    
        // Have to write the completion id using tx_completion_info_entry
        tx_completion_info_entry tx_completion_info = {
            .nb_completed = txSentInBatch,
            .rsv = 0,
            .rsv2 = 0,
            .rsv3 = 0,
            .rsv4 = 0,
            .rsv5 = 0,
            .rsv6 = 0,
            .rsv7 = 0
        };
        memcpy(data, &tx_completion_info, sizeof(tx_completion_info_entry));

        pkt->allocate();
        pkt->setData(data);
        pkt->setFromDTA();
        pkt->setDTAQueueID(DTAQueueID);
        pkt->setGlobalJobID(txCurrentBatchGlobalJobID);

        delete[] data;           

        // Send the packet through iocache
        assert(globalDTA->ioCache != nullptr);
        // --tbu-charge-metadata: consult the TBU for this completion write
        // (per-transfer: each 64B completion write is its own DMA transfer -> its
        // own window; RB DmaPort-marking parity). Ordering with earlier parked
        // writes is preserved by parking behind them unconditionally. NOTE: this
        // function is only reachable with completionInfoFlexible (--flexible-burst);
        // the fixed-burst TX completion write is gated identically in
        // checkTXJobCompletion.
        if (!txMetaRetryQueue.empty() ||
            globalDTA->tbuMetaStallCheck(txMetaTbuStallUntil,
                                         txCurrentBatchCompletionAddr)) {
            txMetaRetryQueue.emplace_back(pkt, txCurrentBatchGlobalJobID);
            if (txMetaRetryQueue.size() == 1) {
                // First parked entry: arm the flush at stall expiry.
                auto *ev = new EventFunctionWrapper(
                    [this]{ flushTxMetaRetry(); },
                    globalDTA->name() + ".txMetaFlush", true);
                globalDTA->schedule(*ev, txMetaTbuStallUntil);
            }
        } else {
            globalDTA->pushIOCacheRequestQueuePriority(pkt, txCurrentBatchGlobalJobID);
        }

        // Reset the txSentInBatch
        txSentInBatch = 0;
    }
}

bool
DTA::DTAQueue::checkTXJobCompletion(uint64_t tx_context_ptr)
{   
    // Check the dtaTXContextList[tx_context_ptr]'s n_sent and nb_pkts
    // write the completion id to the completion address
    if (dtaTXContextList[tx_context_ptr].valid && dtaTXContextList[tx_context_ptr].nb_pkts != 0) {
        assert(dtaTXContextList[tx_context_ptr].nb_pkts != 0);
        bool allPacketsSenttoNIC = (dtaTXContextList[tx_context_ptr].n_sent == dtaTXContextList[tx_context_ptr].nb_pkts);
        
        if (allPacketsSenttoNIC) {
            // For the TX, if the n_sent == nb_pkts, then all packets should be DMAed from the memory
            bool allPacketsDMAed = true;
            uint32_t numPacketsNotDMAed = 0;
            for (uint32_t i = 0; i < dtaTXContextList[tx_context_ptr].nb_pkts; i++) {
                assert(dtaTXContextList[tx_context_ptr].mbuf_addr[i] != 0);
                assert(dtaTXContextList[tx_context_ptr].TXCompleteMap.find(dtaTXContextList[tx_context_ptr].mbuf_addr[i]) != dtaTXContextList[tx_context_ptr].TXCompleteMap.end());
                if (dtaTXContextList[tx_context_ptr].TXCompleteMap[dtaTXContextList[tx_context_ptr].mbuf_addr[i]] == false) {
                    allPacketsDMAed = false;
                    numPacketsNotDMAed++;
                }
            }
            DPRINTF(DDIO, "DTA TX completion checker: All packets sent to the NIC? %d, %d/%d packets are DMAed from the memory\n", allPacketsSenttoNIC, (dtaTXContextList[tx_context_ptr].nb_pkts - numPacketsNotDMAed), dtaTXContextList[tx_context_ptr].nb_pkts);
            assert(allPacketsDMAed);

            if (!globalDTA->completionInfoFlexible) {
            // Write the last completion id to the completion address
            // Make the Request
            PacketPtr pkt;
            uint8_t *data;
            RequestPtr req = std::make_shared<Request>(dtaTXContextList[tx_context_ptr].completion_addr, globalDTA->cacheLineSize, 0, globalDTA->requestorId);
            req->taskId(context_switch_task_id::DMA);
            // Per-packet IOMMU: the flat per-worker IOMMU latency is not modelled
            // here (per-context stall is on the RX descriptor writes).
            // --tbu-charge-metadata DOES gate this write below (park-or-push).
            pkt = new Packet(req, MemCmd::WriteReq);
            // Make the data
            data = new uint8_t[globalDTA->cacheLineSize];
            memset(data, 0, globalDTA->cacheLineSize);
            // Have to write the completion id using tx_completion_info_entry
            tx_completion_info_entry tx_completion_info = {
                .nb_completed = (int64_t)dtaTXContextList[tx_context_ptr].n_sent,
                .rsv = 0,
                .rsv2 = 0,
                .rsv3 = 0,
                .rsv4 = 0,
                .rsv5 = 0,
                .rsv6 = 0,
                .rsv7 = 0
            };
            memcpy(data, &tx_completion_info, sizeof(tx_completion_info_entry));

            pkt->allocate();
            pkt->setData(data);
            pkt->setFromDTA();
            pkt->setDTAQueueID(DTAQueueID);
            pkt->setGlobalJobID(dtaTXContextList[tx_context_ptr].global_job_id);

            delete[] data;           

            // Send the packet through iocache
            assert(globalDTA->ioCache != nullptr);
            // --tbu-charge-metadata: this is the TX completion write of the
            // fixed burst (completionInfoFlexible off). Each 64B completion write is its own DMA
            // transfer -> its own translation window (RB DmaPort-marking parity).
            // A miss must NOT block this void completion-checker path, so the
            // built write is PARKED and flushed by a one-shot event at stall
            // expiry (order preserved by parking behind earlier parked writes
            // unconditionally); the TX context reset below proceeds immediately.
            if (!txMetaRetryQueue.empty() ||
                globalDTA->tbuMetaStallCheck(txMetaTbuStallUntil,
                                             dtaTXContextList[tx_context_ptr].completion_addr)) {
                txMetaRetryQueue.emplace_back(pkt, dtaTXContextList[tx_context_ptr].global_job_id);
                if (txMetaRetryQueue.size() == 1) {
                    // First parked entry: arm the flush at stall expiry.
                    auto *ev = new EventFunctionWrapper(
                        [this]{ flushTxMetaRetry(); },
                        globalDTA->name() + ".txMetaFlush", true);
                    globalDTA->schedule(*ev, txMetaTbuStallUntil);
                }
            } else {
                globalDTA->pushIOCacheRequestQueuePriority(pkt, dtaTXContextList[tx_context_ptr].global_job_id);
            }
            } else {
            updateTXSentInBatch(dtaTXContextList[tx_context_ptr].completion_addr, dtaTXContextList[tx_context_ptr].global_job_id, dtaTXContextList[tx_context_ptr].n_sent);
            }

            // Reset the TX context
            clearDTATXContext(tx_context_ptr);

            // Pop the TX context ID queue
            popTXContextIDQueue();
            return false; // No need tick
        } else {
            return true; // Need tick
        }
    } else if (dtaTXContextList[tx_context_ptr].valid && dtaTXContextList[tx_context_ptr].nb_pkts == 0) {
        return true;
    } else {
        return false; // No need tick
    }
}

void
DTA::DTAQueue::prepareNextTXStream()
{
    assert(txCxlReqQueue.size() > 0);
    assert(txStreamOff >= txStreamLen);
    // Set packet info 
    PacketPtr txUnpackedPkt = txCxlReqQueue.front();
    txStreamLen = txUnpackedPkt->getRealReqSize();
    assert(txStreamLen > 0);
    assert(txStreamLen <= 8192);
    memcpy(txStreamBuf, txUnpackedPkt->getPtr<uint8_t>(), txStreamLen);
    txStreamOff = 0;
    txStreaming = true;

    // Print the packet data
    DPRINTF(DDIO, "[LOG], %llu, FlitPacking_TX, Prepare the next TX stream. streamOff: %ld, streamLen: %ld, data:\n", 
           curTick(), txStreamOff, txStreamLen);
    for (uint64_t i = 0; i < txStreamLen; i++) {
        DPRINTF(DDIO, "%02x ", txStreamBuf[i]);
    }
    DPRINTF(DDIO, "\n");
}

void 
DTA::DTAQueue::packTXEthPktAndSendToNIC()
{
    // Make new CXL packet with flit size. After fill the data,
    RequestPtr req = std::make_shared<Request>(M2funcTXAddr, globalDTA->flitSize, 0, globalDTA->requestorId);
    PacketPtr pkt = new Packet(req, MemCmd::WriteReq);
    pkt->allocate();
    uint8_t cxlPacket[globalDTA->flitSize];
    memset(cxlPacket, 0, globalDTA->flitSize);
    uint64_t cxlReqSize = globalDTA->flitSize;
    uint64_t filled = 0;
    uint64_t flitDescBytes = 0; // TXDescriptor bytes packed into THIS flit (front of each stream)

    while (filled < cxlReqSize && txStreaming) {
        assert(txStreamLen >= txStreamOff);
        uint64_t remainStream = txStreamLen - txStreamOff;
        uint64_t remainFlit = cxlReqSize - filled;
        uint64_t toCopy = std::min(remainStream, remainFlit);
        // The TXDescriptor occupies the first sizeof(TXDescriptor) bytes of each stream
        // (txStreamOff resets to 0 per stream); count the desc portion landing in this flit.
        if (txStreamOff < sizeof(TXDescriptor))
            flitDescBytes += std::min(toCopy, (uint64_t)sizeof(TXDescriptor) - txStreamOff);
        // Copy the data to the CXL packet
        memcpy(cxlPacket + filled, txStreamBuf + txStreamOff, toCopy);
        filled += toCopy;
        txStreamOff += toCopy;
        // Print the filled cxlPacket data
        DPRINTF(DDIO, "[LOG], %llu, FlitPacking_TX, Filled: %ld streamOff: %ld streamLen: %ld toCopy: %ld. Cxl packet data:\n", 
               curTick(), filled, txStreamOff, txStreamLen, toCopy);
        for (uint64_t i = 0; i < filled; i++) {
            DPRINTF(DDIO, "%02x ", cxlPacket[i]);
        }
        DPRINTF(DDIO, "\n");

        if (txStreamOff >= txStreamLen) {
            // Intialize the txStreamBuf with 0
            memset(txStreamBuf, 0, 8192);
            assert(txCxlReqQueue.size() > 0);
            txCxlReqQueue.pop_front();
            // Check if there is any more data to send
            if (!txCxlReqQueue.empty()) {
                // Prepare the next stream
                prepareNextTXStream();
            } else {
                // No more data to send
                txStreaming = false;
                DPRINTF(DDIO, "[LOG], %llu, FlitPacking_TX, No more data to send. streamOff: %ld, streamLen: %ld\n", 
                       curTick(), txStreamOff, txStreamLen);
                break;
            }
        }
    }

    // Set the packet data
    pkt->setData(cxlPacket, cxlReqSize);
    // Set the real request size
    pkt->setRealReqSize(filled);
    pkt->setDescSize(flitDescBytes); // descriptor bytes in this TX flit (rest is payload + padding)
    // Send the packet to the NIC
    globalDTA->cxlReqQueue.push_back(pkt);

    // Print the filled cxlPacket data
    DPRINTF(DDIO, "[LOG], %llu, FlitPacking_TX, Done making one CXL packet filled %ld bytes. streamOff: %ld, streamLen: %ld, streaming: %d. Cxl packet:\n", 
           curTick(), filled, txStreamOff, txStreamLen, txStreaming);
    for (uint64_t i = 0; i < filled; i++) {
        DPRINTF(DDIO, "%02x ", cxlPacket[i]);
    }
    DPRINTF(DDIO, "\n");

}

void 
DTA::DTAQueue::packTXWrapper()
{
    bool batchReady = false;
    if (txCxlReqQueue.size() >= batchThreshold) {
        batchReady = true;
        DPRINTF(DDIO, "[LOG], %llu, FlitPacking_TX, Batch ready. Current txCxlReqQueue size: %d\n", 
               curTick(), txCxlReqQueue.size());
    } else if (batchArmed && (curTick() - firstEnqueueTick) >= batchTimeout
                && (txCxlReqQueue.size() > 0)) {
          batchReady = true;
          DPRINTF(DDIO, "[LOG], %llu, FlitPacking_TX, Batch armed. Current txCxlReqQueue size: %d\n", 
                curTick(), txCxlReqQueue.size());
     }

    if (batchReady) {
        // Check cxlReqQueue space
        if (globalDTA->cxlReqQueue.size() < globalDTA->cxlReqQueueMaxSize) {
            if (!txStreaming) {
                // Prepare the next stream
                prepareNextTXStream();
            }
            // Pack the ethernet packet and send to NIC
            packTXEthPktAndSendToNIC();
            // Update firstEnqueueTick
            firstEnqueueTick = curTick();
        }
    }
}

PacketPtr
DTA::DTAQueue::createDTARequest(uint64_t rx_context_ptr)
{
    // Create M2func RD/WR request to NIC
    assert(globalDTA->isDTAEnabled());
    // Make Request
    RequestPtr req = std::make_shared<Request>(M2funcRXAddr, globalDTA->flitSize, 0, globalDTA->requestorId);
    PacketPtr pkt = new Packet(req, MemCmd::ReadReq);
    pkt->allocate(); // Allocate the data buffer
    pkt->setJobID(dtaRXContextList[rx_context_ptr].rx_job_id);
    
    return pkt;
}

DTA::DTAQueue::DTARXWorker *
DTA::DTAQueue::findDTARXWorker(bool isNICResp, uint64_t rx_context_ptr, bool isNewEthPkt)
{
    if (!isNICResp) {
        // Looking for DMA worker for getting mbuf iova address
        // find an idle worker
        for (uint32_t i = 0; i < numDTARXWorker; i++) {
            if (dtaRXWorkerList[i]->isFree()) {
                // Assign this free worker for the new packet
                return dtaRXWorkerList[i];
            }
        }

        // If no free worker, then return nullptr
        return nullptr;
    } else {
        if (isNewEthPkt) {
            // New Ethernet packet -> find an idle worker
            for (uint32_t i = 0; i < numDTARXWorker; i++) {
                if (dtaRXWorkerList[i]->isFree()) {
                    // Assign this free worker for the new packet
                    dtaRXContextList[rx_context_ptr].lastDTARXWorker = (int32_t)i;
                    return dtaRXWorkerList[i];
                }
            }

            return nullptr;
        } else {
            // Continuation of the previous packet -> find the worker that is processing the packet
            uint32_t lastWorker = dtaRXContextList[rx_context_ptr].lastDTARXWorker;
            if (lastWorker >= 0 && lastWorker < numDTARXWorker) {
                DTA::DTAQueue::DTARXWorker* worker = dtaRXWorkerList[lastWorker];
                if (!worker->isFree()) {
                    return worker;
                } else {
                    panic("Error: Cannot find the last worker that is processing the packet\n");
                }
            } else {
                panic("Error: Wrong last worker index that is processing the packet\n");
            }
        }
    }
}

bool 
DTA::DTAQueue::allocateWorkerFromQueue(uint64_t rx_context_ptr)
{
    if (workerWaitingQueue.size() > 0 && !loadGenStarted) {
        loadGenStarted = true;
        printf("[LOG], %llu, DTA_RX[%d], RXJobID: %d, RXContextID: %d, Load generation started. nb_pkts: %d\n", 
            curTick(), DTAQueueID, dtaRXContextList[rx_context_ptr].rx_job_id, rx_context_ptr, dtaRXContextList[rx_context_ptr].nb_pkts);
        if (dtaRXContextList[rx_context_ptr].nb_pkts <= 64) {
            // If this case, notify the start of load-gen to DPDK at here
            PacketPtr wr_pkt;
            uint8_t * data;
            RequestPtr req = std::make_shared<Request>(dtaRXContextList[rx_context_ptr].desc_addr, globalDTA->cacheLineSize, 0, globalDTA->requestorId);
            req->taskId(context_switch_task_id::DMA);
            wr_pkt = new Packet(req, MemCmd::WriteReq);
            // Make the data
            data = new uint8_t[globalDTA->cacheLineSize];
            memset(data, 0, globalDTA->cacheLineSize);
            // Make RX descriptor        
            RXDescriptor rx_desc = {
                .rss_type = 0,
                .pkt_type = 0,
                .__reserved1 = 0,
                .header_len = 0,
                .sph = 0,
                .rss_hash = 0,
                .status = E1000_RXD_STAT_DD,
                .errors = 0,
                .pkt_len = 0,
                .vlan_tag = 0
            };
            memcpy(data, &rx_desc, sizeof(RXDescriptor));
            wr_pkt->allocate();
            wr_pkt->setData(data);
            wr_pkt->setFromDTA();
            wr_pkt->setDTAQueueID(DTAQueueID);
            wr_pkt->setGlobalJobID(dtaRXContextList[rx_context_ptr].global_job_id);
            if (globalDTA->completionInfoFlexible) {
                wr_pkt->setRXDescWB();
            }

            delete[] data;
            globalDTA->pushIOCacheRequestQueue(wr_pkt);

            if (globalDTA->completionInfoFlexible) {
            // Update the rx_desc_write_in_flight map
            assert(dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight.find(dtaRXContextList[rx_context_ptr].desc_addr) == dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight.end());
            dtaRXContextList[rx_context_ptr].rx_desc_write_in_flight[dtaRXContextList[rx_context_ptr].desc_addr] = false; // false means not written yet
            }
        }
        #if DTA_CONTIGUOUS_BUFFER == 1
        // If contiguous buffer is enabled, we have to notify the start of load-gen to DPDK at here
        PacketPtr wr_pkt;
        uint8_t * data;
        RequestPtr req = std::make_shared<Request>(dtaRXContextList[rx_context_ptr].desc_addr, globalDTA->cacheLineSize, 0, globalDTA->requestorId);
        req->taskId(context_switch_task_id::DMA);
        wr_pkt = new Packet(req, MemCmd::WriteReq);
        // Make the data
        data = new uint8_t[globalDTA->cacheLineSize];
        memset(data, 0, globalDTA->cacheLineSize);
        #if DTA_NO_METADATA == 1 && DTA_PKTLEN_BUFFER == 1
        // Write 1 only
        uint64_t rx_completion_info = 1;
        memcpy(data, &rx_completion_info, sizeof(uint64_t));
        #else
        // Make RX descriptor        
        RXDescriptor rx_desc = {
            .rss_type = 0,
            .pkt_type = 0,
            .__reserved1 = 0,
            .header_len = 0,
            .sph = 0,
            .rss_hash = 0,
            .status = E1000_RXD_STAT_DD,
            .errors = 0,
            .pkt_len = 0,
            .vlan_tag = 0
        };
        memcpy(data, &rx_desc, sizeof(RXDescriptor));
        #endif
        wr_pkt->allocate();
        wr_pkt->setData(data);
        wr_pkt->setFromDTA();
        wr_pkt->setDTAQueueID(DTAQueueID);
        wr_pkt->setGlobalJobID(dtaRXContextList[rx_context_ptr].global_job_id);
        delete[] data;
        globalDTA->pushIOCacheRequestQueue(wr_pkt);
        #endif
    }
    if (dtaRXContextList[rx_context_ptr].mbuf_addr_head >= dtaRXContextList[rx_context_ptr].nb_pkts) {
        // If mbuf_addr_head is greater than or equal to nb_pkts, then we already received all ethernet packet of current rx_context_ptr already. So skip this
        // allocation
        DPRINTF(DDIO, "[LOG], %llu, DTA, RXJobID: %d, RXContextID: %d, mbuf_addr_head is greater than or equal to nb_pkts. We already received full ethernet packet. Skip this allocation\n",
            curTick(), dtaRXContextList[rx_context_ptr].rx_job_id, rx_context_ptr);
        return true;
    }
    // Allocate worker from the queue
    if (workerWaitingQueue.size() > 0) {
        PacketPtr respPkt = workerWaitingQueue.front().first;
        uint64_t packetUsedOffset = workerWaitingQueue.front().second; // Used offset within the packet
        uint64_t packetDataLen = respPkt->getRealRespSize();
        uint32_t mbuf_addr_ptr = dtaRXContextList[rx_context_ptr].mbuf_addr_head;

        #if DTA_CONTIGUOUS_BUFFER == 1
        // If contiguous buffer is enabled, set mbuf_addr at here using contiguousBufferBaseAddr & rxContiguousBufferRXTail
        if (dtaRXContextList[rx_context_ptr].mbuf_addr[mbuf_addr_ptr] == 0) {
            // Have to check if current context's completion_addr is same as completion_ring base addr, have to move RXTail to 0
            // Check current completion_addr is same as rxCompletionRingBaseAddr. If same, we have to move rxContiguousBufferRXTail to 0
            if (dtaRXContextList[rx_context_ptr].mbuf_addr_head == 0
                && dtaRXContextList[rx_context_ptr].completion_addr == getRXCompletionRingBaseAddr()) {
                // Set rxContiguousBufferRXTail to 0
                setRXContiguousBufferRXTail(0);
            }
            assert(getContiguousBufferBaseAddr() > 0);
            Addr target_addr = getContiguousBufferBaseAddr() + getRXContiguousBufferRXTail();
            dtaRXContextList[rx_context_ptr].mbuf_addr[mbuf_addr_ptr] = target_addr;
            // Set n_mbuf_addr_received &  RXCompleteMap
            dtaRXContextList[rx_context_ptr].n_mbuf_addr_received++;
            assert(dtaRXContextList[rx_context_ptr].RXCompleteMap.find(target_addr) == dtaRXContextList[rx_context_ptr].RXCompleteMap.end());
            dtaRXContextList[rx_context_ptr].RXCompleteMap[target_addr] = false; // Not completed yet
        }
        #endif
        
        // We have to check mbuf_addr[mbuf_addr_ptr] is not 0. Because response can come out of order
        // If the mbuf_addr[mbuf_addr_ptr] is 0, then we have to wait for mbuf_addr[mbuf_addr_ptr] to be received
        if (dtaRXContextList[rx_context_ptr].mbuf_addr[mbuf_addr_ptr] == 0) {
            DPRINTF(DDIO, "[LOG], %llu, DTA, RXJobID: %d, pkt->rxJobID: %d, RXContextID: %d, mbuf_addr[%d] is 0. Wait for mbuf_addr[%d] to be received\n", 
            curTick(), dtaRXContextList[rx_context_ptr].rx_job_id, respPkt->getJobID(), rx_context_ptr, mbuf_addr_ptr, mbuf_addr_ptr);
            return true; // Need tick
        } else {
            // The mbuf_addr[mbuf_addr_ptr] is not 0. So we can process the response
            DPRINTF(DDIO, "[LOG], %llu, DTA, RXJobID: %d, pkt->rxJobID: %d, RXContextID: %d, mbuf_addr[%d] is %lx. Process the response\n", 
            curTick(), dtaRXContextList[rx_context_ptr].rx_job_id, respPkt->getJobID(), rx_context_ptr, mbuf_addr_ptr, dtaRXContextList[rx_context_ptr].mbuf_addr[mbuf_addr_ptr]);
        }
        bool isNewEthPkt = false;
        // Check if the response is the new ethernet packet or not - 
        if (globalDTA->enableFlitPacking) {
            if (dtaRXContextList[rx_context_ptr].currExpectDesc) {
                // Start of this packet is expected to be the descriptor
                isNewEthPkt = true;
            } else {
                isNewEthPkt = false;
            }
        } else {
            // Check if the response is the new ethernet packet or not
            if (respPkt->isDdioHeader()) {
                isNewEthPkt = true;
            } else {
                isNewEthPkt = false;
            }
        }
        
        // Find free DTARXWorker or DTARXWorker waiting new CXL.mem response
        DTAQueue::DTARXWorker* worker = findDTARXWorker(/*isNICResp*/true, rx_context_ptr, /*isNewEthPkt*/isNewEthPkt);
        if (worker != nullptr) {
            if (worker->isFree()) {
                // If free, set new RX packet setting 
                assert(dtaRXContextList[rx_context_ptr].mbuf_addr[mbuf_addr_ptr] != 0);
                Addr targetMbufAddr = dtaRXContextList[rx_context_ptr].mbuf_addr[mbuf_addr_ptr];
                if (dtaRXContextList[rx_context_ptr].RXDescMap.find(targetMbufAddr) != dtaRXContextList[rx_context_ptr].RXDescMap.end()) {
                    DPRINTF(DDIO, "[LOG], %llu, DTA, RXJobID: %d, RXContextID: %d, mbuf_addr[%d] is %lx. The mbuf_addr is already in the RXDescMap. Have to handle it\n", 
                    curTick(), dtaRXContextList[rx_context_ptr].rx_job_id, rx_context_ptr, mbuf_addr_ptr, targetMbufAddr);
                }
                assert(dtaRXContextList[rx_context_ptr].RXDescMap.find(targetMbufAddr) == dtaRXContextList[rx_context_ptr].RXDescMap.end());

                worker->allocateWorker(targetMbufAddr, rx_context_ptr);
            } 
            
            if (!globalDTA->enableFlitPacking) {
                worker->processDTAResponse(respPkt);
                workerWaitingQueue.pop_front();
                delete respPkt;
                // Push-RX backpressure: workerWaitingQueue just shrunk, so a
                // parked WrCur may now fit within the capacity budget.
                tryDrainPendingWrCur();
            } else {
                uint64_t newOffset = worker->processDTAResponsePacked(respPkt, packetUsedOffset);
                if (newOffset == packetUsedOffset) {
                    DPRINTF(DDIO, "[LOG], %llu, FlitPacking_allocateWorkerFromQueue, RXJobID: %d, RXContextID: %d, Same old offset: %lu, new offset: %lu. Not allowed!\n",
                        curTick(), dtaRXContextList[rx_context_ptr].rx_job_id, rx_context_ptr, packetUsedOffset, newOffset);
                    assert(0);
                }
                if (packetDataLen > newOffset) {
                    // The response is not fully parsed. So we have to wait for the next worker
                    workerWaitingQueue.front().second = newOffset;
                    DPRINTF(DDIO, "FlitPacking_AfterprocessDTAResponsePacked, RXJobID: %d, RXContextID: %d, packetDataLen: %lu, newOffset: %lu, Update workerWaitingQueue\n",
                        dtaRXContextList[rx_context_ptr].rx_job_id, rx_context_ptr, packetDataLen, newOffset);
                } else {
                    // The response is fully parsed. So we can pop the packet from the queue
                    workerWaitingQueue.pop_front();
                    delete respPkt;
                    // Push-RX backpressure: workerWaitingQueue just shrunk, so
                    // a parked WrCur may now fit within the capacity budget.
                    tryDrainPendingWrCur();
                    DPRINTF(DDIO, "FlitPacking_AfterprocessDTAResponsePacked, RXJobID: %d, RXContextID: %d, packetDataLen: %lu, newOffset: %lu, Pop the packet from the queue\n",
                        dtaRXContextList[rx_context_ptr].rx_job_id, rx_context_ptr, packetDataLen, newOffset);
                }
            }

            
        }
        return true; // Need tick
    } else {
        return false; // No need tick
    }

}

void 
DTA::DTAQueue::allocateDescriptorWorker(uint64_t tx_context_ptr)
{   
    // For TX, have to allocate workers for descriptor DMA
    // Allocate workers for descriptor DMA
    // Have to allocate until the nb_pkts * 8B is DMAed 
    // Total DMA size = nb_pkts * 8B (descriptor size)
    // Worker will be allocated with cache line size (maybe 64B)
    // If no worker is available, have to wait until the worker is free

    if (dtaTXContextList[tx_context_ptr].valid) {
        if (dtaTXContextList[tx_context_ptr].n_desc_ready >= dtaTXContextList[tx_context_ptr].nb_pkts) {
            // All the descriptor is ready
            return;
        }

        if (dtaTXContextList[tx_context_ptr].desc_addr == 0) {
            DPRINTF(DDIO, "[LOG], %llu, DTA, TXJobID: %d, TXContextID: %d, Descriptor will be sent through m2func. No need to allocate worker for descriptor DMA\n", 
                curTick(), dtaTXContextList[tx_context_ptr].tx_job_id, tx_context_ptr);
            return;
        }

        for (auto& worker: dtaTXWorkerList) {
            if (worker->isFree() && dtaTXContextList[tx_context_ptr].n_desc_ready < dtaTXContextList[tx_context_ptr].nb_pkts) {
                uint64_t dmaSize = globalDTA->cacheLineSize;
                if ((dtaTXContextList[tx_context_ptr].nb_pkts - dtaTXContextList[tx_context_ptr].n_desc_ready) * sizeof(TXDescriptor) < globalDTA->cacheLineSize) {
                    dmaSize = (dtaTXContextList[tx_context_ptr].nb_pkts - dtaTXContextList[tx_context_ptr].n_desc_ready) * sizeof(TXDescriptor);
                }
                Addr dmaAddr = dtaTXContextList[tx_context_ptr].desc_addr + dtaTXContextList[tx_context_ptr].n_desc_ready * sizeof(TXDescriptor);
                worker->allocateWorker(dmaAddr, dmaSize, tx_context_ptr, DTAQueue::DTATXWorker::workerState::DESC_PROCESSING);
                worker->setOffset(dtaTXContextList[tx_context_ptr].n_desc_ready);

                // Increase the number of descriptor ready
                uint32_t numDescSent = dmaSize / sizeof(TXDescriptor);
                assert(numDescSent * sizeof(TXDescriptor) == dmaSize);
                dtaTXContextList[tx_context_ptr].n_desc_ready += numDescSent;
            }
        }
    }

}

void 
DTA::DTAQueue::allocatePayloadWorker(uint64_t tx_context_ptr)
{   
    // For TX, have to allocate workers for payload DMA
    // Allocate workers for payload DMA
    // If descPayloadDMAWaiting has the descriptor, have to allocate the worker for the payload DMA
    // And delete that pair from descPayloadDMAWaiting and add to descPayloadDMAAssigned
    // If no worker is available, have to wait until the worker is free
    for (auto& waiter: dtaTXContextList[tx_context_ptr].descPayloadDMAWaiting) {
        // Check if the worker is free
        for (auto& worker: dtaTXWorkerList) {
            if (worker->isFree()) {
                Addr dmaAddr = waiter.first;
                TXDescriptor dtaTXDesc = waiter.second;
                uint64_t dmaSize = globalDTA->nicmemEnable ? std::min((uint64_t)64, (uint64_t)dtaTXDesc.dtalen) : dtaTXDesc.dtalen;

                // Add to descPayloadDMAAssigned
                assert(dtaTXContextList[tx_context_ptr].descPayloadDMAAssigned.find(dmaAddr) == dtaTXContextList[tx_context_ptr].descPayloadDMAAssigned.end());
                dtaTXContextList[tx_context_ptr].descPayloadDMAAssigned[dmaAddr] = dtaTXDesc;

                DPRINTF(DDIO, "[LOG], %llu, DTA, TXJobID: %d, TXContextID: %d, Allocate worker for payload DMA. mbuf_addr: %lx, size: %lu\n", 
                    curTick(), dtaTXContextList[tx_context_ptr].tx_job_id, tx_context_ptr, dmaAddr, dmaSize);
                // Allocate the worker
                worker->allocateWorker(dmaAddr, dmaSize, tx_context_ptr,
                            DTAQueue::DTATXWorker::workerState::PAYLOAD_PROCESSING, &(dtaTXContextList[tx_context_ptr].descPayloadDMAAssigned[dmaAddr]));
                
                if (dtaTXContextList[tx_context_ptr].desc_addr == 0 && dtaTXContextList[tx_context_ptr].dma_offset > 0) {
                    // This case is when host send part of mbuf data through m2func. So we have to adjust the offset of worker to start DMA
                    #if DTA_CONTIGUOUS_BUFFER == 1 && DTA_TX_WHOLE_DATA_M2FUNC == 1
                    // If DTA_TX_WHOLE_DATA_M2FUNC is 1, then adjust the offset to whole pkt_len
                    worker->adjustOffset(dmaSize);
                    #else
                    worker->adjustOffset(dtaTXContextList[tx_context_ptr].dma_offset);
                    #endif
                }
                
                // Delete from descPayloadDMAWaiting
                dtaTXContextList[tx_context_ptr].descPayloadDMAWaiting.erase(dmaAddr);

                break;
            }
        }
    }

}

DTA::DTAQueue::DTATXWorker* 
DTA::DTAQueue::findDTATXWorkerWithMbufAddr(Addr mbuf_addr)
{
    // Find the worker with the mbuf_addr
    for (auto& worker: dtaTXWorkerList) {
        if (worker->isPayloadProcessing() && (worker->getMbufAddr() == mbuf_addr)) {
            DPRINTF(DDIO, "DTA, DTATXWorker[%d]: Found the worker with mbuf_addr: %lx\n", 
                worker->getWorkerID(), mbuf_addr);
            return worker;
        }
    }
    DPRINTF(DDIO, "DTA, DTATXWorker: No worker found with mbuf_addr: %lx\n", 
        mbuf_addr);
    return nullptr;
}

bool
DTA::DTAQueue::hasFreeTXWorker()
{
    // Check if there is any free TX worker
    for (auto& worker: dtaTXWorkerList) {
        if (worker->isFree()) {
            return true;
        }
    }
    return false;
}

DTA::DTAQueue::DTATXWorker*
DTA::DTAQueue::findDTATXWorkerWithMbufAddrAndContext(Addr mbuf_addr, int context_id)
{
    for (auto& worker: dtaTXWorkerList) {
        if (worker->isPayloadProcessing() &&
            worker->getMbufAddr() == mbuf_addr &&
            worker->getTxContextID() == context_id) {
            return worker;
        }
    }
    return nullptr;
}

uint32_t
DTA::DTAQueue::countFreeTXWorkers()
{
    uint32_t count = 0;
    for (auto& worker: dtaTXWorkerList) {
        if (worker->isFree()) {
            count++;
        }
    }
    return count;
}

DTA::DTAQueue::DTATXWorker*
DTA::DTAQueue::getFreeTXWorker()
{
    // Find a free worker
    for (auto& worker: dtaTXWorkerList) {
        if (worker->isFree()) {
            return worker;
        }
    }
    return nullptr;
}



bool
DTA::DTAQueue::DTARXStateMachine()
{
    bool needTicking = false;

    if (hasRXContextIDQueue()) {
        // Check the RX job completion
        uint64_t rx_context_ptr = topRXContextIDQueue();
        if (globalDTA->completionInfoFlexible) {
            needTicking = checkRXJobCompletionFlexible(rx_context_ptr) | needTicking;
        } else {
            needTicking = checkRXJobCompletion(rx_context_ptr) | needTicking;
        }

        // Check if current job is ended
        if (dtaRXContextList[rx_context_ptr].valid == false) {
            // The job is ended
            return needTicking;
        }

        // Iterate through all the workers
        for (auto& worker: dtaRXWorkerList) {
            if (worker->DTAWork()) {
                needTicking = true | needTicking;
            }
        }

        needTicking = allocateWorkerFromQueue(rx_context_ptr) | needTicking;
    }

    return needTicking;

}
    
bool
DTA::DTAQueue::DTATXStateMachine()
{
    bool needTicking = false;

    if (hasTXContextIDQueue()) {
        uint64_t tx_context_ptr = topTXContextIDQueue();
        // Check the TX job completion
        needTicking = checkTXJobCompletion(tx_context_ptr) | needTicking;

        // Iterate through all the workers
        for (auto& worker: dtaTXWorkerList) {
            if (worker->DTAWork()) {
                needTicking = true | needTicking;
            }
        }

        // Allocate Worker for Payload DMA
        allocatePayloadWorker(tx_context_ptr);

        // Allocate Worker for Descriptor DMA
        allocateDescriptorWorker(tx_context_ptr);
    }

    return needTicking;

}

void
DTA::DTAQueue::DTARXWorker::processDTAResponse(PacketPtr currPkt)
{
    assert(state == workerState::WORKING);
    // Process the response from NIC
    // return true: done processing one ethernet packet, false: need to receive more CXL.mem responses
    assert(dta->isDTAEnabled());
    assert(payloadWCBuffer != nullptr);
    assert(currProcessingPkt == nullptr);
    currProcessingPkt = currPkt;
    // Parsing descriptor and payload from the response
    uint8_t* data = currProcessingPkt->getPtr<uint8_t>();
    uint64_t payloadInCurrentPkt = currProcessingPkt->getSize();

    if (descriptor == nullptr) {
        assert(currProcessingPkt->isDdioHeader());
        // The first CXL.mem response contains the descriptor part
        // currProcessingPkt contains the descriptor part
        descriptor = new RXDescriptor();
        memcpy(descriptor, data, sizeof(RXDescriptor));
        
        // Ethernet packet size
        assert(payloadSize == 0);
        payloadSize = descriptor->pkt_len;
        dmaTargetSize = dta->nicmemEnable ? std::min((uint64_t)64, (uint64_t)payloadSize) : payloadSize;

        // currPayloadSize has to be modified to exclude the descriptor part
        payloadInCurrentPkt -= sizeof(RXDescriptor);
        receivedPayloadSize += payloadInCurrentPkt;

        // Calculate the extra needed CXL.req to receive the ethernet packet
        uint32_t extraCxlReq = ((dmaTargetSize - receivedPayloadSize) + dta->flitSize - 1) / dta->flitSize;
        assert(rxContextID != -1);
        assert(rxContextID < dtaQueue->dtaRXContextList.size());
        dtaQueue->dtaRXContextList[rxContextID].n_extra_cxl_req_needed += extraCxlReq;

        // Copy payload part to payloadWCBuffer
        assert(currentPayloadWCBufferSize == 0);
        memcpy(payloadWCBuffer + currentPayloadWCBufferSize, data + sizeof(RXDescriptor), payloadInCurrentPkt);
        currentPayloadWCBufferSize += payloadInCurrentPkt;
        
        // Set descriptor to the RXDescMap of the dtaRXContextList[rxContextID]
        assert(mbuf_addr != 0);
        setDescriptor(descriptor, mbuf_addr);
        
        DPRINTF(DDIO, "DTARXWorker[%d]: received the descriptor part of the ethernet packet\n", workerID);
        DPRINTF(DDIO, "DTARXWorker[%d]: total payload size (excluding descriptor): %ld, received payload size: %ld\n", workerID, payloadSize, receivedPayloadSize);

    } else {
        // The following CXL.mem responses contain the payload part
        // currProcessingPkt contains the payload part
        assert(payloadSize != 0);
        assert(receivedPayloadSize != 0);
        assert(dmaTargetSize >= receivedPayloadSize);
        uint64_t remainSize = dmaTargetSize - receivedPayloadSize;
        payloadInCurrentPkt = std::min(payloadInCurrentPkt, remainSize);
        // currPayloadSize has to be modified to exclude the descriptor part
        receivedPayloadSize += payloadInCurrentPkt;
        assert(receivedPayloadSize <= dmaTargetSize);

        // Copy payload part to payloadWCBuffer
        memcpy(payloadWCBuffer + currentPayloadWCBufferSize, data, payloadInCurrentPkt);
        currentPayloadWCBufferSize += payloadInCurrentPkt;

        DPRINTF(DDIO, "DTARXWorker[%d]: received the payload part of the ethernet packet\n", workerID);
        DPRINTF(DDIO, "DTARXWorker[%d]: total payload size (excluding descriptor): %ld, received payload size: %ld\n", workerID, payloadSize, receivedPayloadSize);

    }

    if (!dmaReady && (currentPayloadWCBufferSize >= cacheLineSize)) {
        // The first moment that can start DMA transfer
        dmaReady = true;
        // MAke dmaReqState
        dmaReqState = new DTADMAReqState(mbuf_addr, dmaTargetSize, nullptr);
        DPRINTF(DDIO, "DTA RX Worker[%d]: DMA_READY! Received enough payload exceeding cacheline size. currentPayloadWCBufferSize: %ld\n", workerID, currentPayloadWCBufferSize);
    }

    if (receivedPayloadSize == dmaTargetSize) {
        // Done receiving the ethernet packet from NIC
        allPayloadReceived = true;
        // Update the mbuf_addr's pointer
        dtaQueue->dtaRXContextList[rxContextID].mbuf_addr_head++;
        DPRINTF(DDIO, "DTA RX Worker[%d]: All payload received!\n", workerID);

        // Have to check dmaReady is not set.
        // This can happen when the payload size is smaller than the cache line size
        if (!dmaReady) {
            // The first moment that can start DMA transfer
            dmaReady = true;
            // MAke dmaReqState
            dmaReqState = new DTADMAReqState(mbuf_addr, dmaTargetSize, nullptr);
            DPRINTF(DDIO, "DTA RX Worker[%d]: DMA_READY! Not received enough payload exceeding cacheline size, but this payload size (%ld) is smaller than cacheline size (%ld)\n", workerID, payloadSize, cacheLineSize);
        }
    }


    currProcessingPkt = nullptr;
}

uint64_t
DTA::DTAQueue::DTARXWorker::processDTAResponsePacked(PacketPtr currPkt, uint64_t offset)
{
    assert(state == workerState::WORKING);
    // Process the response from NIC
    // Return the next offset to be used for the worker
    // Also have to manage currExpectDesc, currEthPacketBytesParsed, currEthPacketSize to know whether the packet[offset] is the descriptor or payload
    assert(dta->isDTAEnabled());
    assert(payloadWCBuffer != nullptr);
    // Parsing descriptor and payload from the response
    uint8_t* data = currPkt->getPtr<uint8_t>();
    uint64_t currentPktLen = currPkt->getRealRespSize();
    assert(offset < currentPktLen);
    DPRINTF(DDIO, "FlitPacking_DTARXWorker[%d]: processDTAResponsePacked. offset: %ld, currentPktLen: %ld\n", workerID, offset, currentPktLen);

    if (offset == 0) {
        // First time processing the packet. So update the num_free_request_in_NIC 
        dtaQueue->num_free_request_in_NIC--;
        DPRINTF(DDIO, "[LOG], %llu, FlitPacking_processDTAResponse, RXJobID: %d, RXContextID: %d, Worker: %d, First to process packet %lx with offset %lu, so update num_free_request_in_NIC: %u, n_recv: %u\n",
            curTick(), dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID, (void *)currPkt, offset,
            dtaQueue->num_free_request_in_NIC, dtaQueue->dtaRXContextList[rxContextID].n_recv);
    }

    while (offset < currentPktLen) {
        if (dtaQueue->dtaRXContextList[rxContextID].currExpectDesc || (descriptor == nullptr && (partialDescReceivedSize < sizeof(RXDescriptor)))) {
            // We are expecting the descriptor part of the ethernet packet
            // or we are still receiving the partial descriptor
            assert(descriptor == nullptr);

            uint64_t descRemain = sizeof(RXDescriptor) - partialDescReceivedSize;
            uint64_t availDescSize = currentPktLen - offset;
            uint64_t descSizeToCopy = std::min(descRemain, availDescSize);
            assert(descSizeToCopy > 0);

            memcpy(partialDescBuffer + partialDescReceivedSize, data + offset, descSizeToCopy);
            partialDescReceivedSize += descSizeToCopy;
            offset += descSizeToCopy;

            dtaQueue->dtaRXContextList[rxContextID].currExpectDesc = false; // To notify DTA Queue to not allocate new Worker, we have to set expect desc as false.

            if (partialDescReceivedSize < sizeof(RXDescriptor)) {
                // Still not received the full descriptor
                DPRINTF(DDIO, "FlitPacking_DTARXWorker[%d]: Still not received the full descriptor. partialDescReceivedSize: %lu\n", workerID, partialDescReceivedSize);
                return offset; // Need to receive more data
            }
            // Now, we have received the full descriptor
            descriptor = new RXDescriptor();
            memcpy(descriptor, partialDescBuffer, sizeof(RXDescriptor));
            partialDescReceivedSize = 0; // Reset the partial descriptor received size
            memset(partialDescBuffer, 0, sizeof(RXDescriptor)); // Reset the partial descriptor buffer

            // Set descriptor to the RXDescMap of the dtaRXContextList[rxContextID]
            assert(mbuf_addr != 0);
            setDescriptor(descriptor, mbuf_addr);

            // Ethernet packet size
            assert(payloadSize == 0);
            assert(receivedPayloadSize == 0);
            payloadSize = descriptor->pkt_len;
            dmaTargetSize = dta->nicmemEnable ? std::min((uint64_t)64, (uint64_t)payloadSize) : payloadSize;
            // Also set dtaRXContext's value
            dtaQueue->dtaRXContextList[rxContextID].eth_pkt_needed_size += dmaTargetSize;
            dtaQueue->dtaRXContextList[rxContextID].n_recv += 1;

            #if DTA_CONTIGUOUS_BUFFER == 1
            // Update dtaQueue's rxContiguousBufferRXTail
            Addr prevRXTail = dtaQueue->getRXContiguousBufferRXTail();
            Addr newRXTail = prevRXTail + dmaTargetSize;
            assert(newRXTail <= dtaQueue->getContiguousBufferSize());
            dtaQueue->setRXContiguousBufferRXTail(newRXTail);
            // Write pkt_size
            if (dtaQueue->dtaRXContextList[rxContextID].pkt_size == 0) {
                dtaQueue->dtaRXContextList[rxContextID].pkt_size = dmaTargetSize;
                printf("[LOG], %llu, FlitPacking_DTARXWorker[%d]: RXJobID: %d, RXContextID: %d, pkt_size is set to %lu\n",
                    curTick(), workerID, dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, dmaTargetSize);
            }

            #endif

            DPRINTF(DDIO, "RXJobID: %d, RXContextID: %d, FlitPacking_DTARXWorker[%d]: received the descriptor part of the ethernet packet\n", 
                dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID);
            DPRINTF(DDIO, "RXJobID: %d, RXContextID: %d, FlitPacking_DTARXWorker[%d]: total payload size (excluding descriptor): %ld\n",
             dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID, payloadSize);
            DPRINTF(DDIO, "RXJobID: %d, RXContextID: %d, FlitPacking_DTARXWorker[%d]: n_recv: %u, eth_pkt_needed_size: %lu, eth_pkt_received_size: %lu\n",
             dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID, dtaQueue->dtaRXContextList[rxContextID].n_recv,
             dtaQueue->dtaRXContextList[rxContextID].eth_pkt_needed_size, dtaQueue->dtaRXContextList[rxContextID].eth_pkt_received_size);
        } else {
            // The following CXL.mem responses contain the payload part
            assert(descriptor != nullptr);
            assert(descriptor->pkt_len == payloadSize);
            assert(dmaTargetSize != 0);
            assert(dmaTargetSize >= receivedPayloadSize);
            uint64_t remainSize = dmaTargetSize - receivedPayloadSize;
            uint64_t payloadInCurrentPkt = std::min((currentPktLen - offset), remainSize);
            assert(payloadInCurrentPkt > 0);

            // Copy payload part to payloadWCBuffer
            memcpy(payloadWCBuffer + currentPayloadWCBufferSize, data + offset, payloadInCurrentPkt);

            currentPayloadWCBufferSize += payloadInCurrentPkt;
            receivedPayloadSize += payloadInCurrentPkt;
            assert(receivedPayloadSize <= dmaTargetSize);

            // set dtaRXContext's value
            dtaQueue->dtaRXContextList[rxContextID].eth_pkt_received_size += payloadInCurrentPkt;

            offset += payloadInCurrentPkt;


            DPRINTF(DDIO, "RXJobID: %d, RXContextID: %d, FlitPacking_DTARXWorker[%d]: received the payload part of the ethernet packet\n", 
                dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID);
            DPRINTF(DDIO, "RXJobID: %d, RXContextID: %d, FlitPacking_DTARXWorker[%d]: total payload size (excluding descriptor): %ld, received payload size: %ld\n", 
                dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID, payloadSize, receivedPayloadSize);
            DPRINTF(DDIO, "RXJobID: %d, RXContextID: %d, FlitPacking_DTARXWorker[%d]: n_recv: %u, eth_pkt_needed_size: %lu, eth_pkt_received_size: %lu\n",
                dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID, dtaQueue->dtaRXContextList[rxContextID].n_recv,
                dtaQueue->dtaRXContextList[rxContextID].eth_pkt_needed_size, dtaQueue->dtaRXContextList[rxContextID].eth_pkt_received_size);
            if (receivedPayloadSize == dmaTargetSize) {
                // set the next expected descriptor
                dtaQueue->dtaRXContextList[rxContextID].currExpectDesc = true;
                // Now, we can return the offset to be used for the next packet
                break;
            }
        }
    }

    if (!dmaReady && (currentPayloadWCBufferSize >= cacheLineSize)) {
        // The first moment that can start DMA transfer
        dmaReady = true;
        // MAke dmaReqState
        dmaReqState = new DTADMAReqState(mbuf_addr, dmaTargetSize, nullptr);
        DPRINTF(DDIO, "RXJobID: %d, RXContextID: %d, FlitPacking_DTA RX Worker[%d]: DMA_READY! Received enough payload exceeding cacheline size. currentPayloadWCBufferSize: %ld\n",
            dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID, currentPayloadWCBufferSize);
    }

    if (receivedPayloadSize == dmaTargetSize) {
        // Done receiving the ethernet packet from NIC
        allPayloadReceived = true;
        // Update the mbuf_addr's pointer
        dtaQueue->dtaRXContextList[rxContextID].mbuf_addr_head++;
        DPRINTF(DDIO, "RXJobID: %d, RXContextID: %d, FlitPacking_DTA RX Worker[%d]: All payload received!\n", dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID);

        // Have to check dmaReady is not set.
        // This can happen when the payload size is smaller than the cache line size
        if (!dmaReady) {
            // The first moment that can start DMA transfer
            dmaReady = true;
            // MAke dmaReqState
            dmaReqState = new DTADMAReqState(mbuf_addr, dmaTargetSize, nullptr);
            DPRINTF(DDIO, "RXJobID: %d, RXContextID: %d, FlitPacking_DTA RX Worker[%d]: DMA_READY! Not received enough payload exceeding cacheline size, but this payload size (%ld) is smaller than cacheline size (%ld)\n",
             dtaQueue->dtaRXContextList[rxContextID].rx_job_id, rxContextID, workerID, payloadSize, cacheLineSize);
        }
    }

    // return the next offset to be used for the worker
    return offset;
}

PacketPtr 
DTA::DTAQueue::DTARXWorker::makePacket()
{
    // Initiate DMA transfer - exploit existing iocache's DMA functions
    // Make Request and Packet for DMA transfer
    
    // Calculate dma address. The base address is the mbuf_addr. Have to add the offset of the payloadWCBuffer
    Addr dmaAddr = mbuf_addr + sentDMASize;
    // set dma size
    uint64_t dmaSize = (currentPayloadWCBufferSize - sentDMASize) >= cacheLineSize ? cacheLineSize : (currentPayloadWCBufferSize - sentDMASize);
    // set dma data
    uint8_t dmaData[cacheLineSize];
    memset(dmaData, 0, cacheLineSize);
    memcpy(dmaData, payloadWCBuffer + sentDMASize, dmaSize);
    
    // Make Request
    // TODO - have to check the requestorId
    RequestPtr req = std::make_shared<Request>(dmaAddr, cacheLineSize, 0, dta->requestorId);
    req->taskId(context_switch_task_id::DMA);

    PacketPtr pkt = new Packet(req, MemCmd::WriteReq);

    if (dta->enableDdio)
    {
        pkt->setDdioPrefetchId(-1); //Not Idio
        pkt->setDdioPrefetchDestination(-1); //Not Idio
        pkt->setDdioPkt();

        if (sentDMASize == 0) {
            pkt->setDdioHeader();
        }
    }

    pkt->allocate(); // Allocate the data buffer
    pkt->setRXDMA();
    pkt->setDTAQueueID(dtaQueue->DTAQueueID);
    pkt->setWorkerID(workerID);
    pkt->setFromDTA();
    pkt->setGlobalJobID(dtaQueue->dtaRXContextList[rxContextID].global_job_id);

    pkt->setData(dmaData);

    assert(dmaReqState != nullptr);
    pkt->senderState = dmaReqState;

    // Adjust the metadata
    sentDMASize += dmaSize;
    
    return pkt;
}

bool
DTA::DTAQueue::DTARXWorker::sendDMA(PacketPtr pkt)
{
    // Send DMA request - exploit existing iocache's DMA functions
    assert(dta->ioCache != nullptr);
    dta->pushIOCacheRequestQueue(pkt);
    return true;
}

void
DTA::DTAQueue::DTARXWorker::handleDMACompletion(PacketPtr pkt)
{   
    if (state == workerState::WORKING) {
        // Handle DMA completion - exploit existing iocache's DMA functions
        dmaTransferredSize += pkt->getSize();

        if (dmaTransferredSize >= dmaTargetSize) {
            // Done DMA transfer
            dmaComplete = true;
            // notify DTA that the DMA is complete by updating the dtaRXContextList[rxContextID]'s data
            assert(mbuf_addr != 0);
            assert(rxContextID != -1);
            assert(rxContextID < dtaQueue->dtaRXContextList.size());
            assert(dtaQueue->dtaRXContextList[rxContextID].RXCompleteMap.find(mbuf_addr) != dtaQueue->dtaRXContextList[rxContextID].RXCompleteMap.end());
            dtaQueue->dtaRXContextList[rxContextID].RXCompleteMap[mbuf_addr] = true;

            DPRINTF(DDIO, "DTA RX Worker: DMA Complete!\n");

        }

        // Check tickEvent is not running, start the clock
        dta->rxTick = true;
        if (dta->rxTick && !dta->tickEvent.scheduled()) {
            dta->restartClock();
        }
    } else {
        panic("Error: DTA RX Worker: Wrong state in handleDMACompletion\n");
    }
}

bool
DTA::DTAQueue::DTARXWorker::DTAWork()
{
    // DTA work function
    // return true: need ticking, return false: no need ticking
    if (state == workerState::IDLE) {
        return false; // No need ticking
    } else if (state == workerState::WORKING) {
        // The worker is working
        // Have to check if there is a packet to send

        // Prioritize the retry packet
        PacketPtr sendPacket = inRetry ? inRetry : nullptr;

        // Check if the worker is ready for making new DMA request
        bool WCBufferReadyforDMA = false;
        if ( currentPayloadWCBufferSize - sentDMASize >= cacheLineSize) {
            WCBufferReadyforDMA = true;
        } else if ( allPayloadReceived && currentPayloadWCBufferSize - sentDMASize > 0) {
            WCBufferReadyforDMA = true;
        }

        // If no retry packet, check if the worker is ready for making new DMA request & make new DMA request
        if (!sendPacket) {
            if (WCBufferReadyforDMA) {
                // Per-worker IOMMU: stall this worker the IOMMU round-trip
                // before the first cache line of each granularity window of its
                // packet. Per-worker => overlaps other workers (max hiding). The
                // window offset is sentDMASize (0-based). No-op when off.
                if (dta->iommuStallCheck(iommuStallUntil, sentDMASize)) {
                    return true; // IOMMU translation in progress; resume next tick
                }
                // TBU model: same per-worker stall, but the Delta is dynamic (uTLB/
                // MTLB hit vs TCU walk) for the page at mbuf_addr + sentDMASize.
                // Mutually exclusive with iommuStallCheck (only one fires; both reuse
                // iommuStallUntil). No-op when tbu mode is off.
                if (dta->tbuStallCheck(iommuStallUntil, mbuf_addr + sentDMASize,
                                       sentDMASize)) {
                    return true; // TBU translation in progress; resume next tick
                }
                assert(dmaReady);
                sendPacket = makePacket();
            }
        }
        inRetry = nullptr;

        if (sendPacket) {
            // Send the packet
            if (!sendDMA(sendPacket)) {
                // If failed to send the packet, set the packet to inRetry
                inRetry = sendPacket;
            }
        }

        // Check if the worker is done
        if (sentDMASize < dmaTargetSize) {
            return true; // Need ticking
        } else if (allPayloadReceived && dmaComplete) {
            // Done DMAed all the payload
            freeWorker();
            return false; // No need ticking
        }
        else {
            // Done sending all DMA requests. Wait for the completion
            // When DMA response is received, handleDMACompletion() will trigger DTAWork() again
            if (lastDMASentTick == 0) {
                lastDMASentTick = curTick();
            }
            return false; // No need ticking
        }

    } else if (state == workerState::READING_MBUF_IOVA) {
        // For all offload. Have to read mbuf iova from mbuf_ptr + offset
        if (!mbufIovaSent) {
            assert(!dmaComplete);
            // If mbufIovaSent is not set, we have to send the request to read mbuf iova;
            assert(mbufPtr != 0);
            // Create Request
            RequestPtr req = std::make_shared<Request>(mbufPtr, mbufPtrSize, 0, dta->requestorId);
            req->taskId(context_switch_task_id::DMA);
            PacketPtr pkt = new Packet(req, MemCmd::ReadReq);

            pkt->allocate(); // Allocate the data buffer
            pkt->setRXDMA();
            pkt->setDTAQueueID(dtaQueue->DTAQueueID);
            pkt->setWorkerID(workerID);
            pkt->setFromDTA();
            assert(rxContextID != -1);
            assert(rxContextID < dtaQueue->dtaRXContextList.size());
            pkt->setJobID(dtaQueue->dtaRXContextList[rxContextID].rx_job_id);
            pkt->setGlobalJobID(dtaQueue->dtaRXContextList[rxContextID].global_job_id);

            dmaReqState = new DTADMAReqState(mbufPtr, mbufPtrSize, nullptr);
            assert(dmaReqState != nullptr);
            pkt->senderState = dmaReqState;

            DPRINTF(DDIO, "[LOG], %llu, DTARXWorker[%d]_READING_MBUF_IOVA, send DMA request to read mbuf iova. mbufPtr: %lx, mbufPtrSize: %ld\n", 
                curTick(), workerID, mbufPtr, mbufPtrSize);

            // Send the packet
            bool success = sendDMA(pkt);
            assert(success);
            mbufIovaSent = true;

        }

        if (dmaComplete) {
            // Done reading mbuf iova
            freeWorker();
            return false; // No need ticking
        } else {
            return false; // No need ticking
        }
        
        
    } else {
        panic("Error: DTA RX Worker: Wrong state in DTAWork\n");
    }
}


PacketPtr
DTA::DTAQueue::DTATXWorker::makePacket()
{
    if (remainingSize > 0) {
        Addr dmaAddr = baseAddr + transferredSize;       
        uint64_t dmaSize = (cacheLineSize < remainingSize) ? cacheLineSize : remainingSize;

        // Have to check dmaAddr + dmaSize does not across the boundary of cacheline
        // If it does, have to adjust the dmaSize to the boundary of cacheline
        Addr cachelineEnd = roundDown(dmaAddr, cacheLineSize) + cacheLineSize;
        if (dmaAddr + dmaSize > cachelineEnd) {
            dmaSize = cachelineEnd - dmaAddr;
        }
        if (dmaSize == 0) {
            // No need to send the packet
            return nullptr;
        }

        //Create Request
        RequestPtr req = std::make_shared<Request>(dmaAddr, dmaSize, 0, dta->requestorId);
        req->taskId(context_switch_task_id::DMA);
        PacketPtr pkt = new Packet(req, MemCmd::ReadReq);

        pkt->allocate(); // Allocate the data buffer
        pkt->setTXDMA();
        pkt->setDTAQueueID(dtaQueue->DTAQueueID);
        pkt->setWorkerID(workerID);
        pkt->setFromDTA();
        assert(txContextID != -1);
        assert(txContextID < dtaQueue->dtaTXContextList.size());
        pkt->setJobID(dtaQueue->dtaTXContextList[txContextID].tx_job_id);
        pkt->setGlobalJobID(dtaQueue->dtaTXContextList[txContextID].global_job_id);

        assert(dmaReqState != nullptr);
        pkt->senderState = dmaReqState;

        // Adjust the metadata
        transferredSize += dmaSize;
        remainingSize -= dmaSize;

        return pkt;
    } else {
        return nullptr;
    }
}

bool
DTA::DTAQueue::DTATXWorker::sendDMA(PacketPtr pkt)
{   
    // Send DMA request - exploit existing iocache's DMA functions
    assert(dta->ioCache != nullptr);
    DPRINTF(DDIO, "[LOG], %llu, DTA, TXJobID: %d, TXContextID: %d, DTATXWorker[%d]: send DMA request with addr: %lx, size: %lu\n",
        curTick(), dtaQueue->dtaTXContextList[txContextID].tx_job_id, txContextID, workerID, pkt->getAddr(), pkt->getSize());
    dta->pushIOCacheRequestQueue(pkt);
    return true;
}

void  
DTA::DTAQueue::DTATXWorker::handleDMACompletion(PacketPtr pkt)
{  
    // Parse the received data
    if (state == workerState::DESC_PROCESSING) {
        // Parsing the packet data to the multiple TXDescriptors
        // Calculate the offset of each TXDescriptor through offsetFromDescAddr
        // Get the corresponding mbuf_addr using the offset and set the descPayloadDMAWaiting

        uint8_t* data = pkt->getPtr<uint8_t>();
        uint64_t pktSize = pkt->getSize();
        uint64_t numDesc = pktSize / sizeof(TXDescriptor);
        assert(numDesc * sizeof(TXDescriptor) == pktSize);
        uint64_t startOffset = offsetFromDescAddr;
        for (uint64_t i = 0; i < numDesc; i++) {
            TXDescriptor dtaTXDesc;
            memcpy(&dtaTXDesc, data + i * sizeof(TXDescriptor), sizeof(TXDescriptor));
            uint64_t mbufListOffset = startOffset + i;
            assert(mbufListOffset < DTA_MAX_MBUF_NUM);
            if (dtaQueue->dtaTXContextList[txContextID].mbuf_addr[mbufListOffset] == 0) {
                assert(!dta->zeroCopy);
                // This can happen, when the mbuf_addr is not received yet. (Not enough job request to NIC).
                // So, temporarily store the descriptor to the descWaitingMbufAddr with it's mbufListOffset. 
                // When the job request is received, descWaitingMbufAddr will be checked and the descriptor will be moved to the descPayloadDMAWaiting
                assert(dtaQueue->dtaTXContextList[txContextID].descWaitingMbufAddr.find(mbufListOffset) == dtaQueue->dtaTXContextList[txContextID].descWaitingMbufAddr.end());
                dtaQueue->dtaTXContextList[txContextID].descWaitingMbufAddr[mbufListOffset] = dtaTXDesc;
            } else {
                Addr mbufAddr = dtaQueue->dtaTXContextList[txContextID].mbuf_addr[mbufListOffset];
                assert(dtaQueue->dtaTXContextList[txContextID].descPayloadDMAWaiting.find(mbufAddr) == dtaQueue->dtaTXContextList[txContextID].descPayloadDMAWaiting.end());
                dtaQueue->dtaTXContextList[txContextID].descPayloadDMAWaiting[mbufAddr] = dtaTXDesc;
            }
        }

    } else if (state == workerState::PAYLOAD_PROCESSING) {
        // Parsing the packet data to the payloadBuffer
        // Use dmaReceivedSize to know the point to copy the data
        uint8_t* data = pkt->getPtr<uint8_t>();
        uint64_t pktSize = pkt->getSize();
        Addr dmaAddr = pkt->getAddr();
        Addr offsetFromBaseAddr = dmaAddr - baseAddr;
        assert(dmaReceivedSize + pktSize <= dmaSize);
        memcpy(payloadBuffer + offsetFromBaseAddr, data, pktSize);
    }

    // Handle DMA completion - exploit existing iocache's DMA functions
    dmaReceivedSize += pkt->getSize();
    DPRINTF(DDIO, "[LOG], %llu, DTA, TXJobID: %d, TXContextID: %d, DTATXWorker[%d]: DMA completion. addr: %lx, size: %lu, dmaReceivedSize: %lu, dmaSize: %lu\n",
        curTick(), dtaQueue->dtaTXContextList[txContextID].tx_job_id, txContextID, workerID, pkt->getAddr(), pkt->getSize(), dmaReceivedSize, dmaSize);
    
    if (dmaReceivedSize >= dmaSize) {
        // Done DMA transfer
        dmaComplete = true;
        DPRINTF(DDIO, "DTA TX Worker: DMA Complete!\n");
    }

     // Check tickEvent is not running, start the clock
    dta->txTick = true;
    if (dta->txTick && !dta->tickEvent.scheduled()) {
        dta->restartClock();
    }
}

void 
DTA::DTAQueue::DTATXWorker::handleM2funcCompletion(uint8_t * data, uint64_t size)
{
    assert(state == workerState::PAYLOAD_PROCESSING);
    assert(dmaReceivedSize + size <= dmaSize);

    #if (DTA_CONTIGUOUS_BUFFER == 1 && DTA_TX_WHOLE_DATA_M2FUNC == 1)
    // Copy to payloadBuffer + dmaReceivedSize (contiguous buffer + whole data M2func)
    memcpy(payloadBuffer + dmaReceivedSize, data, size);
    #else
    // Non-batched (mode 1), multi-mmio-direct (mode 2), and reduce-scatter-NTX (mode 3) need contiguous append
    if (dta->txM2funcMode == 1 || dta->txM2funcMode == 2 || dta->txM2funcMode == 3) {
        memcpy(payloadBuffer + dmaReceivedSize, data, size);
    } else {
        memcpy(payloadBuffer, data, size);
    }
    #endif
    dmaReceivedSize += size;

    DPRINTF(DDIO, "[LOG], %llu, DTA, TXJobID: %d, TXContextID: %d, DTATXWorker[%d]: M2func completion. addr: %lx, size: %lu, dmaReceivedSize: %lu, dmaSize: %lu\n",
        curTick(), dtaQueue->dtaTXContextList[txContextID].tx_job_id, txContextID, workerID, baseAddr, size, dmaReceivedSize, dmaSize);

    if (dmaReceivedSize >= dmaSize) {
        // Done DMA transfer
        dmaComplete = true;
        DPRINTF(DDIO, "DTA TX Worker: M2func Complete!\n");
    }
    // Start the clock
    dta->txTick = true;
}

bool 
DTA::DTAQueue::DTATXWorker::notifyWorkerCompletion()
{
    // Notify the worker completion to the DTA
    // Return true: success, false: fail

    if (state == workerState::DESC_PROCESSING) {
        // Nothing to do
        return true;
    } else if (state == workerState::PAYLOAD_PROCESSING) {
        // Calculate the needed CXL.mem request number to check the cxlWRReqQueue size
        uint64_t numCxlReq = ((dmaSize + sizeof(TXDescriptor)) + dta->flitSize - 1) / dta->flitSize;
        if (dta->cxlReqQueue.size() + numCxlReq > dta->cxlReqQueueMaxSize) {
            return false; // Cannot send the request
        }
        
        // Push to the cxlWRReqQueue
        // Have to make the multipe CXL flit size packets using the descriptor and payload
        // Descriptor will be at the first part of the first packet
        // Payload will be at the second part of the first packet and the following packets
        // Have to make the multiple packets until the payload is fully sent
        // Use descriptor & payloadBuffer

        // Do this only when nb_pkts != 0
        if (dtaQueue->dtaTXContextList[txContextID].nb_pkts != 0) {
            // Set dtaTXContextList[txContextID]'s TXCompleteMap to notify the completion
            assert(dtaQueue->dtaTXContextList[txContextID].TXCompleteMap.find(baseAddr) != dtaQueue->dtaTXContextList[txContextID].TXCompleteMap.end());
            if (dtaQueue->dtaTXContextList[txContextID].TXCompleteMap[baseAddr] == true) {
                printf("Error: TXCompleteMap[%lx] is already true\n", baseAddr);
            }
            assert(dtaQueue->dtaTXContextList[txContextID].TXCompleteMap[baseAddr] == false);
            dtaQueue->dtaTXContextList[txContextID].TXCompleteMap[baseAddr] = true;
            // Update n_sent at here. Because this point means, finish using mbuf_addr
            assert(dtaQueue->dtaTXContextList[txContextID].n_sent < dtaQueue->dtaTXContextList[txContextID].nb_pkts);
            dtaQueue->dtaTXContextList[txContextID].n_sent++;
        }

        if (!dta->enableFlitPacking) {
            uint8_t ethernetPktData[dmaSize + sizeof(TXDescriptor)];
            uint8_t * ethernetPkt = &ethernetPktData[0];
            memcpy(ethernetPkt, descriptor, sizeof(TXDescriptor));
            memcpy(ethernetPkt + sizeof(TXDescriptor), payloadBuffer, dmaSize);
            // Make multiple packets
            for (uint64_t i = 0; i < dmaSize + sizeof(TXDescriptor); i += dta->flitSize) {
                uint64_t size = ((dta->flitSize) < (dmaSize + sizeof(TXDescriptor) - i)) ? dta->flitSize : (dmaSize + sizeof(TXDescriptor) - i);
                
                RequestPtr req = std::make_shared<Request>(dtaQueue->M2funcTXAddr, size, 0, dta->requestorId);
                PacketPtr pkt = new Packet(req, MemCmd::WriteReq);
                pkt->allocate(); // Allocate the data buffer
                pkt->setData(ethernetPkt + i);

                if (i == 0) {
                    pkt->setDdioHeader();
                }

                dta->cxlReqQueue.push_back(pkt);
            }
        } else {

            uint8_t ethernetPktData[dmaSize + sizeof(TXDescriptor)];
            uint8_t * ethernetPkt = &ethernetPktData[0];
            memcpy(ethernetPkt, descriptor, sizeof(TXDescriptor));
            memcpy(ethernetPkt + sizeof(TXDescriptor), payloadBuffer, dmaSize);
            
            // Make ethernet packet size and push to txCxlReqQueue
            uint64_t ethernetPktSize = dmaSize + sizeof(TXDescriptor);
            RequestPtr req = std::make_shared<Request>(dtaQueue->M2funcTXAddr, ethernetPktSize, 0, dta->requestorId);
            PacketPtr pkt = new Packet(req, MemCmd::WriteReq);
            pkt->allocate(); // Allocate the data buffer
            pkt->setData(ethernetPkt, ethernetPktSize);
            pkt->setRealReqSize(ethernetPktSize);
            pkt->setDdioHeader();
            dtaQueue->txCxlReqQueue.push_back(pkt);
            
            if (!dtaQueue->batchArmed) {
                dtaQueue->firstEnqueueTick = curTick();
                dtaQueue->batchArmed = true;
                DPRINTF(DDIO, "[LOG], %llu, FlitPacking_DTATXWorker[%d]: batchArmed. firstEnqueueTick: %llu\n", 
                    curTick(), workerID, dtaQueue->firstEnqueueTick);
            }
        }

        // Erase finished descPayloadDMAAssigned 
        assert(dtaQueue->dtaTXContextList[txContextID].descPayloadDMAAssigned.find(baseAddr) != dtaQueue->dtaTXContextList[txContextID].descPayloadDMAAssigned.end());
        dtaQueue->dtaTXContextList[txContextID].descPayloadDMAAssigned.erase(baseAddr);

        return true;

    } else {
        assert(0 && "Error: DTA TX Worker: notifyWorkerCompletion: Wrong state");
    }
}

bool  
DTA::DTAQueue::DTATXWorker::DTAWork()
{
    if (state == workerState::IDLE) {
        return false;
    }

    // Have to check if there is a packet to send

    // We will make whole request in one go (As gem5 DMA works)
    if (inRetry) {
        if (sendDMA(inRetry)) {
            inRetry = nullptr; // Success to send the packet
        }
    }
    // Loop until all packets are made and push to iocache queue
    while (remainingSize > 0) {
        // Per-worker IOMMU: before the first cache line of each granularity
        // window of THIS packet, stall this worker the IOMMU round-trip. Per-worker
        // state => other workers' translations overlap (max hiding). No-op when off.
        if (dta->iommuStallCheck(iommuStallUntil, iommuWindowBytes)) {
            return true; // IOMMU translation in progress; resume next tick
        }
        // TBU model: same per-worker stall with a dynamic Delta for the page at
        // baseAddr + transferredSize (the real IOVA of the next chunk; the window
        // boundary still uses the 0-based iommuWindowBytes counter). Mutually
        // exclusive with iommuStallCheck (both reuse iommuStallUntil). No-op off.
        if (dta->tbuStallCheck(iommuStallUntil, baseAddr + transferredSize,
                               iommuWindowBytes)) {
            return true; // TBU translation in progress; resume next tick
        }
        PacketPtr sendPacket = makePacket();
        if (sendPacket) {
            // The cache line is committed (makePacket advanced transferredSize);
            // advance the window offset by one cache line (NOT the actual chunk
            // size, which can be a partial first/last chunk after cache-line
            // clamping) so granularity windows stay aligned to multiples of g.
            iommuWindowBytes += cacheLineSize;
            // Send the packet
            if (!sendDMA(sendPacket)) {
                // If failed to send the packet, set the packet to inRetry
                inRetry = sendPacket;
                break; // No need to make more packets
            }
        } else {
            // No more packets to send
            break;
        }
    }
    
    // Check if the worker is done
    if (remainingSize > 0) {
        return true; // Need ticking
    } else if (dmaComplete) {
        // Done DMAed all the descriptor
        if (notifyWorkerCompletion()) {
            // Success to notify the worker completion - push the CXL.mem WR requests to the queue
            freeWorker();
            if (!dta->enableFlitPacking) {
                return false; // No need ticking
            } else {
                // If dta's txCxlReqQueue is not empty, need to tick
                if (!dtaQueue->txCxlReqQueue.empty()) {
                    return true; // Need ticking
                } else {
                    return false; // No need ticking
                }
            }
        } else {
            // Fail to notify the worker completion - have to wait until the queue is free
            return true; // Need ticking
        }
    }
    else {
        // Done sending all DMA requests. Wait for the completion
        // When DMA response is received, handleDMACompletion() will trigger DTAWork() again
        return false; // No need ticking
    }
    
}


} // namespace gem5
