/*
 * Copyright (c) 2012-2013, 2015-2016, 2018-2019 ARM Limited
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
 * Declares a basic cache interface BaseCache.
 */

#ifndef __MEM_CACHE_BASE_HH__
#define __MEM_CACHE_BASE_HH__

#include <cassert>
#include <cstdint>
#include <string>
#include <unordered_map> // RequestPtr -> memoized TBU Delta (RB consumer)

#include "base/addr_range.hh"
#include "base/compiler.hh"
#include "base/statistics.hh"
#include "base/trace.hh"
#include "base/types.hh"
#include "base/chunk_generator.hh"
#include "debug/DDIO.hh"
#include "debug/Cache.hh"
#include "debug/CachePort.hh"
#include "enums/Clusivity.hh"
#include "mem/cache/cache_blk.hh"
#include "mem/cache/compressors/base.hh"
#include "mem/cache/mshr_queue.hh"
#include "mem/cache/tags/base.hh"
#include "mem/cache/write_queue.hh"
#include "mem/cache/write_queue_entry.hh"
#include "mem/packet.hh"
#include "mem/packet_queue.hh"
#include "mem/qport.hh"
#include "mem/request.hh"
#include "params/WriteAllocator.hh"
#include "params/DTA.hh"
#include "sim/clocked_object.hh"
#include "sim/eventq.hh"
#include "sim/probe/probe.hh"
#include "sim/serialize.hh"
#include "sim/sim_exit.hh"
#include "sim/system.hh"
#include "base/ntx_log.hh"

namespace gem5
{

GEM5_DEPRECATED_NAMESPACE(Prefetcher, prefetch);
namespace prefetch
{
    class Base;
}
class MSHR;
class RequestPort;
class QueueEntry;
class DTA;
class DTATBUModel; // SMMU TBU/TCU translation model (dta_tbu_model.hh)
struct BaseCacheParams;

/**
 * A basic cache interface. Implements some common functions for speed.
 */
class BaseCache : public ClockedObject
{
  friend class CoherentXBar;
  protected:
    /**
     * Indexes to enumerate the MSHR queues.
     */
    enum MSHRQueueIndex
    {
        MSHRQueue_MSHRs,
        MSHRQueue_WriteBuffer
    };

    // For MLC ddio
    int mlc_idx;
    bool isMLC;
    bool isIOCache;
    bool send_header_only;

  public:
    /**
     * Reasons for caches to be blocked.
     */
    enum BlockedCause
    {
        Blocked_NoMSHRs = MSHRQueue_MSHRs,
        Blocked_NoWBBuffers = MSHRQueue_WriteBuffer,
        Blocked_NoTargets,
        NUM_BLOCKED_CAUSES
    };

    /**
     * A data contents update is composed of the updated block's address,
     * the old contents, and the new contents.
     * @sa ppDataUpdate
     */
    struct DataUpdate
    {
        /** The updated block's address. */
        Addr addr;
        /** Whether the block belongs to the secure address space. */
        bool isSecure;
        /** The stale data contents. If zero-sized this update is a fill. */
        std::vector<uint64_t> oldData;
        /** The new data contents. If zero-sized this is an invalidation. */
        std::vector<uint64_t> newData;

        DataUpdate(Addr _addr, bool is_secure)
          : addr(_addr), isSecure(is_secure), oldData(), newData()
        {
        }
    };

  protected:

    /**
     * A cache request port is used for the memory-side port of the
     * cache, and in addition to the basic timing port that only sends
     * response packets through a transmit list, it also offers the
     * ability to schedule and send request packets (requests &
     * writebacks). The send event is scheduled through schedSendEvent,
     * and the sendDeferredPacket of the timing port is modified to
     * consider both the transmit list and the requests from the MSHR.
     */
    class CacheRequestPort : public QueuedRequestPort
    {

      public:

        /**
         * Schedule a send of a request packet (from the MSHR). Note
         * that we could already have a retry outstanding.
         */
        void schedSendEvent(Tick time)
        {
            DPRINTF(CachePort, "Scheduling send event at %llu\n", time);
            reqQueue.schedSendEvent(time);
        }

        /** Forward waitingOnRetry to the reqQueue (for distribute mode). */
        void reqQueueSetWaitingOnRetry(bool val) {
            reqQueue.setWaitingOnRetry(val);
        }

      protected:

        CacheRequestPort(const std::string &_name, BaseCache *_cache,
                        ReqPacketQueue &_reqQueue,
                        SnoopRespPacketQueue &_snoopRespQueue) :
            QueuedRequestPort(_name, _cache, _reqQueue, _snoopRespQueue)
        { }

        /**
         * Memory-side port always snoops.
         *
         * @return always true
         */
        virtual bool isSnooping() const { return true; }
    };

    /**
     * Override the default behaviour of sendDeferredPacket to enable
     * the memory-side cache port to also send requests based on the
     * current MSHR status. This queue has a pointer to our specific
     * cache implementation and is used by the MemSidePort.
     */
    class CacheReqPacketQueue : public ReqPacketQueue
    {

      protected:

        BaseCache &cache;
        SnoopRespPacketQueue &snoopRespQueue;
        PortID ownerPortId;

      public:

        CacheReqPacketQueue(BaseCache &cache, RequestPort &port,
                            SnoopRespPacketQueue &snoop_resp_queue,
                            const std::string &label,
                            PortID _ownerPortId = InvalidPortID) :
            ReqPacketQueue(cache, port, label), cache(cache),
            snoopRespQueue(snoop_resp_queue),
            ownerPortId(_ownerPortId) { }

        /**
         * Override the normal sendDeferredPacket and do not only
         * consider the transmit list (used for responses), but also
         * requests.
         */
        virtual void sendDeferredPacket();

        /**
         * Check if there is a conflicting snoop response about to be
         * send out, and if so simply stall any requests, and schedule
         * a send event at the same time as the next snoop response is
         * being sent out.
         *
         * @param pkt The packet to check for conflicts against.
         */
        bool checkConflictingSnoop(const PacketPtr pkt)
        {
            if (snoopRespQueue.checkConflict(pkt, cache.blkSize)) {
                DPRINTF(CachePort, "Waiting for snoop response to be "
                        "sent\n");
                Tick when = snoopRespQueue.deferredPacketReadyTime();
                schedSendEvent(when);
                return true;
            }
            return false;
        }
    };


    /**
     * The memory-side port extends the base cache request port with
     * access functions for functional, atomic and timing snoops.
     */
    class MemSidePort : public CacheRequestPort
    {
      private:

        /** The cache-specific queue. */
        CacheReqPacketQueue _reqQueue;

        SnoopRespPacketQueue _snoopRespQueue;

        // a pointer to our specific cache implementation
        BaseCache *cache;

        PortID id;

      protected:

        virtual void recvTimingSnoopReq(PacketPtr pkt);

        virtual bool recvTimingResp(PacketPtr pkt);

        virtual Tick recvAtomicSnoop(PacketPtr pkt);

        virtual void recvFunctionalSnoop(PacketPtr pkt);

      public:

        MemSidePort(const std::string &_name, BaseCache *_cache,
                    const std::string &_label, PortID _id = InvalidPortID);
    };

    /**
     * A cache response port is used for the CPU-side port of the cache,
     * and it is basically a simple timing port that uses a transmit
     * list for responses to the CPU (or connected requestor). In
     * addition, it has the functionality to block the port for
     * incoming requests. If blocked, the port will issue a retry once
     * unblocked.
     */
    class CacheResponsePort : public QueuedResponsePort
    {

      public:

        /** Do not accept any new requests. */
        void setBlocked();

        /** Return to normal operation and accept new requests. */
        void clearBlocked();

        bool isBlocked() const { return blocked; }

      protected:

        CacheResponsePort(const std::string &_name, BaseCache *_cache,
                       const std::string &_label);

        /** A normal packet queue used to store responses. */
        RespPacketQueue queue;

        bool blocked;

        bool mustSendRetry;

      private:

        void processSendRetry();

        EventFunctionWrapper sendRetryEvent;

    };

    /**
     * The CPU-side port extends the base cache response port with access
     * functions for functional, atomic and timing requests.
     */
    class CpuSidePort : public CacheResponsePort
    {
      private:

        // a pointer to our specific cache implementation
        BaseCache *cache;
        PortID id;

      protected:
        virtual bool recvTimingSnoopResp(PacketPtr pkt) override;

        virtual bool tryTiming(PacketPtr pkt) override;

        virtual bool recvTimingReq(PacketPtr pkt) override;

        virtual Tick recvAtomic(PacketPtr pkt) override;

        virtual void recvFunctional(PacketPtr pkt) override;

        virtual AddrRangeList getAddrRanges() const override;

        virtual bool isTimingReqAcceptable(PacketPtr pkt) override;

      public:

        CpuSidePort(const std::string &_name, BaseCache *_cache,
                    const std::string &_label, PortID _id = InvalidPortID);
        // JM
        // return the set from the address
        uint32_t getSetIdxFromAddr(Addr addr) const {
            return cache->getSetFromAddr(addr);
        }

        // return numSets
        uint32_t getNumSets() const {
            return cache->getNumSets();
        }

        BaseCache* getCache() { return cache; }

    };

    class IoSidePort : public RequestPort
    {
      private:
        BaseCache *cache;
        PortID id;
        std::string label;
        bool waitingOnRetry;

      protected:
        bool recvTimingResp(PacketPtr pkt) override;
        void recvReqRetry() override;

        

      public:
        bool isWaitingOnRetry() const { return waitingOnRetry; }
        void setWaitingOnRetry() { waitingOnRetry = true; }
        IoSidePort(const std::string &_name, BaseCache *_cache,
                    const std::string &_label, PortID _id = InvalidPortID)
            : RequestPort(_name, _cache, _id), cache(_cache), label(_label), waitingOnRetry(false) { }
    };

    class JobPort : public QueuedResponsePort
    { 
      private:
        BaseCache *cache;
        RespPacketQueue _respQueue;
        AddrRangeList addrRanges;
        Addr DTARXJobStartAddr;
        Addr DTATXJobStartAddr;
        Addr DTAM2funcRangeSize;
        std::string label;
        PortID id;
      protected:
        void recvFunctional(PacketPtr pkt) override;
        bool recvTimingReq(PacketPtr pkt) override; 
        gem5::Tick recvAtomic(PacketPtr pkt) override;
      public:
        JobPort(const std::string &_name, BaseCache *_cache, const std::string &_label, Addr _DTARXJobStartAddr, Addr _DTATXJobStartAddr, Addr _DTAM2funcRangeSize, 
                PortID _id = InvalidPortID)
            : QueuedResponsePort(_name, _cache, _respQueue), _respQueue(*cache, *this), cache(_cache), label(_label),
                 DTARXJobStartAddr(_DTARXJobStartAddr), DTATXJobStartAddr(_DTATXJobStartAddr), DTAM2funcRangeSize(_DTAM2funcRangeSize),
                 id(_id) { setAddrRange(); }

        void setAddrRange() {
          const Addr rx_base_addr = DTARXJobStartAddr;
          const Addr size = DTAM2funcRangeSize; 
          ::gem5::ntxLogPrintf("JobPort[%d] - RX Job Addr: %lx, TX Job Addr: %lx. For size: %lu\n", id, DTARXJobStartAddr, DTATXJobStartAddr, size);
          addrRanges.push_back(RangeSize(rx_base_addr, size));
          ::gem5::ntxLogPrintf("new addrRange: %s\n", addrRanges.back().to_string().c_str());

          const Addr tx_base_addr = DTATXJobStartAddr;
          addrRanges.push_back(RangeSize(tx_base_addr, size));
          ::gem5::ntxLogPrintf("new addrRange: %s\n", addrRanges.back().to_string().c_str());         
          
        }
        AddrRangeList getAddrRanges() const override { return addrRanges; }

    };

  public:
    // NIC Push RX (CXL.cache WrCur + Data write) ResponsePort.
    // Receives both: control (WrCur) requests addressed to ctrl base and
    // data (WriteReq) requests addressed to data base, both with per-queue offsets.
    // Public so that DTA (and other external code) can refer to BaseCache::NicRxPushPort*.
    class NicRxPushPort : public QueuedResponsePort
    {
      private:
        BaseCache *cache;
        RespPacketQueue _respQueue;
        AddrRangeList addrRanges;
        Addr ctrlBase;
        Addr dataBase;
        Addr rangePerQueue;
        uint32_t numQueues;
        std::string label;
      protected:
        void recvFunctional(PacketPtr pkt) override;
        bool recvTimingReq(PacketPtr pkt) override;
        gem5::Tick recvAtomic(PacketPtr pkt) override;
      public:
        NicRxPushPort(const std::string &_name, BaseCache *_cache,
                      const std::string &_label,
                      Addr _ctrlBase, Addr _dataBase, Addr _rangePerQueue,
                      uint32_t _numQueues)
            : QueuedResponsePort(_name, _cache, _respQueue),
              _respQueue(*_cache, *this), cache(_cache),
              ctrlBase(_ctrlBase), dataBase(_dataBase),
              rangePerQueue(_rangePerQueue), numQueues(_numQueues),
              label(_label) { setAddrRange(); _respQueue.disableSanityCheck(); }

        void setAddrRange() {
            // One contiguous block for ctrl across all queues, another for data.
            addrRanges.push_back(RangeSize(ctrlBase, rangePerQueue * numQueues));
            addrRanges.push_back(RangeSize(dataBase, rangePerQueue * numQueues));
            ::gem5::ntxLogPrintf("NicRxPushPort - ctrl=0x%lx (size %lu) data=0x%lx (size %lu)\n",
                   (unsigned long)ctrlBase, (unsigned long)(rangePerQueue * numQueues),
                   (unsigned long)dataBase, (unsigned long)(rangePerQueue * numQueues));
        }
        AddrRangeList getAddrRanges() const override { return addrRanges; }
        bool inCtrlRange(Addr a) const {
            return a >= ctrlBase && a < (ctrlBase + rangePerQueue * numQueues);
        }
        bool inDataRange(Addr a) const {
            return a >= dataBase && a < (dataBase + rangePerQueue * numQueues);
        }
        // Allow DTA to schedule a delayed response (e.g., delayed GO_WritePull)
        void schedResp(PacketPtr pkt, Tick when) { schedTimingResp(pkt, when); }
    };

  protected:
    CpuSidePort cpuSidePort;
    std::vector<CpuSidePort*> ddioHintPort;
    // JM - to model slice cache
    std::vector<CpuSidePort*> cpuSidePortList;
    MemSidePort memSidePort;
    std::vector<MemSidePort*> memSidePortList;
    // TODO - JM : port to connect iocache and iobus and iocache as master port
    IoSidePort* ioSidePort;
    JobPort* jobPort;
    std::vector<JobPort*> jobPortList;
    std::map<PortID, AddrRangeList> jobPortMap;

    // NIC Push RX (CXL.cache WrCur+Data) — only created on the IOCache when nicPushRxEnable
    NicRxPushPort* nicRxPushPort = nullptr;
    bool nicPushRxEnable = false;
    Addr nicPushRxCtrlAddr = 0;
    Addr nicPushRxDataAddr = 0;
    Addr nicPushRxRangePerQueue = 640;

    bool enableDTA = false; // Used for IOcache
    Addr DTARXJobAddr = 0; // Used for submitting job to DTA from host
    Addr DTATXJobAddr = 0; // Used for submitting job to DTA from host
    Addr DTARange = 0; // Size of Addr range for DTA
    DTA *dta;

  protected:

    /** Miss status registers */
    MSHRQueue mshrQueue;

    /** Write/writeback buffer */
    WriteQueue writeBuffer;

    /** Used when schedule queue */
    bool mshrScheduled = false;

    /** Tag and data Storage */
    BaseTags *tags;

    /** Compression method being used. */
    compression::Base* compressor;

    /** Prefetcher */
    prefetch::Base *prefetcher;

    /** To probe when a cache hit occurs */
    ProbePointArg<PacketPtr> *ppHit;

    /** To probe when a cache miss occurs */
    ProbePointArg<PacketPtr> *ppMiss;

    /** To probe when a cache fill occurs */
    ProbePointArg<PacketPtr> *ppFill;

    // SHIN
    /** To probe when a cache ddio occurs */
    ProbePointArg<PacketPtr> *ppDdioHint;

    /**
     * To probe when the contents of a block are updated. Content updates
     * include data fills, overwrites, and invalidations, which means that
     * this probe partially overlaps with other probes.
     */
    ProbePointArg<DataUpdate> *ppDataUpdate;

    /**
     * The writeAllocator drive optimizations for streaming writes.
     * It first determines whether a WriteReq MSHR should be delayed,
     * thus ensuring that we wait longer in cases when we are write
     * coalescing and allowing all the bytes of the line to be written
     * before the MSHR packet is sent downstream. This works in unison
     * with the tracking in the MSHR to check if the entire line is
     * written. The write mode also affects the behaviour on filling
     * any whole-line writes. Normally the cache allocates the line
     * when receiving the InvalidateResp, but after seeing enough
     * consecutive lines we switch to using the tempBlock, and thus
     * end up not allocating the line, and instead turning the
     * whole-line write into a writeback straight away.
     */
    WriteAllocator * const writeAllocator;

    /**
     * Temporary cache block for occasional transitory use.  We use
     * the tempBlock to fill when allocation fails (e.g., when there
     * is an outstanding request that accesses the victim block) or
     * when we want to avoid allocation (e.g., exclusive caches)
     */
    TempCacheBlk *tempBlock;

    /**
     * Upstream caches need this packet until true is returned, so
     * hold it for deletion until a subsequent call
     */
    std::unique_ptr<Packet> pendingDelete;

    /**
     * Mark a request as in service (sent downstream in the memory
     * system), effectively making this MSHR the ordering point.
     */
    void markInService(MSHR *mshr, bool pending_modified_resp)
    {
        bool wasFull = mshrQueue.isFull();
        mshrQueue.markInService(mshr, pending_modified_resp);

        if (wasFull && !mshrQueue.isFull()) {
            clearBlocked(Blocked_NoMSHRs);
        }
    }

    void markInService(WriteQueueEntry *entry)
    {
        bool wasFull = writeBuffer.isFull();
        writeBuffer.markInService(entry);

        if (wasFull && !writeBuffer.isFull()) {
            clearBlocked(Blocked_NoWBBuffers);
        }
    }

    /**
     * Determine whether we should allocate on a fill or not. If this
     * cache is mostly inclusive with regards to the upstream cache(s)
     * we always allocate (for any non-forwarded and cacheable
     * requests). In the case of a mostly exclusive cache, we allocate
     * on fill if the packet did not come from a cache, thus if we:
     * are dealing with a whole-line write (the latter behaves much
     * like a writeback), the original target packet came from a
     * non-caching source, or if we are performing a prefetch or LLSC.
     *
     * @param cmd Command of the incoming requesting packet
     * @return Whether we should allocate on the fill
     */
    inline bool allocOnFill(MemCmd cmd) const
    {
        return clusivity == enums::mostly_incl ||
            cmd == MemCmd::WriteLineReq ||
            cmd == MemCmd::ReadReq ||
            cmd == MemCmd::WriteReq ||
            cmd.isPrefetch() ||
            cmd.isLLSC();
    }

    /**
     * Regenerate block address using tags.
     * Block address regeneration depends on whether we're using a temporary
     * block or not.
     *
     * @param blk The block to regenerate address.
     * @return The block's address.
     */
    Addr regenerateBlkAddr(CacheBlk* blk);

    /**
     * Calculate latency of accesses that only touch the tag array.
     * @sa calculateAccessLatency
     *
     * @param delay The delay until the packet's metadata is present.
     * @param lookup_lat Latency of the respective tag lookup.
     * @return The number of ticks that pass due to a tag-only access.
     */
    Cycles calculateTagOnlyLatency(const uint32_t delay,
                                   const Cycles lookup_lat) const;
    /**
     * Calculate access latency in ticks given a tag lookup latency, and
     * whether access was a hit or miss.
     *
     * @param blk The cache block that was accessed.
     * @param delay The delay until the packet's metadata is present.
     * @param lookup_lat Latency of the respective tag lookup.
     * @return The number of ticks that pass due to a block access.
     */
    Cycles calculateAccessLatency(const CacheBlk* blk, const uint32_t delay,
                                  const Cycles lookup_lat) const;

    /**
     * Does all the processing necessary to perform the provided request.
     * @param pkt The memory request to perform.
     * @param blk The cache block to be updated.
     * @param lat The latency of the access.
     * @param writebacks List for any writebacks that need to be performed.
     * @return Boolean indicating whether the request was satisfied.
     */
    virtual bool access(PacketPtr pkt, CacheBlk *&blk, Cycles &lat,
                        PacketList &writebacks, bool is_ddio = false); // SHIN

    /*
     * Handle a timing request that hit in the cache
     *
     * @param ptk The request packet
     * @param blk The referenced block
     * @param request_time The tick at which the block lookup is compete
     * @param cpu_side_port_id The port id of the CPU side port - used only when multi-port
     */
    virtual void handleTimingReqHit(PacketPtr pkt, CacheBlk *blk,
                                    Tick request_time, PortID cpu_side_port_id = InvalidPortID);

    /*
     * Handle a timing request that missed in the cache
     *
     * Implementation specific handling for different cache
     * implementations
     *
     * @param ptk The request packet
     * @param blk The referenced block
     * @param forward_time The tick at which we can process dependent requests
     * @param request_time The tick at which the block lookup is compete
     */
    virtual void handleTimingReqMiss(PacketPtr pkt, CacheBlk *blk,
                                     Tick forward_time,
                                     Tick request_time) = 0;

    /*
     * Handle a timing request that missed in the cache
     *
     * Common functionality across different cache implementations
     *
     * @param ptk The request packet
     * @param blk The referenced block
     * @param mshr Any existing mshr for the referenced cache block
     * @param forward_time The tick at which we can process dependent requests
     * @param request_time The tick at which the block lookup is compete
     */
    void handleTimingReqMiss(PacketPtr pkt, MSHR *mshr, CacheBlk *blk,
                             Tick forward_time, Tick request_time);

    /**
     * Performs the access specified by the request.
     * @param pkt The request to perform.
     * @param cpu_side_port_id from the CPU side port - used only when multi-port
     */
    virtual void recvTimingReq(PacketPtr pkt, PortID cpu_side_port_id = InvalidPortID);

    /** --tbu-upstream-wait: the post-admission body of recvTimingReq.
     *  recvTimingReq becomes a thin TBU admission stage (consult/hazard once,
     *  park the request upstream for the returned delta, holding NO MSHR/
     *  write-buffer entry); this runs when the translation wait has been served
     *  (immediately when upstream mode is off or delta == 0). */
    void recvTimingReqInternal(PacketPtr pkt, PortID cpu_side_port_id = InvalidPortID);

    /** --tbu-upstream-wait: inject a parked (translation-complete)
     *  request into the cache, retrying next cycle while the cache is blocked
     *  (the port-level precondition recvTimingReqInternal expects). */
    void tbuAdmitRelease(PacketPtr pkt, PortID cpu_side_port_id);

    /**
     * Handling the special case of uncacheable write responses to
     * make recvTimingResp less cluttered.
     */
    void handleUncacheableWriteResp(PacketPtr pkt);

    /**
     * Service non-deferred MSHR targets using the received response
     *
     * Iterates through the list of targets that can be serviced with
     * the current response.
     *
     * @param mshr The MSHR that corresponds to the reponse
     * @param pkt The response packet
     * @param blk The reference block
     */
    virtual void serviceMSHRTargets(MSHR *mshr, const PacketPtr pkt,
                                    CacheBlk *blk) = 0;

    /**
     * Handles a response (cache line fill/write ack) from the bus.
     * @param pkt The response packet
     */
    virtual void recvTimingResp(PacketPtr pkt);

    /**
     * Snoops bus transactions to maintain coherence.
     * @param pkt The current bus transaction.
     */
    virtual void recvTimingSnoopReq(PacketPtr pkt) = 0;

    /**
     * Handle a snoop response.
     * @param pkt Snoop response packet
     */
    virtual void recvTimingSnoopResp(PacketPtr pkt) = 0;

    /**
     * Handle a request in atomic mode that missed in this cache
     *
     * Creates a downstream request, sends it to the memory below and
     * handles the response. As we are in atomic mode all operations
     * are performed immediately.
     *
     * @param pkt The packet with the requests
     * @param blk The referenced block
     * @param writebacks A list with packets for any performed writebacks
     * @return Cycles for handling the request
     */
    virtual Cycles handleAtomicReqMiss(PacketPtr pkt, CacheBlk *&blk,
                                       PacketList &writebacks) = 0;

    /**
     * Performs the access specified by the request.
     * @param pkt The request to perform.
     * @return The number of ticks required for the access.
     */
    virtual Tick recvAtomic(PacketPtr pkt);

    /**
     * Snoop for the provided request in the cache and return the estimated
     * time taken.
     * @param pkt The memory request to snoop
     * @return The number of ticks required for the snoop.
     */
    virtual Tick recvAtomicSnoop(PacketPtr pkt) = 0;

    /**
     * Performs the access specified by the request.
     *
     * @param pkt The request to perform.
     * @param fromCpuSide from the CPU side port or the memory side port
     */
    virtual void functionalAccess(PacketPtr pkt, bool from_cpu_side);

    /**
     * Update the data contents of a block. When no packet is provided no
     * data will be written to the block, which means that this was likely
     * triggered by an invalidation.
     *
     * @param blk The block being updated.
     * @param cpkt The packet containing the new data.
     * @param has_old_data Whether this block had data previously.
     */
    void updateBlockData(CacheBlk *blk, const PacketPtr cpkt,
        bool has_old_data);

    /**
     * Handle doing the Compare and Swap function for SPARC.
     */
    void cmpAndSwap(CacheBlk *blk, PacketPtr pkt);

    /**
     * Return the next queue entry to service, either a pending miss
     * from the MSHR queue, a buffered write from the write buffer, or
     * something from the prefetcher. This function is responsible
     * for prioritizing among those sources on the fly.
     * @return pair of next queue entry and the type of the entry (true: MSHR, false: write buffer)
     */
    std::pair<QueueEntry*, bool> getNextQueueEntry();

    /**
     * Insert writebacks into the write buffer
     */
    virtual void doWritebacks(PacketList& writebacks, Tick forward_time) = 0;

    /**
     * Send writebacks down the memory hierarchy in atomic mode
     */
    virtual void doWritebacksAtomic(PacketList& writebacks) = 0;

    /**
     * Create an appropriate downstream bus request packet.
     *
     * Creates a new packet with the request to be send to the memory
     * below, or nullptr if the current request in cpu_pkt should just
     * be forwarded on.
     *
     * @param cpu_pkt The miss packet that needs to be satisfied.
     * @param blk The referenced block, can be nullptr.
     * @param needs_writable Indicates that the block must be writable
     * even if the request in cpu_pkt doesn't indicate that.
     * @param is_whole_line_write True if there are writes for the
     * whole line
     * @return A packet send to the memory below
     */
    virtual PacketPtr createMissPacket(PacketPtr cpu_pkt, CacheBlk *blk,
                                       bool needs_writable,
                                       bool is_whole_line_write) const = 0;

    /**
     * Determine if clean lines should be written back or not. In
     * cases where a downstream cache is mostly inclusive we likely
     * want it to act as a victim cache also for lines that have not
     * been modified. Hence, we cannot simply drop the line (or send a
     * clean evict), but rather need to send the actual data.
     */
    const bool writebackClean;

    /**
     * Writebacks from the tempBlock, resulting on the response path
     * in atomic mode, must happen after the call to recvAtomic has
     * finished (for the right ordering of the packets). We therefore
     * need to hold on to the packets, and have a method and an event
     * to send them.
     */
    PacketPtr tempBlockWriteback;

    /**
     * Send the outstanding tempBlock writeback. To be called after
     * recvAtomic finishes in cases where the block we filled is in
     * fact the tempBlock, and now needs to be written back.
     */
    void writebackTempBlockAtomic() {
        assert(tempBlockWriteback != nullptr);
        PacketList writebacks{tempBlockWriteback};
        doWritebacksAtomic(writebacks);
        tempBlockWriteback = nullptr;
    }

    /**
     * An event to writeback the tempBlock after recvAtomic
     * finishes. To avoid other calls to recvAtomic getting in
     * between, we create this event with a higher priority.
     */
    EventFunctionWrapper writebackTempBlockAtomicEvent;

    /**
     * When a block is overwriten, its compression information must be updated,
     * and it may need to be recompressed. If the compression size changes, the
     * block may either become smaller, in which case there is no side effect,
     * or bigger (data expansion; fat write), in which case the block might not
     * fit in its current location anymore. If that happens, there are usually
     * two options to be taken:
     *
     * - The co-allocated blocks must be evicted to make room for this block.
     *   Simpler, but ignores replacement data.
     * - The block itself is moved elsewhere (used in policies where the CF
     *   determines the location of the block).
     *
     * This implementation uses the first approach.
     *
     * Notice that this is only called for writebacks, which means that L1
     * caches (which see regular Writes), do not support compression.
     * @sa CompressedTags
     *
     * @param blk The block to be overwriten.
     * @param data A pointer to the data to be compressed (blk's new data).
     * @param writebacks List for any writebacks that need to be performed.
     * @return Whether operation is successful or not.
     */
    bool updateCompressionData(CacheBlk *&blk, const uint64_t* data,
                               PacketList &writebacks);

    /**
     * Perform any necessary updates to the block and perform any data
     * exchange between the packet and the block. The flags of the
     * packet are also set accordingly.
     *
     * @param pkt Request packet from upstream that hit a block
     * @param blk Cache block that the packet hit
     * @param deferred_response Whether this request originally missed
     * @param pending_downgrade Whether the writable flag is to be removed
     */
    virtual void satisfyRequest(PacketPtr pkt, CacheBlk *blk,
                                bool deferred_response = false,
                                bool pending_downgrade = false);

    /**
     * Maintain the clusivity of this cache by potentially
     * invalidating a block. This method works in conjunction with
     * satisfyRequest, but is separate to allow us to handle all MSHR
     * targets before potentially dropping a block.
     *
     * @param from_cache Whether we have dealt with a packet from a cache
     * @param blk The block that should potentially be dropped
     */
    void maintainClusivity(bool from_cache, CacheBlk *blk);

    /**
     * Try to evict the given blocks. If any of them is a transient eviction,
     * that is, the block is present in the MSHR queue all evictions are
     * cancelled since handling such cases has not been implemented.
     *
     * @param evict_blks Blocks marked for eviction.
     * @param writebacks List for any writebacks that need to be performed.
     * @return False if any of the evicted blocks is in transient state.
     */
    bool handleEvictions(std::vector<CacheBlk*> &evict_blks,
        PacketList &writebacks);

    /**
     * Handle a fill operation caused by a received packet.
     *
     * Populates a cache block and handles all outstanding requests for the
     * satisfied fill request. This version takes two memory requests. One
     * contains the fill data, the other is an optional target to satisfy.
     * Note that the reason we return a list of writebacks rather than
     * inserting them directly in the write buffer is that this function
     * is called by both atomic and timing-mode accesses, and in atomic
     * mode we don't mess with the write buffer (we just perform the
     * writebacks atomically once the original request is complete).
     *
     * @param pkt The memory request with the fill data.
     * @param blk The cache block if it already exists.
     * @param writebacks List for any writebacks that need to be performed.
     * @param allocate Whether to allocate a block or use the temp block
     * @return Pointer to the new cache block.
     */
    CacheBlk *handleFill(PacketPtr pkt, CacheBlk *blk,
                         PacketList &writebacks, bool allocate, 
                         bool is_ddio = false);        // SHIN

    /**
     * Allocate a new block and perform any necessary writebacks
     *
     * Find a victim block and if necessary prepare writebacks for any
     * existing data. May return nullptr if there are no replaceable
     * blocks. If a replaceable block is found, it inserts the new block in
     * its place. The new block, however, is not set as valid yet.
     *
     * @param pkt Packet holding the address to update
     * @param writebacks A list of writeback packets for the evicted blocks
     * @return the allocated block
     */
    CacheBlk *allocateBlock(const PacketPtr pkt, PacketList &writebacks,
                            bool is_ddio = false);// SHIN
    /**
     * Evict a cache block.
     *
     * Performs a writeback if necesssary and invalidates the block
     *
     * @param blk Block to invalidate
     * @return A packet with the writeback, can be nullptr
     */
    GEM5_NO_DISCARD virtual PacketPtr evictBlock(CacheBlk *blk) = 0;

    /**
     * Evict a cache block.
     *
     * Performs a writeback if necesssary and invalidates the block
     *
     * @param blk Block to invalidate
     * @param writebacks Return a list of packets with writebacks
     */
    void evictBlock(CacheBlk *blk, PacketList &writebacks);

    /**
     * Invalidate a cache block.
     *
     * @param blk Block to invalidate
     */
    void invalidateBlock(CacheBlk *blk, bool is_llc_inv = false); // SHIN. Add llc case

    /**
     * Create a writeback request for the given block.
     *
     * @param blk The block to writeback.
     * @return The writeback request for the block.
     */
    PacketPtr writebackBlk(CacheBlk *blk);

    /**
     * Create a writeclean request for the given block.
     *
     * Creates a request that writes the block to the cache below
     * without evicting the block from the current cache.
     *
     * @param blk The block to write clean.
     * @param dest The destination of the write clean operation.
     * @param id Use the given packet id for the write clean operation.
     * @return The generated write clean packet.
     */
    PacketPtr writecleanBlk(CacheBlk *blk, Request::Flags dest, PacketId id, PortID cpu_side_port_id = InvalidPortID);

    /**
     * Write back dirty blocks in the cache using functional accesses.
     */
    virtual void memWriteback() override;

    /**
     * Invalidates all blocks in the cache.
     *
     * @warn Dirty cache lines will not be written back to
     * memory. Make sure to call functionalWriteback() first if you
     * want the to write them to memory.
     */
    virtual void memInvalidate() override;

    /**
     * Determine if there are any dirty blocks in the cache.
     *
     * @return true if at least one block is dirty, false otherwise.
     */
    bool isDirty() const;

    /**
     * Determine if an address is in the ranges covered by this
     * cache. This is useful to filter snoops.
     *
     * @param addr Address to check against
     *
     * @return If the address in question is in range
     */
    bool inRange(Addr addr) const;

    /**
     * Find next request ready time from among possible sources.
     */
    Tick nextQueueReadyTime() const;

    /** Block size of this cache */
    const unsigned blkSize;

    /**
     * The latency of tag lookup of a cache. It occurs when there is
     * an access to the cache.
     */
    const Cycles lookupLatency;

    /**
     * Per-packet IOMMU round-trip latency (cache cycles). When > 0,
     * BaseCache::access() adds this ONCE to the access latency of any request
     * carrying Request::IOMMU_PACKET_MARK (first cache-line of a packet/
     * transfer). 0 (default) = off. Mutually exclusive with the per-cache-line
     * mode (inflated tag_latency, --iommu-rt-latency-ns).
     */
    const Cycles iommuRtPerPacketLatency;

    /**
     * Per-packet IOMMU granularity in bytes. 0 (default) = charge the
     * round-trip once per whole transfer/packet. >0 = charge once per this many
     * bytes of a transfer (e.g. 256 = once per 256B = 4 cache lines). Producers
     * (NIC DMA / NTX DTA) consult this to decide which cache-lines to mark.
     */
    const unsigned iommuRtGranularityBytes;

    /**
     * SMMU TBU/TCU translation model for the RB (NIC-DMA) datapath, on the
     * iocache consumer side. nullptr unless the TBU model is enabled (then no
     * object and no SMMUv3-registered stats). Constructed lazily in the
     * BaseCache ctor. Consulted for a marked, non-DTA request; the per-request
     * translation Delta is memoized (below) so the multiple effForwardLatency /
     * lat charge sites of a single request all see the same value and the model
     * mutates exactly once. Mutually exclusive with the flat per-packet Delta.
     *
     * The memo is keyed by RequestPtr (a shared_ptr), NOT a raw Request*: holding a
     * shared_ptr keeps the Request alive, so its heap address can never be recycled
     * by a later request while a stale entry lingers (which would make a new marked
     * request hit a stale Delta and skip DTATBUModel::consult). Entries are released
     * on the request's terminal site (satisfied-hit in recvTimingReq / fill in
     * recvTimingResp); a use_count()==1 prune (tbuPruneMemo) is the generic backstop
     * for any path that misses those (coalesced MSHR targets, uncacheable writes).
     */
    DTATBUModel *tbuModel = nullptr;
    mutable std::unordered_map<RequestPtr, Cycles> tbuDeltaMemo;

    /** Consult-or-memoize the TBU Delta (cache cycles) for a marked RB
     *  request. Consults DTATBUModel exactly once per request; later calls for the
     *  same request return the memoized value. mayConsult=false (the response
     *  path) is memo-READ-ONLY: a request that was never charged on the request
     *  path (memo miss) returns 0 instead of consulting -- this is what keeps
     *  DTA-originated fills out of the model (Packet::isFromDTA does not survive
     *  the downstream miss-packet copy, so the response-path packet flag cannot
     *  be trusted). Defined in base.cc. */
    Cycles tbuEffDelta(PacketPtr pkt, bool mayConsult = true) const;
    /** Drop memo entries whose Request is dead everywhere but the memo
     *  (use_count()==1); bounds the map against missed-erase paths. */
    void tbuPruneMemo() const;

    /**
     * The latency of data access of a cache. It occurs when there is
     * an access to the cache.
     */
    const Cycles dataLatency;

    /**
     * This is the forward latency of the cache. It occurs when there
     * is a cache miss and a request is forwarded downstream, in
     * particular an outbound miss.
     */
    const Cycles forwardLatency;

    /** The latency to fill a cache block */
    const Cycles fillLatency;

    /**
     * The latency of sending reponse to its upper level cache/core on
     * a linefill. The responseLatency parameter captures this
     * latency.
     */
    const Cycles responseLatency;

    /**
     * Whether tags and data are accessed sequentially.
     */
    const bool sequentialAccess;

    /** The number of targets for each MSHR. */
    const int numTarget;

    /** Do we forward snoops from mem side port through to cpu side port? */
    bool forwardSnoops;

    /**
     * Clusivity with respect to the upstream cache, determining if we
     * fill into both this cache and the cache above on a miss. Note
     * that we currently do not support strict clusivity policies.
     */
    const enums::Clusivity clusivity;

    /**
     * Is this cache read only, for example the instruction cache, or
     * table-walker cache. A cache that is read only should never see
     * any writes, and should never get any dirty data (and hence
     * never have to do any writebacks).
     */
    const bool isReadOnly;

    /**
     * when a data expansion of a compressed block happens it will not be
     * able to co-allocate where it is at anymore. If true, the replacement
     * policy is called to chose a new location for the block. Otherwise,
     * all co-allocated blocks are evicted.
     */
    const bool replaceExpansions;

    /**
     * Similar to data expansions, after a block improves its compression,
     * it may need to be moved elsewhere compatible with the new compression
     * factor, or, if not required by the compaction method, it may be moved
     * to co-allocate with an existing block and thus free an entry.
     */
    const bool moveContractions;

    /**
     * Bit vector of the blocking reasons for the access path.
     * @sa #BlockedCause
     */
    uint8_t blocked;

    /** Increasing order number assigned to each incoming request. */
    uint64_t order;

    /** Stores time the cache blocked for statistics. */
    Cycles blockedCycle;

    /** Pointer to the MSHR that has no targets. */
    MSHR *noTargetMSHR;

    /** The number of misses to trigger an exit event. */
    Counter missCount;

    /**
     * The address range to which the cache responds on the CPU side.
     * Normally this is all possible memory addresses. */
    const AddrRangeList addrRanges;
    // JM - for multi-port. split the address range and assign to each port
    std::vector<AddrRangeList> addrRangesList;
  public: 
    /** System we are currently operating in. */
    System *system;

    struct CacheCmdStats : public statistics::Group
    {
        CacheCmdStats(BaseCache &c, const std::string &name);

        /**
         * Callback to register stats from parent
         * CacheStats::regStats(). We can't use the normal flow since
         * there is is no guaranteed order and CacheStats::regStats()
         * needs to rely on these stats being initialised.
         */
        void regStatsFromParent();

        const BaseCache &cache;

        /** Number of hits per thread for each type of command.
            @sa Packet::Command */
        statistics::Vector hits;
        /** Number of misses per thread for each type of command.
            @sa Packet::Command */
        statistics::Vector misses;
        /**
         * Total number of cycles per thread/command spent waiting for a miss.
         * Used to calculate the average miss latency.
         */
        statistics::Vector missLatency;
        /** The number of accesses per command and thread. */
        statistics::Formula accesses;
        /** The miss rate per command and thread. */
        statistics::Formula missRate;
        /** The average miss latency per command and thread. */
        statistics::Formula avgMissLatency;
        /** Number of misses that hit in the MSHRs per command and thread. */
        statistics::Vector mshrHits;
        /** Number of misses that miss in the MSHRs, per command and thread. */
        statistics::Vector mshrMisses;
        /** Number of misses that miss in the MSHRs, per command and thread. */
        statistics::Vector mshrUncacheable;
        /** Total cycle latency of each MSHR miss, per command and thread. */
        statistics::Vector mshrMissLatency;
        /** Total cycle latency of each MSHR miss, per command and thread. */
        statistics::Vector mshrUncacheableLatency;
        /** The miss rate in the MSHRs pre command and thread. */
        statistics::Formula mshrMissRate;
        /** The average latency of an MSHR miss, per command and thread. */
        statistics::Formula avgMshrMissLatency;
        /** The average latency of an MSHR miss, per command and thread. */
        statistics::Formula avgMshrUncacheableLatency;
    };

    struct CacheStats : public statistics::Group
    {
        CacheStats(BaseCache &c);

        void regStats() override;

        CacheCmdStats &cmdStats(const PacketPtr p) {
            return *cmd[p->cmdToIndex()];
        }

        const BaseCache &cache;

        /** Number of hits for demand accesses. */
        statistics::Formula demandHits;
        /** Number of hit for all accesses. */
        statistics::Formula overallHits;

        /** Number of misses for demand accesses. */
        statistics::Formula demandMisses;
        /** Number of misses for all accesses. */
        statistics::Formula overallMisses;

        /** Total number of cycles spent waiting for demand misses. */
        statistics::Formula demandMissLatency;
        /** Total number of cycles spent waiting for all misses. */
        statistics::Formula overallMissLatency;

        /** The number of demand accesses. */
        statistics::Formula demandAccesses;
        /** The number of overall accesses. */
        statistics::Formula overallAccesses;

        /** The miss rate of all demand accesses. */
        statistics::Formula demandMissRate;
        /** The miss rate for all accesses. */
        statistics::Formula overallMissRate;

        /** The average miss latency for demand misses. */
        statistics::Formula demandAvgMissLatency;
        /** The average miss latency for all misses. */
        statistics::Formula overallAvgMissLatency;

        /** The total number of cycles blocked for each blocked cause. */
        statistics::Vector blockedCycles;
        /** The number of times this cache blocked for each blocked cause. */
        statistics::Vector blockedCauses;

        /** The average number of cycles blocked for each blocked cause. */
        statistics::Formula avgBlocked;

        /** Number of blocks written back per thread. */
        statistics::Vector writebacks;

        /** Demand misses that hit in the MSHRs. */
        statistics::Formula demandMshrHits;
        /** Total number of misses that hit in the MSHRs. */
        statistics::Formula overallMshrHits;

        /** Demand misses that miss in the MSHRs. */
        statistics::Formula demandMshrMisses;
        /** Total number of misses that miss in the MSHRs. */
        statistics::Formula overallMshrMisses;

        /** Total number of misses that miss in the MSHRs. */
        statistics::Formula overallMshrUncacheable;

        /** Total cycle latency of demand MSHR misses. */
        statistics::Formula demandMshrMissLatency;
        /** Total cycle latency of overall MSHR misses. */
        statistics::Formula overallMshrMissLatency;

        /** Total cycle latency of overall MSHR misses. */
        statistics::Formula overallMshrUncacheableLatency;

        /** The demand miss rate in the MSHRs. */
        statistics::Formula demandMshrMissRate;
        /** The overall miss rate in the MSHRs. */
        statistics::Formula overallMshrMissRate;

        /** The average latency of a demand MSHR miss. */
        statistics::Formula demandAvgMshrMissLatency;
        /** The average overall latency of an MSHR miss. */
        statistics::Formula overallAvgMshrMissLatency;

        /** The average overall latency of an MSHR miss. */
        statistics::Formula overallAvgMshrUncacheableLatency;

        /** Number of replacements of valid blocks. */
        statistics::Scalar replacements;

        /** Number of data expansions. */
        statistics::Scalar dataExpansions;

        /**
         * Number of data contractions (blocks that had their compression
         * factor improved).
         */
        statistics::Scalar dataContractions;

        /** Number of per-packet IOMMU round-trip charges applied (one
         *  per marked packet/transfer = first cache-line carrying
         *  Request::IOMMU_PACKET_MARK). 0 unless per-packet mode is enabled.
         *  Expected == packets_processed * directions, NOT cache-line
         *  multiples. */
        statistics::Scalar iommuRtPerPacketApplies;

        /** Per-command statistics */
        std::vector<std::unique_ptr<CacheCmdStats>> cmd;
    } stats;

    /** Registers probes. */
    void regProbePoints() override;

  public:
    BaseCache(const BaseCacheParams &p, unsigned blk_size);
    ~BaseCache();

    void init() override;

    Port &getPort(const std::string &if_name,
                  PortID idx=InvalidPortID) override;

    /**
     * Query block size of a cache.
     * @return  The block size
     */
    unsigned
    getBlockSize() const
    {
        return blkSize;
    }

    /** True when this (io)cache is in per-packet IOMMU round-trip mode,
     *  i.e. it will charge the IOMMU round-trip latency once per request flagged
     *  Request::IOMMU_PACKET_MARK. Used by producers (NTX/DTA) to gate marking
     *  so nothing is flagged when the feature is off. */
    bool
    iommuPerPacketEnabled() const
    {
        return iommuRtPerPacketLatency > 0;
    }

    /** Per-packet IOMMU granularity in bytes (0 = once per transfer;
     *  >0 = once per this many bytes, e.g. 256). Read by NTX/DTA + NIC producers. */
    unsigned
    iommuGranularityBytes() const
    {
        return iommuRtGranularityBytes;
    }

    /** Per-packet IOMMU round-trip delay in TICKS. The NTX DTA uses this
     *  to stall a worker's FIRST host access of a transfer by the IOMMU
     *  translation time before issuing it to the iocache (producer-side model),
     *  instead of having the iocache charge it (consumer-side). 0 when off. */
    Tick
    iommuRtPerPacketDelay() const
    {
        return cyclesToTicks(iommuRtPerPacketLatency);
    }

    /** --tbu-upstream-wait: serve RB translation waits UPSTREAM of the
     *  cache (TBU transaction-tracker / admission-stage semantics, matching the
     *  NTX producer-side stall and real MMU-600 behaviour) instead of inside
     *  forward_time/lat: a parked request holds no MSHR/write-buffer entry, and
     *  its memo is zeroed on admission so no downstream site (forward_time, lat,
     *  doWritebacks, fill path) charges the delta again. Default off =
     *  consumer-side charging. */
    bool tbuUpstreamWait = false;

    /** forwardLatency as seen by a (marked) request. For a request carrying
     *  Request::IOMMU_PACKET_MARK while per-packet mode is on, the IOMMU round
     *  trip is added to forwardLatency, so it lands in forward_time and the
     *  write-buffer send timing (doWritebacks) on BOTH the access path
     *  (recvTimingReq) and the fill/eviction path (recvTimingResp). This is what
     *  gates write-buffer occupancy, the binding resource for the ~100%-miss
     *  streaming iocache. Unmarked / mode-off returns plain forwardLatency. */
    Cycles
    effForwardLatency(PacketPtr pkt, bool responsePath = false) const
    {
        // TBU model: dynamic per-request translation Delta (memoized). Unlike the
        // flat per-packet mode this applies to ALL non-DTA lines, not just the
        // marked window start: the marked line consults the model (may start a
        // walk); the non-marked lines of the window wait out an in-flight walk of
        // their page (TBU hazarding) so the whole window is released at walk
        // completion -- symmetric with the NTX producer-side stall, where the
        // worker issues the window only after the translation. Only active in TBU
        // mode (tbuModel != nullptr, mutually exclusive with the flat per-packet
        // mode below). responsePath=true (recvTimingResp fill) is memo-read-only:
        // the packet isFromDTA flag does not survive the downstream miss-packet
        // copy, so a DTA fill would otherwise leak into the model here -- a
        // request never charged on the request path gets 0 on the response path.
        if (tbuModel && pkt && pkt->req && !pkt->isFromDTA())
            return forwardLatency + tbuEffDelta(pkt, !responsePath);
        // NTX/DTA requests are charged producer-side (DTA send stall), not at the
        // iocache -- skip them here; only RB (NIC DMA) requests are charged.
        if (iommuRtPerPacketLatency > 0 && pkt && pkt->req &&
            pkt->req->isIommuPacketMark() && !pkt->isFromDTA())
            return forwardLatency + iommuRtPerPacketLatency;
        return forwardLatency;
    }

    const AddrRangeList &getAddrRanges(PortID portID) const { 
        // JM - for multi-port
        if (isLLC && isMultiPort) {
            assert(portID < cpuSidePortList.size());
            assert(portID < addrRangesList.size());
            return addrRangesList[portID];
        } else {
            return addrRanges; 
        }
    }

    MSHR *allocateMissBuffer(PacketPtr pkt, Tick time, bool sched_send = true)
    {
        MSHR *mshr = mshrQueue.allocate(pkt->getBlockAddr(blkSize), blkSize,
                                        pkt, time, order++,
                                        allocOnFill(pkt->cmd));

        if (mshrQueue.isFull()) {
            setBlocked((BlockedCause)MSHRQueue_MSHRs);
        }

        if (sched_send) {
            // schedule the send
            schedMemSideSendEvent(time);
        }

        return mshr;
    }

    void allocateWriteBuffer(PacketPtr pkt, Tick time)
    {
        // should only see writes or clean evicts here
        assert(pkt->isWrite() || pkt->cmd == MemCmd::CleanEvict);

        Addr blk_addr = pkt->getBlockAddr(blkSize);

        // If using compression, on evictions the block is decompressed and
        // the operation's latency is added to the payload delay. Consume
        // that payload delay here, meaning that the data is always stored
        // uncompressed in the writebuffer
        if (compressor) {
            time += pkt->payloadDelay;
            pkt->payloadDelay = 0;
        }

        WriteQueueEntry *wq_entry =
            writeBuffer.findMatch(blk_addr, pkt->isSecure());
        if (wq_entry && !wq_entry->inService) {
            DPRINTF(Cache, "Potential to merge writeback %s", pkt->print());
        }

        writeBuffer.allocate(blk_addr, blkSize, pkt, time, order++);

        if (writeBuffer.isFull()) {
            setBlocked((BlockedCause)MSHRQueue_WriteBuffer);
        }

        // schedule the send
        schedMemSideSendEvent(time);
    }

    /**
     * Returns true if the cache is blocked for accesses.
     */
    bool isBlocked() const
    {
        return blocked != 0;
    }

    bool isBlockedBy(BlockedCause cause) const
    {
        return blocked & (1 << cause);
    }

    /** Get BaseCache* from a CpuSidePort peer (avoids exposing protected class) */
    static BaseCache* getCacheFromPort(Port &port) {
        auto *p = dynamic_cast<CpuSidePort*>(&port);
        return p ? p->getCache() : nullptr;
    }

    /**
     * Marks the access path of the cache as blocked for the given cause. This
     * also sets the blocked flag in the response interface.
     * @param cause The reason for the cache blocking.
     */
    void setBlocked(BlockedCause cause)
    {
        uint8_t flag = 1 << cause;
        if (blocked == 0) {
            stats.blockedCauses[cause]++;
            blockedCycle = curCycle();
            // JM - for multi-port
            if (isLLC && isMultiPort) {
                for (int i = 0; i < cpuSidePortList.size(); i++) {
                    cpuSidePortList[i]->setBlocked();
                }
            } else {
                cpuSidePort.setBlocked();
            }
        }
        blocked |= flag;
        DPRINTF(Cache,"Blocking for cause %d, mask=%d\n", cause, blocked);
    }

    /**
     * Marks the cache as unblocked for the given cause. This also clears the
     * blocked flags in the appropriate interfaces.
     * @param cause The newly unblocked cause.
     * @warning Calling this function can cause a blocked request on the bus to
     * access the cache. The cache must be in a state to handle that request.
     */
    void clearBlocked(BlockedCause cause)
    {
        uint8_t flag = 1 << cause;
        blocked &= ~flag;
        DPRINTF(Cache,"Unblocking for cause %d, mask=%d\n", cause, blocked);
        if (blocked == 0) {
            stats.blockedCycles[cause] += curCycle() - blockedCycle;

            // JM - for multi-port
            if (isLLC && isMultiPort) {
                for (int i = 0; i < cpuSidePortList.size(); i++) {
                    cpuSidePortList[i]->clearBlocked();
                }
            } else {
                cpuSidePort.clearBlocked();
            }
        }
    }

    /**
     * Schedule a send event for the memory-side port. If already
     * scheduled, this may reschedule the event at an earlier
     * time. When the specified time is reached, the port is free to
     * send either a response, a request, or a prefetch request.
     *
     * @param time The time when to attempt sending a packet.
     */
    void schedMemSideSendEvent(Tick time)
    {
        if (isIOCache && isMultiPort) {
            // Just use the first port.
            // Because this function is only used for trigger mshr or writequeue entry 
            // to be sent. We will set the port id when sending the packet.
            // We will consider one bank, but multi-port cache
            assert(!memSidePortList.empty());
            memSidePortList[0]->schedSendEvent(time);
        } else {
            memSidePort.schedSendEvent(time);
        }
    }

    bool inCache(Addr addr, bool is_secure) const {
        return tags->findBlock(addr, is_secure);
    }

    bool hasBeenPrefetched(Addr addr, bool is_secure) const {
        CacheBlk *block = tags->findBlock(addr, is_secure);
        if (block) {
            return block->wasPrefetched();
        } else {
            return false;
        }
    }

    bool inMissQueue(Addr addr, bool is_secure) const {
        return mshrQueue.findMatch(addr, is_secure);
    }

    void incMissCount(PacketPtr pkt)
    {
        assert(pkt->req->requestorId() < system->maxRequestors());
        stats.cmdStats(pkt).misses[pkt->req->requestorId()]++;
        pkt->req->incAccessDepth();
        if (missCount) {
            --missCount;
            if (missCount == 0)
                exitSimLoop("A cache reached the maximum miss count");
        }
    }
    void incHitCount(PacketPtr pkt)
    {
        assert(pkt->req->requestorId() < system->maxRequestors());
        stats.cmdStats(pkt).hits[pkt->req->requestorId()]++;
    }

    /**
     * Checks if the cache is coalescing writes
     *
     * @return True if the cache is coalescing writes
     */
    bool coalesce() const;


    /**
     * Cache block visitor that writes back dirty cache blocks using
     * functional writes.
     */
    void writebackVisitor(CacheBlk &blk);

    /**
     * Cache block visitor that invalidates all blocks in the cache.
     *
     * @warn Dirty cache lines will not be written back to memory.
     */
    void invalidateVisitor(CacheBlk &blk);

    /**
     * Take an MSHR, turn it into a suitable downstream packet, and
     * send it out. This construct allows a queue entry to choose a suitable
     * approach based on its type.
     *
     * @param mshr The MSHR to turn into a packet and send
     * @return True if the port is waiting for a retry
     */
    virtual bool sendMSHRQueuePacket(MSHR* mshr);

    /**
     * Similar to sendMSHR, but for a write-queue entry
     * instead. Create the packet, and send it, and if successful also
     * mark the entry in service.
     *
     * @param wq_entry The write-queue entry to turn into a packet and send
     * @return True if the port is waiting for a retry
     */
    bool sendWriteQueuePacket(WriteQueueEntry* wq_entry);

    /**
     * Serialize the state of the caches
     *
     * We currently don't support checkpointing cache state, so this panics.
     */
    void serialize(CheckpointOut &cp) const override;
    void unserialize(CheckpointIn &cp) override;


    // SHIN
    bool isLLCIOInvalid(PacketPtr pkt) {
        return isLLC && pkt->isBlockIO() && pkt->cmd == MemCmd::InvalidateReq; 
    }

    bool isLLCisMLCIOInvalid(PacketPtr pkt) {
        
        return ( (isMLC  && mlc_ddio) || isLLC) && pkt->isBlockIO() && pkt->cmd == MemCmd::InvalidateReq; 
    }

    // JM
    uint32_t getSetFromAddr(Addr addr) const {
        return tags->extractSetForXBar(addr);
    }

    uint32_t getNumSets() const {
        return tags->getNumSets();
    }

    // JM
    bool sendTimingReqtoNIC(PacketPtr pkt) {
        assert(isIOCache);
        return ioSidePort->sendTimingReq(pkt);
    }

    void sendAtomicReqtoNIC(PacketPtr pkt) {
        assert(isIOCache);
        ioSidePort->sendAtomic(pkt);
    }

    bool isIOPortWaitingOnRetry() {
        assert(isIOCache);
        return ioSidePort->isWaitingOnRetry();
    }

    void setIOPortWaitingOnRetry() {
        assert(isIOCache);
        ioSidePort->setWaitingOnRetry();
    }

    void sendTimingResptoHost(PacketPtr pkt, Tick when) {
        assert(isIOCache);
        if (isMultiPort) {
            // Search jobPortMap to find the corresponding jobPort
            PortID port_id = InvalidPortID;
            for (auto &port : jobPortMap) {
                for (auto &range: port.second) {
                    if (range.contains(pkt->getAddr())) {
                        port_id = port.first;
                        break;
                    }
                }
            }
            assert(port_id != InvalidPortID);
            assert(port_id < jobPortList.size());
            jobPortList[port_id]->schedTimingResp(pkt, when);
        } else {
            jobPort->schedTimingResp(pkt, when);
        }
    }

    // JM
    bool recvTimingReqfromDTA(PacketPtr pkt) {
        // DTA will use this function to DMA data to/from the cache
        // Act as ioCache receiving packet from DTA
        assert(isIOCache);
        assert(pkt->isFromDTA());
        recvTimingReq(pkt);

        return true;
    }

    // SHIN.
    bool ddioEnabled;
    bool ddioDisabled;
    int32_t ddioWayPart;
    bool isLLC;
    bool mlc_ddio;
    // JM - for multi-port
    bool isMultiPort;

    // IOCache multi-port request distribution (round-robin)
    bool iocacheDistributeReq;
    uint32_t nextDistributePortIdx;
    uint32_t currentSendPortIdx;
    std::vector<bool> portWaitingOnRetry;


    // For RXD, TXD parsing
    #define E1000_RXD_STAT_DD	0x01    /* Descriptor Done */
    #define E1000_TXD_STAT_DD	0x00000001 /* Descriptor Done */
    struct E1000RXDescriptor {
        uint16_t rss_type:4;
        uint16_t pkt_type:12;
        uint16_t __reserved1:5;
        uint16_t header_len:10;
        uint16_t sph:1;
        union
        {
            struct
            {
                uint16_t id;
                uint16_t csum;
            };
            uint32_t rss_hash;
        };
        uint32_t status_error;
        uint16_t pkt_len;
        uint16_t vlan_tag;
        // total 128 bits (16 bytes)                    
    };
    union E1000TXDescriptor {
        struct {
            uint64_t buffer_addr;    /* Address of descriptor's data buf */
            uint32_t cmd_type_len;
            uint32_t olinfo_status;
        } read;
        struct {
            uint64_t rsvd;       /* Reserved */
            uint32_t nxtseq_seed;
            uint32_t status;
        } wb;
    };

    
};

/**
 * The write allocator inspects write packets and detects streaming
 * patterns. The write allocator supports a single stream where writes
 * are expected to access consecutive locations and keeps track of
 * size of the area covered by the concecutive writes in byteCount.
 *
 * 1) When byteCount has surpassed the coallesceLimit the mode
 * switches from ALLOCATE to COALESCE where writes should be delayed
 * until the whole block is written at which point a single packet
 * (whole line write) can service them.
 *
 * 2) When byteCount has also exceeded the noAllocateLimit (whole
 * line) we switch to NO_ALLOCATE when writes should not allocate in
 * the cache but rather send a whole line write to the memory below.
 */
class WriteAllocator : public SimObject
{
  public:
    WriteAllocator(const WriteAllocatorParams &p) :
        SimObject(p),
        coalesceLimit(p.coalesce_limit * p.block_size),
        noAllocateLimit(p.no_allocate_limit * p.block_size),
        delayThreshold(p.delay_threshold)
    {
        reset();
    }

    /**
     * Should writes be coalesced? This is true if the mode is set to
     * NO_ALLOCATE.
     *
     * @return return true if the cache should coalesce writes.
     */
    bool coalesce() const {
        return mode != WriteMode::ALLOCATE;
    }

    /**
     * Should writes allocate?
     *
     * @return return true if the cache should not allocate for writes.
     */
    bool allocate() const {
        return mode != WriteMode::NO_ALLOCATE;
    }

    /**
     * Reset the write allocator state, meaning that it allocates for
     * writes and has not recorded any information about qualifying
     * writes that might trigger a switch to coalescing and later no
     * allocation.
     */
    void reset() {
        mode = WriteMode::ALLOCATE;
        byteCount = 0;
        nextAddr = 0;
    }

    /**
     * Access whether we need to delay the current write.
     *
     * @param blk_addr The block address the packet writes to
     * @return true if the current packet should be delayed
     */
    bool delay(Addr blk_addr) {
        if (delayCtr[blk_addr] > 0) {
            --delayCtr[blk_addr];
            return true;
        } else {
            return false;
        }
    }

    /**
     * Clear delay counter for the input block
     *
     * @param blk_addr The accessed cache block
     */
    void resetDelay(Addr blk_addr) {
        delayCtr.erase(blk_addr);
    }

    /**
     * Update the write mode based on the current write
     * packet. This method compares the packet's address with any
     * current stream, and updates the tracking and the mode
     * accordingly.
     *
     * @param write_addr Start address of the write request
     * @param write_size Size of the write request
     * @param blk_addr The block address that this packet writes to
     */
    void updateMode(Addr write_addr, unsigned write_size, Addr blk_addr);

  private:
    /**
     * The current mode for write coalescing and allocation, either
     * normal operation (ALLOCATE), write coalescing (COALESCE), or
     * write coalescing without allocation (NO_ALLOCATE).
     */
    enum class WriteMode : char
    {
        ALLOCATE,
        COALESCE,
        NO_ALLOCATE,
    };
    WriteMode mode;

    /** Address to match writes against to detect streams. */
    Addr nextAddr;

    /**
     * Bytes written contiguously. Saturating once we no longer
     * allocate.
     */
    uint32_t byteCount;

    /**
     * Limits for when to switch between the different write modes.
     */
    const uint32_t coalesceLimit;
    const uint32_t noAllocateLimit;
    /**
     * The number of times the allocator will delay an WriteReq MSHR.
     */
    const uint32_t delayThreshold;

    /**
     * Keep track of the number of times the allocator has delayed an
     * WriteReq MSHR.
     */
    std::unordered_map<Addr, Counter> delayCtr;
};


/**
 * Data Transfer Accelerator (DTA) is going to be used with the ioCache
 * 
 */

class DTA : public ClockedObject
{
  public:
    DTA(const DTAParams &p) :
        ClockedObject(p),
        ioCache(nullptr),
        dtaEnabled(p.enable_dta),
        nicmemEnable(p.nicmem_enable),
        cxlReqThreshold(p.cxl_req_threshold),
        cacheLineSize(p.cache_line_size),
        cxlClkPeriod(p.cxl_clk_period),
        numCXLWRMAX(p.num_cxl_wr_max),
        numCXLRDMAX(p.num_cxl_rd_max),
        cxlReqQueueMaxSize(p.cxl_req_queue_max_size),
        txNoWriteAck(p.tx_no_write_ack),
        enablePRI(p.enable_pri),
        nicPushRxEnable(p.nic_push_rx_enable),
        pushRxCtrlBaseAddr(p.dta_push_rx_ctrl_addr),
        pushRxDataBaseAddr(p.dta_push_rx_data_addr),
        pushRxRangePerQueue(p.dta_push_rx_range_per_queue),
        pushRxBufferCapacityTotal(p.push_rx_buffer_capacity),
        txM2funcMode(p.tx_m2func_mode),
        tickEvent([this]{ tick(); }, name()),
        cxlSendTickEvent([this]{ cxlSendTick(); }, name()),
        priCheckEvent([this]{ priCheckKick(); }, name()),
        dmaCompletionEvent([this]{ handleDMACompletion(); }, name()),
        requestorId(p.sys->getRequestorId(this))
    {        
        global_rx_job_id = 0;
        global_tx_job_id = 0;
        global_job_id = 0;

        cxlReqQueue.clear();
        ioCacheRequestQueue.clear();       

        rxTick = false;
        txTick = false;

        // Flexible burst must match the guest DPDK image (flexible2 image); print only when on
        completionInfoFlexible = p.completion_info_flexible;
        if (completionInfoFlexible) {
            ::gem5::ntxLogPrintf("DTA - flexible burst ON (completion_info_flexible, --flexible-burst)\n");
        }

        M2funcRXBaseAddr = p.dta_rx_job_addr;
        M2funcTXBaseAddr = p.dta_tx_job_addr;
        M2funcRangeSize = p.dta_m2func_range;
        numDTAQueues = p.num_dta_queue;
        M2funcRangePerQueue = p.dta_m2func_range_per_queue;
        Addr checkM2funcRangePerQueue = (M2funcRangeSize / (p.num_dta_queue)); // TODO-MultiQ
        ::gem5::ntxLogPrintf("DTA - numDTAQueues: %lu, M2funcRangeSize: %lu, M2funcRangePerQueue: %lu\n", 
               numDTAQueues, M2funcRangeSize, M2funcRangePerQueue);
        if (checkM2funcRangePerQueue < M2funcRangePerQueue) {
            ::gem5::ntxLogPrintf("DTA - M2funcRangePerQueue should be at least %lu bytes, but total M2funcRangeSize is %lu bytes, which is %lu bytes per queue\n", 
                   M2funcRangePerQueue, M2funcRangeSize, checkM2funcRangePerQueue);
            fatal("DTA - M2funcRangePerQueue should be at least %lu bytes, but total M2funcRangeSize is %lu bytes, which is %lu bytes per queue\n",
                    M2funcRangePerQueue, M2funcRangeSize, checkM2funcRangePerQueue);
        }
        if (M2funcRangePerQueue < 640) {
            ::gem5::ntxLogPrintf("DTA - M2funcRangePerQueue is too small (%lu bytes), it should be at least 640 bytes\n", 
                   M2funcRangePerQueue);
            fatal("DTA - M2funcRangePerQueue is too small (%lu bytes), it should be at least 640 bytes\n",  
                  M2funcRangePerQueue);
        }
        ::gem5::ntxLogPrintf("DTA CXL clk period: %ld ps (%s)\n", cxlClkPeriod, cxlClkPeriod > 0 ? "fast mode" : "disabled");
        ::gem5::ntxLogPrintf("DTA txM2funcMode: %u (0=batched, 1=non-batched, 2=multi-mmio-direct, 3=reduce-scatter-NTX)\n", txM2funcMode);

        // Adaptive PRI budget-check frequency (ns -> ticks)
        priFreqAdaptEnable = p.pri_freq_adapt_enable;
        priIntervalBase = p.pri_interval_base * 1000;
        priIntervalMax = p.pri_interval_max * 1000;
        priDelta = p.pri_delta * 1000;
        priCheckBurst = p.pri_check_burst;
        priCheckInterval = priIntervalBase;
        nextPriCheckTick = 0;

        // Dynamic shared PRI read budget (ns -> ticks)
        sharedRdBudget = p.dta_shared_rd_budget;
        rdBudgetFloor = p.dta_rd_budget_floor;
        rdBudgetEpoch = p.dta_rd_budget_epoch_ns * 1000;
        lastRdBudgetTick = 0;
        if (sharedRdBudget) {
            fatal_if(rdBudgetEpoch == 0,
                     "DTA: dta_rd_budget_epoch_ns must be > 0 when "
                     "dta_shared_rd_budget is enabled");
            fatal_if((uint64_t)rdBudgetFloor * p.num_dta_queue > p.num_cxl_rd_max,
                     "DTA: dta_rd_budget_floor (%u) x num_dta_queue (%d) "
                     "exceeds num_cxl_rd_max (%d)",
                     rdBudgetFloor, p.num_dta_queue, p.num_cxl_rd_max);
            ::gem5::ntxLogPrintf("DTA - shared RD budget enabled: floor=%u epoch=%luns "
                   "(budget=%d over %d queues)\n", rdBudgetFloor,
                   p.dta_rd_budget_epoch_ns, p.num_cxl_rd_max, p.num_dta_queue);
        }
        if (p.pri_lower_scheme == "L-mult")
            priLowerScheme = PriLowerScheme::LMult;
        else if (p.pri_lower_scheme == "L-add")
            priLowerScheme = PriLowerScheme::LAdd;
        else
            fatal("DTA: unknown pri_lower_scheme '%s' (expected L-mult or "
                  "L-add; L-epoch is not implemented yet)",
                  p.pri_lower_scheme.c_str());
        if (p.pri_raise_scheme == "R-reset")
            priRaiseScheme = PriRaiseScheme::RReset;
        else if (p.pri_raise_scheme == "R-mult")
            priRaiseScheme = PriRaiseScheme::RMult;
        else if (p.pri_raise_scheme == "R-add")
            priRaiseScheme = PriRaiseScheme::RAdd;
        else
            fatal("DTA: unknown pri_raise_scheme '%s' (expected R-reset, "
                  "R-mult, or R-add)", p.pri_raise_scheme.c_str());
        if (priFreqAdaptEnable) {
            fatal_if(priIntervalBase == 0,
                     "DTA: pri_interval_base must be > 0");
            fatal_if(priIntervalMax < priIntervalBase,
                     "DTA: pri_interval_max (%luns) must be >= "
                     "pri_interval_base (%luns)",
                     p.pri_interval_max, p.pri_interval_base);
            fatal_if(priCheckBurst == 0,
                     "DTA: pri_check_burst must be >= 1");
            fatal_if(priDelta == 0 &&
                     (priLowerScheme == PriLowerScheme::LAdd ||
                      priRaiseScheme == PriRaiseScheme::RAdd),
                     "DTA: pri_delta must be > 0 with L-add/R-add "
                     "(delta=0 silently degenerates to fixed frequency)");
            if (p.pri_epoch_ns != 0) {
                ::gem5::ntxLogPrintf("DTA - WARNING: pri_epoch_ns is set (%luns) but "
                       "L-epoch is not implemented; the value is unused\n",
                       p.pri_epoch_ns);
            }
            ::gem5::ntxLogPrintf("DTA - PRI adaptive check frequency enabled: base=%luns "
                   "max=%luns lower=%s raise=%s delta=%luns burst=%u\n",
                   p.pri_interval_base, p.pri_interval_max,
                   p.pri_lower_scheme.c_str(), p.pri_raise_scheme.c_str(),
                   p.pri_delta, priCheckBurst);
        }

        numSentM2funcRXReq = 0;
        numSentM2funcTXReq = 0;
        uint32_t numTotalDTARXWorker = p.num_dta_worker;
        uint32_t numTotalDTATXWorker = p.num_dta_worker;
        uint32_t numDTARXWorkerPerQueue = int(p.num_dta_worker / p.num_dta_queue);
        uint32_t numDTATXWorkerPerQueue = int(p.num_dta_worker / p.num_dta_queue);
        ::gem5::ntxLogPrintf("DTA - numTotalDTARXWorker: %u, numTotalDTATXWorker: %u, numDTARXWorkerPerQueue: %u, numDTATXWorkerPerQueue: %u\n",
               numTotalDTARXWorker, numTotalDTATXWorker, numDTARXWorkerPerQueue, numDTATXWorkerPerQueue);
        zeroCopy = p.enable_zero_copy;
        allOffload = p.all_offload;
        enableFlitPacking = p.enable_flit_packing;
        if (zeroCopy) {
            ::gem5::ntxLogPrintf("DTA - Zero copy is enabled\n");
        } else {
            ::gem5::ntxLogPrintf("DTA - Zero copy is disabled\n");
        }
        if (enableFlitPacking) {
            ::gem5::ntxLogPrintf("DTA - Flit packing is enabled\n");
        } else {
            ::gem5::ntxLogPrintf("DTA - Flit packing is disabled\n");
        }

        enableDdio = p.ddio_enabled;

        rxFirstJobPacketNumMbufAddr = (flitSize - rxJobReqMetadataSize) / sizeof(Addr);
        txFirstJobPacketNumMbufAddr = (flitSize - txJobReqMetadataSize) / sizeof(Addr);
        if (M2funcRangeSize > 64) {
            rxFirstJobPacketNumMbufAddr = 0;
            txFirstJobPacketNumMbufAddr = 0;
            ::gem5::ntxLogPrintf("DTA - M2funcRangeSize is larger than 64 bytes, so DPDK will not send mbuf addresses packed in the first job request\n");
        }
        restJobPacketNumMbufAddr = flitSize / sizeof(Addr);

        // Make DTA queues
        M2funcRXAddrQueueMap.clear();
        M2funcTXAddrQueueMap.clear();
        dtaQueues.resize(numDTAQueues);
        for (uint32_t i = 0; i < numDTAQueues; i++) {
            dtaQueues[i] = new DTAQueue(this, i, (M2funcRXBaseAddr + (i * M2funcRangePerQueue)), 
                                        (M2funcTXBaseAddr + (i * M2funcRangePerQueue)),
                                        M2funcRangePerQueue, numDTARXWorkerPerQueue, numDTATXWorkerPerQueue);
            M2funcRXAddrQueueMap[M2funcRXBaseAddr + (i * M2funcRangePerQueue)] = i; // Map RX M2func address to queue ID
            M2funcTXAddrQueueMap[M2funcTXBaseAddr + (i * M2funcRangePerQueue)] = i; // Map TX M2func address to queue ID
            // Start each queue at the static per-queue cap; realloc
            // adjusts it each epoch when sharedRdBudget is on.
            dtaQueues[i]->dynRdCap = p.num_cxl_rd_max / numDTAQueues;
            ::gem5::ntxLogPrintf("DTA - Created DTAQueue %u with RX base address: 0x%lx, TX base address: 0x%lx, M2funcRangePerQueue: %lu\n",
                   i, M2funcRXBaseAddr + (i * M2funcRangePerQueue), 
                   M2funcTXBaseAddr + (i * M2funcRangePerQueue), M2funcRangePerQueue);
        }
        
        // Initialize DTAQueue's contiguous buffer address and size
        dtaQueues[0]->setContiguousBuffer(p.DTAContiguousBufferBaseAddr, p.DTAContiguousBufferSize);
        ::gem5::ntxLogPrintf("DTA - Contiguous buffer base address: 0x%lx, size: %lu bytes\n",
               p.DTAContiguousBufferBaseAddr, p.DTAContiguousBufferSize);

        // NIC Push RX: configure per-queue capacity and address-to-queue maps.
        // pushRxBufferCapacityTotal is the DTA-wide budget; split across queues
        // so each queue gets total/numDTAQueues (mirrors numCXLRDMAX_per_queue).
        if (nicPushRxEnable) {
            uint32_t perQueueCap = (numDTAQueues > 0)
                ? (pushRxBufferCapacityTotal / numDTAQueues)
                : pushRxBufferCapacityTotal;
            if (perQueueCap == 0)
                perQueueCap = 1; // never starve a queue completely
            for (uint32_t i = 0; i < numDTAQueues; i++) {
                dtaQueues[i]->pushRxBufferCapacity = perQueueCap;
                Addr ctrlA = pushRxCtrlBaseAddr + (Addr)i * pushRxRangePerQueue;
                Addr dataA = pushRxDataBaseAddr + (Addr)i * pushRxRangePerQueue;
                pushRxCtrlAddrQueueMap[ctrlA] = i;
                pushRxDataAddrQueueMap[dataA] = i;
                ::gem5::ntxLogPrintf("DTA - Push RX queue %u: ctrl=0x%lx data=0x%lx capacity=%u (DTA-wide=%u, numDTAQueues=%u)\n",
                       i, (unsigned long)ctrlA, (unsigned long)dataA,
                       perQueueCap, pushRxBufferCapacityTotal, numDTAQueues);
            }
        }

        // Construct the SMMU TBU/TCU translation model (NTX producer side) only
        // when the TBU model is enabled (otherwise no object and no SMMUv3 stats).
        // buildTbuModel needs the full DTATBUModel type, so it is defined in base.cc.
        if (p.tbu_model)
            buildTbuModel(p);
        tbuChargeMetadata = p.tbu_charge_metadata; // effective only with tbuModel
    }
    /** Id for all requests */
    const RequestorID requestorId;
    BaseCache* ioCache;
    Addr M2funcRXBaseAddr;
    Addr M2funcTXBaseAddr;
    Addr M2funcRangePerQueue; // Range size for each RX/TX queue
    Addr M2funcRangeSize;
    std::map<Addr, uint32_t> M2funcRXAddrQueueMap; // Map for RX M2func address to queue ID
    std::map<Addr, uint32_t> M2funcTXAddrQueueMap; // Map for TX M2func address to queue ID

    // NIC Push RX: per-queue address maps (set by ctor when nicPushRxEnable)
    std::map<Addr, uint32_t> pushRxCtrlAddrQueueMap;
    std::map<Addr, uint32_t> pushRxDataAddrQueueMap;

    uint64_t global_job_id; // Includes RX, TX
    uint64_t global_rx_job_id; // Job ID 
    uint64_t global_tx_job_id; // Job ID

    EventFunctionWrapper tickEvent;
    EventFunctionWrapper cxlSendTickEvent;
    bool rxTick;
    bool txTick;
    bool zeroCopy;
    bool allOffload; // If true, all rx-macswap-tx is offloaded to DTA
    bool enableFlitPacking; // If true, DTA will deal with the flit packing
    bool enableDdio;
    bool loadGenStarted = false; // If true, the load generator is started
    // cxlClkPeriod is used as the CXL send period (replaces cxlSendPeriod8GHz)

    uint32_t flitSize = 64; // 64 bytes
    uint32_t rxJobReqMetadataSize = 16; // 16 bytes (completion address (8 bytes) + number of packets (8 bytes))
    uint32_t rxFirstJobPacketNumMbufAddr; // Number of the mbuf address that is included in the first job request
    uint32_t restJobPacketNumMbufAddr;
    uint32_t txJobReqMetadataSize = 24; // 24 bytes (descriptor array address (8 bytes) + completion address (8 bytes) + number of packets (8 bytes))
    uint32_t txFirstJobPacketNumMbufAddr; // Number of the mbuf address that is included in the first job request
    uint32_t cacheLineSize;

    uint64_t rxJobSubmissionQueueLengthMax = 0; // Maximum length of the RX job submission queue
    uint64_t txJobSubmissionQueueLengthMax = 0; // Maximum length of the TX job submission queue

    uint64_t numSentM2funcRXReq;
    uint64_t numSentM2funcTXReq;

    // Wake-up event for the adaptive PRI check (fires at
    // nextPriCheckTick when the interval is throttled above base, so the
    // gated makeCXLRDReq still runs even if the DTA tick went idle).
    EventFunctionWrapper priCheckEvent;
    void priCheckKick();

    bool dtaEnabled;
    bool nicmemEnable;

    uint64_t cxlReqThreshold; // Threshold for the number of requests that is sent to NIC, but the response is not received yet - if num_free_request_in_NIC is less than this threshold, then we will send a new request to NIC
    Tick cxlClkPeriod;  // 0=disabled, 63=16GHz, 125=8GHz

    std::deque<PacketPtr> ioCacheRequestQueue; // Queue for the ioCache request

    uint64_t numCXLWRSent = 0; // Number of CXL.mem WR requests sent to the NIC - for flow control
    uint64_t numCXLWRMAX; // Max CXL.mem WR requests (flow control)
    uint64_t numCXLRDMAX; // Max CXL.mem RD requests (flow control)
    bool txNoWriteAck; // TX writes posted (no CXL.mem write-ack); frees the iobus response layer (--no-write-ack)
    bool enablePRI; // Enable Proactive Receive Initiating (PRI)
    bool completionInfoFlexible = false; // --flexible-burst: flexible burst completion info; default off = fixed burst

    // NTX-side adaptive PRI budget-check frequency.
    // Only the makeCXLRDReq call cadence is gated; budget (numCXLRDMAX) and
    // sendRequestToNIC are untouched. One global interval per DTA.
    enum class PriLowerScheme { LMult, LAdd };
    enum class PriRaiseScheme { RReset, RMult, RAdd };
    bool priFreqAdaptEnable;       // default false = legacy (no gating)
    Tick priIntervalBase;          // interval floor (ticks)
    Tick priIntervalMax;           // interval ceiling (ticks)
    Tick priDelta;                 // additive step (ticks)
    uint32_t priCheckBurst;        // issue passes per gated check (default 1)
    PriLowerScheme priLowerScheme;
    PriRaiseScheme priRaiseScheme;
    Tick priCheckInterval;         // current interval I (ticks)
    Tick nextPriCheckTick;         // next allowed makeCXLRDReq tick
    void makeCXLRDReqGated();      // gate wrapper used by tick/cxlSendTick
    void priApplyLower();          // on timeout-invalid: interval up
    void priApplyRaise();          // on valid RX data: interval down
    void priArmCheckEvent();       // (re)arm priCheckEvent at nextPriCheckTick

    // Dynamic shared PRI read budget (paper model). Default off = static
    // partition (numCXLRDMAX / numDTAQueues per queue).
    bool sharedRdBudget;           // enable dynamic per-queue cap re-allocation
    uint32_t rdBudgetFloor;        // min per-queue cap (proactivity floor)
    Tick rdBudgetEpoch;            // re-allocation period (ticks)
    Tick lastRdBudgetTick;         // last re-allocation time
    void reallocRdBudget();        // recompute dynRdCap[q] from recent demand

    // NIC Push RX (CXL.cache WrCur/GO_WritePull) — DTA receives writes from NIC
    bool nicPushRxEnable;
    Addr pushRxCtrlBaseAddr;
    Addr pushRxDataBaseAddr;
    Addr pushRxRangePerQueue;
    // DTA-wide budget for pushed-but-unconsumed flits; per-queue capacity is
    // pushRxBufferCapacityTotal / numDTAQueues (set on each DTAQueue at ctor time).
    uint32_t pushRxBufferCapacityTotal;

    uint32_t txM2funcMode; // 0: batched, 1: non-batched, 2: multi-mmio-direct, 3: reduce-scatter-NTX

    bool isDTAEnabled() { return dtaEnabled; }
    uint32_t getNumDTAQueues() const { return numDTAQueues; }

    // NTX per-packet IOMMU (PER-WORKER, PARALLEL across workers). Called by
    // each DTA RX/TX worker before issuing the first cache line of each granularity
    // window of ITS packet's data DMA. Returns true if the caller must WAIT (IOMMU
    // round-trip in progress): the worker returns "need tick" WITHOUT issuing, so
    // OTHER workers keep making progress and their translations overlap (max
    // hiding) -- unlike charging the latency at the single shared iocache send
    // queue (which serialises all of them). ctxStallUntil = the per-worker state
    // field; offsetInTransfer = byte offset of this cache line from the packet's
    // DMA start (0-based). No-op (returns false) unless per-packet mode is on AND
    // this cache line starts a granularity window.
    bool iommuStallCheck(Tick &ctxStallUntil, Addr offsetInTransfer) {
        if (ioCache == nullptr || !ioCache->iommuPerPacketEnabled())
            return false;
        const unsigned g = ioCache->iommuGranularityBytes();
        const bool firstOfWindow = (g == 0) ? (offsetInTransfer == 0)
                                            : (offsetInTransfer % g == 0);
        if (!firstOfWindow)
            return false;
        if (ctxStallUntil == 0) {            // begin the IOMMU wait for this window
            ctxStallUntil = curTick() + ioCache->iommuRtPerPacketDelay();
            return true;
        }
        if (curTick() < ctxStallUntil)       // still waiting
            return true;
        ctxStallUntil = 0;                   // wait done -> proceed (charged once)
        return false;
    }

    // TBU/TCU translation model (producer-side, per-worker). Same window /
    // charge-once contract as iommuStallCheck above, but the per-window stall Delta
    // is dynamic: DTATBUModel::consult() returns the translation latency for the
    // page containing @p addr (uTLB/MTLB hit vs TCU walk). No-op (returns false)
    // when the model is disabled OR this cache line does not start a G-window. The
    // window size G is taken from the iocache's iommuGranularityBytes() (reused
    // knob). Defined out-of-line in base.cc (needs the full DTATBUModel type).
    // Mutually exclusive with iommuStallCheck (enforced 3-way in fs.py).
    bool tbuStallCheck(Tick &ctxStallUntil, Addr addr, Addr offsetInTransfer);

    // SMMU TBU/TCU translation model for this DTA (NTX producer side). nullptr
    // unless the TBU model is enabled (then no object and no SMMUv3-registered
    // stats). Constructed lazily in the DTA ctor.
    DTATBUModel *tbuModel = nullptr;
    // Builds tbuModel from the DTA params; defined in base.cc (full DTATBUModel type).
    void buildTbuModel(const DTAParams &p);

    // --tbu-charge-metadata: also charge translation on NTX metadata host
    // writes (RX descriptor writeback / completion-info, TX batched completion).
    // Default off (packet data only).
    bool tbuChargeMetadata = false;
    // Translation check for a per-queue metadata write stream. Per-transfer
    // window semantics (RB DmaPort-marking parity): the caller invokes this only
    // for window-opening writes (each G-byte boundary within a job's descriptor
    // writeback burst; every standalone completion write). Contract mirrors
    // tbuStallCheck (consult exactly once per window, then stall/clear).
    // Defined in base.cc.
    bool tbuMetaStallCheck(Tick &stallUntil, Addr addr);

    void setIOCache(BaseCache* cache) {
        assert(ioCache == nullptr);
        assert(cache != nullptr);
        ioCache = cache;
        for (int i = 0; i < numDTAQueues; i++) {
            dtaQueues[i]->setCacheLineSize(ioCache->getBlockSize());
        }
    }

    int32_t getDTAQueueFromRXAddr(Addr addr) {
        // Get the DTA queue ID from the RX address
        // Have to search the M2funcRXAddrQueueMap
        // Each M2funcRXAddrQueueMap key is the base address of the queue
        // Check if address is in the range of each [key, key + M2funcRangePerQueue) 
        for (auto &it : M2funcRXAddrQueueMap) {
            Addr baseAddr = it.first;
            uint32_t queueID = it.second;
            if (addr >= baseAddr && addr < (baseAddr + M2funcRangePerQueue)) {
                assert(queueID < numDTAQueues);
                return (int32_t)queueID; // Found the queue ID
            }
        }
        // If not found, return -1
        return -1;
    }
    int32_t getDTAQueueFromTXAddr(Addr addr) {
        // Get the DTA queue ID from the TX address
        // Have to search the M2funcTXAddrQueueMap
        // Each M2funcTXAddrQueueMap key is the base address of the queue
        // Check if address is in the range of each [key, key + M2funcRangePerQueue) 
        for (auto &it : M2funcTXAddrQueueMap) {
            Addr baseAddr = it.first;
            uint32_t queueID = it.second;
            if (addr >= baseAddr && addr < (baseAddr + M2funcRangePerQueue)) {
                assert(queueID < numDTAQueues);
                return (int32_t)queueID; // Found the queue ID
            }
        }
        // If not found, return -1
        return -1;
    }

    bool recvTimingReq(PacketPtr pkt); // Receive Job request from CPU
    // Request Sender part
    bool sendTimingReqToNIC(PacketPtr pkt); // Send M2func RD/WR request to NIC
    void sendAtomicReqToNIC(PacketPtr pkt); // Atomic mode - Send M2func RD/WR request to NIC
    void sendRequestToNIC(); // Send the RD/WR request to NIC - internally call sendTimingReq
    void makeCXLRDReq(); // Make CXL.mem RD request - this is used for DTA RX worker to read the data from the NIC

    // Request Tracker: track the sent request to NIC and track the response is coming or not
    std::unordered_map<RequestPtr, bool> dtaRequestTracker; // Request tracker for DTA - key: RequestPtr, value: isResponseReceived
    void allocDTARequest(PacketPtr pkt); // Allocate new DTA request tracker entry
    bool findDTARequest(PacketPtr pkt); // Find the DTA request tracker entry
    void freeDTARequest(PacketPtr pkt); // Free the DTA request tracker entry 

    uint64_t cxlReqQueueMaxSize; // Maximum size of the CXL.mem request queue (configured via DTA param)
    std::deque<PacketPtr> cxlReqQueue; // CXL.mem request queue - TX Workers will push to this queue to send the request to the NIC. Also, DTA will push RD request to read the RX data from the NIC

    // globally have one ioCacheRequestQueue for all DTA workers
    // iocache request manage function
    void pushIOCacheRequestQueue(PacketPtr pkt) {
        // Push the packet to the ioCache request queue
        ioCacheRequestQueue.push_back(pkt);
    }
    void pushIOCacheRequestQueuePriority(PacketPtr pkt, uint64_t jobID);
    bool hasIOCacheRequestQueue() {
        // Check the ioCache request queue is empty or not
        return !ioCacheRequestQueue.empty();
    }
    void sendIOCacheRequest(); // Send the packet to the ioCache
    bool hasAnyTXCxlReq() {
        // Check each DTA queue's txCxlReqQueue is empty or not
        for (uint32_t i = 0; i < numDTAQueues; i++) {
            if (!dtaQueues[i]->txCxlReqQueue.empty()) {
                return true; // Found a non-empty queue
            }
        }
        return false; // All queues are empty
    }

    // 1. Receive the response from NIC
    // 2. update the num_free_request_in_NIC
    // 3. Process the cxl.mem response packet to split the descriptor and data
    // 4. DMA data to context's mbuf_addr[n_recv++]
    // 5. After the completion of DMA, check the completion status and update the context
    void recvTimingRespfromNIC(PacketPtr pkt); // Receive M2func RD/WR response from NIC - it can be RD/WR response
    void recvTimingRespfromCache(PacketPtr pkt, gem5::Tick when); // Receive the response from the cache - the response from the cache for the DTA's DMA request

    // NIC Push RX: receive WrCur control request and pushed RX Data writes from NIC.
    // Forward declarations of port type — full type lives in BaseCache::NicRxPushPort.
    void recvWrCur(PacketPtr pkt, BaseCache::NicRxPushPort* port);
    void recvPushRxData(PacketPtr pkt, BaseCache::NicRxPushPort* port);
    int32_t getDTAQueueFromPushAddr(Addr addr, bool isCtrl) const;
    void handleDMACompletion(); // call the handleDMACompletion function of the worker, when the "when" time is reached
    void schedDMACompletionEvent(gem5::Tick when); // Schedule the DMA completion event
    
    class WaitingPacket
    {
        public:
            Tick tick; // Tick when the packet is ready to use
            PacketPtr pkt; // Packet
            WaitingPacket(Tick _tick, PacketPtr _pkt) : tick(_tick), pkt(_pkt) {}
    };
    typedef std::list<WaitingPacket> WaitingPacketList;
    WaitingPacketList DMARespWaitingQueue; // DMA response waiting queue - waiting for the "when" time is reached
    EventFunctionWrapper dmaCompletionEvent;
    
    void tick();
    void restartClock();
    void cxlSendTick(); // Send CXL.mem request to NIC periodically

    class DTAQueue: public Serializable, public Named {
        public:
        DTAQueue(DTA* _dta, int _queueID, Addr _rxAddr, Addr _txAddr, Addr _m2funcRagePerQueue, uint32_t _numDTARXWorker, uint32_t _numDTATXWorker) : globalDTA(_dta), DTAQueueID(_queueID), 
            M2funcRXAddr(_rxAddr), M2funcTXAddr(_txAddr), M2funcRangePerQueue(_m2funcRagePerQueue), numDTARXWorker(_numDTARXWorker), numDTATXWorker(_numDTATXWorker),
            Named("DTAQueue[" + std::to_string(_queueID) + "]") {
            assert(globalDTA != nullptr);

            // Initialize the dtaRXContextList
            dtaRXContextList.resize(rx_context_list_size);
            dtaTXContextList.resize(tx_context_list_size);
            
            for (int i = 0; i < rx_context_list_size; i++) {
                dtaRXContextList[i] = DTARXContext();
                dtaTXContextList[i] = DTATXContext();
                clearDTARXContext(i);
                clearDTATXContext(i);
            }

            rxContextIDQueue.clear();
            txContextIDQueue.clear();
        
            rxJobSubmissionQueue.clear();
            txJobSubmissionQueue.clear();
            
            txCxlReqQueue.clear();
            workerWaitingQueue.clear();

            dtaRXWorkerList.resize(numDTARXWorker);
            for (int i = 0; i < numDTARXWorker; i++) {
                dtaRXWorkerList[i] = new DTARXWorker(globalDTA, this, i);
            }

            dtaTXWorkerList.resize(numDTATXWorker);
            for (int i = 0; i < numDTATXWorker; i++) {
                dtaTXWorkerList[i] = new DTATXWorker(globalDTA, this, i);
            }

            // Flit packing variables
            for (uint64_t i = 0; i < 8192; i++) {
                txStreamBuf[i] = 0;
            }
            txStreamLen = 0;
            txStreamOff = 0;
            txStreaming = false;
            batchArmed = false;
            firstEnqueueTick = 0;
            num_free_request_in_NIC = 0;

            // NIC Push RX init - capacity is configured later by DTA after construction
            pushRxOutstanding = 0;
            pushRxBufferCapacity = 64;
            pendingWrCurQueue.clear();
        }
        void serialize(CheckpointOut &cp) const override {}
        void unserialize(CheckpointIn &cp) override {}
        void setCacheLineSize(uint32_t size) {
            for (int i = 0; i < numDTARXWorker; i++) {
                dtaRXWorkerList[i]->setCachelineSize(size);
            }
            for (int i = 0; i < numDTATXWorker; i++) {
                dtaTXWorkerList[i]->setCachelineSize(size);
            }
        }

        DTA* globalDTA;
        int DTAQueueID; // Queue ID for the DTA queue
        Addr M2funcRXAddr;
        Addr M2funcTXAddr;
        Addr M2funcRangePerQueue;

        // For contiguous buffer
        Addr contiguousBufferBaseAddr = 0; // Address of the contiguous buffer for RX/TX
        Addr contiguousBufferSize = 0; // Size of the contiguous buffer for RX/TX
        Addr rxContiguousBufferRXTail = 0; // Tail of the contiguous buffer - start address to DMA (write) for RX path
        Addr txContiguousBufferTXTail = 0; // Tail of the contiguous buffer - start address to DMA (read) for TX path
        Addr rxCompletionRingBaseAddr = 0; // Base address of the RX completion ring
        Addr txCompletionRingBaseAddr = 0; // Base address of the TX completion ring
        
        void setContiguousBuffer(Addr baseAddr, Addr size) {
            contiguousBufferBaseAddr = baseAddr;
            contiguousBufferSize = size;
        }
        Addr getContiguousBufferBaseAddr() {
            return contiguousBufferBaseAddr;
        }
        Addr getContiguousBufferSize() {
            return contiguousBufferSize;
        }
        Addr getRXContiguousBufferRXTail() {
            return rxContiguousBufferRXTail;
        }
        Addr getTXContiguousBufferTXTail() {
            return txContiguousBufferTXTail;
        }
        void setRXContiguousBufferRXTail(Addr addr) {
            rxContiguousBufferRXTail = addr;
        }
        void setTXContiguousBufferTXTail(Addr addr) {
            txContiguousBufferTXTail = addr;
        }
        void setRXCompletionRingBaseAddr(Addr addr) {
            rxCompletionRingBaseAddr = addr;
        }
        void setTXCompletionRingBaseAddr(Addr addr) {
            txCompletionRingBaseAddr = addr;
        }
        Addr getRXCompletionRingBaseAddr() {
            return rxCompletionRingBaseAddr;
        }
        Addr getTXCompletionRingBaseAddr() {
            return txCompletionRingBaseAddr;
        }


        bool loadGenStarted = false; // If true, the load generator is started

        
        struct RXDescriptor {
            uint16_t rss_type:4;
            uint16_t pkt_type:12;
            uint16_t __reserved1:5;
            uint16_t header_len:10;
            uint16_t sph:1;
            union
            {
                struct
                {
                    uint16_t id;
                    uint16_t csum;
                };
                uint32_t rss_hash;
            };
            uint32_t status:20;
            uint32_t errors:12;
            uint16_t pkt_len;
            uint16_t vlan_tag;
            // total 128 bits (16 bytes)                    
        };

        struct TXDescriptor {
            uint16_t dtalen:16; //0-15
            uint16_t __reserved1:2; // 16-17
            uint16_t mac:2; // 18-19
            uint16_t dtyp:4; // 20-23
            uint16_t dcmd:8; // 24-31
            uint16_t sta:4; // 32-35
            uint16_t idx:3; // 36-38
            uint16_t cc:1; // 39
            uint16_t popts:6; // 40-45
            uint32_t paylen:18; // 46-63
            // Total 64 bits (8 bytes)
        };
        static_assert(sizeof(TXDescriptor) == 8, "TXDescriptor must be exactly 8 bytes for correct MMIO parsing");

        struct completion_info_entry {
            int64_t nb_completed; /**< Number of completed packets. */ // -1 means not starting eth packet sending from load gen
            uint64_t nb_needed_mbuf; /**< Number of needed mbufs. Asked from DTA */
            uint64_t rsv;
            uint64_t rsv2;
        }; // Total 32B

        struct rx_completion_info_entry {
            int64_t nb_completed; /**< Number of completed packets. */ // -1 means not starting eth packet sending from load gen
            int64_t pkt_size;
            int64_t rsv2;
            int64_t rsv3;
            int64_t rsv4;
            int64_t rsv5;
            int64_t rsv6;
            int64_t rsv7;
        }; // Total 64B

        struct tx_completion_info_entry { // Used for multi buffer tx completion entry
            int64_t nb_completed; /**< Number of completed packets. */ // -1 means not starting eth packet sending from load gen
            int64_t rsv;
            int64_t rsv2;
            int64_t rsv3;
            int64_t rsv4;
            int64_t rsv5;
            int64_t rsv6;
            int64_t rsv7;
        }; // Total 64B
    

        //Submission Queue part
        bool checkSubmissionQueue(); // Check the submission queue and set the context if the context is not valid
        bool parseJobRequestAndSetContext(PacketPtr pkt); // Parse Job request from CPU and make a new context
        // Context structure: have mbuf_addr list, nb_pkts, completion_addr (come from Job request) & n_recv, num_free_request_in_NIC
        #define DTA_MAX_MBUF_NUM 100 // or any other suitable value
        struct DTARXContext {
            uint64_t rx_job_id; // Job ID
            uint64_t global_job_id; // global job id considering rx, tx
            bool valid; // if the context is valid
            bool completion_stage; // true if the completion stage is started (DTA is waiting for the write completion status(descriptors, index) to the completion address)
            Addr completion_addr; // DTA will write the completion status to this address to notify CPU
            Addr desc_addr; // all descriptors will be written to this address. descriptor will start after the completion_addr + cacheLineSize
            Addr mempool_cache_addr; // the address of the mempool cache - used for allOffload
            Addr mbuf_ptr[DTA_MAX_MBUF_NUM]; // mbuf pointer list - used for DMA transfer - used for allOffload
            Addr mbuf_addr[DTA_MAX_MBUF_NUM]; // mbuf address list - used for DMA transfer
            uint32_t nb_pkts; // the number of packets to be processed
            uint32_t n_recv; //current number of received packets - to track the finish
            uint32_t mbuf_addr_head; // the head of the mbuf_addr list - to track the target mbuf_addr that is currently being processed
            int32_t lastDTARXWorker; // the last DTA worker that is used for the request - for the partial response
            uint32_t n_mbuf_ptr_received; // the number of mbuf pointer received - to track the job request managing - used for allOffload
            uint32_t n_mbuf_ptr_dma_sent; // the number of mbuf pointer that is used to read mbuf iova - used for allOffload
            bool mempoolPtrRequestSent; // true if the mempool cache read request is sent - used for allOffload
            uint32_t n_mbuf_addr_received; // the number of mbuf address received - to track the job request managing
            uint32_t n_extra_cxl_req_needed; // the number of extra CXL.mem RD request needed to receive the ethernet packet partially (For the case when the ethernet packet size is bigger than the CXL flit size)
            uint32_t n_extra_cxl_req_received; // the number of extra CXL.mem RD request received - to track the partial response
            uint32_t n_desc_write_completed; // the number of descriptors that are written to the completion address
            uint32_t n_cacheline_idx_write_completed; // the number of cacheline index that are written to the completion address
            std::map<Addr, RXDescriptor*> RXDescMap; // Store the RX descriptor corresponding to the mbuf_addr
            std::map<Addr, bool> RXCompleteMap; // RXCompleteMap[mbuf_addr] = true if the mbuf_addr's DMA is completed - job completion check condition - it is not needed for actual hardware, but it is used for the easy debugging
            // For flit packing variables
            bool currExpectDesc; // true if the CXL response's next byte is descriptor
            uint64_t eth_pkt_needed_size; // the size of ethernet packets that are needed to be received (Bytes)
            uint64_t eth_pkt_received_size; // the size of the ethernet packet that is received
            // For DTA contiguous buffer
            uint32_t pkt_size;
            // For flexible RX descriptor write
            Tick lastRXDescWriteTick; // To wait for the next RX descriptor write
            uint32_t n_desc_write_req_sent; // The number of RX descriptor write requests sent to io$
            uint32_t n_desc_write_resp_received; // The number of RX descriptor write requests received from ioCache
            uint32_t prev_completion_write_value; // The previous completion write value - used for the flexible RX descriptor write
            std::map<Addr, bool> rx_desc_write_in_flight; // Map to track the RX descriptor write in flight - key: cacheline address, value: true if the RX descriptor write is in flight
            std::map<Addr, bool> completion_write_in_flight; // Map to track the completion write in flight - key: cacheline address, value: true if the completion write is in flight
        };

        std::vector<DTARXContext> dtaRXContextList; // dtaRXContextList[context_id] = dtaRXContext
        uint64_t rx_context_list_size = 10; // The size of the dtaRXContextList
        std::deque<uint64_t> rxContextIDQueue; // Queue for the RX context ID, that is valid
        uint32_t num_free_request_in_NIC; // the number of free request in NIC

        // Dynamic shared PRI read budget (paper model). When
        // dta_shared_rd_budget is on, the per-queue outstanding-read cap is
        // re-allocated each epoch proportional to recent demand so the shared
        // budget flows to busy queues and idle queues hold ~floor reads.
        // Unused when off.
        uint32_t dynRdCap = 0;       // current per-queue cap (ticks: reads)
        uint64_t rdDemandWin = 0;    // valid responses since last re-alloc

        uint32_t invalidRXJobRequestCount = 0; // For test
        uint32_t validRXJobRequestCount = 0; // For test

        struct DTATXContext {
            uint64_t tx_job_id; // Job ID
            uint64_t global_job_id; // global job id considering rx, tx
            bool valid; // if the context is valid
            Addr completion_addr; // DTA will write the completion status to this address to notify CPU
            Addr desc_addr; // all descriptors are stored in this address
            Addr mempool_cache_addr; // the address of the mempool cache - used for allOffload
            Addr mbuf_ptr[DTA_MAX_MBUF_NUM]; // mbuf pointer list - used for DMA transfer
            Addr mbuf_addr[DTA_MAX_MBUF_NUM]; // mbuf address list - used for DMA transfer
            uint32_t nb_pkts; // the number of packets to be processed
            uint64_t dma_offset; // the offset of the DMA transfer that DTA should start
            uint32_t n_sent; //current number of sent packets to NIC - to track the finish
            uint32_t n_desc_ready; // The number of descriptors that are DMAed (finish or not)
            uint32_t n_mbuf_ptr_received; // the number of mbuf pointer received - to track the job request managing
            uint32_t n_mbuf_addr_received; // the number of mbuf address received - to track the job request managing
            uint32_t n_mbuf_data_received; // the number of mbuf data received - to track the job request managing - for the case when host send part of mbuf data through m2func
            uint32_t n_mbuf_payload_m2func_received; // the number of mbuf payload received through m2func - for the case when host whole mbuf data through m2func
            std::map<Addr, TXDescriptor> descPayloadDMAWaiting; // descriptor map after DMA from desc_addr (mbuf_addr, descriptor)
            std::map<Addr, TXDescriptor> descPayloadDMAAssigned; // descriptor map that is assigned to the worker for the DMA of payload (mbuf_addr, descriptor)
            std::map<uint64_t, TXDescriptor> descWaitingMbufAddr; // descriptor map that is waiting for the mbuf_addr (index within nb_pkts, descriptor)
            std::map<Addr, bool> TXCompleteMap; // TXCompleteMap[mbuf_addr] = true if the mbuf_addr's DMA is completed - job completion check condition. it is not needed for actual hardware, but it is used for the easy debugging
            uint64_t n_tx_pkt_received; // the number of TX packets received - for MICA mode (no burst)
        };

        std::vector<DTATXContext> dtaTXContextList; // dtaTXContextList[context_id] = dtaTXContext
        uint64_t tx_context_list_size = 10; // The size of the dtaTXContextList
        std::deque<uint64_t> txContextIDQueue; // Queue for the TX context ID, that is valid

        // Mode 2 (multi-mmio-direct): Track the current context for Phase 2 writes.
        // Phase 1 (offset 0) sets this, Phase 2 (offset 64, >=128) reads it.
        // Without this, getParsingTargetTXContextID() returns a WRONG (non-active) context
        // for Phase 2 writes, because Mode 2 pre-populates n_mbuf_addr_received = nb_pkts
        // in Phase 1, making the context appear "fully initialized" to the init-stage check.
        int currentTXMode2ContextID = -1;

        // For flexible polling - accumulate the finished n_sent until batch (free threshold) reached. After reaching the batch, send the completion to the CPU
        uint64_t txSentInBatch = 0; // The number of sent packets in the batch
        uint64_t txBatchSize = 0;
        Addr txCurrentBatchCompletionAddr = 0; // The completion address for the current batch
        uint64_t txCurrentBatchGlobalJobID = 0; // The global job ID for the current batch

        bool highLoad = false; // If true, the DTA is in high load state - used for the TX batch size control

        // --tbu-charge-metadata: per-queue metadata-stream translation
        // state. Per-transfer window semantics, matching the RB DMA engines'
        // DmaPort marking (window boundaries relative to each transfer's start):
        // one consult per 256B boundary within a job's descriptor-writeback
        // burst, one consult per standalone 64B completion write (its own
        // transfer).
        // RX (descriptor writeback / completion-info writes): a miss stalls only
        // this queue's metadata stream via the checkRXJobCompletion tick-retry
        // contract; payload workers and other queues proceed. NOTE: the
        // flexible-burst RX path (checkRXJobCompletionFlexible) is NOT gated.
        Tick rxMetaTbuStallUntil = 0;
        // TX (batched completion write; both the fixed-burst site in
        // checkTXJobCompletion and the flexible-burst updateTXSentInBatch site):
        // the call sites have no retry path, so a missing write is PARKED here
        // and flushed by a one-shot event at stall expiry (order-preserving;
        // non-blocking -- the TX pipeline itself never stalls on metadata).
        Tick txMetaTbuStallUntil = 0;
        std::deque<std::pair<PacketPtr, uint64_t>> txMetaRetryQueue;
        void flushTxMetaRetry(); // defined in base.cc

        void updateTXBatchSize(uint64_t size) {
            // Update the TX batch size
            if (txBatchSize != size) {
                ::gem5::ntxLogPrintf("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!DTA - TX batch size updated from %lu to %lu\n", txBatchSize, size);
            }
            txBatchSize = size;
        }
        void updateTXSentInBatch(Addr completionAddr, uint64_t global_job_id, uint64_t n_sent);

        // For flit packing variables
        uint8_t txStreamBuf[8192];
        uint64_t txStreamLen; //Length of current buffer
        uint64_t txStreamOff; //Offset of current buffer
        bool txStreaming; // true if the stream is in progress
        // packing batch control
        bool batchArmed; // true if first entry is pushed to txCxlReqQueue
        Tick firstEnqueueTick; // tick when the first entry is pushed to txCxlReqQueue

        // Packing batch control
        uint64_t batchThreshold = 6; // threshold for the batch
        Tick batchTimeout = 6000; // timeout for the batch 
        
        //Submission queue
        bool hasNonActiveRXContext() {
            // Check the RX context list and return true if there is a non-active context
            // non-active context means that the context is not valid
            for (int i = 0; i < dtaRXContextList.size(); i++) {
                if (!dtaRXContextList[i].valid) {
                    return true;
                }
            }
            return false;
        }
        int getNonActiveRXContextID() {
            // Get the first non-active RX context ID
            for (int i = 0; i < dtaRXContextList.size(); i++) {
                if (!dtaRXContextList[i].valid) {
                    return i;
                }
            }
            return -1;
        }
        bool isActiveRXContext(int context_id) {
            // Check the RX context list and return true if the context is valid
            return dtaRXContextList[context_id].valid;
        } 
        int getInitializationStageRXContextID() {
            // Check the RX context list and return true if there is a context that is valid but not received the n_mbuf_addr_received same as the nb_pkts
            int context_id = -1;
            for (int i = 0; i < dtaRXContextList.size(); i++) {
                if (dtaRXContextList[i].valid && dtaRXContextList[i].n_mbuf_addr_received < dtaRXContextList[i].nb_pkts) {
                    if (context_id != -1) {
                        // There are multiple RX contexts that are in the initialization stage
                        // Return old RX context ID
                        return getInitializationStageOldRXContextID();
                    }
                    context_id = i;
                }
            }
            return context_id;
        }
        int getInitializationStageOldRXContextID() {
            // Search from rxContextIDQueue for the first RX context ID that is in the initialization stage
            for (auto &context_id : rxContextIDQueue) {
                if (dtaRXContextList[context_id].valid && dtaRXContextList[context_id].n_mbuf_addr_received < dtaRXContextList[context_id].nb_pkts) {
                    return context_id; // Found the context ID that is in the initialization stage
                }
            }
            return -1; // No context ID that is in the initialization stage
        }
        void pushRXContextIDQueue(uint64_t context_id) {
            rxContextIDQueue.push_back(context_id);
        }
        bool hasRXContextIDQueue() {
            return !rxContextIDQueue.empty();
        }
        uint64_t topRXContextIDQueue() {
            assert(!rxContextIDQueue.empty());
            return rxContextIDQueue.front();
        }
        void popRXContextIDQueue() {
            rxContextIDQueue.pop_front();
        }

        bool hasNonActiveTXContext() {
            // Check the TX context list and return true if there is a non-active context
            // non-active context means that the context is not valid
            for (int i = 0; i < dtaTXContextList.size(); i++) {
                if (!dtaTXContextList[i].valid) {
                    return true;
                }
            }
            return false;
        }
        int getNonActiveTXContextID() {
            // Get the first non-active TX context ID
            for (int i = 0; i < dtaTXContextList.size(); i++) {
                if (!dtaTXContextList[i].valid) {
                    return i;
                }
            }
            return -1;
        }
        bool isActiveTXContext(int context_id) {
            // Check the TX context list and return true if the context is valid
            return dtaTXContextList[context_id].valid;
        }
        int getInitializationStageTXContextID() {
            // Check the TX context list and return true if there is a context that is valid but not received the n_mbuf_addr_received same as the nb_pkts
            int context_id = -1;
            for (int i = 0; i < dtaTXContextList.size(); i++) {
                bool isMbufDataFullyReceived = false;
                if (dtaTXContextList[i].desc_addr == 0 && dtaTXContextList[i].dma_offset > 0) {
                    // Check if the mbuf data is fully received
                    if (dtaTXContextList[i].n_mbuf_data_received == dtaTXContextList[i].n_mbuf_addr_received) {
                        isMbufDataFullyReceived = true;
                    } else {
                        isMbufDataFullyReceived = false;
                    }
                } else {
                    isMbufDataFullyReceived = true;
                }
                if (dtaTXContextList[i].valid && dtaTXContextList[i].nb_pkts == 0) {
                    // This is for non-batched TX, which is always in initialization stage. So always isMbufDataFullyReceived is false
                    isMbufDataFullyReceived = false;
                }
                if (dtaTXContextList[i].valid && 
                    ((dtaTXContextList[i].n_mbuf_addr_received < dtaTXContextList[i].nb_pkts)
                    || !isMbufDataFullyReceived)) {
                    if (context_id != -1) {
                        assert(0 && "There are multiple TX contexts that are in the initialization stage");
                    }
                    context_id = i;
                }
            }
            return context_id;
        }
        int getParsingTargetTXContextID() {
            // First check getInitializationStageTXContextID and if there is no context that is in the initialization stage, then return the first non-active TX context ID
            int context_id = getInitializationStageTXContextID();
            if (context_id == -1) {
                context_id = getNonActiveTXContextID();
            }
            return context_id;
        }
        void pushTXContextIDQueue(uint64_t context_id) {
            txContextIDQueue.push_back(context_id);
        }
        bool hasTXContextIDQueue() {
            return !txContextIDQueue.empty();
        }
        uint64_t topTXContextIDQueue() {
            assert(!txContextIDQueue.empty());
            return txContextIDQueue.front();
        }
        void popTXContextIDQueue() {
            txContextIDQueue.pop_front();
        }
        
        std::deque<PacketPtr> rxJobSubmissionQueue; // Submission queue for DTA
        std::deque<PacketPtr> txJobSubmissionQueue; // Submission queue for DTA
        uint64_t submissionQueueMaxSize = 4096; // Maximum size of the submission queue
        bool checkRXJobQueue = true; // This is the turn for checking the RX job queue

        bool checkThreshold(uint64_t rx_context_ptr); // Check the threshold for the number of requests that is sent to NIC, but the response is not received yet - If true, have to send new request
        PacketPtr createDTARequest(uint64_t rx_context_ptr); // Create new DTA request

        bool checkRXJobCompletion(uint64_t rx_context_ptr); // Check the job completion and notify the CPU
        bool checkRXJobCompletionFlexible(uint64_t rx_context_ptr); // Check the job completion and notify the CPU - flexible version
        bool checkTXJobCompletion(uint64_t tx_context_ptr); // Check the job completion and notify the CPU
        void prepareNextTXStream(); // For TX ethernet packet packing - prepare the next stream
        void packTXEthPktAndSendToNIC(); // Pack the TX ethernet packet and send to NIC
        void packTXWrapper();
        
        std::deque<PacketPtr> txCxlReqQueue; // flit packing purpose
        // Packet queue waiting for worker allocation
        std::deque<std::pair<PacketPtr, uint64_t>> workerWaitingQueue; // CXL.mem response packet queue waiting for worker allocation (PacketPtr, PacketUsedOffset)
        bool allocateWorkerFromQueue(uint64_t rx_context_ptr); // Allocate worker from the queue

        // DTA Worker part
        class DTARXWorker: public Serializable, public Named
        {
            public:
                DTARXWorker(DTA* _dta, DTAQueue* _dtaQueue, int id) : dta(_dta), dtaQueue(_dtaQueue), workerID(id), Named("DTARXWorker["+std::to_string(id)+"]") {
                    rxContextID = -1;
                    cacheLineSize = 64;
                    currProcessingPkt = nullptr;
                    state = workerState::IDLE;
                    deleting = false;
                    payloadSize = 0;
                    dmaTargetSize = 0;
                    receivedPayloadSize = 0;
                    allPayloadReceived = false;
                    currentPayloadWCBufferSize = 0;
                    mbuf_addr = 0;
                    descriptor = nullptr;
                    partialDescReceivedSize = 0;
                    memset(partialDescBuffer, 0, sizeof(partialDescBuffer));
                    payloadWCBuffer = nullptr;
                    sentDMASize = 0;
                    dmaTransferredSize = 0;
                    dmaReady = false;
                    dmaComplete = false;
                    dmaReqState = nullptr;
                    inRetry = nullptr;
                    lastDMASentTick = 0;

                    mbufPtr = 0;
                    mbufPtrSize = 0; 
                    mbufPtrOffset = 0; 
                    mbufIovaSent = false; 
                    mbufIndex = -1; 
                }
                void serialize(CheckpointOut &cp) const override {}
                void unserialize(CheckpointIn &cp) override {}

                enum class workerState {
                    IDLE,
                    WORKING,
                    READING_MBUF_IOVA,
                };

                

                struct DTADMAReqState : public Packet::SenderState {
                    gem5::Event *completionEvent;
                    Addr addr;
                    Addr totBytes;
                    Addr numBytes = 0; // Number of bytes transferred
                    
                    DTADMAReqState(Addr _addr, Addr _totBytes, Event *ce)
                        : completionEvent(ce), totBytes(_totBytes), addr(_addr) 
                    {}

                };
                
                struct mbuf_cacheline0 {
                    // start from rearm_data of rte_mbuf
                    uint16_t data_off;
                    uint16_t refcnt;
                    uint16_t nb_segs;
                    uint16_t port;
                    uint64_t ol_flags;
                    uint32_t packet_type;
                    uint32_t pkt_len;
                    uint16_t data_len;
                    uint16_t vlan_tci;
                    uint32_t rss;
                }; // 32 bytes

                bool isFree() { 
                    return state == workerState::IDLE; 
                }

                void allocateWorker(Addr addr, int context_id, workerState task_state=workerState::WORKING, int32_t mbuf_index=-1) { 
                    mbuf_addr = addr; 
                    rxContextID = context_id;
                    state = task_state; 
                    deleting = false;
                    payloadSize = 0;
                    receivedPayloadSize = 0;
                    allPayloadReceived = false;
                    assert(descriptor == nullptr);
                    descriptor = nullptr;
                    partialDescReceivedSize = 0;
                    memset(partialDescBuffer, 0, sizeof(partialDescBuffer));
                    currentPayloadWCBufferSize = 0;
                    payloadWCBuffer = new uint8_t[16384];
                    memset(payloadWCBuffer, 0, 16384);
                    sentDMASize = 0;
                    iommuStallUntil = 0;
                    dmaTransferredSize = 0;
                    dmaReady = false;
                    dmaComplete = false;
                    dmaReqState = nullptr;
                    inRetry = nullptr;
                    lastDMASentTick = 0;
                    if (task_state == workerState::READING_MBUF_IOVA) {
                        mbufPtr = addr;
                        mbufPtrOffset = 0x8;
                        mbufPtrSize = sizeof(Addr) * 2; 
                        mbufIovaSent = false;
                        assert(mbuf_index != -1);
                        mbufIndex = mbuf_index;
                    }
                }

                void freeWorker() {
                    state = workerState::IDLE;
                    deleting = false;
                    mbuf_addr = 0;
                    rxContextID = -1;
                    payloadSize = 0;
                    dmaTargetSize = 0;
                    receivedPayloadSize = 0;
                    allPayloadReceived = false;
                    currentPayloadWCBufferSize = 0;
                    sentDMASize = 0;
                    iommuStallUntil = 0;
                    dmaTransferredSize = 0;
                    dmaReady = false;
                    dmaComplete = false;
                    lastDMASentTick = 0;

                    mbufPtr = 0;
                    mbufPtrSize = 0; 
                    mbufPtrOffset = 0; 
                    mbufIovaSent = false; 
                    mbufIndex = -1; 
                
                    if (payloadWCBuffer) {
                        delete[] payloadWCBuffer;
                        payloadWCBuffer = nullptr;
                    }
                    if (descriptor) {
                        delete descriptor;
                        descriptor = nullptr;
                    }
                    if (dmaReqState) {
                        delete dmaReqState;
                        dmaReqState = nullptr;
                    }
                    if (inRetry) {
                        delete inRetry;
                        inRetry = nullptr;
                    }
                }


                workerState getState() { return state; }
                Addr getMbufAddr() { return mbuf_addr; }
                int getRxContextID() { return rxContextID; }
                bool isDeleting() { return deleting; }
                void setDeleting(bool _deleting) { deleting = _deleting; }
                int getWorkerID() { return workerID; }
                
                void processDTAResponse(PacketPtr currPkt); // Process the response from the NIC
                uint64_t processDTAResponsePacked(PacketPtr currPkt, uint64_t offset); // Process the response from the NIC - packed response. Return the offset of the next byte to be processed
                PacketPtr makePacket(); // Initiate DMA transfer - exploit existing iocache's DMA functions
                bool sendDMA(PacketPtr pkt);
                void handleDMACompletion(PacketPtr pkt); // Handle DMA completion - exploit existing iocache's DMA functions
                bool DTAWork();// DTA work function - call above functions
                void setDescriptor(RXDescriptor* desc, Addr mbuf_addr) {
                    assert(desc != nullptr);
                    RXDescriptor* desc_copy = new RXDescriptor(*desc); // deep copy
                    assert(rxContextID != -1);
                    dtaQueue->dtaRXContextList[rxContextID].RXDescMap[mbuf_addr] = desc_copy;
                }
                void setCachelineSize(uint32_t size) { cacheLineSize = size; }
                
            private:
                DTA* dta; // Global DTA pointer
                DTAQueue* dtaQueue; // Pointer to the DTA queue that this worker belongs to
                int rxContextID;
                int workerID;
                workerState state;

                bool deleting; // If true, when response is received, the worker will be freed & response will be dropped

                PacketPtr currProcessingPkt; // Current data processing packet

                Addr mbuf_addr;

                uint64_t payloadSize;
                uint64_t dmaTargetSize; // NicMem: min(64, payloadSize), otherwise payloadSize
                uint64_t receivedPayloadSize;
                bool allPayloadReceived;

                RXDescriptor * descriptor;
                uint8_t partialDescBuffer[sizeof(RXDescriptor)]; // Buffer to store the partial RX descriptor
                uint8_t partialDescReceivedSize;

                uint32_t cacheLineSize;
                uint8_t * payloadWCBuffer; // Payload buffer - cacheline aligned. Also works as a write combining buffer
                uint32_t currentPayloadWCBufferSize;
                uint32_t sentDMASize; // The size of the data that is sent to the iocache for DMA within payloadWCBuffer
                uint32_t dmaTransferredSize; // The size of the data that is transferred to the iocache (End of DMA)
                // Per-worker IOMMU stall deadline (0 = not waiting). The window
                // offset uses sentDMASize directly (0-based). Reset per packet.
                Tick iommuStallUntil = 0;
                bool dmaReady; // To check the moment of making dmaReqState (The start of DMA of mbuf addr)
                bool dmaComplete; // All the ethernet packet data is DMAed to the mbuf

                DTADMAReqState *dmaReqState;
                PacketPtr inRetry;

                Tick lastDMASentTick; // Last tick when the DMA is sent - used for stat

                // For all-offload
                Addr mbufPtr;
                Addr mbufPtrSize; // Size to read from mbufPtr
                Addr mbufPtrOffset; // Offset to read from mbufPtr
                bool mbufIovaSent; // If true, the worker is waiting for the iova
                int32_t mbufIndex; // Index of the mbuf in the RX context
        };

        class DTATXWorker: public Serializable, public Named
        {
            public:
                DTATXWorker(DTA* _dta, DTAQueue* _dtaQueue, int id) : dta(_dta), dtaQueue(_dtaQueue), workerID(id), Named("DTATXWorker["+std::to_string(id)+"]") {
                    txContextID = -1;
                    cacheLineSize = 64;
                    state = workerState::IDLE;
                    dmaComplete = false;
                    baseAddr = 0;
                    dmaSize = 0;
                    remainingSize = 0;
                    dmaReceivedSize = 0;
                    payloadBuffer = nullptr;
                    dmaReqState = nullptr;
                    inRetry = nullptr;
                    descriptor = nullptr;
                }
                void serialize(CheckpointOut &cp) const override {}
                void unserialize(CheckpointIn &cp) override {}

                enum class workerState {
                    IDLE,
                    DESC_PROCESSING,
                    PAYLOAD_PROCESSING,
                };


                struct DTADMARDReqState : public Packet::SenderState {
                    gem5::Event *completionEvent;
                    Addr addr;
                    Addr totBytes;
                    Addr numBytes = 0; // Number of bytes transferred
                    
                    DTADMARDReqState(Addr _addr, Addr _totBytes, Event *ce)
                        : completionEvent(ce), totBytes(_totBytes), addr(_addr) 
                    {}

                };

                bool isFree() { return state == workerState::IDLE; }

                void allocateWorker(Addr addr, uint64_t size, int context_id, workerState taskState, TXDescriptor* desc=nullptr) {
                    assert(state == workerState::IDLE);
                    assert(context_id != -1);
                    assert(context_id < dtaQueue->dtaTXContextList.size());
                    state = taskState;
                    dmaComplete = false;
                    baseAddr = addr;
                    offsetFromDescAddr = 0;
                    dmaSize = size;
                    remainingSize = size;
                    txContextID = context_id;
                    transferredSize = 0;
                    dmaReceivedSize = 0;
                    iommuStallUntil = 0;
                    iommuWindowBytes = 0;

                    if (taskState == workerState::PAYLOAD_PROCESSING) {
                        payloadBuffer = new uint8_t[size];
                        memset(payloadBuffer, 0, size);
                        assert(desc);
                        descriptor = desc;
                    } else {
                        payloadBuffer = nullptr;
                        descriptor = nullptr;
                    }
                    
                    dmaReqState = new DTADMARDReqState(baseAddr, remainingSize, nullptr);
                    inRetry = nullptr;
                }

                void adjustOffset(Addr offset) {
                    assert(state == workerState::PAYLOAD_PROCESSING);
                    if (remainingSize < offset) {
                        ::gem5::ntxLogPrintf("Error: Remaining size (%lu) is less than offset (%lu) in DTATXWorker[%d]::adjustOffset\n", remainingSize, offset, workerID);
                    }
                    assert(remainingSize >= offset);
                    assert(transferredSize == 0);
                    // Adjust the offset to start DMA. This offset comes from host through m2func
                    transferredSize += offset;
                    remainingSize -= offset;
                }

                void freeWorker() {
                    state = workerState::IDLE;
                    dmaComplete = false;
                    txContextID = -1;
                    baseAddr = 0;
                    offsetFromDescAddr = 0;
                    dmaSize = 0;
                    remainingSize = 0;
                    transferredSize = 0;
                    dmaReceivedSize = 0;
                    iommuStallUntil = 0;
                    iommuWindowBytes = 0;
                    if (payloadBuffer) {
                        delete[] payloadBuffer;
                        payloadBuffer = nullptr;
                    }
                    if (dmaReqState) {
                        delete dmaReqState;
                        dmaReqState = nullptr;
                    }
                    if (inRetry) {
                        delete inRetry;
                        inRetry = nullptr;
                    }
                }

                workerState getState() { return state; }
                bool isPayloadProcessing() { return state == workerState::PAYLOAD_PROCESSING; }
                Addr getMbufAddr() { assert(state == workerState::PAYLOAD_PROCESSING); return baseAddr; }
                int getTxContextID() { return txContextID; }
                int getWorkerID() { return workerID; }
                uint64_t getDMASize() { return dmaSize; }
                uint64_t getDMAReceivedSize() { return dmaReceivedSize;}
                void setOffset(Addr offset) { offsetFromDescAddr = offset; }
                bool isDMAComplete() { return dmaComplete; }
                void setCachelineSize(uint32_t size) { cacheLineSize = size; }

                PacketPtr makePacket();
                bool sendDMA(PacketPtr pkt);
                void handleDMACompletion(PacketPtr pkt);
                void handleM2funcCompletion(uint8_t * data, uint64_t size);
                bool notifyWorkerCompletion(); // Notify the completion of the worker to the DTA
                bool DTAWork();            

            private:
                DTA* dta; // Global DTA pointer
                DTAQueue* dtaQueue; // Pointer to the DTA queue that this worker belongs to
                int txContextID;
                int workerID;
                workerState state;
                
                TXDescriptor* descriptor; // If in payload processing state, this is the descriptor for the current payload

                uint32_t cacheLineSize;

                bool dmaComplete;

                Addr baseAddr;
                Addr offsetFromDescAddr; // Only used for descriptor processing state. This is set to the offset from the descriptor address to the current base address.
                uint64_t dmaSize; // Will not modify this value
                uint64_t remainingSize; // Remaining size to DMA
                uint64_t transferredSize; // Transferred size
                uint64_t dmaReceivedSize; // Received size from the iocache

                // Per-worker IOMMU: stall deadline (0 = not waiting) and bytes
                // of THIS packet already issued to the iocache (0-based window offset,
                // independent of adjustOffset). Reset per packet in allocate/freeWorker.
                Tick iommuStallUntil = 0;
                uint64_t iommuWindowBytes = 0;

                uint8_t * payloadBuffer; // Buffer for payload data (if payload processing state)

                DTADMARDReqState *dmaReqState;
                PacketPtr inRetry;
        };
        
        std::vector<DTARXWorker*> dtaRXWorkerList; // DTA RX worker list
        uint32_t numDTARXWorker;
        std::vector<DTATXWorker*> dtaTXWorkerList; // DTA TX worker list
        uint32_t numDTATXWorker;

        DTARXWorker* findDTARXWorker(bool isNICResp, uint64_t rx_context_ptr, bool isNewEthPkt); // Find the free DTA worker or, if the response is partial of the previous request, find the worker that is processing the request
        void allocatePayloadWorker(uint64_t tx_context_ptr);
        void allocateDescriptorWorker(uint64_t tx_context_ptr);
        DTATXWorker* findDTATXWorkerWithMbufAddr(Addr mbuf_addr); // Find the TX worker with the mbuf address
        DTATXWorker* findDTATXWorkerWithMbufAddrAndContext(Addr mbuf_addr, int context_id); // Find TX worker matching both mbuf address and context
        bool hasFreeTXWorker();
        uint32_t countFreeTXWorkers();
        DTATXWorker* getFreeTXWorker(); // Get a free TX worker
        void clearDTARXContext(uint64_t contextID) {
            dtaRXContextList[contextID].valid = false;
            dtaRXContextList[contextID].rx_job_id = 0;
            dtaRXContextList[contextID].global_job_id = 0;
            dtaRXContextList[contextID].completion_stage = false;
            dtaRXContextList[contextID].completion_addr = 0;
            dtaRXContextList[contextID].desc_addr = 0;
            dtaRXContextList[contextID].mempool_cache_addr = 0;
            for (int j = 0; j < DTA_MAX_MBUF_NUM; j++) {
                dtaRXContextList[contextID].mbuf_ptr[j] = 0;
                dtaRXContextList[contextID].mbuf_addr[j] = 0;
            }
            dtaRXContextList[contextID].nb_pkts = 0;
            dtaRXContextList[contextID].n_recv = 0;
            dtaRXContextList[contextID].mbuf_addr_head = 0;
            dtaRXContextList[contextID].lastDTARXWorker = -1;
            dtaRXContextList[contextID].n_mbuf_addr_received = 0;
            dtaRXContextList[contextID].n_mbuf_ptr_received = 0;
            dtaRXContextList[contextID].n_mbuf_ptr_dma_sent = 0;
            dtaRXContextList[contextID].mempoolPtrRequestSent = false;
            dtaRXContextList[contextID].n_extra_cxl_req_needed = 0;
            dtaRXContextList[contextID].n_extra_cxl_req_received = 0;
            dtaRXContextList[contextID].n_desc_write_completed = 0;
            dtaRXContextList[contextID].n_cacheline_idx_write_completed = 0;
            for (auto it = dtaRXContextList[contextID].RXDescMap.begin(); it != dtaRXContextList[contextID].RXDescMap.end(); it++) {
                if (it->second) {
                    delete it->second;
                }
            }    
            dtaRXContextList[contextID].RXDescMap.clear();
            dtaRXContextList[contextID].RXCompleteMap.clear();
            // Also free the corresponding RX workers
            for (int i = 0; i < dtaRXWorkerList.size(); i++) {
                if (dtaRXWorkerList[i]->getRxContextID() == contextID && dtaRXWorkerList[i]->getState() != DTARXWorker::workerState::IDLE) {
                    dtaRXWorkerList[i]->setDeleting(true);
                }
            }

            dtaRXContextList[contextID].currExpectDesc = true; // Always set as true first
            dtaRXContextList[contextID].eth_pkt_needed_size = 0;
            dtaRXContextList[contextID].eth_pkt_received_size = 0;

            dtaRXContextList[contextID].pkt_size = 0;

            dtaRXContextList[contextID].lastRXDescWriteTick = 0;
            dtaRXContextList[contextID].n_desc_write_req_sent = 0;
            dtaRXContextList[contextID].n_desc_write_resp_received = 0;
            dtaRXContextList[contextID].prev_completion_write_value = 0;
            dtaRXContextList[contextID].rx_desc_write_in_flight.clear();
            dtaRXContextList[contextID].completion_write_in_flight.clear();
        }

        void clearDTATXContext(uint64_t contextID) {
            dtaTXContextList[contextID].valid = false;
            dtaTXContextList[contextID].tx_job_id = 0;
            dtaTXContextList[contextID].global_job_id = 0;
            dtaTXContextList[contextID].completion_addr = 0;
            dtaTXContextList[contextID].desc_addr = 0;
            dtaTXContextList[contextID].mempool_cache_addr = 0;
            for (int j = 0; j < DTA_MAX_MBUF_NUM; j++) {
                dtaTXContextList[contextID].mbuf_addr[j] = 0;
                dtaTXContextList[contextID].mbuf_ptr[j] = 0;    
            }
            dtaTXContextList[contextID].nb_pkts = 0;
            dtaTXContextList[contextID].dma_offset = 0;
            dtaTXContextList[contextID].n_sent = 0;
            dtaTXContextList[contextID].n_desc_ready = 0;
            dtaTXContextList[contextID].n_mbuf_addr_received = 0;
            dtaTXContextList[contextID].n_mbuf_ptr_received = 0;
            dtaTXContextList[contextID].n_mbuf_data_received = 0;
            dtaTXContextList[contextID].n_mbuf_payload_m2func_received = 0;
            dtaTXContextList[contextID].descPayloadDMAWaiting.clear();
            dtaTXContextList[contextID].descPayloadDMAAssigned.clear();
            dtaTXContextList[contextID].descWaitingMbufAddr.clear();
            dtaTXContextList[contextID].TXCompleteMap.clear();
        }

        // State Machine for DTA
        bool DTARXStateMachine(); // DTA state machine
        bool DTATXStateMachine(); // DTA state machine

        // ===== NIC Push RX (CXL.cache WrCur/GO_WritePull) — DTA side state =====
        // Pending WrCur ctrl requests parked because pushRxOutstanding == capacity.
        // First entry of pair is the original WrCur PacketPtr (used to schedule the GO_WritePull),
        // second entry is the response port to schedule on.
        std::deque<std::pair<PacketPtr, BaseCache::NicRxPushPort*>> pendingWrCurQueue;
        // Number of GO_WritePull credits granted but whose Data flit has not yet arrived
        uint32_t pushRxOutstanding = 0;
        // Maximum pushRxOutstanding allowed (i.e., max in-flight pushed flits this queue can absorb)
        uint32_t pushRxBufferCapacity = 64;

        // After consuming a flit (decrementing pushRxOutstanding), drain any parked WrCurs
        // by sending their GO_WritePull responses up to capacity.
        void tryDrainPendingWrCur();

    }; // class DTAQueue

    std::vector<DTAQueue*> dtaQueues; // DTA queues for RX and TX
    uint32_t numDTAQueues; // Number of DTA queues

};


} // namespace gem5

#endif //__MEM_CACHE_BASE_HH__
