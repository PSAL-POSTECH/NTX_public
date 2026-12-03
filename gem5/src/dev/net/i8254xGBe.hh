/*
 * Copyright (c) 2006 The Regents of The University of Michigan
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

/* @file
 * Device model for Intel's 8254x line of gigabit ethernet controllers.
 */

#ifndef __DEV_NET_I8254XGBE_HH__
#define __DEV_NET_I8254XGBE_HH__

#include <array>
#include <cstdint>
#include <deque>
#include <queue>
#include <vector>
#include <string>
#include <unordered_map>
#include <utility>

#include "base/inet.hh"
#include "base/trace.hh"
#include "base/types.hh"
#include "debug/EthernetDesc.hh"
#include "debug/EthernetIntr.hh"
#include "dev/net/etherdevice.hh"
#include "dev/net/etherint.hh"
#include "dev/net/etherpkt.hh"
#include "dev/net/i8254xGBe_defs.hh"
#include "dev/net/pktfifo.hh"
#include "dev/pci/device.hh"
#include "params/IGbE.hh"
#include "sim/eventq.hh"
#include "sim/serialize.hh"
#include "base/ntx_log.hh"

namespace gem5
{

class IGbEInt;
class M2funcPort;
class RxPushPort;

class IGbE : public EtherDevice
{
    // NIC Push RX port needs access to private push state
    friend class RxPushPort;

  private:
    // SHIN
    int adq = -1;
    IGbEInt *etherInt;

    // Multi-wire NIC (num_wire_interfaces > 1): the NIC's queues are split
    // across N wire/EtherLink ports. Wire 0 reuses `etherInt`; wires 1..N-1 are
    // separate IGbEInt objects exposed as the `extra_interfaces` vector port.
    // Each wire owns its own TX FIFO and a PRIVATE round-robin TX arbiter over
    // its queue subset so the wires do not serialize against each other.
    // When numWireInterfaces == 1 these vectors are unused and the legacy scalar
    // path (etherInt / txFifo / candidateTxQueue) runs unchanged (bit-identical).
    int numWireInterfaces = 1;
    std::vector<IGbEInt*> etherIntVec;        // size numWireInterfaces; [0]==etherInt
    std::vector<PacketFifo> txFifoVec;        // per-wire TX FIFO
    std::vector<int> candidateTxQueueVec;     // per-wire round-robin TX candidate
    std::vector<bool> successTxQueueSendVec;  // per-wire "pushed this tick" flag
    std::vector<int> prevRSSQueueWire;        // per-wire RX round-robin cursor
    // queues per wire (numQueues split evenly across the wires)
    int queuesPerWire() const { return numQueues / numWireInterfaces; }
    int wireOfQueue(int q) const { return q / queuesPerWire(); }

    // JM - for the port to connect NIC with DTA
    M2funcPort *m2funcPort;

    // JM - NIC Push RX (CXL.cache WrCur/GO_WritePull)
    RxPushPort *rxPushPort = nullptr;
    bool nicPushRxEnable = false;
    bool nicPushRxPRI = true;
    uint32_t nicPushRxWrCurMax = 64;
    // Physical packet size for WrCur on IOXBar (8 or 16). Drives bus timing; logical payload is 10B.
    uint32_t nicPushRxWrCurPktSize = 8;
    Addr dtaPushRxCtrlAddr = 0;
    Addr dtaPushRxDataAddr = 0;
    Addr dtaPushRxRangePerQueue = 640;
    RequestorID pushRxRequestorId = 0;
    // Shared NIC outgoing CXL request queue (WrCur control + Data writes), drained at cxlClkPeriod
    std::deque<PacketPtr> cxlOutReqQueue;
    // Per-queue WrCur scheduling round-robin index
    uint32_t makeWrCurRRIdx = 0;
    // Period-driven send tick (mirrors DTA::cxlSendTickEvent)
    void cxlSendTick();
    EventFunctionWrapper cxlSendTickEvent;
    // Generate WrCur control requests based on credit/PRI policy
    void makeWrCurReq();
    // Pop one packet from cxlOutReqQueue and send via rxPushPort
    void sendNextOutReq();
    // Helpers used by RxPushPort
    bool inPushRxCtrlRange(Addr addr) const {
        return nicPushRxEnable && addr >= dtaPushRxCtrlAddr &&
               addr < (dtaPushRxCtrlAddr + dtaPushRxRangePerQueue * (Addr)numQueues);
    }
    bool inPushRxDataRange(Addr addr) const {
        return nicPushRxEnable && addr >= dtaPushRxDataAddr &&
               addr < (dtaPushRxDataAddr + dtaPushRxRangePerQueue * (Addr)numQueues);
    }
    int pushRxQueueFromAddr(Addr addr) const {
        if (inPushRxCtrlRange(addr))
            return (int)((addr - dtaPushRxCtrlAddr) / dtaPushRxRangePerQueue);
        if (inPushRxDataRange(addr))
            return (int)((addr - dtaPushRxDataAddr) / dtaPushRxRangePerQueue);
        return -1;
    }

    // device registers
    igbreg::Regs regs;

    // eeprom data, status and control bits
    int eeOpBits, eeAddrBits, eeDataBits;
    uint8_t eeOpcode, eeAddr;
    uint16_t flash[igbreg::EEPROM_SIZE];

    // packet fifos
    PacketFifo rxFifo;
    PacketFifo txFifo;

    // multi-queue
    int numQueues;

    // Packet that we are currently putting into the txFifo
    EthPacketPtr txPacketArray[MAX_QUEUE_SIZE];
    uint64_t txNumEthernetPacketSent[MAX_QUEUE_SIZE]; // Number of Ethernet packets sent per queue
    bool allCoresAlive = false;

    //jm rx EthPacketPtr Array 
    //Packet that is currently being put into the RX queue
    //If RSS is enabled, RSS is done and push to the rxPacketArray per cycle.
    //If target rxPacketArray is full, it cannot pop the packet from rxFifo

    EthPacketPtr rxPacketArray[MAX_QUEUE_SIZE]; 

    // Should to Rx/Tx State machine tick?
    bool inTick;
    bool rxTick;
    bool txTick;
    bool txFifoTick;

    bool startLoadGen;

    enum class CommunicationType : uint8_t {
      RING = 0,
      M2FUNC = 1
    };
    CommunicationType commType = CommunicationType::RING;

    bool enableDTA = false;
    bool enableblueFlame = false;

    // NicMem mode
    bool nicmemEnable = false;
    Tick nicmemAccessLatency = 0; // NIC memory access latency per 64B

    bool is_dpdk_setup_step;

    bool useUDPDstPortAsQueueID = false; // Used for MICA

    // SmartNIC mode: NIC-side KVS cache for MICA GET requests
    bool smartNICEnable = false;
    uint8_t smartNICHitPercent = 0;  // 0-100, deterministic via key_hash % 100
    Tick smartNICLatency = 0;
    Tick smartNICResponseInterval = 0;  // min interval between outputs (0 = unlimited)
    Tick smartNICNextFreeTime = 0;      // earliest time next output can complete
    std::queue<std::pair<EthPacketPtr, Tick>> smartNICProcessingQueue;  // (resp, completionTick)
    std::queue<EthPacketPtr> smartNICPendingResponses;  // send-ready queue
    EventFunctionWrapper smartNICResponseEvent; // fires when processing completes
    bool smartNICTxReady = false;   // true when send-ready responses exist
    bool smartNICGoFirst = false;   // round-robin: alternates who tries sendPacket first in tick()
    EthPacketPtr smartNICLastEvaluatedPkt;  // avoid re-evaluating stuck MISS packets in rxFifo

    unsigned flitSize; // Flit size in bytes

    bool rxDmaPacketArray[MAX_QUEUE_SIZE];

    // Number of bytes copied from current RX packet
    unsigned pktOffsetArray[MAX_QUEUE_SIZE];

    // Delays in managaging descriptors
    Tick fetchDelay, wbDelay;
    Tick fetchCompDelay, wbCompDelay;
    Tick rxWriteDelay, txReadDelay;

    // JM - delay for CXL access
    Tick cxlMemDelay;

    // CXL clock period in ps (0=disabled, 63=16GHz, 125=8GHz)
    Tick cxlClkPeriod;

    // PRI pre-queued read timeout in ticks (0 = hold forever).
    // A held CXL read expires with an invalid (PriTimeout) response once the
    // loadgen has started; the pre-loadgen immediate-zeroed path is untouched.
    Tick priTimeout;

    // Main event to tick the device
    void tick();
    EventFunctionWrapper tickEvent;


    uint64_t macAddr;

    bool rxStateMachine(int queueID);
    bool txStateMachine(int queueID);
    bool txBlueFlameStateMachine(int queueID);
    // Compute the hash function for the given input - used for RSS
    uint32_t computeHash(uint8_t *input, int length); 
    int doRSS(EthPacketPtr pkt);
    int prevRSSQueue; //It is for the case when RSS is enabled, but not ip, tcp, udp packet. just do round-robin
    int getQueueIDFromUDP(EthPacketPtr pkt); // Used for MICA
    // SmartNIC: intercept MICA GET requests and generate NIC-side responses
    bool trySmartNICIntercept(EthPacketPtr pkt);
    EthPacketPtr constructSmartNICResponse(EthPacketPtr pkt);
    void smartNICResponseReady();
    // Decide the queue of the packet in front of the rxFifo & pop from rxFifo to the rxPacketArray
    void rxFifotoRxDesc();
    // select the queue to push the packet from txPacketArray to txFifo using round-robin
    void txPackettoTxFifo();
    int candidateTxQueue;
    bool successTxQueueSend;
    void updateDropFSM(int rxFifoFull, int rxRingFull, int txRingFull, int txFifoFull);
    void updateDropFSMM2func(int rxFifoFull, int pcieBusy, int txRingFull);
    double getPCIeUtilization();
    void txWire();

    /** Write an interrupt into the interrupt pending register and check mask
     * and interrupt limit timer before sending interrupt to CPU
     * @param t the type of interrupt we are posting
     * @param now should we ignore the interrupt limiting timer
     */
    void postInterrupt(igbreg::IntTypes t, bool now = false);

    /** Check and see if changes to the mask register have caused an interrupt
     * to need to be sent or perhaps removed an interrupt cause.
     */
    void chkInterrupt();

    /** Send an interrupt to the cpu
     */
    void delayIntEvent();
    void cpuPostInt();
    // Event to moderate interrupts
    EventFunctionWrapper interEvent;

    /** Clear the interupt line to the cpu
     */
    void cpuClearInt();

    Tick intClock() { return sim_clock::as_int::ns * 1024; }

    /** This function is used to restart the clock so it can handle things like
     * draining and resume in one place. */
    void restartClock();


    template<class T>
    class DescCache
    {
      protected:
        virtual long descHead() const = 0;
        virtual long descTail() const = 0;

        // Pointer to the device we cache for
        IGbE *igbe;

        // Name of this  descriptor cache
        std::string _name;

        /** The packet that is currently being dmad to memory if any */
        EthPacketPtr pktPtr;

        /* Address DMA is currently at */
        Addr dmaAddr;

        // JM
        bool isRx;

        // DMA engine idx within DescCacheGlobal
        int dmaEngineIdx;


        /** Shortcut for DMA address translation */
        Addr pciToDma(Addr a) { return igbe->pciToDma(a); }

      public:

        DescCache(IGbE *i, const std::string n, bool _isRx, int engineIdx);
        virtual ~DescCache();

        std::string name() { return _name; }

        virtual bool hasOutstandingEvents() {
            return false;
        }

    };

    class DescDMAEngine
    {
      private:
        // Parent DescCacheGlobal
        void *parent;
        // Desc DMA engine idx
        int descDMAEngineIdx;
        // name
        std::string _name;
        // Pointer to the device we cache for
        IGbE *igbe;
        // Start of the address
        Addr descBase;
        // Length of the DMA
        Addr descLen;
        // rd or wr
        bool isRead;
        // number of descriptors currently being processed
        int numDescDMAing;

        void *fetchBuf;
        void *wbBuf;
        
        bool isRx;

        bool isDescFetchEngine;
        bool isDescWbEngine;
        
      public:
        DescDMAEngine(void *p, const std::string n, int idx, IGbE *i, bool _isRx,
                      bool _isDescFetchEngine, bool _isDescWbEngine);
        ~DescDMAEngine();
        bool isDescFetch() { return isDescFetchEngine; }
        bool isDescWb() { return isDescWbEngine; }
        bool isWorking() { return numDescDMAing > 0; }
        Addr getDescBase() { return descBase; }
        Addr getDescLen() { return descLen; }
        int getDescDMAEngineIdx() { return descDMAEngineIdx; }

        void writebackRegister(Addr _descBase, Addr _descLen, int numDesc, void *_wbBuf);
        void writebackRegister1();
        EventFunctionWrapper wbDelayEvent;
        void writebackComplete();
        EventFunctionWrapper wbDMAEvent;

        void fetchRegister(Addr _descBase, Addr _descLen, int numDesc, void *_wbBuf);
        void fetchRegister1();
        EventFunctionWrapper fetchDelayEvent;
        void fetchComplete();
        EventFunctionWrapper fetchDMAEvent;

        void parentsPrinter(std::string printStr);

        bool hasOutstandingEvents() {
            return wbDMAEvent.scheduled() || fetchDMAEvent.scheduled();
        }
        

    };

    template<class T>
    class DescCacheGlobal : public Serializable
    { // Global descriptor cache - has DescCache objects inside to do DMA in a parallel way
      protected:
        virtual Addr descBase() const = 0;
        virtual long descHead() const = 0;
        virtual long descTail() const = 0;
        virtual long descLen() const = 0;
        virtual void updateHead(long h) = 0;
        virtual void enableSm() = 0;
        virtual void actionAfterWb() {}
        virtual void fetchAfterWb() = 0;
        virtual std::string wbBufToString(int idx) = 0;
        virtual std::string wbBufArrayToString(int engineIdx, int idx) = 0;
        virtual std::string fetchBufToString(T* desc) = 0;

        typedef std::deque<T *> CacheType;
        CacheType usedCache;
        CacheType unusedCache;
        uint64_t nextSeqToWriteback = 0;
        uint64_t nextSeqToProcess = 0;
        struct ProcessingCacheEntry {
          T *desc;
          uint64_t seqIdx;
          bool done;
        };
        ProcessingCacheEntry processingCache[MAX_DMA_ENGINE_SIZE]; // Cache for processing descriptors, that are DMAing data to memory by DMA engines.

        T *fetchBuf;
        T *wbBuf;

        EthPacketPtr processingPktArray[MAX_DMA_ENGINE_SIZE]; // Packet that is currently being DMAing data to memory by DMA engines.

        // Pointer to the device we cache for
        IGbE *igbe;

        // Name of this  descriptor cache
        std::string _name;

        // How far we've cached
        int cachePnt;

        // The size of the descriptor cache
        int size;

        // How many descriptors we are currently fetching
        int curFetching;

        // How many descriptors we are currently writing back
        int wbOut;

        // if the we wrote back to the end of the descriptor ring and are going
        // to have to wrap and write more
        bool moreToWb;

        // What the alignment is of the next descriptor writeback
        Addr wbAlignment;

        // JM
        bool isRx;
        int numDMAEngines = 0; // Number of mbuf DMA engines
        int numDescDMAEngines = 0; // Number of desc DMA engines
        int numDescWbDMAEngines = 0; // Number of desc DMA engines
        // for desc dma engines
        DescDMAEngine *descFetchDMAEngines[MAX_DMA_ENGINE_SIZE];
        DescDMAEngine *descWbDMAEngines[MAX_DMA_ENGINE_SIZE];
        bool descFetchDMAEngineWorking[MAX_DMA_ENGINE_SIZE]; // true if the desc DMA engine is working, false if it is idle
        bool descWbDMAEngineWorking[MAX_DMA_ENGINE_SIZE]; // true if the desc DMA engine is working, false if it is idle
        bool descFetchDMAEngineDone[MAX_DMA_ENGINE_SIZE]; // true if the desc DMA engine has completed the fetch, false if it is still working
        bool descWbDMAEngineDone[MAX_DMA_ENGINE_SIZE]; // true if the desc DMA engine has completed the writeback, false if it is still working
        // for fetch dma tracking
        std::deque<int> fetchDMAJobQueue; // check this queue when fetchCompleteGlobal is called. // use this queue to update in-order completion
        int curFetchDMAPnt; //it is the pointer of the ring buffer, considering in-flight fetch requests
        int curFetchingNum; // the number of descriptors that are currently being fetched
        int descFetchBaseIdx[MAX_DMA_ENGINE_SIZE]; // the base index of the descriptor ring for each desc DMA engine
        int descFetchNum[MAX_DMA_ENGINE_SIZE]; // the number of descriptors for each desc DMA engine
        // array of fetch buffers for each desc DMA engine
        typedef T * FetchBufPtr;
        FetchBufPtr fetchBufArray[MAX_DMA_ENGINE_SIZE];

        std::deque<int> wbDMAJobQueue; // check this queue when wbCompleteGlobal is called. // use this queue to update in-order completion
        int curWbDMAPnt; //it is the pointer of the ring buffer, considering in-flight writeback requests
        int curWbingNum; // the number of descriptors that are currently being written back
        int descWbBaseIdx[MAX_DMA_ENGINE_SIZE]; // the base index of the descriptor ring for each desc DMA engine
        int descWbNum[MAX_DMA_ENGINE_SIZE]; // the number of descriptors for each desc DMA engine
        // array of writeback buffers for each desc DMA engine
        typedef T * WbBufPtr;
        WbBufPtr wbBufArray[MAX_DMA_ENGINE_SIZE];

        /** Shortcut for DMA address translation */
        Addr pciToDma(Addr a) { return igbe->pciToDma(a); }

      public:
        /** Annotate sm*/
        std::string annSmFetch, annSmWb, annUnusedDescQ, annUsedCacheQ,
            annUsedDescQ, annUnusedCacheQ, annDescQ;

        DescCacheGlobal(IGbE *i, const std::string n, int s, bool _isRx, int _numDMAEngines, int _numDescDMAEngines);
        virtual ~DescCacheGlobal();

        std::string name() { return _name; }

        /** If the address/len/head change when we've got descriptors that are
         * dirty that is very bad. This function checks that we don't and if we
         * do panics.
         */
        void areaChanged();

        bool hasFreeWbDMAEngine();
        int getFreeWbDMAEngine();
        bool hasFreeFetchDMAEngine();
        int getFreeFetchDMAEngine();

        void allocFetchDMAEngineWorking(int idx) {
            assert(idx < numDescDMAEngines);
            assert(!descFetchDMAEngineWorking[idx]);
            descFetchDMAEngineWorking[idx] = true;
        }
        void allocWbDMAEngineWorking(int idx) {
            assert(idx < numDescWbDMAEngines);
            assert(!descWbDMAEngineWorking[idx]);
            descWbDMAEngineWorking[idx] = true;
        }
        void freeFetchDMAEngineWorking(int idx) {
            assert(idx < numDescDMAEngines);
            assert(descFetchDMAEngineWorking[idx]);
            descFetchDMAEngineWorking[idx] = false;
        }
        void freeWbDMAEngineWorking(int idx) {
            assert(idx < numDescWbDMAEngines);
            assert(descWbDMAEngineWorking[idx]);
            descWbDMAEngineWorking[idx] = false;
        }
        void setFetchDMAEngineDone(int idx) {
            assert(idx < numDescDMAEngines);
            assert(descFetchDMAEngineWorking[idx]);
            assert(!descFetchDMAEngineDone[idx]);
            descFetchDMAEngineDone[idx] = true;
        }
        void setWbDMAEngineDone(int idx) {
            assert(idx < numDescWbDMAEngines);
            assert(descWbDMAEngineWorking[idx]);
            assert(!descWbDMAEngineDone[idx]);
            descWbDMAEngineDone[idx] = true;
        }
        void clearFetchDMAEngineDone(int idx) {
            assert(idx < numDescDMAEngines);
            descFetchDMAEngineDone[idx] = false;
        }
        void clearWbDMAEngineDone(int idx) {
            assert(idx < numDescWbDMAEngines);
            descWbDMAEngineDone[idx] = false;
        }
        bool isFetchDMAEngineDone(int idx) {
            assert(idx < numDescDMAEngines);
            assert(descFetchDMAEngineWorking[idx]);
            return descFetchDMAEngineDone[idx];
        }
        bool isWbDMAEngineDone(int idx) {
            assert(idx < numDescWbDMAEngines);
            assert(descWbDMAEngineWorking[idx]);
            return descWbDMAEngineDone[idx];
        }

        void printer(std::string str) {
          DPRINTF(EthernetDesc, "%s\n", str);
        }

        void writebackGlobal(Addr aMask);
        void fetchDescriptorsGlobal();
        // This is called by the DMA engine when it has completed a descriptor
        void wbCompleteGlobal(int dmaEngineIdx);
        void fetchCompleteGlobal(int dmaEngineIdx);

        /* Return the number of !NULL desc in processingCache */
        // This should be counted as unused descriptors
        unsigned descProcessing() const {
            unsigned processing = 0;
            for (int i = 0; i < numDMAEngines; i++) {
                if (processingCache[i].desc != NULL) {
                    processing++;
                }
            }
            return processing;
        }

        /* Return the number of descriptors left in the ring, so the device has
         * a way to figure out if it needs to interrupt.
         */
        unsigned
        descLeft() const
        {
            unsigned left = unusedCache.size() + descProcessing();
            if (cachePnt > descTail())
                left += (descLen() - cachePnt + descTail());
            else
                left += (descTail() - cachePnt);

            return left;
        }

        /* Return the number of descriptors used and not written back.
         */
        unsigned descUsed() const { 
          assert(usedCache.size() >= curWbingNum);
          return (usedCache.size() - curWbingNum);
        }

        /* Return the number of cache unused descriptors we have. */
        unsigned descUnused() const { return unusedCache.size() + descProcessing(); }

        unsigned curDescWBing() const { return curWbingNum; }

        
        /* Get into a state where the descriptor address/head/etc colud be
         * changed */
        void reset();


        void serialize(CheckpointOut &cp) const override;
        void unserialize(CheckpointIn &cp) override;

        virtual bool hasOutstandingEvents() {
            return false;
        }

    };


    class RxDescCacheGlobal;
    class RxDescCache : public DescCache<igbreg::RxDesc>
    {
      protected:
        long descHead() const override { 
          return igbe->regs.rdh_array[queueID]();
        }
        long descTail() const override { 
          return igbe->regs.rdt_array[queueID]();
        }
        
        bool pktWaiting;

        igbreg::RxDesc *correspondingDesc; // Corresponding descriptor to use during DMA

        /** Variable to head with header/data completion events */
        int splitCount;

        /** Bytes of packet that have been copied, so we know when to
            set EOP */
        unsigned bytesCopied;

        int queueID; // Queue ID for this cache

        RxDescCacheGlobal *parent;

      public:
        RxDescCache(IGbE *i, std::string n, int qid, int engineIdx, RxDescCacheGlobal *_parent);

        /** Write the given packet into the buffer(s) pointed to by the
         * descriptor and update the book keeping. Should only be called when
         * there are no dma's pending.
         * @param packet ethernet packet to write
         * @param pkt_offset bytes already copied from the packet to memory
         * @param rxDesc the descriptor to write the packet into
         * @return pkt_offset + number of bytes copied during this call
         */
        int writePacket(EthPacketPtr packet, int pkt_offset, igbreg::RxDesc* rxDesc);

        /** Called by event when dma to write packet is completed
         */
        void pktComplete();

        // DMA engine manage functions
        bool packetWaiting() { return pktWaiting; }
        unsigned getBytesCopied() { return bytesCopied; }
        void setBytesCopied(unsigned bytes) { bytesCopied = bytes; }

        EventFunctionWrapper pktEvent;

        // Event to handle issuing header and data write at the same time
        // and only callking pktComplete() when both are completed
        void pktSplitDone();
        EventFunctionWrapper pktHdrEvent;
        EventFunctionWrapper pktDataEvent;

        bool hasOutstandingEvents() override;
    };
    friend class RxDescCache;

    class RxDescCacheGlobal : public DescCacheGlobal<igbreg::RxDesc>
    {
      protected:
        Addr descBase() const override { 
          return igbe->regs.rdba_array[queueID]();
        }
        long descHead() const override { 
          return igbe->regs.rdh_array[queueID]();
        }
        long descLen() const override { 
          return igbe->regs.rdlen_array[queueID]() >> 4;
        }
        long descTail() const override { 
          return igbe->regs.rdt_array[queueID]();
        }
        void updateHead(long h) override { 
          igbe->regs.rdh_array[queueID](h);
        }
        void enableSm() override;
        void fetchAfterWb() override {
            if (!igbe->rxTick && igbe->drainState() == DrainState::Running)
                fetchDescriptorsGlobal();
        }
        std::string wbBufToString(int idx) override {
            // return the string of the wbBuf[idx] with igbreg::RxDesc format
            igbreg::RxDesc *desc;
            desc = wbBuf + idx;
            std::string descStr = "RxDescWb_pktlen: ";
            descStr += csprintf("%u", desc->adv_wb.pkt_len);
            return descStr;
        }
        std::string wbBufArrayToString(int engineIdx, int idx) override {
            // return the string of the wbBufArray[engineIdx][idx] with igbreg::RxDesc format
            igbreg::RxDesc *desc;
            desc = wbBufArray[engineIdx] + idx;
            std::string descStr = "RxDescWb_pktlen: ";
            descStr += csprintf("%u", desc->adv_wb.pkt_len);
            return descStr;
        }
        std::string fetchBufToString(igbreg::RxDesc* desc) override {
            std::string descStr = "RxDescFetch_addr: ";
            descStr += csprintf("%#x", desc->adv_read.pkt);
            return descStr;
        }

        int queueID; // Queue ID for this cache
        RxDescCache *dmaEngineArray[MAX_DMA_ENGINE_SIZE];
        unsigned processingPktOffsetArray[MAX_DMA_ENGINE_SIZE]; // Number of bytes copied from current RX packet for each packet
        bool processingPktDoneArray[MAX_DMA_ENGINE_SIZE]; // Flag to indicate if the packet is done for each DMA engine
      public:
        RxDescCacheGlobal(IGbE *i, std::string n, int s, int qid, int _numDMAEngines, int _numDescDMAEngines);

        /** Write the given packet into the buffer(s) pointed to by the
         * descriptor and update the book keeping. Should only be called when
         * there are no dma's pending.
         * @param success or not
         */
        bool writePacketGlobal(EthPacketPtr packet);

        // This function will get the information from the DMA engine & get the RX descriptor to write the descriptor back
        void onDMAComplete(int engineIdx);
        int hasReadyEthPacket();
        void clearDoneEthPacket(int engineIdx);

        bool packetWaitingGlobal() { 
          // Return true if any of the DMA engines has a packet waiting
          bool waiting = false;
          for (int i = 0; i < numDMAEngines; i++) {
            waiting = waiting || dmaEngineArray[i]->packetWaiting();
          }
          return waiting;
        }

        bool hasFreeDMAEngine() {
          // Return true if any of the DMA engines has a free DMA engine
          for (int i = 0; i < numDMAEngines; i++) {
            if (!dmaEngineArray[i]->packetWaiting() && processingPktDoneArray[i] == false 
              && processingCache[i].desc == NULL && processingPktOffsetArray[i] == 0 && processingPktArray[i] == NULL) {
              // free DMA engine: no packet waiting and also, no packet available (if packet is available & not waiting, it is waiting for push to the txFifo)
              return true;
            }
          }
          return false;
        }

        int getFreeDMAEngine() {
          for (int i = 0; i < numDMAEngines; i++) {
            if (!dmaEngineArray[i]->packetWaiting() && processingPktDoneArray[i] == false 
              && processingCache[i].desc == NULL && processingPktOffsetArray[i] == 0 && processingPktArray[i] == NULL) {
              return i;
            }
          }
          return -1;
        }

        // manage processing descriptors in the processingCache to push to usedCache regarding the sequence index
        void manageUsedCache();

        // Event and function to deal with RDTR timer expiring
        void _rdtrProcess() {
            writebackGlobal(0);
            DPRINTF(EthernetIntr,
                    "At RX[%d] Posting RXT interrupt because RDTR timer expired\n", queueID);
            igbe->postInterrupt(igbreg::IT_RXT);
        }
        EventFunctionWrapper _rdtrEvent;

        // Event and function to deal with RADV timer expiring
        void _radvProcess() {
            writebackGlobal(0);
            DPRINTF(EthernetIntr,
                    "At RX[%d] Posting RXT interrupt because RADV timer expired\n", queueID);
            igbe->postInterrupt(igbreg::IT_RXT);
        }
        EventFunctionWrapper _radvEvent;

        bool hasOutstandingEvents() override;

        void serialize(CheckpointOut &cp) const override;
        void unserialize(CheckpointIn &cp) override;
    };
    friend class RxDescCacheGlobal;

    RxDescCacheGlobal *rxDescCacheArray[MAX_QUEUE_SIZE];

    class TxDescCacheGlobal;
    class TxDescCache  : public DescCache<igbreg::TxDesc>
    {
      protected:
        long descHead() const override { 
          return igbe->regs.tdh_array[queueID]();
        }
        long descTail() const override { 
          return igbe->regs.tdt_array[queueID]();
        }

        bool pktDone;
        bool pktWaiting;

        int queueID; // Queue ID for this cache

        TxDescCacheGlobal *parent;

      public:
        TxDescCache(IGbE *i, std::string n, int qid, int engineIdx, TxDescCacheGlobal *_parent);

        /** Tell the cache to DMA a packet from main memory into its buffer and
         * return the size the of the packet to reserve space in tx fifo.
         * @return size of the packet
         */
        unsigned getPacketSize(EthPacketPtr p);
        void getPacketData(EthPacketPtr p, Addr addr, int size);
        void processContextDesc();

        // manage functions
        void setPktDone(bool flag) { pktDone = flag; }
        void setPktWaiting(bool flag) { pktWaiting = flag; }
        void unsetPacketDone() { pktDone = false; }
        bool packetWaiting() { return pktWaiting; }

        /** Ask if the packet has been transfered so the state machine can give
         * it to the fifo.
         * @return packet available in descriptor cache
         */
        bool packetAvailable();

        /** Called by event when dma to write packet is completed
         */
        void pktComplete();
        EventFunctionWrapper pktEvent;

        bool hasOutstandingEvents() override;           
    };

    friend class TxDescCache;

    class TxDescCacheGlobal  : public DescCacheGlobal<igbreg::TxDesc>
    {
      protected:
        Addr descBase() const override { 
          return igbe->regs.tdba_array[queueID]();
        }
        long descHead() const override { 
          return igbe->regs.tdh_array[queueID]();
        }
        long descTail() const override { 
          return igbe->regs.tdt_array[queueID]();
        }
        long descLen() const override {
          // TDLEN is in bytes. Divide by descriptor size to get count.
          // Normal: 16B descriptors (>> 4). NicMem: 32B descriptors (>> 5).
          if (nicmemEnable)
            return igbe->regs.tdlen_array[queueID]() >> 5;
          return igbe->regs.tdlen_array[queueID]() >> 4;
        }
        void updateHead(long h) override { 
          igbe->regs.tdh_array[queueID](h);
        }
        void enableSm() override;
        void actionAfterWb() override;
        void fetchAfterWb() override {
            if (!igbe->txTick && igbe->drainState() == DrainState::Running)
                fetchDescriptorsGlobal();
        }
        std::string wbBufToString(int idx) override;
        std::string wbBufArrayToString(int engineIdx, int idx) override;
        std::string fetchBufToString(igbreg::TxDesc* desc) override;

        bool isTcp;
        bool pktHdrWaiting; // If use TSO, this is used to check if the header is loading or loaded
        bool pktMultiDesc;
        Addr completionAddress;
        bool completionEnabled;
        uint32_t descEnd;

        // tso variables
        bool useTso;
        Addr tsoHeaderLen;
        Addr tsoMss;
        Addr tsoTotalLen;
        Addr tsoUsedLen;
        Addr tsoPrevSeq;
        Addr tsoPktPayloadBytes;
        bool tsoLoadedHeader;
        bool tsoPktHasHeader;
        uint8_t tsoHeader[256];
        Addr tsoDescBytesUsed;
        Addr tsoCopyBytes;
        int tsoPkts;
        int tsoDMAEngineIdx; // DMA engine index for doing TSO

        int queueID; // Queue ID for this cache
        TxDescCache *dmaEngineArray[MAX_DMA_ENGINE_SIZE];

        int roundRobinIdx; // Round-robin index for selecting DMA engine

        // For BlueFlame mode values
        struct BlueFlameTxFifoEntry {
          uint64_t idx; //for debugging
          bool isDesc;
          uint64_t packetLength; // Bytes
          uint8_t *packetData;
        };

        std::deque<BlueFlameTxFifoEntry> blueFlameTxFifo;
        uint16_t currentUsingBlueFlameBuffer = 0; // 0 means even buffer, 1 means odd buffer
        uint64_t bfTxFifoIdx = 0; // for debugging

        // Packet array for each MMIO address
        struct packetDataEntry {
          uint8_t *data;
          unsigned size;
        };
        struct BlueFlameBuffer {
          uint64_t ethPktLen = 0;
          int lastPushedToTxFifoIndex = -1; // -1 means no valid entry
          std::deque<packetDataEntry> packetDescArray;
          std::deque<packetDataEntry> packetDataArray;
        };

        BlueFlameBuffer evenBlueFlameBuffer;
        BlueFlameBuffer oddBlueFlameBuffer;

        // About BlueFlame txPacket
        bool bfTxPacketDone;
        uint64_t bfTxEthPktSize;
        uint64_t bfRecvEthPktSize;
        uint64_t bfTxDesc;

        // NicMem mode
        bool nicmemEnable;
        Tick nicmemAccessLatency;

        // NicMem 32B fetch/writeback buffers (one per DescDMAEngine)
        igbreg::NicMemTxDesc *nicmemFetchBufArray[MAX_DMA_ENGINE_SIZE];
        igbreg::NicMemTxDesc *nicmemWbBufArray[MAX_DMA_ENGINE_SIZE];

        // Inline header storage: maps fetched TxDesc* to its 16B inline header
        std::unordered_map<igbreg::TxDesc*, std::array<uint8_t, igbreg::NICMEM_INLINE_HDR_SIZE>> inlineHdrMap;

        // NicMem completion events per DMA engine slot.
        // Instead of DMA'ing packet data, we schedule a NIC memory access delay.
        EventFunctionWrapper *nicmemCompletionEvents[MAX_DMA_ENGINE_SIZE];
        void nicmemOnComplete(int engineIdx);

      public:
        TxDescCacheGlobal(IGbE *i, std::string n, int s, int qid, int _numDMAEngines, int _numDescDMAEngines,
                          bool _nicmemEnable = false, Tick _nicmemAccessLatency = 0);
        ~TxDescCacheGlobal();

        // Name-hiding overrides for NicMem 32B descriptor fetch/writeback.
        // When nicmemEnable=false, these delegate to the base class.
        void fetchDescriptorsGlobal();
        void writebackGlobal(Addr aMask);
        void fetchCompleteGlobal(int dmaEngineIdx);
        void wbCompleteGlobal(int dmaEngineIdx);

        /** Tell the cache to DMA a packet from main memory into its buffer and
         * return the size the of the packet to reserve space in tx fifo.
         * @return size of the packet
         */
        unsigned getPacketSize();
        void getPacketDataGlobal();
        void processContextDesc();
        void onDMAComplete(int engineIdx);
        bool hasReadyEthPacket(); // Check if there is a packet that is ready to be sent to the txFifo
        EthPacketPtr getReadyEthPacket(); // Get the packet that is ready to be sent to the txFifo
        
        // manage processing descriptors in the processingCache to push to usedCache regarding the sequence index
        void manageUsedCache();
        
        /** Return the number of dsecriptors in a cache block for threshold
         * operations.
         */
        unsigned
        descInBlock(unsigned num_desc)
        {
            return num_desc / igbe->cacheBlockSize() / sizeof(igbreg::TxDesc);
        }

        /** Ask if we are still waiting for the packet to be transfered.
         * @return packet still in transit.
         */
        bool packetWaitingGlobal() { 
          // Return true if any of the DMA engines has a packet waiting
          bool waiting = false;
          for (int i = 0; i < numDMAEngines; i++) {
            waiting = waiting || dmaEngineArray[i]->packetWaiting();
          }
          return waiting;
        }

        bool packetHdrWaiting() {
          // Return true if header DMA is waiting
          // This is meaningful when TSO is enabled
          return pktHdrWaiting;
        }

        bool hasFreeDMAEngine() {
          // Have to check packetWaiting() && pktDone() for all DMA engines
          if (!useTso || (useTso && tsoDMAEngineIdx == -1)) {
            for (int i = 0; i < numDMAEngines; i++) {
              if (!dmaEngineArray[i]->packetWaiting() && !dmaEngineArray[i]->packetAvailable() && processingCache[i].desc == NULL) {
                // free DMA engine: no packet waiting and also, no packet available (if packet is available & not waiting, it is waiting for push to the txFifo)
                return true;
              }
            }
            return false;
          } else {
            // if use TSO, then check only TSO DMA engine
            return isTSODMAEngineFree();
          }
        }

        int getFreeDMAEngine() {
          for (int i = 0; i < numDMAEngines; i++) {
            if (!dmaEngineArray[i]->packetWaiting() && !dmaEngineArray[i]->packetAvailable() && processingCache[i].desc == NULL) {
              return i;
            }
          }
          return -1;
        }

        bool isTSODMAEngineFree() {
          // if tsoDMAEngineIdx is -1, then return hasFreeDMAEngine()
          // else, return !dmaEngineArray[tsoDMAEngineIdx]->packetWaiting()
          if (tsoDMAEngineIdx == -1) {
            return hasFreeDMAEngine();
          } else {
            assert(tsoDMAEngineIdx < numDMAEngines);
            return !dmaEngineArray[tsoDMAEngineIdx]->packetWaiting() && processingCache[tsoDMAEngineIdx].desc == NULL;
          }
        }

        void headerComplete();
        EventFunctionWrapper headerEvent;

        void completionWriteback(Addr a, bool enabled) {
            DPRINTF(EthernetDesc,
                    "Completion writeback Addr: %#x enabled: %d\n",
                    a, enabled);
            completionAddress = a;
            completionEnabled = enabled;
        }

        bool hasOutstandingEvents() override;

        void nullCallback() {
            DPRINTF(EthernetDesc, "Completion writeback complete\n");
            igbe->etherDeviceStats.metaDMABytes += 4; // write 4 bytes (descEnd)
        }
        EventFunctionWrapper nullEvent;

        void _tadvProcess() {
            writebackGlobal(0);
            DPRINTF(EthernetIntr,
                    "At TX[%d] Posting TXDW interrupt because TADV timer expired\n", queueID);
            igbe->postInterrupt(igbreg::IT_TXDW);
        }
        EventFunctionWrapper _tadvEvent;

        void _tidvProcess() {
            writebackGlobal(0);
            DPRINTF(EthernetIntr,
                    "At TX[%d] Posting TXDW interrupt because TIDV timer expired\n", queueID);
            igbe->postInterrupt(igbreg::IT_TXDW);
        }
        EventFunctionWrapper _tidvEvent;              

        void blueFlameMMIO(PacketPtr pkt, Addr daddr, Addr baseBFBufAddr, bool even);      
        void blueFlamePushToTxFifo(); 
        bool blueFlameTxFifoProcess();
        void blueFlameProcessTxPacket(EthPacketPtr ethpkt, int dataSize, uint8_t* data, bool isHeader, bool ixsm, bool txsm);
        bool blueFlameTxPacketDone() { return bfTxPacketDone; }

        void serialize(CheckpointOut &cp) const override;
        void unserialize(CheckpointIn &cp) override;
    };

    friend class TxDescCacheGlobal;

    TxDescCacheGlobal *txDescCacheArray[MAX_QUEUE_SIZE];

    class RxM2funcContext : public Serializable
    {
      protected:
        IGbE *igbe;
        int queueID;
        int rxContextFifoSize;
        std::string _name;

        bool enableDTA; // enable Data Transfer Accelerator mode or not. If use DTA, the RD request is coming from DTA, not from host. And use CXLReqBuffer to store the RD request and use the request to make response

        /** To handle the case when the ethernet packet size is larger than CXL flit size
         * and the packet is split into multiple flits. It indicates whether the packet is split or not
         */
        bool remainPacket;

        /** Bytes of packet that have been sent to the host */
        unsigned bytesSent;

        /** Variable to head with header/data completion events */
        int splitCount;        

        /** Number of rx packet received */
        uint64_t rxCount;   

        struct m2funcRxFifoEntry {
          uint64_t rxCount;
          uint64_t packetLength; // Bytes - this includes the dummy bytes to align the packet size to flit size
          uint64_t descLength;
          uint64_t dataLength;
          uint8_t * packetData;
        };
        // M2func Rx Queue - store the packet, that is received from Ethernet and processed by NIC
        std::deque<m2funcRxFifoEntry> m2funcRxFifo;  

        // M2func CXL Request Buffer - store the packet, that is received from the host part and waiting for the response
        // TODO - JM : serialize/unserialize
        std::deque<PacketPtr> m2funcCXLReqBuf;
        // Arrival tick of each held read, parallel to m2funcCXLReqBuf
        // (only mutated in pushCXLReqBuf/popCXLReqBuf; not serialized, same as
        // m2funcCXLReqBuf). Used for the pri_timeout head-of-queue lazy check.
        std::deque<Tick> m2funcCXLReqArrival;
        uint64_t numPriTimeout; // held reads expired by pri_timeout (cumulative)
        uint64_t numCXLReq; // Number of CXL request buffer (accummulated)
        uint64_t numFreeCXLReq; // Number of free CXL request buffer
        uint64_t numFreeCXLReqMax; // Maximum number of free CXL request buffer

        // For stat
        Tick lastRxM2funcReadTick; // last tick when the M2func RD request is comming from host

        bool isLoadGenStarted = false; // To check the LoadGen is started or not
        std::map<uint64_t, bool> dtaRXJobSuccess; // To check the DTA RX job is success or not - to determine zeroed response or not
        
        bool enableFlitPacking;   // Enable flit packing or not
        // Packing related variables
        uint8_t *streamBuf = nullptr;
        uint64_t streamLen = 0; //Length of current buffer
        uint64_t streamOff = 0; //Offset of current buffer
        uint64_t streamDescLen = 0; //Descriptor bytes at the front of the current stream (for iobus desc breakdown)
        bool streaming = false; // true if the stream is in progress

        // NIC Push RX (CXL.cache WrCur/GO_WritePull) state
        std::deque<PacketPtr> goWritePullQueue; // received GO_WritePull credits (1 entry = 1 64B flit)
        uint32_t wrCurInflight = 0;             // sent WrCur whose GO_WritePull not yet returned

      public:
        RxM2funcContext(IGbE *i, std::string n, int _rxContextFifoSize, int qid, bool _enableDTA, int _cxlReqBufSize, bool enable_flit_packing);
        ~RxM2funcContext();
        std::string name() { return _name; }

        // Check m2funcRxFifo size is full or not
        bool m2funcRxFifoFull() { return m2funcRxFifo.size() >= rxContextFifoSize; }
        // it corresponds to writePacket in RxDescCache
        void processRxPacket(EthPacketPtr packet); 
        bool rxM2funcStateMachine();
        void readM2funcPacket(PacketPtr pkt); // receive packet from host and make response 
        void prepareNextStream(); // For flit packing, prepare the next stream of packet
        void sendNextPackedFlit(PacketPtr pkt); // send the next packed flit to the host
        void makeZeroedResponse(PacketPtr pkt); // make zeroed response to the host

        // DTA
        bool isDTAEnabled() { return enableDTA; }
        bool m2funcCXLReqBufFull() { return m2funcCXLReqBuf.size() >= numFreeCXLReqMax; }
        bool isCXLReqBufEmpty() { return m2funcCXLReqBuf.empty(); }
        // Push new CXL RD request to m2funcCXLReqBuf
        bool pushCXLReqBuf(PacketPtr pkt);
        // Pop the CXL RD request from m2funcCXLReqBuf
        PacketPtr popCXLReqBuf();
        // send the response to the host
        void sendCXLResp(PacketPtr pkt); // This can be tricky. The PIO port is working in atomic mode. So, we need to change the PIO port to non-atomic mode to send the response to the host

        // NIC Push RX helpers
        int getQueueID() const { return queueID; }
        bool hasRxFifoData() const { return !m2funcRxFifo.empty(); }

        // Number of flits required to push the entire RX pipeline visible
        // from this context. m2funcRxFifo alone is small (rxContextFifoSize
        // is typically 2) which under-provisions credit demand under bursts,
        // so include packets still upstream:
        //   (1) NIC global rxFifo (raw ethernet, pre-framing — must add
        //       descriptor bytes and flit alignment ourselves)
        //   (2) rxPacketArray[queueID] (post-RSS, awaiting move into
        //       m2funcRxFifo on next tick)
        //   (3) m2funcRxFifo (already framed, packetLength is flit-aligned)
        //   (4) in-flight stream remainder (subtract the front m2funcRxFifo
        //       entry to avoid double-counting it)
        // For (1) and (2) the descriptor size is conservatively assumed 16B
        // (advanced descriptor) which may slightly over-estimate the demand
        // when 8B legacy descriptors are in use; over-credit is bounded by
        // wrCurMaxPerQueue and is safer than under-credit.
        size_t rxPipelineFlitCount() const {
            const uint64_t flit = igbe->flitSize;
            const uint64_t descMax = 16;
            size_t total = 0;

            // (1) NIC global rxFifo (shared by all queues). For multi-queue
            // setups this over-estimates per-queue demand because RSS may
            // hand the packet to a different queue, but PRI-off ablation is
            // typically run with 1 queue.
            for (const auto& slot : igbe->rxFifo) {
                if (!slot.packet) continue;
                uint64_t cxlBytes = slot.packet->length + descMax;
                cxlBytes = ((cxlBytes + flit - 1) / flit) * flit;
                total += cxlBytes / flit;
            }

            // (2) rxPacketArray[queueID] (post-RSS, this queue specifically)
            if (igbe->rxPacketArray[queueID]) {
                uint64_t cxlBytes = igbe->rxPacketArray[queueID]->length + descMax;
                cxlBytes = ((cxlBytes + flit - 1) / flit) * flit;
                total += cxlBytes / flit;
            }

            // (3) m2funcRxFifo (skip the front entry if streaming to avoid
            // double-counting it against the stream remainder)
            bool skipFront = streaming;
            for (const auto& e : m2funcRxFifo) {
                if (skipFront) { skipFront = false; continue; }
                total += e.packetLength / flit;
            }

            // (4) in-flight stream remainder
            if (streaming) {
                uint64_t remain = (streamLen > streamOff)
                                  ? (streamLen - streamOff) : 0;
                total += (remain + flit - 1) / flit;
            }
            return total;
        }
        // Backward-compatible alias.
        size_t rxFifoFlitCount() const { return rxPipelineFlitCount(); }
        size_t goWritePullCredits() const { return goWritePullQueue.size(); }
        uint32_t getWrCurInflight() const { return wrCurInflight; }
        bool flitPackingEnabled() const { return enableFlitPacking; }
        // Build a WrCur control request packet (10B logical, 64B flit). Caller increments wrCurInflight.
        PacketPtr makeWrCurPacket(Addr ctrlAddr);
        // Build a Data flit WriteReq packet using existing flit packing. Returns nullptr if no data.
        // Caller is responsible for popping a GO_WritePull credit before calling.
        PacketPtr makeNextDataFlit(Addr dataAddr);
        // Receive a GO_WritePull response (decrements wrCurInflight, pushes credit).
        void recvGoWritePull(PacketPtr pkt);
        // Drop one GO_WritePull credit (called after a data flit has been sent).
        void popGoWritePullCredit();
        

        void updateRxM2funcReadStat(Tick tick) { 
          if (lastRxM2funcReadTick != 0) {
            Tick diff = tick - lastRxM2funcReadTick;
            igbe->etherDeviceStats.rxM2funcReadDistance.sample(diff);
          }

          lastRxM2funcReadTick = tick;
        }

        void serialize(CheckpointOut &cp) const override;
        void unserialize(CheckpointIn &cp) override;    
    };


    class TxM2funcContext : public Serializable
    {
      protected:
        IGbE *igbe;
        int queueID;
        int txContextFifoSize;
        std::string _name;

        bool enableDTA; // enable Data Transfer Accelerator mode or not. If use DTA, the WR request is coming from DTA, not from host.

        /** Set when the packet is ready to be transmitted through txFifo */
        bool pktDone;
        /** The ethernet packet size that is set within TX descriptor, currently processing */
        uint64_t ethPktSize;
        /** The TX descriptor, currently processing */
        uint64_t txDesc;
        /** The partial TX descriptor, currently processing */
        uint8_t txDescPartialBuffer[sizeof(uint64_t)]; // 8 bytes for TX descriptor
        /** The partial TX descriptor received size */
        uint64_t txDescPartialSize;
        /** The received packet size. We have to connect received packet from host until the length of ethPktSize to send through txFifo */
        uint64_t receivedPktSize;
        /** For count the used offset of CXL packet */
        uint64_t cxlPktOffset;

        /** descriptor size (Bytes) of TX */
        size_t descSize;

        bool isTcp; // ?
        bool pktWaiting; // ?
        bool pktMultiDesc; // ?

        // Make struct for tso variables
        struct TSOEntry {
          bool tsoEnabled;
          bool txPktExists;
          uint32_t mss; //Maximum Segment Size
          uint32_t headerLen; //header len (10 bits)
          uint32_t totalLen; //paylen
          //below is control variables used in NIC
          //set after header packet is sent
          bool loadedHeader;
          //set after header is included in ethpacket
          bool ethPacketHasHeader;
          //updated when each packet is sent
          uint32_t usedLen;
          uint32_t prevSeq;
          int tsoPkts;
        };
        TSOEntry tsoEntry;

        /** Number of tx packet sent */
        uint64_t txCount;

        struct m2funcTxFifoEntry {
          uint64_t txCount;
          uint64_t packetLength; // Bytes
          uint8_t * packetData;
        };

        // Store the packet, that is from host and this will be processed to make it as Ethernet packet, and then push to txFifo
        std::deque<m2funcTxFifoEntry> m2funcTxFifo;

        // bitmask - indicating the packet success/fail to send
        static const int bitmask_expand_factor = 2; // expansion factor for bitmask
        static const int bitmask_window_size_bits = 32; // size of window for each read request (32-bit)
        static const int initial_bitmask_size_bytes = 64; // initial size of bitmask in bytes (64 bytes)
        
        struct bitmaskWrapper {
          uint8_t * bitmask; // bitmask
          uint64_t bitmaskSize; // size of bitmask in bits
          uint64_t updateCursor; // Cursor for update the bitmask
          uint64_t readCursor; // Cursor for read the bitmask
        };
        bitmaskWrapper bitmaskWrap;

        bool enableFlitPacking;   // Enable flit packing or not

      public:
        TxM2funcContext(IGbE *i, std::string n, int _txContextFifoSize, int qid, bool _enableDTA, bool enable_flit_packing);
        ~TxM2funcContext();
        std::string name() { return _name; }

        // Check m2funcTxFifo size is full or not
        bool m2funcTxFifoFull() { return m2funcTxFifo.size() >= txContextFifoSize; }
        void processTxPacket(EthPacketPtr ethpkt, int dataSize, uint8_t* data, bool isHeader, bool ixsm, bool txsm);
        bool txM2funcStateMachine();
        void writeM2funcPacket(PacketPtr pkt); // receive packet from host and push it to txCXLMemFifo

        bool ethPktDone() { return pktDone; }

        void expandBitmask();
        void updateBitmask(bool success);
        void readBitmask(PacketPtr pkt);

        // DTA
        bool isDTAEnabled() { return enableDTA; }

        void serialize(CheckpointOut &cp) const override;
        void unserialize(CheckpointIn &cp) override;
    };
    

  public:
    PARAMS(IGbE);

    // Null-initialized: only the M2FUNC constructor branch populates this.
    RxM2funcContext *rxM2funcContextArray[MAX_QUEUE_SIZE] = {};
    TxM2funcContext *txM2funcContextArray[MAX_QUEUE_SIZE];

    // NTX DTA job-submit address layout (BAR0 offsets), computed once in the
    // constructor from numQueues: for numQueues<=4 the E1000_RXDTA/E1000_TXDTA
    // macros (0x028C0/0x038C0, stride 640); for numQueues>4 the uniform 16-queue
    // layout (0x10000/0x14000, stride 640). All active DTA address decoding
    // (pioPort RX/TX no-op, M2funcPort timing/atomic) goes through
    // isRxDtaAddr/isTxDtaAddr below instead of the E1000_*DTA macros, so both
    // layouts decode consistently. (The BlueFlame TX path uses the macro, i.e. at
    // most 4 queues.)
    Addr dtaRxBaseOff = 0;
    Addr dtaTxBaseOff = 0;
    Addr dtaStride = 0;

    // Exact-match decode of an RX/TX DTA job-submit BAR0 offset -> queue id.
    bool isRxDtaAddr(Addr off, int &qid) const {
        for (int i = 0; i < numQueues; i++)
            if (off == dtaRxBaseOff + (Addr)i * dtaStride) { qid = i; return true; }
        return false;
    }
    bool isTxDtaAddr(Addr off, int &qid) const {
        for (int i = 0; i < numQueues; i++)
            if (off == dtaTxBaseOff + (Addr)i * dtaStride) { qid = i; return true; }
        return false;
    }

    IGbE(const Params &params);
    ~IGbE();
    void init() override;

    Port &getPort(const std::string &if_name,
                  PortID idx=InvalidPortID) override;

    Tick lastInterrupt;

    Tick read(PacketPtr pkt) override;
    Tick write(PacketPtr pkt) override;

    Tick writeConfig(PacketPtr pkt) override;

    bool ethRxPkt(EthPacketPtr packet, int ifIdx = 0);
    void ethTxDone(int ifIdx = 0);

    Tick lastRxM2funcPacketComeTick; // last tick when the ethernet packet is ready to be sent to host
    Tick lastRxDMAStartTick; // last tick when the DMA start

    void updateRxPacketReceiveStat(Tick tick) { 
      if (lastRxM2funcPacketComeTick != 0) {
        Tick diff = tick - lastRxM2funcPacketComeTick;
        etherDeviceStats.rxPacketComeDistance.sample(diff);
      }

      lastRxM2funcPacketComeTick = tick;
    }
    
    void updateRxRingBufferDMAStartStat(Tick tick) {
      if (lastRxDMAStartTick != 0) { 
        Tick diff = tick - lastRxDMAStartTick;
        etherDeviceStats.rxRingBufferStartDMADistance.sample(diff);
      }

      lastRxDMAStartTick = tick;
    }

    int getNumQueues() { return numQueues; }

    void serialize(CheckpointOut &cp) const override;
    void unserialize(CheckpointIn &cp) override;

    /** Check if all the draining things that need to occur have occured and
     * handle the drain event if so.
     */
    void checkDrain();
    DrainState drain() override;
    void drainResume() override;
    // For M2func
    void enableSmTx();
    void enableSmRx();

};

class IGbEInt : public EtherInt
{
  private:
    IGbE *dev;
    // Multi-wire NIC: which wire/EtherLink this interface is. 0 = legacy single
    // wire (default). Passed to ethRxPkt/ethTxDone so the NIC can steer RX queue
    // assignment and re-arm the right TX FIFO per wire.
    int ifIdx;

  public:
    IGbEInt(const std::string &name, IGbE *d, int idx = 0)
        : EtherInt(name), dev(d), ifIdx(idx)
    { }

    virtual bool recvPacket(EthPacketPtr pkt) { return dev->ethRxPkt(pkt, ifIdx); }
    virtual void sendDone() { dev->ethTxDone(ifIdx); }
};

// JM
class M2funcPort : public QueuedResponsePort
{
  private:
    IGbE *dev;
    RespPacketQueue _respQueue;
    Tick cxlMemDelay;
    AddrRangeList addrRanges;
    int numQueues;
    bool isDpdkSetupStep; // true if this is called during DPDK setup step
  protected:
    bool isTimingReqAcceptable(PacketPtr pkt) override;
    void recvFunctional(PacketPtr pkt) override;
    bool recvTimingReq(PacketPtr pkt) override; 
    Tick recvAtomic(PacketPtr pkt) override;

  public:
    M2funcPort(const std::string &_name, IGbE *_owner, Tick _delay, int _numQueues, bool is_dpdk_setup_step)
        : QueuedResponsePort(_name, _owner, _respQueue), _respQueue(*_owner, *this), cxlMemDelay(_delay), dev(_owner), numQueues(_numQueues), isDpdkSetupStep(is_dpdk_setup_step) { _respQueue.disableSanityCheck(); setAddrRange(); }

    void setAddrRange() { 
      const Addr base_addr = dev->getBARBaseAddr(0);
      ::gem5::ntxLogPrintf("M2funcPort::setAddrRange - base_addr: %ld\n", base_addr);
      // Use the NIC's computed DTA layout (<=4 queues or the uniform 16-queue layout).
      Addr rxM2funcDTAAddr = dev->dtaRxBaseOff + base_addr;
      Addr txM2funcDTAAddr = dev->dtaTxBaseOff + base_addr;
      Addr size = 64;  // setup/checkpoint: claim only the queue-0 slot; all other
                       // DTA writes fall through to the pioPort no-op (PIO capture).
      if (!isDpdkSetupStep) {
        // <=4q keeps the legacy 2560B window (byte-identical); >4q covers all queues.
        size = (numQueues > 4) ? ((Addr)numQueues * dev->dtaStride) : 2560;
        ::gem5::ntxLogPrintf("M2funcPort::setAddrRange - DPDK setup step is not enabled, using size: %lu\n", size);
      }
      ::gem5::ntxLogPrintf("M2funcPort::setAddrRange - rxM2funcDTAAddr: %ld, addrRangeSize: %lu\n", rxM2funcDTAAddr, size);
      ::gem5::ntxLogPrintf("M2funcPort::setAddrRange - txM2funcDTAAddr: %ld, addrRangeSize: %lu\n", txM2funcDTAAddr, size);
      
      addrRanges.push_back(RangeSize(rxM2funcDTAAddr, size));
      addrRanges.push_back(RangeSize(txM2funcDTAAddr, size));
  }
    AddrRangeList getAddrRanges() const override { return addrRanges; }

};

// JM - NIC Push RX RequestPort: sends CXL.cache WrCur (control) and Data writes to DTA via IOXBar
class RxPushPort : public RequestPort
{
  private:
    IGbE *dev;
    bool waitingOnRetry;
    PacketPtr blockedPkt; // packet that failed sendTimingReq, awaits retry
  protected:
    bool recvTimingResp(PacketPtr pkt) override;
    void recvReqRetry() override;
  public:
    RxPushPort(const std::string &_name, IGbE *_owner)
        : RequestPort(_name, _owner), dev(_owner), waitingOnRetry(false), blockedPkt(nullptr) {}

    bool isWaitingOnRetry() const { return waitingOnRetry; }
    // Try to send a packet. If it fails, store it as blockedPkt and return false.
    bool trySend(PacketPtr pkt) {
        if (waitingOnRetry || blockedPkt != nullptr)
            return false;
        if (!sendTimingReq(pkt)) {
            waitingOnRetry = true;
            blockedPkt = pkt;
            return false;
        }
        return true;
    }
};


} // namespace gem5

#endif //__DEV_NET_I8254XGBE_HH__
