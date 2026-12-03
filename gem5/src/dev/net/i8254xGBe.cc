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
 * In particular an 82547 revision 2 (82547GI) MAC because it seems to have the
 * fewest workarounds in the driver. It will probably work with most of the
 * other MACs with slight modifications.
 */

#include "dev/net/i8254xGBe.hh"

/*
 * @todo really there are multiple dma engines.. we should implement them.
 */

#include <algorithm>
#include <memory>

#include <random>

#include "base/inet.hh"
#include "base/trace.hh"
#include "debug/Drain.hh"
#include "debug/EthernetAll.hh"
#include "mem/packet.hh"
#include "mem/packet_access.hh"
#include "params/IGbE.hh"
#include "sim/stats.hh"
#include "sim/system.hh"
#include "sim/load_gen_start.hh"
// Loadgen debug flag for DPDK
#include "debug/EthernetDpdk.hh"
#include "debug/EthernetSmartNIC.hh"
#include "i8254xGBe.hh"
#include "base/ntx_log.hh"

#define printf(...) ::gem5::ntxLogPrintf(__VA_ARGS__)

namespace gem5
{

using namespace igbreg;
using namespace networking;

IGbE::IGbE(const Params &p)
    : EtherDevice(p), adq(p.adq_idx), etherInt(NULL), m2funcPort(NULL), enableDTA(p.enable_dta), numQueues(p.num_queues),     // SHIN. add adq // jm. add numQueues
      rxFifo(p.rx_fifo_size, true), txFifo(p.tx_fifo_size, false), inTick(false), startLoadGen(false),
      rxTick(false), txTick(false), txFifoTick(false), flitSize(p.flit_size), // TODO - JM: add flitSize 
      fetchDelay(p.fetch_delay), wbDelay(p.wb_delay),
      fetchCompDelay(p.fetch_comp_delay), wbCompDelay(p.wb_comp_delay),
      rxWriteDelay(p.rx_write_delay), txReadDelay(p.tx_read_delay),
      cxlMemDelay(p.cxl_mem_delay),
      enableblueFlame(p.enable_blue_flame),
      nicmemEnable(p.nicmem_enable), nicmemAccessLatency(p.nicmem_access_latency),
      smartNICEnable(p.smart_nic_enable),
      smartNICHitPercent(p.smart_nic_hit_percent),
      smartNICLatency(p.smart_nic_latency),
      smartNICResponseInterval(p.smart_nic_response_interval),
      smartNICResponseEvent([this]{ smartNICResponseReady(); }, name()),
      nicPushRxEnable(p.nic_push_rx_enable),
      nicPushRxPRI(p.nic_push_rx_pri),
      nicPushRxWrCurMax(p.nic_push_rx_wrcur_max),
      nicPushRxWrCurPktSize(p.nic_push_rx_wrcur_pkt_size),
      dtaPushRxCtrlAddr(p.dta_push_rx_ctrl_addr),
      dtaPushRxDataAddr(p.dta_push_rx_data_addr),
      dtaPushRxRangePerQueue(p.dta_push_rx_range_per_queue),
    //   rdtrEvent([this]{ rdtrProcess(); }, name()),
    //   radvEvent([this]{ radvProcess(); }, name()),
    //   tadvEvent([this]{ tadvProcess(); }, name()),
    //   tidvEvent([this]{ tidvProcess(); }, name()),
      tickEvent([this]{ tick(); }, name()),
      cxlSendTickEvent([this]{ cxlSendTick(); }, name()),
      interEvent([this]{ delayIntEvent(); }, name())
{
    //   rxDescCache(this, name()+".RxDesc", p.rx_desc_cache_size),
    //   txDescCache(this, name()+".TxDesc", p.tx_desc_cache_size),
    //   lastInterrupt(0)
    etherInt = new IGbEInt(name() + ".int", this, 0);

    // Multi-wire NIC: split the NIC's queues across N wire/EtherLink ports.
    // Wire 0 reuses `etherInt`; wires 1..N-1 are separate IGbEInt objects
    // (exposed via the `extra_interfaces` vector port). Each wire gets its own
    // TX FIFO and a private round-robin TX arbiter over its queue subset.
    // num_wire_interfaces == 1 leaves all vectors empty and the legacy scalar
    // path runs unchanged (bit-identical).
    numWireInterfaces = p.num_wire_interfaces;
    if (numWireInterfaces > 1) {
        assert(numWireInterfaces >= 1);
        assert(numQueues % numWireInterfaces == 0 &&
               "num_queues must be divisible by num_wire_interfaces");
        etherIntVec.resize(numWireInterfaces, nullptr);
        etherIntVec[0] = etherInt;  // wire 0 == legacy interface
        for (int w = 1; w < numWireInterfaces; w++)
            etherIntVec[w] =
                new IGbEInt(name() + ".int" + std::to_string(w), this, w);
        for (int w = 0; w < numWireInterfaces; w++)
            txFifoVec.emplace_back(p.tx_fifo_size, false);
        candidateTxQueueVec.resize(numWireInterfaces);
        successTxQueueSendVec.assign(numWireInterfaces, false);
        prevRSSQueueWire.resize(numWireInterfaces);
        for (int w = 0; w < numWireInterfaces; w++) {
            candidateTxQueueVec[w] = w * queuesPerWire();  // first queue of subset
            prevRSSQueueWire[w] = w * queuesPerWire();
        }
    }

    // Per-packet IOMMU mode: when enabled, the inherited DmaDevice dmaPort marks
    // the first cache-line chunk of every ring-buffer DMA transfer (descriptor
    // fetch / packet data / writeback) with Request::IOMMU_PACKET_MARK so the
    // iocache charges the IOMMU round trip once per transfer. Default false.
    // (NTX/DTA host accesses are marked in the DTA engine.)
    dmaPort.iommuPerPacketMark = p.iommu_rt_per_packet;
    // Per-packet IOMMU granularity (0 = per transfer; >0 = once per N bytes).
    dmaPort.iommuGranularityBytes = p.iommu_rt_granularity_bytes;

    // PRI pre-queued read timeout, ns -> ticks (0 = disabled)
    priTimeout = p.pri_timeout * 1000;
    if (priTimeout > 0) {
        printf("IGbE: PRI pre-queued read timeout enabled: %lu ns\n",
               (unsigned long)p.pri_timeout);
    }

    if (p.is_dpdk_setup_step) {
        is_dpdk_setup_step = true;
        printf("This is DPDK setup step!!! So RDT, TDT will act as normal DPDK\n");
    } else {
        is_dpdk_setup_step = false;
        printf("This is not DPDK setup step!!! So RDT, TDT will act as M2func\n");
    }

    // NTX DTA job-submit address layout, computed before m2funcPort is created
    // below (M2funcPort::setAddrRange reads it). numQueues<=4: the layout of the
    // E1000_RXDTA/TXDTA macros; numQueues>4: the uniform 16-queue layout (must
    // match the DPDK NTX_UNIFORM_16Q #define and the gem5 dta_rx/tx_job_addr config).
    dtaStride = igbreg::DTA_RANGE_SIZE; // 640
    if (numQueues > 4) {
        dtaRxBaseOff = 0x10000;
        dtaTxBaseOff = 0x14000;
    } else {
        dtaRxBaseOff = igbreg::REG_RXDTA; // 0x028C0
        dtaTxBaseOff = igbreg::REG_TXDTA; // 0x038C0
    }

    if (enableDTA) {
        m2funcPort = new M2funcPort(name() + ".m2funcPort", this, p.cxl_mem_delay, numQueues, p.is_dpdk_setup_step);
    }
    if (nicPushRxEnable) {
        if (!enableDTA) {
            panic("nic_push_rx_enable requires enable_dta=True\n");
        }
        rxPushPort = new RxPushPort(name() + ".rxPushPort", this);
        pushRxRequestorId = sys->getRequestorId(this, "rx_push");
        uint32_t wrCurMaxPerQueueDbg = (numQueues > 0)
            ? (nicPushRxWrCurMax / (uint32_t)numQueues) : nicPushRxWrCurMax;
        if (wrCurMaxPerQueueDbg == 0) wrCurMaxPerQueueDbg = 1;
        printf("IGbE: NIC Push RX enabled. ctrl=0x%lx data=0x%lx range/queue=%lu PRI=%d wrCurMax(NIC-wide)=%u wrCurMax/queue=%u numQueues=%d requestorId=%u\n",
               (unsigned long)dtaPushRxCtrlAddr, (unsigned long)dtaPushRxDataAddr,
               (unsigned long)dtaPushRxRangePerQueue, nicPushRxPRI,
               nicPushRxWrCurMax, wrCurMaxPerQueueDbg, numQueues,
               (unsigned)pushRxRequestorId);
    }
    //multi-queue sanity check
    if (numQueues > MAX_QUEUE_SIZE) {
        panic("Number of queues exceeds maximum allowed\n");
    }

    if (p.use_UDP_dst_port_as_queue_id) {
        useUDPDstPortAsQueueID = true;
        printf("Using UDP destination port as queue ID\n");
    } else {
        useUDPDstPortAsQueueID = false;
        printf("Not using UDP destination port as queue ID\n");
    }

    DPRINTF(EthernetDpdk, "Number of queues: %d\n", numQueues);

    // Set communication type
    if (p.is_m2func) {
        commType = CommunicationType::M2FUNC;
    } else {
        commType = CommunicationType::RING;
    }
    printf("Communication Type: %s\n", commType == CommunicationType::RING ? "RING" : "M2FUNC");
    printf("Enable DTA: %s\n", enableDTA ? "true" : "false");
    printf("Enable blueFlame: %s\n", enableblueFlame ? "true" : "false");
    printf("Enable NicMem: %s, NicMem Latency: %lu\n", nicmemEnable ? "true" : "false", nicmemAccessLatency);
    if (smartNICEnable) {
        printf("Enable SmartNIC: true, HitPercent: %u%%, Latency: %lu, ResponseInterval: %lu\n",
               smartNICHitPercent, smartNICLatency, smartNICResponseInterval);
        if (!useUDPDstPortAsQueueID) {
            panic("SmartNIC mode requires use_UDP_dst_port_as_queue_id to be enabled (MICA workload)\n");
        }
        if (smartNICHitPercent > 100) {
            panic("SmartNIC hit percent must be between 0 and 100\n");
        }
    } else {
        printf("Enable SmartNIC: false\n");
    }

    // Initialize rxDescCacheArray and txDescCacheArray
    // Calculate the number of DMA engines and desc DMA engines and desc_cache_size per queue
    int rxDescCacheSizeperQueue = int(p.rx_desc_cache_size / numQueues);
    int txDescCacheSizeperQueue = int(p.tx_desc_cache_size / numQueues);
    printf("rxDescCacheSizeperQueue: %d, txDescCacheSizeperQueue: %d\n", rxDescCacheSizeperQueue, txDescCacheSizeperQueue);
    if (rxDescCacheSizeperQueue <= 0 || txDescCacheSizeperQueue <= 0) {
        panic("rx_desc_cache_size or tx_desc_cache_size is too small for the number of queues\n");
    }
    int numDMAEnginesperQueue = int(p.num_dma_engines / numQueues);
    int numDescDMAEnginesperQueue = int(p.num_desc_dma_engines / numQueues);
    if (commType == CommunicationType::RING) {
        if (numDMAEnginesperQueue <= 0 || numDescDMAEnginesperQueue <= 0) {
            panic("num_dma_engines or num_desc_dma_engines is too small for the number of queues\n");
        }
        printf("numDMAEnginesperQueue: %d, numDescDMAEnginesperQueue: %d\n", numDMAEnginesperQueue, numDescDMAEnginesperQueue);
    }
    for (int i = 0; i < numQueues; i++) {
        if (commType == CommunicationType::RING) {
            rxDescCacheArray[i] = new RxDescCacheGlobal(this, name()+".RxDescArray"+std::to_string(i), rxDescCacheSizeperQueue, i, numDMAEnginesperQueue, numDescDMAEnginesperQueue);
            txDescCacheArray[i] = new TxDescCacheGlobal(this, name()+".TxDescArray"+std::to_string(i), txDescCacheSizeperQueue, i, numDMAEnginesperQueue, numDescDMAEnginesperQueue,
                nicmemEnable, nicmemAccessLatency);
        } else if (commType == CommunicationType::M2FUNC) {
            // JM. For now, just set m2funcFifo size to 2. Maybe 1 is enough.
            rxM2funcContextArray[i] = new RxM2funcContext(this, name()+".RxM2funcContextArray"+std::to_string(i), 2, i, enableDTA, p.cxl_req_buf_size, p.enable_flit_packing);
            txM2funcContextArray[i] = new TxM2funcContext(this, name()+".TxM2funcContextArray"+std::to_string(i), 2, i, enableDTA, p.enable_flit_packing);
            if (!rxM2funcContextArray[i] || !txM2funcContextArray[i]) {
                panic("Failed to initialize RxM2funcContext or TxM2funcContext for queue %d\n", i);
            } else {
                printf("Successfully initialized RxM2funcContext and TxM2funcContext for queue %d with rxM2funcContextArray[%d]: %p, txM2funcContextArray[%d]: %p\n", i, i, rxM2funcContextArray[i], i, txM2funcContextArray[i]);
            }
        } else {
            panic("Invalid communication type\n");
        }
    }

    lastInterrupt = 0;
    lastRxM2funcPacketComeTick = 0;
    lastRxDMAStartTick = 0;
    prevRSSQueue = 0;
    candidateTxQueue = 0;
    successTxQueueSend = false; // set to true when the candidateTxQueue's packet is successfully sent to the txFifo
    // and when it is true, the candidateTxQueue can be incremented to the next queue
    // and when it is false, the candidateTxQueue will be the same queue in the next tick

    // Initialize rxPacketArray & txPacketArray
    for (int i = 0; i < MAX_QUEUE_SIZE; i++) {
        rxPacketArray[i] = nullptr;
        txPacketArray[i] = nullptr;
        txNumEthernetPacketSent[i] = 0;
    }

    // Initialize pktOffsetArray
    for (int i = 0; i < MAX_QUEUE_SIZE; i++) {
        pktOffsetArray[i] = 0;
    }

    // Initialize rxDmaPacketArray
    for (int i = 0; i < MAX_QUEUE_SIZE; i++) {
        rxDmaPacketArray[i] = false;
    }

    // Initialized internal registers per Intel documentation
    // All registers intialized to 0 by per register constructor
    regs.ctrl.fd(1);
    regs.ctrl.lrst(1);
    regs.ctrl.speed(2);
    regs.ctrl.frcspd(1);
    regs.sts.speed(3); // Say we're 1000Mbps
    regs.sts.fd(1); // full duplex
    regs.sts.lu(1); // link up
    regs.eecd.fwe(1);
    regs.eecd.ee_type(1);
    regs.imr = 0;
    regs.iam = 0;
    // initialize rxdctl for the number of queues
    for (int i = 0; i < numQueues; i++) {
        regs.rxdctl_array[i].gran(1);
        regs.rxdctl_array[i].wthresh(1);
    }
    regs.fcrth(1);
    for (int i = 0; i < numQueues; i++) {
        regs.tdwba_array[i] = 0;
    }
    regs.rlpml = 0;
    regs.sw_fw_sync = 0;

    regs.pba.rxa(0x30);
    regs.pba.txa(0x10);

    //Initiailize mrqc.en as 1 to enable RSS
    regs.mrqc.en(1);

    //initialize reta_array for the number of queues
    // make random number in the range of 0 to numQueues-1 & set it to reta_array
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> dis(0, numQueues-1);
    for (int i = 0; i < RETA_SIZE; i++) {
        regs.reta_array[i] = dis(gen);
    }
    eeOpBits            = 0;
    eeAddrBits          = 0;
    eeDataBits          = 0;
    eeOpcode            = 0;

    // clear all 64 16 bit words of the eeprom
    memset(&flash, 0, EEPROM_SIZE*2);

    // Set the MAC address
    memcpy(flash, p.hardware_address.bytes(), ETH_ADDR_LEN);
    for (int x = 0; x < ETH_ADDR_LEN/2; x++)
        flash[x] = htobe(flash[x]);

    uint16_t csum = 0;
    for (int x = 0; x < EEPROM_SIZE; x++)
        csum += htobe(flash[x]);


    // Magic happy checksum value
    flash[EEPROM_SIZE-1] = htobe((uint16_t)(EEPROM_CSUM - csum));

    // Store the MAC address as queue ID
    macAddr = p.hardware_address;

    rxFifo.clear();
    txFifo.clear();

    cxlClkPeriod = p.cxl_clk_period;
    if (cxlClkPeriod > 0) {
        printf("IGbE: CXL fast mode enabled, period=%ld ps\n", cxlClkPeriod);
        dmaPortSetCxlSendPeriod(cxlClkPeriod);
    }
}

IGbE::~IGbE()
{
    delete etherInt;
    // Multi-wire NIC: etherIntVec[0] == etherInt (already deleted above);
    // free the extra wire interfaces 1..N-1.
    for (size_t w = 1; w < etherIntVec.size(); w++)
        delete etherIntVec[w];
    if (enableDTA) {
        assert(m2funcPort);
        delete m2funcPort;
    }
}

void
IGbE::init()
{
    if (enableDTA) {
        assert(m2funcPort);
        if (m2funcPort->isConnected()) {
            printf("IGbE: m2funcPort is connected\n");
            m2funcPort->sendRangeChange();
        } else {
            panic("IGbE: m2funcPort is not connected\n");
        }
    }
    PciDevice::init();
}

Port &
IGbE::getPort(const std::string &if_name, PortID idx)
{
    if (if_name == "interface")
        return *etherInt;
    else if (if_name == "extra_interfaces") {
        // Multi-wire NIC: wires 1..N-1. extra_interfaces[idx] == etherIntVec[idx+1].
        assert(numWireInterfaces > 1);
        assert((size_t)(idx + 1) < etherIntVec.size());
        return *etherIntVec[idx + 1];
    }
    else if (if_name == "m2func_port") {
        assert(enableDTA);
        assert(m2funcPort);
        return *m2funcPort;
    }
    else if (if_name == "rx_push_port") {
        assert(nicPushRxEnable);
        assert(rxPushPort);
        return *rxPushPort;
    }
    else
        return EtherDevice::getPort(if_name, idx);
}

Tick
IGbE::writeConfig(PacketPtr pkt)
{
    int offset = pkt->getAddr() & PCI_CONFIG_SIZE;
    if (offset < PCI_DEVICE_SPECIFIC)
        PciDevice::writeConfig(pkt);
    else
        panic("Device specific PCI config space not implemented.\n");

    //
    // Some work may need to be done here based for the pci COMMAND bits.
    //

    return configDelay;
}

// Handy macro for range-testing register access addresses
#define IN_RANGE(val, base, len) (val >= base && val < (base + len))

Tick
IGbE::read(PacketPtr pkt)
{
    int bar;
    Addr daddr;

    if (!getBAR(pkt->getAddr(), bar, daddr))
        panic("Invalid PCI memory access to unmapped memory.\n");

    // Only Memory register BAR is allowed
    assert(bar == 0);

    DPRINTF(Ethernet, "Read device register addr : %#X daddr: %#X with size: %d\n", pkt->getAddr(), daddr, pkt->getSize());

    //
    // Handle read of register here
    //


    switch (daddr) {
      case REG_CTRL:
        pkt->setLE<uint32_t>(regs.ctrl());
        break;
      case REG_STATUS:
        pkt->setLE<uint32_t>(regs.sts());
        break;
      case REG_EECD:
        pkt->setLE<uint32_t>(regs.eecd());
        break;
      case REG_EERD:
        pkt->setLE<uint32_t>(regs.eerd());
        break;
      case REG_CTRL_EXT:
        pkt->setLE<uint32_t>(regs.ctrl_ext());
        break;
      case REG_MDIC:
        pkt->setLE<uint32_t>(regs.mdic());
        break;
      case REG_ICR:
        DPRINTF(Ethernet, "Reading ICR. ICR=%#x IMR=%#x IAM=%#x IAME=%d\n",
                regs.icr(), regs.imr, regs.iam, regs.ctrl_ext.iame());
        pkt->setLE<uint32_t>(regs.icr());
        if (regs.icr.int_assert() || regs.imr == 0) {
            regs.icr = regs.icr() & ~mask(30);
            DPRINTF(Ethernet, "Cleared ICR. ICR=%#x\n", regs.icr());
        }
        if (regs.ctrl_ext.iame() && regs.icr.int_assert())
            regs.imr &= ~regs.iam;
        chkInterrupt();
        break;
      case REG_EICR:
        // This is only useful for MSI, but the driver reads it every time
        // Just don't do anything
        pkt->setLE<uint32_t>(0);
        break;
      case REG_ITR:
        pkt->setLE<uint32_t>(regs.itr());
        break;
      case REG_RCTL:
        pkt->setLE<uint32_t>(regs.rctl());
        break;
      case REG_FCTTV:
        pkt->setLE<uint32_t>(regs.fcttv());
        break;
      case REG_TCTL:
        pkt->setLE<uint32_t>(regs.tctl());
        break;
      case REG_MRQC:
        pkt->setLE<uint32_t>(regs.mrqc());
        printf("Device Reg Read MRQC: %#x\n", regs.mrqc());
        break;
      case REG_PBA:
        pkt->setLE<uint32_t>(regs.pba());
        break;
      case REG_WUC:
      case REG_WUFC:
      case REG_WUS:
      case REG_LEDCTL:
        pkt->setLE<uint32_t>(0); // We don't care, so just return 0
        break;
      case REG_FCRTL:
        pkt->setLE<uint32_t>(regs.fcrtl());
        break;
      case REG_FCRTH:
        pkt->setLE<uint32_t>(regs.fcrth());
        break;
      case REG_RDTR:
        pkt->setLE<uint32_t>(regs.rdtr());
        if (regs.rdtr.fpd()) {
            if (commType == CommunicationType::RING) {
                for (int i = 0; i < numQueues; i++) {
                    rxDescCacheArray[i]->writebackGlobal(0);
                }
            }
            DPRINTF(EthernetIntr,
                    "Posting interrupt because of RDTR.FPD write\n");
            postInterrupt(IT_RXT);
            regs.rdtr.fpd(0);
        }
        break;
      case REG_RADV:
        pkt->setLE<uint32_t>(regs.radv());
        break;
      case REG_TIDV:
        pkt->setLE<uint32_t>(regs.tidv());
        break;
      case REG_TADV:
        pkt->setLE<uint32_t>(regs.tadv());
        break;
      case REG_RXCSUM:
        pkt->setLE<uint32_t>(regs.rxcsum());
        break;
      case REG_RLPML:
        pkt->setLE<uint32_t>(regs.rlpml);
        break;
      case REG_RFCTL:
        pkt->setLE<uint32_t>(regs.rfctl());
        break;
      case REG_MANC:
        pkt->setLE<uint32_t>(regs.manc());
        break;
      case REG_SWSM:
        pkt->setLE<uint32_t>(regs.swsm());
        regs.swsm.smbi(1);
        break;
      case REG_FWSM:
        pkt->setLE<uint32_t>(regs.fwsm());
        break;
      case REG_SWFWSYNC:
        pkt->setLE<uint32_t>(regs.sw_fw_sync);
        break;
      case REG_IMS:
        pkt->setLE<uint32_t>(regs.imr);
        break;
      default: {
        int queueid = -1;
        int retaIndex = -1;
        int rssrkIndex = -1;
        if (isRegisterAddress<E1000_RDBAL>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.rdba_array[queueid].rdbal());
            uint32_t rdbal = regs.rdba_array[queueid].rdbal();
            DPRINTF(EthernetDpdk, "Read RDBAL[%d]: %#x\n", queueid, rdbal);
        } else if (isRegisterAddress<E1000_RDBAH>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.rdba_array[queueid].rdbah());
            uint32_t rdbah = regs.rdba_array[queueid].rdbah();
            DPRINTF(EthernetDpdk, "Read RDBAH[%d]: %#x\n", queueid, rdbah);
        } else if (isRegisterAddress<E1000_RDLEN>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.rdlen_array[queueid]());
            uint32_t rdlen = regs.rdlen_array[queueid]();
            DPRINTF(EthernetDpdk, "Read RDLEN[%d]: %#x\n", queueid, rdlen);
        } else if (isRegisterAddress<E1000_SRRCTL>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.srrctl_array[queueid]());
        } else if (isRegisterAddress<E1000_RDH>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.rdh_array[queueid]());
            uint32_t rdh = regs.rdh_array[queueid]();
            DPRINTF(EthernetDpdk, "Read RDH[%d]: %d\n", queueid, rdh);
        } else if (isRegisterAddress<E1000_RDT>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.rdt_array[queueid]());
            uint32_t rdt = regs.rdt_array[queueid]();
            DPRINTF(EthernetDpdk, "Read RDT[%d]: %d\n", queueid, rdt);
        } else if (isRegisterAddress<E1000_RXM2FUNC>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            if (commType == CommunicationType::M2FUNC) {
                DPRINTF(EthernetDpdk, "RXM2func[%d] Read Comming from host to RXM2FUNC with length: %d\n", queueid, pkt->getSize());
                if (enableDTA) {
                    panic("If DTA is enabled, RXM2func RD request cannot be come over here!\n");
                } else {
                    rxM2funcContextArray[queueid]->readM2funcPacket(pkt);
                }
            } else {
                panic("Invalid communication type with - RXM2FUNC read!!!\n");
            }
        } else if (isRegisterAddress<E1000_RXDCTL>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.rxdctl_array[queueid]());
        } else if (isRegisterAddress<E1000_TDBAL>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.tdba_array[queueid].tdbal());
            uint32_t tdbal = regs.tdba_array[queueid].tdbal();
            DPRINTF(EthernetDpdk, "Read TDBAL[%d]: %#x\n", queueid, tdbal);
        } else if (isRegisterAddress<E1000_TDBAH>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.tdba_array[queueid].tdbah());
            uint32_t tdbah = regs.tdba_array[queueid].tdbah();
            DPRINTF(EthernetDpdk, "Read TDBAH[%d]: %#x\n", queueid, tdbah);
        } else if (isRegisterAddress<E1000_TDLEN>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.tdlen_array[queueid]());
            uint32_t tdlen = regs.tdlen_array[queueid]();
            DPRINTF(EthernetDpdk, "Read TDLEN[%d]: %#x\n", queueid, tdlen);
        } else if (isRegisterAddress<E1000_TDH>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.tdh_array[queueid]());
            uint32_t tdh = regs.tdh_array[queueid]();
            DPRINTF(EthernetDpdk, "Read TDH[%d]: %d\n", queueid, tdh);
        } else if (isRegisterAddress<E1000_TXDCA_CTL>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.txdca_ctl_array[queueid]());
        } else if (isRegisterAddress<E1000_TDT>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.tdt_array[queueid]());
            uint32_t tdt = regs.tdt_array[queueid]();
            DPRINTF(EthernetDpdk, "Read TDT[%d]: %d\n", queueid, tdt);
        } else if (isRegisterAddress<E1000_TXM2FUNC>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            if (commType == CommunicationType::M2FUNC) {
                if (enableDTA) {
                    panic("If DTA is enabled, TXM2func RD request cannot be come over here!\n");
                } else {
                    DPRINTF(EthernetDpdk, "TXM2func[%d] Read Comming from host to TXM2FUNC with length: %d\n", queueid, pkt->getSize());
                    // Set bitmask as response
                    txM2funcContextArray[queueid]->readBitmask(pkt);
                }
            } else {
                panic("Invalid communication type with - TXM2FUNC read!!!\n");
            }
        } else if (isRegisterAddress<E1000_TXDCTL>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.txdctl_array[queueid]());
        } else if (isRegisterAddress<E1000_TDWBAL>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.tdwba_array[queueid] & mask(32));
        } else if (isRegisterAddress<E1000_TDWBAH>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            pkt->setLE<uint32_t>(regs.tdwba_array[queueid] >> 32);
        } else if (isRETAAddress(daddr, retaIndex)) {
            assert(retaIndex < (RETA_SIZE / 4));
            union e1000_reta {
                uint32_t dword;
                uint8_t byte[4];
            } reta;
            for (int i = 0; i < 4; i++) {
                reta.byte[i] = regs.reta_array[retaIndex * 4 + i];
            }
            pkt->setLE<uint32_t>(reta.dword);
        } else if (isRSSRKAddress(daddr, rssrkIndex)) {
            assert(rssrkIndex < 10);
            union e1000_rssrk {
                uint32_t dword;
                uint8_t byte[4];
            } rssrk;
            for (int i = 0; i < 4; i++) {
                rssrk.byte[i] = regs.rssrk[rssrkIndex * 4 + i];
            }
            pkt->setLE<uint32_t>(rssrk.dword);
        } else if (!IN_RANGE(daddr, REG_VFTA, VLAN_FILTER_TABLE_SIZE*4) &&
            !IN_RANGE(daddr, REG_RAL, RCV_ADDRESS_TABLE_SIZE*8) &&
            !IN_RANGE(daddr, REG_MTA, MULTICAST_TABLE_SIZE*4) &&
            !IN_RANGE(daddr, REG_CRCERRS, STATS_REGS_SIZE))
            panic("Read request to unknown register number: %#x, size: %d\n", daddr, pkt->getSize());
        else
            pkt->setLE<uint32_t>(0);
      }
    };

    pkt->makeAtomicResponse();
    return pioDelay;
}

Tick
IGbE::write(PacketPtr pkt)
{
    int bar;
    Addr daddr;

    if (!getBAR(pkt->getAddr(), bar, daddr))
        panic("Invalid PCI memory access to unmapped memory.\n");

    // Only Memory register BAR is allowed
    assert(bar == 0);

    //
    // Handle write of register here
    //
    uint32_t val = 0;
    if (pkt->getSize() == sizeof(uint32_t)) {
        val = pkt->getLE<uint32_t>();
    }

    Regs::RCTL oldrctl;
    Regs::TCTL oldtctl;

    switch (daddr) {
      case REG_CTRL:
        printf("Device Reg Write CTRL: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.ctrl = val;
        if (regs.ctrl.tfce())
            warn("TX Flow control enabled, should implement\n");
        if (regs.ctrl.rfce())
            warn("RX Flow control enabled, should implement\n");
        break;
      case REG_CTRL_EXT:
        printf("Device Reg Write CTRL_EXT: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.ctrl_ext = val;
        break;
      case REG_STATUS:
        printf("Device Reg Write STATUS: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.sts = val;
        break;
      case REG_EECD:
        int oldClk;
        oldClk = regs.eecd.sk();
        printf("Device Reg Write EECD: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.eecd = val;
        // See if this is a eeprom access and emulate accordingly
        if (!oldClk && regs.eecd.sk()) {
            if (eeOpBits < 8) {
                eeOpcode = eeOpcode << 1 | regs.eecd.din();
                eeOpBits++;
            } else if (eeAddrBits < 8 && eeOpcode == EEPROM_READ_OPCODE_SPI) {
                eeAddr = eeAddr << 1 | regs.eecd.din();
                eeAddrBits++;
            } else if (eeDataBits < 16 && eeOpcode == EEPROM_READ_OPCODE_SPI) {
                assert(eeAddr>>1 < EEPROM_SIZE);
                DPRINTF(EthernetEEPROM, "EEPROM bit read: %d word: %#X\n",
                        flash[eeAddr>>1] >> eeDataBits & 0x1,
                        flash[eeAddr>>1]);
                regs.eecd.dout((flash[eeAddr>>1] >> (15-eeDataBits)) & 0x1);
                eeDataBits++;
            } else if (eeDataBits < 8 && eeOpcode == EEPROM_RDSR_OPCODE_SPI) {
                regs.eecd.dout(0);
                eeDataBits++;
            } else
                panic("What's going on with eeprom interface? opcode:"
                      " %#x:%d addr: %#x:%d, data: %d\n", (uint32_t)eeOpcode,
                      (uint32_t)eeOpBits, (uint32_t)eeAddr,
                      (uint32_t)eeAddrBits, (uint32_t)eeDataBits);

            // Reset everything for the next command
            if ((eeDataBits == 16 && eeOpcode == EEPROM_READ_OPCODE_SPI) ||
                (eeDataBits == 8 && eeOpcode == EEPROM_RDSR_OPCODE_SPI)) {
                eeOpBits = 0;
                eeAddrBits = 0;
                eeDataBits = 0;
                eeOpcode = 0;
                eeAddr = 0;
            }

            DPRINTF(EthernetEEPROM, "EEPROM: opcode: %#X:%d addr: %#X:%d\n",
                    (uint32_t)eeOpcode, (uint32_t) eeOpBits,
                    (uint32_t)eeAddr>>1, (uint32_t)eeAddrBits);
            if (eeOpBits == 8 && !(eeOpcode == EEPROM_READ_OPCODE_SPI ||
                                   eeOpcode == EEPROM_RDSR_OPCODE_SPI ))
                panic("Unknown eeprom opcode: %#X:%d\n", (uint32_t)eeOpcode,
                      (uint32_t)eeOpBits);


        }
        // If driver requests eeprom access, immediately give it to it
        regs.eecd.ee_gnt(regs.eecd.ee_req());
        break;
      case REG_EERD:
        printf("Device Reg Write EERD: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.eerd = val;
        if (regs.eerd.start()) {
            regs.eerd.done(1);
            assert(regs.eerd.addr() < EEPROM_SIZE);
            regs.eerd.data(flash[regs.eerd.addr()]);
            regs.eerd.start(0);
            DPRINTF(EthernetEEPROM, "EEPROM: read addr: %#X data %#x\n",
                    regs.eerd.addr(), regs.eerd.data());
        }
        break;
      case REG_MDIC:
        printf("Device Reg Write MDIC: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.mdic = val;
        if (regs.mdic.i())
            panic("No support for interrupt on mdic complete\n");
        if (regs.mdic.phyadd() != 1)
            panic("No support for reading anything but phy\n");
        DPRINTF(Ethernet, "%s phy address %x\n",
                regs.mdic.op() == 1 ? "Writing" : "Reading",
                regs.mdic.regadd());
        switch (regs.mdic.regadd()) {
          case PHY_PSTATUS:
            regs.mdic.data(0x796D); // link up
            break;
          case PHY_PID:
            regs.mdic.data(params().phy_pid);
            break;
          case PHY_EPID:
            regs.mdic.data(params().phy_epid);
            break;
          case PHY_GSTATUS:
            regs.mdic.data(0x7C00);
            break;
          case PHY_EPSTATUS:
            regs.mdic.data(0x3000);
            break;
          case PHY_AGC:
            regs.mdic.data(0x180); // some random length
            break;
          default:
            regs.mdic.data(0);
        }
        regs.mdic.r(1);
        break;
      case REG_ICR:
        DPRINTF(Ethernet, "Writing ICR. ICR=%#x IMR=%#x IAM=%#x IAME=%d\n",
                regs.icr(), regs.imr, regs.iam, regs.ctrl_ext.iame());
        printf("Device Reg Write ICR: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        if (regs.ctrl_ext.iame())
            regs.imr &= ~regs.iam;
        regs.icr = ~bits(val,30,0) & regs.icr();
        chkInterrupt();
        break;
      case REG_ITR:
        printf("Device Reg Write ITR: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.itr = val;
        break;
      case REG_ICS:
        DPRINTF(EthernetIntr, "Posting interrupt because of ICS write\n");
        printf("Device Reg Write ICS: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        postInterrupt((IntTypes)val);
        break;
      case REG_IMS:
        printf("Device Reg Write IMS: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.imr |= val;
        chkInterrupt();
        break;
      case REG_IMC:
        printf("Device Reg Write IMC: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.imr &= ~val;
        chkInterrupt();
        break;
      case REG_IAM:
        printf("Device Reg Write IAM: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.iam = val;
        break;
      case REG_RCTL:
        printf("Device Reg Write RCTL: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        oldrctl = regs.rctl;
        regs.rctl = val;
        if (regs.rctl.rst()) {
            if (commType == CommunicationType::RING) {
                for (int i = 0; i < numQueues; i++) {
                    rxDescCacheArray[i]->reset();
                }
            }
            DPRINTF(EthernetSM, "RXS: Got RESET!\n");
            rxFifo.clear();
            regs.rctl.rst(0);
        }
        if (regs.rctl.en())
            rxTick = true;
        restartClock();
        break;
      case REG_FCTTV:
        printf("Device Reg Write FCTTV: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.fcttv = val;
        break;
      case REG_TCTL:
        printf("Device Reg Write TCTL: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.tctl = val;
        oldtctl = regs.tctl;
        regs.tctl = val;
        if (regs.tctl.en())
            txTick = true;
        restartClock();
        if (regs.tctl.en() && !oldtctl.en()) {
            for (int i = 0; i < numQueues; i++) {
                if (commType == CommunicationType::RING)
                    txDescCacheArray[i]->reset();
            }
        }
        break;
      case REG_MRQC:
        printf("Device Reg Write MRQC: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.mrqc = val;
        printf("Device Reg Write MRQC: %#x. Enable: %d\n", regs.mrqc(), regs.mrqc.en());
        if (regs.mrqc.en() == 0) {
            printf("RSS disabled, but we enforce it\n");
            regs.mrqc.en(1);
        }
        break;
      case REG_PBA:
        printf("Device Reg Write PBA: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.pba.rxa(val);
        regs.pba.txa(64 - regs.pba.rxa());
        break;
      case REG_WUC:
      case REG_WUFC:
      case REG_WUS:
      case REG_LEDCTL:
      case REG_FCAL:
      case REG_FCAH:
      case REG_FCT:
      case REG_VET:
      case REG_AIFS:
      case REG_TIPG:
        ; // We don't care, so don't store anything
        break;
      case REG_IVAR0:
        warn("Writing to IVAR0, ignoring...\n");
        break;
      case REG_FCRTL:
        printf("Device Reg Write FCRTL: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.fcrtl = val;
        break;
      case REG_FCRTH:
        printf("Device Reg Write FCRTH: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.fcrth = val;
        break;
      case REG_RDTR:
        printf("Device Reg Write RDTR: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.rdtr = val;
        break;
      case REG_RADV:
        printf("Device Reg Write RADV: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.radv = val;
        break;
      case REG_TIDV:
        printf("Device Reg Write TIDV: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.tidv = val;
        break;
      case REG_TADV:
        printf("Device Reg Write TADV: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.tadv = val;
        break;
      case REG_RXCSUM:
        printf("Device Reg Write RXCSUM: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.rxcsum = val;
        break;
      case REG_RLPML:
        printf("Device Reg Write RLPML: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.rlpml = val;
        break;
      case REG_RFCTL:
        printf("Device Reg Write RFCTL: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.rfctl = val;
        if (regs.rfctl.exsten())
            panic("Extended RX descriptors not implemented\n");
        break;
      case REG_MANC:
        printf("Device Reg Write MANC: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.manc = val;
        break;
      case REG_SWSM:
        printf("Device Reg Write SWSM: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.swsm = val;
        if (regs.fwsm.eep_fw_semaphore())
            regs.swsm.swesmbi(0);
        break;
      case REG_SWFWSYNC:
        printf("Device Reg Write SWFWSYNC: %u, pkt addr: %lx pkt size: %lu\n", val, pkt->getAddr(), pkt->getSize());
        regs.sw_fw_sync = val;
        break;
      default: {
        int queueid = -1;
        int retaIndex = -1;
        int rssrkIndex = -1;
        if (isRegisterAddress<E1000_RDBAL>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.rdba_array[queueid].rdbal(val & ~mask(4));
            if (commType == CommunicationType::RING) 
                rxDescCacheArray[queueid]->areaChanged();
            uint32_t rdbal = regs.rdba_array[queueid].rdbal();
            printf("Write RDBAL[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, rdbal, pkt->getAddr(), pkt->getSize());
            DPRINTF(EthernetDpdk, "Write RDBAL[%d]: %#x\n", queueid, rdbal);
        } else if (isRegisterAddress<E1000_RDBAH>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.rdba_array[queueid].rdbah(val);
            if (commType == CommunicationType::RING) 
                rxDescCacheArray[queueid]->areaChanged();
            uint32_t rdbah = regs.rdba_array[queueid].rdbah();
            printf("Write RDBAH[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, rdbah, pkt->getAddr(), pkt->getSize());
            DPRINTF(EthernetDpdk, "Write RDBAH[%d]: %#x\n", queueid, rdbah);
        } else if (isRegisterAddress<E1000_RDLEN>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.rdlen_array[queueid] = val & ~mask(7);
            if (commType == CommunicationType::RING) 
                rxDescCacheArray[queueid]->areaChanged();
            uint32_t rdlen = regs.rdlen_array[queueid]();
            printf("Write RDLEN[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, rdlen, pkt->getAddr(), pkt->getSize());
            DPRINTF(EthernetDpdk, "Write RDLEN[%d]: %#x\n", queueid, rdlen);
        } else if (isRegisterAddress<E1000_SRRCTL>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.srrctl_array[queueid] = val;
            printf("Write SRRCTL[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, regs.srrctl_array[queueid](), pkt->getAddr(), pkt->getSize());
        } else if (isRegisterAddress<E1000_RDH>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.rdh_array[queueid] = val;
            if (commType == CommunicationType::RING)
                rxDescCacheArray[queueid]->areaChanged();
            printf("Write RDH[%d]: %d, pkt addr: %lx pkt size: %lu\n", queueid, regs.rdh_array[queueid](), pkt->getAddr(), pkt->getSize());
            DPRINTF(EthernetDpdk, "Write RDH[%d]: %d\n", queueid, regs.rdh_array[queueid]());
        } else if (isRegisterAddress<E1000_RDT>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.rdt_array[queueid] = val;
            DPRINTF(EthernetDpdk, "RXS: RDT Updated.\n");
            DPRINTF(EthernetDpdk, "Write RDT[%d]: %d\n", queueid, regs.rdt_array[queueid]());
            Tick headerDelay = pkt->headerDelay;
            Tick payloadDelay = pkt->payloadDelay;
            etherDeviceStats.rxTailWriteBytes += pkt->getSize();
            if (commType == CommunicationType::RING) {
                if (drainState() == DrainState::Running) {
                    DPRINTF(EthernetDpdk, "RXS: RDT Fetching Descriptors! in queue %d\n",
                            queueid);
                    rxDescCacheArray[queueid]->fetchDescriptorsGlobal();
                } else {
                    printf("RXS: RDT NOT Fetching Desc b/c draining! in queue %d\n", queueid);
                }
            }
        } else if (isRegisterAddress<E1000_RXM2FUNC>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            printf("RXM2func[%d] Write Comming from host to RXM2FUNC with length: %d\n", queueid, pkt->getSize());
            if (commType == CommunicationType::M2FUNC) {
                DPRINTF(EthernetDpdk, "RXM2func[%d] Write Comming from host to RXM2FUNC with length: %d But we ignore it\n", queueid, pkt->getSize());
            } else {
                panic("Invalid communication type with - RXM2FUNC write!!!\n");
            }
        } else if (isRxDtaAddr(daddr, queueid)) {
          printf("RXDTA[%d]: RX Write comming from host!! with length: %d This can be captured as PIO if in atomic, checkpoint mode\n", queueid, pkt->getSize());
        } else if (isRegisterAddress<E1000_RXDCTL>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.rxdctl_array[queueid] = val;
            printf("Write RXDCTL[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, regs.rxdctl_array[queueid](), pkt->getAddr(), pkt->getSize());
        } else if (isRegisterAddress<E1000_TDBAL>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.tdba_array[queueid].tdbal(val & ~mask(4));
            if (commType == CommunicationType::RING)
                txDescCacheArray[queueid]->areaChanged();
            DPRINTF(EthernetDpdk, "Write TDBAL[%d]: %#x\n", queueid, regs.tdba_array[queueid].tdbal());
            printf("Write TDBAL[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, regs.tdba_array[queueid].tdbal(), pkt->getAddr(), pkt->getSize());
        } else if (isRegisterAddress<E1000_TDBAH>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.tdba_array[queueid].tdbah(val);
            if (commType == CommunicationType::RING)
                txDescCacheArray[queueid]->areaChanged();
            DPRINTF(EthernetDpdk, "Write TDBAH[%d]: %#x\n", queueid, regs.tdba_array[queueid].tdbah());
            printf("Write TDBAH[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, regs.tdba_array[queueid].tdbah(), pkt->getAddr(), pkt->getSize());
        } else if (isRegisterAddress<E1000_TDLEN>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.tdlen_array[queueid] = val & ~mask(7);
            if (commType == CommunicationType::RING)
                txDescCacheArray[queueid]->areaChanged();
            DPRINTF(EthernetDpdk, "Write TDLEN[%d]: %#x\n", queueid, regs.tdlen_array[queueid]());
            printf("Write TDLEN[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, regs.tdlen_array[queueid](), pkt->getAddr(), pkt->getSize());
        } else if (isRegisterAddress<E1000_TDH>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.tdh_array[queueid] = val;
            if (commType == CommunicationType::RING)
                txDescCacheArray[queueid]->areaChanged();
            DPRINTF(EthernetDpdk, "Write TDH[%d]: %d\n", queueid, regs.tdh_array[queueid]());
            printf("Write TDH[%d]: %d, pkt addr: %lx pkt size: %lu\n", queueid, regs.tdh_array[queueid](), pkt->getAddr(), pkt->getSize());
        } else if (isRegisterAddress<E1000_TXDCA_CTL>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.txdca_ctl_array[queueid] = val;
            if (regs.txdca_ctl_array[queueid].enabled())
                panic("No support for DCA\n");
            printf("Write TXDCA_CTL[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, regs.txdca_ctl_array[queueid](), pkt->getAddr(), pkt->getSize());
        } else if (isRegisterAddress<E1000_TDT>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.tdt_array[queueid] = val;
            Tick headerDelay = pkt->headerDelay;
            Tick payloadDelay = pkt->payloadDelay;
            DPRINTF(EthernetDpdk, "TXS: TX Tail pointer updated in queue %d\n", queueid);
            DPRINTF(EthernetDpdk, "Write TDT[%d]: %d, headerDelay: %d, payloadDelay: %d\n", queueid, regs.tdt_array[queueid](),
                   headerDelay, payloadDelay);
            etherDeviceStats.txTailWriteBytes += pkt->getSize();
            if (commType == CommunicationType::RING) {
                if (drainState() == DrainState::Running) {
                    if (!enableblueFlame) {
                        DPRINTF(EthernetDpdk, "TXS: TDT Fetching Descriptors! in queue %d\n", queueid);  
                        txDescCacheArray[queueid]->fetchDescriptorsGlobal();
                    } 
                } else {
                    printf("TXS: TDT NOT Fetching Desc b/c draining! in queue %d\n", queueid);
                }
            }
        // BlueFlame uses the E1000_TXDTA macro layout (at most 4 queues); to use it
        // with more queues, port these to dtaTxBaseOff/dtaStride (as isTxDtaAddr).
        } else if (enableblueFlame && isBFRegisterRange(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            DPRINTF(EthernetDpdk, "TXDTA BF Write Comming from host to TXDTA with length: %d\n", pkt->getSize());
            
            // BFRegister even & odd offset handling
            Addr bfBufferSize = 256; // 256 bytes for each buffer
            Addr bfEvenAddr = E1000_TXDTA(queueid);
            Addr bfOddAddr = E1000_TXDTA(queueid) + bfBufferSize; // BF odd offset is 256 bytes from even offset
            // Check this packet is within even buffer or odd buffer
            bool isEvenBuffer = false;
            if (daddr >= bfEvenAddr && daddr < (bfEvenAddr + bfBufferSize)) {
                isEvenBuffer = true;
            } else if (daddr >= bfOddAddr && daddr < (bfOddAddr + bfBufferSize)) {
                isEvenBuffer = false;
            } else {
                panic("BF TXDTA write address is out of range!!!\n");
            }
            txDescCacheArray[queueid]->blueFlameMMIO(pkt, daddr, (isEvenBuffer? bfEvenAddr : bfOddAddr), isEvenBuffer);
        } else if (isRegisterAddress<E1000_TXM2FUNC>(daddr, queueid, numQueues)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            if (commType == CommunicationType::M2FUNC) {
                if (enableDTA) {
                    printf("TXM2func[%d]: TX Write comming from host!! to addr: %lx with length: %d But we ignore it\n", queueid, pkt->getAddr(), pkt->getSize());
                } else {
                    DPRINTF(EthernetDpdk, "TXM2func[%d]: TX Write comming from host!! with length: %d\n", queueid, pkt->getSize());
                    
                    txM2funcContextArray[queueid]->writeM2funcPacket(pkt);

                    enableSmTx();
                    checkDrain();
                }
            } else {
                panic("Invalid communication type with - TXM2FUNC write!!!\n");
            }
        } 
        else if (!enableblueFlame && isTxDtaAddr(daddr, queueid)) {
            printf("TXDTA[%d]: TX Write comming from host!! with length: %d This can be captured as PIO if in atomic, checkpoint mode\n", queueid, pkt->getSize());
        } else if (isRegisterAddress<E1000_TXDCTL>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.txdctl_array[queueid] = val;
            printf("Write TXDCTL[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, regs.txdctl_array[queueid](), pkt->getAddr(), pkt->getSize());
        } else if (isRegisterAddress<E1000_TDWBAL>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.tdwba_array[queueid] &= ~mask(32);
            regs.tdwba_array[queueid] |= val;
            printf("Write TDWBAL[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, regs.tdwba_array[queueid] & ~mask(1), pkt->getAddr(), pkt->getSize());
            if (commType == CommunicationType::RING && !enableblueFlame) {
                txDescCacheArray[queueid]->completionWriteback(regs.tdwba_array[queueid] & ~mask(1),
                                                            regs.tdwba_array[queueid] & mask(1));
            }
        } else if (isRegisterAddress<E1000_TDWBAH>(daddr, queueid, numQueues) && pkt->getSize() == sizeof(uint32_t)) {
            assert(queueid < numQueues);
            assert(queueid >= 0);
            regs.tdwba_array[queueid] &= mask(32);
            regs.tdwba_array[queueid] |= (uint64_t)val << 32;
            printf("Write TDWBAH[%d]: %#x, pkt addr: %lx pkt size: %lu\n", queueid, regs.tdwba_array[queueid] & ~mask(1), pkt->getAddr(), pkt->getSize());
            if (commType == CommunicationType::RING && !enableblueFlame) {
                txDescCacheArray[queueid]->completionWriteback(regs.tdwba_array[queueid] & ~mask(1),
                                                            regs.tdwba_array[queueid] & mask(1));
            }
        } else if (isRETAAddress(daddr, retaIndex) && pkt->getSize() == sizeof(uint32_t)) {
            assert(retaIndex < (RETA_SIZE / 4));
            union e1000_reta {
                uint32_t dword;
                uint8_t byte[4];
            } reta;
            reta.dword = val;
            for (int i = 0; i < 4; i++) {
                regs.reta_array[retaIndex * 4 + i] = reta.byte[i];
                DPRINTF(EthernetDpdk, "Write RETA[%d]: %d\n", retaIndex * 4 + i, regs.reta_array[retaIndex * 4 + i]);
                printf("Write RETA[%d]: %d, pkt addr: %lx pkt size: %lu\n", retaIndex * 4 + i, regs.reta_array[retaIndex * 4 + i], pkt->getAddr(), pkt->getSize());
            }
        } else if (isRSSRKAddress(daddr, rssrkIndex) && pkt->getSize() == sizeof(uint32_t)) {
            printf("Not support RSSRK write!!!\n");
        } else if (!IN_RANGE(daddr, REG_VFTA, VLAN_FILTER_TABLE_SIZE*4) &&
            !IN_RANGE(daddr, REG_RAL, RCV_ADDRESS_TABLE_SIZE*8) &&
            !IN_RANGE(daddr, REG_MTA, MULTICAST_TABLE_SIZE*4))
            printf("Write request to unknown register number: %#x\n", daddr);
      }
    };

    pkt->makeAtomicResponse();
    return pioDelay;
}

void
IGbE::postInterrupt(IntTypes t, bool now)
{
    assert(t);

    // Interrupt is already pending
    if (t & regs.icr() && !now)
        return;

    regs.icr = regs.icr() | t;

    Tick itr_interval = sim_clock::as_int::ns * 256 * regs.itr.interval();
    DPRINTF(EthernetIntr,
            "EINT: postInterrupt() curTick(): %d itr: %d interval: %d\n",
            curTick(), regs.itr.interval(), itr_interval);

    if (regs.itr.interval() == 0 || now ||
        lastInterrupt + itr_interval <= curTick()) {
        if (interEvent.scheduled()) {
            deschedule(interEvent);
        }
        cpuPostInt();
    } else {
        Tick int_time = lastInterrupt + itr_interval;
        assert(int_time > 0);
        DPRINTF(EthernetIntr, "EINT: Scheduling timer interrupt for tick %d\n",
                int_time);
        if (!interEvent.scheduled()) {
            schedule(interEvent, int_time);
        }
    }
}

void
IGbE::delayIntEvent()
{
    cpuPostInt();
}


void
IGbE::cpuPostInt()
{
    PciCommandRegister command = letoh(PciDevice::config.command);
    //if interrupt masking bit is set
    if (command.interruptDisable)
       return;

    etherDeviceStats.postedInterrupts++;

    if (!(regs.icr() & regs.imr)) {
        DPRINTF(Ethernet, "Interrupt Masked. Not Posting\n");
        return;
    }

    DPRINTF(Ethernet, "Posting Interrupt\n");


    if (interEvent.scheduled()) {
        deschedule(interEvent);
    }

    //jm - this part would not be used. Because of DPDK PMD. Also, rxt0 is for RX queue 0 receiver timer interrupt. 
    //If want to interrupt for other queues, have to use extended interrupt cause (EICR)
    // So, for now, just check the rdtrEvent and radvEvent of queue 0
    if (commType == CommunicationType::RING) {
        if (rxDescCacheArray[0]->_radvEvent.scheduled()) {
            regs.icr.rxt0(1);
            deschedule(rxDescCacheArray[0]->_radvEvent);
        }
        if (rxDescCacheArray[0]->_rdtrEvent.scheduled()) {
            regs.icr.rxt0(1);
            deschedule(rxDescCacheArray[0]->_rdtrEvent);
        }
    }

    //txdw: TX descriptor write-back interrupt
    for (int i = 0; i < numQueues; i++) {
        if (commType == CommunicationType::RING) {
            if (txDescCacheArray[i]->_tadvEvent.scheduled()) {
                regs.icr.txdw(1);
                deschedule(txDescCacheArray[i]->_tadvEvent);
            }
            if (txDescCacheArray[i]->_tidvEvent.scheduled()) {
                regs.icr.txdw(1);
                deschedule(txDescCacheArray[i]->_tidvEvent);
            }
        }
    }

    regs.icr.int_assert(1);
    DPRINTF(EthernetIntr, "EINT: Posting interrupt to CPU now. Vector %#x\n",
            regs.icr());

    intrPost();

    lastInterrupt = curTick();
}

void
IGbE::cpuClearInt()
{
    if (regs.icr.int_assert()) {
        regs.icr.int_assert(0);
        DPRINTF(EthernetIntr,
                "EINT: Clearing interrupt to CPU now. Vector %#x\n",
                regs.icr());
        intrClear();
    }
}

void
IGbE::chkInterrupt()
{
    DPRINTF(Ethernet, "Checking interrupts icr: %#x imr: %#x\n", regs.icr(),
            regs.imr);
    // Check if we need to clear the cpu interrupt
    if (!(regs.icr() & regs.imr)) {
        DPRINTF(Ethernet, "Mask cleaned all interrupts\n");
        if (interEvent.scheduled())
            deschedule(interEvent);
        if (regs.icr.int_assert())
            cpuClearInt();
    }
    DPRINTF(Ethernet, "ITR = %#X itr.interval = %#X\n",
            regs.itr(), regs.itr.interval());

    if (regs.icr() & regs.imr) {
        if (regs.itr.interval() == 0)  {
            cpuPostInt();
        } else {
            DPRINTF(Ethernet,
                    "Possibly scheduling interrupt because of imr write\n");
            if (!interEvent.scheduled()) {
                Tick t = curTick() +
                    sim_clock::as_int::ns * 256 * regs.itr.interval();
                DPRINTF(Ethernet, "Scheduling for %d\n", t);
                schedule(interEvent, t);
            }
        }
    }
}


///////////////////////////// IGbE::DescCache //////////////////////////////

template<class T>
IGbE::DescCache<T>::DescCache(IGbE *i, const std::string n, bool _isRx, int engineIdx)
    : igbe(i), _name(n), isRx(_isRx), dmaEngineIdx(engineIdx),
      pktPtr(NULL), dmaAddr(0)
{
}

template<class T>
IGbE::DescCache<T>::~DescCache()
{
}

///////////////////////////// IGbE::DescDMAEngine ////////////////////////////
IGbE::DescDMAEngine::DescDMAEngine(void *p, const std::string n, int idx, IGbE *i, bool _isRx,
                      bool _isDescFetchEngine, bool _isDescWbEngine)
    : parent(p), descDMAEngineIdx(idx), igbe(i), _name(n),
      isRx(_isRx), isDescFetchEngine(_isDescFetchEngine),
      isDescWbEngine(_isDescWbEngine),
      descBase(0), descLen(0), numDescDMAing(0), fetchBuf(nullptr), wbBuf(nullptr),
      wbDelayEvent([this]{writebackRegister1(); }, n),
      wbDMAEvent([this]{writebackComplete(); }, n),
      fetchDelayEvent([this]{fetchRegister1(); }, n),
      fetchDMAEvent([this]{fetchComplete(); }, n)
{
    
}
IGbE::DescDMAEngine::~DescDMAEngine()
{

}

void
IGbE::DescDMAEngine::parentsPrinter(std::string printStr)
{
    if (isRx) {
        // use parent's printer
        RxDescCacheGlobal *rxDescCache = static_cast<RxDescCacheGlobal*>(parent);
        rxDescCache->printer(printStr);
    } else {
        // use parent's printer
        TxDescCacheGlobal *txDescCache = static_cast<TxDescCacheGlobal*>(parent);
        txDescCache->printer(printStr);
    }
}

void 
IGbE::DescDMAEngine::writebackRegister(Addr _descBase, Addr _descLen, int numDesc, void *_wbBuf)
{
    assert(descBase == 0);
    assert(descLen == 0);
    assert(numDescDMAing == 0);
    assert(!wbDelayEvent.scheduled());
    assert(!wbDMAEvent.scheduled());

    descBase = _descBase;
    descLen = _descLen;
    wbBuf = _wbBuf;
    numDescDMAing = numDesc;

    std::string printStr = "DMA Engine " + _name + ": Writing back " + std::to_string(numDescDMAing) + " descriptors\n";
    parentsPrinter(printStr);
    
    igbe->schedule(wbDelayEvent, curTick() + igbe->wbDelay);

}

void
IGbE::DescDMAEngine::writebackRegister1()
{
    // If we're draining delay issuing this DMA
    if (igbe->drainState() != DrainState::Running) {
        igbe->schedule(wbDelayEvent, curTick() + igbe->wbDelay);
        return;
    }

    std::string printStr = "Begining DMA of " + std::to_string(numDescDMAing) + " descriptors\n";
    parentsPrinter(printStr);

    assert(numDescDMAing);

    igbe->IdioWrite(descBase,
                    descLen, &wbDMAEvent, (uint8_t*)wbBuf,
                    igbe->wbCompDelay, 0, igbe->adq);
}

void
IGbE::DescDMAEngine::writebackComplete()
{
    // clear the DMA engine
    descBase = 0;
    descLen = 0;
    numDescDMAing = 0;
    wbBuf = nullptr;

    //call wbCompleteGlobal
    if (isRx) {
        RxDescCacheGlobal *rxDescCache = static_cast<RxDescCacheGlobal*>(parent);
        rxDescCache->wbCompleteGlobal(descDMAEngineIdx);
    } else {
        TxDescCacheGlobal *txDescCache = static_cast<TxDescCacheGlobal*>(parent);
        txDescCache->wbCompleteGlobal(descDMAEngineIdx);
    }
}

void
IGbE::DescDMAEngine::fetchRegister(Addr _descBase, Addr _descLen, int numDesc, void *_wbBuf)
{
    assert(descBase == 0);
    assert(descLen == 0);
    assert(numDescDMAing == 0);
    assert(!fetchDelayEvent.scheduled());
    assert(!fetchDMAEvent.scheduled());

    descBase = _descBase;
    descLen = _descLen;
    fetchBuf = _wbBuf;
    numDescDMAing = numDesc;

    std::string printStr = "DMA Engine " + _name + ": Fetching " + std::to_string(numDescDMAing) + " descriptors\n";
    parentsPrinter(printStr);

    igbe->schedule(fetchDelayEvent, curTick() + igbe->fetchDelay);
}

void
IGbE::DescDMAEngine::fetchRegister1()
{
    // If we're draining delay issuing this DMA
    if (igbe->drainState() != DrainState::Running) {
        igbe->schedule(fetchDelayEvent, curTick() + igbe->fetchDelay);
        return;
    }

    std::string printStr = "Fetching descriptors at " + std::to_string(descBase) + ", size: " + std::to_string(descLen) + "\n";
    parentsPrinter(printStr);
    
    assert(numDescDMAing);
    igbe->dmaRead(descBase,
                  descLen, &fetchDMAEvent, (uint8_t*)fetchBuf,
                  igbe->fetchCompDelay);

}

void
IGbE::DescDMAEngine::fetchComplete()
{
    // clear the DMA engine
    descBase = 0;
    descLen = 0;
    numDescDMAing = 0;
    fetchBuf = nullptr;

    //call fetchCompleteGlobal
    if (isRx) {
        RxDescCacheGlobal *rxDescCache = static_cast<RxDescCacheGlobal*>(parent);
        rxDescCache->fetchCompleteGlobal(descDMAEngineIdx);
    } else {
        TxDescCacheGlobal *txDescCache = static_cast<TxDescCacheGlobal*>(parent);
        txDescCache->fetchCompleteGlobal(descDMAEngineIdx);
    }
}

template<class T>
IGbE::DescCacheGlobal<T>::DescCacheGlobal(IGbE *i, const std::string n, int s, bool _isRx, int _numDMAEngines, int _numDescDMAEngines)
    : igbe(i), _name(n), cachePnt(0), size(s), curFetching(0), isRx(_isRx), numDMAEngines(_numDMAEngines), numDescDMAEngines(_numDescDMAEngines),
      wbOut(0), moreToWb(false), wbAlignment(0), numDescWbDMAEngines(_numDescDMAEngines)
{
    fetchBuf = new T[size];
    wbBuf = new T[size];
    // Initialize processingCache
    for (int idx = 0; idx < MAX_DMA_ENGINE_SIZE; idx++) {
        processingCache[idx] = {NULL, 0, false};
        processingPktArray[idx] = NULL;
    }
    // Initialize descriptor dma engines
    for (int idx = 0; idx < MAX_DMA_ENGINE_SIZE; idx++) {
        std::string descFetchDMAEngineName = _name + ".descFetchDMAEngine" + std::to_string(idx);
        std::string descWBDMAEngineName = _name + ".descWBDMAEngine" + std::to_string(idx);
        descFetchDMAEngines[idx] = new DescDMAEngine(this, descFetchDMAEngineName, idx, igbe, isRx, true, false);
        descWbDMAEngines[idx] = new DescDMAEngine(this, descWBDMAEngineName, idx, igbe, isRx, false, true);
        
        descFetchDMAEngineWorking[idx] = false;
        descWbDMAEngineWorking[idx] = false;
        descFetchDMAEngineDone[idx] = false;
        descWbDMAEngineDone[idx] = false;

        descFetchBaseIdx[idx] = -1;
        descFetchNum[idx] = -1;

        fetchBufArray[idx] = new T[size];

        descWbBaseIdx[idx] = -1;
        descWbNum[idx] = -1;

        wbBufArray[idx] = new T[size];
        
    }
    // fetch/Wb tracking
    curFetchDMAPnt = 0;
    curWbDMAPnt = 0;
    curFetchingNum = 0;
    curWbingNum = 0;

    printf("numDescWbDMAEngines is %d!!!!!!!!!!!!\n", numDescWbDMAEngines);
}

template<class T>
IGbE::DescCacheGlobal<T>::~DescCacheGlobal()
{
    reset();
    delete[] fetchBuf;
    delete[] wbBuf;
    for (int idx = 0; idx < MAX_DMA_ENGINE_SIZE; idx++) {
        delete[] fetchBufArray[idx];
        delete[] wbBufArray[idx];
        delete descFetchDMAEngines[idx];
        delete descWbDMAEngines[idx];
    }   
}

template<class T>
void
IGbE::DescCacheGlobal<T>::areaChanged()
{
    if (usedCache.size() > 0 || curFetching || wbOut)
        panic("Descriptor Address, Length or Head changed. Bad\n");
    reset();

}


template<class T>
void
IGbE::DescCacheGlobal<T>::reset()
{
    DPRINTF(EthernetDesc, "Reseting descriptor cache\n");
    for (typename CacheType::size_type x = 0; x < usedCache.size(); x++)
        delete usedCache[x];
    for (typename CacheType::size_type x = 0; x < unusedCache.size(); x++)
        delete unusedCache[x];
    for (int i = 0; i < MAX_DMA_ENGINE_SIZE; i++) {
        if (processingCache[i].desc != NULL) {
            delete processingCache[i].desc;
            processingCache[i].desc = NULL;
        }
    }
    for (int i = 0; i < MAX_DMA_ENGINE_SIZE; i++) {
        processingPktArray[i] = NULL;
    }
    for (int i = 0; i < MAX_DMA_ENGINE_SIZE; i++) {
        descFetchDMAEngineWorking[i] = false;
        descWbDMAEngineWorking[i] = false;
        descFetchDMAEngineDone[i] = false;
        descWbDMAEngineDone[i] = false;

        descFetchBaseIdx[i] = -1;
        descFetchNum[i] = -1;

        descWbBaseIdx[i] = -1;
        descWbNum[i] = -1;
    }
    fetchDMAJobQueue.clear();
    wbDMAJobQueue.clear();
    curFetchDMAPnt = 0;
    curWbDMAPnt = 0;
    curFetchingNum = 0;
    curWbingNum = 0;


    usedCache.clear();
    unusedCache.clear();

    cachePnt = 0;

}

template<class T>
bool
IGbE::DescCacheGlobal<T>::hasFreeWbDMAEngine()
{
    for (int i = 0; i < numDescWbDMAEngines; i++) {
        if (!descWbDMAEngineWorking[i]) {
            assert(!descWbDMAEngineDone[i]);
            return true;
        }
    }
    return false;
}

template<class T>
int
IGbE::DescCacheGlobal<T>::getFreeWbDMAEngine()
{
    for (int i = 0; i < numDescWbDMAEngines; i++) {
        if (!descWbDMAEngineWorking[i]) {
            assert(!descWbDMAEngineDone[i]);
            return i;
        }
    }
    return -1;
}

template<class T>
bool
IGbE::DescCacheGlobal<T>::hasFreeFetchDMAEngine()
{
    for (int i = 0; i < numDescDMAEngines; i++) {
        if (!descFetchDMAEngineWorking[i]) {
            assert(!descFetchDMAEngineDone[i]);
            return true;
        }
    }
    return false;
}

template<class T>
int
IGbE::DescCacheGlobal<T>::getFreeFetchDMAEngine()
{
    for (int i = 0; i < numDescDMAEngines; i++) {
        if (!descFetchDMAEngineWorking[i]) {
            assert(!descFetchDMAEngineDone[i]);
            return i;
        }
    }
    return -1;
}

template<class T>
void
IGbE::DescCacheGlobal<T>::writebackGlobal(Addr aMask)
{
    int curHead = descHead();
    int max_to_wb = usedCache.size();
    // Consider curWbDMAPnt as the head of the descriptor cache & curWbingNum
    assert(max_to_wb >= curWbingNum);
    max_to_wb -= curWbingNum;

    moreToWb = false;
    wbAlignment = aMask;

    DPRINTF(EthernetDesc, "Writing back descriptors head: %d tail: "
            "%d len: %d cachePnt: %d curWbDMAPnt: %d max_to_wb: %d usedCache: %d descleft: %d\n",
            curHead, descTail(), descLen(), cachePnt, curWbDMAPnt, max_to_wb,
            usedCache.size(), descLeft());
    DPRINTF(EthernetDpdk, "Writing back descriptors head: %d tail: "
            "%d len: %d cachePnt: %d curWbDMAPnt: %d max_to_wb: %d usedCache: %d descleft: %d\n",
            curHead, descTail(), descLen(), cachePnt, curWbDMAPnt, max_to_wb,
            usedCache.size(), descLeft());
    
    if (max_to_wb + curWbDMAPnt >= descLen()) {
        max_to_wb = descLen() - curWbDMAPnt;
        moreToWb = true;
    } else if (wbAlignment != 0) {
        // align the wb point to the mask
        max_to_wb = max_to_wb & ~wbAlignment;
    }

    DPRINTF(EthernetDesc, "Writing back %d descriptors\n", max_to_wb);
    DPRINTF(EthernetDpdk, "Writing back %d descriptors\n", max_to_wb);

    if (max_to_wb <= 0)
        return;

    // Find the free wb DMA engine
    if (!hasFreeWbDMAEngine()) {
        DPRINTF(EthernetDesc, "No free wb DMA engine\n");
        DPRINTF(EthernetDpdk, "No free wb DMA engine\n");
        moreToWb = true;
        return;
    }
    int wbDMAEngineIdx = getFreeWbDMAEngine();
    assert(wbDMAEngineIdx != -1);

    // Set the wb DMA engine working
    descWbDMAEngineWorking[wbDMAEngineIdx] = true;
    descWbDMAEngineDone[wbDMAEngineIdx] = false;
    descWbBaseIdx[wbDMAEngineIdx] = curWbDMAPnt;
    descWbNum[wbDMAEngineIdx] = max_to_wb;
    // Copy usedCache to wbBufArray
    assert(curWbingNum + max_to_wb <= usedCache.size());
    for (int x = 0; x < max_to_wb; x++) {
        assert(usedCache.size());
        memcpy(&wbBufArray[wbDMAEngineIdx][x], usedCache[x + curWbingNum], sizeof(T));
    }

    descWbDMAEngines[wbDMAEngineIdx]->writebackRegister(pciToDma(descBase() + curWbDMAPnt * sizeof(T)),
            max_to_wb * sizeof(T), max_to_wb, wbBufArray[wbDMAEngineIdx]);
    
    // push to the wbDMAJobQueue
    // There should be no same DMA engine in the wbDMAJobQueue
    for (int i = 0; i < wbDMAJobQueue.size(); i++) {
        if (wbDMAJobQueue[i] == wbDMAEngineIdx) {
            DPRINTF(EthernetDesc, "WbDMAJobQueue already has the same DMA engine\n");
            DPRINTF(EthernetDpdk, "WbDMAJobQueue already has the same DMA engine\n");
            assert(0 && "WbDMAJobQueue already has the same DMA engine");
        }
    }
    wbDMAJobQueue.push_back(wbDMAEngineIdx);

    curWbingNum += max_to_wb;
    curWbDMAPnt += max_to_wb;
    if (curWbDMAPnt >= descLen())
        curWbDMAPnt -= descLen();

}

template<class T>
void
IGbE::DescCacheGlobal<T>::fetchDescriptorsGlobal()
{
    size_t max_to_fetch;

    // Use curFetchDMAPnt instead of cachePnt
    if (descTail() >= curFetchDMAPnt)
        max_to_fetch = descTail() - curFetchDMAPnt;
    else {
        assert(descLen() >= curFetchDMAPnt);
        max_to_fetch = descLen() - curFetchDMAPnt;
    }

    // Also, add curFetchingNum to the totalUsed (it is reserved size of the cache)
    size_t totalUsed = usedCache.size() + unusedCache.size() + descProcessing() +
                       curFetchingNum;
    
    size_t free_cache = (static_cast<size_t>(size) >= totalUsed) ? (static_cast<size_t>(size) - totalUsed) : 0;

    max_to_fetch = std::min(max_to_fetch, free_cache);

    DPRINTF(EthernetDesc, "Fetching descriptors head: %d tail: "
            "%d len: %d cachePnt: %d curFetchDMAPnt: %d max_to_fetch: %d descleft: %d free_cache: %d\n",
            descHead(), descTail(), descLen(), cachePnt, curFetchDMAPnt,
            max_to_fetch, descLeft(), free_cache);
    DPRINTF(EthernetDpdk, "Fetching descriptors head: %d tail: "
            "%d len: %d cachePnt: %d curFetchDMAPnt: %d max_to_fetch: %d descleft: %d free_cache: %d\n",
            descHead(), descTail(), descLen(), cachePnt, curFetchDMAPnt,
            max_to_fetch, descLeft(), free_cache);
    // Nothing to do
    if (max_to_fetch == 0)
        return;
    
    // Check if we have a free fetch DMA engine
    if (!hasFreeFetchDMAEngine()) {
        DPRINTF(EthernetDesc, "No free fetch DMA engine\n");
        return;
    }
    int fetchDMAEngineIdx = getFreeFetchDMAEngine();
    assert(fetchDMAEngineIdx != -1);

    // Set the fetch DMA engine working
    descFetchDMAEngineWorking[fetchDMAEngineIdx] = true;
    descFetchDMAEngineDone[fetchDMAEngineIdx] = false;
    descFetchBaseIdx[fetchDMAEngineIdx] = curFetchDMAPnt;
    descFetchNum[fetchDMAEngineIdx] = max_to_fetch;
        
    DPRINTF(EthernetDesc, "Fetching %d descriptors from %d to %d\n",
            max_to_fetch, curFetchDMAPnt, descTail());

    // Register the fetch
    descFetchDMAEngines[fetchDMAEngineIdx]->fetchRegister(pciToDma(descBase() + curFetchDMAPnt * sizeof(T)),
            max_to_fetch * sizeof(T), max_to_fetch, fetchBufArray[fetchDMAEngineIdx]);
    
    // push to the fetchDMAJobQueue
    // There should be no same DMA engine in the fetchDMAJobQueue
    for (int i = 0; i < fetchDMAJobQueue.size(); i++) {
        if (fetchDMAJobQueue[i] == fetchDMAEngineIdx) {
            DPRINTF(EthernetDesc, "FetchDMAJobQueue already has the same DMA engine\n");
            assert(0 && "FetchDMAJobQueue already has the same DMA engine");
        }
    }
    fetchDMAJobQueue.push_back(fetchDMAEngineIdx);

    curFetchingNum += max_to_fetch;
    curFetchDMAPnt += max_to_fetch;

    if (curFetchDMAPnt >= descLen())
        curFetchDMAPnt -= descLen();

}

template<class T>
void
IGbE::DescCacheGlobal<T>::wbCompleteGlobal(int dmaEngineIdx)
{
    assert(dmaEngineIdx >= 0 && dmaEngineIdx < numDescWbDMAEngines);
    // Update the wb DMA engine status
    descWbDMAEngineDone[dmaEngineIdx] = true;

    igbe->etherDeviceStats.metaDMABytes += descWbNum[dmaEngineIdx] * sizeof(T);
    if (isRx) {
        igbe->etherDeviceStats.rxDescWBBytes += descWbNum[dmaEngineIdx] * sizeof(T);
    } else {
        igbe->etherDeviceStats.rxDescWBBytes += descWbNum[dmaEngineIdx] * sizeof(T);
    }

    // Update the global status by checking the wbDMAJobQueue from the front
    // Have to wait until front of the queue is done (in-order)
    assert(wbDMAJobQueue.size() > 0);
    if (wbDMAJobQueue.front() == dmaEngineIdx) {
        do {
            long curHead = descHead();
            long oldHead = curHead; 
            // pop the front of the queue
            int popIdx = wbDMAJobQueue.front();
            wbDMAJobQueue.pop_front();
            
            assert(descWbNum[popIdx] != -1);
            assert(curWbingNum >= descWbNum[popIdx]);
            curWbingNum -= descWbNum[popIdx];

            // pop usedCache & update the cachePnt
            for (int x = 0; x < descWbNum[popIdx]; x++) {
                assert(usedCache.size());
                delete usedCache[0];
                usedCache.pop_front();
            }

            // Update head
            curHead += descWbNum[popIdx];
            if (curHead >= descLen())
                curHead -= descLen();
            updateHead(curHead);

            DPRINTF(EthernetDesc, "Writeback complete curHead %d -> %d\n",
                    oldHead, curHead);
            
            // update the wb DMA engine status
            descWbDMAEngineWorking[popIdx] = false;
            descWbDMAEngineDone[popIdx] = false;
            descWbBaseIdx[popIdx] = -1;
            descWbNum[popIdx] = -1;

        } while (wbDMAJobQueue.size() > 0 &&
                 descWbDMAEngineDone[wbDMAJobQueue.front()] == true);
    } else {
        DPRINTF(EthernetDesc, "WbDMAJobQueue front (%d) is not the same as the current DMA engine (%d)\n",
                wbDMAJobQueue.front(), dmaEngineIdx);
        // If the current DMA engine is not the same as the front of the queue,
    }

    // If we still have more to wb, call wb now
    actionAfterWb();
    if (moreToWb) {
        moreToWb = false;
        DPRINTF(EthernetDesc, "Writeback has more todo\n");
        DPRINTF(EthernetDpdk, "Writeback has more todo\n");
        writebackGlobal(wbAlignment);
    }

    igbe->checkDrain();
    fetchAfterWb();

}

template<class T>
void
IGbE::DescCacheGlobal<T>::fetchCompleteGlobal(int dmaEngineIdx)
{
    assert(dmaEngineIdx >= 0 && dmaEngineIdx < numDescDMAEngines);
    // Update the fetch DMA engine status
    descFetchDMAEngineDone[dmaEngineIdx] = true;

    igbe->etherDeviceStats.metaDMABytes += descFetchNum[dmaEngineIdx] * sizeof(T);
    if (isRx) {
        igbe->etherDeviceStats.rxDescFetchBytes += descFetchNum[dmaEngineIdx] * sizeof(T);
    } else {
        igbe->etherDeviceStats.txDescFetchBytes += descFetchNum[dmaEngineIdx] * sizeof(T);
    }

    // Update the global status by checking the fetchDMAJobQueue from the front
    // Have to wait until front of the queue is done (in-order)
    assert(fetchDMAJobQueue.size() > 0);
    if (fetchDMAJobQueue.front() == dmaEngineIdx) {
        do {
            int oldCp = cachePnt;
            // pop the front of the queue
            int popIdx = fetchDMAJobQueue.front();
            fetchDMAJobQueue.pop_front();

            assert(descFetchNum[popIdx] != -1);
            assert(curFetchingNum >= descFetchNum[popIdx]);
            curFetchingNum -= descFetchNum[popIdx];

            // push fetchBuf to unusedCache
            std::string printStr = "";
            T *newDesc;
            for (int x = 0; x < descFetchNum[popIdx]; x++) {
                newDesc = new T;
                memcpy(newDesc, &fetchBufArray[popIdx][x], sizeof(T));
                unusedCache.push_back(newDesc);
                printStr += "NewDesc[" + std::to_string(x) + "]: " + fetchBufToString(newDesc) + " | ";
            }

            // Update cachePnt
            cachePnt += descFetchNum[popIdx];
            assert(cachePnt <= descLen());
            if (cachePnt == descLen())
                cachePnt = 0;
            
            DPRINTF(EthernetDesc, "Fetching complete cachePnt %d -> %d\n",
                    oldCp, cachePnt);
            
            // update the fetch DMA engine status
            descFetchDMAEngineWorking[popIdx] = false;
            descFetchDMAEngineDone[popIdx] = false;
            descFetchBaseIdx[popIdx] = -1;
            descFetchNum[popIdx] = -1;

        } while (fetchDMAJobQueue.size() > 0 &&
                 descFetchDMAEngineDone[fetchDMAJobQueue.front()] == true);
    } else {
        DPRINTF(EthernetDesc, "FetchDMAJobQueue front (%d) is not the same as the current DMA engine (%d)\n",
                fetchDMAJobQueue.front(), dmaEngineIdx);
    }

    enableSm();
    igbe->checkDrain();
}

template<class T>
void
IGbE::DescCacheGlobal<T>::serialize(CheckpointOut &cp) const
{
    SERIALIZE_SCALAR(cachePnt);
    SERIALIZE_SCALAR(curFetching);
    SERIALIZE_SCALAR(wbOut);
    SERIALIZE_SCALAR(moreToWb);
    SERIALIZE_SCALAR(wbAlignment);

    typename CacheType::size_type usedCacheSize = usedCache.size();
    SERIALIZE_SCALAR(usedCacheSize);
    for (typename CacheType::size_type x = 0; x < usedCacheSize; x++) {
        arrayParamOut(cp, csprintf("usedCache_%d", x),
                      (uint8_t*)usedCache[x],sizeof(T));
    }

    // push back the processing cache to unused cache, regarding the sequence number
    // Sort the processing cache by sequence number
    CacheType mergedCache;

    std::vector<std::pair<int, T*>> processingCacheVec;
    for (int i = 0; i < MAX_DMA_ENGINE_SIZE; i++) {
        if (processingCache[i].desc != NULL) {
            processingCacheVec.push_back(std::make_pair(processingCache[i].seqIdx, processingCache[i].desc));
        }
    }
    std::sort(processingCacheVec.begin(), processingCacheVec.end(),
          [](const std::pair<int, T*>& a, const std::pair<int, T*>& b) {
              return a.first < b.first;
          });

    for (const auto& pair : processingCacheVec) {
        mergedCache.push_back(pair.second);
    }

    // merge unusedCache
    for (const auto& desc : unusedCache) {
        mergedCache.push_back(desc);
    }

    // Step 5: mergedCache serialize
    typename CacheType::size_type unusedCacheSize = mergedCache.size();
    SERIALIZE_SCALAR(unusedCacheSize);
    for (typename CacheType::size_type x = 0; x < unusedCacheSize; x++) {
        arrayParamOut(cp, csprintf("unusedCache_%d", x),
                    (uint8_t*)mergedCache[x], sizeof(T));
    }

    Tick fetch_delay = 0, wb_delay = 0;
    SERIALIZE_SCALAR(fetch_delay);
    SERIALIZE_SCALAR(wb_delay);


}

template<class T>
void
IGbE::DescCacheGlobal<T>::unserialize(CheckpointIn &cp)
{
    UNSERIALIZE_SCALAR(cachePnt);
    UNSERIALIZE_SCALAR(curFetching);
    UNSERIALIZE_SCALAR(wbOut);
    UNSERIALIZE_SCALAR(moreToWb);
    UNSERIALIZE_SCALAR(wbAlignment);

    curFetchDMAPnt = cachePnt;

    typename CacheType::size_type usedCacheSize;
    UNSERIALIZE_SCALAR(usedCacheSize);
    T *temp;
    for (typename CacheType::size_type x = 0; x < usedCacheSize; x++) {
        temp = new T;
        arrayParamIn(cp, csprintf("usedCache_%d", x),
                     (uint8_t*)temp,sizeof(T));
        usedCache.push_back(temp);
    }

    typename CacheType::size_type unusedCacheSize;
    UNSERIALIZE_SCALAR(unusedCacheSize);
    for (typename CacheType::size_type x = 0; x < unusedCacheSize; x++) {
        temp = new T;
        arrayParamIn(cp, csprintf("unusedCache_%d", x),
                     (uint8_t*)temp,sizeof(T));
        unusedCache.push_back(temp);
    }
    Tick fetch_delay = 0, wb_delay = 0;
    UNSERIALIZE_SCALAR(fetch_delay);
    UNSERIALIZE_SCALAR(wb_delay);
}

///////////////////////////// IGbE::RxDescCache //////////////////////////////

IGbE::RxDescCache::RxDescCache(IGbE *i, const std::string n, int qid, int engineIdx, RxDescCacheGlobal *_parent)
    : DescCache<RxDesc>(i, n, true, engineIdx), pktWaiting(false),
    splitCount(0), queueID(qid), parent(_parent), bytesCopied(0), correspondingDesc(NULL),
    pktEvent([this]{ pktComplete(); }, n),
    pktHdrEvent([this]{ pktSplitDone(); }, n),
    pktDataEvent([this]{ pktSplitDone(); }, n)
{
}

void
IGbE::RxDescCache::pktSplitDone()
{
    splitCount++;
    DPRINTF(EthernetDesc,
            "Part of split packet done: splitcount now %d\n", splitCount);
    assert(splitCount <= 2);
    if (splitCount != 2)
        return;
    splitCount = 0;
    DPRINTF(EthernetDesc,
            "Part of split packet done: calling pktComplete()\n");
    pktComplete();
}

int
IGbE::RxDescCache::writePacket(EthPacketPtr packet, int pkt_offset, igbreg::RxDesc* rxDesc)
{
    assert(correspondingDesc == NULL);
    correspondingDesc = rxDesc;

    pktPtr = packet;
    pktWaiting = true;

    unsigned buf_len, hdr_len;

    if (pktPtr->rxDMAStartTick == 0)
        pktPtr->rxDMAStartTick = curTick();

    switch (igbe->regs.srrctl_array[queueID].desctype()) {
      case RXDT_LEGACY:
        assert(pkt_offset == 0);
        bytesCopied = packet->length;
        DPRINTF(EthernetDesc, "LEGACY Packet Length: %d Desc Size: %d\n",
                packet->length, igbe->regs.rctl.descSize());
        DPRINTF(EthernetDpdk, "RXD[%d] LEGACY Packet Length: %d Desc Size: %d\n",
                queueID, packet->length, igbe->regs.rctl.descSize());
        assert(packet->length < igbe->regs.rctl.descSize());
        igbe->dmaWrite(pciToDma(correspondingDesc->legacy.buf),
                       packet->length, &pktEvent, packet->data,
                       igbe->rxWriteDelay);
        break;
      case RXDT_ADV_ONEBUF:
        assert(pkt_offset == 0);
        bytesCopied = packet->length;
        buf_len = igbe->regs.rctl.lpe() ? igbe->regs.srrctl_array[queueID].bufLen() :
            igbe->regs.rctl.descSize();
        DPRINTF(EthernetDesc, "ADV_ONEBUF LPE: %d Packet Length: %d srrctl: %#x Desc Size: %d\n",
                igbe->regs.rctl.lpe(), packet->length, igbe->regs.srrctl_array[queueID](), buf_len);
        DPRINTF(EthernetDpdk, "RXD[%d] ADV_ONEBUF LPE: %d Packet Length: %d srrctl: %#x Desc Size: %d\n",
                queueID, igbe->regs.rctl.lpe(), packet->length, igbe->regs.srrctl_array[queueID](), buf_len);
        assert(packet->length < buf_len);
        // SHIN. Change to IDIO
        
        if (igbe->nicmemEnable) {
            // NicMem RX: only DMA the first 16B header to host mbuf.
            // Full packet stays in NIC memory. pkt_len reports full length.
            unsigned nicmemDMASize = std::min((unsigned)igbreg::NICMEM_INLINE_HDR_SIZE,
                                             (unsigned)packet->length);
            DPRINTF(EthernetDesc, "RXD[%d] NicMem: DMA only %d bytes (header) of %d byte packet\n",
                    queueID, nicmemDMASize, packet->length);
            igbe->IdioWrite(pciToDma(correspondingDesc->adv_read.pkt),
                           nicmemDMASize, &pktEvent, packet->data,
                           igbe->rxWriteDelay, 0, igbe->adq);
        } else {
            igbe->IdioWrite(pciToDma(correspondingDesc->adv_read.pkt),
                           packet->length, &pktEvent, packet->data,
                           igbe->rxWriteDelay, 0, igbe->adq);
        }

        correspondingDesc->adv_wb.header_len = htole(0);
        correspondingDesc->adv_wb.sph = htole(0);
        correspondingDesc->adv_wb.pkt_len = htole((uint16_t)(pktPtr->length));
        break;
      case RXDT_ADV_SPLIT_A:
        int split_point;

        buf_len = igbe->regs.rctl.lpe() ? igbe->regs.srrctl_array[queueID].bufLen() :
            igbe->regs.rctl.descSize();
        hdr_len = igbe->regs.rctl.lpe() ? igbe->regs.srrctl_array[queueID].hdrLen() : 0;
        DPRINTF(EthernetDesc,
                "lpe: %d Packet Length: %d offset: %d srrctl: %#x "
                "hdr addr: %#x Hdr Size: %d correspondingDesc addr: %#x Desc Size: %d\n",
                igbe->regs.rctl.lpe(), packet->length, pkt_offset,
                igbe->regs.srrctl_array[queueID](), correspondingDesc->adv_read.hdr, hdr_len,
                correspondingDesc->adv_read.pkt, buf_len);
        DPRINTF(EthernetDpdk,
                "RXD[%d] lpe: %d Packet Length: %d offset: %d srrctl: %#x "
                "hdr addr: %#x Hdr Size: %d correspondingDesc addr: %#x Desc Size: %d\n",
                queueID, igbe->regs.rctl.lpe(), packet->length, pkt_offset,
                igbe->regs.srrctl_array[queueID](), correspondingDesc->adv_read.hdr, hdr_len,
                correspondingDesc->adv_read.pkt, buf_len);

        split_point = hsplit(pktPtr);

        if (packet->length <= hdr_len) {
            bytesCopied = packet->length;
            assert(pkt_offset == 0);
            DPRINTF(EthernetDesc, "Hdr split: Entire packet in header\n");
            // SHIN. Change To IDIO
            igbe->IdioWrite(pciToDma(correspondingDesc->adv_read.hdr),
                           packet->length, &pktEvent, packet->data,
                           igbe->rxWriteDelay, 0, igbe->adq);

            correspondingDesc->adv_wb.header_len = htole((uint16_t)packet->length);
            correspondingDesc->adv_wb.sph = htole(0);
            correspondingDesc->adv_wb.pkt_len = htole(0);
        } else if (split_point) {
            if (pkt_offset) {
                // we are only copying some data, header/data has already been
                // copied
                int max_to_copy =
                    std::min(packet->length - pkt_offset, buf_len);
                bytesCopied += max_to_copy;
                DPRINTF(EthernetDesc,
                        "Hdr split: Continuing data buffer copy\n");
                
                // SHIN

                igbe->IdioWrite(pciToDma(correspondingDesc->adv_read.pkt),
                               max_to_copy, &pktEvent,
                               packet->data + pkt_offset, igbe->rxWriteDelay,
                               0, igbe->adq);

                correspondingDesc->adv_wb.header_len = htole(0);
                correspondingDesc->adv_wb.pkt_len = htole((uint16_t)max_to_copy);
                correspondingDesc->adv_wb.sph = htole(0);
            } else {
                int max_to_copy =
                    std::min(packet->length - split_point, buf_len);
                bytesCopied += max_to_copy + split_point;

                DPRINTF(EthernetDesc, "Hdr split: splitting at %d\n",
                        split_point);
                // SHIN
                igbe->IdioWrite(pciToDma(correspondingDesc->adv_read.hdr),
                               split_point, &pktHdrEvent,
                               packet->data, igbe->rxWriteDelay,
                               0, igbe->adq);
                igbe->IdioWrite(pciToDma(correspondingDesc->adv_read.pkt),
                               max_to_copy, &pktDataEvent,
                               packet->data + split_point, igbe->rxWriteDelay,
                               0, igbe->adq);
                correspondingDesc->adv_wb.header_len = htole(split_point);
                correspondingDesc->adv_wb.sph = 1;
                correspondingDesc->adv_wb.pkt_len = htole((uint16_t)(max_to_copy));
            }
        } else {
            panic("Header split not fitting within header buffer or "
                  "undecodable packet not fitting in header unsupported\n");
        }
        break;
      default:
        panic("Unimplemnted RX receive buffer type: %d\n",
              igbe->regs.srrctl_array[queueID].desctype());
    }
    return bytesCopied; // TODO: have to deal with this bytesCopied for each DMA engine within RxDescCacheGlobal - make array or..

}

void
IGbE::RxDescCache::pktComplete()
{
    assert(correspondingDesc!=NULL);

    uint16_t crcfixup = igbe->regs.rctl.secrc() ? 0 : 4 ;
    DPRINTF(EthernetDesc, "RXD[%d] pktPtr->length: %d bytesCopied: %d "
            "stripcrc offset: %d value written: %d %d\n",
            queueID, pktPtr->length, bytesCopied, crcfixup,
            htole((uint16_t)(pktPtr->length + crcfixup)),
            (uint16_t)(pktPtr->length + crcfixup));
    
    igbe->etherDeviceStats.rxDMABytes += bytesCopied;

    // no support for anything but starting at 0
    assert(igbe->regs.rxcsum.pcss() == 0);

    DPRINTF(EthernetDesc, "RXD[%d] Packet written to memory updating Descriptor\n", queueID);
    DPRINTF(EthernetDpdk, "RXD[%d] Packet written to memory updating Descriptor\n", queueID);

    uint16_t status = RXDS_DD;
    uint8_t err = 0;
    uint16_t ext_err = 0;
    uint16_t csum = 0;
    uint16_t ptype = 0;
    uint16_t ip_id = 0;

    assert(bytesCopied <= pktPtr->length);
    if (bytesCopied == pktPtr->length)
        status |= RXDS_EOP;

    IpPtr ip(pktPtr);
    Ip6Ptr ip6(pktPtr);

    if (ip || ip6) {
        if (ip) {
            DPRINTF(EthernetDesc, "RXD[%d] Proccesing Ip packet with Id=%d\n",
                    queueID, ip->id());
            ptype |= RXDP_IPV4;
            ip_id = ip->id();
        }
        if (ip6)
            ptype |= RXDP_IPV6;

        if (ip && igbe->regs.rxcsum.ipofld()) {
            DPRINTF(EthernetDesc, "RXD[%d] Checking IP checksum\n", queueID);
            status |= RXDS_IPCS;
            csum = htole(cksum(ip));
            igbe->etherDeviceStats.rxIpChecksums++;
            if (cksum(ip) != 0) {
                err |= RXDE_IPE;
                ext_err |= RXDEE_IPE;
                DPRINTF(EthernetDesc, "RXD[%d] Checksum is bad!!\n", queueID);
            }
        }
        TcpPtr tcp = ip ? TcpPtr(ip) : TcpPtr(ip6);
        if (tcp && igbe->regs.rxcsum.tuofld()) {
            DPRINTF(EthernetDesc, "RXD[%d] Checking TCP checksum\n", queueID);
            status |= RXDS_TCPCS;
            ptype |= RXDP_TCP;
            csum = htole(cksum(tcp));
            igbe->etherDeviceStats.rxTcpChecksums++;
            if (cksum(tcp) != 0) {
                DPRINTF(EthernetDesc, "RXD[%d] Checksum is bad!!\n", queueID);
                err |= RXDE_TCPE;
                ext_err |= RXDEE_TCPE;
            }
        }

        UdpPtr udp = ip ? UdpPtr(ip) : UdpPtr(ip6);
        if (udp && igbe->regs.rxcsum.tuofld()) {
            DPRINTF(EthernetDesc, "RXD[%d] Checking UDP checksum\n", queueID);
            status |= RXDS_UDPCS;
            ptype |= RXDP_UDP;
            csum = htole(cksum(udp));
            igbe->etherDeviceStats.rxUdpChecksums++;
            if (cksum(udp) != 0) {
                DPRINTF(EthernetDesc, "RXD[%d] Checksum is bad!!\n", queueID);
                ext_err |= RXDEE_TCPE;
                err |= RXDE_TCPE;
            }
        }
    } else { // if ip
        DPRINTF(EthernetSM, "Proccesing Non-Ip packet\n");
    }

    switch (igbe->regs.srrctl_array[queueID].desctype()) {
      case RXDT_LEGACY:
        correspondingDesc->legacy.len = htole((uint16_t)(pktPtr->length + crcfixup));
        correspondingDesc->legacy.status = htole(status);
        correspondingDesc->legacy.errors = htole(err);
        // No vlan support at this point... just set it to 0
        correspondingDesc->legacy.vlan = 0;
        DPRINTF(EthernetDesc, "RXD[%d] Descriptor LEGACY complete len: %#x status: %#x\n",
                queueID, correspondingDesc->legacy.len, correspondingDesc->legacy.status);
        break;
      case RXDT_ADV_SPLIT_A:
      case RXDT_ADV_ONEBUF:
        correspondingDesc->adv_wb.rss_type = htole(0);
        correspondingDesc->adv_wb.pkt_type = htole(ptype);
        if (igbe->regs.rxcsum.pcsd()) {
            // no rss support right now
            correspondingDesc->adv_wb.rss_hash = htole(0);
        } else {
            correspondingDesc->adv_wb.id = htole(ip_id);
            correspondingDesc->adv_wb.csum = htole(csum);
        }
        correspondingDesc->adv_wb.status = htole(status);
        correspondingDesc->adv_wb.errors = htole(ext_err);
        // no vlan support
        correspondingDesc->adv_wb.vlan_tag = htole(0);
        break;
      default:
        panic("Unimplemnted RX receive buffer type %d\n", queueID,
              igbe->regs.srrctl_array[queueID].desctype());
    }

    DPRINTF(EthernetDesc, "RXD[%d] Descriptor complete w0: %#x w1: %#x\n",
            queueID, correspondingDesc->adv_read.pkt, correspondingDesc->adv_read.hdr);

    if (bytesCopied == pktPtr->length) {
        DPRINTF(EthernetDesc,
                "RXD[%d] Packet completely written to descriptor buffers\n", queueID);
        DPRINTF(EthernetDpdk,
                "RXD[%d] Packet completely written to descriptor buffers\n", queueID);
        
        if (pktPtr->rxDMAEndTick == 0)
            pktPtr->rxDMAEndTick = curTick();
        
        if (pktPtr->rxMadeTick != 0 && pktPtr->rxPortTick != 0 && pktPtr->rxFifoTick != 0 && pktPtr->rxDMAStartTick != 0 && pktPtr->rxDMAEndTick != 0) {
            uint64_t rxTotalTime = pktPtr->rxDMAEndTick - pktPtr->rxMadeTick;
            uint64_t rxEtherLinkTime = pktPtr->rxPortTick - pktPtr->rxMadeTick;
            uint64_t rxPort2FifoTime = pktPtr->rxFifoTick - pktPtr->rxPortTick;
            uint64_t rxFifo2DMAStartTime = pktPtr->rxDMAStartTick - pktPtr->rxFifoTick;
            uint64_t rxDMATime = pktPtr->rxDMAEndTick - pktPtr->rxDMAStartTick;
            float rxTotalTimeInSec = (float)rxTotalTime / 10.0e12;
            float rxEtherLinkTimeInSec = (float)rxEtherLinkTime / 10.0e12;
            float rxPort2FifoTimeInSec = (float)rxPort2FifoTime / 10.0e12;
            float rxFifo2DMAStartTimeInSec = (float)rxFifo2DMAStartTime / 10.0e12;
            float rxDMATimeInSec = (float)rxDMATime / 10.0e12;
        }
    }

    pktPtr = NULL;
    pktWaiting = false;
    correspondingDesc = NULL;

    DPRINTF(EthernetDesc, "RXD[%d] Processing of this descriptor complete\n", queueID);
    DPRINTF(EthernetDpdk, "RXD[%d] Processing of this descriptor complete\n", queueID);
    
    // call RxDescCacheGlobal to return the descriptor
    parent->onDMAComplete(dmaEngineIdx);
}

bool
IGbE::RxDescCache::hasOutstandingEvents()
{
    return pktEvent.scheduled() || pktHdrEvent.scheduled() ||
        pktDataEvent.scheduled();

}

///////////////////////////// IGbE::RxDescCacheGlobal //////////////////////////////

IGbE::RxDescCacheGlobal::RxDescCacheGlobal(IGbE *i, const std::string n, int s, int qid, int _numDMAEngines, int _numDescDMAEngines)
    : DescCacheGlobal<RxDesc>(i, n, s, true, _numDMAEngines, _numDescDMAEngines), queueID(qid),
    _rdtrEvent([this]{ _rdtrProcess(); }, n),
    _radvEvent([this]{ _radvProcess(); }, n)

{
    annSmFetch = "RX Desc Fetch";
    annSmWb = "RX Desc Writeback";
    annUnusedDescQ = "RX Unused Descriptors";
    annUnusedCacheQ = "RX Unused Descriptor Cache";
    annUsedCacheQ = "RX Used Descriptor Cache";
    annUsedDescQ = "RX Used Descriptors";
    annDescQ = "RX Descriptors";

    // initialize the DMA engine
    assert(numDMAEngines > 0);
    printf("==================RxDescCacheGlobal with %d DMA Engines %d desc DMA Engines==================\n", numDMAEngines, numDescDMAEngines);
    for (int engine_idx = 0; engine_idx < numDMAEngines; engine_idx++) {
        // Treat original RxDescCache as the DMA engine
        std::string dmaEngineName = n + ".DMAEngine" + std::to_string(engine_idx);
        dmaEngineArray[engine_idx] = new RxDescCache(i, dmaEngineName, qid, engine_idx, this);
        processingPktOffsetArray[engine_idx] = 0;
        processingPktDoneArray[engine_idx] = false;
    }
    
}

bool 
IGbE::RxDescCacheGlobal::writePacketGlobal(EthPacketPtr packet)
{
    // First receive ethpacket and will choose the DMA engine to write the packet
    if (!unusedCache.size()) {
        // This can happen, because DMA engine will use the descriptors in the unusedCache, 
        // and it is counted as descUnused(), but new DMA engine cannot use. 
        // So we have to wait until descUnused() becomes 0, which means previous work is done.
        return false;
    }

    // Choose the DMA engine to write the packet
    assert(hasFreeDMAEngine());
    int idx = getFreeDMAEngine();
    assert(idx != -1);
    assert(processingPktArray[idx] == NULL);
    assert(processingPktOffsetArray[idx] == 0);
    assert(processingPktDoneArray[idx] == false);
    assert(processingCache[idx].desc == NULL);
    processingPktArray[idx] = packet;
    RxDesc *desc = unusedCache.front();
    processingCache[idx].desc = desc;
    processingCache[idx].seqIdx = nextSeqToProcess++;
    processingCache[idx].done = false;
    unusedCache.pop_front();

    // Call the writePacket function of the DMA engine
    processingPktOffsetArray[idx] = dmaEngineArray[idx]->writePacket(packet, 0, desc);
    DPRINTF(EthernetSM, "RXS[%d]: Writing packet into memory\n", queueID);
    DPRINTF(EthernetDpdk, "RXS[%d]: Writing packet into memory\n", queueID);

    return true;
}

void
IGbE::RxDescCacheGlobal::onDMAComplete(int engineIdx)
{
    assert(engineIdx < numDMAEngines);
    RxDescCache *dmaEngine = dmaEngineArray[engineIdx];
    assert(dmaEngine != NULL);

    // Get the info from the DMA engine
    EthPacketPtr pktPtr = processingPktArray[engineIdx];
    assert(pktPtr != NULL);
    unsigned bytesCopied = dmaEngine->getBytesCopied();
    assert(bytesCopied > 0);

    if (bytesCopied == pktPtr->length) {
        // This is end of processing ethPacket
        DPRINTF(EthernetSM, "RXS[%d][%d]: Packet completely written to memory\n", queueID, engineIdx);
        DPRINTF(EthernetDpdk, "RXS[%d][%d]: Packet completely written to memory\n", queueID, engineIdx);
        
        // Update the info of DMA engine
        processingPktOffsetArray[engineIdx] = 0;
        processingPktDoneArray[engineIdx] = true;
        processingPktArray[engineIdx] = NULL;
        // Reset the bytes copied
        dmaEngine->setBytesCopied(0);

        // Set done the processing descriptor
        processingCache[engineIdx].done = true;
        RxDesc *desc = processingCache[engineIdx].desc;
        assert(desc != NULL);

        // Call to the manage the used cache and the processingCache to meet the sequence
        manageUsedCache();
        

        // Deal with the rx timer interrupts
        if (igbe->regs.rdtr.delay()) {
            Tick delay = igbe->regs.rdtr.delay() * igbe->intClock();
            DPRINTF(EthernetSM, "RXS[%d]: Scheduling DTR for %d\n", queueID, delay);
            igbe->reschedule(_rdtrEvent, curTick() + delay);
        }

        if (igbe->regs.radv.idv()) {
            Tick delay = igbe->regs.radv.idv() * igbe->intClock();
            DPRINTF(EthernetSM, "RXS[%d]: Scheduling ADV for %d\n", queueID, delay);
            if (!_radvEvent.scheduled()) {
                igbe->schedule(_radvEvent, curTick() + delay);
            }
        }

        // if neither radv or rdtr, maybe itr is set...
        if (!igbe->regs.rdtr.delay() && !igbe->regs.radv.idv()) {
            DPRINTF(EthernetSM,
                    "RXS: Receive interrupt delay disabled, posting IT_RXT\n");
            igbe->postInterrupt(IT_RXT);
        }

        // If the packet is small enough, interrupt appropriately
        // I wonder if this is delayed or not?!
        if (pktPtr->length <= igbe->regs.rsrpd.idv()) {
            DPRINTF(EthernetSM,
                    "RXS: Posting IT_SRPD beacuse small packet received\n");
            igbe->postInterrupt(IT_SRPD);
        }        
    } else {
        // This is not end of processing ethPacket
        DPRINTF(EthernetSM, "RXS[%d][%d]: Packet partially written to memory\n", queueID, engineIdx);
        DPRINTF(EthernetDpdk, "RXS[%d][%d]: Packet partially written to memory\n", queueID, engineIdx);
        // Update the info of DMA engine
        assert(0 && "Not implemented yet");
    }

    igbe->checkDrain();
    enableSm();
}

int 
IGbE::RxDescCacheGlobal::hasReadyEthPacket()
{
    // Check each DMA engine has ready packet
    // Ready packet: processingPktDoneArray[engineIdx] == true
    for (int engine_idx = 0; engine_idx < numDMAEngines; engine_idx++) {
        if (processingPktDoneArray[engine_idx]) {
            return engine_idx;
        }
    }
    return -1;
}
        
void 
IGbE::RxDescCacheGlobal::clearDoneEthPacket(int engineIdx)
{   
    processingPktDoneArray[engineIdx] = false;
    assert(processingPktArray[engineIdx] == NULL);
    assert(processingPktOffsetArray[engineIdx] == 0);
}

void
IGbE::RxDescCacheGlobal::manageUsedCache()
{
    bool progress = true;
    while (progress) {
        progress = false;

        for (int engine_idx = 0; engine_idx < numDMAEngines; engine_idx++) {
            if (processingCache[engine_idx].done &&
                processingCache[engine_idx].seqIdx == nextSeqToWriteback) {

                RxDesc *desc = processingCache[engine_idx].desc;
                assert(desc != NULL);

                usedCache.push_back(desc);
                processingCache[engine_idx].desc = NULL;
                processingCache[engine_idx].seqIdx = 0;
                processingCache[engine_idx].done = false;

                nextSeqToWriteback++;
                progress = true; // made progress, need to scan again
                break; // restart loop to recheck all engines
            }
        }
    }
}

void
IGbE::RxDescCacheGlobal::enableSm()
{
    if (igbe->drainState() != DrainState::Draining) {
        igbe->rxTick = true;
        igbe->restartClock();
    }
}

bool
IGbE::RxDescCacheGlobal::hasOutstandingEvents()
{
    bool descCacheGlobalOutstanding = false;
    // Check all desc DMA engines
    for (int engine_idx = 0; engine_idx < numDescDMAEngines; engine_idx++) {
        descCacheGlobalOutstanding |= descFetchDMAEngines[engine_idx]->hasOutstandingEvents();
    }
    
    for (int engine_idx = 0; engine_idx < numDescWbDMAEngines; engine_idx++) {
        descCacheGlobalOutstanding |= descWbDMAEngines[engine_idx]->hasOutstandingEvents();
    }
    // Have to check all DMA engines
    for (int engine_idx = 0; engine_idx < numDMAEngines; engine_idx++) {
        descCacheGlobalOutstanding |= dmaEngineArray[engine_idx]->hasOutstandingEvents();
    }
    return descCacheGlobalOutstanding;

}

void
IGbE::RxDescCacheGlobal::serialize(CheckpointOut &cp) const
{
    DescCacheGlobal<RxDesc>::serialize(cp);

    Tick _rdtr_time = 0, _radv_time = 0;

    if (_rdtrEvent.scheduled())
        _rdtr_time = _rdtrEvent.when();
    SERIALIZE_SCALAR(_rdtr_time);
    if (_radvEvent.scheduled())
        _radv_time = _radvEvent.when();
    SERIALIZE_SCALAR(_radv_time);
}

void
IGbE::RxDescCacheGlobal::unserialize(CheckpointIn &cp)
{
    DescCacheGlobal<RxDesc>::unserialize(cp);

    Tick _rdtr_time = 0, _radv_time = 0;
    UNSERIALIZE_SCALAR(_rdtr_time);
    UNSERIALIZE_SCALAR(_radv_time);
    if (_rdtr_time)
        igbe->schedule(_rdtrEvent, _rdtr_time);
    if (_radv_time)
        igbe->schedule(_radvEvent, _radv_time);
}


///////////////////////////// IGbE::TxDescCache //////////////////////////////

IGbE::TxDescCache::TxDescCache(IGbE *i, const std::string n, int qid, int engineIdx, TxDescCacheGlobal *_parent)
    : DescCache<TxDesc>(i,n, false, engineIdx), pktDone(false), parent(_parent),
      pktWaiting(false), queueID(qid),
    pktEvent([this]{ pktComplete(); }, n)
{

}

void
IGbE::TxDescCache::getPacketData(EthPacketPtr p, Addr addr, int size)
{
    assert(pktPtr == NULL);
    assert(pktWaiting == false);

    pktPtr = p;
    dmaAddr = addr;

    pktWaiting = true;

    DPRINTF(EthernetDesc, "TXD[%d] Starting DMA of packet at offset %d\n", queueID, p->length);

    igbe->dmaRead(addr,
                    size, &pktEvent, p->data + p->length,
                    igbe->txReadDelay);

}

void
IGbE::TxDescCache::pktComplete()
{
    assert(pktPtr);

    DPRINTF(EthernetDesc, "TXD[%d] DMAE[%d] of packet complete\n", queueID, dmaEngineIdx);
    DPRINTF(EthernetDpdk, "TXD[%d] DMAE[%d] of packet complete\n", queueID, dmaEngineIdx);

    // Call the global level to process the descriptor
    parent->onDMAComplete(dmaEngineIdx);
    pktPtr = NULL;
    dmaAddr = 0;
    return;
}

bool
IGbE::TxDescCache::packetAvailable()
{
    if (pktDone) {
        // pktDone = false; -> it is set through unsetPacketDone()
        return true;
    }
    return false;
}

bool
IGbE::TxDescCache::hasOutstandingEvents()
{
    return pktEvent.scheduled();
}

////////////////////////////// IGbE::TxDescCacheGlobal //////////////////////////////
IGbE::TxDescCacheGlobal::TxDescCacheGlobal(IGbE *i, const std::string n, int s, int qid, int _numDMAEngines, int _numDescDMAEngines,
                                            bool _nicmemEnable, Tick _nicmemAccessLatency)
    : DescCacheGlobal<TxDesc>(i,n, s, false, _numDMAEngines, _numDescDMAEngines), queueID(qid), roundRobinIdx(0),
      isTcp(false), pktHdrWaiting(false), pktMultiDesc(false),
      completionAddress(0), completionEnabled(false),
      useTso(false), tsoHeaderLen(0), tsoMss(0), tsoTotalLen(0), tsoUsedLen(0),
      tsoPrevSeq(0), tsoPktPayloadBytes(0), tsoLoadedHeader(false),
      tsoPktHasHeader(false), tsoDescBytesUsed(0), tsoCopyBytes(0), tsoPkts(0), tsoDMAEngineIdx(-1),
      nicmemEnable(_nicmemEnable), nicmemAccessLatency(_nicmemAccessLatency),
    headerEvent([this]{ headerComplete(); }, n),
    nullEvent([this]{ nullCallback(); }, n),
    _tadvEvent([this]{ _tadvProcess(); }, n),
    _tidvEvent([this]{ _tidvProcess(); }, n)
{
    annSmFetch = "TX Desc Fetch";
    annSmWb = "TX Desc Writeback";
    annUnusedDescQ = "TX Unused Descriptors";
    annUnusedCacheQ = "TX Unused Descriptor Cache";
    annUsedCacheQ = "TX Used Descriptor Cache";
    annUsedDescQ = "TX Used Descriptors";
    annDescQ = "TX Descriptors";

    // initialize the DMA engine
    assert(numDMAEngines > 0);
    printf("==================TxDescCacheGlobal with %d DMA Engines %d desc DMA Engines==================\n", numDMAEngines, numDescDMAEngines);
    for (int engine_idx = 0; engine_idx < numDMAEngines; engine_idx++) {
        // Treat original TxDescCache as the DMA engine
        std::string dmaEngineName = n + ".DMAEngine" + std::to_string(engine_idx);
        dmaEngineArray[engine_idx] = new TxDescCache(i, dmaEngineName, qid, engine_idx, this);
    }

    if (igbe->enableblueFlame) {
        printf("IGbE::TxDescCacheGlobal: BlueFlame enabled for TX queue %d\n", queueID);
        blueFlameTxFifo.clear();
        bfTxPacketDone = false;
        bfTxEthPktSize = 0;
        bfRecvEthPktSize = 0;
        bfTxDesc = 0;
        evenBlueFlameBuffer.packetDescArray.clear();
        evenBlueFlameBuffer.packetDataArray.clear();
        oddBlueFlameBuffer.packetDescArray.clear();
        oddBlueFlameBuffer.packetDataArray.clear();
    }

    // NicMem initialization
    if (nicmemEnable) {
        printf("IGbE::TxDescCacheGlobal: NicMem enabled for TX queue %d (latency: %lu)\n", queueID, nicmemAccessLatency);
        for (int idx = 0; idx < MAX_DMA_ENGINE_SIZE; idx++) {
            nicmemFetchBufArray[idx] = new NicMemTxDesc[s];
            nicmemWbBufArray[idx] = new NicMemTxDesc[s];
            nicmemCompletionEvents[idx] = new EventFunctionWrapper(
                [this, idx]{ nicmemOnComplete(idx); }, n);
        }
    } else {
        for (int idx = 0; idx < MAX_DMA_ENGINE_SIZE; idx++) {
            nicmemFetchBufArray[idx] = nullptr;
            nicmemWbBufArray[idx] = nullptr;
            nicmemCompletionEvents[idx] = nullptr;
        }
    }
}

IGbE::TxDescCacheGlobal::~TxDescCacheGlobal()
{
    // Clean up BlueFlame FIFO
    for (auto it = blueFlameTxFifo.begin(); it != blueFlameTxFifo.end(); ++it) {
        delete[] it->packetData;
    }
    blueFlameTxFifo.clear();

    // Clean up NicMem resources
    if (nicmemEnable) {
        for (int idx = 0; idx < MAX_DMA_ENGINE_SIZE; idx++) {
            delete[] nicmemFetchBufArray[idx];
            delete[] nicmemWbBufArray[idx];
            delete nicmemCompletionEvents[idx];
        }
        inlineHdrMap.clear();
    }
}

////////////////////////////// NicMem name-hiding overrides //////////////////////////////

void
IGbE::TxDescCacheGlobal::fetchDescriptorsGlobal()
{
    if (!nicmemEnable) {
        DescCacheGlobal<TxDesc>::fetchDescriptorsGlobal();
        return;
    }

    // NicMem mode: fetch 32B descriptors
    size_t max_to_fetch;

    if (descTail() >= curFetchDMAPnt)
        max_to_fetch = descTail() - curFetchDMAPnt;
    else {
        assert(descLen() >= curFetchDMAPnt);
        max_to_fetch = descLen() - curFetchDMAPnt;
    }

    size_t totalUsed = usedCache.size() + unusedCache.size() + descProcessing() +
                       curFetchingNum;
    size_t free_cache = (static_cast<size_t>(size) >= totalUsed) ? (static_cast<size_t>(size) - totalUsed) : 0;
    max_to_fetch = std::min(max_to_fetch, free_cache);

    DPRINTF(EthernetDesc, "NicMem: Fetching descriptors head: %d tail: "
            "%d len: %d cachePnt: %d curFetchDMAPnt: %d max_to_fetch: %d descleft: %d free_cache: %d\n",
            descHead(), descTail(), descLen(), cachePnt, curFetchDMAPnt,
            max_to_fetch, descLeft(), free_cache);

    if (max_to_fetch == 0)
        return;

    if (!hasFreeFetchDMAEngine()) {
        DPRINTF(EthernetDesc, "NicMem: No free fetch DMA engine\n");
        return;
    }
    int fetchDMAEngineIdx = getFreeFetchDMAEngine();
    assert(fetchDMAEngineIdx != -1);

    descFetchDMAEngineWorking[fetchDMAEngineIdx] = true;
    descFetchDMAEngineDone[fetchDMAEngineIdx] = false;
    descFetchBaseIdx[fetchDMAEngineIdx] = curFetchDMAPnt;
    descFetchNum[fetchDMAEngineIdx] = max_to_fetch;

    DPRINTF(EthernetDesc, "NicMem: Fetching %d descriptors (32B each) from %d\n",
            max_to_fetch, curFetchDMAPnt);

    // Register the fetch with 32B descriptor size
    descFetchDMAEngines[fetchDMAEngineIdx]->fetchRegister(
        pciToDma(descBase() + curFetchDMAPnt * sizeof(NicMemTxDesc)),
        max_to_fetch * sizeof(NicMemTxDesc), max_to_fetch,
        nicmemFetchBufArray[fetchDMAEngineIdx]);

    // push to the fetchDMAJobQueue
    for (size_t i = 0; i < fetchDMAJobQueue.size(); i++) {
        if (fetchDMAJobQueue[i] == fetchDMAEngineIdx) {
            assert(0 && "FetchDMAJobQueue already has the same DMA engine");
        }
    }
    fetchDMAJobQueue.push_back(fetchDMAEngineIdx);

    curFetchingNum += max_to_fetch;
    curFetchDMAPnt += max_to_fetch;

    if (curFetchDMAPnt >= descLen())
        curFetchDMAPnt -= descLen();
}

void
IGbE::TxDescCacheGlobal::fetchCompleteGlobal(int dmaEngineIdx)
{
    if (!nicmemEnable) {
        DescCacheGlobal<TxDesc>::fetchCompleteGlobal(dmaEngineIdx);
        return;
    }

    // NicMem mode: unpack 32B NicMemTxDesc into TxDesc + inline header
    assert(dmaEngineIdx >= 0 && dmaEngineIdx < numDescDMAEngines);
    descFetchDMAEngineDone[dmaEngineIdx] = true;

    igbe->etherDeviceStats.metaDMABytes += descFetchNum[dmaEngineIdx] * sizeof(NicMemTxDesc);
    igbe->etherDeviceStats.txDescFetchBytes += descFetchNum[dmaEngineIdx] * sizeof(NicMemTxDesc);

    assert(fetchDMAJobQueue.size() > 0);
    if (fetchDMAJobQueue.front() == dmaEngineIdx) {
        do {
            int oldCp = cachePnt;
            int popIdx = fetchDMAJobQueue.front();
            fetchDMAJobQueue.pop_front();

            assert(descFetchNum[popIdx] != -1);
            assert(curFetchingNum >= descFetchNum[popIdx]);
            curFetchingNum -= descFetchNum[popIdx];

            // Unpack NicMemTxDesc -> TxDesc + inline header
            TxDesc *newDesc;
            for (int x = 0; x < descFetchNum[popIdx]; x++) {
                NicMemTxDesc *nmDesc = &nicmemFetchBufArray[popIdx][x];
                newDesc = new TxDesc;
                newDesc->d1 = nmDesc->d1;
                newDesc->d2 = nmDesc->d2;

                // Store inline header
                std::array<uint8_t, NICMEM_INLINE_HDR_SIZE> hdr;
                memcpy(hdr.data(), nmDesc->inline_hdr, NICMEM_INLINE_HDR_SIZE);
                inlineHdrMap[newDesc] = hdr;

                unusedCache.push_back(newDesc);
            }

            cachePnt += descFetchNum[popIdx];
            assert(cachePnt <= descLen());
            if (cachePnt == descLen())
                cachePnt = 0;

            DPRINTF(EthernetDesc, "NicMem: Fetching complete cachePnt %d -> %d\n",
                    oldCp, cachePnt);

            descFetchDMAEngineWorking[popIdx] = false;
            descFetchDMAEngineDone[popIdx] = false;
            descFetchBaseIdx[popIdx] = -1;
            descFetchNum[popIdx] = -1;

        } while (fetchDMAJobQueue.size() > 0 &&
                 descFetchDMAEngineDone[fetchDMAJobQueue.front()] == true);
    } else {
        DPRINTF(EthernetDesc, "NicMem: FetchDMAJobQueue front (%d) is not the current DMA engine (%d)\n",
                fetchDMAJobQueue.front(), dmaEngineIdx);
    }

    enableSm();
    igbe->checkDrain();
}

void
IGbE::TxDescCacheGlobal::writebackGlobal(Addr aMask)
{
    if (!nicmemEnable) {
        DescCacheGlobal<TxDesc>::writebackGlobal(aMask);
        return;
    }

    // NicMem mode: write back 32B descriptors
    int curHead = descHead();
    int max_to_wb = usedCache.size();
    assert(max_to_wb >= curWbingNum);
    max_to_wb -= curWbingNum;

    moreToWb = false;
    wbAlignment = aMask;

    DPRINTF(EthernetDesc, "NicMem: Writing back descriptors head: %d tail: "
            "%d len: %d cachePnt: %d curWbDMAPnt: %d max_to_wb: %d usedCache: %d descleft: %d\n",
            curHead, descTail(), descLen(), cachePnt, curWbDMAPnt, max_to_wb,
            usedCache.size(), descLeft());

    if (max_to_wb + curWbDMAPnt >= descLen()) {
        max_to_wb = descLen() - curWbDMAPnt;
        moreToWb = true;
    } else if (wbAlignment != 0) {
        max_to_wb = max_to_wb & ~wbAlignment;
    }

    if (max_to_wb <= 0)
        return;

    if (!hasFreeWbDMAEngine()) {
        DPRINTF(EthernetDesc, "NicMem: No free wb DMA engine\n");
        moreToWb = true;
        return;
    }
    int wbDMAEngineIdx = getFreeWbDMAEngine();
    assert(wbDMAEngineIdx != -1);

    descWbDMAEngineWorking[wbDMAEngineIdx] = true;
    descWbDMAEngineDone[wbDMAEngineIdx] = false;
    descWbBaseIdx[wbDMAEngineIdx] = curWbDMAPnt;
    descWbNum[wbDMAEngineIdx] = max_to_wb;

    // Convert TxDesc back to NicMemTxDesc (32B) in wb buffer
    assert(curWbingNum + max_to_wb <= usedCache.size());
    for (int x = 0; x < max_to_wb; x++) {
        TxDesc *desc = usedCache[x + curWbingNum];
        NicMemTxDesc *nmDesc = &nicmemWbBufArray[wbDMAEngineIdx][x];
        nmDesc->d1 = desc->d1;
        nmDesc->d2 = desc->d2;
        // Copy inline header back (for completeness)
        auto it = inlineHdrMap.find(desc);
        if (it != inlineHdrMap.end()) {
            memcpy(nmDesc->inline_hdr, it->second.data(), NICMEM_INLINE_HDR_SIZE);
        } else {
            memset(nmDesc->inline_hdr, 0, NICMEM_INLINE_HDR_SIZE);
        }
    }

    // DMA write back with 32B descriptor size
    descWbDMAEngines[wbDMAEngineIdx]->writebackRegister(
        pciToDma(descBase() + curWbDMAPnt * sizeof(NicMemTxDesc)),
        max_to_wb * sizeof(NicMemTxDesc), max_to_wb,
        nicmemWbBufArray[wbDMAEngineIdx]);

    for (size_t i = 0; i < wbDMAJobQueue.size(); i++) {
        if (wbDMAJobQueue[i] == wbDMAEngineIdx) {
            assert(0 && "WbDMAJobQueue already has the same DMA engine");
        }
    }
    wbDMAJobQueue.push_back(wbDMAEngineIdx);

    curWbingNum += max_to_wb;
    curWbDMAPnt += max_to_wb;
    if (curWbDMAPnt >= descLen())
        curWbDMAPnt -= descLen();
}

void
IGbE::TxDescCacheGlobal::wbCompleteGlobal(int dmaEngineIdx)
{
    if (!nicmemEnable) {
        DescCacheGlobal<TxDesc>::wbCompleteGlobal(dmaEngineIdx);
        return;
    }

    // NicMem mode: same as base but clean up inlineHdrMap entries
    assert(dmaEngineIdx >= 0 && dmaEngineIdx < numDescWbDMAEngines);
    descWbDMAEngineDone[dmaEngineIdx] = true;

    igbe->etherDeviceStats.metaDMABytes += descWbNum[dmaEngineIdx] * sizeof(NicMemTxDesc);

    assert(wbDMAJobQueue.size() > 0);
    if (wbDMAJobQueue.front() == dmaEngineIdx) {
        do {
            long curHead = descHead();
            long oldHead = curHead;
            int popIdx = wbDMAJobQueue.front();
            wbDMAJobQueue.pop_front();

            assert(descWbNum[popIdx] != -1);
            assert(curWbingNum >= descWbNum[popIdx]);
            curWbingNum -= descWbNum[popIdx];

            for (int x = 0; x < descWbNum[popIdx]; x++) {
                assert(usedCache.size());
                // Clean up inlineHdrMap before deleting the descriptor
                inlineHdrMap.erase(usedCache[0]);
                delete usedCache[0];
                usedCache.pop_front();
            }

            curHead += descWbNum[popIdx];
            if (curHead >= descLen())
                curHead -= descLen();
            updateHead(curHead);

            DPRINTF(EthernetDesc, "NicMem: Writeback complete curHead %d -> %d\n",
                    oldHead, curHead);

            descWbDMAEngineWorking[popIdx] = false;
            descWbDMAEngineDone[popIdx] = false;
            descWbBaseIdx[popIdx] = -1;
            descWbNum[popIdx] = -1;

        } while (wbDMAJobQueue.size() > 0 &&
                 descWbDMAEngineDone[wbDMAJobQueue.front()] == true);
    } else {
        DPRINTF(EthernetDesc, "NicMem: WbDMAJobQueue front (%d) is not the current DMA engine (%d)\n",
                wbDMAJobQueue.front(), dmaEngineIdx);
    }

    actionAfterWb();
    if (moreToWb) {
        moreToWb = false;
        DPRINTF(EthernetDesc, "NicMem: Writeback has more todo\n");
        writebackGlobal(wbAlignment);
    }

    igbe->checkDrain();
    fetchAfterWb();
}

////////////////////////////// End NicMem overrides //////////////////////////////

void
IGbE::TxDescCacheGlobal::processContextDesc()
{
    TxDesc *desc;

    DPRINTF(EthernetDesc, "TXD[%d] Checking and  processing context descriptors\n", queueID);

    while (!useTso && unusedCache.size() &&
           txd_op::isContext(unusedCache.front())) {
        DPRINTF(EthernetDesc, "TXD[%d] Got context descriptor type...\n", queueID);

        desc = unusedCache.front();
        DPRINTF(EthernetDesc, "TXD[%d] Descriptor upper: %#x lower: %#X\n", queueID,
                desc->d1, desc->d2);


        // is this going to be a tcp or udp packet?
        isTcp = txd_op::tcp(desc) ? true : false;

        // setup all the TSO variables, they'll be ignored if we don't use
        // tso for this connection
        tsoHeaderLen = txd_op::hdrlen(desc);
        tsoMss  = txd_op::mss(desc);

        if (txd_op::isType(desc, txd_op::TXD_CNXT) && txd_op::tse(desc)) {
            DPRINTF(EthernetDesc, "TXD[%d] TCP offload enabled for packet hdrlen: "
                    "%d mss: %d paylen %d\n", queueID, txd_op::hdrlen(desc),
                    txd_op::mss(desc), txd_op::getLen(desc));
            useTso = true;
            tsoTotalLen = txd_op::getLen(desc);
            tsoLoadedHeader = false;
            tsoDescBytesUsed = 0;
            tsoUsedLen = 0;
            tsoPrevSeq = 0;
            tsoPktHasHeader = false;
            tsoPkts = 0;
            tsoCopyBytes = 0;
        }

        txd_op::setDd(desc);
        unusedCache.pop_front();
        usedCache.push_back(desc);
    }

    if (!unusedCache.size())
        return;

    desc = unusedCache.front();
    if (!useTso && txd_op::isType(desc, txd_op::TXD_ADVDATA) &&
        txd_op::tse(desc)) {
        DPRINTF(EthernetDesc, "TXD[%d] TCP offload(adv) enabled for packet "
                "hdrlen: %d mss: %d paylen %d\n", queueID,
                tsoHeaderLen, tsoMss, txd_op::getTsoLen(desc));
        useTso = true;
        tsoTotalLen = txd_op::getTsoLen(desc);
        tsoLoadedHeader = false;
        tsoDescBytesUsed = 0;
        tsoUsedLen = 0;
        tsoPrevSeq = 0;
        tsoPktHasHeader = false;
        tsoPkts = 0;
    }

    if (useTso && !tsoLoadedHeader) {
        // we need to fetch a header
        DPRINTF(EthernetDesc, "TXD[%d] Starting DMA of TSO header\n", queueID);
        assert(txd_op::isData(desc) && txd_op::getLen(desc) >= tsoHeaderLen);
        pktHdrWaiting = true;
        assert(tsoHeaderLen <= 256);
        igbe->dmaRead(pciToDma(txd_op::getBuf(desc)),
                      tsoHeaderLen, &headerEvent, tsoHeader, 0);
    }
}

void
IGbE::TxDescCacheGlobal::headerComplete()
{
    DPRINTF(EthernetDesc, "TXD[%d] TSO: Fetching TSO header complete\n", queueID);
    pktHdrWaiting = false;

    assert(unusedCache.size());
    TxDesc *desc = unusedCache.front();
    DPRINTF(EthernetDesc, "TXD[%d] TSO: len: %d tsoHeaderLen: %d\n", queueID,
            txd_op::getLen(desc), tsoHeaderLen);

    if (txd_op::getLen(desc) == tsoHeaderLen) {
        tsoDescBytesUsed = 0;
        tsoLoadedHeader = true;
        unusedCache.pop_front();
        usedCache.push_back(desc);
    } else {
        DPRINTF(EthernetDesc, "TXD[%d] TSO: header part of larger payload\n", queueID);
        tsoDescBytesUsed = tsoHeaderLen;
        tsoLoadedHeader = true;
    }
    enableSm();
    igbe->checkDrain();
}

unsigned
IGbE::TxDescCacheGlobal::getPacketSize()
{
    if (!unusedCache.size())
        return 0;
    
    // For debugging, print the descriptor info (datalen) inside the unusedCache
    unsigned unusedSize = unusedCache.size();
    DPRINTF(EthernetDpdk, "TXD[%d] At getPacketSize. Check unusedCache status with size: %u\n", unusedSize);
    for (unsigned i = 0; i < unusedSize; i++) {
        TxDesc *desc = unusedCache[i];
        DPRINTF(EthernetDpdk, "TXD[%d] unusedCache[%d]: datalen: %u\n", queueID, i, txd_op::getLen(desc));
    }
        

    DPRINTF(EthernetDesc, "TXD[%d] Starting processing of descriptor\n", queueID);
    DPRINTF(EthernetDpdk, "TXD[%d] Starting processing of descriptor\n", queueID);
    assert(!useTso || tsoLoadedHeader);
    TxDesc *desc = unusedCache.front();

    if (useTso) {
        DPRINTF(EthernetDesc, "TXD[%d] getPacket(): TxDescriptor data "
                "d1: %#llx d2: %#llx\n", queueID, desc->d1, desc->d2);
        DPRINTF(EthernetDesc, "TXD[%d] TSO: use: %d hdrlen: %d mss: %d total: %d "
                "used: %d loaded hdr: %d\n", queueID, useTso, tsoHeaderLen, tsoMss,
                tsoTotalLen, tsoUsedLen, tsoLoadedHeader);

        if (tsoPktHasHeader) {
            assert(tsoDMAEngineIdx != -1);
            EthPacketPtr p = processingPktArray[tsoDMAEngineIdx];
            assert(p != NULL);
            tsoCopyBytes =  std::min((tsoMss + tsoHeaderLen) - p->length,
                                     txd_op::getLen(desc) - tsoDescBytesUsed);
        }
        else {
            tsoCopyBytes =  std::min(tsoMss,
                                     txd_op::getLen(desc) - tsoDescBytesUsed);
        }
        unsigned pkt_size =
            tsoCopyBytes + (tsoPktHasHeader ? 0 : tsoHeaderLen);

        DPRINTF(EthernetDesc, "TXD[%d] TSO: descBytesUsed: %d copyBytes: %d "
                "this descLen: %d\n", queueID,
                tsoDescBytesUsed, tsoCopyBytes, txd_op::getLen(desc));
        DPRINTF(EthernetDesc, "TXD[%d] TSO: pktHasHeader: %d\n", queueID, tsoPktHasHeader);
        DPRINTF(EthernetDesc, "TXD[%d] TSO: Next packet is %d bytes\n", queueID, pkt_size);
        return pkt_size;
    }

    DPRINTF(EthernetDesc, "TXD[%d] Next TX packet is %d bytes\n", queueID,
            txd_op::getLen(unusedCache.front()));
    return txd_op::getLen(desc);
}

void
IGbE::TxDescCacheGlobal::getPacketDataGlobal()
{   
    assert(unusedCache.size());

    TxDesc *desc;
    desc = unusedCache.front();

    DPRINTF(EthernetDesc, "TXD[%d] getPacketData(): TxDescriptor data "
            "d1: %#llx d2: %#llx\n", queueID, desc->d1, desc->d2);
    assert((txd_op::isLegacy(desc) || txd_op::isData(desc)) &&
           txd_op::getLen(desc));

    if (!useTso) {
        EthPacketPtr p = std::make_shared<EthPacketData>(16384);
        assert(hasFreeDMAEngine());
        int idx = getFreeDMAEngine();
        assert(idx != -1);
        assert(processingPktArray[idx] == NULL);
        assert(processingCache[idx].desc == NULL);
        processingPktArray[idx] = p;
        processingCache[idx].desc = desc;
        processingCache[idx].seqIdx = nextSeqToProcess++;
        processingCache[idx].done = false;
        unusedCache.pop_front();

        if (nicmemEnable) {
            // NicMem mode: copy inline header, schedule NIC memory latency
            auto it = inlineHdrMap.find(desc);
            if (it != inlineHdrMap.end()) {
                memcpy(p->data, it->second.data(), NICMEM_INLINE_HDR_SIZE);
            }

            // Mark engine slot as busy (reuse dmaEngineArray flags for tracking)
            dmaEngineArray[idx]->setPktWaiting(true);

            // NIC-local memory access uses fixed latency regardless of payload size.
            // The NIC reads remaining payload from on-NIC SRAM/DRAM in a single
            // burst — no PCIe round-trips needed — so latency is constant.
            unsigned pktLen = txd_op::getLen(desc);
            Tick totalLatency = nicmemAccessLatency;

            DPRINTF(EthernetDesc, "TXD[%d] NicMem: scheduling completion after %lu ticks "
                    "for %d byte packet (engine %d)\n",
                    queueID, totalLatency, pktLen, idx);

            // Schedule NIC memory access latency for the remaining payload
            igbe->schedule(*nicmemCompletionEvents[idx],
                           curTick() + totalLatency);
        } else {
            // Normal mode: DMA packet data from host memory
            // Call dmaEngine's getPacketData
            dmaEngineArray[idx]->getPacketData(p, pciToDma(txd_op::getBuf(desc)),
                            txd_op::getLen(desc));
        }
    } else {
        // useTso
        if (tsoDMAEngineIdx == -1) {
            // First descriptor of TSO packet
            EthPacketPtr p = std::make_shared<EthPacketData>(16384);
            assert(hasFreeDMAEngine());
            tsoDMAEngineIdx = getFreeDMAEngine();
            assert(tsoDMAEngineIdx != -1);
            assert(processingPktArray[tsoDMAEngineIdx] == NULL);
            processingPktArray[tsoDMAEngineIdx] = p;
        }
        assert(processingPktArray[tsoDMAEngineIdx] != NULL);
        assert(tsoLoadedHeader);
        if (!tsoPktHasHeader) {
            DPRINTF(EthernetDesc,
                    "TXD[%d] Loading TSO header (%d bytes) into start of packet\n", queueID,
                    tsoHeaderLen);
            memcpy(processingPktArray[tsoDMAEngineIdx]->data, &tsoHeader,
                   tsoHeaderLen);
            processingPktArray[tsoDMAEngineIdx]->length += tsoHeaderLen;
            tsoPktHasHeader = true;
        }
        assert(processingCache[tsoDMAEngineIdx].desc == NULL);
        processingCache[tsoDMAEngineIdx].desc = desc;
        processingCache[tsoDMAEngineIdx].seqIdx = nextSeqToProcess++;
        processingCache[tsoDMAEngineIdx].done = false;
        unusedCache.pop_front();

        // Call dmaEngine's getPacketData
        assert(tsoCopyBytes > 0);
        dmaEngineArray[tsoDMAEngineIdx]->getPacketData(processingPktArray[tsoDMAEngineIdx], 
                        pciToDma(txd_op::getBuf(desc)) + tsoDescBytesUsed,
                        tsoCopyBytes);
        tsoDescBytesUsed += tsoCopyBytes;
        assert(tsoDescBytesUsed <= txd_op::getLen(desc));
    }
}

void
IGbE::TxDescCacheGlobal::onDMAComplete(int engineIdx)
{
    assert(engineIdx < numDMAEngines);
    TxDescCache *dmaEngine = dmaEngineArray[engineIdx];
    assert(dmaEngine != NULL);

    // Get the info from the DMA engine
    EthPacketPtr pktPtr = processingPktArray[engineIdx];
    assert(pktPtr != NULL);
    TxDesc *desc = processingCache[engineIdx].desc;
    assert(desc != NULL);

    assert((txd_op::isLegacy(desc) || txd_op::isData(desc)) &&
           txd_op::getLen(desc));
    
    DPRINTF(EthernetDesc, "TXD[%d] TxDescriptor data d1: %#llx d2: %#llx\n", queueID,
            desc->d1, desc->d2);

    // Set the length of the data in the EtherPacket
    if (useTso) {
        DPRINTF(EthernetDesc, "TXD[%d] TSO: use: %d hdrlen: %d mss: %d total: %d "
            "used: %d loaded hdr: %d\n", queueID, useTso, tsoHeaderLen, tsoMss,
            tsoTotalLen, tsoUsedLen, tsoLoadedHeader);
        pktPtr->simLength += tsoCopyBytes;
        pktPtr->length += tsoCopyBytes;
        tsoUsedLen += tsoCopyBytes;
        DPRINTF(EthernetDesc, "TXD[%d] TSO: descBytesUsed: %d copyBytes: %d\n", queueID,
            tsoDescBytesUsed, tsoCopyBytes);
    } else {
        pktPtr->simLength += txd_op::getLen(desc);
        pktPtr->length += txd_op::getLen(desc);
    }

    if ((!txd_op::eop(desc) && !useTso) ||
        (pktPtr->length < ( tsoMss + tsoHeaderLen) &&
         tsoTotalLen != tsoUsedLen && useTso)) {
        assert(!useTso || (tsoDescBytesUsed == txd_op::getLen(desc)));

        processingCache[engineIdx].done = true;

        // Call to the manage the used cache and the processingCache to meet the sequence
        manageUsedCache();

        tsoDescBytesUsed = 0;
        dmaEngine->setPktDone(true);
        dmaEngine->setPktWaiting(false);

        pktMultiDesc = true;

        DPRINTF(EthernetDesc, "TXD[%d] Partial Packet Descriptor of %d bytes Done\n", queueID,
                pktPtr->length);

        enableSm();
        igbe->checkDrain();
        return;
    }

    pktMultiDesc = false;
    // no support for vlans
    assert(!txd_op::vle(desc));

    // we only support single packet descriptors at this point
    if (!useTso)
        assert(txd_op::eop(desc));

    // set that this packet is done
    if (txd_op::rs(desc))
        txd_op::setDd(desc);

    DPRINTF(EthernetDesc, "TXD[%d] TxDescriptor data d1: %#llx d2: %#llx\n", queueID,
            desc->d1, desc->d2);
    
    if (useTso) {
        IpPtr ip(pktPtr);
        Ip6Ptr ip6(pktPtr);
        if (ip) {
            DPRINTF(EthernetDesc, "TXD[%d] TSO: Modifying IP header. Id + %d\n", queueID,
                    tsoPkts);
            ip->id(ip->id() + tsoPkts++);
            ip->len(pktPtr->length - EthPtr(pktPtr)->size());
        }
        if (ip6)
            ip6->plen(pktPtr->length - EthPtr(pktPtr)->size());
        TcpPtr tcp = ip ? TcpPtr(ip) : TcpPtr(ip6);
        if (tcp) {
            DPRINTF(EthernetDesc,
                    "TXD[%d] TSO: Modifying TCP header. old seq %d + %d\n", queueID,
                    tcp->seq(), tsoPrevSeq);
            tcp->seq(tcp->seq() + tsoPrevSeq);
            if (tsoUsedLen != tsoTotalLen)
                tcp->flags(tcp->flags() & ~9); // clear fin & psh
        }
        UdpPtr udp = ip ? UdpPtr(ip) : UdpPtr(ip6);
        if (udp) {
            DPRINTF(EthernetDesc, "TXD[%d] TSO: Modifying UDP header.\n", queueID);
            udp->len(pktPtr->length - EthPtr(pktPtr)->size());
        }
        tsoPrevSeq = tsoUsedLen;
    }

    if (debug::EthernetDesc) {
        IpPtr ip(pktPtr);
        if (ip)
            DPRINTF(EthernetDesc, "TXD[%d] Proccesing Ip packet with Id=%d\n", queueID,
                    ip->id());
        else
            DPRINTF(EthernetSM, "TXD[%d] Proccesing Non-Ip packet\n", queueID);
    }

    // Checksums are only ofloaded for new descriptor types
    if (txd_op::isData(desc) && (txd_op::ixsm(desc) || txd_op::txsm(desc))) {
        DPRINTF(EthernetDesc, "TXD[%d] Calculating checksums for packet\n", queueID);
        IpPtr ip(pktPtr);
        Ip6Ptr ip6(pktPtr);
        assert(ip || ip6);
        if (ip && txd_op::ixsm(desc)) {
            ip->sum(0);
            ip->sum(cksum(ip));
            igbe->etherDeviceStats.txIpChecksums++;
            DPRINTF(EthernetDesc, "TXD[%d] Calculated IP checksum\n", queueID);
        }
        if (txd_op::txsm(desc)) {
            TcpPtr tcp = ip ? TcpPtr(ip) : TcpPtr(ip6);
            UdpPtr udp = ip ? UdpPtr(ip) : UdpPtr(ip6);
            if (tcp) {
                tcp->sum(0);
                tcp->sum(cksum(tcp));
                igbe->etherDeviceStats.txTcpChecksums++;
                DPRINTF(EthernetDesc, "TXD[%d] Calculated TCP checksum\n", queueID);
            } else if (udp) {
                assert(udp);
                udp->sum(0);
                udp->sum(cksum(udp));
                igbe->etherDeviceStats.txUdpChecksums++;
                DPRINTF(EthernetDesc, "TXD[%d] Calculated UDP checksum\n", queueID);
            } else {
                panic("Told to checksum, but don't know how\n");
            }
        }
    }

    if (txd_op::ide(desc)) {
        // Deal with the rx timer interrupts
        DPRINTF(EthernetDesc, "TXD[%d] Descriptor had IDE set\n", queueID);
        if (igbe->regs.tidv.idv()) {
            Tick delay = igbe->regs.tidv.idv() * igbe->intClock();
            DPRINTF(EthernetDesc, "TXD[%d] setting tidv\n", queueID);
            igbe->reschedule(_tidvEvent, curTick() + delay, true);
        }

        if (igbe->regs.tadv.idv() && igbe->regs.tidv.idv()) {
            Tick delay = igbe->regs.tadv.idv() * igbe->intClock();
            DPRINTF(EthernetDesc, "TXD[%d] setting tadv\n", queueID);
            if (!_tadvEvent.scheduled()) {
                igbe->schedule(_tadvEvent, curTick() + delay);
            }
        }
    }

    if (!useTso ||  txd_op::getLen(desc) == tsoDescBytesUsed) {
        DPRINTF(EthernetDesc, "TXD[%d] Descriptor Done\n", queueID);
        processingCache[engineIdx].done = true;

        // Call to the manage the used cache and the processingCache to meet the sequence
        manageUsedCache();

        tsoDescBytesUsed = 0;
    }

    if (useTso && tsoUsedLen == tsoTotalLen) {
        useTso = false;
        tsoDMAEngineIdx = -1;
    }

    DPRINTF(EthernetDesc,
            "TXD[%d] ------Packet of %d bytes ready for transmission-------\n", queueID,
            pktPtr->length);
    DPRINTF(EthernetDpdk,
            "TXD[%d] ------Packet of %d bytes ready for transmission-------\n", queueID,
            pktPtr->length);
    
    igbe->etherDeviceStats.txDMABytes += pktPtr->length;

    dmaEngine->setPktDone(true);
    dmaEngine->setPktWaiting(false);
    tsoPktHasHeader = false;

    size_t usedCacheSize = usedCache.size();
    assert(usedCacheSize >= curWbingNum);
    size_t ableWBSize = usedCacheSize - curWbingNum;
    if (igbe->regs.txdctl_array[queueID].wthresh() == 0) {
        DPRINTF(EthernetDesc, "TXD[%d] WTHRESH == 0, writing back descriptor\n", queueID);
        DPRINTF(EthernetDpdk, "TXD[%d] WTHRESH == 0, writing back descriptor\n", queueID);
        writebackGlobal(0);
    } else if (!igbe->regs.txdctl_array[queueID].gran() && igbe->regs.txdctl_array[queueID].wthresh() <=
               descInBlock(ableWBSize)) {
        DPRINTF(EthernetDesc, "TXD[%d] used > WTHRESH, writing back descriptor\n", queueID);
        DPRINTF(EthernetDpdk, "TXD[%d] used > WTHRESH, writing back descriptor\n", queueID);
        writebackGlobal((igbe->cacheBlockSize()-1)>>4);
    } else if (igbe->regs.txdctl_array[queueID].wthresh() <= ableWBSize) {
        DPRINTF(EthernetDesc, "TXD[%d] used > WTHRESH, writing back descriptor\n", queueID);
        DPRINTF(EthernetDpdk, "TXD[%d] used > WTHRESH, writing back descriptor\n", queueID);
        writebackGlobal((igbe->cacheBlockSize()-1)>>4);
    }

    enableSm();
    igbe->checkDrain();
    return;
}

void
IGbE::TxDescCacheGlobal::nicmemOnComplete(int engineIdx)
{
    assert(nicmemEnable);
    assert(engineIdx < numDMAEngines);

    EthPacketPtr pktPtr = processingPktArray[engineIdx];
    assert(pktPtr != NULL);
    TxDesc *desc = processingCache[engineIdx].desc;
    assert(desc != NULL);

    assert((txd_op::isLegacy(desc) || txd_op::isData(desc)) &&
           txd_op::getLen(desc));

    DPRINTF(EthernetDesc, "TXD[%d] NicMem: onComplete for engine %d, desc d1: %#llx d2: %#llx\n",
            queueID, engineIdx, desc->d1, desc->d2);

    // Set packet length to full descriptor length
    pktPtr->simLength += txd_op::getLen(desc);
    pktPtr->length += txd_op::getLen(desc);

    pktMultiDesc = false;

    // no support for vlans
    assert(!txd_op::vle(desc));
    assert(txd_op::eop(desc));

    // Set descriptor done bit
    if (txd_op::rs(desc))
        txd_op::setDd(desc);

    DPRINTF(EthernetDesc, "TXD[%d] NicMem: TxDescriptor data d1: %#llx d2: %#llx\n",
            queueID, desc->d1, desc->d2);

    // Handle interrupt delay
    if (txd_op::ide(desc)) {
        if (igbe->regs.tidv.idv()) {
            Tick delay = igbe->regs.tidv.idv() * igbe->intClock();
            DPRINTF(EthernetDesc, "TXD[%d] NicMem: setting tidv\n", queueID);
            igbe->reschedule(_tidvEvent, curTick() + delay, true);
        }

        if (igbe->regs.tadv.idv() && igbe->regs.tidv.idv()) {
            Tick delay = igbe->regs.tadv.idv() * igbe->intClock();
            DPRINTF(EthernetDesc, "TXD[%d] NicMem: setting tadv\n", queueID);
            if (!_tadvEvent.scheduled()) {
                igbe->schedule(_tadvEvent, curTick() + delay);
            }
        }
    }

    DPRINTF(EthernetDesc, "TXD[%d] NicMem: Descriptor Done\n", queueID);
    processingCache[engineIdx].done = true;
    manageUsedCache();

    DPRINTF(EthernetDesc,
            "TXD[%d] NicMem: ------Packet of %d bytes ready for transmission-------\n",
            queueID, pktPtr->length);

    igbe->etherDeviceStats.txDMABytes += pktPtr->length;

    dmaEngineArray[engineIdx]->setPktDone(true);
    dmaEngineArray[engineIdx]->setPktWaiting(false);

    // Trigger writeback
    size_t usedCacheSize = usedCache.size();
    assert(usedCacheSize >= curWbingNum);
    size_t ableWBSize = usedCacheSize - curWbingNum;
    if (igbe->regs.txdctl_array[queueID].wthresh() == 0) {
        DPRINTF(EthernetDesc, "TXD[%d] NicMem: WTHRESH == 0, writing back descriptor\n", queueID);
        writebackGlobal(0);
    } else if (!igbe->regs.txdctl_array[queueID].gran() && igbe->regs.txdctl_array[queueID].wthresh() <=
               descInBlock(ableWBSize)) {
        DPRINTF(EthernetDesc, "TXD[%d] NicMem: used > WTHRESH, writing back descriptor\n", queueID);
        writebackGlobal((igbe->cacheBlockSize()-1)>>4);
    } else if (igbe->regs.txdctl_array[queueID].wthresh() <= ableWBSize) {
        DPRINTF(EthernetDesc, "TXD[%d] NicMem: used > WTHRESH, writing back descriptor\n", queueID);
        writebackGlobal((igbe->cacheBlockSize()-1)>>4);
    }

    enableSm();
    igbe->checkDrain();
}

bool
IGbE::TxDescCacheGlobal::hasReadyEthPacket()
{
    // Check each DMA engine has ready packet
    // Ready packet: pktDone == true && pktWaiting == false && pktPtr != NULL && pktMultiDesc == false && pktPtr->length > 0
    for (int engine_idx = 0; engine_idx < numDMAEngines; engine_idx++) {
        if (!pktMultiDesc &&
            dmaEngineArray[engine_idx]->packetAvailable() && 
            processingPktArray[engine_idx] != NULL &&
            processingPktArray[engine_idx]->length > 0) {
            
            return true;
        }
    }
    return false;
}

EthPacketPtr 
IGbE::TxDescCacheGlobal::getReadyEthPacket()
{
    assert(hasReadyEthPacket());
    EthPacketPtr pktPtr = NULL;
    for (int i = 0; i < numDMAEngines; i++) {
        int engine_idx = (roundRobinIdx + i) % numDMAEngines;
        if (!pktMultiDesc &&
            dmaEngineArray[engine_idx]->packetAvailable() && 
            processingPktArray[engine_idx] != NULL &&
            processingPktArray[engine_idx]->length > 0) {
            
            pktPtr = processingPktArray[engine_idx];
            // Reset the DMA engine
            processingPktArray[engine_idx] = NULL;
            dmaEngineArray[engine_idx]->unsetPacketDone();
            assert(dmaEngineArray[engine_idx]->packetWaiting() == false);
            
            roundRobinIdx = (engine_idx + 1) % numDMAEngines;
            break;
        }   
    }
    return pktPtr;
}

void
IGbE::TxDescCacheGlobal::manageUsedCache()
{
    bool progress = true;
    while (progress) {
        progress = false;

        for (int engine_idx = 0; engine_idx < numDMAEngines; engine_idx++) {
            if (processingCache[engine_idx].done &&
                processingCache[engine_idx].seqIdx == nextSeqToWriteback) {

                TxDesc *desc = processingCache[engine_idx].desc;
                assert(desc != NULL);

                usedCache.push_back(desc);
                processingCache[engine_idx].desc = NULL;
                processingCache[engine_idx].seqIdx = 0;
                processingCache[engine_idx].done = false;

                nextSeqToWriteback++;
                progress = true; // made progress, need to scan again
                break; // restart loop to recheck all engines
            }
        }
    }
}

void
IGbE::TxDescCacheGlobal::actionAfterWb()
{
    DPRINTF(EthernetDesc, "TXD[%d] actionAfterWb() completionEnabled: %d\n", queueID,
            completionEnabled);
    igbe->postInterrupt(igbreg::IT_TXDW);
    if (completionEnabled) {
        descEnd = igbe->regs.tdh_array[queueID]();
        DPRINTF(EthernetDesc,
                "TXD[%d] Completion writing back value: %d to addr: %#x\n", queueID, descEnd,
                completionAddress);
        // SHIN.
        igbe->IdioWrite(pciToDma(mbits(completionAddress, 63, 2)),
                       sizeof(descEnd), &nullEvent, (uint8_t*)&descEnd, 0, 0, igbe->adq);
    }
}

void 
IGbE::TxDescCacheGlobal::blueFlameMMIO(PacketPtr pkt, Addr daddr, Addr baseBFBufAddr, bool even)
{
    // Receive a BlueFlame MMIO write packet from host (TX) 
    // according to even/odd BlueFlame buffer, first, check corresponding BlueFlameBuffer
    // if ( pkt->getAddr() - baseBFBufAddr ) / 64 is used as index within BlueFlameBuffer
    // if index is 0, it is descriptor packet. -> get ethPktLen and set up BlueFlameBuffer
    
    Addr offset = daddr - baseBFBufAddr;
    int bfBufIndex = offset / 64;
    BlueFlameBuffer &bfBuf = even ? evenBlueFlameBuffer : oddBlueFlameBuffer;

    // Update BlueFlameBuffer with received packet

    packetDataEntry entry;
    entry.size = pkt->getSize();
    entry.data = new uint8_t[entry.size];
    memcpy(entry.data, pkt->getPtr<uint8_t>(), entry.size);

    if (bfBufIndex == 0) {
        // Descriptor packet
        assert(pkt->getSize() >= 8);
        const uint8_t *data = pkt->getPtr<uint8_t>();
        uint64_t txDescPart = *(uint64_t*)(data + 8);
        uint32_t ethPktLen = cxlMemTxdOp::cxlGetLen(txDescPart);

        bfBuf.packetDescArray.push_back(entry);
 
        DPRINTF(EthernetDpdk, "TXD[%d] BlueFlame MMIO Descriptor Packet received, addr: %x, daddr: %x, bfBufIndex: %d, ethPktLen: %u, current bfBuf's packetDescArray size: %lu packetDataArray size: %lu\n", queueID, pkt->getAddr(), daddr, bfBufIndex, ethPktLen, bfBuf.packetDescArray.size(), bfBuf.packetDataArray.size());
        

    } else {

        bfBuf.packetDataArray.push_back(entry);

        DPRINTF(EthernetDpdk, "TXD[%d] BlueFlame MMIO Data Packet received, addr: %x, daddr: %x, bfBufIndex: %d, lastPushedToTxFifoIndex: %d, ethPktLen: %u current bfBuf's packetDescArray size: %lu packetDataArray size: %lu\n", queueID, pkt->getAddr(), daddr, bfBufIndex, bfBuf.lastPushedToTxFifoIndex, bfBuf.ethPktLen, bfBuf.packetDescArray.size(), bfBuf.packetDataArray.size());
    }

}

void
IGbE::TxDescCacheGlobal::blueFlamePushToTxFifo()
{
    // Try to push packets from BlueFlameBuffer to blueFlameTxFifo
    // if currentUsingBlueFlameBuffer == 0, keep using evenBlueFlameBuffer until (ethPktLen + 63) / 64 + 1 packets are pushed to blueFlameTxFifo
    //  (1 for descriptor packet, rest for data packets)
    // after that, switch to oddBlueFlameBuffer
    // This function will be called from state machine, so only push one packet at a time
    BlueFlameBuffer &bfBuf = (currentUsingBlueFlameBuffer == 0) ? evenBlueFlameBuffer : oddBlueFlameBuffer;
    int nextIndex = bfBuf.lastPushedToTxFifoIndex + 1;
    if (nextIndex == 0) {
        if (bfBuf.packetDescArray.size() == 0) {
            DPRINTF(EthernetDpdk, "TXD[%d] BlueFlameBuffer has no descriptor packet to push to blueFlameTxFifo with even? %d\n", queueID, (currentUsingBlueFlameBuffer == 0));
            
            return;
        } else {
            packetDataEntry &entry = bfBuf.packetDescArray.front();
            BlueFlameTxFifoEntry bfTxFifoEntry;
            bfTxFifoEntry.idx = bfTxFifoIdx++;
            bfTxFifoEntry.isDesc = true;
            // Descriptor packet
            assert(entry.size >= 8);
            const uint8_t *data = entry.data;
            uint64_t txDescPart = *(uint64_t*)(data + 8);
            uint32_t ethPktLen = cxlMemTxdOp::cxlGetLen(txDescPart);
            bfBuf.ethPktLen = ethPktLen;

            bfTxFifoEntry.packetLength = entry.size;
            bfTxFifoEntry.packetData = entry.data; // transfer ownership
            blueFlameTxFifo.push_back(bfTxFifoEntry);
            bfBuf.lastPushedToTxFifoIndex = nextIndex;
            bfBuf.packetDescArray.pop_front();
            DPRINTF(EthernetDpdk, "TXD[%d] BlueFlameBuffer push descriptor packet index %d to blueFlameTxFifo at idx: %d, isDesc: %d, ethPktLen: %lu with even? %d\n", queueID, nextIndex, bfTxFifoEntry.idx, bfTxFifoEntry.isDesc, bfBuf.ethPktLen, (currentUsingBlueFlameBuffer == 0));
            
            return;
        }
    } else {
        //not descriptor packet
        if (bfBuf.packetDataArray.size() == 0) {
            DPRINTF(EthernetDpdk, "TXD[%d] BlueFlameBuffer has no data packet to push to blueFlameTxFifo with even? %d\n", queueID, (currentUsingBlueFlameBuffer == 0));
            
            return;
        } else {
            packetDataEntry &entry = bfBuf.packetDataArray.front();
            BlueFlameTxFifoEntry bfTxFifoEntry;
            bfTxFifoEntry.idx = bfTxFifoIdx++;
            bfTxFifoEntry.isDesc = false;
            assert(bfBuf.ethPktLen != 0);
            bfTxFifoEntry.packetLength = entry.size;
            bfTxFifoEntry.packetData = entry.data; // transfer ownership
            blueFlameTxFifo.push_back(bfTxFifoEntry);
            bfBuf.lastPushedToTxFifoIndex = nextIndex;
            bfBuf.packetDataArray.pop_front();
            DPRINTF(EthernetDpdk, "TXD[%d] BlueFlameBuffer push data packet index %d to blueFlameTxFifo at idx: %d, isDesc: %d, ethPktLen: %lu with even? %d\n", queueID, nextIndex, bfTxFifoEntry.idx, bfTxFifoEntry.isDesc, bfBuf.ethPktLen, (currentUsingBlueFlameBuffer == 0));
            
            // Check if finished a full packet
            if (bfBuf.lastPushedToTxFifoIndex == (int)((bfBuf.ethPktLen + 63) / 64)) {
                // Finished a full packet
                DPRINTF(EthernetDpdk, "TXD[%d] BlueFlameBuffer finished a full packet, ethPktLen: %u, reset lastPushedToTxFifoIndex and switch buffer\n", queueID, bfBuf.ethPktLen);
                
                bfBuf.lastPushedToTxFifoIndex = -1;
                bfBuf.ethPktLen = 0;
                currentUsingBlueFlameBuffer = 1 - currentUsingBlueFlameBuffer; // switch buffer
            }
        }
    }

}

bool
IGbE::TxDescCacheGlobal::blueFlameTxFifoProcess()
{   
    // Check if txPacket is available to push to txFifo
    if (igbe->txPacketArray[queueID] && bfTxPacketDone && bfRecvEthPktSize) {
        assert(bfTxEthPktSize == bfRecvEthPktSize);
        if (igbe->candidateTxQueue != queueID) {
            DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: not candidateTxQueue %d, cannot push txPacket to txFifo\n", queueID, igbe->candidateTxQueue);

            return true;
        } else {
            DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: pushing txPacket to txFifo, bfTxEthPktSize: %u\n", queueID, bfTxEthPktSize);
            
            bool success =
                (igbe->txFifo).push(igbe->txPacketArray[queueID]);
            igbe->txFifoTick = true && igbe->drainState() != DrainState::Draining;
            assert(success);
            igbe->txNumEthernetPacketSent[queueID]++;

            // set successTxQueueSend to true
            igbe->successTxQueueSend = true;

            // unset processed packet
            igbe->txPacketArray[queueID] = nullptr;
            bfTxPacketDone = false;
            bfTxEthPktSize = 0;
            bfRecvEthPktSize = 0;
            bfTxDesc = 0;

            return true; // It means this context needs to keep ticking
        }
    }
    // Try to process one packet from blueFlameTxFifo
    if (blueFlameTxFifo.size() == 0) {
        DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifo is empty, nothing to process\n", queueID);
        
        return true;
    } else{
        // Pop the packet from blueFlameTxFifo
        if (igbe->txPacketArray[queueID]) {
            // There is a EthPacket being processed
            // If this condition is true, the corresponding bfTxDesc and bfTxEthPktSize should be set
            DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: Partially processed packet exists\n", queueID);
            
            // Check if the packet is partially processed
            assert(bfTxEthPktSize > 0);
            assert(!bfTxPacketDone);
            assert(bfTxDesc != 0);
            assert(bfTxEthPktSize >= bfRecvEthPktSize);

            // Process the packet
            BlueFlameTxFifoEntry bfTxFifoEntry = blueFlameTxFifo.front();
            uint64_t cxl_pkt_size = bfTxFifoEntry.packetLength;
            uint8_t *cxl_pkt_data = bfTxFifoEntry.packetData;
            uint64_t toCopy = 0;
            assert(bfTxFifoEntry.isDesc == false); // data packet
            uint64_t remainEthSize = bfTxEthPktSize - bfRecvEthPktSize;
            toCopy = std::min(cxl_pkt_size, remainEthSize);
            if (toCopy > 0) {
                DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: txFifo idx: %lu Continuing processing partially processed packet, toCopy: %lu, remainEthSize: %lu, cxl_pkt_size: %lu\n", queueID, bfTxFifoEntry.idx, toCopy, remainEthSize, cxl_pkt_size);
                
                blueFlameProcessTxPacket(igbe->txPacketArray[queueID], toCopy, cxl_pkt_data, 
                    false, cxlMemTxdOp::cxlIxsm(bfTxDesc), cxlMemTxdOp::cxlTxsm(bfTxDesc));
            } else {
                DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: No more data to copy for partially processed packet\n", queueID);
                assert(0);
            }

            // Update bfRecvEthPktSize
            bfRecvEthPktSize += toCopy;
            DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: Updated bfRecvEthPktSize: %u\n", queueID, bfRecvEthPktSize);
            

            // Remove the processed entry from blueFlameTxFifo
            delete[] bfTxFifoEntry.packetData;
            blueFlameTxFifo.pop_front();

            // Check if finished processing the packet
            if (bfRecvEthPktSize == bfTxEthPktSize) {
                DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: Finished processing the packet, bfRecvEthPktSize: %u\n", queueID, bfRecvEthPktSize);
                
                bfTxPacketDone = true;
            }
            return true; // It means this context needs to keep ticking
            
        } else {
            // There is no processing EthPacket
            // Pop the next packet from blueFlameTxFifo - this must be a descriptor packet
            BlueFlameTxFifoEntry bfTxFifoEntry = blueFlameTxFifo.front();
            uint64_t cxl_pkt_size = bfTxFifoEntry.packetLength;
            uint8_t *cxl_pkt_data = bfTxFifoEntry.packetData;
            assert(bfTxFifoEntry.isDesc == true); // descriptor packet
            assert(bfTxEthPktSize == 0);
            assert(bfRecvEthPktSize == 0);  
            assert(!bfTxPacketDone);

            // get second 8 bytes as bfTxDesc
            assert(cxl_pkt_size >= 8);
            bfTxDesc = *(uint64_t*)(cxl_pkt_data + 8);
            DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: txFifo idx: %lu New Descriptor Packet received, bfTxDesc.pkt_len: %lu\n", queueID, bfTxFifoEntry.idx, cxlMemTxdOp::cxlGetLen(bfTxDesc));
            
            bfTxEthPktSize = cxlMemTxdOp::cxlGetLen(bfTxDesc);

            // Remove the processed entry from blueFlameTxFifo
            delete[] bfTxFifoEntry.packetData;
            blueFlameTxFifo.pop_front();
            

            // Check txFifo space
            if (bfTxEthPktSize > 0 && (igbe->txFifo.avail() > bfTxEthPktSize)) {
                // Can process the packet
                // Make a new EthPacket
                igbe->txPacketArray[queueID] = std::make_shared<EthPacketData>(16384);

                // Assume not using TSO
                // Reserve txFifo
                igbe->txFifo.reserve(bfTxEthPktSize);
                DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: starting new packet processing, bfTxEthPktSize: %u\n", queueID, bfTxEthPktSize);
                
                // Set the current processing packet status
                bfRecvEthPktSize = 0;
                bfTxPacketDone = false;

                return true; // It means this context needs to keep ticking
                
            } else if (bfTxEthPktSize > 0) {
                // Cannot process the packet. FIFO is full
                DPRINTF(EthernetDpdk, "TXD[%d] blueFlameTxFifoProcess: txFifo is full, cannot process new packet with bfTxEthPktSize: %u, txFifo avail: %u\n", queueID, bfTxEthPktSize, igbe->txFifo.avail());
                
                igbe->etherDeviceStats.txFifoFullCount++;

                return true;
            }

        }
    }
}

void 
IGbE::TxDescCacheGlobal::blueFlameProcessTxPacket(EthPacketPtr ethpkt, int dataSize, uint8_t* data, bool isHeader, bool ixsm, bool txsm)
{
    DPRINTF(EthernetDpdk, "TXD[%d] blueFlame: Processing Ethpacket %p of length: %d\n", queueID, ethpkt.get(), dataSize);
    if (isHeader) {
        panic("TSO header processing is not implemented yet\n");
    } else {
        uint8_t *dest = ethpkt->data + ethpkt->length;
        memcpy(dest, data, (size_t) dataSize);

        // Update the ethpkt length
        ethpkt->length += dataSize;
        ethpkt->simLength += dataSize;

        DPRINTF(EthernetDpdk, "TXD[%d] blueFlame: Ethpacket length updated to: %d\n", queueID, ethpkt->length);
        
        // Offload checksums
        if (ixsm || txsm) {
            DPRINTF(EthernetDpdk, "TXD[%d] blueFlame: Offloading checksums\n", queueID);
            IpPtr ip(ethpkt);
            Ip6Ptr ip6(ethpkt);
            assert(ip || ip6);      
            if (ip && ixsm) {
                ip->sum(0);
                ip->sum(cksum(ip));
                igbe->etherDeviceStats.txIpChecksums++;
                DPRINTF(EthernetDpdk, "TXD[%d] blueFlame: Calculated IP checksum\n", queueID);
            }
            if (txsm) {
                TcpPtr tcp = ip ? TcpPtr(ip) : TcpPtr(ip6);
                UdpPtr udp = ip ? UdpPtr(ip) : UdpPtr(ip6);
                if (tcp) {
                    tcp->sum(0);
                    tcp->sum(cksum(tcp));
                    igbe->etherDeviceStats.txTcpChecksums++;
                    DPRINTF(EthernetDpdk, "TXD[%d] blueFlame: Calculated TCP checksum\n", queueID);
                } else if (udp) {
                    assert(udp);
                    udp->sum(0);
                    udp->sum(cksum(udp));
                    igbe->etherDeviceStats.txUdpChecksums++;
                    DPRINTF(EthernetDpdk, "TXD[%d] blueFlame: Calculated UDP checksum\n", queueID);
                } else {
                    panic("TXM2func: Told to checksum, but don't know how\n");
                }
            }
        }

        igbe->checkDrain();
        return;
    }
}


void
IGbE::TxDescCacheGlobal::serialize(CheckpointOut &cp) const
{   
    DescCacheGlobal<TxDesc>::serialize(cp);

    SERIALIZE_SCALAR(isTcp);
    SERIALIZE_SCALAR(pktMultiDesc);

    SERIALIZE_SCALAR(useTso);
    SERIALIZE_SCALAR(tsoHeaderLen);
    SERIALIZE_SCALAR(tsoMss);
    SERIALIZE_SCALAR(tsoTotalLen);
    SERIALIZE_SCALAR(tsoUsedLen);
    SERIALIZE_SCALAR(tsoPrevSeq);;
    SERIALIZE_SCALAR(tsoPktPayloadBytes);
    SERIALIZE_SCALAR(tsoLoadedHeader);
    SERIALIZE_SCALAR(tsoPktHasHeader);
    SERIALIZE_ARRAY(tsoHeader, 256);
    SERIALIZE_SCALAR(tsoDescBytesUsed);
    SERIALIZE_SCALAR(tsoCopyBytes);
    SERIALIZE_SCALAR(tsoPkts);

    SERIALIZE_SCALAR(completionAddress);
    SERIALIZE_SCALAR(completionEnabled);
    SERIALIZE_SCALAR(descEnd);

    Tick _tidv_time = 0, _tadv_time = 0;
    if (_tidvEvent.scheduled())
        _tidv_time = _tidvEvent.when();
    SERIALIZE_SCALAR(_tidv_time);
    if (_tadvEvent.scheduled())
        _tadv_time = _tadvEvent.when();
    SERIALIZE_SCALAR(_tadv_time);

}

void
IGbE::TxDescCacheGlobal::unserialize(CheckpointIn &cp)
{   
    DescCacheGlobal<TxDesc>::unserialize(cp);

    UNSERIALIZE_SCALAR(isTcp);
    UNSERIALIZE_SCALAR(pktMultiDesc);

    UNSERIALIZE_SCALAR(useTso);
    UNSERIALIZE_SCALAR(tsoHeaderLen);
    UNSERIALIZE_SCALAR(tsoMss);
    UNSERIALIZE_SCALAR(tsoTotalLen);
    UNSERIALIZE_SCALAR(tsoUsedLen);
    UNSERIALIZE_SCALAR(tsoPrevSeq);;
    UNSERIALIZE_SCALAR(tsoPktPayloadBytes);
    UNSERIALIZE_SCALAR(tsoLoadedHeader);
    UNSERIALIZE_SCALAR(tsoPktHasHeader);
    UNSERIALIZE_ARRAY(tsoHeader, 256);
    UNSERIALIZE_SCALAR(tsoDescBytesUsed);
    UNSERIALIZE_SCALAR(tsoCopyBytes);
    UNSERIALIZE_SCALAR(tsoPkts);

    UNSERIALIZE_SCALAR(completionAddress);
    UNSERIALIZE_SCALAR(completionEnabled);
    UNSERIALIZE_SCALAR(descEnd);

    Tick _tidv_time = 0, _tadv_time = 0;
    UNSERIALIZE_SCALAR(_tidv_time);
    UNSERIALIZE_SCALAR(_tadv_time);
    if (_tidv_time)
        igbe->schedule(_tidvEvent, _tidv_time);
    if (_tadv_time)
        igbe->schedule(_tadvEvent, _tadv_time);
}

void
IGbE::TxDescCacheGlobal::enableSm()
{
    if (igbe->drainState() != DrainState::Draining) {
        igbe->txTick = true;
        igbe->restartClock();
    }
}

bool
IGbE::TxDescCacheGlobal::hasOutstandingEvents()
{
    bool descCacheGlobalOutstanding = false;
    // Check all desc DMA engines
    for (int engine_idx = 0; engine_idx < numDescDMAEngines; engine_idx++) {
        descCacheGlobalOutstanding |= descFetchDMAEngines[engine_idx]->hasOutstandingEvents();
    }
    for (int engine_idx = 0; engine_idx < numDescWbDMAEngines; engine_idx++) {
        descCacheGlobalOutstanding |= descWbDMAEngines[engine_idx]->hasOutstandingEvents();
    }
    // Have to check all DMA engines
    for (int engine_idx = 0; engine_idx < numDMAEngines; engine_idx++) {
        descCacheGlobalOutstanding |= dmaEngineArray[engine_idx]->hasOutstandingEvents();
    }
    // Check NicMem completion events
    if (nicmemEnable) {
        for (int engine_idx = 0; engine_idx < numDMAEngines; engine_idx++) {
            if (nicmemCompletionEvents[engine_idx] &&
                nicmemCompletionEvents[engine_idx]->scheduled()) {
                descCacheGlobalOutstanding = true;
            }
        }
    }
    return descCacheGlobalOutstanding;

}

std::string 
IGbE::TxDescCacheGlobal::wbBufToString(int idx) {
    igbreg::TxDesc *desc;
    desc = wbBuf + idx;
    uint8_t Dd = txd_op::getDd(desc);
    std::string descStr = "TxDescWb_DD: ";
    descStr += csprintf("%u", Dd);
    return descStr;
}
std::string
IGbE::TxDescCacheGlobal::wbBufArrayToString(int engineIdx, int idx) {
    igbreg::TxDesc *desc;
    desc = wbBufArray[engineIdx] + idx;
    uint8_t Dd = txd_op::getDd(desc);
    std::string descStr = "TxDescWb_DD: ";
    descStr += csprintf("%u", Dd);
    return descStr;
}
std::string 
IGbE::TxDescCacheGlobal::fetchBufToString(igbreg::TxDesc* desc) {
    std::string descStr = "TxDescFetch_addr: ";
    descStr += csprintf("%#x", txd_op::getBuf(desc));
    descStr += " TxDescFetch_len: ";
    descStr += csprintf("%u", txd_op::getLen(desc));
    return descStr;
}

///////////////////////////// IGbE::RxM2funcContext //////////////////////////////

IGbE::RxM2funcContext::RxM2funcContext(IGbE *i, std::string n, int _rxContextFifoSize, int qid, bool _enableDTA, int _cxlReqBufSize, bool enable_flit_packing)
    : igbe(i), _name(n), rxContextFifoSize(_rxContextFifoSize), queueID(qid),
      remainPacket(false), splitCount(0), bytesSent(0), rxCount(0), enableDTA(_enableDTA), numFreeCXLReqMax(_cxlReqBufSize), enableFlitPacking(enable_flit_packing)
{
    m2funcRxFifo.clear();
    m2funcCXLReqBuf.clear();
    m2funcCXLReqArrival.clear();
    numPriTimeout = 0;
    lastRxM2funcReadTick = 0;
    numCXLReq = 0;
    numFreeCXLReq = 0;

    if (enableFlitPacking) {
        printf("RXM2func[%d]: Flit packing enabled\n", queueID);
    } else {
        printf("RXM2func[%d]: Flit packing disabled\n", queueID);
    }

}

IGbE::RxM2funcContext::~RxM2funcContext()
{
    // Clear the m2funcRxFifo
    for (auto it = m2funcRxFifo.begin(); it != m2funcRxFifo.end(); it++) {
        delete[] it->packetData;
    }
    m2funcRxFifo.clear();

    m2funcCXLReqBuf.clear();
    m2funcCXLReqArrival.clear();
}

void
IGbE::RxM2funcContext::processRxPacket(EthPacketPtr packet)
{
    /*
     * This function processes the packet in the M2func context. If offload is needed,
     * it will be done here. Make a data packet from the EthPacket 
     */
    DPRINTF(EthernetDpdk, "RXM2func[%d]: Processing packet %p of length: %d\n", queueID, packet.get(), packet->length);

    unsigned buf_len, hdr_len;

    // do pktComplete() things - setting descriptor 
    uint16_t crcfixup = igbe->regs.rctl.secrc() ? 0 : 4 ;
    DPRINTF(EthernetDpdk, "RxM2func[%d] CRC offset: %d total packet length: %d %d\n", 
    queueID, crcfixup, htole((uint16_t)(packet->length + crcfixup)), (uint16_t)(packet->length + crcfixup));

    uint16_t status = RXDS_DD;
    uint8_t err = 0;
    uint16_t ext_err = 0;
    uint16_t csum = 0;
    uint16_t ptype = 0;
    uint16_t ip_id = 0;

    // Assume ethpacket is within MTU size. So always set EOP
    status |= RXDS_EOP;

    IpPtr ip(packet);
    Ip6Ptr ip6(packet);

    if (ip || ip6) {
        if (ip) {
            DPRINTF(EthernetDesc, "Proccesing Ip packet with Id=%d\n",
                    ip->id());
            ptype |= RXDP_IPV4;
            ip_id = ip->id();
        }
        if (ip6)
            ptype |= RXDP_IPV6;

        if (ip && igbe->regs.rxcsum.ipofld()) {
            DPRINTF(EthernetDesc, "Checking IP checksum\n");
            status |= RXDS_IPCS;
            csum = htole(cksum(ip));
            igbe->etherDeviceStats.rxIpChecksums++;
            if (cksum(ip) != 0) {
                err |= RXDE_IPE;
                ext_err |= RXDEE_IPE;
                DPRINTF(EthernetDesc, "Checksum is bad!!\n");
            }
        }
        TcpPtr tcp = ip ? TcpPtr(ip) : TcpPtr(ip6);
        if (tcp && igbe->regs.rxcsum.tuofld()) {
            DPRINTF(EthernetDesc, "Checking TCP checksum\n");
            status |= RXDS_TCPCS;
            ptype |= RXDP_TCP;
            csum = htole(cksum(tcp));
            igbe->etherDeviceStats.rxTcpChecksums++;
            if (cksum(tcp) != 0) {
                DPRINTF(EthernetDesc, "Checksum is bad!!\n");
                err |= RXDE_TCPE;
                ext_err |= RXDEE_TCPE;
            }
        }

        UdpPtr udp = ip ? UdpPtr(ip) : UdpPtr(ip6);
        if (udp && igbe->regs.rxcsum.tuofld()) {
            DPRINTF(EthernetDesc, "Checking UDP checksum\n");
            status |= RXDS_UDPCS;
            ptype |= RXDP_UDP;
            csum = htole(cksum(udp));
            igbe->etherDeviceStats.rxUdpChecksums++;
            if (cksum(udp) != 0) {
                DPRINTF(EthernetDesc, "Checksum is bad!!\n");
                ext_err |= RXDEE_TCPE;
                err |= RXDE_TCPE;
            }
        }
    } else {
        DPRINTF(EthernetDpdk, "RxM2func[%d]: Non-IP packet\n", queueID);
    }

    RxM2funcDesc rxDesc;
    unsigned desc_len = 8;
    switch (igbe->regs.srrctl_array[queueID].desctype()) {
      case RXDT_LEGACY:
      {
        DPRINTF(EthernetDpdk, "RxM2func[%d]: processPacket with LEGACY\n", queueID);
        
        desc_len = 8;

        rxDesc.legacy.len = htole((uint16_t)(packet->length + crcfixup));
        rxDesc.legacy.csum = htole(0);
        rxDesc.legacy.status = htole(status);
        rxDesc.legacy.errors = htole(err);
        // No vlan support at this point... just set it to 0
        rxDesc.legacy.vlan = 0;
        break;
      }
      case RXDT_ADV_ONEBUF:
      { 
        DPRINTF(EthernetDpdk, "RxM2func[%d]: processPacket with ADV_ONEBUF\n", queueID);

        desc_len = 16;

        buf_len = igbe->regs.rctl.lpe() ? igbe->regs.srrctl_array[queueID].bufLen() :
            igbe->regs.rctl.descSize();
        DPRINTF(EthernetDpdk, "RxM2func[%d] ADV_ONEBUF LPE: %d Packet Length: %d srrctl: %#x Desc Size: %d\n",
                queueID, igbe->regs.rctl.lpe(), packet->length, igbe->regs.srrctl_array[queueID](), buf_len);
        assert(packet->length < buf_len);

        rxDesc.adv_wb.rss_type = htole(0);
        rxDesc.adv_wb.pkt_type = htole(ptype);
        rxDesc.adv_wb.__reserved1 = htole(0);
        rxDesc.adv_wb.header_len = htole(0);
        rxDesc.adv_wb.sph = htole(0);
        rxDesc.adv_wb.pkt_len = htole((uint16_t)(packet->length));
        if (igbe->regs.rxcsum.pcsd()) {
            // no rss support right now
            rxDesc.adv_wb.rss_hash = htole(0);
        } else {
            rxDesc.adv_wb.id = htole(ip_id);
            rxDesc.adv_wb.csum = htole(csum);
        }
        rxDesc.adv_wb.status = htole(status);
        rxDesc.adv_wb.errors = htole(ext_err);
        // no vlan support
        rxDesc.adv_wb.vlan_tag = htole(0);
        break;
      }
      case RXDT_ADV_SPLIT_A:
      {
        DPRINTF(EthernetDpdk, "RxM2func[%d]: processPacket with ADV_SPLIT_A\n", queueID);
        
        desc_len = 16;

        buf_len = igbe->regs.rctl.lpe() ? igbe->regs.srrctl_array[queueID].bufLen() :
            igbe->regs.rctl.descSize();
        hdr_len = igbe->regs.rctl.lpe() ? igbe->regs.srrctl_array[queueID].hdrLen() : 0;

        rxDesc.adv_wb.rss_type = htole(0);
        rxDesc.adv_wb.pkt_type = htole(0);
        rxDesc.adv_wb.__reserved1 = htole(0);
        rxDesc.adv_wb.header_len = htole(0);
        rxDesc.adv_wb.sph = htole(0);
        rxDesc.adv_wb.rss_hash = htole(0);
        rxDesc.adv_wb.status = htole(0);
        rxDesc.adv_wb.errors = htole(0);
        rxDesc.adv_wb.pkt_len = htole(0);
        rxDesc.adv_wb.vlan_tag = htole(0); 
        panic("Not implemented yet\n");
        break;
      }
      default:
        panic("Unimplemnted RX receive buffer type %d\n",
              igbe->regs.srrctl_array[queueID].desctype());
    }

    // Pack descriptor & EthPacket into a single packet
    uint8_t *src = packet->data;
    int ethPkt_size = packet->length;
    // NicMem: only send first 64B of payload to NTX via CXL
    if (igbe->nicmemEnable) {
        ethPkt_size = std::min(ethPkt_size, 64);
        DPRINTF(EthernetDpdk, "RxM2func[%d]: NicMem mode: capping ethPkt_size to %d (original: %d)\n", queueID, ethPkt_size, (int)packet->length);
    }
    int cxlPkt_size = desc_len + ethPkt_size;
    // Make cxlPkt_size multiple of flitSize
    cxlPkt_size = ((cxlPkt_size + igbe->flitSize - 1) / igbe->flitSize) * igbe->flitSize;
    uint8_t * cxl_packet = new uint8_t[cxlPkt_size];
    memset(cxl_packet, 0, cxlPkt_size);
    DPRINTF(EthernetDpdk, "RxM2func[%d]: ethPkt_size: %d desc_len: %d cxlPkt_size: %d\n", queueID, ethPkt_size, desc_len, cxlPkt_size);
    
    // Put rxDesc to the beginning of the packet
    if (igbe->regs.srrctl_array[queueID].desctype() == RXDT_LEGACY) {
        DPRINTF(EthernetDpdk, "RxM2func[%d]: Copying legacy descriptor\n", queueID);
        memcpy(cxl_packet, &rxDesc.legacy, (size_t) desc_len);
    } else {
        DPRINTF(EthernetDpdk, "RxM2func[%d]: Copying advanced descriptor\n", queueID);
        memcpy(cxl_packet, &rxDesc.adv_wb, (size_t) desc_len);
    }

    // Put the EthPacket to the end of the packet
    memcpy(cxl_packet + desc_len, src, (size_t) ethPkt_size);

    // Push to rxM2funcFifo
    // Make m2funcRXEntry
    m2funcRxFifoEntry entry;
    entry.packetData = cxl_packet;
    entry.packetLength = cxlPkt_size;
    entry.descLength = desc_len;
    entry.dataLength = ethPkt_size;
    entry.rxCount = rxCount;
    m2funcRxFifo.push_back(entry);
    DPRINTF(EthernetDpdk, "RxM2func[%d]: Packet pushed to m2funcRxFifo, with rxCount: %ld\n", queueID, rxCount);

    rxCount++;

    igbe->checkDrain();

}

bool
IGbE::RxM2funcContext::rxM2funcStateMachine()
{
    /*
     * This function is the main state machine for the M2func context. It
     * processes the packets in the M2func context and moves them to the
     * m2funcRxFifo.
     * Get the EthPacket from rxPacketArray[queueID] and process it.
     * 
     */
    // In NIC Push RX mode, DTA does not send pull-style RD requests. The push
    // path runs on cxlSendTickEvent independent of this state machine. We still
    // need to drain the rxPacketArray below into m2funcRxFifo so push has data.
    if (igbe->nicPushRxEnable) {
        // Skip pull-mode CXL request processing entirely.
        // Wake the push send tick if data is now available (it consumes m2funcRxFifo).
        if (!m2funcRxFifo.empty() && igbe->cxlClkPeriod > 0 &&
            !igbe->cxlSendTickEvent.scheduled()) {
            igbe->schedule(igbe->cxlSendTickEvent, curTick() + igbe->cxlClkPeriod);
        }
    } else if (isDTAEnabled()) {
        // If use DTA, we have to make CXL response packet corresponding to the request in m2funcCXLReqBuf
        // Call readM2funcPacket() here to make CXL response packet
        if (m2funcCXLReqBuf.empty()) {
            DPRINTF(EthernetDpdk, "RXM2func[%d]: No CXL request to process\n", queueID);
        } else {
            // If m2funcCXLReqBuf is not empty, we have to check dtaRXJobSuccess map to see if the job is already sent to DTA with zero packet or not
            // If it is already sent as zeroed packet (map is false), we have to skip the process and make a response with zero packet
            // If it is already sent as non-zeroed packet (map is true), we have to process the packet and make a response with the data in the m2funcRxFifo. 
              // So, in this case, if m2funcRxFifo is empty, we have to wait until the next RX packet comes from ethernet.
            // If dtaRXJobSuccess is not found in the map, we have to check m2funcRxFifo. If it is empty, set the map with false and make a response with zero packet
            // If m2funcRxFifo is not empty, set the map with true and process the packet and make a response with the data in the m2funcRxFifo
            
            PacketPtr cxlReq = m2funcCXLReqBuf.front();
            bool success = false;
            bool wait = false;
            if (dtaRXJobSuccess.find(cxlReq->getJobID()) == dtaRXJobSuccess.end()) {
                if (m2funcRxFifo.empty()) {
                    if (!isLoadGenStarted) {
                        // When loadgen is not started, just return zeroed packet.
                        DPRINTF(EthernetDpdk, "RXM2func[%d]: No packet to process. Set dtaRXJobSuccess with false & Make zeroed packet\n", queueID);
                        dtaRXJobSuccess[cxlReq->getJobID()] = false;
                        success = false;
                        wait = false;
                    } else {
                        // When loadgen is started, just wait until the next RX packet comes from ethernet.
                        success = false;
                        wait = true;
                    }
                } else {
                    if (!isLoadGenStarted) {
                        isLoadGenStarted = true;
                        printf("RXM2func[%d]: LoadGen started at %ld\n", queueID, curTick());
                        // Re-stamp held reads' arrival ticks at the
                        // loadgen-start latch. Pre-start buffer residency must
                        // not count toward the pri_timeout age, or reads pushed
                        // before the first packet would expire spuriously right
                        // after start.
                        if (igbe->priTimeout > 0) {
                            for (auto &arrival : m2funcCXLReqArrival)
                                arrival = curTick();
                        }
                    }
                    DPRINTF(EthernetDpdk, "RXM2func[%d]: Received RX eth. packet. Set dtaRXJobSuccess with true & Make a response for job id: %llu\n", queueID, cxlReq->getJobID());
                    dtaRXJobSuccess[cxlReq->getJobID()] = true;
                    success = true;
                    wait = false;
                }
            } else {
                if (dtaRXJobSuccess[cxlReq->getJobID()]) {
                    if (!m2funcRxFifo.empty()) {
                        DPRINTF(EthernetDpdk, "RXM2func[%d]: Processing CXL request with m2funcRxFifo. Because dtaRXJobSuccess[%llu] is true\n", queueID, cxlReq->getJobID());
                        success = true;
                        wait = false;
                    } else {
                        success = true;
                        wait = true;
                    }
                } else {
                    DPRINTF(EthernetDpdk, "RXM2func[%d]: No packet to process. Because dtaRXJobSuccess[%llu] is false. So Make Zeroed packet\n", queueID, cxlReq->getJobID());
                    success = false;
                    wait = false;
                }

            }

            if (!wait) {
                if (!enableFlitPacking) {
                    popCXLReqBuf();
                    if (success) {
                        readM2funcPacket(cxlReq);
                        DPRINTF(EthernetDpdk, "RXM2func[%d]: CXL request processed & Make a response using data in the m2funcRxFifo. Pop out from m2funcCXLReqBuf and return to DTA\n", queueID);
                        DPRINTF(EthernetDpdk, "Current free CXLReqBuf: %ld, numCXLReq: %ld\n", numFreeCXLReq, numCXLReq);
                    } else {
                        makeZeroedResponse(cxlReq);
                    }
                    sendCXLResp(cxlReq);
                } else {
                    popCXLReqBuf();
                    if (success) {
                        if (!streaming) {
                            prepareNextStream();
                        }
                        sendNextPackedFlit(cxlReq);
                    } else {
                        makeZeroedResponse(cxlReq);
                        sendCXLResp(cxlReq);
                    }
                }
            } else {
                // PRI pre-queued read timeout. A read that would be
                // held (wait==true) expires once it has been in the buffer
                // for priTimeout, instead of waiting for a packet forever.
                // Active only after loadgen start, so the pre-loadgen
                // immediate-zeroed path above (DPDK init handshake) is
                // untouched. The response reuses the zeroed/RXFifoEmpty
                // shape but is additionally marked PriTimeout: the NTX
                // treats it as a rate signal only (drop, no completion
                // write, no job/context change). dtaRXJobSuccess is NOT
                // touched, so a re-issued read for the same job is held
                // again like any fresh one. Head-only lazy check: deadlines
                // are FIFO-ordered, so at most one expiry per NIC tick per
                // queue, which paces invalid responses realistically.
                if (igbe->priTimeout > 0 && isLoadGenStarted &&
                    m2funcCXLReqArrival.front() + igbe->priTimeout <= curTick()) {
                    PacketPtr expired = popCXLReqBuf();
                    assert(expired == cxlReq);
                    makeZeroedResponse(expired); // zeroed DD=0 + RXFifoEmpty
                    expired->setPriTimeout();
                    numPriTimeout++;
                    sendCXLResp(expired);
                    DPRINTF(EthernetDpdk, "RXM2func[%d]: PRI timeout expired "
                            "for held read (job %lu), invalid response sent. "
                            "numPriTimeout: %lu\n",
                            queueID, expired->getJobID(), numPriTimeout);
                } else {
                    DPRINTF(EthernetDpdk, "RXM2func[%d]: Wait until the next RX packet comes from ethernet. Success: %d\n", queueID, success);
                }
            }
        }
    }

    if (igbe->rxPacketArray[queueID] == nullptr) {
        DPRINTF(EthernetDpdk, "RXM2func[%d]: No packet to process\n", queueID);

        return true; // It means this context may need to keep ticking
    }
    // Check if m2funcRxFifo is full or not
    if (m2funcRxFifoFull()) {
        DPRINTF(EthernetDpdk, "RXM2func[%d]: m2funcRxFifo is full\n", queueID);

        return true; // It means this context may need to keep ticking
    } else {
        EthPacketPtr pkt = igbe->rxPacketArray[queueID];
        processRxPacket(pkt); // Process the packet and push it to m2funcRxFifo
        DPRINTF(EthernetDpdk, "RXM2func[%d]: Processing packet of length: %d\n", queueID, pkt->length);
        DPRINTF(EthernetDpdk, "RXM2func[%d]: Packet processed & moved to m2funcRxFifo. pop out from rxPacketArray\n", queueID);
        igbe->rxPacketArray[queueID] = nullptr;

        return true; // It means this context may need to keep ticking
    }

    return true;
}

void
IGbE::RxM2funcContext::readM2funcPacket(PacketPtr pkt)
{   
    assert(pkt->getSize() == igbe->flitSize);
    updateRxM2funcReadStat(curTick());
    if (m2funcRxFifo.empty()) {
        DPRINTF(EthernetDpdk, "RXM2func[%d]: No packet to read! set packet with size: %d\n", queueID, igbe->flitSize);
        // Make DD bit 0 in the descriptor and set the packet's data to 0
        uint8_t *cxl_packet = new uint8_t[igbe->flitSize];
        memset(cxl_packet, 0, igbe->flitSize);
        RxM2funcDesc rxDesc;
        unsigned desc_len = 8;
        switch (igbe->regs.srrctl_array[queueID].desctype()) {
            case RXDT_LEGACY:
            {
                desc_len = 8;
                rxDesc.legacy.len = htole(0);
                rxDesc.legacy.csum = htole(0);
                rxDesc.legacy.status = htole(0);
                rxDesc.legacy.errors = htole(0);
                rxDesc.legacy.vlan = htole(0);

                memcpy(cxl_packet, &rxDesc.legacy, (size_t) desc_len);
                break;
            }
            case RXDT_ADV_ONEBUF:
            case RXDT_ADV_SPLIT_A:
            { 
                desc_len = 16;
                rxDesc.adv_wb.status = htole(0); // Set DD bit to 0
                rxDesc.adv_wb.rss_type = htole(0);
                rxDesc.adv_wb.pkt_type = htole(0);
                rxDesc.adv_wb.__reserved1 = htole(0);
                rxDesc.adv_wb.header_len = htole(0);
                rxDesc.adv_wb.sph = htole(0);
                rxDesc.adv_wb.rss_hash = htole(0);
                rxDesc.adv_wb.errors = htole(0);
                rxDesc.adv_wb.pkt_len = htole(0);
                rxDesc.adv_wb.vlan_tag = htole(0);

                memcpy(cxl_packet, &rxDesc.adv_wb, (size_t) desc_len);
                break;
            }
            default:
                panic("Unimplemnted RX receive buffer type %d\n",
                    igbe->regs.srrctl_array[queueID].desctype());
        }
        pkt->setData(cxl_packet);
        pkt->setDescSize(desc_len);   // empty-read flit: descriptor only (DD=0), rest is 64B-flit waste

        // Update stat
        igbe->etherDeviceStats.rxBytesM2func += igbe->flitSize;
        igbe->etherDeviceStats.rxBytesM2funcDesc += desc_len;


        // Free the memory
        delete[] cxl_packet;
    } else {
        // Pop the packet from m2funcRxFifo
        m2funcRxFifoEntry entry = m2funcRxFifo.front();
        uint64_t packetLength = entry.packetLength;
        uint64_t descLength = entry.descLength; // For stat
        uint64_t dataLength = entry.dataLength; // For stat
        uint8_t *packetData = entry.packetData;

        packetLength = descLength + dataLength;

        // Check remainPacket to check if the packet is remained
        if (remainPacket) {
            DPRINTF(EthernetDpdk, "RXM2func[%d]: Remain packet is true\n", queueID);
            // Copy the remaining packet
            if (packetLength > bytesSent) {
                DPRINTF(EthernetDpdk, "RXM2func[%d]: Ethernet Packet length: %ld bytesSent: %ld\n", queueID, packetLength, bytesSent);
                uint64_t remainLength = packetLength - bytesSent;
                uint64_t copyLength = remainLength > igbe->flitSize ? igbe->flitSize : remainLength;
                DPRINTF(EthernetDpdk, "RXM2func[%d]: Set Packet response with remaining packet with length: %ld\n", queueID, copyLength);
                pkt->setData(packetData + bytesSent, copyLength);
                pkt->setRealRespSize(copyLength);
                // descriptor (descLength bytes) sits at the front of the packet stream;
                // this continuation flit carries only the part overlapping [0, descLength).
                pkt->setDescSize(bytesSent < descLength
                                 ? std::min<uint64_t>(copyLength, descLength - bytesSent) : 0);
                bytesSent += copyLength;

                // Update stat
                igbe->etherDeviceStats.rxBytesM2func += copyLength;

                if (bytesSent == packetLength) {
                    remainPacket = false;
                    bytesSent = 0;
                    delete[] packetData;
                    m2funcRxFifo.pop_front();

                    // Update stat
                    igbe->etherDeviceStats.rxBytesM2funcData += dataLength;
                }
            } else {
                panic("RXM2func[%d]: This case should not happen. if packetLength <= bytesSent, remainPacket should be false\n", queueID);
            }
        } else {
            DPRINTF(EthernetDpdk, "RXM2func[%d]: Remain packet is false. Send new ethernet packet. Set packet as DDIO header\n", queueID);
            // As this is the first time to send the packet, we have to mark the packet as header
            pkt->setDdioHeader();
            // Copy the packet
            if (packetLength > igbe->flitSize) {
                DPRINTF(EthernetDpdk, "RXM2func[%d]: Ethernet Packet length: %ld\n", queueID, packetLength);
                pkt->setData(packetData, igbe->flitSize);
                pkt->setRealRespSize(igbe->flitSize);
                pkt->setDescSize(std::min<uint64_t>(descLength, igbe->flitSize)); // first flit: descriptor at front
                remainPacket = true;
                bytesSent = igbe->flitSize;

                // Update stat
                igbe->etherDeviceStats.rxBytesM2func += igbe->flitSize;
                igbe->etherDeviceStats.rxBytesM2funcDesc += descLength;
            } else {
                DPRINTF(EthernetDpdk, "RXM2func[%d]: Set Packet response with packet with length: %ld\n", queueID, packetLength);
                pkt->setData(packetData, packetLength);
                pkt->setRealRespSize(packetLength);
                pkt->setDescSize(std::min<uint64_t>(descLength, packetLength)); // whole packet in one flit
                delete[] packetData;
                m2funcRxFifo.pop_front();

                // Update stat
                igbe->etherDeviceStats.rxBytesM2func += packetLength;
                igbe->etherDeviceStats.rxBytesM2funcDesc += descLength;
                igbe->etherDeviceStats.rxBytesM2funcData += dataLength;
            }
        }

    }
}

void
IGbE::RxM2funcContext::prepareNextStream()
{
    assert(!m2funcRxFifo.empty());
    assert(streamBuf == nullptr);
    // Pop the packet from m2funcRxFifo
    m2funcRxFifoEntry entry = m2funcRxFifo.front();
    uint64_t descLength = entry.descLength; // Descriptor length
    uint64_t dataLength = entry.dataLength; // EthPacket length
    streamLen = descLength + dataLength;
    streamDescLen = descLength; // descriptor sits at the front [0, descLength) of the stream
    streamBuf = entry.packetData;
    streamOff = 0;
    streaming = true;

    DPRINTF(EthernetDpdk, "[NIC] RXM2func[%d]: Prepare next stream with streamLen: %ld, descLength: %ld, dataLength: %ld\n", queueID, streamLen, descLength, dataLength);

    // Update stat
    igbe->etherDeviceStats.rxBytesM2func += streamLen;
    igbe->etherDeviceStats.rxBytesM2funcDesc += descLength;
    igbe->etherDeviceStats.rxBytesM2funcData += dataLength;
}

void
IGbE::RxM2funcContext::sendNextPackedFlit(PacketPtr pkt)
{
    assert(pkt->getSize() == igbe->flitSize);
    
    uint64_t filled = 0; // Filled within the flit
    uint64_t flitDescBytes = 0; // descriptor bytes packed into THIS flit

    bool isFirstFlitOfEthPacket = (streamOff == 0);

    uint8_t cxlPacket[igbe->flitSize];
    memset(cxlPacket, 0, igbe->flitSize);

    uint64_t cxlReqSize = pkt->getSize();

    while (filled < cxlReqSize && streaming) {
        if (streamOff >= streamLen) {
            if (streamBuf) {
                delete[] streamBuf;
                m2funcRxFifo.pop_front();
                streamBuf = nullptr;
            }
            // Check if there is any packet in the m2funcRxFifo
            if (!m2funcRxFifo.empty()) {
                // Prepare the next stream
                prepareNextStream();
                assert(!isFirstFlitOfEthPacket);
                // If this happen, we have to consider other way to notify the ethernet packet boundary
                // This is the first flit of the next packet
                isFirstFlitOfEthPacket = true;
            } else {
                streaming = false;
                break;
            }
        }

        // Check if the streamBuf is not null
        assert(streamBuf != nullptr);
        assert(streamLen > streamOff);
        assert(filled < cxlReqSize);
        uint64_t remainStream = streamLen - streamOff;
        uint64_t remainFlit = cxlReqSize - filled;
        uint64_t toCopy = std::min(remainStream, remainFlit);
        // descriptor occupies [0, streamDescLen) of each stream; count the part in this flit
        if (streamOff < streamDescLen)
            flitDescBytes += std::min(toCopy, streamDescLen - streamOff);

        // Copy the data from streamBuf to cxlPacket
        memcpy(cxlPacket + filled, streamBuf + streamOff, toCopy);
        filled += toCopy;
        streamOff += toCopy;
        DPRINTF(EthernetDpdk, "[NIC] RXM2func[%d]: sendNextPackedFlit Packet: %x Filled: %ld streamOff: %ld streamLen: %ld\n", queueID, (void*)pkt,
         filled, streamOff, streamLen);
    }

    // To set the ethernet packet boundary, we have to set the DDIO header
    if (isFirstFlitOfEthPacket) {
        pkt->setDdioHeader();
    }
    // Set the packet data
    pkt->setData(cxlPacket, igbe->flitSize);
    // Set the real size of the packet (not the flit size)
    pkt->setRealRespSize(filled);
    pkt->setDescSize(flitDescBytes); // descriptor bytes in this RX read-response flit
    // Send the packet to the CXL response
    sendCXLResp(pkt);

    // Check if the stream is finished
    streaming = (streamOff < streamLen);
    if (!streaming) {
        if (streamBuf) {
            delete[] streamBuf;
            m2funcRxFifo.pop_front();
            streamBuf = nullptr;
        }
    }

    DPRINTF(EthernetDpdk, "[NIC] RXM2func[%d]: Make one flit packet: %x with size: %ld, filled: %ld, isDdioHeader: %d, streamOff: %ld, streamLen: %ld, streaming: %d\n", 
        queueID, (void*)pkt, pkt->getSize(), filled, pkt->isDdioHeader(), streamOff, streamLen, streaming);

}

void 
IGbE::RxM2funcContext::makeZeroedResponse(PacketPtr pkt)
{
    assert(pkt->getSize() == igbe->flitSize);
    DPRINTF(EthernetDpdk, "RXM2func[%d]: No packet to read! set packet with size: %d\n", queueID, igbe->flitSize);
    // Make DD bit 0 in the descriptor and set the packet's data to 0
    uint8_t *cxl_packet = new uint8_t[igbe->flitSize];
    memset(cxl_packet, 0, igbe->flitSize);
    RxM2funcDesc rxDesc;
    unsigned desc_len = 8;
    switch (igbe->regs.srrctl_array[queueID].desctype()) {
        case RXDT_LEGACY:
        {
            desc_len = 8;
            rxDesc.legacy.len = htole(0);
            rxDesc.legacy.csum = htole(0);
            rxDesc.legacy.status = htole(0);
            rxDesc.legacy.errors = htole(0);
            rxDesc.legacy.vlan = htole(0);

            memcpy(cxl_packet, &rxDesc.legacy, (size_t) desc_len);
            break;
        }
        case RXDT_ADV_ONEBUF:
        case RXDT_ADV_SPLIT_A:
        { 
            desc_len = 16;
            rxDesc.adv_wb.status = htole(0); // Set DD bit to 0
            rxDesc.adv_wb.rss_type = htole(0);
            rxDesc.adv_wb.pkt_type = htole(0);
            rxDesc.adv_wb.__reserved1 = htole(0);
            rxDesc.adv_wb.header_len = htole(0);
            rxDesc.adv_wb.sph = htole(0);
            rxDesc.adv_wb.rss_hash = htole(0);
            rxDesc.adv_wb.errors = htole(0);
            rxDesc.adv_wb.pkt_len = htole(0);
            rxDesc.adv_wb.vlan_tag = htole(0);

            memcpy(cxl_packet, &rxDesc.adv_wb, (size_t) desc_len);
            break;
        }
        default:
            panic("Unimplemnted RX receive buffer type %d\n",
                igbe->regs.srrctl_array[queueID].desctype());
    }
    pkt->setData(cxl_packet);
    pkt->setDescSize(desc_len); // empty-read (DD=0) flit: descriptor only, rest is 64B-flit waste

    // Set flag of rxfifo empty
    pkt->setRXFifoEmpty();

    // Free the memory
    delete[] cxl_packet;
}

bool 
IGbE::RxM2funcContext::pushCXLReqBuf(PacketPtr pkt) {
    /**
     * Receive a packet from DTA and push it to the CXLReqBuf
     * Check the size of the CXLReqBuf and push the packet to the CXLReqBuf
     * Return true if the packet is pushed successfully, otherwise return false
     */
    if (m2funcCXLReqBufFull()) {
        DPRINTF(EthernetDpdk, "RXM2func[%d]: CXLReqBuf is full\n", queueID);
        return false;
    } else {
        // Push the packet to the CXLReqBuf
        m2funcCXLReqBuf.push_back(pkt);
        m2funcCXLReqArrival.push_back(curTick()); // arrival tick, for pri_timeout
        numCXLReq++;
        numFreeCXLReq++;
        DPRINTF(EthernetDpdk, "RXM2func[%d]: Packet pushed to CXLReqBuf with numCXLReq: %ld, numFreeCXLReq: %ld. CXLReq jobid: %lu\n", queueID, numCXLReq, numFreeCXLReq, pkt->getJobID());
        return true;
    }
}

PacketPtr 
IGbE::RxM2funcContext::popCXLReqBuf() {
    /**
     * Pop a packet from the CXLReqBuf and return it
     */
    assert(!m2funcCXLReqBuf.empty());
    assert(m2funcCXLReqBuf.size() == m2funcCXLReqArrival.size());

    PacketPtr pkt = m2funcCXLReqBuf.front();
    m2funcCXLReqBuf.pop_front();
    m2funcCXLReqArrival.pop_front(); // keep the arrival deque in sync
    numFreeCXLReq--;
    DPRINTF(EthernetDpdk, "RXM2func[%d]: Packet popped from CXLReqBuf with numFreeCXLReq: %ld\n", queueID, numFreeCXLReq);
    return pkt;
    
}

void 
IGbE::RxM2funcContext::sendCXLResp(PacketPtr pkt) {
    /**
     * Send a response packet to DTA using port
     */
    DPRINTF(EthernetDpdk, "RXM2func[%d]: Send a response packet to DTA\n", queueID);
    
    pkt->makeResponse();

    Tick headerDelay = pkt->headerDelay;
    Tick payloadDelay = pkt->payloadDelay;
    Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
    pkt->headerDelay = pkt->payloadDelay = 0;
    const Tick delay = receive_delay + igbe->cxlMemDelay; 
    
    assert(pkt->isResponse());
    igbe->m2funcPort->schedTimingResp(pkt, curTick() + delay);
}

// =====================================================================
// NIC Push RX (CXL.cache WrCur / GO_WritePull) helpers
// =====================================================================

PacketPtr
IGbE::RxM2funcContext::makeWrCurPacket(Addr ctrlAddr)
{
    // WrCur is a small control request. Physical size on the IOXBar is set by
    // IGbE::nicPushRxWrCurPktSize (8 or 16). Logical payload is just the queueID;
    // credit accounting is per-queue and counter-based, so no per-WrCur sequence.
    uint32_t pktSize = igbe->nicPushRxWrCurPktSize;
    RequestPtr req = std::make_shared<Request>(ctrlAddr, pktSize, 0,
                                               igbe->pushRxRequestorId);
    PacketPtr pkt = new Packet(req, MemCmd::WriteReq);
    pkt->allocate();
    uint8_t buf[16] = {0};
    uint16_t qid = (uint16_t)queueID;
    if (pktSize >= 2)
        memcpy(buf + 0, &qid, 2);
    pkt->setData(buf);
    pkt->setRealReqSize(std::min<uint32_t>(pktSize, 2));
    pkt->setDTAQueueID((uint32_t)queueID);
    wrCurInflight++;
    return pkt;
}

PacketPtr
IGbE::RxM2funcContext::makeNextDataFlit(Addr dataAddr)
{
    if (m2funcRxFifo.empty() && !streaming)
        return nullptr;

    // Build a fresh WriteReq (not a response) for push mode. Mark as
    // fire-and-forget — DTA does not respond to pushed data; admission was
    // already granted by the prior GO_WritePull credit.
    RequestPtr req = std::make_shared<Request>(dataAddr, igbe->flitSize, 0,
                                               igbe->pushRxRequestorId);
    PacketPtr pkt = new Packet(req, MemCmd::WriteReq);
    pkt->allocate();
    pkt->setNoResponse();

    // Mirror sendNextPackedFlit's payload-fill body, but produce a request packet.
    if (!streaming)
        prepareNextStream();

    bool isFirstFlitOfEthPacket = (streamOff == 0);
    uint8_t cxlPacket[igbe->flitSize];
    memset(cxlPacket, 0, igbe->flitSize);
    uint64_t cxlReqSize = pkt->getSize();
    uint64_t filled = 0;

    while (filled < cxlReqSize && streaming) {
        if (streamOff >= streamLen) {
            if (streamBuf) {
                delete[] streamBuf;
                m2funcRxFifo.pop_front();
                streamBuf = nullptr;
            }
            if (!m2funcRxFifo.empty()) {
                prepareNextStream();
                assert(!isFirstFlitOfEthPacket);
                isFirstFlitOfEthPacket = true;
            } else {
                streaming = false;
                break;
            }
        }
        assert(streamBuf != nullptr);
        assert(streamLen > streamOff);
        assert(filled < cxlReqSize);
        uint64_t remainStream = streamLen - streamOff;
        uint64_t remainFlit = cxlReqSize - filled;
        uint64_t toCopy = std::min(remainStream, remainFlit);
        memcpy(cxlPacket + filled, streamBuf + streamOff, toCopy);
        filled += toCopy;
        streamOff += toCopy;
    }

    if (filled == 0) {
        delete pkt;
        return nullptr;
    }

    if (isFirstFlitOfEthPacket)
        pkt->setDdioHeader();
    pkt->setData(cxlPacket, igbe->flitSize);
    pkt->setRealReqSize(filled);
    pkt->setDTAQueueID((uint32_t)queueID);
    return pkt;
}

void
IGbE::RxM2funcContext::recvGoWritePull(PacketPtr pkt)
{
    assert(wrCurInflight > 0);
    wrCurInflight--;
    // Use the response packet itself as a credit token (1 credit = 1 flit).
    goWritePullQueue.push_back(pkt);
}

void
IGbE::RxM2funcContext::popGoWritePullCredit()
{
    assert(!goWritePullQueue.empty());
    PacketPtr credit = goWritePullQueue.front();
    goWritePullQueue.pop_front();
    delete credit;
}


// =====================================================================
// IGbE - NIC Push RX outgoing path (cxlSendTick / makeWrCurReq / sendNextOutReq)
// =====================================================================

void
IGbE::makeWrCurReq()
{
    if (!nicPushRxEnable)
        return;
    // Per-queue cap = NIC-wide cap / numQueues. Mirrors DTA::makeCXLRDReq's
    //   uint64_t numCXLRDMAX_per_queue = numCXLRDMAX / numDTAQueues;
    uint32_t wrCurMaxPerQueue =
        (numQueues > 0) ? (nicPushRxWrCurMax / (uint32_t)numQueues)
                        : nicPushRxWrCurMax;
    if (wrCurMaxPerQueue == 0)
        wrCurMaxPerQueue = 1; // never starve a queue completely

    // Round-robin across queues so no one is starved. Mirrors per-queue
    // behavior of rxM2funcStateMachine in pull mode.
    for (int i = 0; i < numQueues; i++) {
        int q = (makeWrCurRRIdx + i) % numQueues;
        if (!rxM2funcContextArray[q] || !rxM2funcContextArray[q]->isDTAEnabled())
            continue;
        RxM2funcContext *ctx = rxM2funcContextArray[q];
        uint32_t inflight = ctx->getWrCurInflight();
        uint32_t credits = (uint32_t)ctx->goWritePullCredits();
        bool sendNew = false;
        if (nicPushRxPRI) {
            // Proactive pre-send: keep the credit pipeline filled
            if (inflight + credits < wrCurMaxPerQueue)
                sendNew = true;
        } else {
            // Demand-driven: count *flits* (not packets) that still need to
            // be pushed. m2funcRxFifoEntry.packetLength is ceil'd to flitSize
            // in processRxPacket(), and a packet may be mid-stream too. Asking
            // for credits per-packet (rxFifoSize) under-provisions multi-flit
            // packets and stalls the second flit.
            size_t flitsNeeded = ctx->rxFifoFlitCount();
            if (flitsNeeded > (size_t)(credits + inflight) &&
                inflight + credits < wrCurMaxPerQueue)
                sendNew = true;
        }
        if (sendNew) {
            Addr ctrlAddr = dtaPushRxCtrlAddr + (Addr)q * dtaPushRxRangePerQueue;
            PacketPtr pkt = ctx->makeWrCurPacket(ctrlAddr);
            cxlOutReqQueue.push_back(pkt);
        }
    }
    makeWrCurRRIdx = (makeWrCurRRIdx + 1) % (numQueues > 0 ? numQueues : 1);
}

void
IGbE::sendNextOutReq()
{
    if (!nicPushRxEnable || !rxPushPort)
        return;
    if (cxlOutReqQueue.empty())
        return;
    if (rxPushPort->isWaitingOnRetry()) {
        return;
    }
    PacketPtr pkt = cxlOutReqQueue.front();
    bool isCtrl = inPushRxCtrlRange(pkt->getAddr());
    int qid = pushRxQueueFromAddr(pkt->getAddr());
    bool ok = rxPushPort->trySend(pkt);
    if (ok) {
        cxlOutReqQueue.pop_front();
    }
}

void
IGbE::cxlSendTick()
{
    if (!nicPushRxEnable)
        return;

    // 1) Generate WrCur control requests if credit pipeline has room
    makeWrCurReq();

    // 2) For each queue, build at most one Data flit per tick if a credit is
    //    available. Inter-queue interleaving is acceptable because each flit
    //    carries its DTA queue ID via address and pkt boundary is marked with
    //    DDIO header on the first flit (same pattern as pull mode).
    for (int q = 0; q < numQueues; q++) {
        if (!rxM2funcContextArray[q] || !rxM2funcContextArray[q]->isDTAEnabled())
            continue;
        RxM2funcContext *ctx = rxM2funcContextArray[q];
        if (ctx->goWritePullCredits() == 0)
            continue;
        if (!ctx->hasRxFifoData())
            continue;
        Addr dataAddr = dtaPushRxDataAddr + (Addr)q * dtaPushRxRangePerQueue;
        PacketPtr dpkt = ctx->makeNextDataFlit(dataAddr);
        if (dpkt) {
            ctx->popGoWritePullCredit();
            cxlOutReqQueue.push_back(dpkt);
        }
    }

    // 3) Drain at most one packet to the bus this tick (matches DTA::cxlSendTick cadence)
    sendNextOutReq();

    // 4) Reschedule if work remains
    if (cxlClkPeriod > 0) {
        // Per-queue cap matches makeWrCurReq's slicing of the NIC-wide cap.
        uint32_t wrCurMaxPerQueue =
            (numQueues > 0) ? (nicPushRxWrCurMax / (uint32_t)numQueues)
                            : nicPushRxWrCurMax;
        if (wrCurMaxPerQueue == 0)
            wrCurMaxPerQueue = 1;

        bool moreWork = !cxlOutReqQueue.empty();
        if (!moreWork) {
            for (int q = 0; q < numQueues && !moreWork; q++) {
                if (!rxM2funcContextArray[q] || !rxM2funcContextArray[q]->isDTAEnabled())
                    continue;
                RxM2funcContext *ctx = rxM2funcContextArray[q];
                if (ctx->getWrCurInflight() > 0)
                    moreWork = true;
                if (ctx->goWritePullCredits() > 0 && ctx->hasRxFifoData())
                    moreWork = true;
                if (nicPushRxPRI &&
                    (ctx->getWrCurInflight() + ctx->goWritePullCredits()) < wrCurMaxPerQueue)
                    moreWork = true;
            }
        }
        if (moreWork && !cxlSendTickEvent.scheduled())
            schedule(cxlSendTickEvent, curTick() + cxlClkPeriod);
    }
}


// =====================================================================
// RxPushPort - response and retry handling
// =====================================================================

bool
RxPushPort::recvTimingResp(PacketPtr pkt)
{
    Addr addr = pkt->getAddr();
    int q = dev->pushRxQueueFromAddr(addr);
    if (q < 0) {
        delete pkt;
        return true;
    }
    if (dev->inPushRxCtrlRange(addr)) {
        // GO_WritePull response: hand to context as a credit
        dev->rxM2funcContextArray[q]->recvGoWritePull(pkt);
        if (dev->cxlClkPeriod > 0 && !dev->cxlSendTickEvent.scheduled())
            dev->schedule(dev->cxlSendTickEvent, curTick() + dev->cxlClkPeriod);
    } else {
        // Data write response: should not happen since data is fire-and-forget
        // (NIC sets setNoResponse on data flits). If it does arrive, just ACK.
        delete pkt;
    }
    return true;
}

void
RxPushPort::recvReqRetry()
{
    waitingOnRetry = false;
    if (blockedPkt != nullptr) {
        PacketPtr pkt = blockedPkt;
        blockedPkt = nullptr;
        if (!sendTimingReq(pkt)) {
            waitingOnRetry = true;
            blockedPkt = pkt;
            return;
        }
        if (!dev->cxlOutReqQueue.empty() && dev->cxlOutReqQueue.front() == pkt) {
            dev->cxlOutReqQueue.pop_front();
        }
    }
    if (dev->cxlClkPeriod > 0 && !dev->cxlSendTickEvent.scheduled())
        dev->schedule(dev->cxlSendTickEvent, curTick() + dev->cxlClkPeriod);
}


void
IGbE::RxM2funcContext::serialize(CheckpointOut &cp) const
{
    SERIALIZE_SCALAR(queueID);
    SERIALIZE_SCALAR(rxContextFifoSize);
    SERIALIZE_SCALAR(remainPacket);
    SERIALIZE_SCALAR(bytesSent);
    SERIALIZE_SCALAR(splitCount);
    SERIALIZE_SCALAR(rxCount);

    // Serialize m2funcRxFifo
    uint64_t m2funcRxFifoSize = m2funcRxFifo.size();
    SERIALIZE_SCALAR(m2funcRxFifoSize);
    for (uint64_t i = 0; i < m2funcRxFifoSize; i++) {
        const m2funcRxFifoEntry &entry = m2funcRxFifo[i];
        paramOut(cp, csprintf("m2funcRxFifo[%d].rxCount", i), entry.rxCount);
        paramOut(cp, csprintf("m2funcRxFifo[%d].packetLength", i), entry.packetLength);
        paramOut(cp, csprintf("m2funcRxFifo[%d].descLength", i), entry.descLength);
        paramOut(cp, csprintf("m2funcRxFifo[%d].dataLength", i), entry.dataLength);
        arrayParamOut(cp, csprintf("m2funcRxFifo[%d].packetData", i), entry.packetData, entry.packetLength);
    }
}

void
IGbE::RxM2funcContext::unserialize(CheckpointIn &cp)
{
    UNSERIALIZE_SCALAR(queueID);
    UNSERIALIZE_SCALAR(rxContextFifoSize);
    UNSERIALIZE_SCALAR(remainPacket);
    UNSERIALIZE_SCALAR(bytesSent);
    UNSERIALIZE_SCALAR(splitCount);
    UNSERIALIZE_SCALAR(rxCount);

    // Unserialize m2funcRxFifo
    uint64_t m2funcRxFifoSize = 0;
    UNSERIALIZE_SCALAR(m2funcRxFifoSize);
    m2funcRxFifo.resize(m2funcRxFifoSize);
    for (uint64_t i = 0; i < m2funcRxFifoSize; i++) {
        m2funcRxFifoEntry &entry = m2funcRxFifo[i];
        paramIn(cp, csprintf("m2funcRxFifo[%d].rxCount", i), entry.rxCount);
        paramIn(cp, csprintf("m2funcRxFifo[%d].packetLength", i), entry.packetLength);
        paramIn(cp, csprintf("m2funcRxFifo[%d].descLength", i), entry.descLength);
        paramIn(cp, csprintf("m2funcRxFifo[%d].dataLength", i), entry.dataLength);
        arrayParamIn(cp, csprintf("m2funcRxFifo[%d].packetData", i), entry.packetData, entry.packetLength);
    }
}
///////////////////////////// IGbE::TxM2funcContext //////////////////////////////

IGbE::TxM2funcContext::TxM2funcContext(IGbE *i, std::string n, int _txContextFifoSize, int qid, bool _enableDTA, bool enable_flit_packing)
    : igbe(i), _name(n), txContextFifoSize(_txContextFifoSize), queueID(qid),
      pktDone(false), ethPktSize(0), txDesc(0), receivedPktSize(0), cxlPktOffset(0), descSize(8), isTcp(false), pktWaiting(false), pktMultiDesc(false), txCount(0), enableDTA(_enableDTA), enableFlitPacking(enable_flit_packing)
{    
    tsoEntry.tsoEnabled = false;
    tsoEntry.txPktExists = false;
    tsoEntry.headerLen = 0;
    tsoEntry.mss = 0;
    tsoEntry.totalLen = 0;
    tsoEntry.usedLen = 0;
    tsoEntry.prevSeq = 0;
    tsoEntry.loadedHeader = false;
    tsoEntry.ethPacketHasHeader = false;
    tsoEntry.tsoPkts = 0;

    // Initialize bitmask
    bitmaskWrap.bitmaskSize = (initial_bitmask_size_bytes * 8);
    bitmaskWrap.bitmask = (uint8_t*)malloc(initial_bitmask_size_bytes);
    if (bitmaskWrap.bitmask == NULL) {
        panic("Failed to allocate bitmask\n");
    }
    memset(bitmaskWrap.bitmask, 0, initial_bitmask_size_bytes);
    bitmaskWrap.readCursor = 0;
    bitmaskWrap.updateCursor = 0;

    m2funcTxFifo.clear();

    if (enableFlitPacking) {
        printf("TXM2func[%d]: Flit packing is enabled\n", queueID);
    } else {
        printf("TXM2func[%d]: Flit packing is disabled\n", queueID);
    }

    memset(txDescPartialBuffer, 0, sizeof(txDescPartialBuffer));
    txDescPartialSize = 0;
}

IGbE::TxM2funcContext::~TxM2funcContext()
{
    // Free bitmask
    free(bitmaskWrap.bitmask);

    // Free m2funcTxFifo's packetData
    for (auto it = m2funcTxFifo.begin(); it != m2funcTxFifo.end(); it++) {
        delete[] it->packetData;
    }
    m2funcTxFifo.clear();
}

void
IGbE::TxM2funcContext::processTxPacket(EthPacketPtr ethpkt, int dataSize, uint8_t* data, bool isHeader, bool ixsm, bool txsm)
{
    /**
     * This function processes the packet in the M2func context. If offload is needed,
     * it will be done here. Make a EthPacket from the cxl_packet
     */
    DPRINTF(EthernetDpdk, "TXM2func[%d]: Processing Ethpacket %p of length: %d\n", queueID, ethpkt.get(), dataSize);
    if (isHeader) {
        panic("TSO header processing is not implemented yet\n");
    } else {
        uint8_t *dest = ethpkt->data + ethpkt->length;
        memcpy(dest, data, (size_t) dataSize);

        // Update the ethpkt length
        ethpkt->length += dataSize;
        ethpkt->simLength += dataSize;

        DPRINTF(EthernetDpdk, "TXM2func[%d]: Ethpacket length updated to: %d\n", queueID, ethpkt->length);
        if (tsoEntry.tsoEnabled) {
            panic("TSO processing is not implemented yet\n");
        }
        
        // Offload checksums
        if (ixsm || txsm) {
            DPRINTF(EthernetDpdk, "TXM2func[%d]: Offloading checksums\n", queueID);
            IpPtr ip(ethpkt);
            Ip6Ptr ip6(ethpkt);
            assert(ip || ip6);      
            if (ip && ixsm) {
                ip->sum(0);
                ip->sum(cksum(ip));
                igbe->etherDeviceStats.txIpChecksums++;
                DPRINTF(EthernetDpdk, "TXM2func[%d]: Calculated IP checksum\n", queueID);
            }
            if (txsm) {
                TcpPtr tcp = ip ? TcpPtr(ip) : TcpPtr(ip6);
                UdpPtr udp = ip ? UdpPtr(ip) : UdpPtr(ip6);
                if (tcp) {
                    tcp->sum(0);
                    tcp->sum(cksum(tcp));
                    igbe->etherDeviceStats.txTcpChecksums++;
                    DPRINTF(EthernetDpdk, "TXM2func[%d]: Calculated TCP checksum\n", queueID);
                } else if (udp) {
                    assert(udp);
                    udp->sum(0);
                    udp->sum(cksum(udp));
                    igbe->etherDeviceStats.txUdpChecksums++;
                    DPRINTF(EthernetDpdk, "TXM2func[%d]: Calculated UDP checksum\n", queueID);
                } else {
                    panic("TXM2func: Told to checksum, but don't know how\n");
                }
            }
        }

        igbe->checkDrain();
        return;
    }

}
        
bool 
IGbE::TxM2funcContext::txM2funcStateMachine()
{
    //Check m2funcTxFifo and process the packets in the m2funcTxFifo & push to the txFifo
    
    // Check if txPacket is available to push to txFifo
    if (igbe->txPacketArray[queueID] && pktDone && receivedPktSize) {
        assert(ethPktSize == receivedPktSize);
        if (igbe->numWireInterfaces > 1) {
            // Multi-wire NIC: push this queue's reassembled frame onto its own
            // wire's TX FIFO, arbitrated by that wire's private round-robin.
            int wire = igbe->wireOfQueue(queueID);
            if (igbe->candidateTxQueueVec[wire] != queueID) {
                DPRINTF(EthernetDpdk, "TXM2func[%d]: not candidate for wire %d (candidate %d)\n",
                        queueID, wire, igbe->candidateTxQueueVec[wire]);
                return true; // keep ticking
            }
            DPRINTF(EthernetDpdk, "TXM2func[%d]: packet placed in TX FIFO (wire %d)\n", queueID, wire);
            bool success = igbe->txFifoVec[wire].push(igbe->txPacketArray[queueID]);
            igbe->txFifoTick = true && igbe->drainState() != DrainState::Draining;
            assert(success);
            igbe->txNumEthernetPacketSent[queueID]++;
            igbe->successTxQueueSendVec[wire] = true;
            igbe->txPacketArray[queueID] = nullptr;
            pktDone = false;
            ethPktSize = 0;
            receivedPktSize = 0;
            txDesc = 0;
            return true; // keep ticking
        }
        if (igbe->candidateTxQueue != queueID) {
            DPRINTF(EthernetDpdk, "TXM2func[%d]: Packet available to push FIFO, but not for this queue, candidate is %d\n", queueID, igbe->candidateTxQueue);

            return true; // It means this context needs to keep ticking
        } else {
            DPRINTF(EthernetDpdk, "TXM2func[%d]: packet placed in TX FIFO\n", queueID);
            bool success =
                (igbe->txFifo).push(igbe->txPacketArray[queueID]);
            igbe->txFifoTick = true && igbe->drainState() != DrainState::Draining;
            assert(success);
            igbe->txNumEthernetPacketSent[queueID]++;
            
            // set successTxQueueSend to true
            igbe->successTxQueueSend = true;

            // unset processed packet
            igbe->txPacketArray[queueID] = nullptr;
            pktDone = false;
            ethPktSize = 0;
            receivedPktSize = 0;
            txDesc = 0;

            return true; // It means this context needs to keep ticking
        }
    }

    if (m2funcTxFifo.empty()) {
        DPRINTF(EthernetDpdk, "TXM2func[%d]: No packet to process\n", queueID);

        return true; // It means this context may need to keep ticking
    } else {
        // Pop the packet from m2funcTxFifo
        // Check if there is a packet, which is partially processed
        if (igbe->txPacketArray[queueID]) {
            // There is a EthPacket, which is currently being processed
            // If this condition is true, the corresponding txDesc and ethPktSize should be set
            DPRINTF(EthernetDpdk, "TXM2func[%d]: Partially processed packet exists\n", queueID);
            // Check if the packet is partially processed
            assert(ethPktSize > 0);
            assert(!pktDone);
            assert(txDesc != 0);
            assert(ethPktSize >= receivedPktSize);

            // Process the packet
            m2funcTxFifoEntry entry = m2funcTxFifo.front();
            uint64_t cxl_pkt_size = entry.packetLength;
            uint8_t *cxl_pkt_data = entry.packetData;
            uint64_t toCopy = 0;

            if (enableFlitPacking) {
                cxl_pkt_data = cxl_pkt_data + cxlPktOffset;
            }

            assert(cxl_pkt_size > cxlPktOffset);
            uint64_t remainCXLSize = cxl_pkt_size - cxlPktOffset;
            // NicMem: only need min(64, ethPktSize) from CXL, not the full ethPktSize
            uint64_t rxTargetSize = igbe->nicmemEnable ? std::min((uint64_t)64, ethPktSize) : ethPktSize;
            uint64_t remainEthSize = rxTargetSize - receivedPktSize;
            toCopy = std::min(remainCXLSize, remainEthSize);
            if (toCopy > 0) {
                DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: Processing cxl_packet of length: %ld, cxlPktOffset: %ld, ethPktSize: %ld, receivedPktSize: %ld, toCopy: %ld\n", queueID, cxl_pkt_size, cxlPktOffset, ethPktSize, receivedPktSize, toCopy);
                processTxPacket(igbe->txPacketArray[queueID], toCopy, cxl_pkt_data,
                    false, cxlMemTxdOp::cxlIxsm(txDesc), cxlMemTxdOp::cxlTxsm(txDesc));
            } else {
                DPRINTF(EthernetDpdk, "TXM2func[%d]: No data to process. Even without parsing descriptor phase. Have to look at this case. cxl_pkt_size: %ld, cxlPktOffset: %ld, ethPktSize: %ld, receivedPktSize: %ld\n"
                    , queueID, cxl_pkt_size, cxlPktOffset, ethPktSize, receivedPktSize);
                assert(0);
            }
                        
            // Update the current processing ethpkt stats
            receivedPktSize += toCopy;
            cxlPktOffset += toCopy;

            // Print current copied ethPkt data
            DPRINTF(EthernetDpdk,"[NIC], %llu, remainCXLSize: %llu, remainEthSize: %llu, toCopy: %llu. Current cxlPktOffset: %llu, receivedPktSize: %llu. ethPkt data: \n",
                curTick(), remainCXLSize, remainEthSize, toCopy, cxlPktOffset, receivedPktSize);

            // Update stats
            igbe->etherDeviceStats.txBytesM2funcData += toCopy;

            if (!enableFlitPacking) {
                igbe->etherDeviceStats.txBytesM2func += cxl_pkt_size;
                cxlPktOffset = 0;
                delete[] entry.packetData; 

                m2funcTxFifo.pop_front();               
            } else {
                if (cxlPktOffset >= cxl_pkt_size) {
                    DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: Pop the packet from m2funcTxFifo with cxlPktOffset: %ld, cxl_pkt_size: %ld\n", queueID, cxlPktOffset, cxl_pkt_size);
                    igbe->etherDeviceStats.txBytesM2func += cxl_pkt_size;
                    cxlPktOffset = 0;
                    delete[] entry.packetData;

                    m2funcTxFifo.pop_front();
                }
            }

            // Check if the packet is fully processed
            {
                uint64_t cxlTargetSize = igbe->nicmemEnable ? std::min((uint64_t)64, ethPktSize) : ethPktSize;
                if (receivedPktSize == cxlTargetSize) {
                    if (igbe->nicmemEnable && ethPktSize > receivedPktSize) {
                        // NicMem: CXL transfer done. Expand EthPacket to full size immediately.
                        DPRINTF(EthernetDpdk, "TXM2func[%d]: NicMem: CXL transfer done (%lu bytes). Setting EthPacket to full size %lu\n",
                                queueID, receivedPktSize, ethPktSize);
                        igbe->txPacketArray[queueID]->length = ethPktSize;
                        igbe->txPacketArray[queueID]->simLength = ethPktSize;
                        receivedPktSize = ethPktSize;
                    }
                    pktDone = true;
                    updateBitmask(1);
                    DPRINTF(EthernetDpdk, "TXM2func[%d]: Packet is fully processed and update bitmask\n", queueID);
                }
            }

            return true; // It means this context may need to keep ticking
        } else {
            // There is no EthPacket, which is currently being processed

            m2funcTxFifoEntry entry = m2funcTxFifo.front();
            uint64_t cxl_pkt_size = entry.packetLength;
            uint8_t *cxl_pkt_data = entry.packetData;
            uint64_t toCopy = 0;
            assert(ethPktSize == 0);
            assert(receivedPktSize == 0);
            assert(!pktDone);

            if (enableFlitPacking) {
                cxl_pkt_data = cxl_pkt_data + cxlPktOffset;
            }

            // If txDesc == 0, it means we have to process the descriptor first
            if (txDesc == 0) {
                // Have to consider when remain cxl_pkt_size is less than descSize
                assert(cxl_pkt_size >= cxlPktOffset);
                uint64_t remainCXLSize = cxl_pkt_size - cxlPktOffset;
                uint64_t remainDescSize = descSize - txDescPartialSize;
                uint64_t copySize = std::min(remainCXLSize, remainDescSize);

                if (copySize > 0) {
                    DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: Processing cxl_packet of length: %ld, cxlPktOffset: %ld, copySize: %ld\n", queueID, cxl_pkt_size, cxlPktOffset, copySize);
                    // Copy the descriptor data
                    memcpy(txDescPartialBuffer + txDescPartialSize, cxl_pkt_data, copySize);
                    txDescPartialSize += copySize;
                    cxlPktOffset += copySize;
                    DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: txDescPartialSize: %ld, txDescPartialBuffer: \n", queueID, txDescPartialSize);
                } else {
                    DPRINTF(EthernetDpdk, "TXM2func[%d]: No data to process. Even without parsing descriptor phase. Have to look at this case. cxl_pkt_size: %ld, cxlPktOffset: %ld\n"
                        , queueID, cxl_pkt_size, cxlPktOffset);
                    assert(0);
                }

                if (txDescPartialSize < descSize) {
                    // Not enough data to process the descriptor
                    DPRINTF(EthernetDpdk, "TXM2func[%d]: Not enough data to process the descriptor. txDescPartialSize: %ld, descSize: %ld\n", queueID, txDescPartialSize, descSize);
                    assert(txDesc == 0);
                    // Maybe we use whole cxl_pkt_data
                    if (cxlPktOffset >= cxl_pkt_size) {
                        // We have used all the cxl_pkt_data, but we don't have enough data to process the descriptor
                        // This means we have to wait for more data
                        DPRINTF(EthernetDpdk, "TXM2func[%d]: Not enough data to process the descriptor, but cxlPktOffset: %ld >= cxl_pkt_size: %ld. Pop the packet from m2funcTxFifo\n", queueID, cxlPktOffset, cxl_pkt_size);
                        igbe->etherDeviceStats.txBytesM2func += cxl_pkt_size;
                        
                        // Pop the entry from m2funcTxFifo
                        cxlPktOffset = 0;
                        delete[] entry.packetData;
                        m2funcTxFifo.pop_front();
                        
                        return true; // It means this context may need to keep ticking  
                    } else {
                        printf("[LOG_ETH_ERR], %llu, TXM2func[%d]: Not enough data to process the descriptor, but cxlPktOffset: %ld < cxl_pkt_size: %ld. Wait for more data\n", 
                            curTick(), queueID, cxlPktOffset, cxl_pkt_size);
                        assert(0);
                    }
                } else {
                    // We have enough data to process the descriptor
                    assert(txDescPartialSize == descSize);
                    // Parse the descriptor
                    txDesc = *(uint64_t*)txDescPartialBuffer;
                    txDescPartialSize = 0; // Reset the partial buffer size
                    memset(txDescPartialBuffer, 0, sizeof(txDescPartialBuffer)); // Reset the partial buffer
                    DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: New txDesc received. with ethPktSize: %lu, txDesc.pkt_len: \n", queueID, cxlMemTxdOp::cxlGetLen(txDesc));
                }
            }

            // for CXL, place d2 part at first and d1 part at second - to match with not context case
            // First check if this cxl_packet is for context packet
            assert(txDesc != 0);
            if (cxlMemTxdOp::cxlIsContext(txDesc)) {
                // This is a context descriptor
                // Pkt size is 16 bytes
                assert(cxl_pkt_size >= 16);
                // TSO is used for the context descriptor
                // Set TSO entry
                uint64_t descData2 = *(uint64_t*)(cxl_pkt_data); //d2 part is at first for m2func
                uint64_t descData1 = *(uint64_t*)(cxl_pkt_data + 8); //d1 part is at second for m2func
                cxlPktOffset += 16;

                DPRINTF(EthernetDpdk, "TXM2func[%d]: Context descriptor received, descData2: %#X, descData1: %#X\n", queueID, descData2, descData1);

                if (!tsoEntry.tsoEnabled) {
                    tsoEntry.headerLen = cxlMemTxdOp::cxlHdrlen(descData1, descData2);
                    tsoEntry.mss = cxlMemTxdOp::cxlMss(descData2);
                    DPRINTF(EthernetDpdk, "TXM2func[%d]: TCP offload enabled for packet hdrlen: "
                            "%d mss: %d\n", queueID, tsoEntry.headerLen, tsoEntry.mss);
                    if (cxlMemTxdOp::cxlIsType(descData2, cxlMemTxdOp::CXL_M_TXD_CNXT) && 
                        cxlMemTxdOp::cxlTse(descData2)) {
                        DPRINTF(EthernetDpdk, "TXM2func[%d]: TCP offload enabled for packet hdrlen: "
                                "%d mss: %d paylen %d\n", queueID, tsoEntry.headerLen,
                                tsoEntry.mss, cxlMemTxdOp::cxlGetLen(descData2));
                        tsoEntry.tsoEnabled = true;
                        tsoEntry.totalLen = cxlMemTxdOp::cxlGetLen(descData2);
                        tsoEntry.loadedHeader = false;
                        tsoEntry.usedLen = 0;
                        tsoEntry.prevSeq = 0;
                        tsoEntry.txPktExists = false;
                        tsoEntry.ethPacketHasHeader = false;
                        tsoEntry.tsoPkts = 0;
                    } 
                } else {
                    DPRINTF(EthernetDpdk, "TXM2func[%d]: TCP offload already enabled\n", queueID);
                }
                if (!enableFlitPacking) {
                    cxlPktOffset = 0;
                    delete[] entry.packetData;
                    m2funcTxFifo.pop_front();
                } else {
                    if (cxlPktOffset >= cxl_pkt_size) {
                        cxlPktOffset = 0;
                        delete[] entry.packetData;
                        m2funcTxFifo.pop_front();
                    } 
                }
                return true; // It means this context may need to keep ticking
            } else {
                // This is a cxl_packet that is with TX descriptor and payload
                // descriptor comes first and payload comes later
                // descriptor size is 8 bytes

                // Parse the descriptor to know the ethPktSize
                ethPktSize = cxlMemTxdOp::cxlGetLen(txDesc);

                // Check txFifo space. Multi-wire NIC: reserve/check the SAME
                // per-wire fifo that the completed packet is pushed to and that
                // txWire() drains. Reserving the scalar txFifo (never drained in
                // multi-wire) would leak its reserved space until full and
                // deadlock reassembly. Single-wire uses the scalar txFifo.
                PacketFifo &txf = (igbe->numWireInterfaces > 1)
                    ? igbe->txFifoVec[igbe->wireOfQueue(queueID)]
                    : igbe->txFifo;
                if (ethPktSize > 0 && (txf.avail() > (ethPktSize))) {
                    // Can process the packet
                    // Make a new EthPacket
                    igbe->txPacketArray[queueID] = std::make_shared<EthPacketData>(16384);

                    // Check TSO is enabled
                    if (tsoEntry.tsoEnabled) {
                        panic("TSO is not supported yet\n");
                    } else {
                        // Not using TSO. Just copy the data to the EthPacket
                        // Reserve txFifo (per-wire fifo when multi-wire)
                        txf.reserve(ethPktSize);
                        DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: Reserving %ld bytes in FIFO and "
                                "beginning processing of new EthPacket\n", queueID, ethPktSize);
                        // Set the current processing packet status
                        receivedPktSize = 0;
                        pktDone = false;
                        
                        // process the packet
                        assert(cxl_pkt_size >= cxlPktOffset);
                        uint64_t remainCXLSize = cxl_pkt_size - cxlPktOffset;
                        // NicMem: only need min(64, ethPktSize) from CXL, not the full ethPktSize
                        uint64_t rxTargetSize = igbe->nicmemEnable ? std::min((uint64_t)64, ethPktSize) : ethPktSize;
                        uint64_t remainEthSize = rxTargetSize - receivedPktSize;
                        toCopy = std::min(remainCXLSize, remainEthSize);
                        if (toCopy > 0) {
                            DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: Processing cxl_packet of length: %ld, current receivedPktSize: %ld, ethPktSize: %ld\n", queueID, cxl_pkt_size, receivedPktSize, ethPktSize);
                            processTxPacket(igbe->txPacketArray[queueID], toCopy, (cxl_pkt_data + descSize), 
                                false, cxlMemTxdOp::cxlIxsm(txDesc), cxlMemTxdOp::cxlTxsm(txDesc));
                        } else {
                            DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: No data to process. cxl_pkt_size: %ld, cxlPktOffset: %ld, ethPktSize: %ld, receivedPktSize: %ld\n", queueID, cxl_pkt_size, cxlPktOffset, ethPktSize, receivedPktSize);
                        }
                        
                        // Update the current processing ethpkt stats
                        receivedPktSize += toCopy;
                        cxlPktOffset += toCopy;

                        // Print current copied ethPkt data
                        DPRINTF(EthernetDpdk,"[NIC], %llu, remainCXLSize: %llu, remainEthSize: %llu, toCopy: %llu. Current cxlPktOffset: %llu, receivedPktSize: %llu. ethPkt data: \n",
                            curTick(), remainCXLSize, remainEthSize, toCopy, cxlPktOffset, receivedPktSize);
                        
                        // Update stat
                        igbe->etherDeviceStats.txBytesM2funcDesc += descSize;
                        igbe->etherDeviceStats.txBytesM2funcData += toCopy;

                        if (!enableFlitPacking) {
                            igbe->etherDeviceStats.txBytesM2func += cxl_pkt_size;

                            cxlPktOffset = 0;
                            delete[] entry.packetData;

                            m2funcTxFifo.pop_front();
                        } else {
                            if (cxlPktOffset >= cxl_pkt_size) {
                                DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: Pop the packet from m2funcTxFifo with cxlPktOffset: %ld, cxl_pkt_size: %ld\n", queueID, cxlPktOffset, cxl_pkt_size);
                                igbe->etherDeviceStats.txBytesM2func += cxl_pkt_size;

                                cxlPktOffset = 0;
                                delete[] entry.packetData;

                                m2funcTxFifo.pop_front();
                            } 
                        }

                        // Check if the packet is fully processed
                        {
                            uint64_t cxlTargetSize = igbe->nicmemEnable ? std::min((uint64_t)64, ethPktSize) : ethPktSize;
                            if (receivedPktSize == cxlTargetSize) {
                                if (igbe->nicmemEnable && ethPktSize > receivedPktSize) {
                                    // NicMem: CXL transfer done. Expand EthPacket to full size immediately.
                                    DPRINTF(EthernetDpdk, "TXM2func[%d]: NicMem: CXL transfer done (%lu bytes). Setting EthPacket to full size %lu\n",
                                            queueID, receivedPktSize, ethPktSize);
                                    igbe->txPacketArray[queueID]->length = ethPktSize;
                                    igbe->txPacketArray[queueID]->simLength = ethPktSize;
                                    receivedPktSize = ethPktSize;
                                }
                                pktDone = true;
                                updateBitmask(1);
                                DPRINTF(EthernetDpdk, "TXM2func[%d]: Packet is fully processed and update bitmask\n", queueID);
                            }
                        }

                        return true; // It means this context may need to keep ticking
                    }

                } else if (ethPktSize > 0) {
                    // Cannot process the packet. FIFO is full
                    igbe->etherDeviceStats.txFifoFullCount++;
                    DPRINTF(EthernetDpdk, "[NIC] TXM2func[%d]: FIFO full, stopping ticking until space "
                            "available in FIFO\n", queueID);
                    // Reset the context
                    ethPktSize = 0;
                    receivedPktSize = 0;
                    pktDone = false;

                    return true; // It means this context may need to keep ticking
                }
            }

        }
    }
}

void 
IGbE::TxM2funcContext::writeM2funcPacket(PacketPtr pkt)
{
    /**
     * Receive packet from the host (TX) and push it to the m2funcTxFifo
     */
    assert(pkt->getSize() <= igbe->flitSize);

    m2funcTxFifoEntry entry;
    entry.packetLength = pkt->getSize();
    if (enableFlitPacking) {
        entry.packetLength = pkt->getRealReqSize();
        DPRINTF(EthernetDpdk, "TXM2func[%d]: Flit packing is enabled, packet length: %ld\n", queueID, entry.packetLength);
    }
    entry.packetData = new uint8_t[entry.packetLength];
    entry.txCount = txCount;
    memcpy(entry.packetData, pkt->getPtr<uint8_t>(), (size_t) (entry.packetLength));
    m2funcTxFifo.push_back(entry);
    
    // Print current received packet data
    DPRINTF(EthernetDpdk,"[NIC], %llu, Received packet with size: %lu, data: \n", curTick(), entry.packetLength);
    DPRINTF(EthernetDpdk, "TXM2func[%d]: Packet %p pushed to m2funcTxFifo with length: %ld with txCount: %ld.\n", queueID, pkt, entry.packetLength, txCount);
    txCount++;

}

void 
IGbE::TxM2funcContext::expandBitmask()
{
    /**
     * Expand the bitmask when the updateCursor exceeds the current size
     * 
     */
    bitmaskWrap.bitmaskSize *= bitmask_expand_factor; // Double the size

    // Reallocate the bitmask
    uint8_t* new_bitmask = reinterpret_cast<uint8_t*>(realloc(bitmaskWrap.bitmask, (bitmaskWrap.bitmaskSize / 8)));
    if (new_bitmask == NULL) {
        panic("Failed to expand bitmask\n");
    }

    // Update the bitmask pointer only after realloc succeeds
    bitmaskWrap.bitmask = new_bitmask;

    // Initialize the newly allocated portion
    memset(
        bitmaskWrap.bitmask + (bitmaskWrap.bitmaskSize / (bitmask_expand_factor * 8)), // Start of the newly allocated part
        0,
        (bitmaskWrap.bitmaskSize / (bitmask_expand_factor * 8))  // Newly allocated size in bytes
    );
}

void 
IGbE::TxM2funcContext::updateBitmask(bool success)
{
    /**
     * Update the bitmask with success or failure for the current TX packet
     * 
     */

    // Check if the updateCursor exceeds the current size
    if (bitmaskWrap.updateCursor >= bitmaskWrap.bitmaskSize) {
        expandBitmask();
    }

    // Set the corresponding bit in the bitmask
    if (success) {
        bitmaskWrap.bitmask[bitmaskWrap.updateCursor / 8] |= (1 << (bitmaskWrap.updateCursor % 8));
    } else {
        bitmaskWrap.bitmask[bitmaskWrap.updateCursor / 8] &= ~(1 << (bitmaskWrap.updateCursor % 8));
    }

    // Increment the updateCursor
    bitmaskWrap.updateCursor++;
}

void 
IGbE::TxM2funcContext::readBitmask(PacketPtr pkt)
{
    /**
     * Set the window size bitmask to pkt
     * 
     */
    uint64_t pktSize = pkt->getSize();

    uint64_t startIdx = bitmaskWrap.readCursor;
    uint8_t response[pktSize];
    memset(response, 0, pktSize);

    assert(bitmaskWrap.readCursor < bitmaskWrap.updateCursor);
    assert((pktSize * 8) >= bitmask_window_size_bits);

    // Check whether bit is zero within the window size
    bool has_zero = false;
    uint64_t zero_idx = 0;
    for (uint64_t i = 0; i < bitmask_window_size_bits; i++) {
        uint64_t bitIdx = startIdx + i;

        if (bitmaskWrap.bitmask[bitIdx / 8] & (1 << (bitIdx % 8))) {
            // Bit is 1
            response[i / 8] |= (1 << (i % 8));
        } else {
            // Bit is 0
            if (!has_zero) {
                // First zero bit
                has_zero = true;
                zero_idx = bitIdx;
            }
        }
    } 

    pkt->setData(response);

    // Update stat
    igbe->etherDeviceStats.txBytesM2func += pktSize;
    igbe->etherDeviceStats.txBytesM2funcBitMask += (bitmask_window_size_bits / 8);

    // Update the readCursor
    if (has_zero) {
        bitmaskWrap.readCursor = zero_idx;
    } else {
        bitmaskWrap.readCursor += bitmask_window_size_bits;
    }

    if (bitmaskWrap.readCursor == startIdx) {
        // Warning: No progress
        DPRINTF(EthernetDpdk, "TXM2func[%d]: No progress in reading bitmask\n", queueID);
        printf("TXM2func[%d]: No progress in reading bitmask\n", queueID);
    }

}

void 
IGbE::TxM2funcContext::serialize(CheckpointOut &cp) const
{
    SERIALIZE_SCALAR(queueID);
    SERIALIZE_SCALAR(txContextFifoSize);
    SERIALIZE_SCALAR(pktDone);
    SERIALIZE_SCALAR(ethPktSize);
    SERIALIZE_SCALAR(txDesc);
    SERIALIZE_SCALAR(receivedPktSize);
    SERIALIZE_SCALAR(descSize);
    SERIALIZE_SCALAR(isTcp);
    SERIALIZE_SCALAR(pktWaiting);
    SERIALIZE_SCALAR(pktMultiDesc);

    paramOut(cp, csprintf("tsoEntry.tsoEnabled"), tsoEntry.tsoEnabled);
    paramOut(cp, csprintf("tsoEntry.txPktExists"), tsoEntry.txPktExists);
    paramOut(cp, csprintf("tsoEntry.mss"), tsoEntry.mss);
    paramOut(cp, csprintf("tsoEntry.headerLen"), tsoEntry.headerLen);
    paramOut(cp, csprintf("tsoEntry.totalLen"), tsoEntry.totalLen);
    paramOut(cp, csprintf("tsoEntry.loadedHeader"), tsoEntry.loadedHeader);
    paramOut(cp, csprintf("tsoEntry.ethPacketHasHeader"), tsoEntry.ethPacketHasHeader);
    paramOut(cp, csprintf("tsoEntry.usedLen"), tsoEntry.usedLen);
    paramOut(cp, csprintf("tsoEntry.prevSeq"), tsoEntry.prevSeq);
    paramOut(cp, csprintf("tsoEntry.tsoPkts"), tsoEntry.tsoPkts);

    SERIALIZE_SCALAR(txCount);

    // Serialize m2funcTxFifo
    uint64_t m2funcTxFifoSize = m2funcTxFifo.size();
    SERIALIZE_SCALAR(m2funcTxFifoSize);
    for (uint64_t i = 0; i < m2funcTxFifoSize; i++) {
        const m2funcTxFifoEntry &entry = m2funcTxFifo[i];
        paramOut(cp, csprintf("m2funcTxFifo[%d].txCount", i), entry.txCount);
        paramOut(cp, csprintf("m2funcTxFifo[%d].packetLength", i), entry.packetLength);
        arrayParamOut(cp, csprintf("m2funcTxFifo[%d].packetData", i), entry.packetData, entry.packetLength);
    }

    // Serialize bitmask
    SERIALIZE_SCALAR(bitmaskWrap.bitmaskSize);
    SERIALIZE_SCALAR(bitmaskWrap.updateCursor);
    SERIALIZE_SCALAR(bitmaskWrap.readCursor);
    arrayParamOut(cp, "bitmaskWrap.bitmask", bitmaskWrap.bitmask, bitmaskWrap.bitmaskSize / 8);
}

void
IGbE::TxM2funcContext::unserialize(CheckpointIn &cp)
{
    UNSERIALIZE_SCALAR(queueID);
    UNSERIALIZE_SCALAR(txContextFifoSize);
    UNSERIALIZE_SCALAR(pktDone);
    UNSERIALIZE_SCALAR(ethPktSize);
    UNSERIALIZE_SCALAR(txDesc);
    UNSERIALIZE_SCALAR(receivedPktSize);
    UNSERIALIZE_SCALAR(descSize);
    UNSERIALIZE_SCALAR(isTcp);
    UNSERIALIZE_SCALAR(pktWaiting);
    UNSERIALIZE_SCALAR(pktMultiDesc);

    paramIn(cp, csprintf("tsoEntry.tsoEnabled"), tsoEntry.tsoEnabled);
    paramIn(cp, csprintf("tsoEntry.txPktExists"), tsoEntry.txPktExists);
    paramIn(cp, csprintf("tsoEntry.mss"), tsoEntry.mss);
    paramIn(cp, csprintf("tsoEntry.headerLen"), tsoEntry.headerLen);
    paramIn(cp, csprintf("tsoEntry.totalLen"), tsoEntry.totalLen);
    paramIn(cp, csprintf("tsoEntry.loadedHeader"), tsoEntry.loadedHeader);
    paramIn(cp, csprintf("tsoEntry.ethPacketHasHeader"), tsoEntry.ethPacketHasHeader);
    paramIn(cp, csprintf("tsoEntry.usedLen"), tsoEntry.usedLen);
    paramIn(cp, csprintf("tsoEntry.prevSeq"), tsoEntry.prevSeq);
    paramIn(cp, csprintf("tsoEntry.tsoPkts"), tsoEntry.tsoPkts);

    UNSERIALIZE_SCALAR(txCount);

    // Unserialize m2funcTxFifo
    uint64_t m2funcTxFifoSize = 0;
    UNSERIALIZE_SCALAR(m2funcTxFifoSize);
    m2funcTxFifo.resize(m2funcTxFifoSize);
    for (uint64_t i = 0; i < m2funcTxFifoSize; i++) {
        m2funcTxFifoEntry &entry = m2funcTxFifo[i];
        paramIn(cp, csprintf("m2funcTxFifo[%d].txCount", i), entry.txCount);
        paramIn(cp, csprintf("m2funcTxFifo[%d].packetLength", i), entry.packetLength);
        arrayParamIn(cp, csprintf("m2funcTxFifo[%d].packetData", i), entry.packetData, entry.packetLength);
    }

    // Unserialize bitmask
    UNSERIALIZE_SCALAR(bitmaskWrap.bitmaskSize);
    UNSERIALIZE_SCALAR(bitmaskWrap.updateCursor);
    UNSERIALIZE_SCALAR(bitmaskWrap.readCursor);
    bitmaskWrap.bitmask = (uint8_t*)malloc((bitmaskWrap.bitmaskSize / 8));
    arrayParamIn(cp, "bitmaskWrap.bitmask", bitmaskWrap.bitmask, bitmaskWrap.bitmaskSize / 8);
}

///////////////////////////////////// IGbE /////////////////////////////////

void
IGbE::restartClock()
{
    if (!tickEvent.scheduled() && (rxTick || txTick || txFifoTick) &&
        drainState() == DrainState::Running)
        schedule(tickEvent, clockEdge(Cycles(1)));
}

DrainState
IGbE::drain()
{
    unsigned int count(0);
    //Check rxDescCacheArray and txDescCacheArray
    if (commType == CommunicationType::RING) {
        bool rxDescCacheOutstanding = false;
        bool txDescCacheOutstanding = false;
        for (int i = 0; i < numQueues; i++) {
            if (rxDescCacheArray[i]->hasOutstandingEvents()) {
                rxDescCacheOutstanding = true;
            }
            if (txDescCacheArray[i]->hasOutstandingEvents()) {
                txDescCacheOutstanding = true;
            }
        }
        if (rxDescCacheOutstanding || txDescCacheOutstanding) {
            count++;
        }
    }

    txFifoTick = false;
    txTick = false;
    rxTick = false;

    if (tickEvent.scheduled())
        deschedule(tickEvent);

    if (count) {
        DPRINTF(Drain, "IGbE not drained\n");
        return DrainState::Draining;
    } else
        return DrainState::Drained;
}

void
IGbE::drainResume()
{
    Drainable::drainResume();

    txFifoTick = true;
    txTick = true;
    rxTick = true;

    restartClock();
    DPRINTF(EthernetSM, "resuming from drain");
}

void
IGbE::checkDrain()
{
    if (drainState() != DrainState::Draining)
        return;

    txFifoTick = false;
    txTick = false;
    rxTick = false;

    //Check rxDescCacheArray and txDescCacheArray
    if (commType == CommunicationType::RING) {
        bool rxDescCacheOutstanding = false;
        bool txDescCacheOutstanding = false;
        for (int i = 0; i < numQueues; i++) {
            if (rxDescCacheArray[i]->hasOutstandingEvents()) {
                rxDescCacheOutstanding = true;
            }
            if (txDescCacheArray[i]->hasOutstandingEvents()) {
                txDescCacheOutstanding = true;
            }
        }
        if (!rxDescCacheOutstanding && !txDescCacheOutstanding) {
            DPRINTF(Drain, "IGbE done draining, processing drain event\n");
            signalDrainDone();
        }
    }
}

void 
IGbE::enableSmTx() 
{
    if (drainState() != DrainState::Draining) {
        txTick = true;
        restartClock();
    }
}

void 
IGbE::enableSmRx() 
{
    if (drainState() != DrainState::Draining) {
        rxTick = true;
        restartClock();
    }
}

// void
bool
IGbE::txStateMachine(int queueID)
{   
    bool txTickQueue = txTick;
    if (!regs.tctl.en()) {
        txTickQueue = false;
        DPRINTF(EthernetSM, "TXD[%d]: TX disabled, stopping ticking\n", queueID);
        DPRINTF(EthernetDpdk, "TXD[%d]: TX disabled, stopping ticking\n", queueID);
        return txTickQueue;
    }

    // If we have a packet available and it's length is not 0 (meaning it's not
    // a multidescriptor packet) put it in the fifo, otherwise an the next
    // iteration we'll get the rest of the data
    // Check txDescCacheArray has ready ethPacket
    if (txDescCacheArray[queueID]->hasReadyEthPacket()) {
        if (candidateTxQueue != queueID) {
            DPRINTF(EthernetSM, "TXD[%d]: Packet available to push FIFO, but not for this queue, candidate is %d\n", queueID, candidateTxQueue);
            DPRINTF(EthernetDpdk, "TXD[%d]: Packet available to push FIFO, but not for this queue, candidate is %d\n", queueID, candidateTxQueue);

            return txTickQueue;
        } else {
            DPRINTF(EthernetSM, "TXD[%d]: packet placed in TX FIFO. Writeback usedDesc\n", queueID);
            DPRINTF(EthernetDpdk, "TXD[%d]: packet placed in TX FIFO. Writeback usedDesc\n", queueID);

            txPacketArray[queueID] = txDescCacheArray[queueID]->getReadyEthPacket();
            assert(txPacketArray[queueID]);
            bool success =
                txFifo.push(txPacketArray[queueID]);
            txFifoTick = true && drainState() != DrainState::Draining;
            assert(success);

            txPacketArray[queueID] = nullptr;
            txDescCacheArray[queueID]->writebackGlobal((cacheBlockSize()-1)>>4);
            // set successTxQueueSend to true
            successTxQueueSend = true;
            
            return txTickQueue;
        }
    }

    // Only support descriptor granularity
    if (regs.txdctl_array[queueID].lwthresh() &&
        txDescCacheArray[queueID]->descLeft() < (regs.txdctl_array[queueID].lwthresh() * 8)) {
        DPRINTF(EthernetSM, "TXD[%d]: LWTHRESH caused posting of TXDLOW\n", queueID);
        postInterrupt(IT_TXDLOW);
    }

    if (!txDescCacheArray[queueID]->packetHdrWaiting() && txDescCacheArray[queueID]->hasFreeDMAEngine()) {
        // Check DMA is doing or not.
        //  1. Check txDescCacheGlobal's waiting for packet header (packetHdrWaiting). Meaningful only when useTso
        //  2. Check txDescCacheGlobal's DMA engine are all busy.
        // If none of the above, we have to check descriptor is sufficient or not.
        if (txDescCacheArray[queueID]->descLeft() == 0) {
            etherDeviceStats.txRingBufferFull++;
            postInterrupt(IT_TXQE);
            DPRINTF(EthernetSM, "TXD[%d]: No descriptors left in ring, forcing "
                    "writeback stopping ticking and posting TXQE\n", queueID);
            DPRINTF(EthernetDpdk, "TXD[%d]: No descriptors left in ring, forcing "
                    "writeback stopping ticking and posting TXQE\n", queueID);
            txDescCacheArray[queueID]->writebackGlobal(0);
            txDescCacheArray[queueID]->fetchDescriptorsGlobal();
            txTickQueue = false;
            return txTickQueue;
        }

        if (!(txDescCacheArray[queueID]->descUnused())) {
            txDescCacheArray[queueID]->fetchDescriptorsGlobal();
            etherDeviceStats.txDescCacheFullCount++;
            DPRINTF(EthernetSM, "TXD[%d]: No descriptors available in cache, "
                    "fetching and stopping ticking\n", queueID);
            DPRINTF(EthernetDpdk, "TXD[%d]: No descriptors available in cache, "
                    "fetching and stopping ticking\n", queueID);
            txTickQueue = false;
            return txTickQueue;
        }

        txDescCacheArray[queueID]->processContextDesc();
        if (txDescCacheArray[queueID]->packetHdrWaiting()) {
            DPRINTF(EthernetSM,
                    "TXD[%d]: Fetching TSO header, stopping ticking\n", queueID);
            DPRINTF(EthernetDpdk,
                    "TXD[%d]: Fetching TSO header, stopping ticking\n", queueID);
            txTickQueue = false;
            return txTickQueue;
        }

        unsigned size = txDescCacheArray[queueID]->getPacketSize();
        if (size > 0 && txFifo.avail() > size) {
            DPRINTF(EthernetSM, "TXD[%d]: Reserving %d bytes in FIFO and "
                    "beginning DMA of next packet\n", queueID, size);
            DPRINTF(EthernetDpdk, "TXD[%d]: Reserving %d bytes in FIFO and "
                    "beginning DMA of next packet\n", queueID, size);
            txFifo.reserve(size);
            txDescCacheArray[queueID]->getPacketDataGlobal();
        } else if (size == 0) {
            DPRINTF(EthernetSM, "TXD[%d]: getPacketSize returned: %d\n", queueID, size);
            DPRINTF(EthernetSM,
                    "TXD[%d]: No packets to get, writing back used descriptors\n", queueID);
            DPRINTF(EthernetDpdk, "TXD[%d]: getPacketSize returned: %d\n", queueID, size);
            DPRINTF(EthernetDpdk,
                    "TXD[%d]: No packets to get, writing back used descriptors\n", queueID);
            txDescCacheArray[queueID]->writebackGlobal((cacheBlockSize()-1)>>4);
        } else {
            etherDeviceStats.txFifoFullCount++; //TODO - jm: make stat as array
            DPRINTF(EthernetSM, "TXD[%d]: FIFO full, stopping ticking until space "
                    "available in FIFO\n", queueID);
            DPRINTF(EthernetDpdk, "TXD[%d]: FIFO full, stopping ticking until space "
                    "available in FIFO\n", queueID);
            txTickQueue = false;
        }

        return txTickQueue;
    }
    
    if (!txDescCacheArray[queueID]->hasFreeDMAEngine()) {
        DPRINTF(EthernetDpdk, "TXD[%d]: No free DMA engine, stopping ticking\n", queueID);
    }
    DPRINTF(EthernetSM, "TXD[%d]: Nothing to do, stopping ticking\n", queueID);
    DPRINTF(EthernetDpdk, "TXD[%d]: Nothing to do, stopping ticking\n", queueID);
    txTickQueue = false;
    return txTickQueue;
}

bool
IGbE::txBlueFlameStateMachine(int queueID)
{
    // Just call corresponding txDescCacheGlobal's blueFlameTxFifoProcess
    bool txTickQueue = txDescCacheArray[queueID]->blueFlameTxFifoProcess();
    txDescCacheArray[queueID]->blueFlamePushToTxFifo();
    return txTickQueue;
}

uint32_t 
IGbE::computeHash(uint8_t *input, int length) {
    /* Below is the pseudo code of the algorithm in Intel 8257x datasheet
    * ComputeHash(input[], N)
    *   For hash-input input[] of length N bytes (8N bits) and a random secret key K of 320 
    *   bits
    *   Result = 0;
    *   For each bit b in input[] {
    *   if (b == 1) then Result ^= (left-most 32 bits of K);
    *   shift K left 1 bit position;
    *   }
    *   return Result;
    *
    *  K is a 320-bit random secret key, which is stored in the RSSRK register.
    *  K[0] is the left-most byte, MSB of K[0] is the left-most bit of K.
    *  K[0] = rssrk[0] -> 8 bits
    *  K[1] = rssrk[1] -> 8 bits
    * */
    uint32_t result = 0;
    uint64_t keyStream = 0; // 64-bit buffer to hold the sliding window of key bits
    int bitPos = 0;

    union e1000_rssrk_reg {
        uint64_t dword;
        uint8_t rssrk[8];
    } rssrkReg;

    // Load the initial 64 bits of the key stream
    for (int i = 0; i < 8; i++) {
        rssrkReg.rssrk[i] = regs.rssrk[i];
    }
    keyStream = rssrkReg.dword;

    // Iterate over the input bits
    for (int i = 0; i < length; i++) {
        for (int bit = 0; bit < 8; bit++) {
            if (input[i] & (1 << bit)) {
                result ^= uint32_t(keyStream >> 32); // XOR with the left-most 32 bits of the key
            }
            // Shift the key stream left by 1 bit
            keyStream = (keyStream << 1) & 0xFFFFFFFFFFFFFFFF;
            
            if (bitPos < 320) {
                // Load the next bit from the key into the right-most bit of the key stream
                int keyIndex = (bitPos + 64) / 8; // 64 bits are already loaded
                int bitIndex = 7 - ((bitPos + 64) % 8); // 7 is the MSB
                uint64_t newBit = (uint64_t((regs.rssrk[keyIndex % 40] >> bitIndex) & 1));
                keyStream |= newBit;
            }
            bitPos++;
        }
    }

    return result;
}


int
IGbE::doRSS(EthPacketPtr pkt)
{
    // Multi-wire NIC, strict ingress affinity: a frame that arrived on wire w is
    // assigned only to that wire's queue subset [w*qpw, (w+1)*qpw), round-robin
    // within the subset (prefer an empty queue), keeping RX queue 0/1<->wire0 and
    // 2/3<->wire1 in lockstep with the TX egress split. Bypassed when
    // numWireInterfaces==1 (rxWireIdx stays -1).
    if (numWireInterfaces > 1 && pkt->rxWireIdx >= 0) {
        int wire = pkt->rxWireIdx;
        int qpw = queuesPerWire();
        int base = wire * qpw;
        int &cur = prevRSSQueueWire[wire];
        if (cur < base + qpw - 1)
            cur++;
        else
            cur = base;
        if (rxPacketArray[cur] != nullptr) {
            for (int j = 0; j < qpw; j++) {
                if (rxPacketArray[base + j] == nullptr) { cur = base + j; break; }
            }
        }
        return cur;
    }

    /*
        1. Make input for computeHash corresponding to mrqc's tcpipv4, ipv4, tcpipv6, ipv6ex, ipv6
        @x-y denotes bytes x through y of the packet, where byte 0 is the first byte of the IP header
        If tcpipv4:
            Concatenate SourceAddress, DestinationAddress, SourcePort, DestinationPort into one single byte-array, preserving the order in which they occurred in the packet: 
            Input[12] = @12-15, @16-19, @20-21, @22-23.
            Result = ComputeHash(Input, 12);
        If ipv4:
            Concatenate SourceAddress and DestinationAddress into one single byte-array
            Input[8] = @12-15, @16-19
            Result = ComputeHash(Input, 8)
        If tcpipv6:
            Concatenate SourceAddress, DestinationAddress, SourcePort, DestinationPort into one single byte-array, preserving the order in which they occurred in the packet
            Input[36] = @8-23, @24-39, @40-41, @42-43
            Result = ComputeHash(Input, 36)
        If ipv6:
            Input[32] = @8-23, @24-39
            Result = ComputeHash(Input, 32) 
        
        2. use Input to get hash value from computeHash function.
        3. store the hash value to Packet's RSS hash field.
        4. access reta table with hash value[7:0] and get the index.
        5. return the index.
    
    */
    uint8_t *input = new uint8_t[40];
    int length = 0;
    uint32_t hash = 0;

    // Check if the packet is an IPv6 packet
    IpPtr ip = IpPtr(pkt);
    Ip6Ptr ip6 = Ip6Ptr(pkt);
    if (ip || ip6) {
        if (ip6) {
            TcpPtr tcp = TcpPtr(ip6);
            if (tcp) {
                if (regs.mrqc.tcpipv6()) {
                    // tcpipv6
                    int ipHeaderLen = IP6_ADDR_LEN;
                    const uint8_t *srcAddr = ip6->src();
                    const uint8_t *dstAddr = ip6->dst();
                    uint16_t srcPort = tcp->sport();
                    uint16_t dstPort = tcp->dport();
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = srcAddr[i];
                    }
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = dstAddr[i];
                    }
                    input[length++] = (srcPort >> 8) & 0xFF;
                    input[length++] = srcPort & 0xFF;
                    input[length++] = (dstPort >> 8) & 0xFF;
                    input[length++] = dstPort & 0xFF;
                } else if (regs.mrqc.ipv6()) {
                    // ipv6
                    int ipHeaderLen = IP6_ADDR_LEN;
                    const uint8_t *srcAddr = ip6->src();
                    const uint8_t *dstAddr = ip6->dst();
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = srcAddr[i];
                    }
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = dstAddr[i];
                    }
                }
            } else {
                if (regs.mrqc.ipv6()) {
                    // ipv6
                    int ipHeaderLen = IP6_ADDR_LEN;
                    const uint8_t *srcAddr = ip6->src();
                    const uint8_t *dstAddr = ip6->dst();
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = srcAddr[i];
                    }
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = dstAddr[i];
                    }
                }
            }
        } else {
            TcpPtr tcp = TcpPtr(ip);
            if (tcp) {
                if (regs.mrqc.tcpipv4()) {
                    // tcpipv4
                    int ipHeaderLen = IP_ADDR_LEN;
                    uint32_t srcAddr = ip->src();
                    uint32_t dstAddr = ip->dst();
                    uint16_t srcPort = tcp->sport();
                    uint16_t dstPort = tcp->dport();
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = (srcAddr >> (8 * (ipHeaderLen - i - 1))) & 0xFF;
                    }
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = (dstAddr >> (8 * (ipHeaderLen - i - 1))) & 0xFF;
                    }
                    input[length++] = (srcPort >> 8) & 0xFF;
                    input[length++] = srcPort & 0xFF;
                    input[length++] = (dstPort >> 8) & 0xFF;
                    input[length++] = dstPort & 0xFF;
                } else if (regs.mrqc.ipv4()) {
                    // ipv4
                    int ipHeaderLen = IP_ADDR_LEN;
                    uint32_t srcAddr = ip->src();
                    uint32_t dstAddr = ip->dst();
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = (srcAddr >> (8 * (ipHeaderLen - i - 1))) & 0xFF;
                    }
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = (dstAddr >> (8 * (ipHeaderLen - i - 1))) & 0xFF;
                    }
                }
            } else {
                if (regs.mrqc.ipv4()) {
                    // ipv4
                    int ipHeaderLen = IP_ADDR_LEN;
                    uint32_t srcAddr = ip->src();
                    uint32_t dstAddr = ip->dst();
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = (srcAddr >> (8 * (ipHeaderLen - i - 1))) & 0xFF;
                    }
                    for (int i = 0; i < ipHeaderLen; i++) {
                        input[length++] = (dstAddr >> (8 * (ipHeaderLen - i - 1))) & 0xFF;
                    }
                }
            }

        }

        if (length != 0) {
            hash = computeHash(input, length);
            pkt->rssHash = hash; 
            // Access RETA table with hash value[7:0] and get the rx queue idx
            int RETAIdx = hash & 0xFF;
            assert(RETAIdx < 128);
            int rxQueueIdx = regs.reta_array[RETAIdx];
            delete[] input;
            DPRINTF(EthernetDpdk, "At doRSS: Packet(%p) RSS hash is %d, RETAIdx is %d, rxQueueIdx is %d\n", pkt.get(), hash, RETAIdx, rxQueueIdx);
            return rxQueueIdx;
        } else {
            DPRINTF(EthernetDpdk, "At doRSS: Length is 0\n");
            delete[] input;
            return 0;
        }
    } else {
        // Not an IP packet
        delete[] input;
        // do round-robin using prevRSSQueue value
        if (prevRSSQueue < numQueues - 1) {
            prevRSSQueue++;
        } else {
            prevRSSQueue = 0;
        }
        DPRINTF(EthernetDpdk, "At doRSS: Packet(%p) is not an IP packet, using round-robin, prevRSSQueue is %d\n", pkt.get(), prevRSSQueue);

        // Check target queue is empty. If not, find the next empty queue
        if (rxPacketArray[prevRSSQueue] != nullptr) {
            for (int i = 0; i < numQueues; i++) {
                if (rxPacketArray[i] == nullptr) {
                    // Find the empty queue
                    // set prevRSSQueue to the empty queue
                    prevRSSQueue = i;
                    DPRINTF(EthernetDpdk, "At doRSS: Packet(%p) find new empty prevRSSQueue is %d\n", pkt.get(), prevRSSQueue);
                    break;
                }
            }
        }

        return prevRSSQueue;
    }
}

int 
IGbE::getQueueIDFromUDP(EthPacketPtr pkt)
{
    // Get UDP header & use UDP header's dst port to decide queue id
    if (!pkt) {
        DPRINTF(EthernetDpdk, "getQueueIDFromUDP: Packet is null\n");
        return -1;
    } else {
        constexpr int etherHdrLen = sizeof(rte_ether_hdr);
        constexpr int ipHdrLen = sizeof(rte_ipv4_hdr);
        constexpr int udpHdrLen = sizeof(rte_udp_hdr);

        if (pkt->length < (etherHdrLen + ipHdrLen + udpHdrLen)) {
            DPRINTF(EthernetDpdk, "getQueueIDFromUDP: Packet length is too short: %d\n", pkt->length);
            return -1; // Packet is too short to contain UDP header
        }

        uint8_t *base = pkt->data;
        // Get the UDP header
        rte_udp_hdr *udpHdr = reinterpret_cast<rte_udp_hdr *>(base + etherHdrLen + ipHdrLen);
        if (!udpHdr) {
            DPRINTF(EthernetDpdk, "getQueueIDFromUDP: UDP header is null\n");
            return -1; // No UDP header found
        }
        // Get the destination port from the UDP header
        uint16_t dstPort = ntohs(udpHdr->dst_port);

        switch(dstPort) {
            case 1024: 
                return 0; // Queue 0 for port 1024
            case 1025: return 1; // Queue 1 for port 1025
            case 1026: return 2; // Queue 2 for port 1026
            case 1027: return 3; // Queue 3 for port 1027
            default:
                printf("getQueueIDFromUDP: Unknown UDP port %d, using queue 0\n", dstPort);
                return 0;
        }
    }
}

//
// SmartNIC: intercept MICA GET requests at the NIC and respond directly
// Works for both RING and M2FUNC+DTA modes (rxFifotoRxDesc is called in both)
//

bool
IGbE::trySmartNICIntercept(EthPacketPtr pkt)
{
    using namespace igbreg;

    // Minimum MICA batch packet: Eth(14) + IP(20) + UDP(8) + batch_hdr(6) + 1 request(24) = 72
    constexpr unsigned minMicaLen = sizeof(rte_ether_hdr) + sizeof(rte_ipv4_hdr) +
                                    sizeof(rte_udp_hdr) + 6 + sizeof(mehcached_request);
    if (pkt->length < minMicaLen) {
        DPRINTF(EthernetSmartNIC, "SmartNIC: Packet too short (%d < %d), bypassing\n",
                pkt->length, minMicaLen);
        return false;
    }

    uint8_t *base = pkt->data;
    constexpr unsigned headerOffset = sizeof(rte_ether_hdr) + sizeof(rte_ipv4_hdr) +
                                      sizeof(rte_udp_hdr);
    constexpr unsigned requestsOffset = headerOffset + 6; // batch_hdr: num_req(1) + reserved(1) + opaque(4)

    // Parse MICA batch header
    uint8_t numRequests = base[headerOffset]; // offset 42
    if (numRequests == 0) {
        return false;
    }

    // Check first request's operation (BATCH_SZ=1 in current MICA config)
    mehcached_request *req = reinterpret_cast<mehcached_request *>(base + requestsOffset);

    if (req->operation == MEHCACHED_GET) {
        // Deterministic hit/miss based on key_hash (same key → always same result)
        // key_hash is CityHash (uniform distribution), so key_hash % 100 is uniform over [0,99]
        bool isHit = (req->key_hash % 100) < smartNICHitPercent;

        if (isHit) {
            // HIT: construct response and queue for sending
            etherDeviceStats.smartNICHits++;
            DPRINTF(EthernetSmartNIC, "SmartNIC: GET HIT (keyHash=0x%lx, hash%%100=%lu < %u), "
                    "numReqs=%d\n",
                    req->key_hash, req->key_hash % 100, smartNICHitPercent, numRequests);

            EthPacketPtr responsePkt = constructSmartNICResponse(pkt);
            if (responsePkt) {
                // Throughput model: completionTime = max(arrival+latency, prevCompletion+interval)
                Tick completionTick = curTick() + smartNICLatency;
                if (smartNICResponseInterval > 0) {
                    completionTick = std::max(completionTick,
                                              smartNICNextFreeTime + smartNICResponseInterval);
                    smartNICNextFreeTime = completionTick;
                }
                smartNICProcessingQueue.push({responsePkt, completionTick});
                DPRINTF(EthernetSmartNIC, "SmartNIC: queued response, completionTick=%lu "
                        "(cur=%lu, lat=%lu, interval=%lu, nextFree=%lu)\n",
                        completionTick, curTick(), smartNICLatency,
                        smartNICResponseInterval, smartNICNextFreeTime);
                if (!smartNICResponseEvent.scheduled()) {
                    schedule(smartNICResponseEvent, completionTick);
                }
            }
            return true; // Packet intercepted -- caller should pop from rxFifo
        } else {
            // MISS: let host handle this request
            etherDeviceStats.smartNICMisses++;
            DPRINTF(EthernetSmartNIC, "SmartNIC: GET MISS (keyHash=0x%lx, hash%%100=%lu >= %u)\n",
                    req->key_hash, req->key_hash % 100, smartNICHitPercent);
            return false;
        }
    } else {
        // Non-GET (SET, NOOP, etc.) -- always pass to host
        etherDeviceStats.smartNICBypasses++;
        DPRINTF(EthernetSmartNIC, "SmartNIC: Non-GET op=%d, bypassing to host\n",
                req->operation);
        return false;
    }
}

EthPacketPtr
IGbE::constructSmartNICResponse(EthPacketPtr pkt)
{
    using namespace igbreg;

    uint8_t *base = pkt->data;
    constexpr unsigned ethHdrLen = sizeof(rte_ether_hdr);
    constexpr unsigned ipHdrLen = sizeof(rte_ipv4_hdr);
    constexpr unsigned udpHdrLen = sizeof(rte_udp_hdr);
    constexpr unsigned headerOffset = ethHdrLen + ipHdrLen + udpHdrLen;
    constexpr unsigned requestsOffset = headerOffset + 6; // offset 48

    uint8_t numRequests = base[headerOffset];

    // Response layout: header(42) + batch_hdr(6) + requests(24*N) + values(ROUNDUP8(valLen)*N)
    constexpr unsigned valLen = SMARTNIC_DEFAULT_VAL_LEN; // 8
    constexpr unsigned roundedValLen = 8; // MEHCACHED_ROUNDUP8(8) = 8
    unsigned responseLen = headerOffset + 6 +
                           sizeof(mehcached_request) * numRequests +
                           roundedValLen * numRequests;

    // Allocate new packet for response
    EthPacketPtr resp = std::make_shared<EthPacketData>(responseLen);
    resp->length = responseLen;
    resp->simLength = responseLen;

    // Copy original headers + batch header + request headers as base
    unsigned copyLen = std::min((unsigned)pkt->length, responseLen);
    memcpy(resp->data, pkt->data, copyLen);
    if (responseLen > copyLen) {
        memset(resp->data + copyLen, 0, responseLen - copyLen);
    }

    // --- Swap headers (mirrors mehcached_remote_send_response in netbench_server.c) ---

    // Swap MAC addresses
    rte_ether_hdr *ethHdr = reinterpret_cast<rte_ether_hdr *>(resp->data);
    rte_ether_addr tmpMac = ethHdr->d_addr;
    ethHdr->d_addr = ethHdr->s_addr;
    ethHdr->s_addr = tmpMac;

    // Swap IP addresses
    rte_ipv4_hdr *ipHdr = reinterpret_cast<rte_ipv4_hdr *>(resp->data + ethHdrLen);
    uint32_t tmpIp = ipHdr->src_addr;
    ipHdr->src_addr = ipHdr->dst_addr;
    ipHdr->dst_addr = tmpIp;
    ipHdr->time_to_live = 64;

    // Update IP total_length
    uint16_t ipTotalLen = responseLen - ethHdrLen;
    ipHdr->total_length = htons(ipTotalLen);

    // Swap UDP ports
    rte_udp_hdr *udpHdr = reinterpret_cast<rte_udp_hdr *>(resp->data + ethHdrLen + ipHdrLen);
    uint16_t tmpPort = udpHdr->src_port;
    udpHdr->src_port = udpHdr->dst_port;
    udpHdr->dst_port = tmpPort;

    // Update UDP length
    uint16_t udpLen = responseLen - ethHdrLen - ipHdrLen;
    udpHdr->dgram_len = htons(udpLen);

    // --- Fill response data for each GET request ---
    for (uint8_t i = 0; i < numRequests; i++) {
        mehcached_request *req = reinterpret_cast<mehcached_request *>(
            resp->data + requestsOffset + sizeof(mehcached_request) * i);
        req->result = MEHCACHED_OK;
        req->kv_length_vec = MEHCACHED_KV_LENGTH_VEC(0, valLen); // key_len=0, val_len=8
    }

    // Fill dummy value data after request array
    uint8_t *valueData = resp->data + requestsOffset +
                         sizeof(mehcached_request) * numRequests;
    for (uint8_t i = 0; i < numRequests; i++) {
        uint64_t dummyVal = 0xDEADBEEFDEADBEEFULL;
        memcpy(valueData + roundedValLen * i, &dummyVal, sizeof(dummyVal));
    }

    // Preserve timing metadata from original packet
    resp->rxMadeTick = pkt->rxMadeTick;
    resp->rxPortTick = pkt->rxPortTick;

    DPRINTF(EthernetSmartNIC, "SmartNIC: Constructed response (len=%d) for %d requests\n",
            responseLen, numRequests);

    return resp;
}

void
IGbE::smartNICResponseReady()
{
    // Drain completed items from processingQueue into send-ready pendingResponses.
    while (!smartNICProcessingQueue.empty() &&
           smartNICProcessingQueue.front().second <= curTick()) {
        smartNICPendingResponses.push(smartNICProcessingQueue.front().first);
        smartNICProcessingQueue.pop();
    }

    // If more items are still processing, reschedule for the next one's completion time.
    if (!smartNICProcessingQueue.empty()) {
        Tick nextTick = smartNICProcessingQueue.front().second;
        if (!smartNICResponseEvent.scheduled()) {
            schedule(smartNICResponseEvent, nextTick);
        }
    }

    // If any responses are now send-ready, let tick() pick them up via round-robin.
    if (!smartNICPendingResponses.empty()) {
        smartNICTxReady = true;
        DPRINTF(EthernetSmartNIC, "SmartNIC: %lu responses now ready to send "
                "(%lu still processing)\n",
                smartNICPendingResponses.size(), smartNICProcessingQueue.size());
        if (!tickEvent.scheduled() && !inTick) {
            schedule(tickEvent, clockEdge(Cycles(1)));
        }
    }
}

void
IGbE::rxFifotoRxDesc() {
    // check if rxFifo has any packet
    // decide the queueID based on the packet (apply RSS if enabled)
    // push the packet to the rxPacketArray[queueID] if it is null 

    if (rxFifo.empty()) {
        DPRINTF(EthernetDpdk, "RXF: rxFifo is empty\n");
        return;
    }

    EthPacketPtr pkt = rxFifo.front();

    if (useUDPDstPortAsQueueID) {
        // SmartNIC: intercept MICA GET requests before queue routing.
        // This works for both RING and M2FUNC+DTA modes since rxFifotoRxDesc()
        // is called unconditionally in tick() for all communication types.
        //
        // IMPORTANT: Only evaluate each packet ONCE for hit/miss.
        // A MISS packet may stay in rxFifo if rxPacketArray[queueID] is full.
        // Without this guard, the same MISS packet would be re-counted every tick.
        if (smartNICEnable && pkt != smartNICLastEvaluatedPkt) {
            if (trySmartNICIntercept(pkt)) {
                // HIT: SmartNIC handled this packet -- pop and skip host path
                rxFifo.pop();
                smartNICLastEvaluatedPkt = nullptr;
                DPRINTF(EthernetSmartNIC, "SmartNIC: intercepted packet(%p), popped from rxFifo\n",
                        pkt.get());
                return;
            }
            // MISS: remember we evaluated this packet so we don't re-count
            smartNICLastEvaluatedPkt = pkt;
        }

        // Normal path: Use UDP destination port to decide queue ID
        int queueID = getQueueIDFromUDP(pkt);
        assert(queueID < numQueues);
        assert(queueID >= 0);
        if (rxPacketArray[queueID] == nullptr) {
            rxPacketArray[queueID] = pkt;
            rxFifo.pop();
            smartNICLastEvaluatedPkt = nullptr;  // packet consumed, reset
            DPRINTF(EthernetDpdk, "RXF: Packet(%p) pushed to rxPacketArray[%d] using UDP dst port\n", pkt.get(), queueID);
        } else {
            DPRINTF(EthernetDpdk, "RXF: Packet(%p) pushed to rxPacketArray[%d] is not null using UDP dst port\n", pkt.get(), queueID);
        }
        return;
    }
    
    if (regs.mrqc.en() == MRQC_ENABLE_RSS_4Q) {
        // RSS enabled
        DPRINTF(EthernetDpdk, "RXF: RSS enabled\n");
        int queueID = doRSS(pkt);
        assert(queueID < numQueues);
        assert(queueID >= 0);
        if (rxPacketArray[queueID] == nullptr) {
            rxPacketArray[queueID] = pkt;
            rxFifo.pop();
            DPRINTF(EthernetDpdk, "RXF: Packet(%p) pushed to rxPacketArray[%d]\n", pkt.get(), queueID);
        } else {
            DPRINTF(EthernetDpdk, "RXF: Packet(%p) RSS result is %d, but rxPacketArray[%d] is not null\n", pkt.get(), queueID, queueID);

            for (int i = 0; i < numQueues; i++) {
                if (i != queueID && rxPacketArray[i] == nullptr) {
                    DPRINTF(EthernetDpdk, "RXF: Packet(%p) RSS result is %d, but rxPacketArray[%d] is not null", pkt.get(), queueID, i);
                    etherDeviceStats.rxFifoNotEmptyRSSBad++;
                    break;
                }
            }
        }
    } else {
        // RSS disabled
        DPRINTF(EthernetDpdk, "RXF: RSS disabled\n");
        if (rxPacketArray[0] == nullptr) {
            rxPacketArray[0] = pkt;
            rxFifo.pop();
            DPRINTF(EthernetDpdk, "RXF: Packet(%p) pushed to rxPacketArray[0]\n", pkt.get());
        } else {
            DPRINTF(EthernetDpdk, "RXF: Packet(%p) pushed to rxPacketArray[0] is not null\n", pkt.get());
        }
    }  
}

void
IGbE::txPackettoTxFifo() {
    if (numWireInterfaces > 1) {
        // Multi-wire NIC: pick a TX candidate independently for EACH wire,
        // scanning only that wire's queue subset (round-robin from its current
        // candidate). M2FUNC only.
        int qpw = queuesPerWire();
        for (int w = 0; w < numWireInterfaces; w++) {
            int base = w * qpw;
            for (int k = 0; k < qpw; k++) {
                int queueID = base + (candidateTxQueueVec[w] - base + k) % qpw;
                if (commType == CommunicationType::M2FUNC) {
                    if (txPacketArray[queueID] && txM2funcContextArray[queueID]->ethPktDone()) {
                        candidateTxQueueVec[w] = queueID;
                        break;
                    }
                } else {
                    panic("Multi-wire NIC supports only M2FUNC commType - txPackettoTxFifo\n");
                }
            }
        }
        return;
    }
    // If we have a packet available and it's length is not 0 (meaning it's not
    // a multidescriptor packet) just give the credit
    for (int i = 0; i < numQueues; i++) {
        int queueID = (candidateTxQueue + i) % numQueues;
        if (commType == CommunicationType::RING) {
            if (!enableblueFlame) {
                if (txDescCacheArray[queueID]->hasReadyEthPacket()) {
                    DPRINTF(EthernetSM, "TXF[%d]: packet can be placed in TX FIFO, so get the credit!\n", queueID);
                    DPRINTF(EthernetDpdk, "TXF[%d]: packet can be placed in TX FIFO, so get the credit!\n", queueID);

                    candidateTxQueue = queueID;
                    //just select the queue, not push the packet to the fifo here
                    return;
                }
            } else {
                if (txDescCacheArray[queueID]->blueFlameTxPacketDone()) {
                    DPRINTF(EthernetSM, "TXF[%d]: packet can be placed in TX FIFO, so get the credit!\n", queueID);
                    DPRINTF(EthernetDpdk, "TXF[%d]: packet can be placed in TX FIFO, so get the credit!\n", queueID);

                    candidateTxQueue = queueID;
                    //just select the queue, not push the packet to the fifo here
                    return;
                }
            }
        } else if (commType == CommunicationType::M2FUNC) {
            if (txPacketArray[queueID] && txM2funcContextArray[queueID]->ethPktDone()) {
                DPRINTF(EthernetDpdk, "TXF[%d]: packet can be placed in TX FIFO, so get the credit!\n", queueID);

                candidateTxQueue = queueID;
                //just select the queue, not push the packet to the fifo here
                return;
            }
        } else {
            panic("Communication type not supported - txPackettoTxFifo\n");
        }
    }
}

char currState = 'A', nextState;
void
IGbE::updateDropFSM(int rxFifoFull, int rxRingFull, int txRingFull, int txFifoFull)
{
    // State Encoding: rxFifoFull,rxRingFull,txRingFull
    // 000 -> "A" || 001 -> "B" || 010 -> "C" || 011 = "D"
    // 100 -> "E" || 101 -> "F" || 110 -> "G" || 111 = "H"
    
    switch(currState) {
        case 'A':
            if(!rxFifoFull && !rxRingFull && txRingFull) {
                nextState = 'B';
            }
            else if(!rxFifoFull && rxRingFull && !txRingFull){
                nextState = 'C';
            }
            else if(rxFifoFull && !rxRingFull && !txRingFull){
                nextState = 'E';
                etherDeviceStats.dmaDrops++;
            }
            else if(rxFifoFull && !rxRingFull && txRingFull){
                nextState = 'F';
                etherDeviceStats.dmaDrops++;
            }
            else if(rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'G';
                etherDeviceStats.coreDrops++;
            }
            else if(!rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'D';
            }
            else if(rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'H';
                etherDeviceStats.txDrops++;
            }
            else
                nextState = 'A';
            break;
        case 'B':
            if(!rxFifoFull && !rxRingFull && !txRingFull)
                nextState = 'A';
            else if(!rxFifoFull && rxRingFull && !txRingFull){
                nextState = 'C';
            }
            else if(rxFifoFull && !rxRingFull && !txRingFull){
                nextState = 'E';
                etherDeviceStats.dmaDrops++; //confirm-done
            }
            else if(rxFifoFull && !rxRingFull && txRingFull){
                nextState = 'F';
                etherDeviceStats.dmaDrops++; //confirm-done
            }
            else if(rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'G';
                etherDeviceStats.coreDrops++;
            }
            else if(!rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'D';
            }
            else if(rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'H';
                etherDeviceStats.txDrops++; //initially txDrops
            }
            else {
                nextState = 'B';
            }
            break;
        case 'C':
            if(!rxFifoFull && !rxRingFull && !txRingFull)
                nextState = 'A';
            else if(!rxFifoFull && !rxRingFull && txRingFull) {
                nextState = 'B';
            }
            else if(rxFifoFull && !rxRingFull && !txRingFull){
                nextState = 'E';
                etherDeviceStats.coreDrops++;
            }
            else if(rxFifoFull && !rxRingFull && txRingFull){
                nextState = 'F';
                etherDeviceStats.coreDrops++;
            }
            else if(rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'G';
                etherDeviceStats.coreDrops++;
            }
            else if(!rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'D';
            }
            else if(rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'H';
                etherDeviceStats.coreDrops++;
            }   
            else {
                nextState = 'C';
            }
            break;
        case 'D':
            if(!rxFifoFull && !rxRingFull && !txRingFull)
                nextState = 'A';
            else if(!rxFifoFull && !rxRingFull && txRingFull) {
                nextState = 'B';
            }
            else if(rxFifoFull && !rxRingFull && !txRingFull){
                nextState = 'E';
                etherDeviceStats.coreDrops++; //confirm-done (initially txDrops)
            }
            else if(rxFifoFull && !rxRingFull && txRingFull){
                nextState = 'F';
                etherDeviceStats.coreDrops++; //confirm-done (initially txDrops)
            }
            else if(rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'G';
                etherDeviceStats.coreDrops++; //confirm-done (initially txDrops)
            }
            else if(!rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'C';
            }
            else if(rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'H';
                etherDeviceStats.txDrops++;
            }   
            else {
                nextState = 'D';
            }
            break;
        case 'E':
            if(!rxFifoFull && !rxRingFull && !txRingFull)
                nextState = 'A';
            else if(!rxFifoFull && !rxRingFull && txRingFull) {
                nextState = 'B';
            }
            else if(!rxFifoFull && rxRingFull && txRingFull){
                nextState = 'D';
            }
            else if(rxFifoFull && !rxRingFull && txRingFull){
                nextState = 'F';
                etherDeviceStats.dmaDrops++;
            }
            else if(rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'G';
                etherDeviceStats.coreDrops++;
            }
            else if(!rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'C';
            }
            else if(rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'H';
                etherDeviceStats.txDrops++; //confirm-done (initially txDrops)
            }   
            else{
                nextState = 'E';
                etherDeviceStats.dmaDrops++;
            }  
            break;
        case 'F':
            if(!rxFifoFull && !rxRingFull && !txRingFull)
                nextState = 'A';
            else if(!rxFifoFull && !rxRingFull && txRingFull) {
                nextState = 'B';
            }
            else if(!rxFifoFull && rxRingFull && txRingFull){
                nextState = 'D';
            }
            else if(rxFifoFull && !rxRingFull && !txRingFull){
                nextState = 'E';
                etherDeviceStats.dmaDrops++;
            }
            else if(rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'G';
                etherDeviceStats.coreDrops++;
            }
            else if(!rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'C';
            }
            else if(rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'H';
                etherDeviceStats.txDrops++; //confirm-done (initially txDrops)
            }   
            else{
                nextState = 'F';
                etherDeviceStats.dmaDrops++;
            }  
            break;
        case 'G':
            if(!rxFifoFull && !rxRingFull && !txRingFull)
                nextState = 'A';
            else if(!rxFifoFull && !rxRingFull && txRingFull) {
                nextState = 'B';
            }
            else if(!rxFifoFull && rxRingFull && txRingFull){
                nextState = 'D';
            }
            else if(rxFifoFull && !rxRingFull && !txRingFull){
                nextState = 'E';
                etherDeviceStats.dmaDrops++; //confirm-done (initially dmaDrops++)
            }
            else if(rxFifoFull && !rxRingFull && txRingFull) {
                nextState = 'F';
                etherDeviceStats.dmaDrops++; //confirm-done (initially dmaDrops++)
            }
            else if(!rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'C';
            }
            else if(rxFifoFull && rxRingFull && txRingFull) {
                nextState = 'H';
                etherDeviceStats.txDrops++;
            }   
            else{
                nextState = 'G';
                etherDeviceStats.coreDrops++;
            }  
            break;
        case 'H':
            if(!rxFifoFull && !rxRingFull && !txRingFull)
                nextState = 'A';
            else if(!rxFifoFull && !rxRingFull && txRingFull) {
                nextState = 'B';
            }
            else if(!rxFifoFull && rxRingFull && txRingFull){
                nextState = 'D';
            }
            else if(rxFifoFull && !rxRingFull && !txRingFull){
                nextState = 'E';
                etherDeviceStats.dmaDrops++;
            }
            else if(rxFifoFull && !rxRingFull && txRingFull) {
                nextState = 'F';
                etherDeviceStats.dmaDrops++; //confirm-done (initially dmaDrops)
            }
            else if(!rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'C';
            }
            else if(rxFifoFull && rxRingFull && !txRingFull) {
                nextState = 'G';
                etherDeviceStats.coreDrops++; //confirm-done
            }   
            else{
                nextState = 'H';
                etherDeviceStats.txDrops++;
            }  
            break;
    }
    currState = nextState;
}

char currStateM2func = 'A', nextStateM2func;
void
IGbE::updateDropFSMM2func(int rxFifoFull, int pcieBusy, int txRingFull)
{
    // State Encoding: rxFifoFull,pcieBusy,txRingFull
    // 000 -> "A" || 001 -> "B" || 010 -> "C" || 011 = "D"
    // 100 -> "E" || 101 -> "F" || 110 -> "G" || 111 = "H"
    // rxFifoFull==1 && pcieBusy==1 -> DMA Drop (PCIe Drop)
    // rxFifoFull==1 && pcieBusy==0 -> Core Drop (Core Drop). (Because pcie is not busy, but rxFifo is full)
    // rxFifoFull==0 && pcieBusy==1 -> potential DMA Drop (PCIe Drop)

    switch(currStateM2func) {
        case 'A': {
           if (!rxFifoFull && !pcieBusy && txRingFull) { // 001
            nextStateM2func = 'B';
           }
           else if (!rxFifoFull && pcieBusy && !txRingFull) { //010
            // Potential DMA Drop
            nextStateM2func = 'C';
           }
           else if (!rxFifoFull && pcieBusy && txRingFull) { //011
            // Potential DMA Drop
            nextStateM2func = 'D';           
           } else if (rxFifoFull && !pcieBusy && !txRingFull) { //100
            // Core Drop
            nextStateM2func = 'E';
            etherDeviceStats.coreDrops++; 
           } else if (rxFifoFull && !pcieBusy && txRingFull) { //101
            // Core Drop
            nextStateM2func = 'F';
            etherDeviceStats.coreDrops++; 
           } else if (rxFifoFull && pcieBusy && !txRingFull) { //110
            // DMA Drop
            nextStateM2func = 'G';
            etherDeviceStats.dmaDrops++; 
           } else if (rxFifoFull && pcieBusy && txRingFull) { //111
            // TX Drop
            nextStateM2func = 'H';
            etherDeviceStats.txDrops++; 
           } else {
            nextStateM2func = 'A';
           }
           break; 
        }
        case 'B': {
            if (!rxFifoFull && !pcieBusy && !txRingFull) { // 000
               nextStateM2func = 'A';
            } else if (!rxFifoFull && pcieBusy && !txRingFull) { // 010
                nextStateM2func = 'C';
            } else if (!rxFifoFull && pcieBusy && txRingFull) { // 011
                nextStateM2func = 'D';
            } else if (rxFifoFull && !pcieBusy && !txRingFull) { // 100
                nextStateM2func = 'E';
                etherDeviceStats.coreDrops++;
            } else if (rxFifoFull && !pcieBusy && txRingFull) { // 101
                nextStateM2func = 'F';
                etherDeviceStats.coreDrops++;
            } else if (rxFifoFull && pcieBusy && !txRingFull) { // 110
                nextStateM2func = 'G';
                etherDeviceStats.dmaDrops++;
            } else if (rxFifoFull && pcieBusy && txRingFull) { // 111
                nextStateM2func = 'H';
                etherDeviceStats.txDrops++;
            } else {
                nextStateM2func = 'B';
            }
            break;
        }
        case 'C': { //potential DMA Drop
            if (!rxFifoFull && !pcieBusy && !txRingFull) { // 000
                nextStateM2func = 'A';
            } else if (!rxFifoFull && !pcieBusy && txRingFull) { // 001
                nextStateM2func = 'B';
            } else if (!rxFifoFull && pcieBusy && txRingFull) { // 011
                nextStateM2func = 'D';
            } else if (rxFifoFull && !pcieBusy && !txRingFull) { // 100
                // As current state is C, it is potential DMA Drop
                nextStateM2func = 'E';
                etherDeviceStats.dmaDrops++;
            } else if (rxFifoFull && !pcieBusy && txRingFull) { // 101
                // As current state is C, it is potential DMA Drop
                nextStateM2func = 'F';
                etherDeviceStats.dmaDrops++;
            } else if (rxFifoFull && pcieBusy && !txRingFull) { // 110
                nextStateM2func = 'G';
                etherDeviceStats.dmaDrops++;
            } else if (rxFifoFull && pcieBusy && txRingFull) { // 111
                nextStateM2func = 'H';
                etherDeviceStats.dmaDrops++;
            } else {
                nextStateM2func = 'C';
            }
            break;
        }
        case 'D': { //potential DMA Drop
            if (!rxFifoFull && !pcieBusy && !txRingFull) { // 000
                nextStateM2func = 'A';
            } else if (!rxFifoFull && !pcieBusy && txRingFull) { //001
                nextStateM2func = 'B';
            } else if (!rxFifoFull && pcieBusy && !txRingFull) { //010
                nextStateM2func = 'C';
            } else if (rxFifoFull && !pcieBusy && !txRingFull) { // 100
                // As current state is D, it is potential DMA Drop
                nextStateM2func = 'E';
                etherDeviceStats.dmaDrops++;
            } else if (rxFifoFull && !pcieBusy && txRingFull) { // 101
                // As current state is D, it is potential DMA Drop
                nextStateM2func = 'F';
                etherDeviceStats.dmaDrops++;
            } else if (rxFifoFull && pcieBusy && !txRingFull) { // 110
                nextStateM2func = 'G';
                etherDeviceStats.dmaDrops++;
            } else if (rxFifoFull && pcieBusy && txRingFull) { // 111
                nextStateM2func = 'H';
                etherDeviceStats.txDrops++;
            } else {
                nextStateM2func = 'D';
            }
            break;
        }
        case 'E': {
            if (!rxFifoFull && !pcieBusy && !txRingFull) { // 000
                nextStateM2func = 'A';
            } else if (!rxFifoFull && !pcieBusy && txRingFull) { //001
                nextStateM2func = 'B';
            } else if (!rxFifoFull && pcieBusy && !txRingFull) { // 010
                nextStateM2func = 'C';
            } else if (!rxFifoFull && pcieBusy && txRingFull) { // 011
                nextStateM2func = 'D';
            } else if (rxFifoFull && !pcieBusy && txRingFull) { // 101
                nextStateM2func = 'F';
                etherDeviceStats.coreDrops++;
            } else if (rxFifoFull && pcieBusy && !txRingFull) { // 110
                nextStateM2func = 'G';
                etherDeviceStats.dmaDrops++;
            } else if (rxFifoFull && pcieBusy && txRingFull) { // 111
                nextStateM2func = 'H';
                etherDeviceStats.txDrops++;
            } else {
                nextStateM2func = 'E';
                etherDeviceStats.coreDrops++;
            }
            break;
        }
        case 'F': {
            if (!rxFifoFull && !pcieBusy && !txRingFull) { // 000
                nextStateM2func = 'A';
            } else if (!rxFifoFull && !pcieBusy && txRingFull) { //001
                nextStateM2func = 'B';
            } else if (!rxFifoFull && pcieBusy && !txRingFull) { // 010
                nextStateM2func = 'C';
            } else if (!rxFifoFull && pcieBusy && txRingFull) { // 011
                nextStateM2func = 'D';
            } else if (rxFifoFull && !pcieBusy && !txRingFull) { // 100
                nextStateM2func = 'E';
                etherDeviceStats.coreDrops++;
            } else if (rxFifoFull && pcieBusy && !txRingFull) { // 110
                nextStateM2func = 'G';
                etherDeviceStats.dmaDrops++;
            } else if (rxFifoFull && pcieBusy && txRingFull) { // 111
                nextStateM2func = 'H';
                etherDeviceStats.txDrops++;
            } else { //101
                nextStateM2func = 'F';
                etherDeviceStats.coreDrops++;
            }
            break;
        }
        case 'G': {
            if (!rxFifoFull && !pcieBusy && !txRingFull) { // 000
               nextStateM2func = 'A';
            } else if (!rxFifoFull && !pcieBusy && txRingFull) { //001
                nextStateM2func = 'B';
            } else if (!rxFifoFull && pcieBusy && !txRingFull) { // 010
                nextStateM2func = 'C';
            } else if (!rxFifoFull && pcieBusy && txRingFull) { // 011
                nextStateM2func = 'D';
            } else if (rxFifoFull && !pcieBusy && !txRingFull) { // 100
                nextStateM2func = 'E';
                etherDeviceStats.coreDrops++;
            } else if (rxFifoFull && !pcieBusy && txRingFull) { // 101
                nextStateM2func = 'F';
                etherDeviceStats.coreDrops++;
            } else if (rxFifoFull && pcieBusy && txRingFull) { // 111
                nextStateM2func = 'H';
                etherDeviceStats.txDrops++;
            } else {
                nextStateM2func = 'G';
                etherDeviceStats.dmaDrops++;
            }
            break;
        }
        case 'H': {
            if (!rxFifoFull && !pcieBusy && !txRingFull) { // 000
                nextStateM2func = 'A';
            } else if (!rxFifoFull && !pcieBusy && txRingFull) { //001
                nextStateM2func = 'B';
            } else if (!rxFifoFull && pcieBusy && !txRingFull) { // 010
                nextStateM2func = 'C';
            } else if (!rxFifoFull && pcieBusy && txRingFull) { // 011
                nextStateM2func = 'D';
            } else if (rxFifoFull && !pcieBusy && !txRingFull) { // 100
                // Core Drop
                nextStateM2func = 'E';
                etherDeviceStats.coreDrops++;
            } else if (rxFifoFull && !pcieBusy && txRingFull) { // 101
                // Core Drop
                nextStateM2func = 'F';
                etherDeviceStats.coreDrops++;
            } else if (rxFifoFull && pcieBusy && !txRingFull) { // 110
                nextStateM2func = 'G';
                etherDeviceStats.dmaDrops++;
            } else {
                nextStateM2func = 'H';
                etherDeviceStats.txDrops++;
            }
            break;
        }
    }
    currStateM2func = nextStateM2func;
}

bool
IGbE::ethRxPkt(EthPacketPtr pkt, int ifIdx)
{
    // Multi-wire NIC: tag the frame with its ingress wire so doRSS clamps the RX
    // queue to that wire's subset (strict ingress affinity).
    if (numWireInterfaces > 1)
        pkt->rxWireIdx = ifIdx;

    if (etherDeviceStats.rxBytes.value() == 0) {
        printf("IGbE::ethRxPkt:: Received first packet. startLoadGen: %d. -> Change to startLoadGen, globalLoadGeneratorStarted as true\n", startLoadGen);
        startLoadGen = true;
        gem5::globalLoadGeneratorStarted = true;
    }
    etherDeviceStats.rxBytes += pkt->length;
    etherDeviceStats.rxPackets++;
    
    updateRxPacketReceiveStat(curTick());

    DPRINTF(Ethernet, "RxFIFO: Receiving packet from wire\n");
    DPRINTF(EthernetDpdk, "RxFIFO: Receiving packet from wire\n");

    if (pkt->rxPortTick == 0) {
        pkt->rxPortTick = curTick();
    }

    if (!regs.rctl.en()) {
        etherDeviceStats.rxdisabledDrops++;
        DPRINTF(Ethernet, "RxFIFO: RX not enabled, dropping\n");
        DPRINTF(EthernetDpdk, "RxFIFO: RX not enabled, dropping\n");
        return true;
    }

    // restart the state machines if they are stopped
    rxTick = true && drainState() != DrainState::Draining;
    if ((rxTick || txTick) && !tickEvent.scheduled()) {
        DPRINTF(EthernetSM,
                "RXS: received packet into fifo, starting ticking\n");
        DPRINTF(EthernetDpdk,
                "RXS: received packet into fifo, starting ticking\n");
        restartClock();
    }
    
    // check rxDescCacheArray and txDescCacheArray
    int rxRingFull = 0;
    int txRingFull = 0;
    if (commType == CommunicationType::RING) {
        bool rxDescCacheFull = true;
        bool txDescCacheFull = true;
        for (int i = 0; i < numQueues; i++) {
            if (rxDescCacheArray[i]->descLeft() > 0) {
                rxDescCacheFull = false;
            }
            if (txDescCacheArray[i]->packetWaitingGlobal() || txDescCacheArray[i]->descLeft() < 1024) {
                txDescCacheFull = false;
            }
        }
        if (rxDescCacheFull) {
            rxRingFull = 1; // Have to check - Maybe, we can only check target RX queue (results of RSS)
        }
        if (txDescCacheFull) {
            txRingFull = 1;
        }
    }

    // Set PCIe busy 
    int pcieBusy = 0;
    if (commType == CommunicationType::M2FUNC) {
        double pcieUtil = getPCIeUtilization();
        if (pcieUtil > 0.8) {
            DPRINTF(EthernetDpdk, "ethRXPkt: PCIe is busy. pcieUtil: %f\n", pcieUtil);
            pcieBusy = 1;
        } else {
            DPRINTF(EthernetDpdk, "ethRXPkt: PCIe is not busy. pcieUtil: %f\n", pcieUtil);
        }
    }

    // Set rxFifoFull and txFifoFull
    int rxFifoFull = 0;
    int txFifoFull = 0;
    if (!rxFifo.push(pkt)) {
        rxFifoFull = 1;
        etherDeviceStats.rxFifoFullCount++;
        if (commType == CommunicationType::RING) {
            updateDropFSM(rxFifoFull, rxRingFull, txRingFull, txFifoFull);
        } else if (commType == CommunicationType::M2FUNC) {
            //M2FUNC, now don't care txRingFull. It will always 0
            updateDropFSMM2func(rxFifoFull, pcieBusy, 0);
        } else {
            panic("Communication type not supported - ethRxPkt\n");
        }
        DPRINTF(Ethernet, "RxFIFO: Packet won't fit in fifo... dropped\n");
        DPRINTF(EthernetDpdk, "RxFIFO: Packet won't fit in fifo... dropped\n");
        postInterrupt(IT_RXO, true);
        return false;
    }

    if (commType == CommunicationType::RING) {
        updateDropFSM(rxFifoFull, rxRingFull, txRingFull, txFifoFull);
    } else if (commType == CommunicationType::M2FUNC) {
        //M2FUNC, now don't care txRingFull. It will always 0
        updateDropFSMM2func(rxFifoFull, pcieBusy, 0);
    } else {
        panic("Communication type not supported - ethRxPkt\n");
    }

    if (pkt->rxFifoTick == 0) {
        pkt->rxFifoTick = curTick();
    }

    return true;
}

double 
IGbE::getPCIeUtilization()
{
    PortID reqID = 18; 
    PortID respID = 2;
    double pcieReqUtil = getPCIeReqLayerUtil(reqID);
    double pcieRespUtil = getPCIeRespLayerUtil(respID);
    double pcieUtil = (pcieReqUtil + pcieRespUtil) / 2;

    return pcieUtil;
}


// void
bool
IGbE::rxStateMachine(int queueID)
{
    bool rxTickQueue = rxTick; //rxTickQueue is used to keep track of the rxTick status for the queueID
    if (!regs.rctl.en()) {
        rxTickQueue = false;
        DPRINTF(EthernetSM, "RXS[%d]: RX disabled, stopping ticking\n", queueID);
        DPRINTF(EthernetDpdk, "RXS[%d]: RX disabled, stopping ticking\n", queueID);
        return rxTickQueue;
    }
    // If the packet is done check for interrupts/descriptors/etc
    int readyDMAEngineIdx = rxDescCacheArray[queueID]->hasReadyEthPacket();
    if (readyDMAEngineIdx != -1) {
        
        rxDescCacheArray[queueID]->clearDoneEthPacket(readyDMAEngineIdx);

        DPRINTF(EthernetSM, "RXS[%d]: Packet completed DMA to memory\n", queueID);
        DPRINTF(EthernetDpdk, "RXS[%d][%d]: Packet completed DMA to memory\n", queueID, 
                readyDMAEngineIdx);
        int descLeft = rxDescCacheArray[queueID]->descLeft();
        DPRINTF(EthernetSM, "RXS[%d]: descLeft: %d rdmts: %d rdlen: %d\n", queueID,
                descLeft, regs.rctl.rdmts(), regs.rdlen_array[queueID]()); //regs.rdlen());
        DPRINTF(EthernetDpdk, "RXS[%d]: descLeft: %d rdmts: %d rdlen: %d\n", queueID,
                descLeft, regs.rctl.rdmts(), regs.rdlen_array[queueID]()); //regs.rdlen());

        // rdmts 2->1/8, 1->1/4, 0->1/2
        int descSize = 16;
        int numDescRX = (regs.rdlen_array[queueID]()) / descSize;
        int ratio = (1ULL << (regs.rctl.rdmts() + 1));
        if (descLeft * ratio <= numDescRX) {
            DPRINTF(EthernetSM, "RXS[%d]: Interrupting (RXDMT) "
                    "because of descriptors left descLeft: %d, ratio: %d, rdlen_array: %d, numDescRX: %d\n", queueID,
                    descLeft, ratio, regs.rdlen_array[queueID](), numDescRX);
            DPRINTF(EthernetDpdk, "RXS[%d]: Interrupting (RXDMT) "
                    "because of descriptors left\n", queueID);
            rxDescCacheArray[queueID]->writebackGlobal(0);
         }

        if (descLeft < 32)
        {
            DPRINTF(EthernetSM, "RXS[%d]: writebackGlobal(0) because descLeft < 32\n", queueID);
            DPRINTF(EthernetDpdk, "RXS[%d]: writebackGlobal(0) because descLeft < 32\n", queueID);
            rxDescCacheArray[queueID]->writebackGlobal(0);
        }

        if (rxFifo.empty()) {
            DPRINTF(EthernetSM, "RXS[%d]: writebackGlobal(0) because rxFifo is empty\n", queueID);
            DPRINTF(EthernetDpdk, "RXS[%d]: writebackGlobal(0) because rxFifo is empty\n", queueID);
            rxDescCacheArray[queueID]->writebackGlobal(0);
        }

        if (descLeft == 0) { 
            etherDeviceStats.rxRingBufferFull++; //TODO - jm : make this as array 
            DPRINTF(EthernetSM, "RXS[%d]: No descriptors left in ring, forcing"
                    " writeback and stopping ticking\n", queueID);
            DPRINTF(EthernetDpdk, "RXS[%d]: No descriptors left in ring, forcing"
                    " writeback and stopping ticking\n", queueID);
            rxDescCacheArray[queueID]->writebackGlobal(0);
            rxTickQueue = false;
        }

        // only support descriptor granulaties
        assert(regs.rxdctl_array[queueID].gran());
        unsigned ableWBSize = rxDescCacheArray[queueID]->descUsed();
        if (regs.rxdctl_array[queueID].wthresh() <= ableWBSize) {
            DPRINTF(EthernetSM,
                    "RXS[%d]: Writing back because WTHRESH (%d) <= descUsed (%d)\n", queueID, 
                    regs.rxdctl_array[queueID].wthresh(), ableWBSize);
            DPRINTF(EthernetDpdk,
                    "RXS[%d]: Writing back because WTHRESH (%d) <= descUsed (%d)\n", queueID,
                    regs.rxdctl_array[queueID].wthresh(), ableWBSize);
            
            if (regs.rxdctl_array[queueID].wthresh() < (cacheBlockSize()>>4))
                rxDescCacheArray[queueID]->writebackGlobal(regs.rxdctl_array[queueID].wthresh()-1);
            else
                rxDescCacheArray[queueID]->writebackGlobal((cacheBlockSize()-1)>>4);
           
        }

        if ((rxDescCacheArray[queueID]->descUnused() < regs.rxdctl_array[queueID].pthresh()) &&
            ((rxDescCacheArray[queueID]->descLeft() - rxDescCacheArray[queueID]->descUnused()) >
             regs.rxdctl_array[queueID].hthresh())) {
            DPRINTF(EthernetSM, "RXS[%d]: Fetching descriptors because "
                    "descUnused < PTHRESH\n", queueID);
            DPRINTF(EthernetDpdk, "RXS[%d]: Fetching descriptors because "
                    "descUnused < PTHRESH\n", queueID);
            rxDescCacheArray[queueID]->fetchDescriptorsGlobal();
        }
        
        if (rxDescCacheArray[queueID]->descUnused() == 0) {
            rxDescCacheArray[queueID]->fetchDescriptorsGlobal();
            etherDeviceStats.rxDescCacheFullCount++;
            DPRINTF(EthernetSM, "RXS[%d]: No descriptors available in cache, "
                    "fetching descriptors and stopping ticking\n", queueID);
            DPRINTF(EthernetDpdk, "RXS[%d]: No descriptors available in cache, "
                    "fetching descriptors and stopping ticking\n", queueID);
            rxTickQueue = false;
        }
        return rxTickQueue;
    }

    if (!rxDescCacheArray[queueID]->hasFreeDMAEngine()) {
        DPRINTF(EthernetSM,
                "RXS[%d]: stopping ticking until packet DMA completes. No free DMA engines\n", queueID);
        DPRINTF(EthernetDpdk,
                "RXS[%d]: stopping ticking until packet DMA completes. No free DMA engines\n", queueID);
        
        rxTickQueue = false;
        if (rxPacketArray[queueID] != nullptr) {
            if (rxPacketArray[queueID]->rxFifoNotEmptyDmaBusyChecked == false) {
                etherDeviceStats.rxFifoNotEmptyDmaBusy++;
                rxPacketArray[queueID]->rxFifoNotEmptyDmaBusyChecked = true;
            }
        }
        return rxTickQueue;
    }

    if (!rxDescCacheArray[queueID]->descUnused()) {
        rxDescCacheArray[queueID]->fetchDescriptorsGlobal();
        etherDeviceStats.rxDescCacheFullCount++;
        DPRINTF(EthernetSM, "RXS[%d]: No descriptors available in cache, "
                "stopping ticking\n", queueID);
        DPRINTF(EthernetDpdk, "RXS[%d]: No descriptors available in cache, "
                "stopping ticking\n", queueID);
        rxTickQueue = false;
        DPRINTF(EthernetSM, "RXS[%d]: No descriptors available, fetching\n", queueID);
        DPRINTF(EthernetDpdk, "RXS[%d]: No descriptors available, fetching\n", queueID);
        return rxTickQueue;
    }

    // Access rxPacketArray of each queueID
    EthPacketPtr pkt;
    pkt = rxPacketArray[queueID];

    if (pkt == nullptr) {
        DPRINTF(EthernetSM, "RXS[%d]: No packet available at rxPacketArray\n", queueID);
        DPRINTF(EthernetDpdk, "RXS[%d]: No packet available at rxPacketArray\n", queueID);
        rxTickQueue = false;
        return rxTickQueue;
    }

    bool success = rxDescCacheArray[queueID]->writePacketGlobal(pkt);
    if (success) {
        rxPacketArray[queueID] = nullptr;
        updateRxRingBufferDMAStartStat(curTick());
    }
    rxTickQueue = true; // Because new DMA engine can be started
    return rxTickQueue;
}

void
IGbE::txWire()
{
    if (numWireInterfaces > 1) {
        // Multi-wire NIC: drain each wire's TX FIFO onto its own EtherLink.
        // Each wire's link independently rate-limits (per-wire line rate), so
        // the two 800Gbps wires run concurrently rather than serializing.
        txFifoTick = false;
        for (int w = 0; w < numWireInterfaces; w++) {
            if (txFifoVec[w].empty())
                continue;
            if (etherIntVec[w]->sendPacket(txFifoVec[w].front())) {
                etherDeviceStats.txBytes += txFifoVec[w].front()->length;
                etherDeviceStats.txPackets++;
                // Warm-up drop-stats reset, identical to the single-wire path
                // (runs once when enough cores are alive).
                if (!useUDPDstPortAsQueueID && !allCoresAlive) {
                    bool ready = true;
                    int ready_core_count = 0;
                    for (int i = 0; i < numQueues; i++) {
                        if (txNumEthernetPacketSent[i] >= 64 * 100) {
                            ready_core_count++;
                        }
                    }
                    if (numQueues >= 4) {
                        ready = (ready_core_count >= 3);
                    } else {
                        ready = (ready_core_count == numQueues);
                    }
                    if (ready) {
                        allCoresAlive = true;
                        etherDeviceStats.dmaDrops = 0;
                        etherDeviceStats.coreDrops = 0;
                        etherDeviceStats.txDrops = 0;
                        etherDeviceStats.unknownDrops = 0;
                        etherDeviceStats.rxdisabledDrops = 0;
                        etherDeviceStats.rxFifoFullCount = 0;
                        etherDeviceStats.txFifoFullCount = 0;
                        etherDeviceStats.rxRingBufferFull = 0;
                        etherDeviceStats.txRingBufferFull = 0;
                        rxFifo.clear();
                    }
                }
                txFifoVec[w].pop();
            }
        }
        return;
    }

    txFifoTick = false;

    if (txFifo.empty())
        return;


    if (etherInt->sendPacket(txFifo.front())) {
        if (debug::EthernetSM) {
            IpPtr ip(txFifo.front());
            if (ip)
                DPRINTF(EthernetSM, "Transmitting Ip packet with Id=%d\n",
                        ip->id());
            else
                DPRINTF(EthernetSM, "Transmitting Non-Ip packet\n");
        }
        DPRINTF(EthernetSM,
                "TxFIFO: Successful transmit, bytes available in fifo: %d\n",
                txFifo.avail());
        DPRINTF(EthernetDpdk,
                "TxFIFO: Successful transmit, bytes available in fifo: %d\n",
                txFifo.avail());

        etherDeviceStats.txBytes += txFifo.front()->length;
        etherDeviceStats.txPackets++;

        // Check if the igbe->txNumEthernetPacketSent for each queue is all larger than 64 * 640. Then, update the drop stats
        // This is the point when all cores are started
        if (!useUDPDstPortAsQueueID) {
            if (!allCoresAlive) {
                bool ready = true;
                int ready_core_count = 0;
                for (int i = 0; i < numQueues; i++) {
                    if (txNumEthernetPacketSent[i] >= 64 * 100) {
                        ready_core_count++;
                    }
                }
                if (numQueues >= 4) {
                    if (ready_core_count >= 3) {
                        ready = true;
                    } else {
                        ready = false;
                    }
                } else {
                    // If all cores are ready, then update the drop stats
                    if (ready_core_count == numQueues) {
                        ready = true;
                    } else {
                        ready = false;
                    }
                }
                if (ready) {
                    allCoresAlive = true;
                    etherDeviceStats.dmaDrops = 0;
                    etherDeviceStats.coreDrops = 0;
                    etherDeviceStats.txDrops = 0;
                    etherDeviceStats.unknownDrops = 0;
                    etherDeviceStats.rxdisabledDrops = 0;
                    etherDeviceStats.rxFifoFullCount = 0;
                    etherDeviceStats.txFifoFullCount = 0;
                    etherDeviceStats.rxRingBufferFull = 0;
                    etherDeviceStats.txRingBufferFull = 0;
                    // Also, clear rxFifo
                    rxFifo.clear();
                }
            }
        }

        txFifo.pop();
    }
}

void
IGbE::tick()
{
    DPRINTF(EthernetSM, "IGbE: -------------- Cycle --------------\n");
    DPRINTF(EthernetDpdk, "IGbE: -------------- Cycle --------------\n");
    inTick = true;

    if (rxTick) {
        bool rxTickQueue = rxTick;
        for (int i = 0; i < numQueues; i++) {
            if (commType == CommunicationType::RING) {
                rxTickQueue |= rxStateMachine(i);
            } else if (commType == CommunicationType::M2FUNC) {
                rxTickQueue |= rxM2funcContextArray[i]->rxM2funcStateMachine();
            } else {
                panic("Communication type not supported - tick\n");
            }
        }
        // Move pkt from rxFifo to rxPacketArray
        rxFifotoRxDesc();

        rxTick = rxTickQueue;
    } else {
        if (commType == CommunicationType::RING) {
            for (int i = 0; i < numQueues; i++) {
                if (rxDmaPacketArray[i] && rxPacketArray[i] != nullptr) {
                    if (rxPacketArray[i]->rxFifoNotEmptyDmaBusyChecked == false) {
                        rxPacketArray[i]->rxFifoNotEmptyDmaBusyChecked = true;
                        etherDeviceStats.rxFifoNotEmptyDmaBusy++;
                    }
                }
            }
        }
    }

    if (txTick) {
        //Move pkt from txPacketArray to txFifo
        txPackettoTxFifo();
        bool txTickQueue = txTick;
        for (int i = 0; i < numQueues; i++) {
            if (commType == CommunicationType::RING) {
                if (!enableblueFlame) {
                    txTickQueue |= txStateMachine(i);
                } else {
                    txTickQueue |= txBlueFlameStateMachine(i);
                }
            } else if (commType == CommunicationType::M2FUNC) {
                txTickQueue |= txM2funcContextArray[i]->txM2funcStateMachine();
            } else {
                panic("Communication type not supported - tick\n");
            }
        }
        txTick = txTickQueue;
        if (numWireInterfaces > 1) {
            // Advance each wire's TX arbiter within its own queue subset.
            int qpw = queuesPerWire();
            for (int w = 0; w < numWireInterfaces; w++) {
                if (successTxQueueSendVec[w]) {
                    int base = w * qpw;
                    candidateTxQueueVec[w] = base + ((candidateTxQueueVec[w] - base + 1) % qpw);
                    successTxQueueSendVec[w] = false;
                }
            }
        } else if (successTxQueueSend) {
            // update the candidateTxQueue to the next queue (round-robin)
            candidateTxQueue = (candidateTxQueue + 1) % numQueues;
            successTxQueueSend = false;
        }
    }

    if (!smartNICEnable) {
        //
        // Original path: no smartNIC -- txWire only.
        //
        // If txWire returns and txFifoTick is still set, that means the data
        // we sent to the other end was already accepted and we can send
        // another frame right away. This is consistent with the previous
        // behavior which would send another frame if one was ready in
        // ethTxDone. This version avoids growing the stack with each frame
        // sent which can cause stack overflow.
        while (txFifoTick)
            txWire();

        if (rxTick || txTick || txFifoTick)
            schedule(tickEvent, curTick() + clockPeriod());
    } else {
        //
        // SmartNIC path: txWire and smartNIC share the single etherInt link.
        // Round-robin via smartNICGoFirst ensures neither side starves.
        //
        bool smartNICWants = smartNICTxReady && !smartNICPendingResponses.empty();

        while (txFifoTick || smartNICWants) {
            bool txSent = false;
            bool smartNICSent = false;

            if (smartNICGoFirst) {
                // SmartNIC tries first this round
                if (smartNICWants) {
                    EthPacketPtr resp = smartNICPendingResponses.front();
                    if (etherInt->sendPacket(resp)) {
                        smartNICPendingResponses.pop();
                        etherDeviceStats.txBytes += resp->length;
                        etherDeviceStats.txPackets++;
                        smartNICSent = true;
                        DPRINTF(EthernetSmartNIC, "SmartNIC: Response sent (len=%d), "
                                "pending=%lu [smartNIC-first]\n",
                                resp->length, smartNICPendingResponses.size());
                    }
                }
                if (!smartNICSent && txFifoTick) {
                    txWire();
                    txSent = true;
                }
            } else {
                // txWire tries first this round
                if (txFifoTick) {
                    txWire();
                    txSent = true;
                }
                if (!txFifoTick && smartNICWants) {
                    // txWire either succeeded (txFifoTick=false) or had nothing;
                    // give smartNIC a chance if link is free
                    EthPacketPtr resp = smartNICPendingResponses.front();
                    if (etherInt->sendPacket(resp)) {
                        smartNICPendingResponses.pop();
                        etherDeviceStats.txBytes += resp->length;
                        etherDeviceStats.txPackets++;
                        smartNICSent = true;
                        DPRINTF(EthernetSmartNIC, "SmartNIC: Response sent (len=%d), "
                                "pending=%lu [txWire-first]\n",
                                resp->length, smartNICPendingResponses.size());
                    }
                }
            }

            // Toggle round-robin only when both sides had something to send
            if (txFifoTick && smartNICWants)
                smartNICGoFirst = !smartNICGoFirst;

            // Update smartNICWants for next iteration
            smartNICWants = smartNICTxReady && !smartNICPendingResponses.empty();

            // If neither side sent anything, break to avoid infinite loop
            if (!txSent && !smartNICSent)
                break;
        }

        // Clear ready flag when queue is drained
        if (smartNICPendingResponses.empty())
            smartNICTxReady = false;

        if (rxTick || txTick || txFifoTick ||
            (smartNICTxReady && !smartNICPendingResponses.empty()))
            schedule(tickEvent, curTick() + clockPeriod());
    }

    inTick = false;
}

void
IGbE::ethTxDone(int ifIdx)
{
    // ifIdx identifies which wire's link completed (multi-wire NIC). txFifoTick
    // is a shared "some wire may have sendable work" flag and txWire() rescans
    // all wires, so a single shared re-arm is correct for both single- and
    // multi-wire. (void) to silence unused-parameter in the single-wire case.
    (void)ifIdx;
    // restart the tx state machines if they are stopped
    // fifo to send another packet
    // tx sm to put more data into the fifo
    txFifoTick = true && drainState() != DrainState::Draining;
    // check txDescCacheArray
    for (int i = 0; i < numQueues; i++) {
        if (commType == CommunicationType::RING) {
            if (!enableblueFlame) {
                if (txDescCacheArray[i]->descLeft() != 0 && drainState() != DrainState::Draining)
                    txTick = true;
            } else {
                if (drainState() != DrainState::Draining)
                    txTick = true;
            }
        } else if (commType == CommunicationType::M2FUNC) {
            if (drainState() != DrainState::Draining)
                txTick = true;
        } else {
            panic("Communication type not supported - ethTxDone\n");
        }
    }

    // SmartNIC: mark ready for retry so tick()'s round-robin loop picks it up.
    // No curTick() scheduling -- fairness is handled by round-robin in tick().
    if (smartNICEnable && !smartNICPendingResponses.empty()) {
        smartNICTxReady = true;
    }

    if (!inTick)
        restartClock();
    DPRINTF(EthernetSM, "TxFIFO: Transmission complete\n");
}

void
IGbE::serialize(CheckpointOut &cp) const
{
    PciDevice::serialize(cp);

    regs.serialize(cp);
    SERIALIZE_SCALAR(eeOpBits);
    SERIALIZE_SCALAR(eeAddrBits);
    SERIALIZE_SCALAR(eeDataBits);
    SERIALIZE_SCALAR(eeOpcode);
    SERIALIZE_SCALAR(eeAddr);
    SERIALIZE_SCALAR(lastInterrupt);
    SERIALIZE_ARRAY(flash,igbreg::EEPROM_SIZE);

    rxFifo.serialize("rxfifo", cp);
    txFifo.serialize("txfifo", cp);

    SERIALIZE_SCALAR(numQueues);

    for (int i = 0; i < numQueues; i++) {
        bool txPktExists = txPacketArray[i] != nullptr;
        if (txPktExists) {
            paramOut(cp, csprintf("txpacketexist%d", i), 1);
            txPacketArray[i]->serialize(csprintf("txpacket%d", i), cp);
        } else {
            paramOut(cp, csprintf("txpacketexist%d", i), 0);
        }
    }
    //Serialize rxPacketArray
    for (int i = 0; i < numQueues; i++) {
        bool rxPktExists = rxPacketArray[i] != nullptr;
        if (rxPktExists) {
            paramOut(cp, csprintf("rxpacketexist%d", i), 1);
            rxPacketArray[i]->serialize(csprintf("rxpacket%d", i), cp);
        } else {
            paramOut(cp, csprintf("rxpacketexist%d", i), 0);
        }
    }

    // Tick rdtr_time = 0, radv_time = 0, tidv_time = 0, tadv_time = 0,
    Tick inter_time = 0;

    if (interEvent.scheduled())
        inter_time = interEvent.when();
    SERIALIZE_SCALAR(inter_time);

    // Serialize pktOffsetArray
    for (int i = 0; i < numQueues; i++) {
        paramOut(cp, csprintf("pktOffset%d", i), pktOffsetArray[i]);
    }

    //Serialize rxDescCacheArray and txDescCacheArray
    for (int i = 0; i < numQueues; i++) {
        if (commType == CommunicationType::RING) {
            txDescCacheArray[i]->serializeSection(cp, csprintf("TxDescCache%d", i));
            rxDescCacheArray[i]->serializeSection(cp, csprintf("RxDescCache%d", i));
        } else if (commType == CommunicationType::M2FUNC) {
            txM2funcContextArray[i]->serializeSection(cp, csprintf("TxM2funcContext%d", i));
            rxM2funcContextArray[i]->serializeSection(cp, csprintf("RxM2funcContext%d", i));
        } else {
            panic("Communication type not supported - serialize\n");
        }
    }
}

void
IGbE::unserialize(CheckpointIn &cp)
{
    PciDevice::unserialize(cp);

    regs.unserialize(cp);
    UNSERIALIZE_SCALAR(eeOpBits);
    UNSERIALIZE_SCALAR(eeAddrBits);
    UNSERIALIZE_SCALAR(eeDataBits);
    UNSERIALIZE_SCALAR(eeOpcode);
    UNSERIALIZE_SCALAR(eeAddr);
    UNSERIALIZE_SCALAR(lastInterrupt);
    UNSERIALIZE_ARRAY(flash,igbreg::EEPROM_SIZE);

    rxFifo.unserialize("rxfifo", cp);
    txFifo.unserialize("txfifo", cp);

    UNSERIALIZE_SCALAR(numQueues);

    //Unserialize txPacketArray
    for(int i = 0; i < numQueues; i++) {
        int txPktExists;
        paramIn(cp, csprintf("txpacketexist%d", i), txPktExists);
        if (txPktExists == 1) {
            txPacketArray[i] = std::make_shared<EthPacketData>(16384);
            txPacketArray[i]->unserialize(csprintf("txpacket%d", i), cp);
        } else {
            txPacketArray[i] = nullptr;
        }
    }

    //Unserialize rxPacketArray
    for(int i = 0; i < numQueues; i++) {
        int rxPktExists;
        paramIn(cp, csprintf("rxpacketexist%d", i), rxPktExists);
        if (rxPktExists == 1) {
            rxPacketArray[i] = std::make_shared<EthPacketData>(16384);
            rxPacketArray[i]->unserialize(csprintf("rxpacket%d", i), cp);
        } else {
            rxPacketArray[i] = nullptr;
        }
    }
        

    rxTick = true;
    txTick = true;
    txFifoTick = true;

    Tick inter_time;
    UNSERIALIZE_SCALAR(inter_time);

    if (inter_time)
        schedule(interEvent, inter_time);

    // Unserialize pktOffsetArray
    for (int i = 0; i < numQueues; i++) {
        paramIn(cp, csprintf("pktOffset%d", i), pktOffsetArray[i]);
    }

    //Unserialize rxDescCacheArray and txDescCacheArray
    for (int i = 0; i < numQueues; i++) {
        if (commType == CommunicationType::RING) {
            txDescCacheArray[i]->unserializeSection(cp, csprintf("TxDescCache%d", i));
            rxDescCacheArray[i]->unserializeSection(cp, csprintf("RxDescCache%d", i));
        } else if (commType == CommunicationType::M2FUNC) {
            txM2funcContextArray[i]->unserializeSection(cp, csprintf("TxM2funcContext%d", i));
            rxM2funcContextArray[i]->unserializeSection(cp, csprintf("RxM2funcContext%d", i));
        }
    }
}

void M2funcPort::recvFunctional(PacketPtr pkt)
{
    recvAtomic(pkt); // Just throw away the latency returned
}

bool M2funcPort::isTimingReqAcceptable(PacketPtr pkt)
{
    return true;
}

bool M2funcPort::recvTimingReq(PacketPtr pkt)
{
    assert(pkt->isRequest());

    int bar;
    Addr daddr;

    if (!(dev->getBARDTA(pkt->getAddr(), bar, daddr)))
        panic("Invalid m2func access to unmapped memory.\n");

    // Only Memory register BAR is allowed
    assert(bar == 0);

    int queueID = -1;
    if (dev->isRxDtaAddr(daddr, queueID)) {
        assert(queueID < numQueues);
        assert(queueID >= 0);
        if (dev->rxM2funcContextArray[queueID]->isDTAEnabled()) {
            bool success = dev->rxM2funcContextArray[queueID]->pushCXLReqBuf(pkt);
            dev->enableSmRx();
            assert(success);
            return success;
        } else {
            panic("DTA is not enabled for RX queue %d\n", queueID);
        }
    } else if (dev->isTxDtaAddr(daddr, queueID)) {
        assert(queueID < numQueues);
        assert(queueID >= 0);
        if (dev->txM2funcContextArray[queueID]->isDTAEnabled()) {
            if (pkt->isRead()) {
                dev->txM2funcContextArray[queueID]->readBitmask(pkt);
                pkt->makeResponse();

                Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
                pkt->headerDelay = pkt->payloadDelay = 0;
                const Tick delay = receive_delay + cxlMemDelay; 
                
                assert(pkt->isResponse());
                schedTimingResp(pkt, curTick() + delay);
                return true;
            } else if (pkt->isWrite()) {
                dev->txM2funcContextArray[queueID]->writeM2funcPacket(pkt);
                
                dev->enableSmTx();
                dev->checkDrain();

                if (!pkt->isNoResponse()) {
                    pkt->makeResponse();
                    Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
                    pkt->headerDelay = pkt->payloadDelay = 0;
                    const Tick delay = receive_delay + cxlMemDelay; 
                    
                    assert(pkt->isResponse());
                    schedTimingResp(pkt, curTick() + delay);
                } else {
                    delete pkt; // No response expected, so delete the packet
                }
                return true;
            }
        } else {
            panic("DTA is not enabled for TX queue %d\n", queueID);
        }
    } else {
        printf("Invalid PCI memory access to unmapped memory. daddr: 0x%lx, size: %u\n", daddr, pkt->getSize());
    }

    return false;
}

Tick M2funcPort::recvAtomic(PacketPtr pkt)
{
    assert(pkt->isRequest());

    int bar;
    Addr daddr;

    if (!(dev->getBARDTA(pkt->getAddr(), bar, daddr)))
        panic("Invalid m2func access to unmapped memory.\n");

    // Only Memory register BAR is allowed
    assert(bar == 0);

    int queueID = -1;
    if (dev->isRxDtaAddr(daddr, queueID)) {
        assert(queueID < numQueues);
        assert(queueID >= 0);
        if (dev->rxM2funcContextArray[queueID]->isDTAEnabled()) {
            // Not push to the buffer. Just fill the packet with response and then return it
            // So, with atomic access, response can be 0 only.            
            dev->rxM2funcContextArray[queueID]->readM2funcPacket(pkt);
            pkt->makeResponse();

            Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
            pkt->headerDelay = pkt->payloadDelay = 0;
            const Tick delay = receive_delay + cxlMemDelay;
            
            return delay;
        } else {
            panic("DTA is not enabled for RX queue %d\n", queueID);
        }
    } else if (dev->isTxDtaAddr(daddr, queueID)) {
        assert(queueID < numQueues);
        assert(queueID >= 0);
        if (dev->txM2funcContextArray[queueID]->isDTAEnabled()) {
            if (pkt->isRead()) {
                dev->txM2funcContextArray[queueID]->readBitmask(pkt);
                pkt->makeResponse();

                Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
                pkt->headerDelay = pkt->payloadDelay = 0;
                const Tick delay = receive_delay + cxlMemDelay; 

                return delay;
            } else if (pkt->isWrite()) {
                dev->txM2funcContextArray[queueID]->writeM2funcPacket(pkt);
                pkt->makeResponse();

                dev->enableSmTx();
                dev->checkDrain();

                Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
                pkt->headerDelay = pkt->payloadDelay = 0;
                const Tick delay = receive_delay + cxlMemDelay; 
                
                return delay;
            }
        } else {
            panic("DTA is not enabled for TX queue %d\n", queueID);
        }
    } else {
        printf("Invalid PCI memory access to unmapped memory. recvAtomic. daddr: 0x%lx, size: %u\n", daddr, pkt->getSize());
        pkt->makeResponse();
        Tick receive_delay = pkt->headerDelay + pkt->payloadDelay;
        pkt->headerDelay = pkt->payloadDelay = 0;
        const Tick delay = receive_delay + cxlMemDelay;
        return delay;
    }
}

} // namespace gem5
