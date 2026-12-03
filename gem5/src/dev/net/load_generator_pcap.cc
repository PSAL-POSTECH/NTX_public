#include "dev/net/load_generator_pcap.hh"

#include <inttypes.h>
#include <net/ethernet.h>
#include <netinet/in.h>
#include <netinet/ip.h>
#include <netinet/udp.h>
#include <sys/stat.h>

#include <base/stats/types.hh>
#include "base/trace.hh"
#include "debug/LoadgenDebug.hh"
#include "debug/LoadgenLatency.hh"
#include "sim/sim_exit.hh"
#include "base/ntx_log.hh"

#define printf(...) ::gem5::ntxLogPrintf(__VA_ARGS__)

static constexpr size_t kLatencyHistSize = 100;
static constexpr unsigned kEtherHeaderSize = 14;
static constexpr unsigned kVlanHeaderSize = 4;   // 802.1Q VLAN tag size
static constexpr unsigned kMinPacketSize = 64;   // Minimum Ethernet frame size
static constexpr unsigned kCheckLossInterval = 100;
static constexpr size_t kLossCheckWaitCycles = 100000000;
static constexpr uint16_t CheckLossInterval = 1000;
// Timestamp offset: right after Ethernet(14) + IP(20) + UDP(8) = 42
static constexpr unsigned kTimestampOffset = 42;

namespace gem5 {
LoadGeneratorPcap::LoadGeneratorPcapStats::LoadGeneratorPcapStats(
    statistics::Group *parent)
    : statistics::Group(parent, "LoadGeneratorPcap"),
      ADD_STAT(sentPackets, statistics::units::Count::get(),
               "Number of Generated Packets"),
      ADD_STAT(recvPackets, statistics::units::Count::get(),
               "Number of Recieved Packets"),
      ADD_STAT(latency, statistics::units::Second::get(),
               "Distribution of Latency in ms") {
  sentPackets.precision(0);
  recvPackets.precision(0);
  latency.init(kLatencyHistSize);
}

LoadGeneratorPcap::LoadGeneratorPcap(const LoadGeneratorPcapParams &p)
    : SimObject(p),
      loadgenId(p.loadgen_id),
      startTick(p.start_tick),
      stopTick(p.stop_tick),
      maxPcktSize(p.max_packetsize),
      portFilter(p.port_filter),
      srcIP(p.replace_src_ip),
      destIP(p.replace_dest_ip),
      packetRate(p.packet_rate),
      incrementInterval(p.increment_interval),
      lastRxCount(0),
      lastTxCount(0),
      count_packets(0),
      nitrosketchMode(p.nitrosketch_mode),
      forcePktSize(p.force_pkt_size),
      targetBandwidth(p.target_bandwidth),
      pcapFilename(p.pcap_filename),
      pcapMaxParts(p.pcap_num_parts),
      sendPacketEvent([this] { sendPacket(); }, name()),
      checkLossEvent([this] { checkLoss(); }, name()),
      loadGeneratorPcapStats(this) {
  LoadGeneratorPcap::interface = new LoadGenPcapInt("interface", this);

  // Setup the packet send times.
  packetSendTimes = std::queue<Tick>();
  // Parse base path and starting part index for multi-part pcap files.
  // Only used in nitrosketch mode.
  // e.g. "/path/univ1_pt1" -> basePath="/path/univ1_pt", startPart=1
  if (nitrosketchMode) {
    size_t len = pcapFilename.size();
    size_t numStart = len;
    while (numStart > 0 && std::isdigit(pcapFilename[numStart - 1]))
      numStart--;
    if (numStart < len && pcapMaxParts != 1) {
      pcapBasePath = pcapFilename.substr(0, numStart);
      pcapCurrentPart = std::stoi(pcapFilename.substr(numStart));
    } else {
      pcapBasePath = pcapFilename;
      pcapCurrentPart = 0;
      pcapMaxParts = 1;
    }
  } else {
    pcapBasePath = pcapFilename;
    pcapCurrentPart = 0;
    pcapMaxParts = 1;
  }

  // Setup pcap trace file.
  char errbuff[PCAP_ERRBUF_SIZE];
  pcap_h = pcap_open_offline(pcapFilename.c_str(), errbuff);
  if (pcap_h == nullptr) {
    fatal("Failed to open %s pcap trace file, error: %s", pcapFilename.c_str(),
          errbuff);
  } else {
    if (nitrosketchMode && pcapMaxParts != 1) {
      inform("Pcap trace file is loaded: %s (part %d, max_parts=%d)",
             pcapFilename.c_str(), pcapCurrentPart, pcapMaxParts);
    } else {
      inform("Pcap trace file is loaded: %s", pcapFilename.c_str());
    }
  }

  // Stack mode.
  if (p.stack_mode == "KernelStack") {
    stackMode = StackMode::Kernel;
    DPRINTF(LoadgenDebug, "Running Pcap load generator in Kernel stack mode\n");
  } else if (p.stack_mode == "DPDKStack") {
    stackMode = StackMode::DPDK;
    DPRINTF(LoadgenDebug, "Running Pcap load generator in DPDK stack mode\n");
  } else
    fatal("Unknown stack mode");

  // Other params.
  if (p.replay_mode == "SimpleReplay") {
    replayMode = ReplayMode::SimpleReplay;
    DPRINTF(LoadgenDebug, "Running Pcap load generator in SimpleReplay mode\n");
  } else if (p.replay_mode == "ReplayAndAdjustThroughput") {
    replayMode = ReplayMode::ReplayAndAdjustThroughput;
    DPRINTF(LoadgenDebug,
            "Running Pcap load generator in ReplayAndAdjustThroughput mode, "
            "base packet rate: %d pps, interval: %d\n",
            packetRate, incrementInterval);
  } else if (p.replay_mode == "ConstThroughput") {
    replayMode = ReplayMode::ConstThroughput;
    DPRINTF(LoadgenDebug,
            "Running Pcap load generator in ConstThroughput mode, target "
            "packet rate: %d pps\n",
            packetRate);
  } else
    fatal("Unknown replay mode");

  if (nitrosketchMode) {
    inform("NitroSketch mode enabled: IPv4-only, VLAN strip, 64B min, timestamp-based latency");
    if (forcePktSize > 0) {
      if (forcePktSize < kMinPacketSize)
        fatal("force_pkt_size (%u) must be >= %u bytes", forcePktSize, kMinPacketSize);
      inform("NitroSketch: forcing packet size to %u bytes", forcePktSize);
    }
    if (targetBandwidth > 0) {
      inform("NitroSketch: bandwidth-based IPG enabled, target %.2f Gbps", targetBandwidth);
    } else {
      inform("NitroSketch: fixed packet rate mode, target %u pps", packetRate);
    }
  } else if (forcePktSize > 0) {
    warn("force_pkt_size is ignored when nitrosketch_mode is disabled");
  }
}

LoadGeneratorPcap::~LoadGeneratorPcap() {
  if (pcap_h != nullptr)
    pcap_close(pcap_h);
}

bool LoadGeneratorPcap::openNextPcapPart() {
  // Only used in nitrosketch mode with multi-part files.
  if (!nitrosketchMode || pcapMaxParts == 1)
    return false;

  pcapCurrentPart++;

  // Check max parts limit (0 = unlimited / auto-detect).
  if (pcapMaxParts > 0) {
    int startPart = std::stoi(pcapFilename.substr(pcapBasePath.size()));
    if (pcapCurrentPart >= startPart + pcapMaxParts)
      return false;
  }

  std::string nextFile = pcapBasePath + std::to_string(pcapCurrentPart);

  // Check if file exists before trying to open.
  struct stat st;
  if (stat(nextFile.c_str(), &st) != 0)
    return false;

  // Close current pcap handle.
  if (pcap_h != nullptr) {
    pcap_close(pcap_h);
    pcap_h = nullptr;
  }

  char errbuff[PCAP_ERRBUF_SIZE];
  pcap_h = pcap_open_offline(nextFile.c_str(), errbuff);
  if (pcap_h == nullptr) {
    warn("Failed to open next pcap part %s: %s", nextFile.c_str(), errbuff);
    return false;
  }

  inform("Opened next pcap part: %s (part %d)", nextFile.c_str(), pcapCurrentPart);
  return true;
}
Tick LoadGeneratorPcap::frequency()
    {
        return (1e12/packetRate);
    }
Tick LoadGeneratorPcap::bwBasedGap(unsigned pkt_len) const {
    // Wire size includes preamble (7B) + SFD (1B) + IFG (12B) = 20B overhead.
    uint64_t wire_bits = (uint64_t)(pkt_len + 20) * 8;
    // targetBandwidth is in Gbps.
    double gap_sec = (double)wire_bits / (targetBandwidth * 1e9);
    Tick gap_ticks = (Tick)(gap_sec * 1e12);
    // Minimum gap of 1 tick to avoid zero-delay scheduling.
    return (gap_ticks > 0) ? gap_ticks : 1;
}
void LoadGeneratorPcap::startup() {
  if (curTick() > stopTick) 
    return;

  if (curTick() > startTick) {
    DPRINTF(LoadgenDebug, "Starting LoadGenPcap, 1\n");
    schedule(sendPacketEvent, curTick() + 1);
  } else {
    DPRINTF(LoadgenDebug, "Starting LoadGenPcap, 2\n");
    schedule(sendPacketEvent, startTick + 1);
  }
}

Port &LoadGeneratorPcap::getPort(const std::string &if_name, PortID idx) {
  return *interface;
}

void LoadGeneratorPcap::buildEthernetHeader(EthPacketPtr ethpacket) const {
  // Build Packet header
  // DSTMAC 6 | SRCMAC 6 | TYPE | DATA
  uint8_t dst_mac[6] = {
      0x00, 0x90,
      0x00, 0x00,
      0x00, static_cast<uint8_t>(0x01 + loadgenId)};  // Use paired NIC's MAC
  uint8_t src_mac[6] = {0x00, 0x80, 0x00,
                        0x00, 0x00, static_cast<uint8_t>(0x01 + loadgenId)};
// 08:c0:eb:bf:ee:aa
  uint16_t size = ethpacket->length;

  if (1 != htons(1)) 
    size = htons(size);

  uint8_t head[kEtherHeaderSize];
  memcpy(head, dst_mac, 6);
  memcpy(head + 6, src_mac, 6);

  // This is Ethernet II frame, so the protocol type is next.
  const uint16_t id = htons(ETHERTYPE_IP);
  memcpy(head + 12, &id, 2);

  memcpy(ethpacket->data, head, kEtherHeaderSize);
}

void LoadGeneratorPcap::sendPacket() {
  DPRINTF(LoadgenDebug, "LoadGenPcap::sendPacket executed\n");
  // Read a packet from pcap file.
  pcap_pkthdr *pcap_header;
  const u_char *pcap_data;
  if (pcap_h != nullptr) {
    int ret = pcap_next_ex(pcap_h, &pcap_header, &pcap_data);
    if (ret < 0) {
      // EOF reached - try opening next part file (nitrosketch multi-part).
      if (openNextPcapPart()) {
        DPRINTF(LoadgenDebug, "Switched to next pcap part %d\n", pcapCurrentPart);
        schedule(sendPacketEvent, curTick() + 1);
        return;
      }
      // No more parts available.
      DPRINTF(LoadgenDebug, "End of pcap trace is reached!\n");
      DPRINTF(LoadgenDebug, "Nothing will be scheduled in the loadgen, exiting here.\n");
      DPRINTF(LoadgenDebug, "Bye!\n");
      // Print final RX throughput summary.
      {
        double elapsed_sec = (double)(curTick() - startTick) / 1e12;
        double rx_gbps = (elapsed_sec > 0)
            ? (double)(totalRxBytes * 8) / (elapsed_sec * 1e9) : 0.0;
        double rx_mpps = (elapsed_sec > 0)
            ? (double)lastRxCount / (elapsed_sec * 1e6) : 0.0;
        double tx_gbps = (elapsed_sec > 0)
            ? (double)(totalTxBytes * 8) / (elapsed_sec * 1e9) : 0.0;
        double tx_mpps = (elapsed_sec > 0)
            ? (double)lastTxCount / (elapsed_sec * 1e6) : 0.0;
        printf("[LOG_LOADGEN_FINAL], %llu, elapsed: %.6f s, "
               "TX: %lu pkts, %lu B (%.2f Gbps, %.2f Mpps), "
               "RX: %lu pkts, %lu B (%.2f Gbps, %.2f Mpps)\n",
               curTick(),
               elapsed_sec,
               (unsigned long)lastTxCount, (unsigned long)totalTxBytes, tx_gbps, tx_mpps,
               (unsigned long)lastRxCount, (unsigned long)totalRxBytes, rx_gbps, rx_mpps);
      }
      exitSimLoop("END OF PCAP TRACE");
      return;
    }
  } else {
    warn("No pcap file loaded, nothing will be scheduled next!");
    return;
  }

  // Check we have the full packet here.
  // In NitroSketch mode, caplen < len is normal (snaplen truncation);
  // we use orig_len for packet size and copy only what was captured.
  if (!nitrosketchMode && pcap_header->len != pcap_header->caplen) {
    DPRINTF(LoadgenDebug, "Broken pcap trace detected, skip it...\n");
    schedule(sendPacketEvent, curTick() + 1);
    return;
  }

  // Skip large packets.
  if (pcap_header->len > maxPcktSize) {
    DPRINTF(LoadgenDebug, "Large packet detected, skip it...\n");
    schedule(sendPacketEvent, curTick() + 1);
    return;
  }

  // Create packet depending on the stack type.
  if (stackMode == StackMode::Kernel) {
    EthPacketPtr txPacket = std::make_shared<EthPacketData>(pcap_header->len);
    txPacket->length = pcap_header->len;
    // Check it is an IPv4 packet.
    const ether_header *eth_hdr =
        reinterpret_cast<const ether_header *>(pcap_data);
    uint16_t ether_type = ntohs(eth_hdr->ether_type);
    if (ether_type != ETHERTYPE_IP) {
      DPRINTF(LoadgenDebug, "Not an IP packet in trace detected, skip it...\n");
      schedule(sendPacketEvent, curTick() + 1);
      return;
    }

    pcap_data += sizeof(ether_header);
    const ip *iph = reinterpret_cast<const ip *>(pcap_data);
    if (iph->ip_v != 0x04) {
      DPRINTF(LoadgenDebug,
              "Not an IPv4 packet in trace detected, skip it...\n");
      schedule(sendPacketEvent, curTick() + 1);
      return;
    }

    // Check if it is a UDP packet.
    if (iph->ip_p != IPPROTO_UDP) {
      DPRINTF(LoadgenDebug,
              "Not an UDP packet in trace detected, skip it...\n");
      schedule(sendPacketEvent, curTick() + 1);
      return;
    }

    // If needed - filter by dest port.
    pcap_data += (iph->ip_hl << 2);
    const udphdr *udp = reinterpret_cast<const udphdr *>(pcap_data);
    if (ntohs(udp->uh_dport) != portFilter) {
      DPRINTF(LoadgenDebug, "Packet was filter-out by port...\n");
      schedule(sendPacketEvent, curTick() + 1);
      return;
    }

    // Merge with our own Ethernet header.
    assert(pcap_header->len == ntohs(iph->ip_len) + kEtherHeaderSize);
    buildEthernetHeader(txPacket);
    // Copy our payload.
    memcpy(txPacket->data + kEtherHeaderSize, iph, ntohs(iph->ip_len));

    // Send packet.
    interface->sendPacket(txPacket);
    DPRINTF(LoadgenDebug, "Packet was sent!\n");

    Tick currentTick = curTick();
    packetSendTimes.push(currentTick);
    loadGeneratorPcapStats.sentPackets++;
    lastTxCount++;
    totalTxBytes += txPacket->length;
    lastSentPktLen = txPacket->length;

  } else if (nitrosketchMode) {
    // NitroSketch DPDK mode:
    //  - Detect VLAN (0x8100) and strip the 4B tag to get inner ether_type
    //  - Only send IPv4 packets (inner ether_type == 0x0800), skip others
    //  - Use orig_len for packet size, enforce 64B minimum
    //  - Embed 8B timestamp in payload for latency measurement

    // Determine inner ether_type: handle both VLAN-tagged and untagged frames.
    const ether_header *eth_hdr =
        reinterpret_cast<const ether_header *>(pcap_data);
    uint16_t outer_ether_type = ntohs(eth_hdr->ether_type);
    bool has_vlan = (outer_ether_type == 0x8100);
    uint16_t inner_ether_type;
    unsigned l2_header_size;  // pcap L2 header size to skip

    if (has_vlan) {
      // VLAN: [EthHdr 14B][VLAN TCI 2B][Inner EtherType 2B][IP...]
      inner_ether_type = ntohs(*reinterpret_cast<const uint16_t *>(
          pcap_data + kEtherHeaderSize + 2));
      l2_header_size = kEtherHeaderSize + kVlanHeaderSize;  // 18B
    } else {
      inner_ether_type = outer_ether_type;
      l2_header_size = kEtherHeaderSize;  // 14B
    }

    // Only send IPv4 packets.
    if (inner_ether_type != ETHERTYPE_IP) {
      DPRINTF(LoadgenDebug,
              "NitroSketch: non-IPv4 packet (ether_type=0x%04x), skip\n",
              inner_ether_type);
      schedule(sendPacketEvent, curTick() + 1);
      return;
    }

    // Compute payload size (after VLAN strip): IP data from pcap orig_len.
    // Use orig_len (original packet length, not truncated caplen).
    unsigned ip_payload_size = pcap_header->len - l2_header_size;
    unsigned pkt_len;
    if (forcePktSize > 0) {
      // Force packet size: use CLI-specified size, IP header from pcap is
      // still copied (up to available capture bytes).
      pkt_len = forcePktSize;
    } else {
      pkt_len = kEtherHeaderSize + ip_payload_size;
    }
    // Enforce 64B minimum.
    if (pkt_len < kMinPacketSize)
      pkt_len = kMinPacketSize;

    EthPacketPtr txPacket = std::make_shared<EthPacketData>(pkt_len);
    txPacket->length = pkt_len;
    // Zero-fill for padding (in case pkt_len was increased to 64B).
    memset(txPacket->data, 0, pkt_len);

    // Build our Ethernet header (14B, EtherType=0x0800).
    buildEthernetHeader(txPacket);

    // Copy IP header + payload from pcap, skipping the VLAN tag.
    // Only copy what was captured (caplen may be < len), and never exceed
    // the destination buffer space (pkt_len - EtherHeader).
    unsigned available_ip_bytes = pcap_header->caplen - l2_header_size;
    unsigned dest_space = pkt_len - kEtherHeaderSize;
    unsigned copy_len = std::min({ip_payload_size, available_ip_bytes, dest_space});
    memcpy(txPacket->data + kEtherHeaderSize,
           pcap_data + l2_header_size, copy_len);

    // Embed timestamp in payload for latency measurement.
    // Offset: after Ethernet(14) + IP(20) + UDP(8) = 42, within 64B.
    if (pkt_len >= kTimestampOffset + sizeof(uint64_t)) {
      uint64_t timeStamp = gem5::curTick();
      memcpy(&(txPacket->data[kTimestampOffset]), &timeStamp, sizeof(uint64_t));
    }

    // Send packet.
    interface->sendPacket(txPacket);
    DPRINTF(LoadgenDebug, "NitroSketch packet sent, len=%u\n", pkt_len);

    loadGeneratorPcapStats.sentPackets++;
    lastTxCount++;
    totalTxBytes += pkt_len;
    lastSentPktLen = pkt_len;

    // TX throughput log every 1000 packets.
    if (lastTxCount > 0 && lastTxCount % 1000 == 0) {
      if (prevTxCount > 0 && prevTxTick > 0) {
        double elapsed_sec = (double)(curTick() - prevTxTick) / 1e12;
        double tx_pps = (double)(lastTxCount - prevTxCount) / elapsed_sec;
        double tx_gbps = (double)((totalTxBytes - prevTxBytes) * 8) /
                         ((double)(curTick() - prevTxTick) / 1000.0);
        DPRINTF(LoadgenDebug, "[LOG_LOADGEN_TX], %llu, TX Throughput: %.2f Gbps, "
               "TX Rate: %.2f Mpps, TX pkts: %lu\n",
               (unsigned long long)curTick(), tx_gbps,
               tx_pps / 1e6, (unsigned long)lastTxCount);
      }
      prevTxCount = lastTxCount;
      prevTxTick = curTick();
      prevTxBytes = totalTxBytes;
    }

  } else {
    // Standard DPDK mode (non-nitrosketch).
    EthPacketPtr txPacket = std::make_shared<EthPacketData>(pcap_header->len);
    txPacket->length = pcap_header->len;
    buildEthernetHeader(txPacket);
    pcap_data += sizeof(ether_header);
    memcpy(txPacket->data + kEtherHeaderSize, pcap_data,
           pcap_header->len - kEtherHeaderSize);

    // Send packet.
    interface->sendPacket(txPacket);
    DPRINTF(LoadgenDebug, "Packet was sent!\n");

    Tick currentTick = curTick();
    packetSendTimes.push(currentTick);
    loadGeneratorPcapStats.sentPackets++;
    lastTxCount++;
    totalTxBytes += txPacket->length;
    lastSentPktLen = txPacket->length;
  }

  if (curTick() < stopTick) {
    if (replayMode == ReplayMode::ConstThroughput) {
      if (nitrosketchMode && targetBandwidth > 0)
        schedule(sendPacketEvent, curTick() + bwBasedGap(lastSentPktLen));
      else
        schedule(sendPacketEvent, curTick() + frequency());
    } else if (replayMode == ReplayMode::ReplayAndAdjustThroughput) {
      if (lastTxCount == kCheckLossInterval) {
        schedule(checkLossEvent, curTick() + kLossCheckWaitCycles);
      } else {
        if (nitrosketchMode && targetBandwidth > 0)
          schedule(sendPacketEvent, curTick() + bwBasedGap(lastSentPktLen));
        else
          schedule(sendPacketEvent, curTick() + frequency());
      }
    } else {
      warn("Weird replay mode detected, nothing will be scheduled next!");
      return;
    }
  }

  return;
}

void LoadGeneratorPcap::checkLoss() {
  if (lastTxCount - lastRxCount < 5) {
    // No loss - incrrement packet rate.
    packetRate = packetRate + incrementInterval;
    if (nitrosketchMode && targetBandwidth > 0)
      schedule(sendPacketEvent, curTick() + bwBasedGap(lastSentPktLen));
    else
      schedule(sendPacketEvent, curTick() + frequency());
    DPRINTF(LoadgenDebug, "Rate Incremented, now sending packets at %u \n",
            packetRate);
    DPRINTF(LoadgenDebug, "Rx %lu, Tx %lu \n", lastRxCount, lastTxCount);
  } else {
    // Loss deteceted - dectement rate.
    if ((packetRate - incrementInterval) < packetRate)
      packetRate = packetRate - incrementInterval;
    

    // add extra delay to prevent previouse loss from affecting results
    if (nitrosketchMode && targetBandwidth > 0)
      schedule(sendPacketEvent, curTick() + bwBasedGap(lastSentPktLen) + kLossCheckWaitCycles);
    else
      schedule(sendPacketEvent, curTick() + frequency() + kLossCheckWaitCycles);
    DPRINTF(LoadgenDebug, "Loss Detected, now sending packets at %u \n ",
            packetRate);
    DPRINTF(LoadgenDebug, "Rx %lu, Tx %lu \n", lastRxCount, lastTxCount);
    if (packetRate==0)
      exitSimLoop("PACKET RATE DROPPED TO ZERO");
  }

  lastTxCount = 0;
  lastRxCount = 0;
}

void LoadGeneratorPcap::endTest() const {
  exitSimLoop("m5_exit by loadgen End Simulator.", 0, curTick(), 0, true);
}

bool LoadGeneratorPcap::processRxPkt(EthPacketPtr pkt) {
  loadGeneratorPcapStats.recvPackets++;
  lastRxCount++;
  totalRxBytes += pkt->length;

  uint64_t sendTick;
  if (nitrosketchMode) {
    // NitroSketch mode: read timestamp embedded in packet payload.
    assert(pkt->length >= kTimestampOffset + sizeof(uint64_t));
    memcpy(&sendTick, &(pkt->data[kTimestampOffset]), sizeof(uint64_t));
  } else {
    // Default: FIFO queue-based latency (assumes in-order responses).
    if (packetSendTimes.size() > 0) {
      sendTick = packetSendTimes.front();
      packetSendTimes.pop();
    } else {
      sendTick = gem5::curTick();
    }
  }

  float delta = float((gem5::curTick() - sendTick)) / 10.0e8;
  loadGeneratorPcapStats.latency.sample(delta);
  DPRINTF(LoadgenLatency, "Latency %f \n", delta);

  unsigned checkInterval = 1000;
  if (lastTxCount > 0 && lastRxCount > 0 && lastRxCount % checkInterval == 0)
  {
      // Calculate the throughput using prevRxCount & prevRxTick
      if (prevRxCount > 0 && prevRxTick > 0)
      {
          double elapsed_ticks = (double)(curTick() - prevRxTick);
          uint64_t rx_delta = lastRxCount - prevRxCount;
          float throughput = (float)(rx_delta * 8 * pkt->simLength) /
                             (float)(elapsed_ticks / 1000.0);
          float packetRates = (float)rx_delta /
                              (float)(elapsed_ticks / 1e12);
          printf("[LOG_LOADGEN], %llu, Throughput: %.2f Gbps, "
                 "Packet Rate: %.2f Mpps\n",
                  (unsigned long long)curTick(), throughput,
                  packetRates / 1e6);
      }
      prevRxCount = lastRxCount;
      prevRxTick = curTick();
  }

  // Time-based throughput log (every 1ms = 1,000,000,000 ticks).
  if (curTick() - lastTimeBasedTick >= 1000000000ULL)
  {
      if (prevRxCountTime > 0)
      {
          float throughput_time = (float)((lastRxCount - prevRxCountTime) * 8 * pkt->simLength) /
                                  ((float)(curTick() - lastTimeBasedTick) / 1000.0);
          float pps_time = (float)(lastRxCount - prevRxCountTime) /
                           ((float)(curTick() - lastTimeBasedTick) / 1e12);
          printf("[LOG_LOADGEN_TIME], %llu, Throughput: %.2f Gbps, "
                 "Packet Rate: %.2f Mpps\n",
                 (unsigned long long)curTick(), throughput_time,
                 pps_time / 1e6);

          float loss_time = ((float)(lastTxCount - lastRxCount) / (float)lastTxCount) * 100.0;
          printf("[LOG_LOADGEN_TIME], %llu, Loss: %.2f%%\n",
                 (unsigned long long)curTick(), loss_time);
      }

      lastTimeBasedTick = curTick();
      prevRxCountTime = lastRxCount;
  }

  return true;
}
}  // namespace gem5
