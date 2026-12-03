#include "dev/net/load_generator_mica.hh"

#include <inttypes.h>
#include <net/ethernet.h>
#include <netinet/in.h>
#include <netinet/ip.h>
#include <netinet/udp.h>

#include <base/stats/types.hh>
#include "base/trace.hh"
#include "debug/LoadgenDebug.hh"
#include "debug/LoadgenLatency.hh"
#include "sim/sim_exit.hh"
#include "base/ntx_log.hh"

#define printf(...) ::gem5::ntxLogPrintf(__VA_ARGS__)

static constexpr size_t kLatencyHistSize = 100;
static constexpr size_t kLossCheckWaitCycles = 100000000;
static constexpr unsigned kCheckLossInterval = 100;

namespace gem5 {

LoadGeneratorMica::LoadGeneratorMicaStats::LoadGeneratorMicaStats(
    statistics::Group *parent)
    : statistics::Group(parent, "LoadGeneratorMica"),
      ADD_STAT(sentPackets, statistics::units::Count::get(),
               "Number of Generated Packets"),
      ADD_STAT(recvPackets, statistics::units::Count::get(),
               "Number of Received Packets"),
      ADD_STAT(latency, statistics::units::Second::get(),
               "Distribution of Latency in ms") {
  sentPackets.precision(0);
  recvPackets.precision(0);
  latency.init(kLatencyHistSize);
}

LoadGeneratorMica::LoadGeneratorMica(const LoadGeneratorMicaParams &p)
    : SimObject(p),
      loadgenId(p.loadgen_id),
      startTick(p.start_tick),
      stopTick(p.stop_tick),
      packetRate(p.packet_rate),
      incrementInterval(p.increment_interval),
      lastRxCount(0),
      lastTxCount(0),
      maxPackets(p.max_packets),
      totalSentPackets(0),
      numPartitions(p.num_partitions),
      keyLength(p.key_length),
      valueLength(p.value_length),
      numItems(p.num_items),
      getRatio(p.get_ratio),
      zipfTheta(p.zipf_theta),
      sendPacketEvent([this] { sendPacket(); }, name()),
      checkLossEvent([this] { checkLoss(); }, name()),
      loadGeneratorMicaStats(this) {

  interface = new LoadGenMicaInt("interface", this);

  packetSendTimes = std::queue<Tick>();

  // Replay mode
  if (p.replay_mode == "ConstThroughput") {
    replayMode = ReplayMode::ConstThroughput;
    DPRINTF(LoadgenDebug,
            "Running MICA load generator in ConstThroughput mode, target "
            "packet rate: %d pps\n", packetRate);
  } else if (p.replay_mode == "ReplayAndAdjustThroughput") {
    replayMode = ReplayMode::ReplayAndAdjustThroughput;
    DPRINTF(LoadgenDebug,
            "Running MICA load generator in ReplayAndAdjustThroughput mode, "
            "base packet rate: %d pps, interval: %d\n",
            packetRate, incrementInterval);
  } else {
    fatal("Unknown replay mode: %s", p.replay_mode);
  }

  // Initialize Zipf generator
  uint64_t rand_seed = (uint64_t)loadgenId * 12345 + 1;
  zipf_init(&zipfState, numItems, zipfTheta, rand_seed);
  // Warm up: first call computes zeta tables
  zipf_next(&zipfState);

  // Initialize GET/SET random state
  opTypeRandState = (rand_seed + 7) & ((1UL << 48) - 1);
  getThreshold = (uint32_t)(getRatio * (double)((uint32_t)-1));

  // Initialize SOFT_FDIR partition-to-thread mapping
  memset(partitionToThread, 0xFF, sizeof(partitionToThread));  // -1
  nextThreadForSpread = 0;

  // Setup MAC addresses
  // dst: paired NIC MAC (same pattern as load_generator_pcap)
  dstMac[0] = 0x00; dstMac[1] = 0x90;
  dstMac[2] = 0x00; dstMac[3] = 0x00;
  dstMac[4] = 0x00; dstMac[5] = 0x01 + loadgenId;

  // src: loadgen MAC
  srcMac[0] = 0x00; srcMac[1] = 0x80;
  srcMac[2] = 0x00; srcMac[3] = 0x00;
  srcMac[4] = 0x00; srcMac[5] = 0x01 + loadgenId;

  // Setup IP addresses (client -> server)
  srcIP[0] = 10; srcIP[1] = 0; srcIP[2] = 2; srcIP[3] = 4;
  dstIP[0] = 10; dstIP[1] = 0; dstIP[2] = 2; dstIP[3] = 1;

  inform("MICA LoadGen initialized: partitions=%d, key=%d, value=%d, "
         "items=%lu, get_ratio=%.2f, zipf=%.2f",
         numPartitions, (int)keyLength, (int)valueLength,
         numItems, getRatio, zipfTheta);
}

LoadGeneratorMica::~LoadGeneratorMica() {}

Tick LoadGeneratorMica::frequency() {
  return (1e12 / packetRate);
}

void LoadGeneratorMica::startup() {
  if (curTick() > stopTick)
    return;

  if (curTick() > startTick) {
    DPRINTF(LoadgenDebug, "Starting LoadGenMica, 1\n");
    schedule(sendPacketEvent, curTick() + 1);
  } else {
    DPRINTF(LoadgenDebug, "Starting LoadGenMica, 2\n");
    schedule(sendPacketEvent, startTick + 1);
  }
}

Port &LoadGeneratorMica::getPort(const std::string &if_name, PortID idx) {
  return *interface;
}

uint16_t LoadGeneratorMica::buildMicaPacket(uint8_t *buf, size_t bufSize) {
  // 1. Generate key_index from Zipf distribution
  uint64_t key_index = zipf_next(&zipfState);

  // 2. Determine GET or SET
  uint32_t op_r = mica_rand(&opTypeRandState);
  bool is_get = (op_r <= getThreshold);
  uint8_t operation = is_get ? MICA_GET : MICA_SET;

  // 3. Compute key_hash using CityHash64 (must match MICA server)
  uint64_t key_hash = cityhash::CityHash64((const char *)&key_index,
                                            sizeof(key_index));

  // 4. Round-robin partition: 0 → 1 → 2 → ... → (N-1) → 0 → ...
  uint16_t partition_id = nextThreadForSpread % numPartitions;
  nextThreadForSpread++;
  uint16_t mapping_id = (uint16_t)(1024 + partition_id);

  // 5. Calculate packet size
  size_t key_len = keyLength;
  size_t val_len = is_get ? 0 : valueLength;
  size_t key_padded = MICA_ROUNDUP8(key_len);
  size_t val_padded = MICA_ROUNDUP8(val_len);

  // Eth(14) + IP(20) + UDP(8) + batch_hdr(6) + request(24) + key + value
  uint16_t pkt_size = (uint16_t)(48 + 24 + key_padded + val_padded);

  if (pkt_size > bufSize)
    return 0;

  memset(buf, 0, pkt_size);

  uint8_t *p = buf;

  // ===== Ethernet Header (14B) =====
  memcpy(p + 0, dstMac, 6);
  memcpy(p + 6, srcMac, 6);
  *(uint16_t *)(p + 12) = htons(ETHERTYPE_IP);

  // ===== IP Header (20B) =====
  uint8_t *ip = p + 14;
  ip[0] = 0x45;           // version=4, IHL=5
  ip[1] = 0x00;           // DSCP/ECN
  uint16_t ip_total_len = pkt_size - 14;
  *(uint16_t *)(ip + 2) = htons(ip_total_len);
  *(uint16_t *)(ip + 4) = 0;      // identification
  *(uint16_t *)(ip + 6) = 0;      // flags + fragment
  ip[8] = 64;                      // TTL
  ip[9] = 17;                      // protocol = UDP
  *(uint16_t *)(ip + 10) = 0;      // checksum placeholder
  memcpy(ip + 12, srcIP, 4);
  memcpy(ip + 16, dstIP, 4);

  // IP checksum
  {
    uint32_t sum = 0;
    for (int i = 0; i < 20; i += 2)
      sum += (uint32_t)ntohs(*(uint16_t *)(ip + i));
    while (sum >> 16)
      sum = (sum & 0xFFFF) + (sum >> 16);
    *(uint16_t *)(ip + 10) = htons((uint16_t)(~sum));
  }

  // ===== UDP Header (8B) =====
  uint8_t *udp = ip + 20;
  *(uint16_t *)(udp + 0) = htons(0);            // src port = 0 (thread_id)
  *(uint16_t *)(udp + 2) = htons(mapping_id);   // dst port = mapping_id (already 1024 + thread_id)
  uint16_t udp_len = pkt_size - 14 - 20;
  *(uint16_t *)(udp + 4) = htons(udp_len);
  *(uint16_t *)(udp + 6) = 0;                   // no UDP checksum

  // ===== Batch Header (6B) =====
  uint8_t *batch = udp + 8;
  batch[0] = 1;              // num_requests = 1
  batch[1] = 0;              // reserved0
  *(uint32_t *)(batch + 2) = 0;  // opaque = 0

  // ===== mehcached_request (24B) =====
  uint8_t *req = batch + 6;
  req[0] = operation;
  req[1] = MICA_NOT_PROCESSED;
  *(uint16_t *)(req + 2) = 0;   // reserved0
  *(uint32_t *)(req + 4) = MICA_KV_LENGTH_VEC(key_len, val_len);
  *(uint64_t *)(req + 8) = key_hash;
  *(uint32_t *)(req + 16) = 0;  // expire_time
  *(uint32_t *)(req + 20) = 0;  // reserved1

  // ===== Key Data (binary, fixed length) =====
  uint8_t *key_data = req + 24;
  *(uint64_t *)key_data = key_index;  // first 8B = key_index, rest = 0

  // ===== Value Data (SET only, zeros) =====
  // Already zeroed by memset

  DPRINTF(LoadgenDebug, "MICA pkt: %s key_idx=%lu hash=0x%016lx "
          "partition=%u size=%u\n",
          is_get ? "GET" : "SET", key_index, key_hash,
          partition_id, pkt_size);

  return pkt_size;
}

void LoadGeneratorMica::sendPacket() {
  DPRINTF(LoadgenDebug, "LoadGenMica::sendPacket executed\n");

  // Build MICA packet
  uint8_t pktBuf[kMaxPacketSize];
  uint16_t pktSize = buildMicaPacket(pktBuf, kMaxPacketSize);
  if (pktSize == 0) {
    warn("Failed to build MICA packet!");
    return;
  }

  // Create gem5 EthPacket
  EthPacketPtr txPacket = std::make_shared<EthPacketData>(pktSize);
  txPacket->length = pktSize;
  memcpy(txPacket->data, pktBuf, pktSize);

  // Send packet
  interface->sendPacket(txPacket);
  DPRINTF(LoadgenDebug, "MICA Packet was sent! size=%u\n", pktSize);

  Tick currentTick = curTick();
  packetSendTimes.push(currentTick);
  loadGeneratorMicaStats.sentPackets++;
  lastTxCount++;
  totalSentPackets++;

  // Check if we've reached the max packet count
  if (maxPackets > 0 && totalSentPackets >= maxPackets) {
    DPRINTF(LoadgenDebug, "Reached max_packets=%lu, stopping.\n", maxPackets);
    inform("MICA LoadGen: sent %lu packets, stopping.", totalSentPackets);
    exitSimLoop("END OF MICA PACKET GENERATION");
    return;
  }

  if (curTick() < stopTick) {
    if (replayMode == ReplayMode::ConstThroughput) {
      schedule(sendPacketEvent, curTick() + frequency());
    } else if (replayMode == ReplayMode::ReplayAndAdjustThroughput) {
      if (lastTxCount == kCheckLossInterval) {
        schedule(checkLossEvent, curTick() + kLossCheckWaitCycles);
      } else {
        schedule(sendPacketEvent, curTick() + frequency());
      }
    }
  }
}

void LoadGeneratorMica::checkLoss() {
  if (lastTxCount - lastRxCount < 5) {
    packetRate = packetRate + incrementInterval;
    schedule(sendPacketEvent, curTick() + frequency());
    DPRINTF(LoadgenDebug, "Rate Incremented, now sending packets at %u\n",
            packetRate);
    DPRINTF(LoadgenDebug, "Rx %lu, Tx %lu\n", lastRxCount, lastTxCount);
  } else {
    if ((packetRate - incrementInterval) < packetRate)
      packetRate = packetRate - incrementInterval;

    schedule(sendPacketEvent, curTick() + frequency() + kLossCheckWaitCycles);
    DPRINTF(LoadgenDebug, "Loss Detected, now sending packets at %u\n",
            packetRate);
    DPRINTF(LoadgenDebug, "Rx %lu, Tx %lu\n", lastRxCount, lastTxCount);
    if (packetRate == 0)
      exitSimLoop("PACKET RATE DROPPED TO ZERO");
  }

  lastTxCount = 0;
  lastRxCount = 0;
}

bool LoadGeneratorMica::processRxPkt(EthPacketPtr pkt) {
  loadGeneratorMicaStats.recvPackets++;
  lastRxCount++;

  // Latency measurement (assuming FIFO ordering)
  uint64_t sendTick = packetSendTimes.front();
  if (packetSendTimes.size() > 0)
    packetSendTimes.pop();
  float delta = float((gem5::curTick() - sendTick)) / 10.0e8;
  loadGeneratorMicaStats.latency.sample(delta);
  DPRINTF(LoadgenLatency, "Latency %f\n", delta);

  unsigned checkInterval = 1000;
  if (lastTxCount > 0 && lastRxCount > 0 && lastRxCount % checkInterval == 0) {
    if (prevRxCount > 0 && prevRxTick > 0) {
      float throughput = (float)((lastRxCount - prevRxCount) * 8 * pkt->simLength) /
                         ((float)(curTick() - prevRxTick) / 1000);
      float packetRates = (float)(lastRxCount - prevRxCount) /
                          ((float)(curTick() - prevRxTick) / 1e12);
      printf("[LOG_LOADGEN_MICA], %llu, Throughput: %.2f Gbps, Packet Rate: %.2f pps\n",
             (unsigned long long)curTick(), throughput, packetRates);
    }
    prevRxCount = lastRxCount;
    prevRxTick = curTick();
  }
  return true;
}

}  // namespace gem5
