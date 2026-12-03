#ifndef __LOAD_GENERATOR_HH__
#define __LOAD_GENERATOR_HH__

#include <pcap/pcap.h>
#include <queue>

#include "base/statistics.hh"
#include "dev/net/etherint.hh"
#include "params/LoadGeneratorPcap.hh"
#include "sim/eventq.hh"
#include "sim/sim_object.hh"

namespace gem5 {

class LoadGenPcapInt;

class LoadGeneratorPcap : public SimObject {
  // Configuration modes.
  enum class StackMode { Kernel, DPDK };
  enum class ReplayMode {
    SimpleReplay,
    ReplayAndAdjustThroughput,
    ConstThroughput
  };

 private:
  // Unique ID of this module to be used as a part of the "device"'s MAC
  // address.
  const uint8_t loadgenId;

  // General configs.
  StackMode stackMode;
  LoadGenPcapInt *interface;
  const Tick startTick;
  const Tick stopTick;
  const size_t maxPcktSize;
  const uint16_t portFilter;
  const std::string srcIP, destIP;
  ReplayMode replayMode;
  uint32_t packetRate;
  Tick incrementInterval;
  std::queue<Tick> packetSendTimes;

  // Stats for checking the loss.
  uint64_t lastRxCount;
  uint64_t lastTxCount;
  uint64_t prevRxCount = 0;
  Tick prevRxTick = 0;
  Tick lastTimeBasedTick = 0;
  uint64_t prevRxCountTime = 0;

  int count_packets;

  // NitroSketch mode.
  const bool nitrosketchMode;
  const unsigned forcePktSize;  // 0 = use pcap orig_len, >0 = force this size
  double targetBandwidth;  // Target TX bandwidth in Gbps (0 = use packetRate)
  unsigned lastSentPktLen = 0;  // Last sent packet size (for IPG calculation)
  uint64_t totalTxBytes = 0;
  uint64_t totalRxBytes = 0;
  uint64_t prevTxBytes = 0;
  uint64_t prevTxCount = 0;
  Tick prevTxTick = 0;

  // Pcap related configuration.
  std::string pcapFilename;
  std::string pcapBasePath;   // base path without trailing number
  int pcapCurrentPart;        // current part index
  int pcapMaxParts;           // max number of parts (0 = unlimited)
  pcap_t *pcap_h;

  // Open the next pcap part file. Returns true on success.
  bool openNextPcapPart();

  // Scheduling events.
  EventFunctionWrapper sendPacketEvent;
  EventFunctionWrapper checkLossEvent;

  struct LoadGeneratorPcapStats : public statistics::Group {
    LoadGeneratorPcapStats(statistics::Group *parent);
    statistics::Scalar sentPackets;
    statistics::Scalar recvPackets;
    statistics::Histogram latency;
  } loadGeneratorPcapStats;

  // Scheduling event callbacks.
  void sendPacket();
  void checkLoss();
  Tick frequency();
  Tick bwBasedGap(unsigned pkt_len) const;
  void endTest() const;

  // Incapsulate packet into Ethernet frame.
  void buildEthernetHeader(EthPacketPtr ethpacket) const;

  // inline Tick pckt_freq() const { return 1e12 / packetRate; }

 public:
  LoadGeneratorPcap(const LoadGeneratorPcapParams &p);
  ~LoadGeneratorPcap();

  Port &getPort(const std::string &if_name, PortID idx);
  void startup();

  bool processRxPkt(EthPacketPtr pkt);
};

class LoadGenPcapInt : public EtherInt {
 private:
  LoadGeneratorPcap *dev;

 public:
  LoadGenPcapInt(const std::string &name, LoadGeneratorPcap *d)
      : EtherInt(name), dev(d) {}

  virtual bool recvPacket(EthPacketPtr pkt) { return dev->processRxPkt(pkt); }
  virtual void sendDone() { return; }
};

}  // namespace gem5

#endif  // __LOAD_GENERATOR_HH__
