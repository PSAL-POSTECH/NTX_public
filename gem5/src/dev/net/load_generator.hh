#ifndef __LOAD_GENERATOR_HH__
#define __LOAD_GENERATOR_HH__

#include <queue>
#include <vector>

#include "params/LoadGenerator.hh"
#include "dev/net/etherint.hh"
#include "sim/sim_object.hh"
#include "base/statistics.hh"
#include "sim/eventq.hh"

namespace gem5
{
    class LoadGenInt;

    class LoadGenerator : public SimObject
    {

        enum class Mode { Static, Increment, Burst};

        private:

            static constexpr unsigned MACHeaderSize = 14;
            Mode loadgenMode;
            LoadGenInt *interface;
            void sendPacket();
            void checkLoss();
            Tick frequency();
            void endTest();
            const uint8_t loadgenId;
            unsigned packetSize;
            uint64_t packetRate;
            const Tick startTick;
            const Tick stopTick;
            const unsigned checkLossInterval;
            Tick incrementInterval;
            Tick burstWidth;
            Tick burstGap;
            Tick burstStartTick;
            uint64_t lastRxCount;
            uint64_t lastTxCount;
            EventFunctionWrapper sendPacketEvent;
            EventFunctionWrapper checkLossEvent;
            uint64_t prevRxCount = 0;
            Tick prevRxTick = 0;
            bool nicmemEnable;
            std::queue<Tick> packetSendTimes;

            // ---- piecewise-constant rate schedule ----
            // Disabled when schedDurationsNs is empty; Static mode only.
            std::vector<uint64_t> schedDurationsNs; // per-segment duration (ns)
            std::vector<uint64_t> schedRates;       // per-segment rate (pps, 0 = pause)
            bool schedRepeat;
            bool schedEnabled;
            size_t schedIndex;
            EventFunctionWrapper schedAdvanceEvent;
            void advanceSchedule();

            // ---- fixed-interval TX/RX timeline log ----
            uint64_t statsIntervalNs;  // 0 = disabled
            EventFunctionWrapper statsIntervalEvent;
            void dumpIntervalStats();
            uint64_t totalTxCount = 0; // cumulative, never reset (observer only)
            uint64_t totalRxCount = 0;
            uint64_t intervalPrevTx = 0;
            uint64_t intervalPrevRx = 0;

            // ---- Reduce-scatter iteration latency measurement ----
            uint64_t rsDatasetSize;       // dataset size in bytes (0 = disabled)
            uint64_t rsWarmupPackets;     // number of warmup packets to skip
            uint64_t rsPktsPerIter;       // packets per iteration = rsDatasetSize / packetSize
            uint64_t rsRxCountAfterWarmup; // RX count since warmup ended
            bool rsWarmupDone;            // true after warmup_packets have been received
            bool rsMeasurementActive;     // true when rs measurement is enabled

            // Per-iteration tracking
            Tick rsIterFirstSendTick;     // send timestamp of first pkt in current iteration
            Tick rsIterLastRecvTick;      // recv tick of last pkt in current iteration
            uint64_t rsIterCount;         // number of completed iterations

            // Store per-iteration latencies for summary
            std::vector<double> rsIterLatencies;  // in nanoseconds

            // Per-packet outlier detection (auto-threshold from seed samples)
            static constexpr uint64_t RS_PKT_SEED_COUNT = 64;
            static constexpr double RS_PKT_OUTLIER_MULTIPLIER = 5.0;
            std::vector<double> rsPktSeedLatencies; // first N packet latencies for calibration
            double rsPktOutlierThreshold;           // ns, 0 = not yet determined
            uint64_t rsOutlierPktCount;             // number of outlier packets skipped

            struct LoadGeneratorStats : public statistics::Group
            {
                LoadGeneratorStats(statistics::Group *parent);
                statistics::Scalar sentPackets;
                statistics::Scalar recvPackets;
            } loadGeneratorStats;
                        
        public:
            LoadGenerator(const LoadGeneratorParams &p);
            Port & getPort(const std::string &if_name, PortID idx);
            void buildPacket(EthPacketPtr ethpacket);
            void startup();
            bool processRxPkt(EthPacketPtr pkt);
    };

    class LoadGenInt : public EtherInt
    {
        private:
            LoadGenerator* dev;

        public: 
            LoadGenInt(const std::string &name, LoadGenerator *d)
                : EtherInt(name), dev(d)
            { }

            virtual bool recvPacket(EthPacketPtr pkt) { return dev->processRxPkt(pkt); }
            virtual void sendDone() { return; }
    }; 
}
#endif // __LOAD_GENERATOR_HH__