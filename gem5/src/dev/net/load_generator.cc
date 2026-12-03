#include "dev/net/load_generator.hh"
#include <algorithm>
#include <inttypes.h>
#include "sim/sim_exit.hh"
#include <netinet/in.h>
#include "base/logging.hh"
#include "base/trace.hh"
#include "debug/LoadgenDebug.hh"
#include "debug/LoadgenLatency.hh"
#include "base/ntx_log.hh"

#define printf(...) ::gem5::ntxLogPrintf(__VA_ARGS__)


namespace gem5
{
    LoadGenerator::LoadGeneratorStats::LoadGeneratorStats(statistics::Group *parent)
        : statistics::Group(parent, "LoadGenerator"),
        ADD_STAT(sentPackets, statistics::units::Count::get(), "Number of Generated Packets"),
        ADD_STAT(recvPackets, statistics::units::Count::get(), "Number of Recieved Packets")
        {
            sentPackets.precision(0);
            recvPackets.precision(0);
        }


    LoadGenerator::LoadGenerator(const LoadGeneratorParams &p) : SimObject(p), loadgenId(p.loadgen_id), packetSize(p.packet_size), packetRate(p.packet_rate), 
    startTick(p.start_tick), stopTick(p.stop_tick), checkLossInterval(5000), incrementInterval(5e+8/(packetSize*8)),// Whats a good value for this?
    burstWidth(p.burst_width), burstGap(p.burst_gap), burstStartTick(0),
    lastRxCount(0), lastTxCount(0),
    sendPacketEvent([this]{sendPacket();}, name()), checkLossEvent([this]{checkLoss();}, name()),
    // schedAdvanceEvent runs after all default-priority events on the same
    // tick: a send or stats dump landing exactly on a segment boundary
    // belongs to the closing segment, not the next one.
    schedAdvanceEvent([this]{advanceSchedule();}, name(), false, Event::Default_Pri + 1),
    statsIntervalEvent([this]{dumpIntervalStats();}, name()),
    loadGeneratorStats(this)
    {
        if (p.mode == "Static")
            loadgenMode = Mode::Static;
        else if (p.mode == "Increment")
            loadgenMode = Mode::Increment;
        else if (p.mode == "Burst")
            loadgenMode = Mode::Burst;
        else
            fatal("LoadGenerator %d: unknown mode '%s' "
                  "(expected Static, Increment, or Burst)",
                  loadgenId, p.mode.c_str());

        nicmemEnable = p.nicmem_enable;
        if (nicmemEnable) {
            printf("LoadGenerator %d: NicMem mode enabled, using queue-based latency measurement\n", loadgenId);
        }

        // Reduce-scatter iteration measurement
        rsDatasetSize = p.rs_dataset_size;
        rsWarmupPackets = p.rs_warmup_packets;
        rsMeasurementActive = (rsDatasetSize > 0);

        if (rsMeasurementActive) {
            rsPktsPerIter = rsDatasetSize / packetSize;
            if (rsPktsPerIter == 0) rsPktsPerIter = 1;
            printf("LoadGenerator %d: RS iteration measurement enabled. "
                   "dataset_size=%lu, pkt_size=%u, pkts_per_iter=%lu, warmup=%lu\n",
                   loadgenId, rsDatasetSize, packetSize, rsPktsPerIter, rsWarmupPackets);
        } else {
            rsPktsPerIter = 0;
        }
        rsRxCountAfterWarmup = 0;
        rsWarmupDone = false;
        rsIterFirstSendTick = 0;
        rsIterLastRecvTick = 0;
        rsIterCount = 0;
        rsPktOutlierThreshold = 0;
        rsOutlierPktCount = 0;

        // Piecewise-constant rate schedule (disabled when empty)
        schedDurationsNs = p.rate_schedule_durations;
        schedRates = p.rate_schedule_rates;
        schedRepeat = p.rate_schedule_repeat;
        schedIndex = 0;
        schedEnabled = !schedDurationsNs.empty();
        if (schedEnabled) {
            fatal_if(schedDurationsNs.size() != schedRates.size(),
                     "LoadGenerator %d: rate_schedule_durations (%zu) and "
                     "rate_schedule_rates (%zu) must have the same length",
                     loadgenId, schedDurationsNs.size(), schedRates.size());
            fatal_if(loadgenMode != Mode::Static,
                     "LoadGenerator %d: rate schedule requires Static mode "
                     "(Increment/Burst mutate the rate themselves)", loadgenId);
            for (size_t i = 0; i < schedDurationsNs.size(); i++) {
                fatal_if(schedDurationsNs[i] == 0,
                         "LoadGenerator %d: rate schedule segment %zu has zero duration",
                         loadgenId, i);
            }
            printf("LoadGenerator %d: rate schedule enabled, %zu segments, repeat=%d\n",
                   loadgenId, schedRates.size(), (int)schedRepeat);
        }

        // Fixed-interval TX/RX timeline log (0 = disabled)
        statsIntervalNs = p.stats_interval_ns;

        LoadGenerator::interface = new LoadGenInt("interface", this);
    }

    Tick LoadGenerator::frequency()
    {
        return (1e12/packetRate);
    }

    void LoadGenerator::startup()
    {
        if (curTick() > stopTick) return;

        const Tick sendStart =
            (curTick() > startTick) ? curTick() + 1 : startTick + 1;

        if (schedEnabled) {
            if (curTick() > startTick) {
                // Restored past startTick: schedule state is not serialized,
                // so the whole schedule re-anchors at segment 0 from here.
                printf("[LOG_LOADGEN_SCHED], %llu, %s, WARN: restored mid-run, "
                       "schedule restarts at segment 0\n",
                       (unsigned long long)curTick(), name().c_str());
            }
            schedIndex = 0;
            packetRate = schedRates[0];
            printf("[LOG_LOADGEN_SCHED], %llu, %s, segment: 0, "
                   "start_tick: %llu, rate_pps: %" PRIu64
                   ", duration_ns: %" PRIu64 "\n",
                   (unsigned long long)curTick(), name().c_str(),
                   (unsigned long long)sendStart,
                   schedRates[0], schedDurationsNs[0]);
            // Segment boundaries are anchored at the send start tick (1 tick = 1 ps).
            schedule(schedAdvanceEvent, sendStart + schedDurationsNs[0] * 1000);
            if (packetRate > 0)
                schedule(sendPacketEvent, sendStart);
        } else {
            schedule(sendPacketEvent, sendStart);
        }

        if (statsIntervalNs > 0)
            schedule(statsIntervalEvent, sendStart + statsIntervalNs * 1000);
    }

    void LoadGenerator::advanceSchedule()
    {
        if (curTick() >= stopTick) return;

        size_t next = schedIndex + 1;
        if (next >= schedRates.size()) {
            if (!schedRepeat) return; // keep the last segment's rate forever
            next = 0;
        }
        schedIndex = next;
        packetRate = schedRates[schedIndex];
        printf("[LOG_LOADGEN_SCHED], %llu, %s, segment: %zu, "
               "start_tick: %llu, rate_pps: %" PRIu64
               ", duration_ns: %" PRIu64 "\n",
               (unsigned long long)curTick(), name().c_str(), schedIndex,
               (unsigned long long)curTick(),
               schedRates[schedIndex], schedDurationsNs[schedIndex]);

        // Re-arm the send chain at the new rate so the segment boundary is
        // sharp (a pending send scheduled with the old inter-packet gap would
        // otherwise delay the new rate by up to one old-rate gap). The first
        // packet of the segment goes out at the boundary itself, so even a
        // segment shorter than one inter-packet gap sends its packet and a
        // load step is observable from the boundary tick.
        if (sendPacketEvent.scheduled())
            deschedule(sendPacketEvent);
        if (packetRate > 0)
            schedule(sendPacketEvent, curTick());

        schedule(schedAdvanceEvent, curTick() + schedDurationsNs[schedIndex] * 1000);
    }

    void LoadGenerator::dumpIntervalStats()
    {
        const uint64_t txDelta = totalTxCount - intervalPrevTx;
        const uint64_t rxDelta = totalRxCount - intervalPrevRx;
        // bits per ns == Gbps
        const double rxGbps =
            (double)(rxDelta * 8 * packetSize) / (double)statsIntervalNs;
        printf("[LOG_LOADGEN_TL], %llu, %s, tx: %" PRIu64
               ", rx: %" PRIu64 ", rate_pps: %" PRIu64 ", rx_gbps: %.3f\n",
               (unsigned long long)curTick(), name().c_str(),
               txDelta, rxDelta, packetRate, rxGbps);
        intervalPrevTx = totalTxCount;
        intervalPrevRx = totalRxCount;
        if (curTick() < stopTick)
            schedule(statsIntervalEvent, curTick() + statsIntervalNs * 1000);
    }

    Port & LoadGenerator::getPort(const std::string &if_name, PortID idx)
    {
        return *interface;
    }

    void LoadGenerator::buildPacket(EthPacketPtr ethpacket)
    {
        // Build Packet header
        // DSTMAC 6 | SRCMAC 6 | LENGTH 2 | DATA
        uint8_t dst_mac[6] = {0x00, 0x90, 0x00, 0x00, 0x00, 0x01 + loadgenId}; // Use paired NIC's MAC
        uint8_t src_mac[6] = {0x00, 0x80, 0x00, 0x00, 0x00, 0x01 + loadgenId};

        uint16_t size = ethpacket->length;

        if(1 != htons(1)) size = htons(size);

        uint8_t head[MACHeaderSize];
        memcpy(head, dst_mac, 6);
        memcpy(head + 6, src_mac, 6);
        memcpy(head + 12, &size, 2);
        memcpy(ethpacket->data, head, MACHeaderSize);
        uint64_t timeStamp = gem5::curTick();
        memcpy(&(ethpacket->data[MACHeaderSize]), &timeStamp, sizeof(uint64_t));

        ethpacket->rxMadeTick = gem5::curTick();
    }

    void LoadGenerator::sendPacket()
    {
        if (loadGeneratorStats.sentPackets.value() == 0) {
            printf("Load Generator %d Started at %lu \n", loadgenId, curTick());
        }
        loadGeneratorStats.sentPackets++;
        lastTxCount++;
        totalTxCount++;

        EthPacketPtr txPacket = std::make_shared<EthPacketData>(packetSize);
        txPacket->length = packetSize;
        buildPacket(txPacket);
        interface->sendPacket(txPacket);

        if (nicmemEnable) {
            packetSendTimes.push(curTick());
        }
        
        if (curTick() < stopTick)
        {
            if (loadgenMode == Mode::Increment)
            {
                if (lastTxCount == checkLossInterval)
                    // allow enough time for any in flight packets to be recieved
                    schedule(checkLossEvent, curTick() + 100000000);
                else
                    schedule(sendPacketEvent, curTick() + frequency());
            } else if (loadgenMode == Mode::Static)
            {
                schedule(sendPacketEvent, curTick() + frequency());
            } else if (loadgenMode == Mode::Burst)
            {
                if (curTick() - burstStartTick > burstWidth)
                    {
                        burstStartTick = curTick() + burstGap;
                        DPRINTF(LoadgenDebug, "Burst Ended, next Burst Starts at %lu \n", burstStartTick);
                        schedule(sendPacketEvent, burstStartTick);
                    }
                else 
                    schedule(sendPacketEvent, curTick() + frequency());
            }
        }
    }

    void LoadGenerator::checkLoss()
    {
        if (lastTxCount - lastRxCount < 10)
        {
            packetRate = packetRate + incrementInterval;
            schedule(sendPacketEvent, curTick() + frequency());
            DPRINTF(LoadgenDebug, "Rate Incremented, now sending packets at %lu \n", packetRate);
            DPRINTF(LoadgenDebug, "Rx %lu, Tx %lu \n", lastRxCount, lastTxCount);
        }
        else
        {
            if ((packetRate - incrementInterval) < packetRate)
                packetRate = packetRate - incrementInterval;
            
            // add extra delay to prevent previouse loss from affecting results
            schedule(sendPacketEvent, curTick() + frequency() + 100000000);
            DPRINTF(LoadgenDebug, "Loss Detected, now sending packets at %lu \n", packetRate);
            DPRINTF(LoadgenDebug, "Rx %lu, Tx %lu \n", lastRxCount, lastTxCount);
        }
            lastTxCount = 0;
            lastRxCount = 0;
    }

    void LoadGenerator::endTest()
    {
        exitSimLoop("m5_exit by loadgen End Simulator.", 0, curTick(), 0, true);
    }

    bool LoadGenerator::processRxPkt(EthPacketPtr pkt)
    {
        loadGeneratorStats.recvPackets++;
        lastRxCount++;
        totalRxCount++;

        uint64_t sendTick;
        if (nicmemEnable) {
            // NicMem mode: packet data may be dummy, use FIFO queue instead
            if (packetSendTimes.size() > 0) {
                sendTick = packetSendTimes.front();
                packetSendTimes.pop();
            } else {
                sendTick = gem5::curTick(); // fallback
            }
        } else {
            // Normal mode: read timestamp embedded in packet payload
            memcpy(&sendTick, &(pkt->data[MACHeaderSize]), sizeof(uint64_t));
        }

        float delta = float((gem5::curTick() - sendTick))/10.0e8;
        DPRINTF(LoadgenLatency, "Latency %f\n", delta);

        // ---- Reduce-scatter iteration latency measurement ----
        if (rsMeasurementActive) {
            if (!rsWarmupDone) {
                if (lastRxCount >= rsWarmupPackets) {
                    rsWarmupDone = true;
                    rsRxCountAfterWarmup = 0;
                    printf("[RS_LATENCY], %llu, WARMUP_DONE, warmup_packets=%lu\n",
                           curTick(), rsWarmupPackets);
                }
            }

            if (rsWarmupDone) {
                // Per-packet outlier detection using packet-embedded timestamp
                double pktLatencyNs = (double)(gem5::curTick() - sendTick) / 1000.0;

                // Seed phase: collect first N packet latencies to calibrate threshold
                if (rsPktOutlierThreshold == 0) {
                    rsPktSeedLatencies.push_back(pktLatencyNs);
                    if (rsPktSeedLatencies.size() == RS_PKT_SEED_COUNT) {
                        std::vector<double> sorted(rsPktSeedLatencies);
                        std::sort(sorted.begin(), sorted.end());
                        double median = sorted[RS_PKT_SEED_COUNT / 2];
                        rsPktOutlierThreshold = median * RS_PKT_OUTLIER_MULTIPLIER;
                        printf("[RS_LATENCY], %llu, PKT_OUTLIER_THRESHOLD_SET, "
                               "median_ns=%.2f, threshold_ns=%.2f (%.1fx)\n",
                               curTick(), median, rsPktOutlierThreshold,
                               RS_PKT_OUTLIER_MULTIPLIER);
                    }
                }

                // Skip outlier packets entirely (don't count toward iteration)
                if (rsPktOutlierThreshold > 0 && pktLatencyNs > rsPktOutlierThreshold) {
                    rsOutlierPktCount++;
                    DPRINTF(LoadgenLatency, "[RS_LATENCY] OUTLIER_PKT skipped, "
                            "pkt_latency_ns=%.2f, threshold_ns=%.2f, total_outliers=%lu\n",
                            pktLatencyNs, rsPktOutlierThreshold, rsOutlierPktCount);
                } else {
                    // Normal packet: count toward iteration
                    rsRxCountAfterWarmup++;
                    uint64_t posInIter = ((rsRxCountAfterWarmup - 1) % rsPktsPerIter);

                    if (posInIter == 0) {
                        // First packet of a new iteration
                        rsIterFirstSendTick = sendTick;
                    }

                    if (posInIter == rsPktsPerIter - 1) {
                        // Last packet of this iteration
                        rsIterLastRecvTick = gem5::curTick();
                        rsIterCount++;

                        double latency_ns = (double)(rsIterLastRecvTick - rsIterFirstSendTick) / 1000.0;
                        double latency_us = latency_ns / 1000.0;
                        double eff_bw_gbps = ((double)rsDatasetSize * 8.0) /
                                             (double)(rsIterLastRecvTick - rsIterFirstSendTick) * 1000.0;

                        rsIterLatencies.push_back(latency_ns);

                        printf("[RS_LATENCY], %llu, ITER=%lu, latency_ns=%.2f, latency_us=%.4f, "
                               "eff_bw_gbps=%.2f, dataset_size=%lu, pkts_per_iter=%lu, "
                               "outlier_pkts_total=%lu\n",
                               curTick(), rsIterCount, latency_ns, latency_us,
                               eff_bw_gbps, rsDatasetSize, rsPktsPerIter,
                               rsOutlierPktCount);
                    }
                }
            }
        }

        // Print the current Rx and Tx counts to calculate the loss
        if (lastTxCount > 0 && lastRxCount > 0 && lastRxCount % checkLossInterval == 0)
        {
            // Calculate the throughput using prevRxCount & prevRxTick
            if (prevRxCount > 0 && prevRxTick > 0)
            {
                float throughput = (float)((lastRxCount - prevRxCount)*8*packetSize) / ((float)(curTick() - prevRxTick) / 1000);
                printf("[LOG_LOADGEN], %llu, Throughput: %.2f Gbps\n", 
                       curTick(), throughput);
                float loss = ((float)(lastTxCount - lastRxCount) / (float)lastTxCount) * 100.0;

            }
            prevRxCount = lastRxCount;
            prevRxTick = curTick();
        }
        return true;
    }
}