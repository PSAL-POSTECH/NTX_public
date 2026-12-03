/*
 * SMMU TBU/TCU-like address-translation model. See dta_tbu_model.hh.
 *
 * The translation caches reuse gem5's upstream SMMUv3 cache classes unmodified.
 * All addresses are used as a PA-as-IOVA proxy (single bare-metal DPDK context:
 * sid=ssid=asid=vmid=0, stage=1). uTLB/MTLB tags are page-granular (vaMask =
 * page mask); walk-cache tags are level-granular region masks.
 */

#include "mem/cache/dta_tbu_model.hh"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>

#include "base/logging.hh"
#include "sim/core.hh"

namespace gem5
{

namespace
{
// Bound on the pendingWalk map: once exceeded, all completed walks are resolved
// (cache-filled and erased). Only in-flight walks then remain.
constexpr size_t kPendingWalkPruneThreshold = 4096;
} // anonymous namespace

DTATBUModel::DTATBUStats::DTATBUStats(statistics::Group *parent,
                                     const std::string &name)
    : statistics::Group(parent, name.c_str()),
      ADD_STAT(tbuStallTicks, statistics::units::Tick::get(),
               "Total translation stall charged (ticks)"),
      ADD_STAT(tcuWalks, statistics::units::Count::get(),
               "Number of page-table walks issued"),
      ADD_STAT(tcuMergedWalks, statistics::units::Count::get(),
               "Misses merged into an in-flight walk (TBU hazarding)"),
      ADD_STAT(tcuWalkQueueTicks, statistics::units::Tick::get(),
               "Sum of walker queue waits (ticks)"),
      ADD_STAT(tcuWalkQueueTicksMax, statistics::units::Tick::get(),
               "Max single walker queue wait (ticks)"),
      ADD_STAT(tbuLookupPortBusyTicks, statistics::units::Tick::get(),
               "MTLB lookup-port busy time (ticks)"),
      ADD_STAT(tbuConflictMisses, statistics::units::Count::get(),
               "MTLB conflict misses (set full while total capacity free)"),
      ADD_STAT(tcuWalkDepthHist, statistics::units::Count::get(),
               "Walk depth k histogram (index 0 = TBU hit; i = i memory accesses)"),
      ADD_STAT(tbuHazardGates, statistics::units::Count::get(),
               "Non-marked window lines gated behind an in-flight walk (TBU hazarding)"),
      ADD_STAT(tbuHazardGateTicks, statistics::units::Tick::get(),
               "Total hazard-gating wait charged to non-marked lines (ticks)"),
      ADD_STAT(tbuXlateSlotWaits, statistics::units::Count::get(),
               "Consults that queued for a TBU transaction slot (xlate_slots full)"),
      ADD_STAT(tbuXlateSlotWaitTicks, statistics::units::Tick::get(),
               "Total TBU transaction-slot admission wait (ticks)")
{
    using namespace statistics;
    tcuWalkDepthHist.init(5).flags(pdf);
    tcuWalkDepthHist.subname(0, "hit");
    tcuWalkDepthHist.subname(1, "k1");
    tcuWalkDepthHist.subname(2, "k2");
    tcuWalkDepthHist.subname(3, "k3");
    tcuWalkDepthHist.subname(4, "k4");
}

DTATBUModel::DTATBUModel(const DTATBUModelParams &p,
                         statistics::Group *statsParent,
                         const std::string &name)
    : pageSizeBytes(p.pageSizeBytes),
      pageMask(~(Addr(p.pageSizeBytes) - 1)),
      numWalkers(std::max(1u, p.walkers)),
      stats(statsParent, name)
{
    const Tick nsTicks = sim_clock::as_int::ns;
    utlbHit     = (Tick)(p.utlbHitNs * nsTicks + 0.5);
    mtlbHit     = (Tick)(p.mtlbHitNs * nsTicks + 0.5);
    tmem        = (Tick)(p.tmemNs * nsTicks + 0.5);
    tcuHop      = (Tick)(p.tcuHopNs * nsTicks + 0.5);
    fixedWalk   = (p.fixedWalkNs > 0.0) ? (Tick)(p.fixedWalkNs * nsTicks + 0.5) : 0;
    warmupTicks = (Tick)(p.warmupNs * nsTicks + 0.5);
    lookupPortPeriod =
        (p.lookupGhz > 0.0) ? (Tick)((double)nsTicks / p.lookupGhz + 0.5) : 0;
    disableMerge = p.disableMerge;
    hitPipelined = p.hitPipelined;

    // log2(pageSizeBytes) for canonVa. Page size must be a power of two.
    pageShift = 0;
    for (uint64_t ps = p.pageSizeBytes; ps > 1; ps >>= 1)
        pageShift++;
    if ((Addr(1) << pageShift) != Addr(p.pageSizeBytes))
        fatal("DTATBUModel: tbu-page-size-bytes (%llu) must be a power of two\n",
              (unsigned long long)p.pageSizeBytes);

    // ARM 4 KB translation granule: each table level covers 9 more VA bits than the
    // level below. The leaf sits at the level whose block size == the page size:
    //   4 KB (shift 12) -> L3, 2 MB (shift 21) -> L2, 1 GB (shift 30) -> L1.
    // leafLevel = 3 - (pageShift - 12) / 9.
    if (pageShift < 12 || (pageShift - 12) % 9 != 0 || pageShift > 30)
        fatal("DTATBUModel: tbu-page-size-bytes (%llu) must be one of "
              "4096 (4 KB), 2097152 (2 MB) or 1073741824 (1 GB)\n",
              (unsigned long long)p.pageSizeBytes);
    leafLevel = 3 - (pageShift - 12) / 9;

    // 0 entries = that cache disabled (always miss) -- the section 7.2 degenerate-
    // equivalence recipe (utlb=mtlb=walkcache=0 -> every window-start consult pays
    // the fixed walk latency). The SMMUv3 classes fatal on 0 entries, so a disabled
    // cache is simply not constructed (nullptr) and all its uses are guarded.

    // uTLB: fully associative (associativity = entries).
    utlb = (p.utlbEntries > 0)
        ? new SMMUTLB(p.utlbEntries, p.utlbEntries, "rr", &stats, "utlb")
        : nullptr;
    // MTLB: set-associative. Replacement = "rand" -- a DELIBERATE deviation from
    // the gem5 SMMUv3 default ("rr"): the MMU-600 TRM explicitly states random
    // replacement for the TBU main TLB (handoff section 2.7, [FACT viii-b]).
    // mtlbAssoc==0 => fully associative (E3b A/B); the SMMUv3 class treats
    // associativity 0 as fully associative.
    mtlb = (p.mtlbEntries > 0)
        ? new ARMArchTLB(p.mtlbEntries, p.mtlbAssoc, "rand", &stats)
        : nullptr;

    // Walk cache: stage-1 only. L0/L1 fixed small, L2 = walkcacheEntries (the
    // dominant level for the 4 KB config); leaf L3 and all stage-2 levels are
    // size 0 and are never looked up (leaf is the TBU's job, section 2.2).
    const unsigned wcAssoc = 4;
    auto roundUp = [](unsigned v, unsigned a) {
        return v == 0 ? a : ((v + a - 1) / a) * a;
    };
    if (p.walkcacheEntries > 0) {
        // Level sizes follow the gem5 SMMUv3 defaults (walk_S1L0=4, walk_S1L1=28,
        // walk_S1L2=348 -> the walkcacheEntries knob, walk_assoc=4, policy rr).
        // Deviation: L3 (leaf) = 0 by design -- leaf entries are the TBU TLBs'
        // job here (gem5 keeps a small walk_S1L3=4); stage-2 all 0 (stage-1 only).
        std::array<unsigned, 2 * WALK_CACHE_LEVELS> wcSizes;
        wcSizes.fill(0);
        wcSizes[0] = 4;                                  // stage-1 L0 (= walk_S1L0)
        wcSizes[1] = 28;                                 // stage-1 L1 (= walk_S1L1)
        wcSizes[2] = roundUp(p.walkcacheEntries, wcAssoc); // stage-1 L2 (= walk_S1L2)
        wcSizes[3] = 0;                                  // stage-1 L3 leaf (unused)
        wc = new WalkCache(wcSizes, wcAssoc, "rr", &stats);
    } else {
        wc = nullptr;   // disabled: every walk is a full k = leafLevel+1 walk
    }

    walkerBusyUntil.assign(numWalkers, 0);

    // TBU outstanding-translation slots (gem5 SMMUv3 xlate_slots). Empty vector =
    // unlimited (0). Binding exactly where the E2/E4 4KB regimes probe: at 1600
    // Gbps a 4KB page's 16 windows all hazard-hold slots for the walk duration,
    // so demand ~38 slots/direction warm and >64 loaded/full-duplex.
    xlateBusyUntil.assign(p.xlateSlots, 0);

    // MTLB conflict shadow (stats-only mirror of the set structure).
    mtlbEffAssoc = (p.mtlbAssoc == 0) ? p.mtlbEntries : p.mtlbAssoc;
    if (mtlbEffAssoc == 0)
        mtlbEffAssoc = 1;
    mtlbNumSets  = std::max(1u, p.mtlbEntries / mtlbEffAssoc);
    mtlbCapacity = p.mtlbEntries;
    mtlbShadow.assign(mtlbNumSets, std::deque<Addr>());
}

DTATBUModel::~DTATBUModel()
{
    delete utlb;
    delete mtlb;
    delete wc;
}

Addr
DTATBUModel::levelMask(unsigned level) const
{
    // ARM 4 KB translation granule region sizes:
    //   L0 = 512 GB (bit 39), L1 = 1 GB (bit 30), L2 = 2 MB (bit 21), L3 = 4 KB (bit 12)
    static const unsigned lsb[WALK_CACHE_LEVELS] = {39, 30, 21, 12};
    return ~((Addr(1) << lsb[level]) - 1);
}

void
DTATBUModel::insertUtlb(Addr cv)
{
    if (!utlb)      // disabled (0 entries)
        return;
    // cv is the canonicalised (4 KB-granular) VA; tag mask is 4 KB in canon space.
    const Addr canonMask = ~Addr(0xFFF);
    SMMUTLB::Entry e;
    e.valid = true;
    e.prefetched = false;
    e.lastUsed = 0;
    e.sid = 0; e.ssid = 0;
    e.va = cv; e.vaMask = canonMask;
    e.asid = 0; e.vmid = 0;
    e.pa = cv; e.permissions = 0;
    utlb->store(e, SMMUTLB::ALLOC_ANY_WAY);
}

void
DTATBUModel::insertMtlb(Addr cv)
{
    if (!mtlb)      // disabled (0 entries)
        return;
    const Addr canonMask = ~Addr(0xFFF);
    ARMArchTLB::Entry e;
    e.valid = true;
    e.lastUsed = 0;
    e.va = cv; e.vaMask = canonMask;
    e.asid = 0; e.vmid = 0;
    e.pa = cv; e.permissions = 0;
    mtlb->store(e);
    mtlbShadowInsert(cv);
}

void
DTATBUModel::mtlbShadowInsert(Addr cv)
{
    // Mirror ARMArchTLB::pickSetIdx on the canon VA (asid==vmid==0): (cv>>12)%numSets.
    const size_t idx = (size_t)(cv >> 12) % mtlbNumSets;
    auto &s = mtlbShadow[idx];
    for (auto it = s.begin(); it != s.end(); ++it) {
        if (*it == cv) {            // already resident: refresh, not a new insert
            s.erase(it);
            s.push_back(cv);
            return;
        }
    }
    if (s.size() < mtlbEffAssoc) {
        s.push_back(cv);
        mtlbTotalValid++;
    } else {
        // Set is full. If the whole MTLB is not yet full, this eviction happens
        // despite free capacity elsewhere -> a conflict miss (section 2.5).
        if (mtlbTotalValid < mtlbCapacity)
            stats.tbuConflictMisses++;
        s.pop_front();
        s.push_back(cv);
    }
}

unsigned
DTATBUModel::computeWalkDepth(Addr addr)
{
    if (!wc)        // walk cache disabled (0 entries): always a full walk
        return leafLevel + 1;
    // Probe the walk cache from the deepest non-leaf level upward; k = number of
    // memory accesses remaining below the deepest hit (section 2.2 [v3]).
    int deepestHit = -1;
    for (int level = (int)leafLevel - 1; level >= 0; level--) {
        if (wc->lookup(addr, levelMask((unsigned)level), 0, 0,
                       /*stage*/1, (unsigned)level, /*updStats*/true)) {
            deepestHit = level;
            break;
        }
    }
    const int k = (int)leafLevel - deepestHit;   // deepestHit == -1 -> leafLevel + 1

    // Insert the non-leaf levels that were fetched (those below the deepest hit).
    for (int level = deepestHit + 1; level <= (int)leafLevel - 1; level++) {
        WalkCache::Entry e;
        e.valid = true;
        e.lastUsed = 0;
        e.va = addr;
        e.vaMask = levelMask((unsigned)level);
        e.asid = 0; e.vmid = 0;
        e.stage = 1; e.level = (unsigned)level;
        e.leaf = false;
        e.pa = addr; e.permissions = 0;
        wc->store(e);
    }
    return (unsigned)k;
}

void
DTATBUModel::fillOnMiss(Addr addr)
{
    // Warmup path: perform the lookups (so the caches fill) but charge nothing.
    const Addr cv = canonVa(addr);
    if (utlb && utlb->lookup(0, 0, cv, /*updStats*/true))
        return;
    if (mtlb && mtlb->lookup(cv, 0, 0, /*updStats*/true)) {
        insertUtlb(cv);
        return;
    }
    computeWalkDepth(addr);
    insertUtlb(cv);
    insertMtlb(cv);
}

void
DTATBUModel::resolveCompletedWalks(Tick now)
{
    // Fill the caches for every completed in-flight walk and drop it from the map,
    // leaving only still-running walks. Called opportunistically to bound memory.
    // The map key is the real page address; feed the caches its canonicalised VA.
    for (auto it = pendingWalk.begin(); it != pendingWalk.end();) {
        if (it->second <= now) {
            insertUtlb(canonVa(it->first));
            insertMtlb(canonVa(it->first));
            it = pendingWalk.erase(it);
        } else {
            ++it;
        }
    }
}

Tick
DTATBUModel::hazardWait(Addr addr, Tick now)
{
    // Non-marked lines of a granularity window: stall behind an in-flight walk of
    // their page (TBU hazarding) without consuming a lookup-port slot, a walker,
    // or a walk stat -- those were all charged by the marked line's consult().
    // --tcu-disable-merge disables hazarding entirely (flat-Delta A/B): pendingWalk
    // then only serves the deferred TLB fill.
    if (disableMerge || pendingWalk.empty())
        return 0;
    auto it = pendingWalk.find(pageOf(addr));
    if (it == pendingWalk.end() || it->second <= now)
        return 0;
    const Tick wait = it->second - now;
    stats.tbuHazardGates++;
    stats.tbuHazardGateTicks += wait;
    return wait;
}

Tick
DTATBUModel::consult(Addr addr, Tick now)
{
    if (!warmupAnchored) {
        warmupUntil = now + warmupTicks;
        warmupAnchored = true;
    }
    // Warmup window: penalty-free fill, no contention/timing state touched.
    if (now < warmupUntil) {
        fillOnMiss(addr);
        return 0;
    }

    // TBU transaction-slot admission (gem5 SMMUv3 xlate_slots): every transaction
    // (one per G-window consult) holds a slot from TBU entry until its translation
    // resolves -- a hit for Delta_hit, a miss (fresh OR hazard-merged) until the
    // walk response returns. When all slots are busy, admission queues: the whole
    // TBU-internal path below is evaluated as of the admission time.
    Tick admit = now;
    size_t slotIdx = 0;
    if (!xlateBusyUntil.empty()) {
        for (size_t i = 1; i < xlateBusyUntil.size(); i++)
            if (xlateBusyUntil[i] < xlateBusyUntil[slotIdx])
                slotIdx = i;
        admit = std::max(now, xlateBusyUntil[slotIdx]);
        if (admit > now) {
            stats.tbuXlateSlotWaits++;
            stats.tbuXlateSlotWaitTicks += admit - now;
            stats.tbuStallTicks += admit - now;   // body adds only its own delta
        }
    }

    const Tick delta = consultAtTBU(addr, admit);

    if (!xlateBusyUntil.empty())
        xlateBusyUntil[slotIdx] = admit + delta;   // slot held until resolution

    return (admit - now) + delta;
}

Tick
DTATBUModel::consultAtTBU(Addr addr, Tick now)
{
    const Addr pv = pageOf(addr);       // real page address (pendingWalk key)
    const Addr cv = canonVa(addr);      // canonicalised VA for uTLB/MTLB indexing

    // Resolve THIS page's walk if it has completed (lazy cache fill) so the
    // lookups below see the freshly translated page.
    {
        auto pit = pendingWalk.find(pv);
        if (pit != pendingWalk.end() && pit->second <= now) {
            insertUtlb(cv);
            insertMtlb(cv);
            pendingWalk.erase(pit);
        }
    }
    if (pendingWalk.size() > kPendingWalkPruneThreshold)
        resolveCompletedWalks(now);

    // 1. uTLB lookup (every consult == one translation demand).
    if (utlb && utlb->lookup(0, 0, cv, /*updStats*/true)) {
        stats.tcuWalkDepthHist[0]++;
        // Pipelined hits (default): the lookup overlaps the burst egress
        // pipeline (LTI; TRM: pipelined MTLB) -> no issue stall. Serialized
        // accounting (--tbu-hit-serialized) charges gem5's utlb_lat (1 cyc).
        const Tick delta = hitPipelined ? 0 : utlbHit;
        stats.tbuStallTicks += delta;
        return delta;
    }

    // 2. uTLB miss -> the MTLB lookup occupies the shared lookup port. Only the
    //    queue wait (when the port is saturated) is charged as stall (section 2.1a);
    //    the base 1-cycle lookup is throughput, not latency.
    Tick portStart = now;
    if (lookupPortPeriod > 0) {
        portStart = std::max(now, lookupPortBusyUntil);
        lookupPortBusyUntil = portStart + lookupPortPeriod;
        stats.tbuLookupPortBusyTicks += lookupPortPeriod;
    }
    const Tick portWait = portStart - now;

    // 3. MTLB lookup.
    if (mtlb && mtlb->lookup(cv, 0, 0, /*updStats*/true)) {
        insertUtlb(cv);                       // refill uTLB
        stats.tcuWalkDepthHist[0]++;
        // Port QUEUE wait always charges (a backlog cannot be pipelined away);
        // the fixed lookup latency (gem5 utlb_lat + tlb_lat = 4 cyc) charges
        // only under serialized accounting.
        const Tick delta = portWait + (hitPipelined ? 0 : mtlbHit);
        stats.tbuStallTicks += delta;
        return delta;
    }

    // 4. MTLB miss -> merge with an in-flight walk, treat a walk that finished by
    //    MTLB-lookup time as translated, or issue a fresh TCU walk. The merge and
    //    the completed-by-lookup-time hit are disabled by --tcu-disable-merge (the
    //    section 7.2 flat-Delta A/B: every miss then issues an independent walk).
    const Addr leafPage = pv;
    Tick completion;
    auto pit = disableMerge ? pendingWalk.end() : pendingWalk.find(leafPage);
    if (pit != pendingWalk.end() && pit->second > portStart) {
        // In-flight walk of the same page -> TBU hazarding: wait for it, do not
        // occupy a new walker and do not count a duplicate walk (section 2.2).
        completion = pit->second;
        stats.tcuMergedWalks++;
    } else if (pit != pendingWalk.end()) {
        // Walk completed within the (now, portStart] lookup-port queue window ->
        // the translation is available by the time the MTLB lookup resolves: fill
        // and charge hit-like, rather than spuriously re-walking (finding #4).
        insertUtlb(cv);
        insertMtlb(cv);
        pendingWalk.erase(pit);
        stats.tcuWalkDepthHist[0]++;
        // Refilled by the completed walk -> behaves as an MTLB hit.
        const Tick delta = portWait + (hitPipelined ? 0 : mtlbHit);
        stats.tbuStallTicks += delta;
        return delta;
    } else {
        const unsigned k = computeWalkDepth(addr);
        const Tick walkLat = (fixedWalk > 0) ? fixedWalk : (Tick)k * tmem;
        unsigned iStar = 0;
        for (unsigned i = 1; i < numWalkers; i++)
            if (walkerBusyUntil[i] < walkerBusyUntil[iStar])
                iStar = i;
        // The miss is only KNOWN after the uTLB+MTLB lookups (gem5 utlb_lat +
        // tlb_lat = 4 cyc), then the walk request crosses the TBU->TCU link
        // (ifc_smmu_lat). This discovery time stays even under pipelined-hit
        // accounting: a transaction that cannot leave has nothing to overlap
        // with. Walker acquisition cannot start earlier -- but hop and lookup
        // OVERLAP walker queueing (a queued request travels while the walkers
        // drain).
        const Tick tcuArrival = portStart + mtlbHit + tcuHop;
        const Tick start = std::max(tcuArrival, walkerBusyUntil[iStar]);
        const Tick walkDone = start + walkLat;
        walkerBusyUntil[iStar] = walkDone;     // walker freed at walk end (not hop end)
        // TCU->TBU response hop (smmu_ifc_lat): the translation is usable at the
        // TBU (TLB fill, hazard release, stall release) only after the way back.
        completion = walkDone + tcuHop;
        // ALWAYS track the walk: pendingWalk is also the deferred TLB-fill channel
        // (the lazy resolve at the top of consult() / resolveCompletedWalks). Under
        // --tcu-disable-merge only the merge lookup above and hazardWait skip it,
        // so every overlapping miss still walks independently (flat-Delta) while
        // completed walks still refill the uTLB/MTLB.
        pendingWalk[leafPage] = completion;

        stats.tcuWalks++;
        stats.tcuWalkDepthHist[k]++;
        const Tick qWait = start - tcuArrival;   // wait attributable to walker occupancy
        stats.tcuWalkQueueTicks += qWait;
        if (qWait > walkQueueMaxTicks) {
            walkQueueMaxTicks = qWait;
            stats.tcuWalkQueueTicksMax = walkQueueMaxTicks;
        }
    }

    const Tick delta = completion - now;
    stats.tbuStallTicks += delta;
    return delta;
}

} // namespace gem5
