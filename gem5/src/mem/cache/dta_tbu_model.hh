/*
 * SMMU TBU/TCU-like address-translation model for the DTA/NTX and the
 * ring-buffer (RB) iocache datapaths.
 *
 * This is a PLAIN C++ class (NOT a SimObject, NOT Serializable). All state lives
 * in non-serialized members so that existing checkpoints are reused unchanged.
 * The translation caches themselves reuse gem5's upstream SMMUv3 cache classes
 * (src/dev/arm/smmu_v3_caches.{hh,cc}) unmodified -- SMMUTLB (uTLB), ARMArchTLB
 * (set-associative MTLB) and WalkCache (TCU walk cache). The class is only ever
 * instantiated when the TBU model is enabled, so its (SMMUv3-registered) stats do
 * not appear otherwise.
 *
 * Model:
 *   uTLB hit                -> stall = uTLB hit latency (1 cyc)
 *   uTLB miss / MTLB hit    -> stall = MTLB-port queue wait + MTLB hit latency
 *                              (utlb_lat + tlb_lat = 4 cyc)
 *   MTLB miss -> TCU walk   -> stall = port queue wait + MTLB lookup + TBU->TCU hop
 *                              + walker queue wait + k * t_mem + TCU->TBU hop,
 *                              where k is derived from the deepest walk-cache hit
 *                              level. In-flight walks of the same leaf page merge
 *                              (TBU hazarding); no double walk. The hop pair
 *                              mirrors the gem5 SMMUv3 ifc_smmu_lat/smmu_ifc_lat
 *                              pipelined links (paid per TCU visit, k-independent;
 *                              the link's 1/cycle serialization is subsumed by the
 *                              MTLB lookup port, which already rate-limits the
 *                              miss stream that reaches the TCU).
 */

#ifndef __MEM_CACHE_DTA_TBU_MODEL_HH__
#define __MEM_CACHE_DTA_TBU_MODEL_HH__

#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "base/statistics.hh"
#include "base/types.hh"
#include "dev/arm/smmu_v3_caches.hh"

namespace gem5
{

/** Plain parameter bundle handed to the model from the owning SimObject ctor. */
struct DTATBUModelParams
{
    // Defaults follow the gem5 SMMUv3 model's defaults (SMMUv3.py) wherever they
    // exist; deviations are TRM-grounded or design decisions, noted per field.
    bool     enable          = false;
    unsigned utlbEntries     = 32;       // fully associative uTLB (= utlb_entries 32, assoc 0)
    unsigned mtlbEntries     = 2048;     // set-associative MTLB (= tlb_entries 2048)
    unsigned mtlbAssoc       = 4;        // = tlb_assoc 4. 0 = fully associative (E3b A/B)
    uint64_t pageSizeBytes   = 2097152;  // 4096 (4KB) | 2097152 (2MB) | 1073741824 (1GB)
    double   utlbHitNs       = 0.5;      // uTLB-hit charge (= utlb_lat 1 cyc @ 2 GHz)
    double   mtlbHitNs       = 2.0;      // uTLB-miss + MTLB-hit total charge
                                         // (= utlb_lat 1 + tlb_lat 3 = 4 cyc @ 2 GHz);
                                         // also precedes the hop on the miss path
                                         // (the lookups that discover the miss)
    bool     hitPipelined    = true;     // true (default): a HIT charges no issue
                                         // stall -- the lookup overlaps the burst
                                         // egress pipeline (LTI discipline; TRM:
                                         // the MTLB is a pipelined structure).
                                         // false: serialized accounting (gem5
                                         // SMMUv3-style utlb_lat/tlb_lat in-path).
                                         // Port QUEUE wait and walks always charge.
    double   lookupGhz        = 2.0;     // MTLB lookup port rate (= tlb_slots/tlb_lat
                                         // 1 lookup/cycle); 0 = serialization off
    unsigned walkers         = 16;       // TCU concurrent walk slots (= ptw_slots 16)
    double   tmemNs          = 50.0;     // per-level PTE fetch latency (no gem5 analog:
                                         // gem5 walks real memory; ours is analytical)
    double   tcuHopNs        = 4.0;      // ONE-WAY TBU<->TCU link latency (gem5 SMMUv3
                                         // ifc_smmu_lat = smmu_ifc_lat = 8 cyc @ 2 GHz)
    unsigned xlateSlots      = 64;       // TBU outstanding-translation slots (gem5
                                         // SMMUv3: per-interface 16, SMMU-wide 64;
                                         // 64 = NTX worker count). 0 = unlimited
    unsigned walkcacheEntries = 348;     // L2 walk-cache slots (= walk_S1L2 348, the
                                         // dominant level; L0/L1 fixed 4/28 = gem5)
    double   fixedWalkNs     = 0.0;      // >0 = override k*t_mem with constant L (verify-only)
    double   warmupNs        = 0.0;      // penalty-free fill window (anchored at first consult)
    bool     disableMerge    = false;    // verify-only: disable TBU-hazard walk merge (flat-Delta A/B)
};

class DTATBUModel
{
  public:
    DTATBUModel(const DTATBUModelParams &p, statistics::Group *statsParent,
                const std::string &name);
    DTATBUModel(const DTATBUModel &) = delete;
    ~DTATBUModel();

    /**
     * Single entry point. Consult the translation model for the page containing
     * @p addr at simulated time @p now, mutating the model state exactly once.
     * Returns the translation stall to charge, in TICKS from @p now (0 when in
     * the warmup window, or on a uTLB hit with hit-latency 0).
     */
    Tick consult(Addr addr, Tick now);

    /**
     * RB window/hazard gating (TBU hazarding, MMU-700 [FACT iv]): if the page
     * containing @p addr has an in-flight walk, return the remaining wait (ticks
     * from @p now) until that walk completes; else 0. Read-mostly: does NOT start
     * a walk, occupy the lookup port, or fill caches -- the walk was started (and
     * is fully accounted) by the window-start line's consult(). Used by the
     * iocache for the NON-marked lines of a granularity window so no line
     * bypasses a pending translation (matches the NTX producer-side model, where
     * the whole window is issued only after the stall). Under --tcu-disable-merge
     * pendingWalk is never populated, so this returns 0 (flat-Delta A/B).
     */
    Tick hazardWait(Addr addr, Tick now);

  private:
    // ---- reused SMMUv3 caches (owned) ------------------------------------
    SMMUTLB    *utlb = nullptr;   // uTLB (fully associative)
    ARMArchTLB *mtlb = nullptr;   // MTLB (set-associative, random replacement)
    WalkCache  *wc   = nullptr;   // TCU walk cache (stage-1 L0..L2 non-leaf)

    // ---- fixed model parameters (ticks / masks) --------------------------
    uint64_t pageSizeBytes;
    Addr     pageMask;            // ~(pageSizeBytes-1)
    unsigned pageShift;          // log2(pageSizeBytes)
    Tick     utlbHit;             // ticks, uTLB-hit charge
    Tick     mtlbHit;             // ticks, uTLB-miss + MTLB-hit charge (also pre-walk)
    bool     hitPipelined;        // hits charge no issue stall (see params)
    Tick     tmem;               // ticks per PTE fetch
    Tick     tcuHop;             // ticks, ONE-WAY TBU<->TCU link (paid per TCU visit)
    Tick     lookupPortPeriod;    // ticks per MTLB lookup (0 = port serialization off)
    Tick     fixedWalk;          // ticks; 0 = derive walk latency from k
    Tick     warmupTicks;        // penalty-free window length
    unsigned numWalkers;
    unsigned leafLevel;          // 4KB->L3 PTE, 2MB->L2 block, 1GB->L1 block
    bool     disableMerge;       // verify-only: skip TBU-hazard walk merge (flat-Delta A/B)

    // ---- dynamic timing state --------------------------------------------
    bool     warmupAnchored = false;
    Tick     warmupUntil    = 0;
    Tick     lookupPortBusyUntil = 0;
    Tick     walkQueueMaxTicks = 0;         // running max walker queue wait (stat mirror)
    std::vector<Tick> walkerBusyUntil;      // W slots
    std::vector<Tick> xlateBusyUntil;       // TBU transaction slots (empty = unlimited)
    std::map<Addr, Tick> pendingWalk;       // leaf-page -> completion tick (in-flight/merge)

    // ---- MTLB conflict shadow (stats-only; original class unmodified) ----
    unsigned mtlbNumSets;
    unsigned mtlbEffAssoc;
    unsigned mtlbCapacity;
    unsigned mtlbTotalValid = 0;
    std::vector<std::deque<Addr>> mtlbShadow;   // per-set resident page tags

    // ---- stats -----------------------------------------------------------
    struct DTATBUStats : public statistics::Group
    {
        DTATBUStats(statistics::Group *parent, const std::string &name);

        statistics::Scalar tbuStallTicks;          // total translation stall charged
        statistics::Scalar tcuWalks;               // number of table walks issued
        statistics::Scalar tcuMergedWalks;         // misses merged into an in-flight walk
        statistics::Scalar tcuWalkQueueTicks;      // sum of walker queue waits
        statistics::Scalar tcuWalkQueueTicksMax;   // max single walker queue wait
        statistics::Scalar tbuLookupPortBusyTicks; // MTLB lookup-port occupancy
        statistics::Scalar tbuConflictMisses;      // set-full evict while capacity free
        statistics::Vector tcuWalkDepthHist;       // k histogram (index 0 = TBU hit)
        statistics::Scalar tbuHazardGates;         // non-marked lines gated behind a walk
        statistics::Scalar tbuHazardGateTicks;     // total gating wait (ticks)
        statistics::Scalar tbuXlateSlotWaits;      // consults that queued for a TBU slot
        statistics::Scalar tbuXlateSlotWaitTicks;  // total slot-admission wait (ticks)
    } stats;

    // ---- helpers ---------------------------------------------------------
    Addr pageOf(Addr a) const { return a & pageMask; }
    // Canonicalised VA for the uTLB/MTLB: compact each modelled page into a unique
    // 4 KB slot so the reused ARMArchTLB set-index (va>>12) spreads pages across all
    // MTLB sets. Without this, 2 MB pages (page number * 512) collapse to one set.
    Addr canonVa(Addr a) const { return (a >> pageShift) << 12; }
    Addr levelMask(unsigned level) const;
    void insertUtlb(Addr cv);              // cv = canonVa(addr)
    void insertMtlb(Addr cv);              // cv = canonVa(addr)
    void mtlbShadowInsert(Addr cv);        // cv = canonVa(addr)
    void fillOnMiss(Addr addr);            // warm-fill all three caches (no timing)
    unsigned computeWalkDepth(Addr addr);  // walk-cache probe + non-leaf inserts -> k
    void resolveCompletedWalks(Tick now);  // lazy-fill + prune completed pendingWalk
    // consult() minus warmup/slot admission: the TBU-internal path (uTLB -> port ->
    // MTLB -> merge/walk), evaluated as of the slot-admission time.
    Tick consultAtTBU(Addr addr, Tick now);
};

} // namespace gem5

#endif /* __MEM_CACHE_DTA_TBU_MODEL_HH__ */
