"""Commit-stage cycle breakdown of one core from gem5 stats.txt (the parser used for Fig. 7b and Fig. 8)."""

REGIONS = ["rx_desc", "tx_desc", "mbuf", "mbuf_meta", "rx_comp", "tx_comp", "other"]


def last_dump(path):
    """Stat name -> value of the last statistics dump in stats.txt."""
    dumps, cur = [], None
    with open(path) as f:
        for line in f:
            if "Begin Simulation Statistics" in line:
                cur = {}
            elif "End Simulation Statistics" in line:
                dumps.append(cur)
                cur = None
            elif cur is not None:
                p = line.split()
                if len(p) >= 2 and not p[0].startswith("#"):
                    try:
                        cur[p[0]] = float(p[1])
                    except ValueError:
                        pass
    return dumps[-1] if dumps else {}


def cycle_breakdown(path, cpu=1):
    """Share (%) of every commit-stage cycle category of core <cpu>."""
    s = last_dump(path)
    p = f"system.switch_cpus{cpu}.commit."
    g = lambda name: s.get(p + name, 0.0)
    retiring, commit_stall = g("robHeadStall_retiring"), g("robHeadStall_commitStall")
    empty, squashed = g("robHeadStall_empty"), g("robHeadStall_squashed")
    other_ne, barrier = g("robHeadStall_notExecuted_other"), g("robHeadStall_writeBarrier")
    mem_raw = g("robHeadStall_memBound_total")
    if mem_raw == 0:
        mem_raw = sum(g(f"robHeadStall_memBound::{r}") for r in REGIONS)
    mem_total = mem_raw + barrier
    total = retiring + commit_stall + empty + squashed + other_ne + mem_total
    pct = lambda v: (v / total * 100.0) if total > 0 else 0.0
    rw = p + "retiringWidth::"
    max_width = max((int(k[len(rw):]) for k in s if k.startswith(rw) and k != rw + "total"), default=8)
    row = {f"Retiring_{w}_insts": pct(g(f"retiringWidth::{w}")) for w in range(1, max_width + 1)}
    row.update(Pipeline_Bubble=pct(commit_stall), ROB_Empty=pct(empty),
               MemBound_L1D_Cache_Blocked=pct(g("memStallCause_cacheBlocked")),
               MemBound_Cache_Resp_Wait=pct(g("memStallCause_cacheRespWait")),
               MemBound_Barrier=pct(barrier), Core_Bound=pct(other_ne))
    return row
