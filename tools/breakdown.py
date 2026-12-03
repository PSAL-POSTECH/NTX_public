"""Core stall time and cycle breakdown figures (Fig. 7b, 8)."""
import csv
import os

import figures as F
import parse_rob_head_stall as rob

FIG8 = [
    ("Retiring 1-4 insts", [f"Retiring_{w}_insts" for w in range(1, 5)]),
    ("Retiring 5-8 insts", [f"Retiring_{w}_insts" for w in range(5, 9)]),
    ("Pipeline bubble", ["Pipeline_Bubble"]),
    ("ROB empty", ["ROB_Empty"]),
    ("Mem. bound (L1D blocked)", ["MemBound_L1D_Cache_Blocked"]),
    ("Mem. bound (resp. wait)", ["MemBound_Cache_Resp_Wait"]),
    ("Mem. bound (barrier)", ["MemBound_Barrier"]),
    ("Core bound", ["Core_Bound"]),
]


def plan(fig, spec):
    return [{"config": r["config"], "size": r["size"], "rate": r["rate"]} for r in spec["runs"]]


def lsq_blocked(stats):
    """cacheBlockedTick of core 1's LSQ over simTicks, second stats dump, in %."""
    dumps, cur = [], None
    with open(stats, errors="replace") as f:
        for line in f:
            if "Begin Simulation Statistics" in line:
                cur = {}
            elif "End Simulation Statistics" in line:
                dumps.append(cur)
            elif cur is not None:
                p = line.split()
                if len(p) >= 2 and p[0] in ("simTicks", "system.switch_cpus1.lsq0.cacheBlockedTick"):
                    cur[p[0]] = float(p[1])
    d = dumps[1]
    return d["system.switch_cpus1.lsq0.cacheBlockedTick"] / d["simTicks"] * 100


def aggregate(fig, spec):
    fdir = os.path.join(F.ROOT, "figures", fig)
    out_dir = os.path.join(F.OUTPUTS, fig)
    paper7b = {r["metric"]: r for r in F.read_csv(os.path.join(fdir, "paper_fig7b.csv"))}
    paper8 = {r["system"]: r for r in F.read_csv(os.path.join(fdir, "paper_fig8.csv"))}
    sim = [r["system"] for r in spec["runs"]]
    fig7b, fig8 = {}, {}
    print(f"== {fig}: {spec['title']}")
    for run in spec["runs"]:
        d = F.outdir(fig, run["config"], run["size"], run["rate"])
        state, drops, _ = F.judge(d)
        if state != "done":
            print(f"{run['system']:8s} {run['size']} B {run['rate']} Gb/s: {state}")
            continue
        row = rob.cycle_breakdown(os.path.join(d, "stats.txt"), cpu=1)
        fig8[run["system"]] = {name: sum(row[c] for c in cols) for name, cols in FIG8}
        fig7b[run["system"]] = {"LSQ blocked": lsq_blocked(os.path.join(d, "stats.txt")),
                                "Write barrier": row["MemBound_Barrier"]}
        print(f"{run['system']:8s} {run['size']} B {run['rate']} Gb/s: {F.describe(state, drops)}")

    with open(os.path.join(out_dir, "fig7b.csv"), "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["system", "LSQ blocked", "Write barrier"])
        for s in spec["fig7b"]["series"]:
            if s in fig7b:
                w.writerow([s, f"{fig7b[s]['LSQ blocked']:.4f}", f"{fig7b[s]['Write barrier']:.4f}"])
    with open(os.path.join(out_dir, "fig8.csv"), "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["system"] + [n for n, _ in FIG8])
        for s in spec["fig8"]["rows"]:
            if s in fig8:
                w.writerow([s] + [f"{fig8[s][n]:.4f}" for n, _ in FIG8])

    print("\nFig. 7b core stall time (%)")
    for s in spec["fig7b"]["series"]:
        if s in fig7b:
            print(f"  {s:10s} LSQ blocked {fig7b[s]['LSQ blocked']:8.4f}   Write barrier {fig7b[s]['Write barrier']:8.4f}")
    print("\nFig. 8 cycle breakdown (%)")
    for s in spec["fig8"]["rows"]:
        if s in fig8:
            print(f"  {s}")
            for n, _ in FIG8:
                print(f"    {n:26s} {fig8[s][n]:8.4f}")
    print(f"tables: {os.path.relpath(os.path.join(out_dir, 'fig7b.csv'), F.ROOT)}, "
          f"{os.path.relpath(os.path.join(out_dir, 'fig8.csv'), F.ROOT)}")

    import plot_breakdown   # noqa: E402  (matplotlib is only needed here)
    values7b = {s: fig7b.get(s) if s in sim else {m: float(paper7b[m][s]) for m in ("LSQ blocked", "Write barrier")}
                for s in spec["fig7b"]["series"]}
    values8 = {s: fig8.get(s) if s in sim else {n: float(paper8[s][n]) for n, _ in FIG8}
               for s in spec["fig8"]["rows"]}
    for ext in ("pdf", "png"):
        p7, p8 = os.path.join(out_dir, f"fig7b.{ext}"), os.path.join(out_dir, f"fig8.{ext}")
        plot_breakdown.plot_fig7b(spec["fig7b"], values7b, p7)
        plot_breakdown.plot_fig8(spec["fig8"], values8, [n for n, _ in FIG8], p8)
        print(f"figures: {os.path.relpath(p7, F.ROOT)}, {os.path.relpath(p8, F.ROOT)}")
