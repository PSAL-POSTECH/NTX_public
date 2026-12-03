"""Latency figures: zero-load mean latency (Fig. 9a) and P99 latency vs offered load (Fig. 9b, 9c)."""
import csv
import os
from array import array
from multiprocessing import Pool

import numpy as np

import figures as F


def read_points(fig):
    return [dict(p, size=int(p["size"]), rate=int(p["rate"]))
            for p in F.read_csv(os.path.join(F.ROOT, "figures", fig, "points.csv"))]


def plan(fig, spec):
    return [{"config": p["config"], "size": p["size"], "rate": p["rate"],
             "env": {"DEBUG_FLAGS": spec["debug_flags"]}} for p in read_points(fig)]


def parse_simout(path):
    """Latency samples of one run -> zero-load mean and P99 in microseconds (None where not defined)."""
    t, v = array("q"), array("d")
    with open(path, "rb") as f:
        for line in f:
            if line[:1].isdigit() and b"Latency " in line:
                try:
                    t.append(int(line[:line.index(b":")]))
                    v.append(float(line.split(b"Latency ", 1)[1].split(None, 1)[0]))
                except (ValueError, IndexError):
                    pass
    r = {"p99": None, "zl_mean": None}
    if not len(v):
        return r
    t = np.frombuffer(t, dtype=np.int64)
    v = np.frombuffer(v, dtype=np.float64)
    t0, t1 = int(t[0]), int(t[-1])
    keep = v[int(len(v) * 0.1):]
    if len(keep):
        r["zl_mean"] = float(keep.mean() * 1e3)
    tail = v[(t >= t0 + (t1 - t0) // 2) & (v <= 100.0)]
    if len(tail):
        r["p99"] = float(np.percentile(tail, 99) * 1e3)
    return r


def fmt(x):
    return "" if x is None else "%.3f" % x


def zero_load(spec, runs, paper, csv_path):
    """Fig. 9a: end-host latency at zero load (mean - network round trip), normalized to the reference system;
    the systems that are not simulated as reported in the paper."""
    rtt_us = spec["network_rtt_ns"] / 1000.0
    paper = {(r["system"], int(r["size"])): float(r["norm"]) for r in paper}
    zl = {(r["system"], r["size"]): r["zl_mean"] for r in runs if r.get("zl_mean") is not None}
    sim = {r["system"] for r in runs}
    values = {}
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["system", "size", "mean_us", "end_host_us", "norm"])
        print(f"end-host latency = mean - {spec['network_rtt_ns']} ns, normalized to {spec['reference']}:")
        for size in spec["sizes"]:
            ref = zl.get((spec["reference"], size))
            for s in spec["series"]:
                if s in sim:
                    m = zl.get((s, size))
                    host = None if m is None else m - rtt_us
                    norm = host / (ref - rtt_us) if (host is not None and ref is not None) else None
                    w.writerow([s, size, fmt(m), fmt(host), fmt(norm)])
                    print(f"  {size:4d} B {s:8s} mean {fmt(m) or '-':>6s} us, end-host {fmt(host) or '-':>6s} us, "
                          f"norm {fmt(norm) or '-':>6s}")
                else:
                    norm = paper.get((s, size))
                values[(s, size)] = norm
    return values


def p99_curves(spec, runs, paper, csv_path):
    """Fig. 9b, 9c: P99 latency of the simulated curves; the other curves as reported in the paper."""
    ref = {}
    for row in paper:
        ref.setdefault(row["system"], {})[int(row["gbps"])] = float(row["p99_us"])
    rows = [r for r in runs if r["system"] in spec["simulated"]]
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["system", "gbps", "p99_us"])
        print("P99 latency (us):")
        for r in rows:
            w.writerow([r["system"], r["rate"], fmt(r.get("p99"))])
            print(f"  {r['system']:8s} {r['rate']:4d} Gb/s {fmt(r.get('p99')) or r['state']:>9s}")
    curves = {}
    for s in spec["series"]:
        if s in spec["simulated"]:
            curves[s] = {"points": sorted((r["rate"], r["p99"]) for r in rows
                                          if r["system"] == s and r.get("p99") is not None)}
        else:
            curves[s] = {"points": sorted(ref.get(s, {}).items())}
    for s, other in spec.get("same_as", {}).items():
        curves[s] = curves[other]
    return curves


def aggregate(fig, spec):
    out_dir = os.path.join(F.OUTPUTS, fig)
    runs = read_points(fig)
    for r in runs:
        r["dir"] = F.outdir(fig, r["config"], r["size"], r["rate"])
        r["state"] = F.judge(r["dir"])[0]
    done = [r for r in runs if r["state"] == "done"]
    with Pool(max(1, min(len(done), int(os.environ.get("MAX_PROCESSES", 8))))) as pool:
        for r, res in zip(done, pool.map(parse_simout, [os.path.join(r["dir"], "simout") for r in done])):
            r.update(res)

    print(f"== {fig}: {spec['title']}")
    if len(done) < len(runs):
        print(f"not finished: {len(runs) - len(done)} of {len(runs)} runs")
    paper = F.read_csv(os.path.join(F.ROOT, "figures", fig, "paper_values.csv"))
    csv_path = os.path.join(out_dir, f"{fig}.csv")
    import plot_latency   # noqa: E402  (matplotlib is only needed here)
    if spec["metric"] == "zero-load":
        values = zero_load(spec, runs, paper, csv_path)
        draw = lambda path: plot_latency.plot_zero_load(spec, values, path)   # noqa: E731
    else:
        curves = p99_curves(spec, runs, paper, csv_path)
        draw = lambda path: plot_latency.plot_p99(spec, curves, path)         # noqa: E731
    print(f"table: {os.path.relpath(csv_path, F.ROOT)}")
    for ext in ("pdf", "png"):
        path = os.path.join(out_dir, f"{fig}.{ext}")
        draw(path)
        print(f"figure: {os.path.relpath(path, F.ROOT)}")
