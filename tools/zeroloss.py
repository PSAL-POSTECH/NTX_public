"""Zero-loss throughput figures (Fig. 6a, 6b, 10a, 10b)."""
import csv
import os

import figures as F


def unit_of(spec):
    """"Gbps" (Fig. 6: integer rates, 1 Gb/s steps) or "Mpps" (Fig. 10a, 10b: request rates, 0.1 Mpps steps)."""
    return spec.get("unit", "Gbps")


def group_key(spec):
    """Column that groups the points: "size" (Fig. 6) or "workload" (Fig. 10a, 10b)."""
    return spec.get("group", "size")


def next_rate(spec, r):
    """The rate one step above r (R+1 Gb/s, R+0.1 Mpps)."""
    return r + 1 if unit_of(spec) == "Gbps" else round(r + spec.get("step", 0.1), 1)


def fmt_rate(spec, r):
    return str(r) if unit_of(spec) == "Gbps" else f"{r:.1f}"


def run_label(spec, group, rate):
    """Output directory of one run: <size>B-<rate>G (Fig. 6) or <rate>M (Fig. 10a, 10b, Mpps)."""
    return f"{group}B-{rate}G" if unit_of(spec) == "Gbps" else f"{rate:.1f}M"


def read_rows(fig, name):
    return F.read_csv(os.path.join(F.ROOT, "figures", fig, name))


def group_of(spec, row):
    return int(row["size"]) if group_key(spec) == "size" else row[group_key(spec)]


def points(fig, spec):
    """[(system, cores, group, rate, config)] for the simulated systems, in table order."""
    out = []
    for r in read_rows(fig, "rates.csv"):
        group = group_of(spec, r)
        for system, prefix in spec["simulated"].items():
            if r[system] == "":
                continue
            rate = float(r[system])
            if unit_of(spec) == "Gbps":
                if rate != int(rate):
                    raise SystemExit(f"{fig}: {system} {group}B {r['cores']}c: rate {rate} is not an integer")
                rate = int(rate)
            else:
                rate = round(rate, 1)
            out.append((system, int(r["cores"]), group, rate, f"{spec['app']}/{prefix}-{r['cores']}c"))
    return out


def run_rates(spec, system, group, rate):
    """The runs of a point: R and one step above, or only R at the link limit."""
    if group in spec.get("link_limit", {}).get(system, []):
        return (rate,)
    return (rate, next_rate(spec, rate))


def plan(fig, spec):
    runs = []
    for system, cores, group, rate, config in points(fig, spec):
        for r in run_rates(spec, system, group, rate):
            p = {"config": config, "size": group if group_key(spec) == "size" else None, "rate": r,
                 "label": run_label(spec, group, r)}
            if unit_of(spec) == "Mpps":
                p["pps"] = int(round(r * 1e6))     # --packet-rate: requests per second
            runs.append(p)
    return runs


def aggregate(fig, spec):
    out_dir = os.path.join(F.OUTPUTS, fig)
    gk, unit = group_key(spec), unit_of(spec)
    col = unit.lower()
    table = []
    for system, cores, group, rate, config in points(fig, spec):
        base = os.path.join(F.OUTPUTS, fig, config.replace("/", "-"))
        rates = run_rates(spec, system, group, rate)
        drops = []
        for r in rates:
            state, d, _ = F.judge(os.path.join(base, run_label(spec, group, r)))
            drops.append(d if state == "done" else None)
        table.append({"system": system, "cores": cores, gk: group,
                      col: fmt_rate(spec, rate) if drops[0] == 0 else "",
                      "drops": "" if drops[0] is None else drops[0],
                      "drops_next": "-" if len(rates) == 1 else ("" if drops[1] is None else drops[1])})
    csv_path = os.path.join(out_dir, f"{fig}_zeroloss.csv")
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(table[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(table)

    gw = max(5, len(gk))
    step = f"+{fmt_rate(spec, next_rate(spec, 0))} {'Gb/s' if unit == 'Gbps' else 'Mpps'}"
    print(f"== {fig}: {spec['title']}")
    print(f"{'system':8s} {'cores':>5s} {gk:>{gw}s} {unit:>6s} {'drops':>9s} {'drops (' + step + ')':>18s}")
    for t in table:
        print(f"{t['system']:8s} {t['cores']:5d} {str(t[gk]):>{gw}s} {t[col]:>6s} {str(t['drops']):>9s} "
              f"{str(t['drops_next']):>18s}")
    counts = {"zero-loss": sum(1 for t in table if t["drops"] == 0),
              "with drops": sum(1 for t in table if t["drops"] not in ("", 0)),
              "not finished": sum(1 for t in table if t["drops"] == "" or t["drops_next"] == "")}
    parts = ", ".join(f"{k} {v}" for k, v in counts.items() if v)
    print(f"points: {len(table)}" + (f" ({parts})" if parts else ""))
    print(f"table: {os.path.relpath(csv_path, F.ROOT)}")

    # Plot: simulated points from the table above, the others from paper_values.csv.
    values = {(t["system"], t["cores"], t[gk]): t[col] for t in table}
    for r in read_rows(fig, "paper_values.csv"):
        group, cores = group_of(spec, r), int(r["cores"])
        for s in spec["series"]:
            if (s, cores, group) in values:
                continue
            v = r.get(s) or ""
            if v == "" and s in spec.get("same_as", {}):
                v = values.get((spec["same_as"][s], cores, group), "")
            values[(s, cores, group)] = v
    groups = list(dict.fromkeys(group_of(spec, r) for r in read_rows(fig, "rates.csv")))
    cores = sorted({int(r["cores"]) for r in read_rows(fig, "rates.csv")})
    import plot_zeroloss   # noqa: E402  (matplotlib is only needed here)
    for ext in ("pdf", "png"):
        path = os.path.join(out_dir, f"{fig}.{ext}")
        plot_zeroloss.plot(spec, groups, cores, values, path)
        print(f"figure: {os.path.relpath(path, F.ROOT)}")
