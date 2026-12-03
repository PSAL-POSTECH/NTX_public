#!/usr/bin/env python3
"""Run, status and aggregation of the figure simulations."""
import argparse
import concurrent.futures
import csv
import datetime
import importlib
import json
import os
import re
import subprocess
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUTPUTS = os.environ.get("NTX_OUTPUTS", os.path.join(ROOT, "outputs"))
DROP_METRICS = ["dmaDrops", "coreDrops", "txDrops", "unknownDrops", "rxdisabledDrops"]
KINDS = {"zero-loss": "zeroloss", "breakdown": "breakdown", "latency": "latency"}


def load_configs():
    with open(os.path.join(ROOT, "configs", "configs.tsv")) as f:
        rows = csv.DictReader((l for l in f if not l.startswith("#")), delimiter="\t")
        return {r["config"]: r for r in rows}


def load_spec(fig):
    with open(os.path.join(ROOT, "figures", fig, "figure.json")) as f:
        return json.load(f)


def read_csv(path):
    with open(path) as f:
        return list(csv.DictReader(l for l in f if not l.startswith("#")))


def kind_module(spec):
    return importlib.import_module(KINDS[spec["kind"]])


def outdir(fig, config, size, rate):
    return os.path.join(OUTPUTS, fig, config.replace("/", "-"), f"{size}B-{rate}G")


def packet_rate(rate_gbps, size):
    return int(rate_gbps * 10**9 / size / 8)   # packets/s, as in the research submission scripts


def judge(d):
    """Return (state, drops, rx); state is 'done', 'incomplete' or 'missing'."""
    stats, simout = os.path.join(d, "stats.txt"), os.path.join(d, "simout")
    if not os.path.exists(simout):
        return "missing", None, None
    with open(simout, "rb") as f:
        f.seek(max(0, os.path.getsize(simout) - 4096))
        tail = f.read()
    # tick limit; MICA (Fig. 10a, 10b): the load generator reached the end of its request trace
    finished = any(m in tail for m in (b"simulate() limit reached", b"because END OF PCAP TRACE",
                                         b"because END OF MICA PACKET GENERATION"))
    if not finished or not os.path.exists(stats):
        return "incomplete", None, None
    drops, rx, n_rx = {}, 0, 0
    with open(stats, errors="replace") as f:
        for line in f:
            if "rxPackets" in line:
                rx = int(line.split()[1])
                n_rx += 1
            else:
                for m in DROP_METRICS:
                    if m in line:
                        drops[m] = int(line.split()[1])
    if n_rx != 1 or rx <= 0:
        return "incomplete", None, None
    return "done", sum(drops.values()), rx


def run_list(figs, only=None):
    cfgs = load_configs()
    runs = []
    for fig in figs:
        spec = load_spec(fig)
        for p in kind_module(spec).plan(fig, spec):
            config, size, rate = p["config"], p["size"], p["rate"]
            label = p.get("label") or f"{size}B-{rate}G"
            name = f"{fig}/{config.replace('/', '-')}/{label}"
            if only and not re.search(only, name):
                continue
            d = os.path.join(OUTPUTS, fig, config.replace("/", "-"), label)
            c = cfgs[config]
            pps = p["pps"] if "pps" in p else packet_rate(rate, size)
            cmd = ([os.path.join(ROOT, "configs", config + ".sh"), "--num-nics", "1",
                    "--num-queues", c["queues"], "--script", c["guest_script"], "--freq", "3GHz",
                    "--packet-rate", str(pps)]
                   + (["--packet-size", str(size)] if size is not None else [])   # none for MICA
                   + ["--outdir", d])
            runs.append({"name": name, "dir": d, "cmd": cmd, "cores": int(c["queues"]),
                         "env": p.get("env", {})})   # e.g. DEBUG_FLAGS for the latency figures
    runs.sort(key=lambda r: -r["cores"])   # longest runs (more cores) first
    return runs


def stamp():
    return datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def describe(state, drops):
    return state if state != "done" else ("zero-loss" if drops == 0 else f"{drops} drops")


def cmd_run(a):
    runs = run_list(a.figs, a.only)
    todo = [r for r in runs if judge(r["dir"])[0] != "done"]
    print(f"{len(runs)} runs selected, {len(runs) - len(todo)} already finished, {len(todo)} to run "
          f"with up to {a.jobs} at a time")
    if a.dry_run:
        for r in todo:
            print("  " + r["name"] + ": " + "".join(f"{k}={v!r} " for k, v in r["env"].items())
                  + " ".join(os.path.relpath(c, ROOT) if c.startswith(ROOT) else c for c in r["cmd"]))
        return
    lock = threading.Lock()
    counter = {"done": 0}
    os.makedirs(OUTPUTS, exist_ok=True)
    log = open(os.path.join(OUTPUTS, "runner.log"), "a")

    def say(msg):
        with lock:
            print(msg, flush=True)
            log.write(msg + "\n")
            log.flush()

    say(f"[{stamp()}] run {' '.join(a.figs)}: {len(todo)} runs, up to {a.jobs} at a time")

    def one(r):
        d = r["dir"]
        if os.path.exists(d):          # leftover of an interrupted run: keep it aside
            n = 1
            while os.path.exists(f"{d}.incomplete{n}"):
                n += 1
            os.rename(d, f"{d}.incomplete{n}")
        os.makedirs(d)
        t0 = time.time()
        say(f"[{stamp()}] start {r['name']}")
        with open(os.path.join(d, "warnings.log"), "w") as err:
            rc = subprocess.run(r["cmd"], stdout=err, stderr=subprocess.STDOUT,
                                env=dict(os.environ, **r["env"])).returncode
        state, drops, _ = judge(d)
        with lock:
            counter["done"] += 1
            n = counter["done"]
        say(f"[{stamp()}] end   {r['name']}: {describe(state, drops)} (exit {rc}, "
            f"{(time.time() - t0) / 3600:.2f} h) [{n}/{len(todo)}]")

    with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as ex:
        list(ex.map(one, todo))


def cmd_status(a):
    for fig in a.figs:
        runs = run_list([fig])
        n = {"zero-loss": 0, "with drops": 0, "running or stopped": 0, "not started": 0}
        for r in runs:
            state, drops, _ = judge(r["dir"])
            n[{"missing": "not started", "incomplete": "running or stopped"}.get(state)
              or ("zero-loss" if drops == 0 else "with drops")] += 1
        print(f"{fig}: {len(runs)} runs: " + ", ".join(f"{v} {k}" for k, v in n.items() if v))


def cmd_aggregate(a):
    for fig in a.figs:
        spec = load_spec(fig)
        os.makedirs(os.path.join(OUTPUTS, fig), exist_ok=True)
        kind_module(spec).aggregate(fig, spec)


def main():
    ap = argparse.ArgumentParser(description="Figure simulations: run, status, aggregate.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("run")
    p.add_argument("figs", nargs="+")
    p.add_argument("-j", "--jobs", type=int,
                   default=int(os.environ.get("MAX_PROCESSES", len(os.sched_getaffinity(0)))),
                   help="parallel runs (default: $MAX_PROCESSES or the CPUs available)")
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--only", help="regular expression on <fig>/<config>/<size>B-<rate>G (Fig. 10a, 10b: <rate>M)")
    p.set_defaults(func=cmd_run)
    p = sub.add_parser("status")
    p.add_argument("figs", nargs="+")
    p.set_defaults(func=cmd_status)
    p = sub.add_parser("aggregate")
    p.add_argument("figs", nargs="+")
    p.set_defaults(func=cmd_aggregate)
    a = ap.parse_args()
    a.func(a)


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    main()
