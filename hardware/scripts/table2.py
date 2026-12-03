#!/usr/bin/env python3
"""Table II (logic area and power of NTX) and the timing at 2.0 GHz, from the outputs of E1-E3.

usage: table2.py <results dir>
Reads area_breakdown.txt (E1), sta.txt (E2) and power/power.log (E3); writes table2.csv and prints
the table. An output that is missing is shown as "-" (or "not run" for the timing).
"""
import csv
import os
import re
import sys

R = sys.argv[1]


def read(name):
    p = os.path.join(R, name)
    return open(p).read() if os.path.exists(p) else ""


area_txt, sta_txt, power_log = read("area_breakdown.txt"), read("sta.txt"), read("power/power.log")
rows = [("RX path", "RX"), ("TX path", "TX"), ("Command queue", "CMDQ"), ("Total", "TOTAL")]


def area_mm2(key):
    m = re.search(rf"^{key}\s+([\d.]+)\s+[\d.]+$", area_txt, re.M)
    return float(m.group(1)) / 1e6 if m else None


def power_w(key):
    m = re.search(rf"^{key}_W\s+([\d.eE+-]+)", power_log, re.M)
    return float(m.group(1)) if m else None


def fmt(v):
    return "-" if v is None else f"{v:.3f}"


table = [(name, area_mm2(k), power_w(k)) for name, k in rows]
with open(os.path.join(R, "table2.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["component", "area_mm2", "power_w"])
    for name, a, p in table:
        w.writerow([name, "" if a is None else f"{a:.4f}", "" if p is None else f"{p:.4f}"])

print("Table II: NTX logic area and power")
print(f"{'':<15}{'Area (mm^2)':>12}{'Power (W)':>12}")
for name, a, p in table:
    print(f"{name:<15}{fmt(a):>12}{fmt(p):>12}")

setup = re.search(r"^SETUP WNS\s+(-?[\d.]+)", sta_txt, re.M)
hold = re.search(r"^HOLD\s+WNS\s+(-?[\d.]+)", sta_txt, re.M)
if setup and hold:
    s, h = float(setup.group(1)), float(hold.group(1))
    status = "met" if s >= 0 and h >= 0 else "NOT met"
    print(f"\nTiming at 2.0 GHz (0.50 ns clock): {status} (setup WNS {s:.4f} ns, hold WNS {h:.4f} ns)")
else:
    print("\nTiming at 2.0 GHz (0.50 ns clock): not run")
