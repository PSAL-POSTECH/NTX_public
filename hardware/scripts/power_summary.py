#!/usr/bin/env python3
"""Logic power by group at 2.0 GHz (E3), from the OpenROAD log of power.tcl.

usage: power_summary.py <power.log>
"""
import re
import sys

s = open(sys.argv[1]).read()
print(f"{'group':<6} {'W':>8}")
for k in ("RX", "TX", "CMDQ", "TOTAL"):
    w = float(re.search(rf"^{k}_W\s+([\d.eE+-]+)", s, re.M).group(1))
    print(f"{k:<6} {w:8.3f}")
