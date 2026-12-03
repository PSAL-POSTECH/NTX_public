#!/usr/bin/env python3
"""Logic-area breakdown of Table II (E1) from the Yosys-mapped netlist.

usage: area_breakdown.py <mapped.v> <liberty.lib> [top]

Top-level instances are grouped as
  u_rx*    RX (including the RSS redirection table and the PRI controller)
  g_cmdq*  command queues
  others   TX (batch managers, arbiters, packet buffer control, egress, glue)
SRAM macros are black boxes and contribute no area here.
"""
import re, sys
from collections import defaultdict

net, lib = sys.argv[1], sys.argv[2]
top = sys.argv[3] if len(sys.argv) > 3 else "ntx_top"

# Cell areas from the liberty file.
area = {}
cur = None
for line in open(lib):
    m = re.match(r"\s*cell\s*\(\s*\"?([\w$]+)\"?\s*\)", line)
    if m:
        cur = m.group(1); continue
    m = re.match(r"\s*area\s*:\s*([\d.eE+-]+)", line)
    if m and cur and cur not in area:
        area[cur] = float(m.group(1))

# Netlist: module -> [(cell or module type, instance name)].
mods = defaultdict(list)
mod = None
inst_re = re.compile(r"^\s*([\\\w$][^\s(#]*)\s+(\\\S+|[\w$]+)\s*\(")
kw = {"module", "endmodule", "input", "output", "inout", "wire", "reg", "assign", "parameter", "localparam"}
for line in open(net):
    if line.startswith("module "):
        mod = line.split()[1].split("(")[0].lstrip("\\"); continue
    if line.startswith("endmodule"):
        mod = None; continue
    if mod is None:
        continue
    m = inst_re.match(line)
    if m and m.group(1) not in kw:
        mods[mod].append((m.group(1).lstrip("\\"), m.group(2).lstrip("\\")))

memo = {}
def marea(name):
    if name in memo:
        return memo[name]
    a = 0.0
    for t, _ in mods.get(name, []):
        if t in area:
            a += area[t]
        elif t in mods:
            a += marea(t)
    memo[name] = a
    return a

groups = defaultdict(float)
for t, inst in mods[top]:
    a = area[t] if t in area else (marea(t) if t in mods else 0.0)
    if inst.startswith("u_rx"):
        g = "RX"
    elif inst.startswith("g_cmdq"):
        g = "CMDQ"
    else:
        g = "TX"
    groups[g] += a

tot = sum(groups.values())
print(f"{'group':<6} {'um^2':>12} {'mm^2':>8}")
for g in ("RX", "TX", "CMDQ"):
    print(f"{g:<6} {groups[g]:12.1f} {groups[g]/1e6:8.3f}")
print(f"{'TOTAL':<6} {tot:12.1f} {tot/1e6:8.3f}")
