#!/usr/bin/env python3
"""Prepare the Yosys-mapped netlist for OpenROAD (E2, E3).

usage: prep_sta_netlist.py <mapped.v> <out.v>

Removes the parameter overrides on the SRAM macro instances, which are linked
to the port-only black boxes in synth/sram_bb/.
"""
import re
import sys

src, out = sys.argv[1:3]
s = open(src).read()
s = re.sub(r"(rx_pkt_sram|cmd_sram2|cmd_sram|cc_wrcur_sram|cxl_rxq_sram)\s*#\((?:[^()]|\([^()]*\))*\)\s*(\w+)\s*\(",
           lambda m: m.group(1) + " " + m.group(2) + " (", s)
open(out, "w").write(s)
