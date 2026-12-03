#!/usr/bin/env python3
"""Merge the ASAP7 RVT TT liberty files used by the synthesis flow.

usage: merge_asap7_libs.py --lib-dir <asap7sc7p5t_28/LIB/NLDM>

Writes, next to the inputs:
  asap7sc7p5t_COMB_RVT_TT_merged.lib  SIMPLE + AO + OA + INVBUF  (mapping by abc)
  asap7sc7p5t_FULL_RVT_TT_merged.lib  COMB + SEQ                 (area report)
Duplicate cells and library attributes are kept once, in input order.
"""
import argparse
import re
import sys
from pathlib import Path

CELL_HDR_RE = re.compile(r"^cell\s*\(\s*([^)]+)\s*\)", re.S)
LIB_RE = re.compile(r"\blibrary\s*\(\s*([^)]+)\s*\)\s*\{", re.S)

COMB = [
    "asap7sc7p5t_SIMPLE_RVT_TT_nldm_211120.lib",
    "asap7sc7p5t_AO_RVT_TT_nldm_211120.lib",
    "asap7sc7p5t_OA_RVT_TT_nldm_211120.lib",
    "asap7sc7p5t_INVBUF_RVT_TT_nldm_220122.lib",
]
SEQ = "asap7sc7p5t_SEQ_RVT_TT_nldm_220123.lib"


def library_body(text):
    m = LIB_RE.search(text)
    if not m:
        raise RuntimeError("library(...) block not found")
    i = m.end() - 1
    depth = 0
    for j in range(i, len(text)):
        if text[j] == "{":
            depth += 1
        elif text[j] == "}":
            depth -= 1
            if depth == 0:
                return text[i + 1:j]
    raise RuntimeError("unmatched braces in library block")


def top_blocks(body):
    blocks = []
    i, n = 0, len(body)
    while i < n:
        while i < n and body[i].isspace():
            i += 1
        if i >= n:
            break
        s, paren = i, 0
        while i < n:
            c = body[i]
            if c == "(":
                paren += 1
            elif c == ")":
                paren -= 1
            elif c == "{" and paren == 0:
                depth = 1
                i += 1
                while i < n and depth > 0:
                    if body[i] == "{":
                        depth += 1
                    elif body[i] == "}":
                        depth -= 1
                    i += 1
                blocks.append(body[s:i].strip())
                break
            elif c == ";" and paren == 0:
                i += 1
                blocks.append(body[s:i].strip())
                break
            i += 1
        else:
            tail = body[s:].strip()
            if tail:
                blocks.append(tail)
            break
    return [b for b in blocks if b]


def merge(inputs, out_file, lib_name):
    seen_cells, seen_other, cells, others = set(), set(), [], []
    for f in inputs:
        for b in top_blocks(library_body(Path(f).read_text())):
            cm = CELL_HDR_RE.match(b)
            if cm:
                name = cm.group(1).strip()
                if name not in seen_cells:
                    seen_cells.add(name)
                    cells.append(b)
            else:
                key = re.sub(r"\s+", " ", b.split("{", 1)[0].split(";", 1)[0]).strip()
                if key and key not in seen_other:
                    seen_other.add(key)
                    others.append(b)
    with out_file.open("w") as fp:
        fp.write(f"library ({lib_name}) {{\n")
        fp.write("  /* Auto-merged by merge_asap7_libs.py */\n\n")
        for b in others + cells:
            fp.write(b + "\n\n")
        fp.write("}\n")
    print(f"{out_file.name}: {len(cells)} cells")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--lib-dir", required=True, help="asap7sc7p5t_28/LIB/NLDM")
    d = Path(ap.parse_args().lib_dir)
    missing = [n for n in COMB + [SEQ] if not (d / n).exists()]
    if missing:
        sys.exit("missing liberty files: " + ", ".join(missing))
    merge([d / n for n in COMB], d / "asap7sc7p5t_COMB_RVT_TT_merged.lib", "asap7sc7p5t_COMB_RVT_TT_merged")
    merge([d / n for n in COMB + [SEQ]], d / "asap7sc7p5t_FULL_RVT_TT_merged.lib", "asap7sc7p5t_FULL_RVT_TT_merged")


if __name__ == "__main__":
    main()
