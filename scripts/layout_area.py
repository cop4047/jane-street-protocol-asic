#!/usr/bin/env python3
"""Where does the area between synthesis and layout go?  Compares the netlist of scripts/area_report.py with that of a finished layout, by what the cells are for:

    python3 scripts/layout_area.py runs/wokwi/final/nl/tt_um_cop4047_proto_emu.nl.v

Needs build/stat.json and the cell library (scripts/fetch_cells.sh && python3 scripts/area_report.py).  Prints the table of README.md.
What a cell is for is in the name of its instance: _123_ is from the synthesis, OpenROAD gives its own cells names like hold123.  A name that this script does not know is
an error, and so is a cell that is not in the library.
"""
import collections
import json
import os
import re
import sys

BUILD = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "build")
LIBS = ("sg13cmos5l_stdcell_typ_1p20V_25C.lib", "RM_IHPSG13_1P_64x16_c2_typ_1p20V_25C.lib")
LOGIC, FFS, SRAM, HOLD, CLOCK = "Logic", "Flip-flops", "SRAM macros", "Hold buffers", "Clock tree"
REPEATERS, TIES, ANTENNA = "Buffers for long wires and many inputs", "Cells for a constant 1 or 0", "Antenna diodes"
GROUPS = (LOGIC, FFS, SRAM, REPEATERS, HOLD, CLOCK, TIES, ANTENNA)
NAMES = {"": LOGIC, "hold": HOLD, "clkbuf": CLOCK, "clkload": CLOCK, "delaybuf": CLOCK,
         **dict.fromkeys(("place", "wire", "fanout", "max", "load", "input", "output", "rebuffer"), REPEATERS)}


def areas():
    """Area of every cell in um^2."""
    area = {}
    for lib in LIBS:
        cell = None
        with open(os.path.join(BUILD, "pdk", lib)) as f:
            for line in f:
                if m := re.match(r'\s*cell\s*\(\s*"?(\w+)', line):
                    cell = m[1]
                elif cell and (m := re.match(r"\s*area\s*:\s*([\d.]+)", line)):
                    area.setdefault(cell, float(m[1]))
    return area


def group(cell, name=""):
    """What a cell is for; None for the filler, which is what is left of the rows."""
    if "_fill" in cell or "_decap" in cell:
        return None
    for part, g in (("RM_IHPSG13", SRAM), ("_dfr", FFS), ("_sdf", FFS), ("_tie", TIES), ("_antenna", ANTENNA)):
        if part in cell:
            return g
    return NAMES[re.match(r"[a-z]*", name.lstrip("\\"))[0]]


def main(path):
    area = areas()
    with open(os.path.join(BUILD, "stat.json")) as f:
        (top,) = json.load(f)["modules"].values()
    before, after, count = collections.Counter(), collections.Counter(), collections.Counter()
    for cell, n in top["num_cells_by_type"].items():
        before[group(cell)] += n * area[cell]
    with open(path) as f:
        for cell, name in re.findall(r"^\s*(?!module\b)(\w+)\s+(\\\S+|\w+)\s*\(", f.read(), re.M):
            g = group(cell, name)
            count[g] += 1
            after[g] += area[cell]
    before.pop(None, 0), after.pop(None, 0)

    print("| mm² | Synthesis | Layout | Cells in the layout |\n|---|---:|---:|---:|")
    for g in GROUPS:
        print(f"| {g} | {before[g] / 1e6:.3f} | {after[g] / 1e6:.3f} | {count[g]:,} |")
    print(f"| Sum | {sum(before.values()) / 1e6:.3f} | {sum(after.values()) / 1e6:.3f} | {sum(count[g] for g in GROUPS):,} |")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
