#!/usr/bin/env python3
"""What the voltage drop behind a clock edge does to hold: how much slower each cell of the clock tree gets, as commands for OpenSTA, which scripts/peak_hold.tcl then carries out.

    python3 scripts/peak_hold.py CLOCKS LOW.sdf HIGH.sdf LOW HIGH [--bend 1.3] > derate.tcl

CLOCKS    what `scripts/peak_drop.py --clocks` has written: the lowest and the highest drop of each cell while the clock edge goes through it.
LOW, HIGH volts of the corner and of the library for the same temperature and process with a quarter more, 1.32 and 1.65 or 1.2 and 1.5, and the delays of the layout with each (peak_hold.tcl with SDF=...).
--bend    Between these two voltages the delay follows V / (V - Vt) ** bend, with the Vt that fits both.  1 is the steepest at the lower one, 2 the flattest; short transistors have about 1.3.
          0: in proportion to the voltage, which is too flat for a drop below the lower one.

Everything against the chip: on the way to the flip-flop that sends, each cell has its lowest drop, on the way to the one that receives its highest.  What both ways share is not counted twice: OpenSTA takes
that back as for its other derates.  The data get nothing for being slower, too.  Left out: that the supply of two cells in a row differs while the edge goes from one to the other, which moves the threshold.
"""
import argparse
import math
import re

EARLY, LATE = .95, 1.05                                                 # as in the constraints of the layout, which these commands replace for the cells of the clock tree


def delays(path):
    """{cell: (rising, falling delay)} of the cells with the one input A, each with the slew and the load that it has in the layout."""
    out, name = {}, None
    with open(path) as f:
        for line in f:
            if m := re.search(r"\(INSTANCE ?(\S*)\)", line):
                name = m[1].replace("\\", "")
            elif m := re.search(r"\(IOPATH A [XY] \(([\d.]+):\S* \(([\d.]+):", line):
                out.setdefault(name, (float(m[1]), float(m[2])))
    return out


def threshold(ratio, low, high, bend):
    """Vt with which V / (V - Vt) ** bend is `ratio` times as large at `low` as at `high`."""
    a, b = -50., low - 1e-6
    for _ in range(100):
        mid = (a + b) / 2
        a, b = (mid, b) if low / high * ((high - mid) / (low - mid)) ** bend < ratio else (a, mid)
    return a


def slower(ratio, low, high, bend, drop):
    """How many times longer the delay is if the voltage is `drop` below `low`."""
    if bend == 0:
        return 1 + (ratio - 1) * drop / (high - low)
    vt = threshold(ratio, low, high, bend)
    return (low - drop) / low * ((low - vt) / (low - drop - vt)) ** bend


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in "clocks", "low_sdf", "high_sdf":
        p.add_argument(name)
    p.add_argument("low", type=float)
    p.add_argument("high", type=float)
    p.add_argument("--bend", type=float, default=1.3)
    o = p.parse_args()
    low, high, ratios, most = o.low, o.high, [], 0
    slow, fast = delays(o.low_sdf), delays(o.high_sdf)
    for line in open(o.clocks):
        name, least, highest = line.split()[:3]
        ratio = max(a / b for a, b in zip(slow[name], fast[name], strict=True))
        ratios.append(ratio)
        early, late = (slower(ratio, low, high, o.bend, float(mv) / 1e3) for mv in (least, highest))
        most = max(most, late)
        print(f"set_timing_derate -early -cell_delay {EARLY * early:.5f} [get_cells {{{name}}}]\nset_timing_derate -late -cell_delay {LATE * late:.5f} [get_cells {{{name}}}]")
    print(f"# {len(ratios)} cells, bend {o.bend:g}: at most {100 * (most - 1):.1f} % slower; the delay at {low} V is {min(ratios):.3f} to {max(ratios):.3f} times the one at {high} V")


if __name__ == "__main__":
    main()
