#!/usr/bin/env python3
"""The abstract of the SRAM macro without the bars that no metal stands behind.

    python3 scripts/sram_lef.py PDK_LEF PDK_GDS > src/RM_IHPSG13_1P_64x16_c2.lef          # needs the klayout module

Each supply column of the macro is two pins above each other, VDD! and VDDARRAY!, with 6.6 um between them.  There the LEF has a Metal4 obstruction, but the GDS has no Metal4: all its
shapes are the two pins and the VSS! columns.  A power stripe runs over both pins, which belong to the same net, so it has to cross the gap.  With the bars, OpenROAD calls that a short and
stops, and Magic an illegal overlap.  Without them both checks can stay on.
"""
import re
import sys

NOTE = """# Changed from the file of the IHP Open PDK: 16 Metal4 obstructions at the break between VDD! and VDDARRAY! are removed (scripts/sram_lef.py).
# Copyright IHP PDK Authors, Apache License 2.0, https://github.com/IHP-GmbH/IHP-Open-PDK
"""


METAL4 = 50


def metal4_in(gds, boxes):
    import klayout.db as db
    layout = db.Layout()
    layout.read(gds)
    boxes = db.Region([db.DBox(*b).to_itype(layout.dbu) for b in boxes])
    layers = [i for i in layout.layer_indexes() if layout.get_info(i).layer == METAL4]
    assert layers and boxes.count() == 16
    return sum((db.Region(layout.top_cell().begin_shapes_rec(i)) & boxes).area() for i in layers)


def main(path, gds):
    with open(path, encoding="utf-8") as f:
        text = f.read()
    pins = [tuple(map(float, m)) for m in re.findall(r"RECT ([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+) ;", text[text.index("  PIN VDD!"):text.index("  OBS")])]
    low, high = max(t for _, b, _, t in pins if b == 0 and t < 60), min(b for _, b, _, _ in pins if b > 0)
    head, obs = text[:text.index("  OBS")], text[text.index("  OBS"):]
    bars = [m for m in re.finditer(r"[ \t]*RECT ([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+) ;\n", obs[obs.index("LAYER Metal4"):]) if float(m[2]) > low and float(m[4]) < high]
    assert len(bars) == 16, len(bars)
    assert metal4_in(gds, [tuple(map(float, m.groups())) for m in bars]) == 0, "there is Metal4 behind the bars"
    for m in bars:
        assert obs.count(m[0]) == 1 and any(float(m[1]) < x0 and x1 < float(m[3]) for x0, _, x1, _ in pins), m[0]
        obs = obs.replace(m[0], "")
    sys.stdout.write(NOTE + head + obs)


if __name__ == "__main__":
    main(*sys.argv[1:])
