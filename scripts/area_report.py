#!/usr/bin/env python3
"""Does the chip fit?  Synthesises it on the IHP sg13cmos5l cells and compares the result with the Tiny Tapeout block, under Linux or WSL2:

    scripts/fetch_cells.sh && python3 scripts/area_report.py [--parse]

Three Yosys runs side by side: the flat netlist (the numbers that count), the same per module, and the longest path in the slow corner.
Prints the tables of README.md; exit code 1 if a limit is exceeded or a flip-flop or a macro is not accounted for.  --parse only reads the last results.
YOSYS=path if it is not in PATH.
"""
import json
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "build")
TOP = "tt_um_cop4047_proto_emu"

# TinyTapeout/tt-support-tools, commit 199a5c0a961cfa33a6c7e1b92a4194939b6a84e7, tech/ihp-sg13cmos5l:
# tile_sizes.yaml gives the block, the ROWs of def/tt_block_8x4_pgvdd.def the part of it in which cells can stand.
BLOCK = 1724.16 * 710.64                       # um^2
ROWS = 186 * 3580 * 0.48 * 3.78                # rows, sites per row, um

# limits
# The placer of the layout spreads the cells to a density of 40 % (src/config.json), because at 50 % the wires did not fit.  Around the macros that is room for 452,000 um^2,
# and this chip takes 378,900 of it, with the placer's extra for dense pins.  So the cells can grow by 19 %, if the buffers of the layout grow with them:
# 0.293 to 0.350 mm^2, with the macros 34 % of the rows.
MAX_CELLS = 22_000
MAX_UTILISATION = 0.34
MAX_DELAY_NS = 1000 / 60 * 0.75                # a quarter of the clock period is left for wires, setup and clock-to-output
SRAM = "RM_IHPSG13_1P_64x16_c2"                # the macros of the program stores
MACROS = 4
SRAM_NS = 5.05 + 0.45                          # its clock-to-output and setup times in the slow corner (datasheet and library of the PDK)
MAX_STORE_NS = 1000 / 60                       # no path may be longer than that even if it began and ended at a store

AW, FAW = 6, 3                                 # as in the top level
THREAD = {"x y z osr isr per": 96, "frac": 8, "cfg": 14, "crc, poly": 64, "pc": AW, "timer": 25, "line code": 5, "error flags": 4, "halted": 1}
LEARNER = {"state, done": 4, "mask, levels, edges, busiest pin": 15, "matrix": 16 * 8, "equal levels": 6 * 8, "runs": 16 + 16 + 6 + 4, "kinds of runs": 4 * 8,
           "SYNC": 6, "sums": 8 + 16, "step": 4, "verdict": 2 + 2 + 2 + 1 + 6 + 6 + 8, "symbol": 8 + 16}
RACE = {"on, bridge, learner, leader": 1 + 1 + 1 + 1 + 1 + 1 + 1 + 2, "laps": 2 * (1 + 2), "lanes: slot, score, bad words, edges, waits": 2 * (3 + 4 + 2 + 8 + 1)}
STREAM = {"microseconds": 16 + 6, "rings": 2 * 16 * 8, "pointers": 2 * 3 * 5, "time stamps": 2 * 16, "marks": 2 * 6, "frame": 1 + 4 + 5 + 6 + 16 + 8 + 1, "UART": 8 + 8 + 4 + 9}
FLIP_FLOPS = {                                 # module: (instances, flip-flops in each)
    "proto_imem": (2, 0),                      # two macros in each
    "proto_thread": (2, sum(THREAD.values())),
    "proto_dpll": (3, 16 + 1),                 # one per thread, one in the learner
    "proto_learner": (1, sum(LEARNER.values())),
    "crc_hunter": (1, 2 * (5 + 8 + 15 + 16) + 16 + 4 + 1),      # two registers per polynomial, hypotheses, frames, not empty
    "rule_dict": (1, 8 * 4 * 16),
    "proto_race": (1, sum(RACE.values())),
    "do_stream": (1, sum(STREAM.values())),
    "thread_bridge": (1, 16 * 10 + 4 * 5 + 2),     # words, pointers, marks
    "proto_fifo": (4, (8 << FAW) + 2 * (FAW + 1)),
    "proto_sync2": (1, 32),
    "proto_core": (1, 16 + 2 + 16 + 8 + 4 + 64 + 2),       # edge detector, run bits, output pins, output enables, shared flags, n and d, source of the hunter
    "proto_host_spi": (1, 3 + 32 + 1 + 1 + 1 + 4 + 1 + 2 + AW + 8 + 1 + 1),
    "proto_rst_sync": (1, 2),
}


def synthesise():
    yosys = os.environ.get("YOSYS", "yosys")
    runs = [subprocess.Popen([yosys, "-q", "-l", f"build/synth_{s}.log", f"scripts/synth_{s}.ys"], cwd=ROOT, stdout=subprocess.DEVNULL)
            for s in ("yosys", "modules", "timing")]
    if any([r.wait() for r in runs]):
        sys.exit("a synthesis run has failed, see build/synth_*.log")


def by_name(stat):
    """The modules without what Yosys adds to their names for the parameters."""
    def plain(name):
        found = re.search(rf"{TOP}|proto_\w+|crc_hunter|rule_dict|do_stream|thread_bridge", name)
        return found[0] if found else name
    return {plain(k): {**v, "num_cells_by_type": {plain(c): n for c, n in v["num_cells_by_type"].items()}} for k, v in stat["modules"].items()}


def flip_flops(cells):
    return sum(n for c, n in cells.items() if "_dfr" in c or "_sdfr" in c)


def own(name, modules):
    """Cells and area of a module.  Yosys counts the area of its submodules too, so that is taken off again."""
    types = modules[name]["num_cells_by_type"]
    inside = sum(n * modules[c]["area"] for c, n in types.items() if c in modules)
    return {c: n for c, n in types.items() if c not in modules}, modules[name]["area"] - inside


def main(parse=False):
    if not parse:
        synthesise()
    with open(os.path.join(BUILD, "stat.json")) as f:
        flat = by_name(json.load(f))
    with open(os.path.join(BUILD, "modules.json")) as f:
        modules = by_name(json.load(f))
    with open(os.path.join(BUILD, "synth_timing.log")) as f:
        delay = float(re.findall(r"Delay = *([\d.]+) ps", f.read())[-1]) / 1000
    cells, area = own(TOP, flat)
    macros = cells.pop(SRAM, 0)
    n, ffs = sum(cells.values()), flip_flops(cells)
    latches = sum(k for c, k in cells.items() if "_dl" in c)
    want = sum(k * m for k, m in FLIP_FLOPS.values())

    print("| | Result | Limit |\n|---|---:|---:|")
    print(f"| Cells | {n:,} | {MAX_CELLS:,} |")
    print(f"| Flip-flops | {ffs:,} | exactly {want:,} |")
    print(f"| Latches | {latches} | 0 |")
    print(f"| SRAM macros | {macros} | exactly {MACROS} |")
    print(f"| Area of cells and macros | {area / 1e6:.3f} mm² | |")
    print(f"| Share of the 8x4 block, {BLOCK / 1e6:.3f} mm² | {area / BLOCK:.1%} | |")
    print(f"| Share of its placement rows, {ROWS / 1e6:.3f} mm² | {area / ROWS:.1%} | {MAX_UTILISATION:.0%} |")
    print(f"| Longest path, slow corner, without wires | {delay:.2f} ns | {MAX_DELAY_NS:.1f} ns |")
    print(f"| The same with the clock-to-output and setup times of a program store | {delay + SRAM_NS:.2f} ns | {MAX_STORE_NS:.1f} ns |")

    print("\n| Module | Instances | Cells | Flip-flops | Area in mm² | Share |\n|---|---:|---:|---:|---:|---:|")
    rows, errors = [], []
    for name, (k, ff) in {**FLIP_FLOPS, TOP: (1, 0)}.items():
        if name not in modules:
            errors.append(f"{name} is not in the netlist")
            continue
        c, a = own(name, modules)
        if flip_flops(c) != ff:
            errors.append(f"{name} has {flip_flops(c)} flip-flops, not {ff}")
        rows.append((k * a, name, k, k * sum(m for c, m in c.items() if c != SRAM), k * ff))
    total = sum(r[0] for r in rows)
    for a, name, k, c, ff in sorted(rows, reverse=True):
        print(f"| `{name}` | {k} | {c:,} | {ff:,} | {a / 1e6:.4f} | {a / total:.1%} |")
    print(f"| Sum | | {sum(r[3] for r in rows):,} | {sum(r[4] for r in rows):,} | {total / 1e6:.4f} | |")

    errors += [text for bad, text in (
        (n > MAX_CELLS, "too many cells"), (ffs != want, f"{ffs} flip-flops, {want} are accounted for"), (latches, "latches"), (macros != MACROS, f"{macros} macros, not {MACROS}"),
        (area > MAX_UTILISATION * ROWS, "too much area"), (delay > MAX_DELAY_NS, "a path is too long"), (delay + SRAM_NS > MAX_STORE_NS, "a path is too long for a program store")) if bad]
    print("\n" + ("FAILED: " + "; ".join(errors) if errors else "Everything is within its limit."))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main("--parse" in sys.argv[1:]))
