#!/usr/bin/env python3
"""Compares the layout table of README.md with the results of a LibreLane run, on a PC or from the artifact `GDS_logs` of GitHub Actions:

    python3 scripts/layout_report.py runs/wokwi/final/metrics.json

metrics.csv, which is also in the artifact `tt_submission`, has the same numbers and will do as well.

Prints each number of the table, and what the run has where that is something else.  Ends with an error if a check of the run has failed, or if a number differs: another
machine can place and route a little differently, so a difference is no fault of the chip, but then README.md is not about this run.

With --annotate in front of the file, for the workflow: the same as an annotation of the run, and only a failed check is an error.
"""
import csv
import json
import os
import re
import sys

README = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "README.md")
CORNERS = "nom_slow_1p08V_125C", "nom_typ_1p20V_25C", "nom_fast_1p32V_m40C"            # in the order of the table
# Each of these has to be 0.  design__power_grid_violation__count is not here: pdngen counts the macros before they are connected (src/config.json).
ZERO = ("route__drc_errors", "antenna__violating__nets", "antenna__violating__pins", "design__lvs_error__count", "magic__illegal_overlap__count", "design__max_cap_violation__count",
        "design__max_slew_violation__count", "timing__setup_vio__count", "timing__hold_vio__count", "timing__unannotated_net_filtered__count")


def load(path):
    """Name of a metric: its number, from metrics.json or metrics.csv."""
    with open(path, encoding="utf-8", newline="") as f:
        if not path.endswith(".csv"):
            return json.load(f)
        def number(text):
            for kind in int, float:
                try:
                    return kind(text)
                except ValueError:
                    pass
            return text
        return {name: number(value) for name, value in list(csv.reader(f))[1:]}


def table(m):
    """Beginning of the row in README.md: the beginning of its last column, as the run has it."""
    def slack(kind):
        return ", ".join(f"{m[f'timing__{kind}__ws__corner:{c}']:.2f} ns" for c in CORNERS)
    used = m["design__instance__area"] - m["design__instance__area__class:fill_cell"]
    return {
        "Rule errors of the detailed router, antenna errors": f"{m['route__drc_errors']}, {m['antenna__violating__nets']}",
        "LVS (Netgen), illegal overlaps (Magic), power grid": f"{m['design__lvs_error__count']} errors, {m['magic__illegal_overlap__count']}",
        "Setup slack at 60 MHz with extracted wires": slack("setup"),
        "Hold slack in the same corners": slack("hold"),
        "Area of cells and macros, with clock tree": f"{used / 1e6:.3f} mm², {100 * used / m['design__core__area']:.0f} % of the rows",
        "Wires": f"{m['route__wirelength'] / 1e6:.2f} m",
        "Pins with slower edges than their timing tables go": f"{m['design__max_slew_violation__count']};",
        "Outputs with more inputs behind them": f"{m['design__max_fanout_violation__count']}; {m['design__max_cap_violation__count']}",
    }


def compare(m, readme):
    """The lines to print, and how many things are wrong."""
    lines, wrong = [], 0
    for name, value in table(m).items():
        said, = re.findall(rf"^\| {re.escape(name)}.* \| (.*?) \|$", readme, re.M)
        same = said.startswith(value)
        wrong += not same
        lines.append(f"{name}: {said}" + ("" if same else f"   <-- this run: {value}"))
    for key in ZERO:
        if m[key]:
            wrong += 1
            lines.append(f"FAILED: {key} is {m[key]}")
    return lines, wrong


def main(args):
    annotate = args[:1] == ["--annotate"]
    if len(args) != 1 + annotate:
        return __doc__
    with open(README, encoding="utf-8") as f:
        lines, wrong = compare(load(args[-1]), f.read())
    print("\n".join(lines))
    if annotate:
        failed = [line for line in lines if line.startswith("FAILED")]
        other = [line for line in lines if "<-- this run" in line]
        text = failed + other or [f"all {len(lines)} rows of the table in README.md are those of this run"]
        print(f"::{'error' if failed else 'notice'} title=Layout::" + "%0A".join(line.replace("%", "%25") for line in text))
        return 1 if failed else 0
    return f"{wrong} differences" if wrong else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
