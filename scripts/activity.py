#!/usr/bin/env python3
"""Counts in a record of the nets (VCD) how often each of them changes, for scripts/power.tcl:

    python3 scripts/activity.py uart.vcd > uart.txt

First line: length in ns.  Then a line for each net: name, edges, share of the time at 1.  A net that never had a level, like a register that nobody has written, gets 0 and 0:
on a chip it stands still, at a level that nobody knows.  A change to X and back is no edge.  The nets that timing.py adds for the delays are left out.
"""
import re
import sys

ADDED = re.compile(r"(late|early)\d+")


def read(lines):
    """Length in ns, {net: [edges, share of the time at 1]}."""
    names, width, lines = {}, {}, iter(lines)
    for line in lines:
        if line.startswith("$timescale"):
            assert "1ps" in line + next(lines), "not in ps"
        elif line.startswith("$var"):
            _, _, bits, code, name = line.split()[:5]
            name = name.removeprefix("\\")
            if not ADDED.fullmatch(name):
                width[code] = int(bits)
                for i in range(int(bits)):                              # two names can have one code
                    names.setdefault((code, i) if int(bits) > 1 else code, []).append(f"{name}[{i}]" if int(bits) > 1 else name)
        elif line.startswith("$enddefinitions"):
            break
    edges, high, level, since = dict.fromkeys(names, 0), dict.fromkeys(names, 0), {}, {}
    first, now = None, 0

    def change(net, v):
        old = level.get(net)
        if v == old or v not in "01":
            return
        if old:
            edges[net] += 1
            if old == "1":
                high[net] += now - since[net]
        level[net], since[net] = v, now
    for line in lines:
        c = line[0]
        if c in "01":
            if (code := line[1:-1]) in width:
                change(code, c)
        elif c == "#":
            now = int(line[1:])
            first = now if first is None else first
        elif c == "b":
            value, code = line[1:].split()
            if code in width:
                value = value.rjust(width[code], "0" if value[0] == "1" else value[0])      # a VCD leaves out equal bits in front
                for i, v in enumerate(reversed(value)):
                    change((code, i), v)
        elif line.startswith("$dumpoff"):
            break
    for net, v in level.items():
        if v == "1":
            high[net] += now - since[net]
    return (now - first) / 1e3, {name: [edges[net], high[net] / (now - first)] for net, all_ in names.items() for name in all_}


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    with open(sys.argv[1], encoding="ascii") as f:
        length, nets = read(f)
    print(length)
    for name, (n, share) in nets.items():
        print(name, n, f"{share:.6f}")
