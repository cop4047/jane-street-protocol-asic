#!/usr/bin/env python3
"""The voltage drop right behind a clock edge, when the clock tree and the flip-flops take their charge, with the decap cells between VPWR and VGND (needs numpy and scipy):

    python3 scripts/peak_drop.py DIR LAYOUT RECORD.vcd [--feed top] [--clock busiest] [--cap 10] [--step 20] [--until 16360] [--sram 3000] [--half] [--corner fast] [--clocks FILE]

DIR      what scripts/peak_drop.tcl has written for both nets.
LAYOUT   `final` of the LibreLane run.
RECORD   `make record KEEP=1 LAYOUT=...` in tb/: every edge of every net, with the delays of the layout.
--feed   the end of the stripes where the current enters: top, bottom or both.      --clock  the clock in which the logic has its highest peak, or one with a median peak
--cap    fF per um2 of gate in a decap cell.  The process specification has an oxide of 2.45 and 2.65 nm, and at most 2.85, which is 12.1 fF: 10 leaves out a sixth for the channel and the gate.
--step   ps.      --until  ps behind the clock edge.      --sram  ps in which an SRAM takes its charge, which the PDK does not say; its data come after 3000, in the fast corner after 1830.
--half   half of the charge of the clock nets at the falling edge, as if half of their capacitance were to VPWR.  Otherwise all at the rising one.
--corner fast: 1.32 V and -40 C, for a DIR and a RECORD from there.
--clocks  writes for each cell of the clock tree the lowest and the highest drop in mV while the rising edge of clk goes through it, for scripts/peak_hold.py.

Each edge takes its charge as a triangle as long as the edge.  Left out, all of which would hold the voltage up: the capacitance of cells that do not switch, of the wells and inside the SRAMs.
Left out, which would pull it down: whatever lies outside the tile.  The ends of the stripes stand still.
"""
import argparse
import re

import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import splu

PERIOD, BEFORE = 16660, 300                                             # ps, ps in front of the clock edge where the calculation begins
FLOP, SRAM = "sg13cmos5l_dfrbpq_1", "RM_IHPSG13_1P_64x16_c2"
GATE = {"sg13cmos5l_decap_8": 2.84, "sg13cmos5l_decap_4": 1.42}         # um2, NMOS and PMOS together, from the netlist of the cells
# For each corner: volts, and pJ of the library at the slew of the clock leaves: [rising, falling edge of CLK][D][Q], an edge of Q, and a read of the SRAM
# At the end ps: from the clock edge of a flip-flop to the middle of its charge, how long it takes that, and the same length for an SRAM
CORNERS = {"typ": (1.2, (((.01075, 0), (0, .01098)), ((.01064, .03512), (.02062, .02104))), .0251, 11.02, 60, 160, 3000),
           "fast": (1.32, (((.01285, 0), (0, .01311)), ((.01292, .04481), (.02527, .02568))), .0314, 13.42, 40, 110, 1830)}
GROUPS = "clock tree", "logic", "flip-flops", "SRAMs"


def plain(name):
    return name.replace("\\", "").strip()


def powers(path):
    """{cell: (W inside, W at the output)} of a report of OpenSTA."""
    rows = (line.split() for line in open(path))
    return {plain(r[4]): (float(r[0]), float(r[1])) for r in rows if len(r) == 5 and r[0][0].isdigit()}


def edges(path):
    """ps, number of the net and new level of each change, and {net: number}."""
    ids, code, now, times, nets, levels = {}, {}, 0, [], [], []
    with open(path, encoding="ascii") as f:
        for line in f:
            if line.startswith("$var"):
                _, _, bits, c, name = line.split()[:5]
                if bits == "1" and not re.fullmatch(r"(late|early)\d+", plain(name)):
                    ids[plain(name)] = code.setdefault(c, len(code))
            elif line.startswith("$enddefinitions"):
                break
        for line in f:
            if line[0] == "#":
                now = int(line[1:])
            elif line[0] in "01" and line[1:-1] in code:
                times.append(now)
                nets.append(code[line[1:-1]])
                levels.append(line[0] == "1")
            elif line.startswith("$dumpoff"):
                break
    return np.array(times), np.array(nets), np.array(levels), ids


def charges(folder, netlist, vcd, clock, sram_ps, half, corner):
    """Rows of cell, ps behind the clock edge, ps that it takes, pC, group for one clock of the record, the names of the cells, and {cell of the clock tree: when the clock edge goes through it}."""
    V, FLOP_CLOCK, FLOP_Q, SRAM_READ, flop_ps, flop_long, _ = CORNERS[corner]                                       # noqa: N806
    t, n, up, ids = edges(vcd)
    count, real = max(ids.values()) + 1, t > t[0]                       # the record begins with the level of every net, which is no edge
    span = t[-1] - t[0]
    often = np.bincount(n[real], minlength=count)
    tree = often > 1.95 * span / PERIOD
    recorded, one = powers(f"{folder}/rec.pow"), powers(f"{folder}/one.pow")
    load, slew, inside, driver, names = np.zeros((2, count)), np.full((2, count), 50.), np.zeros(count), np.full(count, -1), []
    for name, kind, net, *slews in map(str.split, open(f"{folder}/cells.txt")):
        name, net = plain(name), plain(net)
        names.append(name)
        if net not in ids:
            continue
        k = ids[net]
        driver[k] = len(names) - 1
        slew[:, k] = [float(s) * 1e3 / .6 if "INF" not in s else 50 for s in reversed(slews)]                       # from 20 to 80 % in the library
        q = one[name][1] * PERIOD / V * (1 if tree[k] else 2) / (16 if kind == SRAM else 1)                         # W ps / V = pC; the 16 outputs of an SRAM are one number
        load[:, k] = (q / 2, q / 2) if half and tree[k] else (0, q)     # at a falling edge the load only discharges into the ground beside it
        if kind == FLOP:
            inside[k] = FLOP_Q / V
        elif kind != SRAM and often[k]:
            inside[k] = (recorded[name][0] * span / often[k] if recorded[name][0] else one[name][0] * PERIOD) / V   # OpenSTA leaves out what is behind the SRAMs
    q = np.where(real, load[up.astype(int), n] + inside[n], 0)

    starts = t[(n == ids["clk"]) & up & real][:-1]
    logic = ~tree[n]
    bins = np.convolve(np.bincount((t[logic] - t[0]) // 50, weights=q[logic], minlength=span // 50 + 1), np.ones(4), "same")
    peak = np.array([bins[a:a + PERIOD // 50].max() for a in (starts - t[0]) // 50])
    order = np.argsort(-peak)
    start = starts[order[0 if clock == "busiest" else len(order) // 2]]
    now = real & (driver[n] >= 0) & (t >= start - BEFORE) & (t < start - BEFORE + PERIOD)
    rows = [np.c_[driver[n[now]], t[now] - start, slew[up[now].astype(int), n[now]], q[now], np.where(tree[n[now]], 0, 1)]]

    text, more = open(netlist).read(), []
    first = {(k, u): a for a, k, u in zip(t[now][::-1], n[now][::-1], up[now][::-1])}
    level = np.zeros((2, count), bool)
    for u in 1, 0:                                                      # the levels right in front of the first edge of each kind at a flip-flop
        flops = [(plain(m[1]), {a: ids[plain(b)] for a, b in re.findall(r"\.(CLK|D|Q)\s*\(([^)]*)\)", m[2])}) for m in re.finditer(FLOP + r" (\S+) \((.*?)\);", text, re.S)] if u else flops
        seen = t < min(first[p["CLK"], u] for _, p in flops)
        level[u, n[seen]] = up[seen]
        for name, p in flops:
            pj = FLOP_CLOCK[1 - u][int(level[u, p["D"]])][int(level[u, p["Q"]])]
            more.append((name, first[p["CLK"], u] - start + flop_ps, flop_long, pj / V, 2))
    for m in re.finditer(SRAM + r" (\S+)\s*\(\.A_CLK\(([^)]*)\)", text):
        more.append((plain(m[1]), first[ids[plain(m[2])], 1] - start + sram_ps / 2, sram_ps, SRAM_READ / V, 3))
    rows.append(np.array([(len(names) + i, *row[1:]) for i, row in enumerate(more)]))
    during, edge = {}, {}
    for k, a, u in zip(n[now], t[now] - start, up[now]):
        if tree[k] and 0 <= a < PERIOD / 2:
            edge.setdefault(k, (a - slew[int(u), k] / 2, a + slew[int(u), k] / 2))
    edge.setdefault(ids["clk"], (0, 0))
    for m in re.finditer(r"^ *sg13cmos5l_(?:buf|inv)_\d+ (\S+) \((.*?)\);", text, re.M | re.S):
        pins = {a: ids.get(plain(b)) for a, b in re.findall(r"\.(\w+)\s*\(([^)]*)\)", m[2])}
        k = pins.get("X", pins.get("Y"))
        if k is not None and tree[k]:
            during[plain(m[1])] = edge[pins["A"]][0], edge[k][1]
    return np.concatenate(rows), names + [row[0] for row in more], during


def grid(folder, net, feed, volts_at):
    """Conductances between the nodes that are free, and {cell: numbers of its nodes}."""
    ids, a, b, g, fed, amps = {}, [], [], [], [], []
    for line in open(f"{folder}/{net}.sp"):
        if line[0] == "R":
            _, x, y, r = line.split()
            a.append(ids.setdefault(x, len(ids)))
            b.append(ids.setdefault(y, len(ids)))
            g.append(1 / max(float(r[2:]), 1e-6))
        elif line[0] == "V":
            fed.append(line.split()[1])
        elif line[0] == "I":
            amps.append((line.split()[1], abs(float(line.split()[4]))))
    if feed != "top":                                                   # the lowest node of each stripe
        low = {}
        for name in ids:
            kind, layer, x, y = name.split("_")
            if kind == "Node" and layer == "Metal4":
                low[x] = min(low.get(x, (1e12, "")), (int(y), name))
        fed = [low[name.split("_")[2]][1] for name in fed] + (fed if feed == "both" else [])
    size, free = len(ids), np.ones(len(ids), bool)
    free[[ids[name] for name in fed]] = False
    new = np.where(free, np.cumsum(free) - 1, -1)
    g = np.array(g)
    matrix = sp.coo_matrix((np.r_[g, g, -g, -g], (np.r_[a, b, a, b], np.r_[a, b, b, a])), (size, size)).tocsr()[free][:, free]
    pins, volts = {}, []
    with open(f"{folder}/{net}.v") as f:
        next(f)
        for line in f:
            name, _, layer, x, y, v = line.split(",")
            node = new[ids[f"ITermNode_{layer}_{round(float(x) * 1e3)}_{round(float(y) * 1e3)}"]]
            pins.setdefault(plain(name), []).append(node)
            volts.append((node, float(v)))
    if feed == "top":                                                   # the same currents as in OpenROAD have to give the same voltages
        current = np.zeros(matrix.shape[0])
        for name, x in amps:
            current[new[ids[name]]] += x
        drop, theirs = factor(matrix).solve(current), {"VPWR": volts_at, "VGND": 0}[net]
        assert max(abs(drop[node] - abs(theirs - v)) for node, v in volts) < 2e-5, f"{net}: not the voltages of OpenROAD"
    return matrix, pins


def factor(matrix):
    return splu(matrix.tocsc(), permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0, options={"SymmetricMode": True})


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in "folder", "layout", "record":
        p.add_argument(name)
    p.add_argument("--feed", choices=("top", "bottom", "both"), default="top")
    p.add_argument("--clock", choices=("busiest", "median"), default="busiest")
    for name, value in ("--cap", 10.), ("--step", 20.), ("--until", 16360.), ("--sram", None):
        p.add_argument(name, type=float, default=value)
    p.add_argument("--half", action="store_true")
    p.add_argument("--corner", choices=CORNERS, default="typ")
    p.add_argument("--clocks")
    o = p.parse_args()
    volts = CORNERS[o.corner][0]
    top = "tt_um_cop4047_proto_emu"
    rows, names, during = charges(o.folder, f"{o.layout}/nl/{top}.nl.v", o.record, o.clock, o.sram or CORNERS[o.corner][-1], o.half, o.corner)
    print("pC in this clock:", ", ".join(f"{g} {rows[rows[:, 4] == i, 3].sum():.1f}" for i, g in enumerate(GROUPS)), f"= {rows[:, 3].sum() * volts / PERIOD * 1e3:.2f} mW", flush=True)

    (power, above), (ground, below) = grid(o.folder, "VPWR", o.feed, volts), grid(o.folder, "VGND", o.feed, volts)
    split, size = power.shape[0], power.shape[0] + ground.shape[0]
    nodes = lambda name: (above[name], [split + k for k in below[name]])                                            # noqa: E731
    at, to, farad = [], [], []
    for kind, name in re.findall(r"(sg13cmos5l_decap_[48]) (\S+) ", open(f"{o.layout}/pnl/{top}.pnl.v").read()):
        (a, *_), (b, *_) = nodes(plain(name))
        at += [a, b, a, b]
        to += [a, b, b, a]
        farad += [GATE[kind] * o.cap * 1e-15] * 4                       # what flows through it follows from the sum of both drops
    decap = sp.coo_matrix((farad, (at, to)), (size, size)).tocsr() / (o.step * 1e-12)
    solver = factor(sp.block_diag((power, ground)) + decap)

    times = np.arange(-BEFORE, o.until + o.step, o.step)
    part = lambda x: np.where(x < 0, (1 + x) ** 2 / 2, 1 - (1 - x) ** 2 / 2)                                        # noqa: E731  # of a triangle from -1 to 1
    when, where, amps = [], [], []
    for cell, middle, length, pc, _ in rows:
        w = max(length, o.step) / 2
        k = np.arange(max(int((middle - w + BEFORE) // o.step), 0), min(int((middle + w + BEFORE) // o.step) + 1, len(times) - 1))
        if len(k):
            share = np.diff(part(np.clip((times[np.r_[k, k[-1] + 1]] - middle) / w, -1, 1)))
            for side in nodes(names[int(cell)]):
                for node in side:
                    when.append(k)
                    where.append(np.full(len(k), node))
                    amps.append(share * pc / o.step / len(side))
    current = sp.coo_matrix((np.concatenate(amps), (np.concatenate(when), np.concatenate(where))), (len(times), size)).tocsr()
    cells = [name for name in above if not name.startswith("FILLER")]
    a, b = (np.array([nodes(name)[i][0] for name in cells]) for i in (0, 1))
    drop, trace, worst = np.zeros(size), [], (0, "")
    place = {name: i for i, name in enumerate(cells)}
    buffers, seen = np.array([place[name] for name in during]), []
    for i, now in enumerate(times[1:]):
        drop = solver.solve(current[i].toarray().ravel() + decap @ drop)
        both = (drop[a] + drop[b]) * 1e3
        worst = max(worst, (both.max(), cells[both.argmax()]))
        seen.append(both[buffers])
        trace.append((now, current[i, :split].sum() * 1e3, drop[a].max() * 1e3, drop[b].max() * 1e3, both.max(), both.mean()))
    trace = np.array(trace)
    now, most, up, down, both, mean = trace.T
    if o.clocks:
        with open(o.clocks, "w") as f:
            for (name, (a, b)), mv in zip(during.items(), np.array(seen).T):
                here = mv[(now >= a) & (now <= b + o.step)]
                f.write(f"{name} {here.min():.2f} {here.max():.2f} {a:.0f} {b:.0f}\n")
    print(f"{sum(farad) / 4e-9:.2f} nF of decap cells; at most {most.max():.0f} mA, {now[most.argmax()]:.0f} ps behind the edge of clk")
    print("mV: VPWR %.1f, VGND %.1f, both at one cell %.1f (%s, %.0f ps); mean of the cells at its highest %.1f" % (up.max(), down.max(), both.max(), worst[1], now[both.argmax()], mean.max()))
    print(f"from {now[0]:.0f} to {now[-1]:.0f} ps: mean of the cells and the time {mean.mean():.2f} mV; some cell over a tenth of the highest drop for {(both > both.max() / 10).sum() * o.step:.0f} ps")


if __name__ == "__main__":
    main()
