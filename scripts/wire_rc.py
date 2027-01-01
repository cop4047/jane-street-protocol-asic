#!/usr/bin/env python3
"""Resistance and capacitance per um of each routing layer, fitted to a routed layout: the numbers of LAYERS_RC in src/config.json.

    openroad -exit -python scripts/wire_rc.py lengths ROUTED.odb LENGTHS.json      # length and vias of every net
    python3 scripts/wire_rc.py fit LENGTHS.json EXTRACTED.spef

Least squares over all signal nets with more than 5 um of wire, all of it on these layers (the capacitance of the vias is in that of the wires): C = sum of length x cap of the layer, R = sum of length x res of the layer + vias x res of a via.
"""
import json
import re
import sys

LAYERS = ["Metal2", "Metal3", "Metal4"]


def lengths(path, result):
    import odb
    db = odb.dbDatabase.create()
    odb.read_db(db, path)
    block, dec, nets = db.getChip().getBlock(), odb.dbWireDecoder, {}
    for net in block.getNets():
        wire = net.getWire()
        if net.getSigType() in ("POWER", "GROUND") or not wire:
            continue
        d, um, vias, last, layer = dec(), {}, 0, None, None
        d.begin(wire)
        while (op := d.next()) != dec.END_DECODE:
            if op in (dec.PATH, dec.JUNCTION, dec.SHORT, dec.VWIRE):
                layer, last = d.getLayer().getName(), None
            elif op in (dec.POINT, dec.POINT_EXT):
                here = d.getPoint()[:2]
                if last:
                    um[layer] = um.get(layer, 0) + (abs(here[0] - last[0]) + abs(here[1] - last[1])) / block.getDbUnitsPerMicron()
                last = here
            elif op in (dec.TECH_VIA, dec.VIA):
                vias, layer = vias + 1, d.getLayer().getName()
        nets[net.getName()] = um, vias
    with open(result, "w") as f:
        json.dump(nets, f)


def spef(path):
    """name: (pF, sum of all resistors in ohm)"""
    names, nets, net, part = {}, {}, None, None
    with open(path) as f:
        for line in f:
            assert not line.startswith(("*C_UNIT", "*R_UNIT")) or line.split()[1:] in (["1", "PF"], ["1", "OHM"]), line
            if line.startswith("*D_NET"):
                _, net, cap = line.split()
                net = names[net]
                nets[net] = [float(cap), 0.0]
            elif line.startswith("*") and not line[1].isdigit():
                part = line.split()[0]
            elif part == "*NAME_MAP" and line.startswith("*"):
                key, name = line.split()
                names[key] = name.replace("\\", "")
            elif part == "*RES" and line.strip():
                nets[net][1] += float(line.split()[3])
    return nets


def least_squares(rows, values):
    n = len(rows[0])
    m = [[sum(r[i] * r[j] for r in rows) for j in range(n)] + [sum(r[i] * v for r, v in zip(rows, values))] for i in range(n)]
    for i in range(n):
        m[i] = [x / m[i][i] for x in m[i]]
        for j in range(n):
            if j != i:
                m[j] = [x - m[j][i] * y for x, y in zip(m[j], m[i])]
    return [row[-1] for row in m]


def fit(path, extracted):
    with open(path) as f:
        nets = json.load(f)
    used = [(nets[n], c, r) for n, (c, r) in spef(extracted).items() if n in nets and sum(nets[n][0].values()) > 5 and set(nets[n][0]) <= set(LAYERS)]
    um = [[w.get(layer, 0) for layer in LAYERS] for (w, _), _, _ in used]
    cap = least_squares(um, [c for _, c, _ in used])
    res = least_squares([row + [v] for row, ((_, v), _, _) in zip(um, used)], [r for _, _, r in used])
    print(f"{len(used)} nets, {sum(map(sum, um)) / 1e6:.3f} m, {1000 * sum(c for _, c, _ in used) / sum(map(sum, um)):.3f} fF/um on average")
    for layer, c, r in zip(LAYERS, cap, res):
        print(f"{layer}  cap {c:.3e} pF/um  res {r / 1000:.3e} kOhm/um")
    print(f"via     {res[-1]:.1f} Ohm")


if __name__ == "__main__":
    {"lengths": lengths, "fit": fit}[sys.argv[1]](*sys.argv[2:])
