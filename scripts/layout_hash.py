#!/usr/bin/env python3
"""Is the layout of another run the same one, down to each wire?  Compares a GDS and the SPEF of its extracted wires with scripts/layout.sha256:

    python3 scripts/layout_hash.py final/gds/NAME.gds final/spef/nom/NAME.nom.spef

Both files contain the time at which they were written, so their own SHA-256 is never the same twice.  Here the times, the version and the name of the library are left out, and the
order of the shapes in a cell, which means nothing in GDS.  Everything else counts.  There are four parts, so that a difference says where to look:

    cells   every cell but the top level: the library, the SRAM macros, vias
    places  what stands in the top level: name, place and orientation of each cell, vias included
    wires   the shapes and labels of the top level
    rc      the resistances and capacitances that the extraction has found, from which the delays and the power are calculated

Ends with an error if a part differs.  With --annotate in front of the files, for the workflow: the same as an annotation of the run, and a difference is only reported, because
another machine can place and route a little differently.  With --write the two files become the ones to compare with.
"""
import hashlib
import os
import struct
import sys

REFERENCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "layout.sha256")
TOP = "tt_um_cop4047_proto_emu"
PARTS = "cells", "places", "wires", "rc"
# Record types of GDSII
HEADER, BGNLIB, LIBNAME, UNITS, ENDLIB, BGNSTR, STRNAME, ENDSTR, ENDEL = 0, 1, 2, 3, 4, 5, 6, 7, 0x11
ELEMENTS = {0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x15, 0x2D}                                       # BOUNDARY, PATH, SREF, AREF, TEXT, NODE, BOX
PLACED = {0x0A, 0x0B}


def records(data):
    """Type, beginning and end of each record."""
    at = 0
    while True:
        if at + 4 > len(data):
            raise ValueError("the GDS ends without ENDLIB")
        size, kind = struct.unpack_from(">HB", data, at)
        if size < 4 or at + size > len(data):
            raise ValueError(f"no GDS record at byte {at}")
        yield kind, at, at + size
        if kind == ENDLIB:
            return
        at += size


def gds_parts(data, top=TOP):
    """SHA-256 of cells, places and wires, and how many of each there are."""
    units, cells, name, elements, start = b"", {}, None, None, None
    for kind, begin, end in records(data):
        if start is not None:                                                               # inside an element, which is kept as it is
            if kind == ENDEL:
                elements[start[0] in PLACED].append(data[start[1]:end])
                start = None
        elif kind in ELEMENTS:
            start = kind, begin
        elif kind == BGNSTR:                                                                # holds two times
            elements = [], []
        elif kind == STRNAME:
            name = data[begin + 4:end].rstrip(b"\0").decode("ascii")
        elif kind == ENDSTR:
            if name in cells:
                raise ValueError(f"two cells with the name {name}")
            cells[name] = elements
        elif kind == UNITS:
            units = data[begin:end]
        elif kind not in (HEADER, BGNLIB, LIBNAME, ENDLIB):
            raise ValueError(f"unexpected GDS record {kind:#x} at byte {begin}")
    if top not in cells:
        raise ValueError(f"no cell {top}")

    def digest(items):
        h = hashlib.sha256(units)
        for item in sorted(items):
            h.update(struct.pack(">I", len(item)) + item)
        return h.hexdigest()
    shapes, placed = cells.pop(top)
    others = [cell.encode() + b"\0" + digest(s).encode() + digest(p).encode() for cell, (s, p) in cells.items()]
    return {"cells": (digest(others), len(others)), "places": (digest(placed), len(placed)), "wires": (digest(shapes), len(shapes))}


def spef_part(data):
    """SHA-256 of a SPEF file without the line with its date, and the number of nets."""
    lines = data.splitlines(keepends=True)
    kept = [line for line in lines if not line.startswith(b"*DATE ")]
    if len(lines) - len(kept) != 1:
        raise ValueError("a SPEF file has one line *DATE")
    return hashlib.sha256(b"".join(kept)).hexdigest(), sum(line.startswith(b"*D_NET ") for line in kept)


def parts(gds, spef):
    with open(gds, "rb") as f:
        found = gds_parts(f.read())
    with open(spef, "rb") as f:
        found["rc"] = spef_part(f.read())
    return found


def reference():
    with open(REFERENCE, encoding="ascii") as f:
        return {part: sha for sha, part in (line.split() for line in f)}


def main(args):
    option = args.pop(0) if args[:1] in (["--annotate"], ["--write"]) else None
    if len(args) != 2:
        return __doc__
    found = parts(*args)
    if option == "--write":
        with open(REFERENCE, "w", encoding="ascii", newline="\n") as f:
            f.writelines(f"{found[part][0]}  {part}\n" for part in PARTS)
    known = reference()
    lines = [f"{part}: {found[part][1]:,} with sha256 {found[part][0]}" + ("" if found[part][0] == known[part] else "   <-- not the one in scripts/layout.sha256") for part in PARTS]
    differ = [part for part in PARTS if found[part][0] != known[part]]
    print("\n".join(lines))
    if option == "--annotate":
        verdict = f"another layout than in scripts/layout.sha256: {', '.join(differ)}" if differ else "the same layout as in scripts/layout.sha256"
        print("::notice title=Places and wires::" + "%0A".join([verdict, *lines]))
        return 0
    return f"{len(differ)} of {len(PARTS)} parts differ" if differ else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
