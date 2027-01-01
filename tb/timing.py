"""The routed netlist with the delays of its own wires and cells, for Icarus Verilog (`python3 run.py timing ...`).

OpenSTA writes them into an SDF file per corner: each wire, each path through a cell, and how long a flip-flop or an SRAM wants its inputs to stand still.  Icarus
can read SDF, but looks through all 30,000 cells for every line, which would take longer than the simulation.  So the numbers become parameters here: each cell model gets
one for every number in its `specify` block, and each instance its own values.  The delays and the checks are those of IHP's models and of Icarus.

A number of the SDF file that has no place in the model is an error, and so is a place that gets no number.

Needs an Icarus that carries out $setuphold, $recrem and $width: 12 reads over them, that of the OSS CAD Suite has them.
"""
import math
import os
import re
import stat

CHIP = "tt_um_cop4047_proto_emu"
CORNERS = {"slow": "nom_slow_1p08V_125C", "typ": "nom_typ_1p20V_25C", "fast": "nom_fast_1p32V_m40C"}
FF, SRAM = "sg13cmos5l_dfrbpq_1", "RM_IHPSG13_1P_64x16_c2"
WIDTHS = {"A_ADDR": 6, "A_DIN": 16}
# What takes a signal at any time, and which check that can break: the data of the first flip-flops behind the input pins, and the end of the reset at the two that release it.
SYNCHRONISERS = {r"\\u_core\.u_sync\.s1\[\d+\]": "$setuphold", r"\\u_rst\.s1|rst_s_n": "$recrem"}
RESET_NS = 20                              # so long what a falling reset changes can be on its way through the logic: a clock period, and the way of the clock to the cells


def plain(text):
    """A condition without spaces and brackets around it."""
    text = re.sub(r"\s", "", text)
    while text.startswith("(") and text.endswith(")"):
        text = text[1:-1]
    return text


# ------------------------------------------------------------------ the SDF file
def read_sdf(path):
    """{(pin, pin): (rise, fall)} for the wires, {instance: {(kind, ...): number}} for the cells.  The middle one of three numbers."""
    def value(text):
        return float(text.split(":")[1])
    num = r"\((-?[\d.]+:-?[\d.]+:-?[\d.]+)\)"
    wires, cells, here, cond = {}, {}, None, ""

    def put(key, v):
        assert key not in here, f"twice in the SDF file: {key}"
        here[key] = value(v)
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if m := re.fullmatch(rf"\(INTERCONNECT (\S+) (\S+) {num}(?: {num})?\)", line):
                name = m[2].replace("\\", "")
                assert name not in wires and "-" not in line, line
                wires[name] = value(m[3]), value(m[4] or m[3])
            elif m := re.fullmatch(r"\(INSTANCE ?(\S*)\)", line):
                here = cells[m[1].replace("\\", "")] = {}
            elif m := re.fullmatch(r"\(COND (.*?)", line):
                cond = plain(m[1])
            elif m := re.fullmatch(rf"\(IOPATH (\S+) (\S+) (?:{num}|\(\)) {num}\)\)?", line):
                if m[3]:
                    put(("path", cond, m[1], m[2], "rise"), m[3])
                put(("path", cond, m[1], m[2], "fall"), m[4])
                cond = ""
            elif m := re.fullmatch(rf"\((SETUP|HOLD|RECOVERY|REMOVAL) (?:\(COND \w+ )?\((\w+) (\S+?)\)\)? (?:\(COND \w+ )?\(posedge \w+\)\)? {num}\)", line):
                put((m[1], m[2], m[3]), m[4])
            elif m := re.fullmatch(rf"\(WIDTH \((\w+) (\w+)\) {num}\)", line):
                put(("WIDTH", m[1], m[2]), m[3])
            else:
                assert re.match(r"\)|\((CELL|CELLTYPE|DELAY|ABSOLUTE|TIMINGCHECK|DELAYFILE|SDFVERSION|DESIGN|DATE|VENDOR|PROGRAM|VERSION|DIVIDER|VOLTAGE|PROCESS|TEMPERATURE|TIMESCALE)\b", line), line
                assert "TIMESCALE" not in line or line == "(TIMESCALE 1ns)"
    return wires, cells


# ------------------------------------------------------------------ the models
def with_parameters(model):
    """The model with a parameter for every number of its specify block, and the names of these parameters by the keys of read_sdf()."""
    names = {}

    def p(*key):
        assert key not in names, key
        names[key] = f"T{len(names)}"
        return names[key]

    def statement(s):
        if m := re.fullmatch(r"(?:if (\(.*?\)) |(ifnone) )?\((\w+) => (\w+)\) = 0", s):
            key = "path", plain(m[1] or ""), m[3], m[4]
            return f"{s[:-1]}({p(*key, 'rise')}, {p(*key, 'fall')})"
        if m := re.fullmatch(r"\(posedge (\w+) => \((\S+?)\s*\+:\s*\S+\)\) = 0", s):
            key = "path", "", m[1], m[2]
            return f"{s[:-1]}({p(*key, 'rise')}, {p(*key, 'fall')})"
        if m := re.fullmatch(r"\(negedge (\w+) => \((\w+)\+:1'b0\)\) = 0", s):
            return s[:-1] + p("path", "", m[1], m[2], "fall")
        # the data comes second in $setuphold, the reset first in $recrem
        m = re.fullmatch(r"(\$setuphold) (\(.*?, )(posedge|negedge) ([\w\[\]]+)(, )0, 0(,.*)", s) or re.fullmatch(r"(\$recrem) (\()(posedge) (\w+)(, posedge \w+, )0, 0(,.*)", s)
        if m:
            a, b = ("SETUP", "HOLD") if m[1] == "$setuphold" else ("RECOVERY", "REMOVAL")
            return f"{m[1]} {m[2]}{m[3]} {m[4]}{m[5]}{p(a, m[3], m[4])}, {p(b, m[3], m[4])}{m[6]}"
        if m := re.fullmatch(r"\$width ?\((\w+) (\w+), 0, ?0, ?notifier\)", s):
            return f"$width ({m[1]} {m[2]}, {p('WIDTH', m[1], m[2])}, 0, notifier)"
        raise AssertionError(f"what is this? {s}")
    head, block, tail = re.fullmatch(r"(.*?\bspecify\b)(.*?)(\bendspecify\b.*)", model, re.S).groups()
    block = "".join(f"\n  {statement(' '.join(s.split()))};" for s in re.sub(r"//.*", "", block).split(";") if s.strip())
    first = head.index(";") + 1                                         # behind the list of ports
    parameters = f"\nparameter real {', '.join(f'{n} = 0' for n in names.values())};" if names else ""
    return f"{head[:first]}{parameters}{head[first:]}{block}\n{tail}", names


def sram_by_bits(text):
    """IHP's model of the program store with all its checks, one for each bit of a bus: Icarus wants single bits, and the SDF file has a number for each."""
    text = re.sub(r"`timescale.*", "`timescale 1ns/1ps", text)          # 10 ps would be too coarse
    lines = []
    for line in text.splitlines():
        if "$setuphold" in line:
            line = re.sub(r"1\.0 ?, ?1\.0, ?", "0, 0,", line).strip()
            line = re.sub(r"\$setuphold\((.*?), (pos|neg)edge", r"$setuphold (\1, \2edge", line)
            bus = next((b for b in ("A_ADDR", "A_DIN") if re.search(rf"edge {b}\b", line)), None)
            lines += [re.sub(rf"\b{bus}(_DELAY)?\b", rf"{bus}\1[{i}]", line) for i in range(WIDTHS[bus])] if bus else [line]
        elif "$width" in line:
            lines.append(line.replace("1.0", "0"))
        elif "*>" in line:
            pass                                                        # Icarus has no paths to single bits either: these delays are put behind the pins
        else:
            lines.append(line)
    return "\n".join(lines) + "\n"


# ------------------------------------------------------------------ the chip
def build(layout, corner, lib, udp, sram, work):
    """Writes the chip with its delays into the directory `work`.  Returns the source files, and for each synchroniser the check that it may miss."""
    corner = CORNERS[corner]
    wires, cells = read_sdf(os.path.join(layout, "sdf", corner, f"{CHIP}__{corner}.sdf"))
    with open(os.path.join(layout, "nl", f"{CHIP}.nl.v"), encoding="utf-8") as f:
        netlist = f.read()
    with open(lib, encoding="utf-8") as f:
        text = f.read()
    with open(sram[1], encoding="utf-8") as f:
        text += sram_by_bits(f.read())
    models = {m[1]: m[0] for m in re.finditer(r"^module (\w+) .*?^endmodule", text, re.M | re.S)}
    used, free = {}, {}
    # A synchroniser whose input changes at the clock takes the old or the new value.  The model makes that X, for ever: these get one that reports the violation and goes on.
    models[FF + "_async"], n = re.subn(r"(wire power_aware_notifier = )notifier;", r"\g<1>1'b0;", models[FF].replace(FF, FF + "_async", 1))
    assert n == 1

    def instance(m):
        cell, name, pins = m.groups()
        key = name.removeprefix("\\")
        if cell == FF:
            q = re.search(r"\.Q\((\S+?) ?\)", pins)[1]
            for pattern, check in SYNCHRONISERS.items():
                if re.fullmatch(pattern, q):
                    cell += "_async"
                    free[key] = check
        if cell not in used:
            used[cell] = with_parameters(models[cell]) if re.search(r"\bspecify\b", models[cell]) else (models[cell], {})
        delayed, values = [], cells.pop(key, {})

        def pin(p):
            bits = [b.strip() for b in p[2].strip("{}").split(",")]
            for i, net in enumerate(bits):
                port = p[1] + (f"[{len(bits) - 1 - i}]" if p[2].startswith("{") else "")
                to = f"{key}.{port}"
                if p[1] == "A_DOUT":
                    d = [values.pop(("path", "", "A_CLK", port, edge)) for edge in ("rise", "fall")]
                    delayed.append(f"wire early{pin.n}; assign #({d[0]}, {d[1]}) {net} = early{pin.n};\n")
                    bits[i] = f"early{pin.n}"
                    pin.n += 1
                elif (d := wires.pop(to, None)) and max(d) > 0:
                    delayed.append(f"wire #({d[0]}, {d[1]}) late{pin.n} = {net} ;\n")
                    bits[i] = f"late{pin.n}"
                    pin.n += 1
            return f".{p[1]}(" + (f"{{{' , '.join(bits)} }}" if p[2].startswith("{") else bits[0] + " ") + ")"
        pin.n = instance.n
        pins = re.sub(r"\.(\w+)\((\{.*?\}|[^{].*?)\)(?=,|$)", pin, " ".join(pins.split()))
        instance.n = pin.n
        names = used[cell][1]
        assert values.keys() == names.keys(), f"{cell} {name}: {sorted(values.keys() ^ names.keys())}"
        return "".join(delayed) + f"{cell} #({', '.join(f'.{names[k]}({v})' for k, v in values.items())}) {name} ({pins});" if names else "".join(delayed) + f"{cell} {name} ({pins});"
    instance.n = 0
    netlist = re.sub(r"^\s*((?:sg13cmos5l|RM)_\w+)\s+(\\\S+|\w+)\s*\((.*?)\);", lambda m: "\n" + instance(m), netlist, flags=re.M | re.S)
    assert sorted(free.values()) == ["$recrem"] * 2 + ["$setuphold"] * 16, free
    # what is left: the wires to the output pins, which are left out, less than 0.1 ns, and cells without any number
    assert all(re.fullmatch(r"(uo_out|uio_out|uio_oe)\[\d\]", w) and max(d) < 0.1 for w, d in wires.items()), list(wires.items())[:5]
    assert not any(cells.values()), [c for c, v in cells.items() if v][:5]
    path = os.path.join(work, "chip.v")
    with open(path, "w", encoding="utf-8") as f:
        f.write("`timescale 1ns/1ps\n" + "\n".join(model for model, _ in used.values()) + "\n" + netlist)
    return [udp, path, sram[0]], free


def tools(work):
    """Icarus from the OSS CAD Suite, for cocotb: its own start script would give the simulator another Python than the one that runs cocotb.
    Line by line, because cocotb writes into the same log."""
    suite = os.environ.get("OSS_CAD_SUITE", os.path.expanduser("~/osscad/oss-cad-suite"))
    vvp, lib = os.path.join(suite, "libexec", "vvp"), os.path.join(suite, "lib")
    assert os.path.exists(vvp), "set OSS_CAD_SUITE to the directory of the OSS CAD Suite"
    bin_, libs = os.path.join(work, "bin"), os.path.join(work, "lib")
    os.mkdir(bin_), os.mkdir(libs)
    os.symlink(os.path.join(lib, "libvvp.so.1"), os.path.join(libs, "libvvp.so.1"))
    record = " -vcd" if "RECORD" in os.environ else ""                   # the last word counts, and cocotb has said -none
    for name, text in ("iverilog", f'exec "{suite}/bin/iverilog" "$@"'), ("vvp", f'LD_LIBRARY_PATH="{libs}" exec stdbuf -oL "{vvp}" -M "{lib}/ivl" "$@"{record}'):
        with open(os.path.join(bin_, name), "w") as f:
            f.write(f"#!/bin/sh\n{text}\n")
        os.chmod(os.path.join(bin_, name), stat.S_IRWXU)
    os.environ["PATH"] = bin_ + os.pathsep + os.environ["PATH"]


def violations(log, free):
    """Every missed setup, hold, recovery, removal or pulse width: the lines about those that must not be, and how many are allowed.

    Allowed is the one check of a synchroniser that `free` has for it, and setup and hold times while a reset begins: the pin rst_n clears the chip at once, at any moment of the clock.
    Its end is in step with the clock, so nobody else may miss a recovery time.
    test_top.boot() writes down when it does.  The last number is how many of these were in an SRAM, which a reset does not clear (docs/HOST.md)."""
    resets = [float(n) for n in re.findall(r"rst_n falls at ([\d.]+) ns", log)]
    found = re.findall(r"Timing violation: (.*?) at ([\d.]+(?:e\+\d+)?) \(module units\)(.*?), \S+, scope=\w+\.(\S+)$", log, re.M)
    assert len(found) == log.count("Timing violation"), "a torn line in the log"
    bad, at_sync, at_reset, in_store = [], 0, 0, 0
    for check, when, numbers, name in found:
        name = name.removeprefix("\\")
        rounded = 10 ** math.floor(math.log10(max(float(when), 1))) / 1e5 / 2        # six digits are printed, so behind 1 ms this is 5 ns
        if check.split()[0] == free.get(name):
            at_sync += 1
        elif check.startswith("$setuphold") and any(-rounded <= float(when) - t < RESET_NS + rounded for t in resets):
            at_reset += 1
            in_store += ".u_imem." in name
        else:
            bad.append(f"{check} of {name} at {when} ns{numbers}")
    return bad, at_sync, at_reset, in_store
