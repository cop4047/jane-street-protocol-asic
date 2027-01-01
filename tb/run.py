#!/usr/bin/env python3
"""Builds and runs one testbench in a directory of its own, so that several can run at the same time.

    python3 run.py core|units|protocols|random|adversarial|top|link|gates|gates-link|timing|timing-link  all|name of a test  shard

timing: the routed netlist with the delays of its wires and cells (timing.py).  CORNER is slow, typ or fast.  Before that, once for each corner,
    LAYOUT=directory `final` of a LibreLane run  python3 run.py timing-build
RECORD=file.vcd writes down every net while both threads run.
"""
import os
import re
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET

from cocotb_tools.runner import get_runner

import timing

TB = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TB)
RTL = ["proto_sync2.sv", "proto_rst_sync.sv", "proto_fifo.sv", "proto_imem.sv", "proto_dpll.sv", "proto_learner.sv", "crc_hunter.sv", "rule_dict.sv", "proto_race.sv", "do_stream.sv", "thread_bridge.sv", "proto_thread.sv", "proto_core.sv", "proto_host_spi.sv",
       "tt_um_cop4047_proto_emu.v"]
SRAM = [os.path.join(TB, "ihp", f) for f in ("RM_IHPSG13_1P_core_behavioral.v", "RM_IHPSG13_1P_64x16_c2.v")]      # IHP's model of the program store
CHIP = "tt_um_cop4047_proto_emu"


def connect_delayed(src, dst):
    """The cell models see their inputs through nets that the timing checks drive ('delayed_D').  Icarus has no timing checks, so
    the nets are connected here.  10 ps on everything but the clocks keep a flip-flop from seeing data of the same edge; the
    clock pins are used directly, because one more event per flip-flop and edge would halve the speed of the simulation."""
    clocks = ("CLK", "GATE", "GATE_N")

    def wires(m):
        names = [n.strip() for n in m[1].split(",")]
        assert all(n.startswith("delayed_") for n in names), m[0]
        return " ".join(f"wire #0.01 {n} = {n[8:]};" for n in names if n[8:] not in clocks)
    with open(src, encoding="utf-8") as f:
        text, n = re.subn(r"\bwire (delayed_[^;]*);", wires, f.read())
    text = re.sub(r"\bdelayed_(%s)\b" % "|".join(clocks), r"\1", text)
    assert n, "no delayed nets: has the cell library changed?"
    with open(dst, "w", encoding="utf-8") as f:
        f.write(text)
    return dst


def delay_inputs(src, dst):
    """The same 10 ps in front of IHP's model of the program store, for the same reason: the cells change their outputs at the very edge that it samples.
    And if A_DLY is not 1, the model prints an error and calls $stop, which a simulation without a terminal survives: here that ends the run."""
    with open(src, encoding="utf-8") as f:
        text = f.read()
    assert text.count("$stop;") == 2
    text = text.replace("$stop;", "$fatal(1);")
    for port, width in (("A_MEN", ""), ("A_WEN", ""), ("A_REN", ""), ("A_ADDR", "[5:0] "), ("A_DIN", "[15:0] ")):
        text, n = re.subn(rf"\.{port}\({port}\)", f".{port}(late_{port})", text)
        assert n == 1, port
        text = text.replace("`ifdef FUNCTIONAL", f"wire {width}#0.01 late_{port} = {port};\n`ifdef FUNCTIONAL", 1)
    with open(dst, "w", encoding="utf-8") as f:
        f.write(text)
    return dst


def build_timing(corner):
    """All tests of a corner share one simulator: to put the delays into the netlist and compile it takes longer than some of them."""
    work = os.path.join(ROOT, "build", "timing", corner)
    shutil.rmtree(work, ignore_errors=True)
    os.makedirs(work)
    with tempfile.TemporaryDirectory() as bin_:
        timing.tools(bin_)
        sources, free = timing.build(os.environ["LAYOUT"], corner, *(os.path.join(ROOT, "build", "pdk", f"sg13cmos5l_{f}.v") for f in ("stdcell", "udp")), SRAM, work)
        get_runner("icarus").build(sources=[*sources, os.path.join(TB, "record.v")], hdl_toplevel=CHIP, build_dir=work, build_args=["-gspecify", "-s", "record"],
                                     timescale=("1ns", "1ps"), always=True, log_file=os.path.join(work, "build.log"))
    with open(os.path.join(work, "synchronisers"), "w") as f:
        f.write("".join(f"{name} {check}\n" for name, check in sorted(free.items())))
    print(f"{corner}: {work}")


def main(kind, part="all", shard="0"):
    corner = os.environ.get("CORNER", "slow")
    if kind == "timing-build":
        return build_timing(corner)
    timed = kind in ("timing", "timing-link")
    src = os.environ.get("RTL_DIR", os.path.join(ROOT, "src"))
    sources, defines = [*SRAM, *(os.path.join(src, f) for f in RTL)], {"FUNCTIONAL": 1}        # FUNCTIONAL: the models without their timing checks, which Icarus does not have
    if kind in ("gates", "gates-link"):
        sources = [os.path.join(ROOT, "build", *f) for f in (("pdk", "sg13cmos5l_udp.v"), ("pdk", "sg13cmos5l_stdcell.v"), ("netlist.v",))] + SRAM
    gates = kind in ("gates", "gates-link", "timing", "timing-link")
    top, module = {"core": ("proto_core", "test_core"), "units": ("proto_core", "test_units"), "protocols": ("proto_core", "test_protocols"), "random": ("proto_core", "test_random"),
                   "adversarial": ("proto_core", "test_adversarial"),
                   "link": (CHIP, "test_random"), "gates-link": (CHIP, "test_random"), "timing-link": (CHIP, "test_random")}.get(kind, (CHIP, "test_top"))
    sys.path.insert(0, TB)
    os.environ["PYTHONPATH"] = os.pathsep.join([TB, os.environ.get("PYTHONPATH", "")])
    with tempfile.TemporaryDirectory(prefix=f"proto_{kind}_{shard}_") as work:      # on the Linux disk: /mnt/c is slow
        if kind in ("gates", "gates-link"):
            sources[1] = connect_delayed(sources[1], os.path.join(work, "cells.v"))
            sources[-1] = delay_inputs(sources[-1], os.path.join(work, "sram.v"))
        r, build, log = get_runner("icarus"), work, None
        if timed:
            timing.tools(work)
            build, log = os.path.join(ROOT, "build", "timing", corner), os.path.join(work, "log")
            r.build(sources=[os.path.join(build, "chip.v")], hdl_toplevel=top, build_dir=build, timescale=("1ns", "1ps"))      # compiles nothing, as the result is newer; test() wants it
        else:
            r.build(sources=sources, hdl_toplevel=top, build_dir=work, defines=defines, build_args=["-g2012"], timescale=("1ns", "1ps"), always=True)
        xml = r.test(hdl_toplevel=top, test_module=module, build_dir=build, test_dir=work, results_xml=os.path.join(work, "results.xml"),
                     log_file=log, plusargs=[f"+record={os.environ['RECORD']}"] if timed and "RECORD" in os.environ else [],
                     test_filter=None if part == "all" else part + "$", extra_env={"SHARD": shard, "GATES": str(int(gates)), "TIMING": str(int(timed))})
        cases = [c for c in ET.parse(xml).getroot().iter("testcase") if c.find("skipped") is None]
        bad = [c.get("name") for c in cases if c.find("failure") is not None or c.find("error") is not None]
        missed, seen = [], ""
        if log:
            with open(log, encoding="utf-8") as f, open(os.path.join(build, "synchronisers"), encoding="utf-8") as g:
                text, free = f.read(), dict(line.split() for line in g)
            missed, at_sync, at_reset, in_store = timing.violations(text, free)
            seen = f" ({corner}), {len(missed)} timing violations; allowed: {at_sync} at the synchronisers, {at_reset} when a reset began, {in_store} of them in a program store"
            off = [float(n) for n in re.findall(r"outputs off after ([\d.]+) ns", text)]
            seen += f"; outputs off at most {max(off)} ns after rst_n" if off else ""
            if missed or bad:
                print("\n".join(missed[:10]) + "\n" + text[-6000:])
    print(f"{kind} {part} {shard}: {len(cases) - len(bad)} of {len(cases)} passed" + seen + (f", FAILED: {bad}" if bad else ""))
    return 1 if bad or missed or not cases else 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:4]))
