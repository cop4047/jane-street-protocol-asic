#!/usr/bin/env python3
"""Builds and runs one testbench in a directory of its own, so that several can run at the same time.

    python3 run.py core|units|protocols|random|adversarial|top|link|gates|gates-link  all|name of a test  shard
"""
import os
import re
import sys
import tempfile
import xml.etree.ElementTree as ET

from cocotb_tools.runner import get_runner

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
    """The same 10 ps in front of IHP's model of the program store, for the same reason: the cells change their outputs at the very edge that it samples."""
    with open(src, encoding="utf-8") as f:
        text = f.read()
    for port, width in (("A_MEN", ""), ("A_WEN", ""), ("A_REN", ""), ("A_ADDR", "[5:0] "), ("A_DIN", "[15:0] ")):
        text, n = re.subn(rf"\.{port}\({port}\)", f".{port}(late_{port})", text)
        assert n == 1, port
        text = text.replace("`ifdef FUNCTIONAL", f"wire {width}#0.01 late_{port} = {port};\n`ifdef FUNCTIONAL", 1)
    with open(dst, "w", encoding="utf-8") as f:
        f.write(text)
    return dst


def main(kind, part, shard):
    src = os.environ.get("RTL_DIR", os.path.join(ROOT, "src"))
    sources, defines = [*SRAM, *(os.path.join(src, f) for f in RTL)], {"FUNCTIONAL": 1}        # FUNCTIONAL: the models without their timing checks, which Icarus does not have
    if kind in ("gates", "gates-link"):
        sources = [os.path.join(ROOT, "build", *f) for f in (("pdk", "sg13cmos5l_udp.v"), ("pdk", "sg13cmos5l_stdcell.v"), ("netlist.v",))] + SRAM
    top, module = {"core": ("proto_core", "test_core"), "units": ("proto_core", "test_units"), "protocols": ("proto_core", "test_protocols"), "random": ("proto_core", "test_random"),
                   "adversarial": ("proto_core", "test_adversarial"),
                   "link": (CHIP, "test_random"), "gates-link": (CHIP, "test_random")}.get(kind, (CHIP, "test_top"))
    sys.path.insert(0, TB)
    os.environ["PYTHONPATH"] = os.pathsep.join([TB, os.environ.get("PYTHONPATH", "")])
    with tempfile.TemporaryDirectory(prefix=f"proto_{kind}_{shard}_") as work:      # on the Linux disk: /mnt/c is slow
        if kind in ("gates", "gates-link"):
            sources[1] = connect_delayed(sources[1], os.path.join(work, "cells.v"))
            sources[-1] = delay_inputs(sources[-1], os.path.join(work, "sram.v"))
        r = get_runner("icarus")
        r.build(sources=sources, hdl_toplevel=top, build_dir=work, defines=defines, build_args=["-g2012"], timescale=("1ns", "1ps"), always=True)
        xml = r.test(hdl_toplevel=top, test_module=module, build_dir=work, test_dir=work, results_xml=os.path.join(work, "results.xml"),
                     test_filter=None if part == "all" else part + "$", extra_env={"SHARD": shard, "GATES": str(int(kind in ("gates", "gates-link")))})
        cases = [c for c in ET.parse(xml).getroot().iter("testcase") if c.find("skipped") is None]
        bad = [c.get("name") for c in cases if c.find("failure") is not None or c.find("error") is not None]
    print(f"{kind} {part} {shard}: {len(cases) - len(bad)} of {len(cases)} passed" + (f", FAILED: {bad}" if bad else ""))
    return 1 if bad or not cases else 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:4]))
