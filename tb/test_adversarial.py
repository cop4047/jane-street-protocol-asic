"""Adversarial tests on proto_core: the scenarios of adversary.py, with the RTL and model/emu_model.py in lockstep, so that every register of both
threads, the pins and the FIFOs are compared in every clock while the line, the host or the frames misbehave."""
import os

import cocotb

from adversary import KINDS, draw
from test_protocols import run_scenario

SHARD = int(os.environ.get("SHARD", "0"))
CLOCKS = int(os.environ.get("ADVERSARIAL_CLOCKS", "40000"))


async def attack(dut, kind):
    clocks = n = 0
    while clocks < CLOCKS or (n < 2 and clocks < 2.5 * CLOCKS):
        seed = SHARD * 1_000_000 + n           # three shards have every kind of damage
        s = draw(kind, seed)
        clock = s.clock                        # while the host does nothing it looks at both threads by turns, so that all FIFO levels are compared
        s.clock = lambda e: (lambda ui, uio, h: (ui, uio, {"thr": s.c & 1, **h}))(*clock(e))
        dut._log.info(f"{kind} {seed}")
        try:
            await run_scenario(dut, s)
        except AssertionError as e:
            raise AssertionError(f"{kind} {seed}, clock {s.c}: {e}") from e
        assert not getattr(s, "strange", ()), "a mutilated frame was called good"      # by chance in 1 of 256 runs, but these seeds are always the same
        clocks += s.c
        n += 1
    dut._log.info(f"{kind}: {n} scenarios, {clocks} clocks compared")


for _kind in KINDS:
    async def _test(dut, kind=_kind):
        await attack(dut, kind)
    globals()[f"test_{_kind}"] = cocotb.test(name=f"test_{_kind}")(_test)
