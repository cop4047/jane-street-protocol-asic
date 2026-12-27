"""The programs of examples/ on proto_core: UART, SPI controller and target in modes 0 to 3, I2C controller and target.

Every scenario of board.py runs with the RTL and model/emu_model.py in lockstep: all pins, output enables, FIFOs and registers are compared in
every clock, while the devices of board.py talk to the chip and check the protocol.  The devices get the outputs of the model; in the same
clock the comparison proves that the RTL has the same.
"""
import os

import cocotb

from board import test_names
from lockstep import Lockstep

SEED = int(os.environ.get("SHARD", "0"))


async def run_scenario(dut, s):
    ls = Lockstep(dut)
    ls.ui, ls.uio = s.idle
    await ls.start()
    await ls.load(0, s.before())
    for h in {"run": 1}, {}, {}, {"run": 0}:
        await ls.clock(**h)
    for t in range(2):
        await ls.load(t, s.words[t])
    await ls.clock(run=s.run)
    before, left = ls.compared, s.tail
    while left:
        assert s.c < s.limit, f"not finished after {s.c} clocks"
        ui, uio, h = s.clock(ls.emu)
        await ls.clock(ui, uio, **h)
        left -= s.finished()
    s.finish(ls.emu)
    assert ls.compared - before == s.c > 0
    dut._log.info(f"{s.c} clocks compared")


for _name, (_title, _make) in test_names().items():
    async def _test(dut, make=_make, title=_title):
        dut._log.info(title)
        await run_scenario(dut, make(SEED))
    globals()[f"test_{_name}"] = cocotb.test(name=f"test_{_name}")(_test)
