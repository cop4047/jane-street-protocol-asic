"""The programs of examples/ on the golden model, against the devices of tb/board.py.  tb/test_protocols.py runs the same on the RTL."""
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tb"))
from board import SCENARIOS, AutoUart, I2cBus, Ethernet, I2cController, SpiController, SpiLoop, SpiTarget, Uart, Usb, Jtag, Relay, can_mix, run_on_model, usb_packets  # noqa: E402

SEEDS = int(os.environ.get("EXAMPLE_SEEDS", "3"))


@pytest.mark.parametrize("group,name", [(g, n) for g in SCENARIOS for n in SCENARIOS[g]])
def test_scenario(group, name):
    for seed in range(2 if "100 kHz" in name or "115200" in name else SEEDS):
        try:
            run_on_model(SCENARIOS[group][name](seed))
        except AssertionError as e:
            raise AssertionError(f"seed {seed}: {e}") from e


@pytest.mark.parametrize("seed", range(6))
def test_the_fastest_line_without_a_bit_rate(seed):
    run_on_model(AutoUart((9,), seed=seed))


def i2c_judged_by(rate, slower, seed):
    s = I2cController(rate, seed=seed)
    s.bus = I2cBus(0, slower)
    return s


@pytest.mark.parametrize("make", [
    lambda s: Uart(3_000_000, .08, n=20, seed=s),
    lambda s: AutoUart((7,), seed=s),
    lambda s: SpiController(0, 6_000_000, delay=3, seed=s),
    lambda s: SpiController(1, 6_000_000, delay=3, seed=s),
    lambda s: SpiTarget(0, 10, (16, 16), lead=3, seed=s),
    lambda s: SpiTarget(1, 4, (32, 32), lead=20, gap=30, seed=s),
    lambda s: SpiTarget(2, 10, (16, 16, 16), gap=3, seed=s),
    lambda s: SpiLoop(1, 5_000_000, seed=s),
    lambda s: i2c_judged_by(400_000, 100_000, s),
    lambda s: i2c_judged_by(1_000_000, 400_000, s),
    lambda s: Ethernet((), [("good", 60), ("good", 100)], jitter=12.0, seed=s),
    lambda s: Ethernet((), [("good", 60), ("good", 100)], lost=57, seed=s),
    lambda s: Usb(usb_packets(random.Random(s), "dev", 9), jitter=12.0, seed=s),
    lambda s: Usb(usb_packets(random.Random(s), "dev", 9), lost=5, seed=s),
    lambda s: Usb(usb_packets(random.Random(s), "dev", 9), se0=20.0, seed=s),
    lambda s: Relay([("good", 20)] * 3, 4, 700, seed=s),
    lambda s: can_mix(s, 4, rate=1_000_000, delay=40),
    lambda s: can_mix(s, 4, error=.12),
    lambda s: Jtag("controller", rate=4_000_000, delay=5, seed=s),
    lambda s: Jtag("tap", 5, visits=20, seed=s),
])
def test_the_devices_notice_bus_timing_that_cannot_work(make):
    """Outside the documented limits something has to go wrong, or the devices would not be checking anything."""
    failed = 0
    for seed in range(4):
        try:
            run_on_model(make(seed))
        except AssertionError:
            failed += 1
    assert failed >= 3
