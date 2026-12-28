#!/usr/bin/env python3
"""Random boards: which programs run, on which rates, with which data, delays, faults and pauses of the host, is drawn from a seed.

Every value stays inside the limits that docs/FIRMWARE.md promises, so a failure is a bug in a program, in the hardware or in that document.
tb/test_random.py plays the boards with the RTL and the model in lockstep; alone this file uses the model, which is fast enough for thousands:

    python3 fuzz.py [number of boards] [first seed]
"""
import math
import os
import random
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor

from board import (ACK, CLK, DATA0, DATA1, IN, NAK, OUT, SETUP, Ethernet, I2cController, I2cTarget, Scenario, SpiController, SpiLoop, SpiTarget, Uart,
                   Usb, run_on_model)

I2C_RISE = {400_000: 18, 1_000_000: 7}         # clocks: the longest rise times of the specification, 300 ns and 120 ns


def log_uniform(rng, a, b):
    return math.exp(rng.uniform(math.log(a), math.log(b)))


class Board(Scenario):
    """One device for both threads, or an unrelated one for each.  Pins that belong to none of them get random levels, and must not be driven."""

    def __init__(self, parts, seed):
        """parts: [(scenario, threads, own uo, own ui, own uio)]"""
        super().__init__([], seed)
        self.parts = parts
        self.words = [next((s.words[t] for s, threads, *_ in parts if t in threads), []) for t in range(2)]
        for s, threads, *_ in parts:
            s.threads = threads
        self.leftover = sum(s.leftover for s, *_ in parts)
        self.leftover_flags = sum(s.leftover_flags for s, *_ in parts)
        self.limit = max(s.limit for s, *_ in parts)
        self.own = [sum(p[i] for p in parts) for i in (2, 3, 4)]
        self.noise = [self.rng.getrandbits(8), self.rng.getrandbits(8)]
        self.toggle = self.rng.choice((0, .02, .5))
        self.idle = self._inputs([s.idle for s, *_ in parts])

    def before(self):
        return self.parts[0][0].before() if len(self.parts) == 1 else super().before()

    def _inputs(self, levels):
        ui, uio = self.noise[0] & ~self.own[1], self.noise[1] & ~self.own[2]
        for (_, _, _, own_ui, own_uio), (a, b) in zip(self.parts, levels):
            ui |= a & own_ui
            uio |= b & own_uio
        return ui, uio

    def clock(self, e):
        assert not (e.uo_out & ~self.own[0] or e.uio_oe & ~self.own[2]), "a pin of nobody is driven"
        for i in range(2):
            if self.rng.random() < self.toggle:
                self.noise[i] ^= 1 << self.rng.randrange(8)
        levels = []
        for s, _, uo, _, uio in self.parts:
            s.observe(e)
            levels.append(s.wires(e.uo_out & uo, e.uio_out & uio, e.uio_oe & uio))
        h = {}
        for s, *_ in self.rng.sample(self.parts, len(self.parts)):      # one byte per clock for both of them
            h = h or s.host(e)
        for s, *_ in self.parts:
            s.c += 1
        self.c += 1
        return *self._inputs(levels), h

    def finished(self):
        return all([s.done() for s, *_ in self.parts])

    def check(self, e):
        for s, *_ in self.parts:
            s.check(e)


def pauses(rng, slowest_push=1.0, slowest_pop=1.0):
    """How eager the host is.  The slowest rates are what the program can stand."""
    return {"push_rate": rng.choice((1.0, log_uniform(rng, slowest_push, 1))), "pop_rate": rng.choice((1.0, log_uniform(rng, slowest_pop, 1)))}


# ------------------------------------------------------------------ one function for each kind of device: (parameters, function of them)
def uart(rng):
    rate = round(log_uniform(rng, 400_000, 3_000_000))
    return Uart, dict(rate=rate, error=rng.uniform(-.03, .03), n=rng.randrange(5, 12), bad_frames=rng.random() < .4,
                      pins=(rng.randrange(8), rng.randrange(8)), **pauses(rng, .01, min(1, 40 * rate / CLK / 4)))


def ethernet(rng):
    d = dict(sizes=[rng.randrange(1, 50) for _ in range(rng.randrange(3))], rest=rng.getrandbits(1), link=rng.randrange(5, 30), start=rng.uniform(300, 900))
    if rng.random() < .5:
        d.update(jitter=rng.uniform(0, 8), ppm=rng.uniform(-100, 100), lost=rng.randrange(46))
    else:
        d.update(ppm=rng.uniform(-30_000, 30_000))
    kinds = ["good"] * 5 + ["fcs", "cut", "odd", "pulse", "noise"]
    d["frames"] = [(k, rng.randrange(1, 50)) for k in rng.choices(kinds, k=rng.randrange(1, 5))]
    return Ethernet, dict(d, **pauses(rng, .2, .2))


def usb(rng):
    def data(n):
        return [rng.choice((0xFF, 0x7E, 0x00, rng.getrandbits(8), rng.getrandbits(8))) for _ in range(n)]

    def packet():
        pid = rng.choice((OUT, IN, SETUP, DATA0, DATA1, ACK, NAK))
        return pid, [rng.getrandbits(8), rng.getrandbits(3)] if pid in (OUT, IN, SETUP) else data(rng.randrange(9)) if pid in (DATA0, DATA1) else []
    plan = []
    for _ in range(rng.randrange(2, 6)):
        who, kind = rng.choice(("chip", "dev", "dev")), rng.choices(("good", "eop", "bad"), (8, 1, 3))[0]
        if kind == "eop":
            plan.append((who, "eop", None, ()))
        elif kind == "good" or who == "chip":
            plan.append((who, "good", *packet()))
        else:
            kind = rng.choice(("crc", "long", "cut", "stuff", "odd", "none"))
            plan.append(("dev", kind, None if kind == "none" else rng.choice((DATA0, DATA1)), () if kind in ("none", "odd") else data(2) + [0xFF, 0xFF] + data(1)))
    d = dict(plan=plan, lost=rng.randrange(5), se0=rng.uniform(30, 80))
    if rng.random() < .5:
        d.update(error=rng.uniform(-.015, .015), jitter=rng.uniform(0, 3), skew=rng.uniform(-2, 2))
    else:
        d.update(error=rng.uniform(-.03, .03))
    return Usb, dict(d, **pauses(rng, .1, .1))


def spi_controller(rng):
    rate = round(log_uniform(rng, 700_000, 10_000_000))
    return SpiController, dict(mode=rng.randrange(4), rate=rate, sizes=[rng.randrange(1, 10) for _ in range(rng.randrange(1, 5))],
                               delay=rng.randrange(int(CLK / 2 / rate) - 2), **pauses(rng, .01, .01))


def spi_loop(rng):
    return SpiLoop, dict(mode=rng.randrange(4), rate=round(log_uniform(rng, 700_000, 3_750_000)), sizes=[rng.randrange(1, 9) for _ in range(rng.randrange(1, 4))])


def spi_target(rng):
    half = log_uniform(rng, 6, 30)
    frames = [8 * rng.randrange(6) if rng.random() < .7 else rng.randrange(48) for _ in range(rng.randrange(2, 8))]
    d = dict(mode=rng.randrange(4), half=half, frames=frames, lead=rng.uniform(6, 30), gap=rng.uniform(8, 40), noise=rng.random() < .3)
    kind = rng.random()
    if kind < .2:
        d["answers"] = rng.randrange(1 + sum((n + 7) // 8 for n in frames))
    elif kind < .4:
        d.update(in_gap=True, gap=60, start=60)
    elif kind < .6:
        d["overflow"] = True
    return SpiTarget, d if kind < .6 else dict(d, pop_rate=pauses(rng, 1, min(1, 4 / 16 / half))["pop_rate"])


def i2c_rate(rng):
    rate = round(log_uniform(rng, 300_000, 1_000_000))
    return rate, rng.randrange(I2C_RISE[400_000 if rate <= 400_000 else 1_000_000] + 1)


def i2c_controller(rng, loop=False):
    rate, rise = i2c_rate(rng)
    return I2cController, dict(rate=rate, rise=rise, stretch=rng.choice((0, 0, rng.randrange(2, 400))), short=rng.random() < .5, loop=loop,
                               **pauses(rng, .01, .01))


def i2c_loop(rng):
    return i2c_controller(rng, True)


def i2c_target(rng):
    rate, rise = i2c_rate(rng)
    return I2cTarget, dict(rate=rate, rise=rise, n_ops=rng.randrange(2, 8), addr=rng.randrange(1, 128), longest=rng.randrange(1, 7),
                           on_demand=rng.random() < .3, **pauses(rng, .01, .01))


THREADS = {uart: (0, 1), ethernet: (0, 1), usb: (0, 1), spi_loop: (0, 1), i2c_loop: (0, 1), spi_controller: (0,), i2c_controller: (0,), spi_target: (1,), i2c_target: (1,)}
PINS = {ethernet: (7, 1, 0), usb: (0, 0, 3), spi_loop: (7, 15, 16), i2c_loop: (0, 0, 15), spi_controller: (7, 1, 0), i2c_controller: (0, 0, 3),
        spi_target: (0, 14, 16), i2c_target: (0, 0, 12)}
BOTH = [f for f, t in THREADS.items() if len(t) == 2]
SINGLE = [[f for f, t in THREADS.items() if t == (i,)] for i in range(2)]


def draw(seed):
    """(names of the devices, text that says all about them, Board)"""
    rng = random.Random(f"board-{seed}")
    makers = [rng.choice(BOTH)] if rng.random() < .5 else [rng.choice(s) for s in SINGLE]
    parts, text = [], []
    for f in makers:
        cls, d = f(rng)
        pins = (1 << d["pins"][0], 1 << d["pins"][1], 0) if f is uart else PINS[f]
        parts.append((cls(seed=seed, **d), THREADS[f], *pins))
        text.append(f"{f.__name__}({', '.join(f'{k}={v:.4g}' if isinstance(v, float) else f'{k}={v}' for k, v in d.items())})")
    return " + ".join(f.__name__ for f in makers), " and ".join(text), Board(parts, seed)


def play(seed):
    name, text, board = draw(seed)
    try:
        run_on_model(board)
    except Exception as e:                     # an assertion of a device, or a device that got something it cannot make sense of
        return name, board.c, f"seed {seed}: {text}\n    {type(e).__name__} {str(e)[:600]}"
    return name, board.c, None


def main(n=1000, first=0):
    count, clocks, failures = Counter(), 0, []
    with ProcessPoolExecutor(int(os.environ.get("JOBS", max(os.cpu_count() // 2, 1)))) as pool:
        for name, c, failure in pool.map(play, range(first, first + n), chunksize=8):
            count[name] += 1
            clocks += c
            if failure:
                failures.append((name, failure))
                print(f"FAILED {name}, {failure}", flush=True)
    for name, k in sorted(count.items()):
        print(f"{k:6d} {name}" + (f", {sum(f[0] == name for f in failures)} failed" if any(f[0] == name for f in failures) else ""))
    print(f"{n - len(failures)} of {n} random boards passed, {clocks} clocks")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main(*map(int, sys.argv[1:3])))
