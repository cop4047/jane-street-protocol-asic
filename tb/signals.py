"""Traffic for the learner on ui[3:0], and what it has to say about it.

Every generator returns a Signal: for each line the times of its changes in clocks (any fraction), and the expected verdict.  The lines are put on pins in any
order, the pins that are left stay quiet, and every edge gets some jitter of its own.  Written from the protocols: nothing here knows how the learner works.
"""
import random
from collections import deque
from dataclasses import dataclass, field

from board import SYNC, usb_bits, usb_stuff
from emu_model import CLOCK, CLOCKED, DATA, DIFFERENTIAL, FRAME, LC_MANCH, LC_NONE, LC_USB, QUIET, REDUNDANT, SINGLE, Learner


@dataclass
class Signal:
    lines: list                                # [[level before the first change, time, time, ...]]
    mode: int
    unit: float                                # clocks per symbol
    roles: list                                # per line
    code: int = LC_NONE
    partners: tuple = ()                       # lines that may be named together with the busiest one
    busiest: tuple = (0,)                      # lines that may be the busiest one
    pairs: tuple = ()                          # (kind, line, line) that have to be found
    end: float = field(default=0.0)


class Line:
    def __init__(self, level=1):
        self.level, self.out = level, [level]

    def set(self, t, level):
        if level != self.level:
            self.out.append(t)
            self.level = level


def payload(rng, n):
    kind = rng.randrange(3)
    return [rng.getrandbits(8) if kind else rng.choice(b"The quick brown fox jumps over 13 lazy dogs.\r\n") for _ in range(n)]


def uart(rng, unit, n, gaps=True, parity=False):
    a, t = Line(), 20 * unit
    for b in payload(rng, n):
        bits = [0] + [b >> i & 1 for i in range(8)] + ([bin(b).count("1") & 1] if parity else []) + [1]
        for v in bits:
            a.set(t, v)
            t += unit
        if gaps and rng.random() < .3:
            t += rng.uniform(0, 30) * unit
    return a, t


def single(rng, unit, n=70):
    a, t = uart(rng, unit, n, rng.random() < .7, rng.random() < .3)
    return Signal([a.out], SINGLE, unit, [DATA], end=t)


def copied(rng, unit, inverted, n=70, skew=.9):
    a, t = uart(rng, unit, n)
    b = [a.out[0] ^ inverted] + [x + rng.uniform(-skew, skew) / 2 for x in a.out[1:]]
    mode = DIFFERENTIAL if inverted else REDUNDANT
    return Signal([a.out, b], mode, unit, [DATA] * 2, partners=(0, 1), busiest=(0, 1), pairs=((mode, 0, 1),), end=t)


def rs485(rng, unit):
    return copied(rng, unit, 1)


def redundant(rng, unit):
    return copied(rng, unit, 0)


def spi(rng, unit, n=30):
    """unit is half a period of SCK.  CS#, and MISO if there is a fourth pin for it."""
    cpol, cpha, four = rng.getrandbits(1), rng.getrandbits(1), rng.getrandbits(1)
    sck, cs, mosi, miso, t = Line(cpol), Line(), Line(), Line(), 20 * unit
    while n > 0:
        size = min(n, rng.choice((1, 2, 4, 9)))
        n -= size
        cs.set(t, 0)
        data = [(rng.getrandbits(8), rng.getrandbits(8)) for _ in range(size)]
        first = True
        for x, y in data:
            for i in range(7, -1, -1):
                if not cpha:                   # the first bit comes with CS#, the others with the edge before
                    mosi.set(t, x >> i & 1)
                    miso.set(t + (0 if first else .3 * unit), y >> i & 1)
                t += unit
                sck.set(t, 1 - cpol)
                if cpha:
                    mosi.set(t, x >> i & 1)
                    miso.set(t + .3 * unit, y >> i & 1)
                t += unit
                sck.set(t, cpol)
                first = False
            t += rng.choice((0, 0, 5)) * unit
        t += unit
        cs.set(t, 1)
        t += rng.uniform(3, 40) * unit
    lines = [sck.out, mosi.out, cs.out] + ([miso.out] if four else [])
    return Signal(lines, CLOCKED, unit, [CLOCK, DATA, FRAME] + [DATA] * four, partners=(1, 3), end=t)


def i2c(rng, unit, n=16):
    """unit is the high time of SCL; it is low for longer."""
    low = unit * rng.uniform(1.0, 2.2)
    scl, sda, t = Line(), Line(), 20 * unit
    while n > 0:
        size = rng.choice((1, 2, 3, 5))
        n -= size
        sda.set(t, 0)                          # START
        t += unit
        for _ in range(size):
            b = rng.getrandbits(8)
            for v in [b >> i & 1 for i in range(7, -1, -1)] + [int(rng.random() < .1)]:
                scl.set(t, 0)
                sda.set(t + .3 * low, v)
                t += low * (rng.uniform(1, 6) if rng.random() < .05 else 1)
                scl.set(t, 1)
                t += unit
        scl.set(t, 0)
        sda.set(t + .3 * low, 0)
        t += low
        scl.set(t, 1)
        t += unit
        sda.set(t, 1)                          # STOP
        t += rng.uniform(2, 60) * unit
    return Signal([scl.out, sda.out], CLOCKED, unit, [CLOCK, DATA], partners=(1,), end=t)


def usb(rng, unit, n=14, low_speed=True):
    """Tokens, data and handshakes, with keep-alives between them, which are on one line only."""
    dm, dp, t = Line(1), Line(0), 20 * unit
    for _ in range(n):
        for pid, size in ((rng.choice((0xE1, 0x69)), 2), (rng.choice((0xC3, 0x4B)), rng.randrange(1, 9)), (rng.choice((0xD2, 0x5A)), 0)):
            if rng.random() < .15:             # keep-alive
                dm.set(t, 0)
                dm.set(t + 2 * unit, 1)
                t += rng.uniform(12, 40) * unit
            data = [rng.getrandbits(8) for _ in range(size)]
            level = 1
            for bit in usb_stuff(SYNC + usb_bits(pid, data)):
                level ^= 1 - bit
                dm.set(t, level)
                dp.set(t, 1 - level)
                t += unit
            dm.set(t, 0)
            dp.set(t, 0)
            t += 2 * unit
            dm.set(t, 1)
            t += rng.uniform(2, 8) * unit
        t += rng.uniform(10, 60) * unit
    return Signal([dm.out, dp.out], DIFFERENTIAL, unit, [DATA] * 2, LC_USB, partners=(0, 1), busiest=(0, 1), pairs=((DIFFERENTIAL, 0, 1),), end=t)


def manchester(rng, unit, n=6):
    """10BASE-T: preamble, SFD, data, and the high level at the end.  unit is half a bit."""
    a, t = Line(0), 20 * unit
    for _ in range(n):
        for b in [0x55] * 7 + [0xD5] + [rng.getrandbits(8) for _ in range(rng.randrange(24, 64))]:
            for i in range(8):
                a.set(t, 1 - (b >> i & 1))
                a.set(t + unit, b >> i & 1)
                t += 2 * unit
        a.set(t, 1)
        t += 5 * unit
        a.set(t, 0)
        t += rng.uniform(40, 200) * unit
    return Signal([a.out], SINGLE, unit, [DATA], LC_MANCH, end=t)


def can(rng, unit, n=8):
    """Frames of 60 to 110 bits; after five equal bits comes the opposite one."""
    a, t = Line(), 20 * unit
    for _ in range(n):
        last, row = None, 0
        for v in [0] + [rng.getrandbits(1) for _ in range(rng.randrange(60, 110))]:
            for x in ([v ^ 1] if last is None else [last ^ 1] if row == 5 else []) if last is not None else []:
                a.set(t, x)
                t += unit
                last, row = x, 1
            a.set(t, v)
            t += unit
            last, row = v, row + 1 if v == last else 1
        a.set(t, 1)
        t += rng.uniform(11, 40) * unit
    return Signal([a.out], SINGLE, unit, [DATA], end=t)


def two_links(rng, unit):
    """A UART, and a slower one that has nothing to do with it."""
    a, end = uart(rng, unit, 80)
    b, _ = uart(rng, unit * 2.7, 26)
    return Signal([a.out, b.out], SINGLE, unit, [DATA] * 2, end=end)


# name: (function, shortest symbol in clocks that it is promised for)
KINDS = {"uart": (single, 4), "rs485": (rs485, 4), "redundant": (redundant, 4), "spi": (spi, 4), "i2c": (i2c, 8), "usb": (usb, 6), "manchester": (manchester, 3),
         "can": (can, 4), "two links": (two_links, 4)}


def slow_line(rng, unit, edges=260):
    """(runs in clocks) of a line with symbols that last very long, for tests that do not want to wait: see leap()."""
    return deque(round(rng.choice((1, 1, 1, 2, 3)) * unit + rng.uniform(-1, 1)) for _ in range(edges))


def leap(ln, clocks):
    """Takes a learner whose pins are quiet over at most so many clocks at once, but not over a tick of its time base.  Returns how many it were."""
    if ln.tick:
        return 0
    if ln.state == Learner.MEAS and ln.n:
        clocks = min(clocks, (ln.d - 1 - ln.acc) // ln.n)
        ln.acc += clocks * ln.n
    ln.rc = min(ln.rc + clocks, 0xFFFF)
    return clocks


class Board:
    """A signal on pins.  levels(c) is ui[3:0] in clock c."""

    def __init__(self, kind, unit, seed, jitter=.4, only=False):
        rng = random.Random(f"{kind}-{unit}-{seed}")
        self.kind, self.unit, self.margin = kind, unit, max(.01 * unit, .25)
        self.s = s = KINDS[kind][0](rng, unit)
        self.pins = rng.sample(range(4), len(s.lines))
        self.rest = rng.getrandbits(4)
        self.events = []
        for pin, line in zip(self.pins, s.lines):
            self.rest = self.rest & ~(1 << pin) | line[0] << pin
            before = 0
            for t in line[1:]:                 # edges keep their order
                before = max(before + 1.01, t + rng.uniform(-jitter, jitter))
                self.events.append((before, pin))
        self.events.sort()
        self.clocks = int(s.end) + 1

    def waveform(self):
        out, level, i = [], self.rest, 0
        for c in range(self.clocks):
            while i < len(self.events) and self.events[i][0] <= c:
                level ^= 1 << self.events[i][1]
                i += 1
            out.append(level)
        return out

    def problems(self, result, roles, pairs, n, d):
        """What is wrong in the verdict, as text."""
        s, pin = self.s, self.pins
        bad = []
        mode, code, prim, partner = result & 3, result >> 2 & 3, result >> 4 & 3, result >> 6 & 3
        if not result >> 15:
            return ["not finished"]
        if mode != s.mode:
            bad.append(f"mode {mode}, not {s.mode}")
        if code != s.code:
            bad.append(f"line code {code}, not {s.code}")
        if not result >> 8 & 1:
            bad.append("not credible")
        if prim not in [pin[i] for i in s.busiest]:
            bad.append(f"busiest pin {prim}, pins {pin}")
        if mode == s.mode and mode != SINGLE and (partner == prim or partner not in [pin[i] for i in s.partners if i < len(pin)]):
            bad.append(f"partner {partner}, pins {pin}")
        want = dict(zip(pin, s.roles))
        got = {p: roles >> 2 * p & 3 for p in range(4)}
        if any(got[p] != want.get(p, 0) and not (want.get(p) == FRAME and got[p] == QUIET) for p in range(4)):       # CS# may rest during the window
            bad.append(f"roles {got}, not {want}")
        order = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)]
        expected = sum(1 << order.index(tuple(sorted((pin[a], pin[b])))) + 8 * (kind == REDUNDANT) for kind, a, b in s.pairs)
        if pairs != expected:
            bad.append(f"pairs {pairs:#x}, not {expected:#x}")
        least, most = (.98, 1.3) if self.kind == "i2c" else (1, 1)        # the phases of SCL are not equal: the longer one is in the average
        if not n or not least * self.unit - self.margin < d / n < most * self.unit + self.margin:
            bad.append(f"symbol {d}/{n}, not {self.unit:.2f}")
        return bad
