#!/usr/bin/env python3
"""Hostile surroundings for the chip.  tb/fuzz.py stays inside the limits of docs/FIRMWARE.md on purpose; this file leaves them, or sends what no
specification allows, and says what still has to be true.

    unknown_baud    a UART whose rate nobody tells the chip: a program measures it and then has to receive every byte
    noisy_edges     contacts that bounce: every edge is a burst of pulses, as wide as the receiver can stand.  Every byte still has to be right
    line_storm      noise, breaks, a wrong rate.  Anything may arrive meanwhile, but after 12 bits of rest every byte has to be right again
    hot_shift       the host changes the protocol of thread 1 in the middle of a bit, again and again, and thread 0 must not move one edge
    malformed_do    binary frames AA 55 | DO_ID | SLOT | FLAGS | TS16 | LEN | PAYLOAD | CRC8, damaged in every way; the chip has to judge each one right
    stalled_host    good frames, but the host stops reading for a while.  What was damaged by that must not be called good, and then all is well again

tb/test_adversarial.py plays them on the RTL, with the model in lockstep; tests/test_adversarial.py and this file on the model alone:

    python3 adversary.py [scenarios of each kind] [first seed]
    python3 adversary.py damage [frames of each kind]      how much of the damage an 8-bit CRC lets through, and what a limit for LEN is worth

The programs in here are part of the tests, not of examples/.  The frame format is that of BACKLOG.md, J7.  It does not say which CRC-8 is meant and what it covers;
here it is the polynomial 0x07, least significant bit first like the UART, from 0, over everything between 55 and the CRC.
"""
import bisect
import math
import os
import random
import sys
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor

from board import CLK, ILLEGAL, I2cTarget, Scenario, SpiTarget, Uart, run_on_model, uart_decode, uart_wave, words_of
import asm


def log_uniform(rng, a, b):
    return math.exp(rng.uniform(math.log(a), math.log(b)))


# ================================================================== a UART of unknown rate
# The first byte is 0x55, with clean edges and a clean line before it.  Below 7,400 baud x is too short.  Its five falling edges are eight bits apart.  The loops look at the pin in every second clock, so x counts half of the clocks.
AUTOBAUD = """
        .thread 1
        mov cfg, inpin(ui0)
        mov y, 4
        wait fall ui0
low:    add x, x, 1
        bpl ui0, low
high:   add x, x, 1
        bph ui0, high
        djnz y, low
        add x, x, x                     ; eight bits are 2 x + 3 clocks, from the first edge to the last
        add x, x, 3
        shr y, x, 3
        mov per, y
        shl x, x, 5                     ; the remainder in 1/256 clocks; the timer takes only these 8 bits
        mov frac, x
        wait high ui0
        jmp start
check:  bpl ui0, start
        push isr.h
start:  wait fall ui0 | thalf
        wait tick
        bph ui0, start
        mov x, 8
bit:    wait tick | in | djnz bit
        wait tick | jmp check
"""


class Line(Scenario):
    """Something that sends to ui0 what is in self.wave, [(time, level)], up to self.end.  Thread 1 listens."""

    def __init__(self, source, seed, defines=None, **kw):
        super().__init__([], seed, **kw)
        self.words = [[], asm.assemble(source, defines=defines).words[1]]
        self.threads, self.level = (1,), 1

    def send(self, frames, bit, start):
        wave, self.end = uart_wave(frames, bit, start)
        self.wave, self.bit = deque(wave), bit
        self.limit = int(self.end + 4 * bit) + 5000

    def wires(self, uo, uio, oe):
        while self.wave and self.wave[0][0] < self.c + 1:
            self.level = self.wave.popleft()[1]
        return 0xFE | self.level, 0xFF

    def finished(self):
        return self.c > self.end + 2 * self.bit


class UnknownBaud(Line):
    def __init__(self, rate, n=10, seed=0, source=AUTOBAUD, **kw):
        super().__init__(source, seed, **kw)
        rng = self.rng
        self.sent = [0x00, 0xFF, 0x55][:n] + [rng.getrandbits(8) for _ in range(n - 3)]
        frames = []
        for b in self.sent:
            if rng.random() < .4:              # nothing of this may arrive
                frames.append(rng.choice([("glitch", rng.uniform(.1, .25), 1.5), (rng.getrandbits(8), 0, 1.5)]))
            frames.append((b, 1, rng.choice((0, 0, rng.random() * 3))))
        # the clock of the sender drifts by up to half a percent after the measurement
        self.send([(0x55, 1, rng.getrandbits(1))], CLK / rate, 20 + 50 * rng.random())
        first, start = self.wave, self.end
        self.send(frames, CLK / rate * rng.uniform(.995, 1.005), start)
        self.wave = first + deque(bounce(self.wave, .05 * self.bit, .15 * self.bit, rng))
        self.bit = CLK / rate

    def check(self, e):
        got = e.th[1].per + e.th[1].frac / 256
        # eight bits: each end is seen up to a clock late, and the last one up to another clock later, because the loop looks at every second one
        assert -1 / 8 <= got - self.bit <= 2 / 8, f"measured {got} clocks per bit, it is {self.bit}"
        assert self.from_chip[1] == self.sent, (self.from_chip[1], self.sent)


# ================================================================== edges that are none
def bounce(wave, before, after, rng, pulses=4):
    """Every change of the level becomes an odd number of changes, from `before` clocks too early to `after` clocks too late, but not into the next edge.
    The chip samples once per clock, so of pulses that are shorter than that it sees some and not others, as it would on a board."""
    edges, level = [], 1
    for t, v in wave:
        if v != level:
            edges.append(t)
            level = v
    out, level = [], 1
    for i, t in enumerate(edges):
        a = max(t - before, (t + edges[i - 1]) / 2 if i else 0)
        b = min(t + after, (t + edges[i + 1]) / 2 if i + 1 < len(edges) else t + after)
        for s in sorted(rng.uniform(a, b) for _ in range(2 * rng.randrange(pulses) + 1)):
            level ^= 1
            out.append((s, level))
    assert out == sorted(out, key=lambda x: x[0])
    return out


class NoisyEdges(Uart):
    """The program samples in the middle of the bits, counted from the first pulse of the start bit.  So what may be lost at both ends together is half a bit,
    less the error of the clocks and of the synchroniser."""

    def __init__(self, rate, early=.08, late=.2, seed=0, **kw):
        super().__init__(rate, seed=seed, **kw)
        self.wave = deque(bounce(self.wave, early * self.bit, late * self.bit, self.rng))


class LineStorm(Uart):
    REST = 12                                  # bits; a receiver that has seen a start bit in the noise needs 10 to be back

    def __init__(self, rate, storms, seed=0, rest=REST, **kw):
        super().__init__(rate, seed=seed, **kw)
        rng, bit = self.rng, self.bit
        # A line that is held low for longer than a frame has no byte in it.  A shorter time does look like one: three bits low are 0xFC.
        self.quiet = all(kind == "break" and bits >= 10 for kind, bits in storms)
        self.early = [rng.getrandbits(8) for _ in range(rng.randrange(4))]            # it does not begin with the storm
        wave, t = uart_wave([(b, 1, 0) for b in self.early], bit, 3 * bit)
        t, level = t + bit, 1
        for kind, bits in storms:
            stop = t + bits * bit
            if kind == "break":
                wave += [(t, 0), (stop, 1)]
            elif kind == "wrong rate":
                frames = [(rng.getrandbits(8), 1, 0) for _ in range(max(1, int(bits / 10)))]
                w, stop = uart_wave(frames, bit * log_uniform(rng, .125, 8), t)
                wave += w
            else:                              # how long a level lasts, in clocks
                a, b = {"needles": (.05, 1.5), "noise": (.5, bit), "slow noise": (.3 * bit, 3 * bit)}[kind]
                while t < stop:
                    level ^= 1
                    wave.append((t, level))
                    t += log_uniform(rng, a, b)
            wave.append((stop, 1))
            t, level = stop, 1
        self.calm, self.before_calm = t + rest * bit, None
        shift = self.calm - self.wave[0][0]
        self.wave = deque(wave + [(a + shift, v) for a, v in self.wave])
        self.end += shift
        self.limit += int(self.end)

    def observe(self, e):
        super().observe(e)
        if self.before_calm is None and self.c >= self.calm:
            self.before_calm = len(self.from_chip[1]) + len(e.rx[1].q)

    def check(self, e):
        got, k, n = self.from_chip[1], len(self.early), self.before_calm
        assert got[:k] == self.early, f"before the storm {got[:k]}, expected {self.early}"
        assert got[n:] == self.expected, f"after the storm {got[n:]}, expected {self.expected}"
        assert n == k or not self.quiet, f"bytes out of a break: {got[k:n]}"
        self.from_chip[1] = self.expected
        super().check(e)


# ================================================================== binary DO frames
# To the host go DO_ID, SLOT, FLAGS, TS, LEN and the payload as they arrive, and then the verdict: 1 good, 0 not.  Every `in` feeds the CRC.  A byte with a wrong stop bit counts as
# a byte, but it leaves flag 1 behind, and then the frame is not good, whatever its CRC says.  The length is used before the CRC has confirmed it.  So one above LONGEST ends the
# frame at once with a 0, or a single wrong bit could swallow 255 bytes of good frames.
LONGEST = 32
DO_GATE = """
        .equ RATE 1000000
        .equ LONGEST 32
        .thread 1
        mov cfg, CRC_RX | inpin(ui0)
        mov per, period(60000000, RATE)
        mov frac, frac(60000000, RATE)
        mov polyl, 0xE0
hunt:   clrf 1
        mov y, h1
        jmp byte
h1:     shr isr, isr, 8
        bne isr, 0xAA, hunt
        bfs 1, hunt                     ; with a wrong stop bit it is no sync byte
aa:     mov y, h2
        jmp byte
h2:     bfs 1, hunt
        shr isr, isr, 8
        beq isr, 0xAA, aa               ; AA AA 55 has a header in it, too
        bne isr, 0x55, hunt
        crc0
        mov z, 5
head:   mov y, h3
        jmp byte
h3:     push isr.h
        djnz z, head
        mov y, h4
        jmp byte
h4:     push isr.h
        shr z, isr, 8
        beq z, 0, crc
        bgeu z, LONGEST + 1, bad
data:   mov y, h5
        jmp byte
h5:     push isr.h
        djnz z, data
crc:    mov y, h6
        jmp byte
h6:     bcrcz whole
bad:    push x                          ; x has counted the bits of the last byte, so it is 0
        jmp hunt
whole:  bfs 1, bad
        mov x, 1
        push x
        jmp hunt
byte:   wait fall ui0 | thalf
        wait tick
        bph ui0, byte
        mov x, 8
bit:    wait tick | in | djnz bit
        wait tick
        bph ui0, back
        setf 1
back:   mov pc, y
"""


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = crc >> 1 ^ (0xE0 if crc & 1 else 0)
    return crc


def do_frame(rng, payload):
    body = [rng.getrandbits(8), rng.randrange(8), rng.getrandbits(8), rng.getrandbits(8), rng.getrandbits(8), len(payload), *payload]
    return [0xAA, 0x55, *body, crc8(body)]


def do_parse(line, longest=LONGEST):
    """What a receiver has to make of [(byte, stop bit)]: ([(accepted, body)], the bytes that go to the host, how many bytes the last frame still waits for).
    Written from the format, not from the program."""
    frames, out, i = [], [], 0
    while True:
        while i + 1 < len(line) and line[i:i + 2] != [(0xAA, 1), (0x55, 1)]:
            i += 1
        i += 2
        if i >= len(line):
            return frames, out, 7 if i == len(line) else 0       # AA 55 were the last two bytes, or there was none
        length = line[i + 5][0] if i + 5 < len(line) else 0
        size = 6 + (length if length <= longest else 0)
        body = line[i:i + size]
        out += [b for b, _ in body]
        if length > longest:
            frames.append((False, [b for b, _ in body]))
            out.append(0)
            i += size
            continue
        i += size
        if i >= len(line):                     # the end of the line, in the middle of a frame
            return frames, out, i + 1 - len(line)
        good = crc8(b for b, _ in body) == line[i][0] and all(stop for _, stop in body + [line[i]])
        frames.append((good, [b for b, _ in body]))
        out.append(int(good))
        i += 1


def uart_receive(wave, bit, end):
    """[(byte, stop bit)] that an ideal receiver finds on the wire: after a falling edge, samples in the middle of the bits.  A byte behind a low stop bit has no edge at its
    start, so the receiver takes the next one, and is out of step until there is a pause, or a row of zeros."""
    # uart_wave() ends every frame with a 1.  If the next one begins in the same instant, that is no pulse.
    wave = [(a, v) for i, (a, v) in enumerate(wave) if i + 1 == len(wave) or wave[i + 1][0] > a]
    out, t, times = [], 0, [a for a, _ in wave]

    def level(at):
        i = bisect.bisect_right(times, at)
        return wave[i - 1][1] if i else 1
    falls = [a for i, (a, v) in enumerate(wave) if not v and (wave[i - 1][1] if i else 1)]
    for a in falls:
        if a < t or a + 9.5 * bit > end + bit:
            continue
        if level(a + .5 * bit):                # a glitch
            t = a + .5 * bit
            continue
        s = [level(a + (i + .5) * bit) for i in range(1, 10)]
        out.append((sum(b << i for i, b in enumerate(s[:8])), s[8]))
        t = a + 9.5 * bit
    return out


DAMAGE = ("good", "bit", "crc", "cut", "insert", "delete", "long len", "short len", "no sync", "half sync", "double sync", "stop bit", "frame in frame", "empty", "garbage")


def do_damage(kind, rng, longest):
    """One frame as [(byte, stop bit)], after something has happened to it."""
    p = [rng.choice((0xAA, 0x55, rng.getrandbits(8))) for _ in range(rng.randrange(1, 9))]
    if kind == "empty" or (kind == "crc" and rng.random() < .2):
        p = []
    if kind == "frame in frame":               # the length covers it, so nobody may look into it
        p = do_frame(rng, p[:3])
    f = do_frame(rng, p)
    if kind == "bit":
        i = rng.choice([i for i in range(len(f)) if i != 7])         # the length has cases of its own
        f[i] ^= 1 << rng.randrange(8)
    elif kind == "crc":
        f[-1] ^= rng.randrange(1, 256)
    elif kind == "cut":
        f = f[:rng.randrange(1, len(f))]
    elif kind == "insert":
        f.insert(rng.randrange(2, len(f)), rng.getrandbits(8))
    elif kind == "delete":
        f.pop(rng.randrange(2, len(f)))
    elif kind == "long len":
        f[7] = rng.randrange(f[7] + 1, longest + 1)
    elif kind == "short len":
        f[7] = rng.randrange(f[7])
    elif kind == "no sync":
        f = f[2:]
    elif kind == "half sync":
        f = f[1:]
    elif kind == "double sync":
        f = [0xAA] * rng.randrange(1, 4) + f
    elif kind == "garbage":
        f = [rng.getrandbits(8) for _ in range(rng.randrange(1, 12))]
    stops = [1] * len(f)
    if kind == "stop bit":
        stops[rng.choice((0, 1, rng.randrange(len(f))))] = 0
    elif kind == "double sync" and rng.random() < .5:
        stops[0] = 0                           # one AA too many, and that one is broken
    return list(zip(f, stops))


class MalformedDo(Line):
    """What the chip has to say is worked out from the wire: uart_receive() and then do_parse()."""

    def __init__(self, rate, kinds, longest=40, seed=0, error=0.0, tight=False, source=DO_GATE, **kw):
        """tight: all pauses are whole bits, also none behind a wrong stop bit, so that the receiver gets out of step.  Else it stays in step, and there are glitches in the pauses."""
        super().__init__(source, seed, {"RATE": rate}, **kw)
        rng, bit, start = self.rng, CLK / rate / (1 + error), 20 + self.rng.random()

        def frames(line):
            for b, stop in line:
                if tight:
                    yield b, stop, rng.choice((0, 0, 0, 1, 2))
                    continue
                yield b, stop, rng.choice((0, 0, 0, rng.random() * 2)) + 1.5 * (1 - stop)
                if rng.random() < .05:
                    yield "glitch", rng.uniform(.1, .35), 1

        def seen(sent):
            self.send(sent, bit, start)
            return do_parse(uart_receive(list(self.wave), bit, self.end))
        sent = [f for kind in kinds for f in frames(do_damage(kind, rng, longest))]
        sent += frames([(0, 1)] * 3)           # a zero has one falling edge only, so the receiver is in step again
        while need := seen(sent)[2]:           # a wrong length swallows what follows, but not more than it says
            sent += frames([(0, 1)] * need)
        self.last = do_frame(rng, [rng.getrandbits(8) for _ in range(4)])
        self.frames, self.expected, _ = seen(sent + list(frames([(b, 1) for b in self.last])))

    def check(self, e):
        assert self.from_chip[1] == self.expected, (self.from_chip[1], self.expected)
        assert self.frames[-1] == (True, self.last[2:-1]), "the good frame at the end has to get through"


class StalledHost(Line):
    """The program waits with its byte while the FIFO is full, and misses what is on the line.  So the stream to the host never has a hole, but frames can be mutilated."""

    def __init__(self, rate, n, stall, seed=0, source=DO_GATE, **kw):
        """stall: the frames, first and last, between whose starts the host does nothing."""
        super().__init__(source, seed, {"RATE": rate}, **kw)
        rng = self.rng
        self.sent = [do_frame(rng, [rng.getrandbits(8) for _ in range(rng.randrange(2, 8))]) for _ in range(n)]
        line, starts = [], []
        for f in self.sent[:-2]:
            starts.append(len(line))
            line += [(b, 1, 0) for b in f]
        line += [(0, 1, 0)] * (LONGEST + 10)   # the longest frame that a wrong length can begin
        line += [(b, 1, 0) for f in self.sent[-2:] for b in f]
        self.send(line, CLK / rate, 20)
        self.window = [20 + 10 * self.bit * starts[i] for i in stall]
        self.was_full = False

    def host(self, e):
        self.was_full |= e.rx[1].full
        return {} if self.window[0] <= self.c < self.window[1] else super().host(e)

    def check(self, e):
        assert self.was_full, "the host was not slow enough"
        got, good, i = self.from_chip[1], [], 0
        while i < len(got):
            size = 6 + (got[i + 5] if got[i + 5] <= LONGEST else 0)
            body, verdict = got[i:i + size], got[i + size]
            assert verdict in (0, 1)
            good += [body] * verdict
            i += size + 1
        assert i == len(got)
        bodies = [f[2:-1] for f in self.sent]
        strange = [b for b in good if b not in bodies]
        assert len(strange) <= 1, f"called good and never sent: {strange}"      # one in 256 mutilated frames has a CRC that fits
        good = [b for b in good if b in bodies]
        assert good == [b for b in bodies if b in good], "in the order in which they were sent"
        assert good[-2:] == bodies[-2:], "the frames after the stall"
        assert len(good) < len(bodies), "nothing was lost, so nothing was tested"


# ================================================================== another protocol in the middle of everything
# What the host has to run between two programs, because stopping a thread leaves its pins, its flags and its FIFO as they are (docs/ISA.md, "Running").
SWEEP = """
        .thread 1
        z uio2 | z uio3
        z uio4
        clrf 0 | clrf 1
more:   btxe end
        pull x
        jmp more
end:    halt
"""


class HotShift(Scenario):
    """Thread 0 sends one long UART stream without a gap.  Meanwhile the host stops thread 1 at any clock, or after everything has been checked, loads another program and starts it
    with the devices that belong to it."""

    def __init__(self, rate, plan, seed=0, sweep=SWEEP, **kw):
        """plan: [(function that makes a scenario for thread 1, clock at which it is broken off, or None)]"""
        super().__init__([], seed, **kw)
        self.words = [words_of("uart.s", {"RATE": rate})[0], []]
        self.sweep = asm.assemble(sweep).words[1]
        self.plan, self.bit = [(make(), stop) for make, stop in plan], CLK / rate
        self.limit = 20_000 + sum(min(s.limit, stop or s.limit) + 1000 for s, stop in self.plan)
        self.sub, self.levels, self.line, self.sent = None, self.idle, [], []
        self.over, self.shifts, self.checked = False, 0, 0
        self.control = self._control()

    def _control(self):
        """The host's side of thread 1: gets the state, gives what it does in this clock."""
        def load(words):
            for a in range(64):
                yield {"thr": 1, "prog": (a, words[a] if a < len(words) else ILLEGAL)}
        e = yield {}
        for sub, stop in self.plan:
            sub.threads = (1,)
            yield from load(self.sweep)
            yield {"run": 3}
            e = yield {}
            while not e.th[1].halted:
                e = yield {}
            yield {"run": 1}
            e = yield {}
            while not e.rx[1].empty:
                e = yield {"thr": 1, "pop": True}
            assert e.tx[1].empty
            yield from load(sub.words[1])
            self.start = sub
            e = yield {"run": 3}
            tail = sub.tail
            while sub.c < stop if stop else tail:
                assert sub.c < sub.limit, f"{type(sub).__name__} not finished after {sub.c} clocks: pc {e.th[1].pc}"
                before = sub.c
                e = yield sub.host(e)
                if sub.done():
                    tail = max(0, tail - (sub.c - before))
            assert not e.th[1].halted, "a program of ours never stops by itself, nor runs into a reserved word"
            if stop is None:
                sub.check(e)
                self.checked += 1
            self.sub, self.levels = None, sub.idle
            self.shifts += 1
            e = yield {"run": 1}
        self.over = True
        while True:
            yield {}

    def clock(self, e):
        self.observe(e)
        self.line.append(e.uo_out & 1)
        if self.sub:
            self.sub.observe(e)
            ui, uio = self.sub.wires(e.uo_out & 0xFE, e.uio_out, e.uio_oe)
            self.sub.c += 1
        else:
            ui, uio = self.levels
        self.start = None
        if not self.c:
            next(self.control)
        if len(e.tx[0].q) < 6 and not self.over:           # the stream comes first
            self.sent.append(self.rng.getrandbits(8))
            h = {"thr": 0, "push": self.sent[-1]}
        else:
            h = self.control.send(e)
        self.sub = self.start or self.sub
        self.c += 1
        return ui & 0xFF, uio & 0xFF, h

    def finished(self):
        return self.over and self.c > self.bit * (10 * len(self.sent) + 4)

    def finish(self, e):
        assert not e.th[0].halted
        self.check(e)

    def check(self, e):
        assert self.shifts == len(self.plan)
        got, starts = uart_decode(self.line[self.line.index(1):], self.bit)
        assert got == self.sent, "the bytes of thread 0"
        grid = round(self.bit * 256) / 256
        assert all(abs(t - starts[0] - 10 * i * grid) < 1 for i, t in enumerate(starts)), "thread 0 was disturbed"


# ================================================================== from a seed
def unknown_baud(rng, seed, wide):
    return UnknownBaud(round(log_uniform(rng, 9_600 if wide else 150_000, 3_000_000)), n=rng.randrange(3, 16), seed=seed)


def noisy_edges(rng, seed, wide):
    return NoisyEdges(round(log_uniform(rng, 200_000, 1_500_000)), rng.uniform(0, .08), rng.uniform(.02, .25), seed, error=rng.uniform(-.01, .01), n=rng.randrange(5, 12))


STORMS = ("needles", "noise", "slow noise", "break", "wrong rate")


def line_storm(rng, seed, wide):
    storms = [(rng.choice(STORMS), rng.uniform(1, 60)) for _ in range(rng.randrange(1, 5))]
    return LineStorm(round(log_uniform(rng, 400_000, 3_000_000)), storms, seed, error=rng.uniform(-.03, .03), n=rng.randrange(5, 9))


def malformed_do(rng, seed, wide):
    third = [DAMAGE[(3 * i + seed) % len(DAMAGE)] for i in range(5)]       # three seeds in a row have every kind
    kinds = rng.sample(third, 5) + (rng.choices(DAMAGE, k=rng.randrange(6)) if wide else [])
    longest = 255 if wide and rng.random() < .2 else 12
    return MalformedDo(round(log_uniform(rng, 400_000 if wide else 800_000, 1_000_000)), kinds, longest, seed, rng.uniform(-.01, .01), rng.random() < .4, pop_rate=rng.choice((1.0, .3)))


def stalled_host(rng, seed, wide):
    n = rng.randrange(6, 9)
    first = rng.randrange(n - 5)
    return StalledHost(1_000_000, n, (first, first + rng.randrange(2, 4)), seed)


def hot_shift(rng, seed, wide):
    def one(i):
        s = f"{seed}-{i}"
        kind = rng.choice(("spi", "i2c", "baud", "do"))
        if kind == "spi":
            args = dict(mode=rng.randrange(4), half=rng.uniform(6, 20), frames=[8 * rng.randrange(1, 4) for _ in range(rng.randrange(1, 4))], seed=s,
                        start=rng.choice((40, 40, -30 - rng.random() * 60)))            # the last: it starts in the middle of a frame
            return lambda: SpiTarget(**args)
        if kind == "i2c":
            args = dict(rate=1_000_000, rise=rng.randrange(8), n_ops=rng.randrange(1, 4), addr=rng.randrange(1, 128), seed=s)
            return lambda: I2cTarget(**args)
        if kind == "baud":
            rate = round(log_uniform(rng, 500_000, 3_000_000))
            return lambda: UnknownBaud(rate, 5, s)
        kinds = rng.choices(DAMAGE, k=2)
        return lambda: MalformedDo(1_000_000, kinds, 12, s)
    n = rng.randrange(3, 7)
    plan = [(one(i), rng.randrange(1, 1500) if rng.random() < .6 and i < n - 1 else None) for i in range(n)]      # the last one is always checked
    return HotShift(round(log_uniform(rng, 200_000, 2_000_000)), plan, seed)


KINDS = {f.__name__: f for f in (unknown_baud, noisy_edges, line_storm, hot_shift, malformed_do, stalled_host)}


def draw(kind, seed, wide=False):
    """`wide`: also what takes too long on the RTL."""
    return KINDS[kind](random.Random(f"{kind}-{seed}"), seed, wide)


def play(job):
    kind, seed = job
    s = None
    try:
        s = draw(kind, seed, True)
        run_on_model(s)
    except Exception as e:
        return kind, s.c if s else 0, f"{kind} {seed}: {type(e).__name__} {str(e)[:500]}"
    return kind, s.c, None


def damage(job):
    """One kind of damage, judged by the format alone: the share of the lines on which a frame was accepted, and the mean number of bytes that the last frame still waits for at the end
    of the line, which it takes from the good frames behind it.  The second with the limit for LEN and without."""
    kind, n = job
    rng, accepted, swallowed = random.Random(kind), 0, [0, 0]
    for _ in range(n):
        line = do_damage(kind, rng, 40)
        for i, longest in enumerate((LONGEST, 255)):
            frames, _, waits = do_parse(line, longest)
            swallowed[i] += waits
            if not i:
                accepted += any(good for good, _ in frames)
    return f"{kind:16s}{100 * accepted / n:8.3f} %{swallowed[0] / n:10.1f}{swallowed[1] / n:10.1f}"


def damage_table(n=40_000):
    print(f"{'':16s}  accepted  swallowed, LEN <= {LONGEST}, and any LEN")
    with ProcessPoolExecutor(int(os.environ.get("JOBS", max(os.cpu_count() // 2, 1)))) as pool:
        for row in pool.map(damage, [(kind, n) for kind in DAMAGE]):
            print(row)


def main(n=200, first=0):
    count, clocks, bad = Counter(), Counter(), 0
    with ProcessPoolExecutor(int(os.environ.get("JOBS", max(os.cpu_count() // 2, 1)))) as pool:
        for kind, c, failure in pool.map(play, [(k, s) for s in range(first, first + n) for k in KINDS], chunksize=4):
            count[kind] += 1
            clocks[kind] += c
            if failure:
                bad += 1
                print(f"FAILED {failure}", flush=True)
    for kind in KINDS:
        print(f"{count[kind]:6d} {kind}, {clocks[kind]} clocks")
    print(f"{n * len(KINDS) - bad} of {n * len(KINDS)} passed")
    return 1 if bad else 0


if __name__ == "__main__":
    if sys.argv[1:2] == ["damage"]:
        sys.exit(damage_table(*map(int, sys.argv[2:3])))
    sys.exit(main(*map(int, sys.argv[1:3])))
