#!/usr/bin/env python3
"""Hostile surroundings for the chip.  tb/fuzz.py stays inside the limits of docs/FIRMWARE.md on purpose; this file leaves them, or sends what no
specification allows, and says what still has to be true.

    unknown_baud    a UART whose rate nobody tells the chip: a program measures it and then has to receive every byte
    noisy_edges     contacts that bounce: every edge is a burst of pulses, as wide as the receiver can stand.  Every byte still has to be right
    line_storm      noise, breaks, a wrong rate.  Anything may arrive meanwhile, but after 12 bits of rest every byte has to be right again
    hostile_learner examples/auto_uart.s and the learner of the chip, behind noise, breaks, Manchester code, a square wave or bytes of another rate, cut off in the middle
                    of a bit.  It may be wrong for a while, but it has to find the true rate by itself, and from then on everything is right, in both directions
    hot_shift       the host changes the protocol of thread 1 in the middle of a bit, again and again, and thread 0 must not move one edge
    malformed_do    binary frames AA 55 | DO_ID | SLOT | FLAGS | TS16 | LEN | PAYLOAD | CRC8, damaged in every way; the chip has to judge each one right
    hostile_race    examples/race.s, which has to find out what is on the pins, with a storm in front of every device, or another device that is cut off in the middle of a bit.  The right rules
                    have to win all the same, and a hole in the data has to be admitted.  Then the data objects from uo6 are damaged on their way to toolchain/do_parser.py
    hostile_bridge  the same storms and broken devices in front of examples/race.s with the bridge, while examples/bridge.s sends by another rule and the host changes that rule at any time.  Every object that
                    leaves behind a storm has to be one that the device has sent, whole, in order and by the timing of the rule that holds then
    hostile_rules   eight rules that nobody has checked: random bits, sound rules with one wrong bit, half empty slots.  examples/race.s runs by them on a signal that fits none, until the host stops it at any
                    clock.  Whatever leads, uo6 has to stay readable and the dictionary has to stay as it is.  Then the host writes sound rules, without a reset, and the next race has to find them
    hostile_stop    the host stops one thread or both of a race with the bridge at any clock, most often when it hurts: an object is half received, words wait, a frame is on uo6, the slot has just won.  Then
                    both start again, without a reset.  Nothing of the life before may come out, neither on uo6 nor on the other side, and everything has to work as the first time
    hostile_load    the host replaces rules with examples/rules.s again and again, stops in the middle of a load and begins another one, while thread 1 reads the same slots word by word.  It must never get a rule
                    that the host has not sent, and never an older one behind a newer one
    hostile_writers the host replaces rules through both threads at once, each in slots of its own.  Thread 0 wins every conflict and thread 1 is not told, so it reads each word back.  No slot may ever hold half a rule
    hostile_burst   examples/race.s and a device that sends much faster than uo6 can tell it, and then again slowly enough, by the table of docs/FIRMWARE.md.  Bytes are lost, but each hole is told, and from the fourth
                    frame behind a burst on nothing is missing
    stalled_host    good frames, but the host stops reading for a while.  What was damaged by that must not be called good, and then all is well again

tb/test_adversarial.py plays them on the RTL, with the model in lockstep; tests/test_adversarial.py and this file on the model alone:

    python3 adversary.py [scenarios of each kind] [first seed]
    python3 adversary.py pauses [runs of each kind]        what the learner makes of a clean line with the same pause behind every byte
    python3 adversary.py damage [frames of each kind]      how much of the damage an 8-bit CRC lets through, and what a limit for LEN is worth

The programs in here are part of the tests, not of examples/.  The frame format is that of docs/ISA.md, section 7: what one chip sends on uo6, another one can judge.
"""
import bisect
import math
import os
import random
import sys
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

from board import CLK, ILLEGAL, Bridge, I2cTarget, Listener, Race, Scenario, SpiTarget, Talk, Uart, bridge_rules, has_a_reason, in_order, run_on_model, uart_decode, uart_wave, words_of
from do_parser import Parser
from fuzz import race as draw_race
from rules import Rule
import asm

asm_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "examples")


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
    def __init__(self, rate, n=10, seed=0, source=AUTOBAUD, low=False, **kw):
        """low: the line is low when the program starts, and that is no edge."""
        super().__init__(source, seed, **kw)
        rng, begin = self.rng, 20 + 50 * self.rng.random()
        if low:
            self.idle, self.level = (0xFE, 0xFF), 0
        self.sent = [0x00, 0xFF, 0x55][:n] + [rng.getrandbits(8) for _ in range(n - 3)]
        frames = []
        for b in self.sent:
            if rng.random() < .4:              # nothing of this may arrive
                frames.append(rng.choice([("glitch", rng.uniform(.1, .25), 1.5), (rng.getrandbits(8), 0, 1.5)]))
            frames.append((b, 1, rng.choice((0, 0, rng.random() * 3))))
        # the clock of the sender drifts by up to half a percent after the measurement
        self.send([(0x55, 1, rng.getrandbits(1))], CLK / rate, begin + CLK / rate * low)
        first, start = self.wave, self.end
        if low:
            first.appendleft((begin, 1))
        assert first.pop()[1] == first[-1][1] == 1       # the line is high since the stop bit; saying it again could come in the middle of the first bouncing edge
        self.send(frames, CLK / rate * rng.uniform(.995, 1.005), start)
        self.wave = first + deque(bounce(self.wave, .05 * self.bit, .15 * self.bit, rng))
        assert list(self.wave) == sorted(self.wave, key=lambda x: x[0])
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


def storm(rng, attacks, bit, t):
    """What disturbs a line from t on: ([(time, level)], its end, [the breaks]).  attacks: [(kind, length in bits)], and a third value
    for how much longer than ours its symbols are, else that is drawn."""
    wave, breaks = [], []
    for kind, bits, *factor in attacks:
        stop, level = t + bits * bit, 1

        def longer(a, b):
            return factor[0] if factor else log_uniform(rng, a, b)
        if kind == "break":
            wave += [(t, 0), (stop, 1)]
            breaks.append((t, stop))
        elif kind in ("wrong rate", "cut"):    # cut: it ends anywhere, also in the middle of a bit
            frames = [(rng.getrandbits(8), 1, 0) for _ in range(max(1, int(bits / 10)))]
            w, end = uart_wave(frames, bit * longer(.125, 8), t)
            stop = end if kind == "wrong rate" else t + (end - t) * rng.uniform(.3, 1)
            wave += [x for x in w if x[0] < stop]
        elif kind in ("square", "manchester"):
            half = bit * longer(.3, 4)
            while t < stop:
                level ^= 1
                wave.append((t, level))
                t += half * (1 if kind == "square" else rng.choice((1, 2)))
        else:                                  # how long a level lasts, in clocks
            a, b = {"needles": (.05, 1.5), "noise": (.5, bit), "slow noise": (.3 * bit, 3 * bit)}[kind]
            while t < stop:
                level ^= 1
                wave.append((t, level))
                t += log_uniform(rng, a, b)
        wave.append((stop, 1))
        t = stop
    return wave, t, breaks


class LineStorm(Uart):
    REST = 12                                  # bits; a receiver that has seen a start bit in the noise needs 10 to be back

    def __init__(self, rate, storms, seed=0, rest=REST, **kw):
        super().__init__(rate, seed=seed, **kw)
        rng, bit = self.rng, self.bit
        self.early = [rng.getrandbits(8) for _ in range(rng.randrange(4))]            # it does not begin with the storm
        wave, t = uart_wave([(b, 1, 0) for b in self.early], bit, 3 * bit)
        t += bit
        more, t, breaks = storm(rng, storms, bit, t)
        wave += more
        self.silent = [[a + 11 * bit, b, None] for a, b in breaks]
        self.calm, self.before_calm = t + rest * bit, None
        begin = self.calm
        if rest >= self.REST:
            # Then a break and a glitch on a line at rest.  Nothing at all may come out of them, neither at once nor when the line is high again.
            up = self.calm + rng.uniform(11, 30) * bit
            glitch = up + 2 * bit, up + rng.uniform(2.1, 2.35) * bit
            wave += [(self.calm, 0), (up, 1), (glitch[0], 0), (glitch[1], 1)]
            begin = glitch[1] + rest * bit
        shift = begin - self.wave[0][0]
        self.wave = deque(wave + [(a + shift, v) for a, v in self.wave])
        self.end += shift
        self.limit += int(self.end)

    def observe(self, e):
        super().observe(e)
        n = len(self.from_chip[1]) + len(e.rx[1].q)
        if self.before_calm is None and self.c >= self.calm:
            self.before_calm = n
        # A line that is held low has no byte in it.  One that began before may still end in its first 11 bits.
        for s in self.silent:
            if s[0] <= self.c < s[1]:
                s[2] = n if s[2] is None else s[2]
                assert n == s[2], "a byte out of a break"

    def check(self, e):
        got, k, n = self.from_chip[1], len(self.early), self.before_calm
        assert got[:k] == self.early, f"before the storm {got[:k]}, expected {self.early}"
        assert got[n:] == self.expected, f"after the storm {got[n:]}, expected {self.expected}"
        self.from_chip[1] = self.expected
        super().check(e)


# ================================================================== binary DO frames
# To the host go DO_ID, SLOT, FLAGS, TS, LEN and the payload as they arrive, and then the verdict: 1 good, 0 not.  The CRC takes the highest bit of a byte first and the UART sends the
# lowest one first, so the CRC cannot be fed by `in`: each byte is shifted out once more, on a pin that nobody looks at, in 10 of the 60 clocks before its stop bit.  A byte with a wrong stop bit counts as
# a byte, but it leaves flag 1 behind, and then the frame is not good, whatever its CRC says.  The length is used before the CRC has confirmed it.  So one above LONGEST ends the
# frame at once with a 0, or a single wrong bit could swallow 255 bytes of good frames.
LONGEST = 16                                   # what do_stream.sv sends at most
DO_GATE = """
        .equ RATE 1000000
        .equ LONGEST 16
        .equ SPARE uo5
        .thread 1
        mov cfg, CRC_TX | TXMSB | inpin(ui0)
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
        mov osr, isr
        mov x, 8
again:  out SPARE | djnz again
        wait tick
        bph ui0, back
        setf 1
back:   mov pc, y
"""


def crc8(data):
    crc = 0
    for b in data:
        for i in range(7, -1, -1):             # one bit after the other, the highest one first
            crc = (crc << 1 & 0xFF) ^ (7 if (crc >> 7 ^ b >> i) & 1 else 0)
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


DAMAGE = ("good", "bit", "crc", "cut", "insert", "delete", "long len", "short len", "no sync", "half sync", "double sync", "stop bit", "frame in frame", "empty", "garbage",
          "limit", "over", "len bit")


def do_damage(kind, rng, longest):
    """One frame as [(byte, stop bit)], after something has happened to it."""
    p = [rng.choice((0xAA, 0x55, rng.getrandbits(8))) for _ in range(rng.randrange(1, 9))]
    if kind == "empty" or (kind == "crc" and rng.random() < .2):
        p = []
    if kind == "frame in frame":               # the length covers it, so nobody may look into it
        p = do_frame(rng, p[:3])
    if kind == "limit":                        # the longest that the program has to take
        p = [rng.getrandbits(8) for _ in range(LONGEST)]
    f = do_frame(rng, p)
    if kind == "over":                         # and the shortest that it must not
        f[7] = LONGEST + 1
    elif kind == "len bit":
        f[7] ^= 1 << rng.randrange(8)
    elif kind == "bit":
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
        f[7] = rng.choice((rng.randrange(f[7] + 1, longest + 1), rng.randrange(LONGEST + 1, 256)))      # the second: more than the program accepts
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

    def __init__(self, rate, n, stall, seed=0, source=DO_GATE, begin=None, heads=None, **kw):
        """stall: the frames, first and last, between which the host does nothing.  It begins in any of the first bytes, so the FIFO can be full in front of each push of the program.
        begin, heads: in which byte, and how many heads of too long frames there are; else they are drawn."""
        super().__init__(source, seed, {"RATE": rate}, **kw)
        rng = self.rng
        self.sent = [do_frame(rng, [rng.getrandbits(8) for _ in range(rng.randrange(2, 8))]) for _ in range(n)]
        line, starts = [], []
        for f in self.sent[:-2]:
            starts.append(len(line))
            for _ in range(rng.choice((0, 0, 1, 2)) if heads is None else heads):         # heads of frames that are too long, to which the program says 0 at once
                line += [(b, 1, 0) for b in (0xAA, 0x55, *(rng.getrandbits(8) for _ in range(5)), rng.randrange(LONGEST + 1, 256))]
            line += [(b, 1, 0) for b in f]
        line += [(0, 1, 0)] * (LONGEST + 10)   # the longest frame that a wrong length can begin
        line += [(b, 1, 0) for f in self.sent[-2:] for b in f]
        self.send(line, CLK / rate, 20)
        # It ends in the stop bit before some byte, so the receiver is in step again at once and only the CRC can tell; or anywhere.
        end = starts[stall[1]] + rng.randrange(8) - (rng.uniform(.02, .08) if rng.random() < .7 else rng.random())
        self.window = [20 + 10 * self.bit * a for a in (starts[stall[0]] + (rng.uniform(0, 8) if begin is None else begin), end)]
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
        self.strange = [b for b in good if b not in bodies]                     # one stall mutilates one frame, so only many runs can tell: tests/test_adversarial.py
        assert len(self.strange) <= 1, self.strange
        good = [b for b in good if b in bodies]
        assert good == [b for b in bodies if b in good], "in the order in which they were sent"
        assert good[-2:] == bodies[-2:], "the frames after the stall"
        assert len(good) < len(bodies), "nothing was lost, so nothing was tested"


# ================================================================== the learner in bad company
class HostileLearner(Scenario):
    """examples/auto_uart.s after something that is no UART, or one of another rate.  What it learned from that may be wrong, and it notices that only by a low stop bit.  So the other
    side goes on sending, in blocks.  Two things are owed to the program, else it can stay wrong for ever; test_adversarial.py shows both.
    * Pauses of eleven bits of the *wrong* rate, because it looks for a start bit only behind so many high ones.  The attacks have symbols of up to 8 bits: every second pause is 8 times as long.
    * Some bytes without a gap: if its bits are 6 to 15 % too long, it takes the stop bit for bit 7, and samples the gap instead of the stop bit.
    When a whole block has arrived, everything has to be right from then on: each byte of the next two blocks and nothing else, and the answers.
    How right is the rate?  The learner rounds every run between two edges to whole bits, so a pause of .4 bits makes 1.4 bits of time and counts as one: the pauses are in the answer.
    If it was measured on the true signal alone, average() works out from the wire what it has to be.  If the measurement had begun before that, it may be a mixture.  In both cases
    it can be wrong by as much as a receiver does not notice, half a bit in 9.5, and the answers have the wrong rate, too."""
    limit = 4_000_000
    BLOCK = 60                                 # bytes; the learner needs about 50
    BLOCKS = 12                                # in which the rate has to be found

    def __init__(self, bit, attacks, seed=0, blocks=BLOCKS, slow=8, dense=40, gaps=(0, 3), **kw):
        """slow: how much longer the long pauses are.  dense: so many bytes of a block have no gap behind them, and the others have one of `gaps` bits."""
        super().__init__([("auto_uart.s", {})], seed, **kw)
        self.bit, self.blocks, self.slow, self.dense, self.gaps = bit, blocks, slow, dense, gaps
        wave, self.t, _ = storm(self.rng, attacks, bit, 3 * bit)
        self.calm, self.began, self.was = self.t, 0, (0, 0)
        self.others, self.beside = random.Random(f"others-{seed}"), 0xE
        self.edges, self.window = [], None     # the clocks in which the line has changed; when the learner counted for its last credible answer
        self.wave = deque(wave)
        # a Manchester signal whose halves have the three clocks that docs/ISA.md asks for, and one for the sampling, is no UART
        times = [a for a, _ in wave]
        self.no_uart = all(kind == "manchester" for kind, *_ in attacks) and min(b - a for a, b in zip(times, times[1:-1])) >= 4
        self.rx, self.line, self.good, self.n = 1, [], 0, 0
        self.block, self.mark, self.say = None, 0, None
        self.to_chip[0].append(0x69)           # to be sent when it believes that it knows a rate; it must not get stuck with it

    def next(self, e):
        """The pause behind a block is over.  Has the block arrived?"""
        if self.block is not None:
            got = self.from_chip[1][self.mark:]
            assert got == self.block or not self.good, f"block {self.n}: the rate was known, and then {got}, not {self.block}"
            self.good += got == self.block
        self.mark = len(self.from_chip[1])
        if self.good == 3:
            assert e.tx[0].empty and not self.to_chip[0], "the byte from before is still there"
            self.say, self.answer = self.c, [self.rng.getrandbits(8) for _ in range(4)]
            self.to_chip[0].extend(self.answer)
            return
        self.n += 1
        assert self.n <= self.blocks, f"not found in {self.blocks} blocks: {self.bit} clocks per bit, not {e.th[1].pll_d}/{e.th[1].pll_n}"
        self.block = [self.rng.getrandbits(8) for _ in range(self.BLOCK)]
        gaps = [0] * self.dense + [self.rng.uniform(*self.gaps) for _ in range(self.BLOCK - self.dense)]
        wave, end = uart_wave([(b, 1, g) for b, g in zip(self.block, gaps)], self.bit, max(self.t, self.c + 1))
        self.wave.extend(self.needles(wave) if self.bit >= 20 and self.dense else wave)
        self.t = end + 14 * self.bit * (self.slow if self.n % 2 else 1)

    def needles(self, wave):
        """Pulses of up to a clock on the true signal.  The learner does not see them, by its filter, and the receiver does not take them for a start bit.  They are away from the middle of the
        bits, where it samples, and from the start bits, which it would miss after one.  Not if every byte has a pause behind it: the rate can be 5 % off then, and it samples anywhere."""
        edges = [(t, v) for i, (t, v) in enumerate(wave) if v != (wave[i - 1][1] if i else 1) and not (i + 1 < len(wave) and wave[i + 1][0] == t)]
        out = list(wave)
        for (a, v), (b, _) in zip(edges, edges[1:]):
            at = a + (self.rng.randrange(max(1, int((b - a) / self.bit))) + self.rng.uniform(.2, .3)) * self.bit
            if self.rng.random() < .15 and at < b - (.8 * self.bit if v else 2):
                out += [(at, 1 - v), (at + .999, v)]
        return sorted(out, key=lambda x: x[0])

    def observe(self, e):
        super().observe(e)
        assert not (self.no_uart and self.c < self.calm and e.flags & 2), "a Manchester signal is no UART"
        # The last time that the learner began to measure: a new search for the shortest run, or a shorter one than all before, which throws the average away
        ln = e.learner
        now = ln.state, ln.tmin
        if now != self.was and (ln.state == ln.TMIN != self.was[0] or (ln.state == ln.AVG and self.was[0] in (ln.AVG, ln.MEAS))):
            self.began = self.c
        if ln.state == ln.MEAS != self.was[0]:
            self.counting = self.c
        if ln.state == ln.EVAL != self.was[0]:
            self.counted = self.counting, self.c
        if self.was[0] == ln.EVAL != ln.state and ln.ok:
            self.window = self.counted
        self.was = now

    def clock(self, e):
        if self.say is None and self.c + 1 > self.t:
            self.next(e)
        return super().clock(e)

    def average(self):
        """Between which two lengths the answer has to be: all whole runs of the last measurement, their clocks by their bits.  From the edges on the wire and the true length of a bit; a run
        that is nearly a half too long may be rounded in both ways.  As in docs/ISA.md, pauses do not count, nor does what no longer fits into the sums.
        The bits of a run are counted with a first estimate, the mean of the last 16 runs that looked like one bit, and a short pause behind a single bit is in that one as well."""
        delay = 4                              # clocks from the pin to the learner
        edges = []                             # without the pulses of one clock
        for t in self.edges:
            if edges and t == edges[-1] + 1:
                edges.pop()
            else:
                edges.append(t)
        inside = [i for i, t in enumerate(edges) if self.window[0] < t + delay <= self.window[1]]
        assert 128 <= len(inside) <= 130, f"docs/ISA.md: 128 edges for the statistics, and one before them, not {len(inside)}"
        runs = [b - a for a, b in zip(edges, edges[1:]) if b + delay <= self.window[0]][-64:]
        ones = [n for n in runs if n <= 1.5 * self.bit][-16:]
        guess = sum(ones) / len(ones)
        low, high = math.inf, 0
        for first in inside[:2]:               # was the edge at either end still in time?
            for last in inside[-2:]:
                for unit in (guess * .98, guess * 1.02):
                    bits = clocks = 0
                    for a, b in zip(edges[first:last], edges[first + 1:last + 1]):
                        n = max(1, math.floor((b - a) / unit + .5))
                        if n < 10 and bits + n <= 255 and clocks + b - a <= 65535:
                            bits, clocks = bits + n, clocks + b - a
                    low, high = min(low, clocks / bits), max(high, clocks / bits)
        return low * .998, high * 1.002

    def wires(self, uo, uio, oe):
        self.line.append(uo & 1)
        was = self.rx
        while self.wave and self.wave[0][0] < self.c + 1:
            self.rx = self.wave.popleft()[1]
        if self.rx != was:
            self.edges.append(self.c)
        if self.others.random() < .4:         # the other pins of the learner carry something else, much busier, and it was told to look at RX only
            self.beside ^= 2 << self.others.randrange(3)
        return 0xF0 | self.beside | self.rx, 0xFF

    def finished(self):
        return self.say is not None and self.c > self.say + 60 * self.bit

    def check(self, e):
        n, d = e.th[1].pll_n, e.th[1].pll_d
        self.pure = self.began > self.calm + 4                      # an edge needs four clocks through the synchroniser and the filter
        unnoticed = .5 / (9.5 if self.dense else 8.5)               # without a gap the start bit of the next byte is in the place of the stop bit; with gaps only bit 7 can tell
        self.may = self.average() if self.pure else (0, math.inf)
        assert abs(d / n / self.bit - 1) < unnoticed and self.may[0] <= d / n <= self.may[1], f"{d}/{n} clocks per bit, it is {self.bit}, learned {'after' if self.pure else 'during'} the attack, and has to be in {self.may}"
        assert (e.th[0].pll_n, e.th[0].pll_d) == (n, d), "thread 0 has another rate than thread 1"
        assert len(self.from_chip[1]) == self.mark, "bytes out of a line at rest"
        got, starts = uart_decode(self.line[self.say:], d / n)
        assert got == self.answer, (got, self.answer)
        assert starts[0] < 6 * d / n and abs(starts[-1] - starts[0] - 30 * d / n) < .5 * d / n, "it has to answer at once and without gaps"


# ================================================================== another protocol in the middle of everything
# What the host has to run between two programs, because stopping a thread leaves its pins, its flags and its FIFO as they are (docs/ISA.md, "Running").
SWEEP = """
        .thread 1
        z uio2 | z uio3
        z uio4
        clrf 0 | clrf 1 | clrf 2 | clrf 3
more:   btxe end
        pull x
        jmp more
end:    halt
"""


# And what a program can leave behind at the worst.
DIRTY = """
        .thread 1
        hi uio2 | lo uio3
        lo uio4
        setf 0 | setf 1 | setf 2 | setf 3
        halt
"""


class HotShift(Scenario):
    """Thread 0 sends one long UART stream without a gap.  Meanwhile the host stops thread 1 at any clock, or after everything has been checked, loads another program and starts it
    with the devices that belong to it."""

    strict = True                              # is the sweep itself checked, or only what the next protocol makes of it?

    def __init__(self, rate, plan, seed=0, sweep=SWEEP, **kw):
        """plan: [(function that makes a scenario for thread 1, clock at which it is broken off, or None)]"""
        super().__init__([], seed, **kw)
        self.words = [words_of("uart.s", {"RATE": rate})[0], []]
        self.sweep = asm.assemble(sweep).words[1]
        self.plan, self.bit = [(s, stop and min(stop, int(s.limit) - 1)) for s, stop in ((make(), stop) for make, stop in plan)], CLK / rate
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
        yield from load(asm.assemble(DIRTY).words[1])
        yield {"run": 3}
        e = yield {}
        while not e.th[1].halted:
            e = yield {}
        yield {"run": 1}
        e = yield {}
        assert e.flags == 15 and e.uio_oe == 0x1C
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
            assert (e.tx[1].empty and not e.flags and not e.uio_oe & 0x1C) or not self.strict, "the sweep has left something"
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


# ================================================================== the race in bad company
WIRE = ("bit", "cut", "insert", "delete", "garbage", "sync", "twice")


def damaged_wire(rng, frames, share=.3):
    """The bytes of these frames, some of them damaged, and the frames that are not.  The end of the line is long enough for every wrong LEN."""
    out, whole = bytearray(), []
    open_ = None                               # the frame before, if it was cut off, and where it begins
    for f in frames:
        b = bytearray(f)
        kind = rng.choice(WIRE) if rng.random() < share else None
        if kind == "bit":
            b[rng.randrange(len(b))] ^= 1 << rng.randrange(8)
        elif kind == "cut":
            del b[rng.randrange(1, len(b)):]
        elif kind == "insert":
            b.insert(rng.randrange(1, len(b)), rng.getrandbits(8))
        elif kind == "delete":
            del b[rng.randrange(len(b))]
        elif kind == "garbage":                # in front of it, so the frame is whole
            b[:0] = bytes(rng.getrandbits(8) for _ in range(rng.randrange(1, 30)))
        elif kind == "sync":                   # the beginning of a frame that never comes
            b[:0] = b"\xAA\x55" + bytes((rng.getrandbits(8), rng.randrange(8), rng.getrandbits(8)))[:rng.randrange(4)]
        elif kind == "twice":                  # its first half and then all of it, as after a reset of the sender
            b[:0] = b[:rng.randrange(2, len(b))]
        if open_:
            mend(out, whole, *open_, b)
        open_ = (bytes(f), len(out)) if len(b) < len(f) and f.startswith(bytes(b)) else None
        if bytes(b[-len(f):]) == bytes(f):
            whole.append(bytes(f))
        out += b
    if open_:
        mend(out, whole, *open_, bytes(30))
    return bytes(out) + bytes(30), whole


def mend(out, whole, frame, at, behind):
    """A frame that was cut off, if what follows is just its missing end: nobody could say to which of the two that belongs, so it stays whole."""
    if (bytes(out[at:]) + bytes(behind)).startswith(frame):
        out[at:] = frame
        whole.append(frame)


def parsed(rng, data):
    """In pieces of any size, as they come from a serial port."""
    parser, got, i = Parser(), [], 0
    while i < len(data):
        n = rng.choice((1, 2, 7, 64))
        got += parser.feed(data[i:i + n])
        i += n
    return [f.to_bytes() for f in got]


def judge(sent, whole, got):
    """Which frames were never sent, a matter of chance for a CRC of 8 bits.  Every whole one has to be there, in order, and none twice.  A strange one has up to 25 bytes, so it can hide three whole ones."""
    strange, at, lost = [f for f in got if f not in sent], 0, 0
    for f in whole:
        try:
            at = got.index(f, at) + 1
        except ValueError:
            lost += 1
    assert lost <= 3 * len(strange), "a damaged frame has cost a whole one"
    assert not Counter(f for f in got if f in sent) - Counter(sent), "a frame has come out twice"
    return strange


def as_learned(rule, objects):
    """What the rules of the learner make of a device that follows `rule`: words of 8 bits, for a clocked link the highest bit first, taken at the rising edge.  None: it cannot be said, because the data
    change just there, or because the stop bit is taken for data."""
    if rule.mode == "clocked":
        if rule.clkinv:
            return None
        lines = [[b ^ rule.datainv for b in in_order(o, rule)] for o in objects]
        return [[int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, len(bits), 8)] for bits in lines if len(bits) % 8 == 0]       # else it is no whole number of words
    if rule.code == "levels":
        return objects if rule.bits == 8 and not rule.msb else None
    return []                                  # it does not know the sync header, so it says nothing


def behind_storms(rng, rules, talks, attacks, rest):
    """(the first pause, the talks with room for the storms between them, and what is on the pins before each: [(time, pin, level)] from the end of the device before it).
    attacks: for each device what is on the line before it: ("device", rule, share of its time after which it is cut off), or (pin, [(kind, length in symbols)])"""
    waves = []
    for (slot, _), attack in zip(talks, attacks):
        events, length, unit = [], 0.0, float(rules[slot].clocks)
        for a in attack:
            if a[0] == "device":
                _, rule, share = a
                talk = Talk(rng, rule, [[rng.getrandbits(rule.bits) for _ in range(3)] for _ in range(8)], 0.0)
                end = talk.end * share
                events += [(t, p, v) for t, p, v in talk.out if t < end]
            else:
                wave, end, _ = storm(rng, a[1], unit, 0.0)
                events += [(t, a[0], v) for t, v in wave]
            length = max(length, end)
        waves.append((events, length + rest * unit))
    talks = [(slot, dict(kw, pause=waves[i + 1][1] if i + 1 < len(waves) else kw.get("pause", 4000))) for i, (slot, kw) in enumerate(talks)]
    return waves[0][1], talks, [events for events, _ in waves]


def with_storms(events, talks, waves):
    begins = [50.0] + [t.end for t in talks[:-1]]
    return deque(sorted([*events, *((t + b, p, v) for b, wave in zip(begins, waves) for t, p, v in wave)], key=lambda x: x[0]))


class HostileRace(Race):
    """The storms are on some of the pins that the next device will use, so for the receivers they are part of the signal.  A device that is cut off leaves its pins as they are.
    With RACE_AUTO the learner can be asked because of a storm, and then it can be the one who finds the rules of the next device.  Slot 7 leads then, and keeps the lead from the slot in the
    dictionary that is right, too: its words are as whole.  What comes out may differ in the order of the bits.  `shadowed` counts it; docs/ARCHITECTURE_WHITEPAPER.md, section 5.5."""
    REST = 12                                  # symbols between a storm and the next device
    LEARNED = 0x5A

    def __init__(self, rules, talks, attacks, seed=0, **kw):
        rng = random.Random(f"race-{seed}")
        first, talks, waves = behind_storms(rng, rules, talks, attacks, self.REST)
        super().__init__(rules, talks, seed, start=50 + first, lost_ok=True, **kw)
        self.events = with_storms(self.events, self.talks, waves)
        self.wire, self.auto = rng, kw.get("auto", 1)

    def check(self, e):
        frames = self.frames()                 # which are whole, whatever has happened on the pins
        times = self.times(frames)
        out = {slot: b"".join(f.payload for f in frames if f.slot == slot) for slot in range(8)}
        self.shadowed = 0
        for t in list(self.talks):
            if self.auto and bytes(b for i, o in enumerate(t.objects) if i not in t.bad for b in o)[-6:] not in out[t.slot] and out[7]:
                self.shadowed += 1
                leads = [f.slot for f, us in zip(frames, times) if f.payload and us <= t.end / 60 + 2][-1:]
                assert leads == [7], f"at the end of the device of slot {t.slot} not slot 7 leads, but {leads}"
                whole = [o for i, o in enumerate(t.objects) if i not in t.bad]            # a frame that ends inside a word is no good for slot 7 either
                t.slot, t.bad, objects = 7, [], as_learned(t.rule, whole)
                if objects is None:
                    self.talks.remove(t)
                else:
                    t.objects = objects
        super().check(e)
        for f in frames:
            rule = self.rules.get(f.slot)
            assert f.lane == f.slot % 2 and f.do_id == (rule.do_id if rule else self.LEARNED), f"lane or DO_ID of {f}"
            assert f.mode == rule.mode if rule else f.mode in ("single", "clocked"), f"mode of {f}"
        for t in self.talks:
            _, holes, strange = self.follow(bytes(t.reign[2]), bytes(t.sent))
            told = sum(f.lost and not f.won and not f.errors for f in t.reign[1])       # not in the data: what was lost before the lead was won, and what was called bad after that
            assert told <= holes or strange, f"{told} frames of slot {t.slot} tell of a loss, but there are {holes} holes"
        sent = [f.to_bytes() for f in frames]
        data, whole = damaged_wire(self.wire, sent)
        strange = judge(sent, whole, parsed(self.wire, data))
        assert len(strange) <= 2 + (len(sent) - len(whole)) / 40, f"{len(strange)} frames that nobody has sent, of {len(sent) - len(whole)} damaged ones"      # the CRC allows 1 in 256

    def times(self, frames):
        """TS without the overflow, in microseconds.  Compared with the place of the frame on the line: what it tells of has happened after SLOT of the frame before was sent, and before its own.  A lead can
        be won while the last frame of the other lane is still to come, but not before what that one tells of."""
        begin = self.line.index(1)
        _, starts = uart_decode(self.line[begin:], self.BIT)
        at, out, before, slack = 0, [], 0.0, 3
        for f in frames:
            slot = (begin + starts[at + 3]) / 60
            at += len(f.to_bytes())
            us = f.ts + 65536 * math.floor((slot + slack - f.ts) / 65536)
            least = (out[-1] if out else 0) if f.won else before
            assert us >= least - slack, f"{f} is sent at {slot:.0f} us, and the one in front of it at {before:.0f}"
            assert not out or us >= out[-1], f"{f} is older than the frame in front of it, {out[-1]} us"       # without any slack: the parser takes one microsecond back for 65 ms ahead
            out.append(us)
            before = slot
        return out


class HostileBridge(Bridge):
    """Storms and broken devices in front of a chip that translates by itself.  Bridge.check says that the last objects of each device leave whole, in order and by the timing of the rule that holds
    on the other side, and nothing behind them.  Here also: what crosses the bridge by the rules of the device was sent by it.  That is judged where it crosses, so a slow sender does not hide it."""
    REST = 12

    def __init__(self, rules, talks, attacks, to, need, seed=0, **kw):
        """to: the slots to send by.  The host names the second one near the end of the second device, and so on.  need: so many objects of each device can be over before its rules are found."""
        assert len(to) <= len(talks)
        rng = random.Random(f"bridge-{seed}")
        first, talks, waves = behind_storms(rng, rules, talks, attacks, self.REST)
        super().__init__(rules, talks, [(slot, 0) for slot in to], seed, start=50 + first, lost_ok=True, skip=math.inf, **kw)       # check has a sharper limit
        self.need = need
        self.begins = [t.out[0][0] + 12 * t.unit for t in self.talks]
        self.orders = deque((slot, t.end - rng.uniform(.1, .25) * (t.end - begin)) for slot, t, begin in zip(to[1:], self.talks[1:], self.begins[1:]))
        self.events = with_storms(self.events, self.talks, waves)
        self.limit = int(self.end) + 100_000
        self.crossed, self.cp, self.vp, self.waiting, self.led = [], 0, 0, 0, False

    def observe(self, e):
        super().observe(e)
        b = e.race.bridge
        new, fine = b.cp - self.cp & 31, b.visible + b.good                  # the words that were found good in the clock before
        if 0 < new <= len(fine) and e.race.on and e.race.solo:               # more: the pointer went back, because the rules have failed
            words = fine[-new:]
            assert [last for _, last, _ in words] == [0] * (new - 1) + [1] and not any(hole for *_, hole in words[1:]), f"clock {self.c}: {words} is not one object"
            self.crossed.append((self.c, e.race.lane[0].slot, [byte for byte, *_ in words]))
        self.cp = b.cp
        # docs/ISA.md, section 8: "What was found good waits until the slot leads", and "After a win thread 1 sees all the good objects that are still in the bridge"
        leads, seen = e.race.leads[0], b.vp - self.vp & 31
        assert self.led or leads or not seen, f"clock {self.c}: thread 1 sees words of rules that have not won"
        assert self.led or not leads or seen >= self.waiting, f"clock {self.c}: {self.waiting} good words were waiting for the win, and thread 1 sees {seen}"
        self.vp, self.waiting, self.led = b.vp, len(b.good), leads

    def check(self, e):
        super().check(e)
        self.judged = 0
        for t, begin, need, missing in zip(self.talks, self.begins, self.need, self.missing):
            # How many may be missing in front.  docs/ISA.md, section 7: a leader has at most 15 points, a good object with a proof brings 4, a bad one costs 8 and, below 8, the lead.  Then the search begins anew.
            points, lost = 8, 0
            for i in range(len(t.objects)):
                if i in t.bad:
                    points, lost = (15, i + 1) if points < 8 else (points - 8, lost)
                else:
                    points = min(points + 4, 15)
            gone = [len(o) for i, o in enumerate(t.objects) if i not in t.bad and i < lost + need]
            framed = all(self.rules[s].mode == "clocked" or self.rules[s].code == "manchester" for s in (t.slot, *(s for s, _ in self.to)))
            most = len(gone) if framed else sum(gone)                        # Bridge.check counts words if one of the two sides knows only words
            assert missing <= most, f"slot {t.slot}: {missing} are missing, {most} are explained by the search and by the damage"
            if t.rule.mode != "clocked" and not t.rule.crc:
                continue                       # a word of a UART has no proof but its stop bit
            # A receiver that begins between two words of a clocked frame misses only its beginning: examples/race.s
            good = {tuple(o[i:]) for k, o in enumerate(t.objects) if k not in t.bad for i in range(len(o) if t.rule.mode == "clocked" else 1)}
            for c, slot, data in self.crossed:
                if slot == t.slot and begin + 100 * t.unit < c < t.end:          # by then an object that began in the storm is over
                    assert tuple(data) in good, f"clock {c}: {data} has crossed the bridge, and the device of slot {slot} has not sent it"
                    self.judged += 1


class HostileTarget(Bridge):
    """The other side of a bridge: the host names slots for examples/bridge.s whose rules nobody has checked, and then a sound one.  No program is loaded and no thread is stopped.  What leaves by the wrong
    rules is not judged.  But thread 1 has to take every order, the receiving side must not notice anything (Race.check), and from the first object on that finds the bridge empty behind the last order all of
    them leave whole, in order and by the timing of the sound rule."""
    PATIENCE = 40_000                            # clocks for an order.  At worst an object of 15 words of 16 bits is on its way, 110 clocks for each, and the pause behind it: junk_target

    def __init__(self, junk, rules, talks, to, seed=0, **kw):
        """junk: {slot: four words}"""
        super().__init__(rules, talks, to, seed, skip=math.inf, lost_ok=True, wild=tuple(junk), **kw)
        self.junk, self.taken, self.empty = junk, [], None

    def before(self):
        src = []
        for slot, words in self.junk.items():
            src += [f"sput race, RACE_SLOT | {slot} << 8"] + [f"sput {name}, {w}" for name, w in zip(("rule_d", "rule_n", "rule_line", "rule_frame"), words)]
        return asm.assemble("\n".join(src)).words[0] + super().before()

    def observe(self, e):
        super().observe(e)
        if len(self.taken) < len(self.to) and self.now == self.to[len(self.taken)][0]:
            self.taken.append(self.c)
        elif len(self.taken) < len(self.to):
            slot, when = self.to[len(self.taken)]
            assert self.c < max([when, *self.taken[-1:]]) + self.PATIENCE, f"thread 1 has not taken slot {slot} since clock {when}, at address {e.th[1].pc}"
        elif self.empty is None and self.c > self.taken[-1] + 100 and not self.waits and e.race.leads[0]:
            self.empty = self.c

    def check(self, e):
        super().check(e)
        (t,), (missing,) = self.talks, self.missing
        framed = all(self.rules[s].mode == "clocked" or self.rules[s].code == "manchester" for s in (t.slot, self.to[-1][0]))
        late = [len(o) for o, start in zip(t.objects, t.starts) if start <= self.empty]
        self.judged = len(t.objects) - len(late)
        most = len(late) if framed else sum(late)
        assert missing <= most, f"{missing} are missing, and {most} were sent before the bridge was empty"


class HostileStop(Bridge):
    """One device, and a host that stops the chip again and again, without a reset and without loading anything.  What came out before the last start is not judged.  Behind it nothing may come out that the device
    had sent before, and from the first object on that finds the rules found and the bridge empty all of them leave whole, in order and by the timing of their rule."""
    MOMENTS = {"any": lambda s, e: True,
               "half an object": lambda s, e: bool(e.race.bridge.new),
               "words that wait for the win": lambda s, e: bool(e.race.bridge.good),
               "words that thread 1 has not taken": lambda s, e: bool(e.race.bridge.visible),
               "a frame on uo6": lambda s, e: e.race.frame is not None and e.race.head["idx"] > 3,
               "the slot has just won": lambda s, e: e.race.leads[0] and not s.led}
    SETUP = 3
    SOON, LEADS = 2500, 12_000                   # clocks to wait for the moment; then any will do.  The second for what needs a slot that leads

    def __init__(self, rules, talks, to, stops, seed=0, **kw):
        """stops: [(clocks since the last start, moment, [(run bits, clocks)])].  The last run bits are 0: a thread that goes on alone is behind its `RACE_ON`, and docs/ISA.md wants both to start with the same command."""
        super().__init__(rules, talks, [(to, 0)], seed, skip=math.inf, lost_ok=True, **kw)
        assert all(steps and steps[-1][0] == 0 for *_, steps in stops)
        self.stops, self.steps, self.met, self.led = deque(stops), deque(), Counter(), False
        self.began, self.quiet_since, self.empty, self.lives = 0, None, None, 0
        self.cp, self.slot_was, self.was_on, self.crossed = 0, None, 0, []
        self.limit = int(self.end) + 100_000

    def observe(self, e):
        super().observe(e)
        b, lane = e.race.bridge, e.race.lane[0]
        if self.quiet_since is not None and self.c > self.quiet_since + 1:       # "Stopping either thread empties the bridge, a clock later", and the race ends
            assert not e.race.on and not self.waits and not b.hole and not b.cut, f"clock {self.c}: a thread is stopped, and there are {self.waits} words in the bridge, marks {b.hole}{b.cut}, race {e.race.on}"
            assert not e.uo_out & 0x40, f"clock {self.c}: no race, and uo6 is driven"
        if e.race.on and not self.was_on:
            assert not b.level, f"clock {self.c}: a race begins with {b.level} words in the bridge"
            assert lane.slot == min(s for s in self.rules if s % 2 == 0) and not lane.score, f"clock {self.c}: a race begins in slot {lane.slot} with {lane.score} points"
        new, fine, self.was_on = b.cp - self.cp & 31, b.visible + b.good, e.race.on
        if self.slot_was == self.talks[0].slot and 0 < new <= len(fine) and e.race.on:        # an object has just been found good by the rules of the device
            self.crossed.append((self.c, [byte for byte, *_ in fine[-new:]]))
        self.cp, self.slot_was = b.cp, lane.slot if e.race.on else None
        if self.empty is None and not self.stops and not self.steps and e.race.leads[0] and not self.waits:
            self.empty = self.c

    def host(self, e):
        leads = e.race.leads[0]
        if self.steps:
            run, until = self.steps[0]
            if self.c < until:
                h = {}
            else:
                self.steps.popleft()
                h = {"run": run}
                if run == 3:                     # a new life.  What is judged begins here
                    self.began, self.quiet_since, self.lives = self.c, None, 0
                    self.line, self.out, self.slot, self.crossed = [], [], [], []
        elif self.stops and self.c - self.began >= self.stops[0][0] and (self.now_is(self.stops[0][1], e) or self.c - self.began >= self.stops[0][0] + self.patience(self.stops[0][1])):
            _, moment, steps = self.stops.popleft()
            self.met[moment] += self.now_is(moment, e)
            (first, clocks), t = steps[0], self.c
            self.quiet_since, h = self.c, {"run": first}
            for run, n in [*steps[1:], (3, 0)]:
                t += clocks
                self.steps.append((run, t))
                clocks = n
        else:
            h = super().host(e)
        self.led = leads
        return h

    def wires(self, uo, uio, oe):
        """A stop leaves the pins of thread 1 as they were, so the frame that it has cut goes on until the program puts them at rest: three clocks behind `RACE_SLOT`.  From there on Listener judges every edge."""
        inputs = super().wires(uo, uio, oe)
        if self.now is not None and self.lives < self.SETUP:
            self.lives, self.slot[-1] = self.lives + 1, None
        elif self.now is not None and self.lives == self.SETUP:
            self.lives += 1
            ears = Listener(self.rules[self.now], self.slack)
            levels = {role: ears.level(uo & 15, role) for role, pins in ears.pin.items() if pins}
            assert levels == {"data": 1, **{r: v for r, v in (("frame", 1), ("clock", 0)) if r in levels}}, f"clock {self.c}: {levels} is not the level at rest"
        return inputs

    def now_is(self, moment, e):
        return bool(self.MOMENTS[moment](self, e))

    @classmethod
    def patience(cls, moment):
        return cls.SOON if moment in ("any", "half an object") else cls.LEADS

    def finished(self):
        return not self.stops and not self.steps and super().finished()

    def check(self, e):
        super().check(e)
        (t,), (missing,) = self.talks, self.missing
        size = (lambda o: 1) if all(self.rules[s].mode == "clocked" or self.rules[s].code == "manchester" for s in (t.slot, self.to[0][0])) else len
        ends = [*t.starts[1:], t.end]
        before = [o for o, end in zip(t.objects, ends) if end <= self.began]
        late = [o for o, start in zip(t.objects, t.starts) if start <= self.empty]
        self.judged = len(t.objects) - len(late)
        assert missing >= sum(map(size, before)), f"{missing} are missing, but {sum(map(size, before))} were over before the last start: something has outlived it"
        assert missing <= sum(map(size, late)), f"{missing} are missing, and {sum(map(size, late))} were sent before the bridge was empty"
        if t.rule.mode == "clocked" or t.rule.crc:          # the words of a UART have no proof, so a start in the middle of one can make others of it
            since = {tuple(o[i:]) for o, end in zip(t.objects, ends) if end > self.began for i in range(len(o) if t.rule.mode == "clocked" else 1)}
            strange = [(c, data) for c, data in self.crossed if tuple(data) not in since]
            assert self.crossed and not strange, f"{strange[:3]} of {len(self.crossed)} objects have crossed the bridge, and the device has not sent them since the last start"
        assert t.missed >= sum(map(len, before)), f"uo6 has bytes from before the last start: {t.missed} are missing, {sum(map(len, before))} were over"


class HostileRules(Race):
    """Two races on one chip, without a reset between them.  The rules of the first one are `junk`, eight slots of four words, and what is on the pins is `noise`: [(time, pin, level)].  Which slot leads then is
    a matter of chance, and nothing is said about it.  The second one is that of the arguments, and Race.check judges it as if the chip came out of a reset."""

    def __init__(self, junk, noise, stop, rules, talks, seed=0, auto=1, **kw):
        super().__init__(rules, talks, seed, auto=auto, **kw)
        self.junk, self.noise, self.stop, self.auto = junk, deque(noise), stop, auto
        self.first_line, self.junk_frames, self.steps, self.stop_with = [], None, None, random.Random(f"stop-{seed}").choice((0, 1, 2))
        self.limit = stop + 1000 + int(self.end) + 100_000

    def before(self):
        src = [f"sput baud, {self.BIT - 1}"]
        for slot, words in enumerate(self.junk):
            src += [f"sput race, RACE_SLOT | {slot} << 8"] + [f"sput {name}, {w}" for name, w in zip(("rule_d", "rule_n", "rule_line", "rule_frame"), words)]
        return asm.assemble("\n".join(src + ["halt"])).words[0]

    def _between(self, e):
        """The host stops the first race, writes the sound rules, loads the receiver again and starts it."""
        def load(words):
            for a in range(64):
                yield {"thr": 0, "prog": (a, words[a] if a < len(words) else ILLEGAL)}
        yield {"run": self.stop_with}            # a race also ends if only one of its threads is stopped
        self.judge_junk(e)
        yield {}
        assert not e.race.on and not e.uo_out, "the race goes on with one thread"
        yield {"run": 0}
        clear = [line for s in range(8) if s not in self.rules for line in (f"sput race, RACE_SLOT | {s} << 8", "sput rule_d, 0", "sput rule_n, 0")]
        for program in (asm.assemble("\n".join(clear + ["halt"])).words[0], super().before()):
            yield from load(program)
            yield {"run": 1}
            yield {}
            while not e.th[0].halted:
                yield {}
            yield {"run": 0}
        yield from load(self.words[0])
        yield {"run": 3}

    def clock(self, e):
        if self.c < self.stop:
            self.observe(e)
            self.first_line.append(e.uo_out >> 6 & 1)
            assert not e.uo_out & 0xBF and not e.uio_oe, "it only listens"
            while self.noise and self.noise[0][0] < self.c + 1:
                _, p, v = self.noise.popleft()
                self.levels[p] = v
            self.c += 1
            return sum(v << i for i, v in enumerate(self.levels)) | self.rng.getrandbits(4) << 4, self.rng.getrandbits(8), {}
        if self.steps is None:
            self.levels, self.steps = list(self.rest), self._between(e)
        h = next(self.steps, None)
        if h is None:                          # from here on it is a race like any other, whose clock begins now
            if not self.line:
                self.events, self.end = deque((t + self.c, p, v) for t, p, v in self.events), self.end + self.c
            return super().clock(e)
        if self.c > self.stop + 1:
            assert e.race.on or not e.uo_out, "behind a race uo6 is a plain pin again, and nobody drives it"
        self.observe(e)
        self.c += 1
        return self.idle[0], self.idle[1], h

    def finished(self):
        return bool(self.line) and super().finished()          # not while the first race is on

    def judge_junk(self, e):
        """What is owed to a host that has written nonsense."""
        for slot, words in enumerate(self.junk):
            now = e.rules.slots[slot]
            if now == words:
                continue
            # "Its verdict becomes slot 7, whose DO_ID stays": words of 8 bits, no CRC, no line code, and a clocked one only with a frame signal, its highest bit first, and never inverted
            learned = slot == 7 and self.auto and now[1] >> 8 == words[1] >> 8 and 0 < now[1] & 0xFF and now[0] and now[2] >> 10 == 8 << 2
            if learned and now[2] >> 8 & 3 == 1:
                learned = now[3] == 0x2000 and 3 in e.rules.roles(7)
            elif learned:
                learned = now[3] in (0, 0x8000)
            assert learned, f"slot {slot} was {words} and is {now} behind a race"
        got = uart_decode(self.first_line[self.first_line.index(1):], self.BIT)[0]
        parser = Parser()
        self.junk_frames = parser.feed(bytes(got))
        assert not parser.skipped and not parser.damaged, "something on uo6 is no frame"
        assert all(map(has_a_reason, self.junk_frames)), "a frame without a payload, and without a reason"
        leads = None
        filled = [any(self.junk[s][0] for s in range(lane, 8, 2)) for lane in range(2)]
        for f in self.junk_frames:
            words = e.rules.slots[f.slot]
            assert leads in (None, f.slot) and f.won == (leads is None), f"{f}, and slot {leads} was leading"
            assert f.lane == f.slot % 2, f"lane of {f}"
            assert words[0] or not filled[f.lane], f"{f} is of an empty slot, and the lane has others"
            assert f.do_id == self.junk[f.slot][1] >> 8, f"DO_ID of {f}"
            if words == self.junk[f.slot]:     # else it is slot 7, and the frame can be from before the verdict
                assert ("single", "clocked", "differential", "redundant").index(f.mode) == words[2] >> 8 & 3, f"mode of {f}"
                bits = words[2] >> 12 or 16
                assert words[3] >> 13 & 1 or bits >= 8 or not any(b >> bits for b in f.payload), f"words of {bits} bits in {f}"
            leads = None if f.lost_lead else f.slot


# ================================================================== from a seed
def unknown_baud(rng, seed, wide):
    return UnknownBaud(round(log_uniform(rng, 9_600 if wide else 150_000, 3_000_000)), n=rng.randrange(3, 16), seed=seed, low=rng.random() < .4)


def noisy_edges(rng, seed, wide):
    return NoisyEdges(round(log_uniform(rng, 200_000, 1_500_000)), rng.uniform(0, .08), rng.uniform(.02, .25), seed, error=rng.uniform(-.01, .01), n=rng.randrange(5, 12))


STORMS = ("needles", "noise", "slow noise", "break", "wrong rate")


def line_storm(rng, seed, wide):
    storms = [(rng.choice(STORMS), rng.uniform(1, 60)) for _ in range(rng.randrange(1, 5))]
    return LineStorm(round(log_uniform(rng, 400_000, 3_000_000)), storms, seed, error=rng.uniform(-.03, .03), n=rng.randrange(5, 9))


def hostile_learner(rng, seed, wide):
    kinds = STORMS + ("cut", "square", "manchester")
    attacks = [(rng.choice(kinds), rng.uniform(20, 700)) for _ in range(rng.randrange(1, 4))]
    return HostileLearner(log_uniform(rng, 9, 130 if wide else 14), attacks, seed)


def malformed_do(rng, seed, wide):
    third = [DAMAGE[(3 * i + seed) % len(DAMAGE)] for i in range(6)]       # three seeds in a row have every kind
    kinds = rng.sample(third, 6) + (rng.choices(DAMAGE, k=rng.randrange(6)) if wide else [])
    longest = 255 if wide and rng.random() < .2 else 12
    return MalformedDo(round(log_uniform(rng, 400_000 if wide else 800_000, 1_000_000)), kinds, longest, seed, rng.uniform(-.01, .01), rng.random() < .4, pop_rate=rng.choice((1.0, .005)))      # the second: 200 clocks for a byte, so that some wait in the FIFO


def in_lanes(d, uarts):
    """The same race with its UART rules in this lane, and those that say more, clocked ones and ones with a CRC, in the other one.  Slot 7 stays free."""
    slots = {}
    for weak in (True, False):
        some = [s for s in sorted(d["rules"]) if weak == (d["rules"][s].mode != "clocked" and not d["rules"][s].crc)]
        slots.update(zip(some, range(uarts if weak else 1 - uarts, 7, 2)))
    return dict(d, rules={slots[s]: r for s, r in d["rules"].items()}, talks=[(slots[s], kw) for s, kw in d["talks"]])


def long_enough(rng, rules, slot, objects, broken=0):
    """More objects in front of these, if the chip may take that long to find them, and how many it may need.  broken: in front of the last ones there are so many with damaged ones among them.  docs/FIRMWARE.md gives every slot of the lane up to 256 edges, and behind a storm any of them can be the first one.  Then it needs 15 points, if the other lane has as many:
    one for a word of a UART, four for a clocked object or one with a CRC; and the first one was not seen from its beginning.  On the random boards, without a storm, the devices are shorter."""
    need = 256 * sum(s % 2 == slot % 2 for s in (*rules, 7))
    edges = len(Talk(random.Random(0), rules[slot], objects, 0.0).out)
    n = math.ceil(len(objects) * need / edges) + (6 if rules[slot].mode == "clocked" or rules[slot].crc else 17)
    more = rng.choices(objects, k=max(n + broken - len(objects), 0))
    return [[rng.getrandbits(rules[slot].bits) for _ in o] for o in more] + objects, n


def fewer_bits(rng, d):
    """The random boards have clocked rules with the highest bit first only for words of 8 bits."""
    for slot, r in d["rules"].items():
        if r.mode == "clocked" and r.msb and rng.random() < .5:
            r = d["rules"][slot] = replace(r, bits=rng.randrange(4, 8))
            for who, kw in d["talks"]:
                if who == slot:
                    kw["objects"] = [[w & (1 << r.bits) - 1 for w in o] for o in kw["objects"]]


def hostile_race(rng, seed, wide, uarts=None, auto=None, behind=None):
    """behind: not longer devices, but so many more objects at their ends.  uarts: the lane of the UART rules.  With RACE_AUTO it is lane 1, that of slot 7, as docs/FIRMWARE.md asks.  What the learner makes of a storm is mostly a UART, and in the lane of the known
    UARTs it never keeps the rules of a clocked link waiting."""
    d = draw_race(rng)[1]
    d["auto"] = d["auto"] if auto is None else auto
    if d["auto"] or uarts is not None:
        d = in_lanes(d, 1 if uarts is None else uarts)
    fewer_bits(random.Random(f"bits-{seed}"), d)
    attacks = []
    for slot, kw in d["talks"]:
        r = d["rules"][slot]
        pins = [i for i, role in enumerate(r.pins) if role != "-"]
        some = []
        for pin in rng.sample(pins, rng.randrange(1, len(pins) + 1)):
            some.append((pin, [(rng.choice(STORMS + ("cut", "square", "manchester")), rng.uniform(10, 300 if wide else 60)) for _ in range(rng.randrange(1, 4))]))
        if rng.random() < .4:                  # a protocol that nobody has described, broken off in the middle of a bit
            some = [("device", Rule(rng.uniform(8, 40), tuple(rng.sample(("data", "clock", "frame", "-"), 4)), 0, "clocked", bits=rng.randrange(4, 9)) if rng.random() < .5 else
                     Rule(rng.uniform(8, 40), tuple("data" if i == pins[0] else "-" for i in range(4)), 0, bits=rng.randrange(5, 9)), rng.uniform(.2, .95))]
        attacks.append(some)
        kw["error"] = rng.uniform(-.01, .01)
        longer, as_drawn = random.Random(f"longer-{seed}-{slot}"), kw["objects"]
        if r.crc or r.mode == "clocked":       # some of its objects are broken as well, and nothing of them may come out.  Two in a row cost the lead, so behind the last one there is time to find it again
            damage = rng.choice((0, .1))
            kw["objects"], n = long_enough(longer, d["rules"], slot, kw["objects"], 20 if damage else 0)
            kw.update(damage=damage, clean=n, strict=True)
        else:
            kw["objects"], _ = long_enough(longer, d["rules"], slot, kw["objects"])
        if behind is not None:
            kw["objects"] = as_drawn + [[longer.getrandbits(r.bits) for _ in as_drawn[0]] for _ in range(behind)]
    return HostileRace(d["rules"], d["talks"], attacks, seed, auto=d["auto"], bit=d["bit"])


def hostile_bridge(rng, seed, wide):
    """Two devices by the even slots, the other side by two of the odd ones, which are fast enough for them."""
    rules, talks, attacks, need = bridge_rules(), [], [], []
    for slot in rng.sample((0, 2, 4), 2):
        r = rules[slot] = replace(rules[slot], datainv=slot != 4 and rng.random() < .3)
        framed = slot != 0
        objects = [[rng.getrandbits(r.bits) for _ in range(rng.randrange(2, 7) if framed else 1)] for _ in range(20)]
        damage = rng.choice((0, .1)) if framed else 0
        objects, n = long_enough(rng, {s: r for s, r in rules.items() if s % 2 == 0}, slot, objects, 20 if damage else 0)
        talks.append((slot, dict(objects=objects, gap=(60, 90), jitter=.3, error=rng.uniform(-.01, .01), damage=damage, clean=n if damage else 0)))
        need.append(n)
        pins = [i for i, role in enumerate(r.pins) if role != "-"]
        attacks.append([(pin, [(rng.choice(STORMS + ("cut", "square", "manchester")), rng.uniform(10, 200 if wide else 60)) for _ in range(rng.randrange(1, 4))])
                        for pin in rng.sample(pins, rng.randrange(1, len(pins) + 1))])
        if rng.random() < .3:
            attacks[-1] = [("device", Rule(rng.uniform(8, 40), tuple("data" if i == pins[0] else "-" for i in range(4)), 0, bits=rng.randrange(5, 9)), rng.uniform(.2, .95))]
    return HostileBridge(rules, talks, attacks, rng.sample((1, 3, 5, 7), 2), need, seed)


def junk_rule(rng, rules):
    """Four words that no toolchain has seen."""
    kind = rng.choice(("bits", "bits", "flip", "flip", "sound", "empty"))
    if kind != "bits":                         # sound but for one bit, as after a mistake on the way
        words = rng.choice(rules).words()
        if kind == "empty":                    # nobody may use it, also if the other three words fit the signal: a clocked receiver does not need the first one
            words[0] = 0
        words[rng.randrange(4)] ^= (kind == "flip") << rng.randrange(16)
        return words
    words = [rng.getrandbits(16) for _ in range(4)]
    if rng.random() < .7:
        words[0] = rng.choice((1, 2, 0xFFFF, rng.randrange(1, 4000)))
        words[1] = words[1] & 0xFF00 | rng.choice((0, 1, 255, rng.getrandbits(8)))       # n = 0 and n > d, which rules.py refuses
    return words


def hostile_rules(rng, seed, wide):
    d = draw_race(rng)[1]
    d = in_lanes(d, 1)                         # with RACE_AUTO the UART rules belong into the lane of slot 7
    d["talks"] = d["talks"][:1]                # as long as on the random boards, for no storm is in front of it, and nothing of the first race may be left
    sound, noise = list(d["rules"].values()), []
    junk = [junk_rule(rng, sound) for _ in range(8)]
    likely = rng.choice(sound)                 # half of the runs have a device whose rule is among the wrong ones, so that the host stops a race with a leader
    if rng.random() < .5:
        junk[rng.randrange(8)] = likely.words()
    stop = rng.randrange(8000, 80_000 if wide else 25_000)
    t = 50.0
    while t < stop:                            # a device that half of the wrong rules were made from, or storms on any pins
        unit, end = rng.uniform(4, 40), t
        if rng.random() < .7:
            r = rng.choice((likely, likely, *sound))
            talk = Talk(rng, r, [[rng.getrandbits(r.bits) for _ in range(rng.randrange(1, 6))] for _ in range(80)], t)
            noise += talk.out
            end = talk.end
        else:
            for pin in rng.sample(range(4), rng.randrange(1, 5)):
                wave, length, _ = storm(rng, [(rng.choice(STORMS + ("cut", "square", "manchester")), rng.uniform(10, 100))], unit, 0.0)
                noise += [(t + at, pin, v) for at, v in wave]
                end = max(end, t + length)
        t = end + rng.uniform(1, 500)
    return HostileRules(junk, sorted(noise), stop, d["rules"], d["talks"], seed, auto=d["auto"], bit=d["bit"])


def junk_target(rng, sound):
    """Four words for the sending side.  It either has no ticks at all, or a symbol of at most 110 clocks, so that what it sends by mistake ends while the test looks."""
    words = rng.choice(sound).words() if rng.random() < .4 else [rng.getrandbits(16) for _ in range(4)]
    words[rng.randrange(1, 4)] ^= 1 << rng.randrange(16)
    kind = rng.choice(("no n", "no d", "fast", "any", "any", "any"))
    n = 0 if kind == "no n" else rng.randrange(1, 256)
    d = 0 if kind == "no d" else rng.randrange(1, n + 1) if kind == "fast" else rng.randrange(max(n, 1), 110 * max(n, 1))
    return [d, words[1] & 0xFF00 | n, *words[2:]]


def hostile_target(rng, seed, wide):
    rules, slot = bridge_rules(), rng.choice((0, 2, 4))
    last = rng.choice((1, 3, 5, 7))
    others = [s for s in range(1, 8) if s not in (slot, last)]
    wild = rng.sample(others, rng.randrange(1, 4))
    sound = list(rules.values())
    junk = {s: junk_target(rng, sound) for s in wild}
    for s in wild:
        rules.pop(s, None)
    to, t = [], 0
    if rng.random() < .5:                        # half of them begin with a sound rule
        to, t = [(last, 0)], rng.randrange(8000, 16_000)
    for s in wild:
        to, t = to + [(s, t)], t + rng.randrange(1, 9000)
    to.append((last, t))
    r = rules[slot]
    end, objects, length = t + len(wild) * 8000 + (50_000 if wide else 30_000), [], 0.0
    while length < end:
        objects.append([rng.getrandbits(r.bits) for _ in range(1 if slot == 0 else rng.randrange(1, 7))])
        length += (len(objects[-1]) * (10 if slot == 0 else 2 * r.bits) + 40) * float(r.clocks)
    return HostileTarget(junk, rules, [(slot, dict(objects=objects, gap=(60, 90), jitter=.3))], to, seed)


def hostile_stop(rng, seed, wide):
    rules, slot, to = bridge_rules(), rng.choice((0, 2, 4)), rng.choice((1, 3, 5, 7))
    r, stops, t = rules[slot], [], 0
    for _ in range(rng.randrange(2, 7 if wide else 4)):
        moment = rng.choice(list(HostileStop.MOMENTS))
        first = rng.randrange(200, 9000 if HostileStop.patience(moment) == HostileStop.SOON else 1000)
        steps = [(rng.randrange(3), rng.choice((1, 2, 3, rng.randrange(1, 400)))) for _ in range(rng.randrange(1, 3))]
        stops.append((first, moment, steps + [(0, rng.choice((1, 2, rng.randrange(1, 400))))]))
        t += first + HostileStop.patience(moment) + sum(n for _, n in stops[-1][2])
    end, objects, length = t + (60_000 if wide else 25_000), [], 0.0
    while length < end:
        objects.append([rng.getrandbits(r.bits) for _ in range(1 if slot == 0 else rng.randrange(1, 7))])
        length += (len(objects[-1]) * (10 if slot == 0 else 2 * r.bits) + 40) * float(r.clocks)
    return HostileStop(rules, [(slot, dict(objects=objects, gap=(60, 90), jitter=.3))], to, stops, seed)


# The slots from 0 on, one after the other: the number of the slot and its four words, low byte first.
QUICK = """
        .equ MASK 0x7FF
        .thread 1
        mov x, RACE_SLOT
next:   sput race, x
        sget y, rule_d
        sget z, rule_n
        sget isr, rule_line
        sget osr, rule_frame
        push x.h
        push y
        push y.h
        push z
        push z.h
        push isr
        push isr.h
        push osr
        push osr.h
        add x, x, 0x100
        and x, x, MASK
        jmp next
"""
# The same, but it waits for the host behind every word, and reads rule_d once more at the end
PATIENT = """
        .equ MASK 0x7FF
        .thread 1
        mov x, RACE_SLOT
next:   sput race, x
        push x.h
""" + "".join(f"        sget y, {word}\n        push y\n        push y.h\n" for word in ("rule_d", "rule_n", "rule_line", "rule_frame", "rule_d")) + """
        add x, x, 0x100
        and x, x, MASK
        jmp next
"""


class HostileLoad(Scenario):
    limit = 2_000_000
    believes = staticmethod(lambda words: words[0] != 0 and words[0] == words[-1 if len(words) == 5 else 0])         # when a reader takes the words for a rule: docs/HOST.md, "Replace a rule"

    def __init__(self, loads, slots, patient, deaf, seed, push_rate=1.0, pop_rate=1.0, source=None):
        """loads: [(slot, four words, so many of its bytes are sent before the host gives up, clocks until the stop, clocks until the next start)].  deaf: clocks in which the host reads nothing, now and then."""
        super().__init__([("rules.s", None)], seed, push_rate, pop_rate)
        self.words[1] = asm.assemble(source or (PATIENT if patient else QUICK), defines={"MASK": slots * 0x100 - 1}).words[1]
        self.loads, self.slots, self.size, self.deaf = deque(loads), slots, 11 if patient else 9, deaf
        self.history = [[] for _ in range(slots)]          # the rules that can be seen in each slot, in this order
        self.last, self.left, self.plan, self.listens, self.quiet = {}, deque(), None, 0, None
        self.settle, self.seen = 300, Counter()

    @staticmethod
    def bytes_of(slot, words):
        """As Rule.replacing, for words that no toolchain would make."""
        once = bytes([slot]) + b"".join(w.to_bytes(2, "little") for w in words)
        return once[:1] + bytes(2) + once[3:] + once

    def wires(self, uo, uio, oe):
        return 0xFF, 0xFF

    def next_load(self):
        slot, words, sent, wait, rest = self.loads.popleft()
        data = self.bytes_of(slot, words)
        sent = min(sent, len(data))
        self.left, self.now = deque(data[:sent]), (slot, words, len(data))
        self.sent, self.plan = 0, [wait, rest] if sent < len(data) else None
        self.last[slot] = words if sent == len(data) else None

    def host(self, e):
        if not self.left and self.plan is None and self.loads:
            self.next_load()
        if self.left and not e.tx[0].full and self.rng.random() < self.push_rate:
            self.sent += 1
            slot, words, size = self.now
            if self.sent == size - 6:                      # the second time that rule_d is there: from now on it can be seen
                self.history[slot].append(words)
            return {"thr": 0, "push": self.left.popleft()}
        if not self.left and self.plan and e.tx[0].empty:  # it gives up: thread 0 is stopped, and starts again with the next load
            if self.plan[0] == 0:
                self.plan[0] = -1
                self.seen["stops"] += 1
                return {"run": 2}
            if self.plan[0] > 0:
                self.plan[0] -= 1
            elif self.plan[1]:
                self.plan[1] -= 1
            else:
                self.plan = None
                return {"run": 3}
        if self.listens == 0 and self.rng.random() < .002:
            self.listens = self.rng.randrange(1, self.deaf)
        if self.listens:
            self.listens -= 1
        elif not e.rx[1].empty and self.rng.random() < self.pop_rate:
            self.from_chip[1].append(e.rx[1].q[0])
            return {"thr": 1, "pop": True}
        return {}

    def done(self):
        if self.loads or self.left or self.plan is not None:
            return False
        if self.quiet is None:                             # rules.s has all of it in 300 clocks, and what the reader has in its hands then is old
            self.settle -= 1
            if not self.settle:
                self.quiet = len(self.from_chip[1]) + 2 * self.size
            return False
        return len(self.from_chip[1]) >= self.quiet + (self.slots + 1) * self.size

    def check(self, e):
        got = self.from_chip[1]
        reads = [(got[i], [got[i + k] | got[i + k + 1] << 8 for k in range(1, self.size, 2)]) for i in range(0, len(got) - self.size + 1, self.size)]
        assert [slot for slot, _ in reads] == [i % self.slots for i in range(len(reads))], "the reader has lost its place"
        newest, final = [0] * self.slots, {}
        for n, (slot, words) in enumerate(reads):
            whole = any(words[:4] == h for h in self.history[slot])
            if not self.believes(words):
                self.seen["empty" if words[0] == 0 else "refused"] += 1
                self.seen["torn and refused"] += words[0] != 0 and not whole
                final[slot] = None
                continue
            assert whole, f"read {n}, slot {slot}: {words[:4]} was never sent"
            k = max(i for i, h in enumerate(self.history[slot]) if words[:4] == h)
            assert k >= newest[slot], f"read {n}, slot {slot}: an old rule behind a new one"
            self.seen["another rule"] += k > newest[slot]
            self.seen["rules"] += 1
            newest[slot], final[slot] = k, words[:4]
        for slot, words in self.last.items():
            assert words is None or final[slot] == words, f"slot {slot}: {final[slot]} at the end, and the last load was {words}"


# A writer for thread 1 beside rules.s in thread 0: docs/HOST.md, "Replace a rule".  Nine bytes from the host, as for rules.s.  A word that has lost against thread 0 is not there when it is read back, and is written again
CHECKED = """
        .thread 1
slot:   pull x
        shl x, x, 8
        or x, x, RACE_SLOT
        sput race, x
""" + "".join(f"        pull {r}\n        pull x.h\n        or {r}, {r}, x\n" for r in ("y", "z", "isr", "osr")) + """
empty:  sput rule_d, 0
        sget x, rule_d
        bne x, 0, empty
""" + "".join(f"{w}_:   sput {w}, {r}\n        sget x, {w}\n        xor x, x, {r}\n        bne x, 0, {w}_\n" for w, r in (("rule_n", "z"), ("rule_line", "isr"), ("rule_frame", "osr"), ("rule_d", "y"))) + "        jmp slot\n"


class HostileWriters(Scenario):
    limit = 200_000
    source = CHECKED

    def __init__(self, loads, seed, push_rate=1.0):
        """loads: for each thread [(slot, four words)], and no slot is in both lists."""
        super().__init__([("rules.s", None)], seed, push_rate)
        self.words[1] = asm.assemble(self.source).words[1]
        self.ends = [deque(), deque()]                     # [(bytes that are still to be sent when the rule can be seen, slot, words)]
        self.final, self.settle, self.seen = {}, 400, Counter()
        self.history, self.at = {s: [] for some in loads for s, _ in some}, Counter()
        for t, some in enumerate(loads):
            for slot, words in some:
                data = HostileLoad.bytes_of(slot, words)
                self.to_chip[t].extend(data[9:] if t else data)
                self.final[slot] = words
            left = len(self.to_chip[t])
            for slot, words in some:
                left -= 9 if t else 18
                self.ends[t].append((left if t else left + 6, slot, words))          # rules.s has written words 1 to 3 already when rule_d comes for the second time

    def wires(self, uo, uio, oe):
        return 0xFF, 0xFF

    def writes(self, e, t):
        w = self.words[t][e.th[t].pc] if e.run[t] and e.th[t].pc < len(self.words[t]) else 0
        return w >> 27 == 0b11001 and (w >> 25 & 1) << 4 | w >> 16 & 15 in range(16, 20)      # sput rule_d to rule_frame

    def host(self, e):
        for slot, known in self.history.items():           # in every clock, so wherever the writing could stop
            now = e.rules.slots[slot]
            if now[0]:
                assert list(now) in known[max(self.at[slot] - 1, 0):], f"slot {slot} has half a rule, or an old one again: {now}"
                self.at[slot] = known.index(list(now)) + 1
        self.seen["both write"] += self.writes(e, 0) and self.writes(e, 1)
        h = super().host(e)
        for t in range(2):
            while self.ends[t] and len(self.to_chip[t]) <= self.ends[t][0][0]:
                _, slot, words = self.ends[t].popleft()
                self.history[slot].append(words)
                self.seen["rules"] += 1
        return h

    def done(self):
        if any(self.to_chip):
            return False
        self.settle -= 1
        return self.settle <= 0

    def check(self, e):
        for slot, words in self.final.items():
            assert list(e.rules.slots[slot]) == words, f"slot {slot}: {e.rules.slots[slot]}, and the last load was {words}"


def hostile_writers(rng, seed, wide):
    slots = rng.sample(range(8), 8)
    split, rates = rng.randrange(1, 8), rng.sample(range(1, 1 << 16), 600)
    loads = [[(rng.choice(some), [rates.pop()] + [rng.choice((0, 0xFFFF, rng.getrandbits(16), rng.getrandbits(16))) for _ in range(3)]) for _ in range(n)]
             for some, n in ((slots[:split], rng.randrange(60, 200 if wide else 90)), (slots[split:], rng.randrange(120, 300 if wide else 180)))]
    return HostileWriters(loads, seed, rng.choice((1.0, 1.0, .6)))


# docs/FIRMWARE.md, "How fast uo6 has to be".  Bytes of an object: bits of uo6 from one byte to the next
ENOUGH = {8: 26, 9: 29, 10: 34, 11: 41, 12: 57, 13: 103}


class HostileBurst(Race):
    """One device whose slot leads all the time.  lead: objects with pauses, in which the slot is found.  bursts: [(objects as fast as the device can, objects with the bytes `apart` bits of uo6 from each other)].  A clocked link gets a slower clock for that, and a UART pauses, because its
    receiver goes by the rate in its rule.  What is owed is in docs/ISA.md, section 7, and is proven for the unit alone: formal/settle_props.sv and told_props.sv.  Here the receiver is race.s, and the reader a parser behind uo6."""
    SLACK = 8                                  # clocks: the receiver looks at its pins every few clocks only, so its bytes do not come exactly as far apart as those on the line

    def __init__(self, rules, slot, lead, bursts, apart, bit, seed=0):
        super().__init__(rules, [(slot, dict(objects=lead, gap=(10, 12), pause=0))], seed, auto=0, bit=bit)
        rule, far = rules[slot], apart * bit + self.SLACK
        events, self.calm, t = list(self.events), [], self.end
        self.found = t                         # until here the slot has to lead
        for fast, slow in bursts:
            if rule.mode == "clocked":         # the clock gets slower behind any byte of the last fast object, and then it stays so
                talk = Talk(self.rng, rule, fast + slow, t)
                byte = 2 * rule.bits * talk.unit
                inside = self.rng.randrange(len(fast[-1]) + 1)
                turn, slower = talk.starts[len(fast) - 1] + 2 * talk.unit + inside * byte, max(far / byte, 1.0)
                whole = (turn if inside < len(fast[-1]) else talk.starts[len(fast)] + 2 * talk.unit) + byte        # the first byte of the slow ones
                events += [(max(at, turn + (at - turn) * slower), p, v) for at, p, v in talk.out]
                first, t = turn + (whole - turn) * slower, turn + (talk.end - turn) * slower
            else:
                talk = Talk(self.rng, rule, fast, t)
                talks = [Talk(self.rng, rule, [o], talk.end + n * max(far, 22.0 * talk.unit)) for n, o in enumerate(slow)]      # each begins with 12 bits of rest
                events += talk.out + [e for one in talks for e in one.out]
                first, t = talks[0].end, talks[-1].end
            self.calm.append((first + 20, t))  # from here on a byte of the slow ones is in the ring
        self.events, self.end, self.slot = deque(sorted(events, key=lambda x: x[0])), t, slot
        self.sent, self.told = bytes(b for some in (lead, *(x for burst in bursts for x in burst)) for o in some for b in o), []

    def check(self, e):
        frames = self.frames()                 # whole, each with a reason and in its place
        HostileRace.times(self, frames)
        begin = self.line.index(1)
        starts, at, fixed = uart_decode(self.line[begin:], self.BIT)[1], 0, []
        for f in frames:                       # when its SLOT began: then its contents were fixed
            fixed.append(begin + starts[at + 3])
            at += len(f.to_bytes())
        win = max((i for i, f in enumerate(frames) if f.won), default=None)
        assert win is not None and frames[win].slot == self.slot and fixed[win] < self.found, f"slot {self.slot} does not lead from the first burst to the end"
        frames, fixed = frames[win:], fixed[win:]
        assert not any(f.lost_lead or f.errors for f in frames), "a sound device was called bad, or lost the lead"
        # Frames without bit 3 that follow each other have no hole, neither in them nor between them.  The others have bytes of the device as well, in the order in which it has sent them
        at, pieces = 0, []
        for f in frames[self.rules[self.slot].mode == "single":]:      # a UART receiver that begins in the middle of a byte can take others for good until it meets a pause: they are in the first frame
            if f.lost or not pieces or pieces[-1][0]:
                pieces.append([f.lost, b""])
            pieces[-1][1] += f.payload
        for lost, data in pieces:
            for part in [data[i:i + 1] for i in range(len(data))] if lost else [data]:
                found = self.sent.find(part, at)
                assert found >= 0, f"a hole that no frame admits, or a byte that nobody has sent: {part.hex()}"
                at = found + len(part)
        for begins, ends in self.calm:
            behind = [f for f, t in zip(frames, fixed) if begins < t < ends]
            assert len(behind) > 4, f"only {len(behind)} frames behind a burst"
            self.told.append(max((n for n, f in enumerate(behind, 1) if f.lost), default=0))
            assert self.told[-1] <= 3, f"frame {self.told[-1]} behind a burst says that bytes were lost"
        assert not pieces[-1][0] and self.sent.endswith(pieces[-1][1]), "the end is missing"


def hostile_burst(rng, seed, wide):
    """The slot of the device, and up to two others that do not fit it."""
    pins = rng.sample(range(4), 3)

    def at(*roles):
        return tuple(roles[pins.index(p)] if p in pins[:len(roles)] else "-" for p in range(4))
    clocked = rng.random() < .7
    size = rng.choice((rng.randrange(1, 9), rng.randrange(1, 9), 8, 9, 10, *((11, 12, 13) if wide else ()))) if clocked else 1
    rule = Rule(rng.uniform(8, 11), at("clock", "data", "frame"), 1, "clocked", msb=rng.random() < .5, clkinv=rng.random() < .3) if clocked else Rule(rng.uniform(16, 22), at("data"), 1)
    others = [Rule(rng.uniform(8, 20), at("data"), 2, code="manchester", sync=0xD5, crc="crc16+ones+inv"), Rule(rng.uniform(8, 20), at("frame", "data", "clock"), 3, "clocked")]
    slots = rng.sample(range(7), 3)
    rules = dict(zip(slots, [rule, *others[:rng.randrange(3)]]))
    apart, bit = ENOUGH[max(size, 8)], rng.randrange(12, 25)

    def some(n):
        """Objects with at least n bytes."""
        out = []
        while sum(map(len, out)) < n:
            out.append([rng.getrandbits(8) for _ in range(size if rng.random() < .5 else rng.randrange(1, size + 1))])
        return out
    lead, _ = long_enough(rng, rules, slots[0], some(10))
    bursts = [(some(rng.randrange(30, 120)), some(max(2500 // apart, 7 * size))) for _ in range(rng.randrange(1, 4) if wide else 1)]
    return HostileBurst(rules, slots[0], lead, bursts, apart, bit, seed)


def hostile_load(rng, seed, wide):
    slots, patient, loads, used = rng.choice((2, 2, 4, 8)), rng.random() < .5, [], set()
    before = {}
    for _ in range(rng.randrange(60, 200 if wide else 90)):
        slot = rng.randrange(slots)
        while (rate := rng.randrange(1, 1 << 16)) in used:
            pass
        used.add(rate)                                     # a patient reader needs rules that differ in rule_d: docs/HOST.md
        if slot in before and not patient and rng.random() < .5:
            rate = before[slot][0]
        words = before[slot] = [rate] + [rng.getrandbits(16) for _ in range(3)]
        gives_up = rng.random() < .3
        loads.append((slot, words, rng.randrange(1, 18) if gives_up else 18, rng.choice((0, 1, 2, rng.randrange(40))), rng.choice((0, 1, rng.randrange(60)))))
    return HostileLoad(loads, slots, patient, rng.choice((2, 50, 400)), seed, rng.choice((1.0, .5, .05)), rng.choice((1.0, .5, .1)))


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
    # 1,500 clocks are two bytes of a DO frame, 12,000 are twenty
    plan = [(one(i), rng.randrange(1, rng.choice((1500, 1500, 12_000))) if rng.random() < .6 and i < n - 1 else None) for i in range(n)]      # the last one is always checked
    return HotShift(round(log_uniform(rng, 200_000, 2_000_000)), plan, seed)


KINDS = {f.__name__: f for f in (unknown_baud, noisy_edges, line_storm, hostile_learner, hot_shift, malformed_do, hostile_race, stalled_host, hostile_bridge, hostile_rules, hostile_target, hostile_stop, hostile_load, hostile_writers, hostile_burst)}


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
        return kind, s.c if s else 0, f"{kind} {seed}: {type(e).__name__} {str(e)[:500]}", 0
    return kind, s.c, None, len(getattr(s, "strange", ()))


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


def pause(job):
    """The error of the learned bit, or None if it did not settle within the blocks."""
    bit, gap, seed = job
    s = HostileLearner(bit, [("break", 60)], seed, dense=0, gaps=(gap, gap))
    try:
        e = run_on_model(s)
    except AssertionError as failure:
        if "not found" not in str(failure):
            raise
        return None
    return e.th[1].pll_d / e.th[1].pll_n / bit - 1


def pause_table(n=6):
    bits, gaps = (12.5, 30, 30.4, 52.08), (0, .1, .25, .4, .45, .5, .55, .75, 1)
    print(f"pause, bits   error of the learned bit, clocks per bit {bits}   not settled")
    with ProcessPoolExecutor(int(os.environ.get("JOBS", max(os.cpu_count() // 2, 1)))) as pool:
        results = list(pool.map(pause, [(bit, gap, seed) for gap in gaps for bit in bits for seed in range(n)]))
    for i, gap in enumerate(gaps):
        some = results[i * len(bits) * n:(i + 1) * len(bits) * n]
        known = [100 * x for x in some if x is not None] or [math.nan]
        print(f"{gap:11.2f}   {min(known):+.1f} to {max(known):+.1f} %   {some.count(None)} of {len(some)}")


def main(n=200, first=0):
    count, clocks, bad, strange = Counter(), Counter(), 0, 0
    with ProcessPoolExecutor(int(os.environ.get("JOBS", max(os.cpu_count() // 2, 1)))) as pool:
        for kind, c, failure, odd in pool.map(play, [(k, s) for s in range(first, first + n) for k in KINDS], chunksize=4):
            count[kind] += 1
            clocks[kind] += c
            strange += odd
            if failure:
                bad += 1
                print(f"FAILED {failure}", flush=True)
    for kind in KINDS:
        print(f"{count[kind]:6d} {kind}, {clocks[kind]} clocks")
    allowed = 2 + n // 25                      # without the CRC it would be every fifth run or more: tests/test_adversarial.py
    print(f"{strange} mutilated frames called good by the CRC, at most {allowed} are allowed")
    bad += strange > allowed
    print(f"{n * len(KINDS) - bad} of {n * len(KINDS)} passed")
    return 1 if bad else 0


if __name__ == "__main__":
    if sys.argv[1:2] == ["damage"]:
        sys.exit(damage_table(*map(int, sys.argv[2:3])))
    if sys.argv[1:2] == ["pauses"]:
        sys.exit(pause_table(*map(int, sys.argv[2:3])))
    sys.exit(main(*map(int, sys.argv[1:3])))
