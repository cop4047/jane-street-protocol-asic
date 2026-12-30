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
    stalled_host    good frames, but the host stops reading for a while.  What was damaged by that must not be called good, and then all is well again

tb/test_adversarial.py plays them on the RTL, with the model in lockstep; tests/test_adversarial.py and this file on the model alone:

    python3 adversary.py [scenarios of each kind] [first seed]
    python3 adversary.py pauses [runs of each kind]        what the learner makes of a clean line with the same pause behind every byte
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
        return 0xFE | self.rx, 0xFF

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


KINDS = {f.__name__: f for f in (unknown_baud, noisy_edges, line_storm, hostile_learner, hot_shift, malformed_do, stalled_host)}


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
