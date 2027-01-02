"""What is around the chip when it runs the programs of examples/: a host at the FIFOs and devices on the pins.

A Scenario is a program, a host and some devices.  run_on_model() plays it with model/emu_model.py alone (tests/test_examples.py),
tb/test_protocols.py with the RTL and the model in lockstep.  The devices are written from the protocols, not from the programs, and they
check the timing of the bus: a program that is wrong in the same way on the model and on the RTL fails here.

Time is counted in core clocks from the start of the threads.  During clock n the devices see the outputs of clock n; the chip samples their
levels at the end of it.
"""
import os
import random
import sys
import zlib
from collections import deque

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ("toolchain", "model"):
    sys.path.insert(0, os.path.join(ROOT, _d))

import asm  # noqa: E402
from do_parser import Parser  # noqa: E402
from emu_model import N_THREADS, Emu  # noqa: E402
from rules import Rule  # noqa: E402

CLK = 60_000_000
ILLEGAL = 0xFFFFFFFF                       # fills the rest of a bank, so that leaving the program shows up


def words_of(name, defines=None):
    with open(os.path.join(ROOT, "examples", name), encoding="utf-8") as f:
        return asm.assemble(f.read(), defines=defines).words


def advance(e, ui, uio, h):
    """One clock edge of the model with these pins and host inputs.  The FIFOs decide with their state before the edge."""
    t = h.get("thr", 0)
    push = h.get("push") is not None and not e.tx[t].full
    pop = h.get("pop") and not e.rx[t].empty
    write = h.get("prog") and not e.run[t]     # the store of a running thread is busy with reading
    e.step(ui, uio)
    if push:
        e.tx[t].q.append(h["push"])
    if pop:
        e.rx[t].q.popleft()
    if write:
        e.imem[t][h["prog"][0]] = h["prog"][1]
    if h.get("run") is not None:
        for i in range(N_THREADS):
            if (h["run"] >> i & 1) != e.run[i]:
                (e.stop if e.run[i] else e.start)(i)


class Scenario:
    limit = 60_000                         # clocks
    tail = 60                              # clocks to go on for after everything has happened
    idle = (0xFF, 0xFF)                    # ui and uio before the start
    leftover = 0                           # uio pins that the program before has left driving low
    leftover_flags = 0                     # and shared flags that it has left set
    threads = range(N_THREADS)              # whose FIFOs this host serves
    before_clocks = 2
    unread = False                         # the chip still has bytes for it

    def __init__(self, programs, seed=0, push_rate=1.0, pop_rate=1.0):
        """programs: [(file, defines)].  The rates are the probability per clock that the host does what it could do."""
        self.rng = random.Random(f"{type(self).__name__}-{seed}")
        self.words = [[] for _ in range(N_THREADS)]
        for name, defines in programs:
            for t, w in enumerate(words_of(name, defines)):
                if w:
                    assert not self.words[t], "two programs for one thread"
                    self.words[t] = w
        self.push_rate, self.pop_rate = push_rate, pop_rate
        self.to_chip = [deque() for _ in range(N_THREADS)]
        self.from_chip = [[] for _ in range(N_THREADS)]
        self.c = 0

    run = property(lambda s: sum(bool(w) << t for t, w in enumerate(s.words)))

    def start_up(self):
        """The host inputs of the clocks in which before() runs."""
        return [{"run": 1}, *[{}] * self.before_clocks, {"run": 0}]

    def before(self):
        """A program for thread 0 that runs before the one under test."""
        return asm.assemble(f"mov uio, {self.leftover << 8}\n .word {0xB0000020 | self.leftover_flags << 8}").words[0]      # halt | setf

    def host(self, e):
        """At most one byte per clock, like the host link."""
        can = [(t, True) for t in self.threads if self.to_chip[t] and not e.tx[t].full and self.rng.random() < self.push_rate]
        can += [(t, False) for t in self.threads if not e.rx[t].empty and self.rng.random() < self.pop_rate]
        if not can:
            return {}
        t, push = self.rng.choice(can)
        if push:
            return {"thr": t, "push": self.to_chip[t].popleft()}
        self.from_chip[t].append(e.rx[t].q[0])
        return {"thr": t, "pop": True}

    def observe(self, e):
        """What the host can read and the devices want to know."""
        self.flags = e.flags
        self.unread = any(e.rx[t].q for t in self.threads)

    def clock(self, e):
        """The inputs of the chip for this clock: ui, uio, host."""
        self.observe(e)
        ui, uio = self.wires(e.uo_out, e.uio_out, e.uio_oe)
        h = self.host(e)
        self.c += 1
        return ui & 0xFF, uio & 0xFF, h

    def finish(self, e):
        assert not any(th.halted for th in e.th), [vars(th) for th in e.th]
        self.check(e)

    # for the subclasses
    def wires(self, uo, uio, oe):
        raise NotImplementedError

    def finished(self):
        raise NotImplementedError

    def done(self):
        return self.finished() and not self.unread

    def check(self, e):
        raise NotImplementedError


def run_on_model(s, words=None):
    e = Emu()
    e.load(0, s.before())
    for h in s.start_up():
        advance(e, *s.idle, h)
    assert (e.uio_oe, e.flags) == (s.leftover, s.leftover_flags)
    for t, w in enumerate(words or s.words):
        e.load(t, w + [ILLEGAL] * (e.depth - len(w)))
    for _ in range(4):
        advance(e, *s.idle, {})
    advance(e, *s.idle, {"run": s.run})
    left = s.tail
    while left:
        assert s.c < s.limit, f"not finished after {s.c} clocks: pc {[th.pc for th in e.th]}, host got {s.from_chip}"
        advance(e, *s.clock(e))
        left -= s.done()
    s.finish(e)
    return e


# ================================================================== UART
def uart_wave(frames, bit, start):
    """[(time, level)].  A frame is (byte, stop bit level, idle bits after it), or ('glitch', length in bits, idle bits after it)."""
    ev, t = [], start
    for what, arg, gap in frames:
        if what == "glitch":
            ev += [(t, 0), (t + arg * bit, 1)]
            t += arg * bit
        else:
            for v in [0] + [what >> i & 1 for i in range(8)] + [arg]:
                ev.append((t, v))
                t += bit
            ev.append((t, 1))
        t += gap * bit
    return ev, t


def uart_decode(line, bit, drift=0.0):
    """Bytes and start times of a recorded line.  Every edge has to be within one clock of its place, counted from the start bit, and a little more
    if the rate may be off by `drift`."""
    got, starts, t = [], [], 0
    changes = [i for i in range(1, len(line)) if line[i] != line[i - 1]]
    while 0 in line[t:]:
        t = line.index(0, t)
        if t + 10 * bit > len(line):
            break
        for c in changes:
            if t <= c < t + 9.5 * bit:
                k = round((c - t) / bit)
                assert abs(c - t - k * bit) <= 1 + drift * k * bit, f"edge {c - t} clocks after the start bit, bit time {bit}"
        s = [line[int(t + (i + .5) * bit)] for i in range(10)]
        assert s[9] == 1, "stop bit"
        got.append(sum(b << i for i, b in enumerate(s[1:9])))
        starts.append(t)
        t = int(t + 9.5 * bit)
    return got, starts


class Uart(Scenario):
    """Both directions at the same time, with unrelated data.  `error`: how much faster the bits of the other side are.
    every: the host sends one byte each so many clocks."""

    def __init__(self, rate, error=0.0, n=8, seed=0, bad_frames=False, overflow=False, pins=(0, 0), every=0, **kw):
        super().__init__([("uart.s", {"RATE": rate, "TX": f"uo{pins[0]}", "RX": f"ui{pins[1]}"})], seed, **kw)
        self.pins, self.every = pins, every
        rng, self.bit = self.rng, CLK / rate
        self.sent = [0x00, 0xFF, 0x55, 0x80, 0x01][:n] + [rng.getrandbits(8) for _ in range(n - 5)]
        self.to_chip[0].extend(self.sent)
        frames, self.expected = [], []
        for i in range(n):
            if bad_frames and rng.random() < .5:           # nothing of this may arrive
                frames.append(rng.choice([("glitch", rng.uniform(.1, .4), 1.5), (rng.getrandbits(8), 0, 1.5)]))
            b = rng.choice((0x00, 0xFF, rng.getrandbits(8)))
            frames.append((b, 1, rng.choice((0, 0, rng.random() * 3))))
            self.expected.append(b)
        self.overflow = overflow               # the host does not listen before the end
        self.wave, self.end = uart_wave(frames, self.bit / (1 + error), 3 * self.bit + rng.random())
        self.wave = deque(self.wave)
        self.rx, self.line, self.t_low = 1, [], 0

    def wires(self, uo, uio, oe):
        uo = uo >> self.pins[0] & 1
        self.line.append(uo)
        if not uo:
            self.t_low = self.c
        while self.wave and self.wave[0][0] < self.c + 1:
            self.rx = self.wave.popleft()[1]
        return self.rx << self.pins[1], 0xFF

    def host(self, e):
        self.pop_rate = 0.0 if self.overflow and self.c < self.end + self.bit else self.pop_rate or 1.0
        rate = self.push_rate
        if self.c < self.every * (len(self.sent) - len(self.to_chip[0])):
            self.push_rate = 0.0
        try:
            return super().host(e)
        finally:
            self.push_rate = rate

    def finished(self):
        return self.c > max(self.end + self.bit, self.t_low + 12 * self.bit) and not self.to_chip[0]

    def check(self, e):
        assert self.line.index(1) <= 2, "TX has to go high at once"
        line = self.line[self.line.index(1):]
        got, starts = uart_decode(line, self.bit)
        assert got == self.sent, (got, self.sent)
        assert starts[0] >= int(2 * self.bit), "a stop bit and a whole bit of idle line before the first start bit"
        grid = round(self.bit * 256) / 256       # the period that the timer has: over many bits the difference adds up
        assert all(abs(t - starts[0] - grid * round((t - starts[0]) / grid)) < 1 for t in starts), "start bits are a whole number of bits apart"
        if self.push_rate == 1 and not self.every:
            for i, t in enumerate(starts):
                assert abs(t - starts[0] - 10 * i * grid) < 1, "bytes must follow each other without a gap"
        want = self.expected[:8] if self.overflow else self.expected
        assert self.from_chip[1] == want, (self.from_chip[1], want)
        assert e.th[1].rxovf == (len(want) < len(self.expected))


class AutoUart(Scenario):
    """examples/auto_uart.s: the other side sends with one rate after the other and never says which.  Every part has bytes to learn from, a pause, a
    glitch, and bytes that have to arrive; then the chip sends, and its bits have to last as long as those of the other side.
    junk: at first there is a Manchester signal on the line.  deaf: the host does not listen until the FIFO has overflowed."""
    limit = 400_000
    LISTEN = 10                                # bytes at the end of a part

    def __init__(self, bits, seed=0, n=75, dense=False, junk=False, deaf=False, **kw):
        super().__init__([("auto_uart.s", {})], seed, **kw)
        rng, t = self.rng, 40.0
        self.parts, wave, level = [], [], 1
        for _ in range(500 * junk):            # half bits of 14 clocks
            level ^= 1
            wave.append((t, level))
            t += 14 * rng.choice((1, 2)) if level else 14
        self.junk = t if junk else 0
        wave.append((t, 1))
        for before, bit in zip((0,) + bits, bits):         # it may take 20 bytes of the old rate until a stop bit is wrong
            t += 12 * bit
            learn = [(rng.getrandbits(8), 1, 0 if dense else rng.choice((0, 0, rng.random() * 3))) for _ in range(n + int(20 * before / bit))]
            if junk and not before:            # what it learns from both signals is wrong, which it can notice only after a pause
                learn += [(0x5A, 1, 14)] + learn
            if deaf:                           # it receives after the first pause, and the FIFO has room for eight
                learn += [(0x5A, 1, 14)] + [(rng.getrandbits(8), 1, 0) for _ in range(12)]
            keep = [rng.getrandbits(8) for _ in range(self.LISTEN)]
            ev, t = uart_wave(learn, bit, t)
            wave += ev
            pause = t
            ev, t = uart_wave([("glitch", .3, 1.5)] + [(b, 1, rng.choice((0, 1.3))) for b in keep], bit, t + 14 * bit)
            wave += ev
            answer = [rng.getrandbits(8) for _ in range(4)]
            self.parts.append({"bit": bit, "keep": keep, "say": t + 2 * bit, "answer": answer, "end": t + 60 * bit, "pause": pause})
            t += 60 * bit
        self.wave, self.end, self.rx, self.line, self.deaf = deque(wave), t, 1, [], deaf

    def wires(self, uo, uio, oe):
        self.line.append(uo & 1)
        assert self.c >= self.junk or not self.flags & 2, "a Manchester signal is no UART"
        while self.wave and self.wave[0][0] < self.c + 1:
            self.rx = self.wave.popleft()[1]
        for p in self.parts:
            if self.c >= p["say"] and "got" not in p:
                p["got"], p["flags"] = list(self.from_chip[1]), self.flags
                self.to_chip[0].extend(p["answer"])
        return self.rx, 0xFF

    def host(self, e):
        self.pop_rate = 0.0 if self.deaf and self.c < self.parts[0]["pause"] else 1.0
        return super().host(e)

    def finished(self):
        return self.c > self.end

    def check(self, e):
        for p in self.parts:
            assert p["flags"] & 2, "the rate is not known"
            assert p["got"][-self.LISTEN:] == p["keep"], (p["got"], p["keep"])
            a, b = int(p["say"]), int(p["end"])
            got, starts = uart_decode(self.line[a:b], p["bit"], .012)      # pauses of any length between the bytes make the measured rate up to 1 % wrong
            assert got == p["answer"], (got, p["answer"])
            assert starts[0] < 6 * p["bit"] and starts[-1] - starts[0] < 30.5 * p["bit"], "the chip has to answer at once and without gaps"
        assert e.th[1].rxovf == self.deaf, "did the FIFO overflow?"


class AutoUartRaces(Scenario):
    """examples/auto_uart.s when things happen in the same few clocks.  In every round the other side sends until its rate is known.  It begins its next byte
    just when the chip has seen enough of a quiet line, a clock earlier or later: that byte may be lost, but nothing wrong may arrive.  At the end of
    the round a stop bit is missing, the chip starts to learn again, and just then the host has a byte to send."""
    limit = 200_000

    def __init__(self, seed=0, rounds=9, bits=(20, 27.3)):
        super().__init__([("auto_uart.s", {})], seed)
        with open(os.path.join(ROOT, "examples", "auto_uart.s"), encoding="utf-8") as f:
            self.at = asm.assemble(f.read()).labels[1]
        self.rounds, self.bits = rounds, bits
        self.to_chip[0].append(0x69)           # nothing can be sent yet: the byte has to wait for the first rate
        self.n, self.step, self.todo, self.t = 0, "train", deque(), 40.0
        self.level, self.line, self.sent, self.seen, self.push_at = 1, [], [], 0, None

    bit = property(lambda s: s.bits[s.n % 2])

    def send(self, b, stop=1, idle=0):
        for v in [0] + [b >> i & 1 for i in range(8)] + [stop]:
            self.todo.append((v, self.bit))
        self.todo.append((1, idle * self.bit))

    def observe(self, e):
        super().observe(e)
        self.pc, self.x, self.busy = e.th[1].pc, e.th[1].x, e.learner.state != 0
        if self.step == "wait" and self.pc == self.at["quiet"] + 1 + (self.n % 3 > 0) and self.x == 1 and self.level == 1:
            self.fall = self.c + (self.n % 3 == 2)             # seen by the chip two clocks later
            self.step = "race"
        if self.step == "break" and self.pc == self.at["check"] and len(self.todo) < 2:
            self.push_at = self.c + self.n * 4 // self.rounds  # the byte for the host's FIFO: visible one clock later
            self.step = "relearn"

    def wires(self, uo, uio, oe):
        self.line.append(uo & 1)
        if self.step == "race" and self.c == self.fall:
            self.t = self.c
            self.send(0x55, idle=14)
            self.keep = [self.rng.getrandbits(8) for _ in range(3)]
            for b in self.keep:
                self.send(b)
            self.todo.append((1, 3 * self.bit))
            self.step = "keep"
        while self.t < self.c + 1:
            if not self.todo:
                self.next()
                if not self.todo:
                    self.t, self.level = self.c + 1, 1
                    break
            self.level, length = self.todo.popleft()
            self.t += length
        return self.level, 0xFF

    def next(self):
        """The other side has nothing more to send: what comes now?"""
        if self.step == "train":
            if self.flags & 2 and not self.busy and self.n == self.seen:
                self.step, self.seen = "wait", self.n + 1
                self.from_chip[1].clear()
            else:
                self.send(self.rng.getrandbits(8))
        elif self.step == "keep":
            got = self.from_chip[1]
            assert got in (self.keep, [0x55] + self.keep), (self.n, got, self.keep)
            assert self.flags & 2, "it has begun to learn again without a reason"
            if self.n + 1 == self.rounds:
                self.to_chip[0].append(0xA6)
                self.end, self.step = self.c + 25 * self.bit, "end"
            else:
                self.send(0x00, stop=0)
                self.step = "break"
        elif self.step == "relearn" and not self.flags & 2:
            self.n += 1
            self.step = "train"

    def host(self, e):
        if self.push_at is not None and self.c >= self.push_at:
            self.push_at = None
            self.sent.append(self.c)
            return {"thr": 0, "push": 0x3C}
        return super().host(e)

    def finished(self):
        return self.step == "end" and self.c > self.end

    def check(self, e):
        assert e.tx[0].empty, "the sender has stopped"
        got, _ = uart_decode(self.line[int(self.end - 25 * self.bit):], self.bit, .012)
        assert got == [0xA6], got


class Learn(Scenario):
    """examples/learn.s and one of the signals of signals.py."""
    limit = 2_000_000

    def __init__(self, kind, unit, seed=0, jitter=.3, stop_at=None, twice=False, **kw):
        from signals import Board
        super().__init__([("learn.s", {})], seed, **kw)
        self.board = Board(kind, unit, seed, jitter)
        self.wave, self.stop_at, self.twice, self.pop_at = self.board.waveform(), stop_at, twice, None
        self.pop_rate = 0.0 if twice else self.pop_rate
        self.to_chip[0].append(1 + 16 * self.rng.choice((0, 15, sum(1 << p for p in self.board.pins))))

    def wires(self, uo, uio, oe):
        if self.c == self.stop_at:
            self.to_chip[0].append(2)
        return self.wave[self.c % len(self.wave)] | self.rng.getrandbits(4) << 4, self.rng.getrandbits(8)

    def host(self, e):
        """If there are two orders, the second one comes when the first answer has filled the FIFO, and nobody listens before the second one is ready."""
        if self.twice and e.rx[0].full and self.pop_at is None:
            self.to_chip[0].append(1)
            self.pop_at = self.c + 20
        if self.pop_at and self.c > self.pop_at and e.learner.done:
            self.pop_rate = .05
        return super().host(e)

    def finished(self):
        return len(self.from_chip[0]) == 8 * (1 + self.twice)

    def check(self, e):
        assert not e.oe | e.out, "it only listens"
        for i in range(0, len(self.from_chip[0]), 8):
            lo, hi, roles, p_lo, p_hi, n, d_lo, d_hi = self.from_chip[0][i:i + 8]
            bad = self.board.problems(lo | hi << 8, roles, p_lo | p_hi << 8, n, d_lo | d_hi << 8)
            assert not bad, (self.board.kind, self.board.unit, bad)


# ================================================================== SPI
class SpiTargetDevice:
    """A target at the pins of examples/spi_controller.s.  MISO is wrong until `delay` clocks after the edge that changes it."""

    def __init__(self, mode, half, delay, answer):
        self.cpol, self.cpha, self.half, self.delay = mode >> 1, mode & 1, half, delay
        self.answer = answer                   # function: next byte to send
        self.frames, self.bits, self.out = [], [], []
        self.cs, self.sck, self.mosi = 1, self.cpol, 0
        self.miso, self.valid_at = 1, 0
        self.t_edge = self.t_mosi = self.t_sample = self.t_cs = -10 ** 6
        self.phases = []

    def _next_bit(self, t):
        if not self.out:
            b = self.answer()
            self.out = [b >> i & 1 for i in range(7, -1, -1)]
        self.miso, self.valid_at = self.out.pop(0), t + self.delay

    def step(self, t, cs, sck, mosi):
        least = int(self.half)                 # a fractional period makes some half periods one clock longer
        if cs != self.cs:
            assert sck == self.sck == self.cpol, "SCK must rest at CPOL when CS changes"
            assert t - self.t_edge >= least and t - self.t_cs >= least, "CS too close to SCK or to its own last change"
            if not cs:
                assert t - self.t_cs >= 2 * least, "CS high time"
                self.bits, self.out = [], []
                if not self.cpha:
                    self._next_bit(t)
            else:
                assert len(self.bits) % 8 == 0 and self.bits, f"{len(self.bits)} bits in a frame"
                self.frames.append([int("".join(map(str, self.bits[i:i + 8])), 2) for i in range(0, len(self.bits), 8)])
            self.t_cs = t
        if mosi != self.mosi:
            assert cs or t - self.t_sample >= least, "MOSI hold time"
            self.t_mosi = t
        if sck != self.sck:
            assert not cs, "SCK moves without CS"
            assert t - max(self.t_edge, self.t_cs) >= least, f"half period of {t - max(self.t_edge, self.t_cs)} clocks"
            if self.t_edge > self.t_cs:
                self.phases.append(t - self.t_edge)
            leading = sck != self.cpol
            if leading != bool(self.cpha):     # sampling edge
                assert t - self.t_mosi >= least, "MOSI setup time"
                self.bits.append(mosi)
                self.t_sample = t
            else:
                self._next_bit(t)
            self.t_edge = t
        self.cs, self.sck, self.mosi = cs, sck, mosi
        return self.miso if t >= self.valid_at else self.miso ^ 1


class SpiController(Scenario):
    def __init__(self, mode, rate, sizes=(1, 3, 2), delay=None, seed=0, **kw):
        super().__init__([("spi_controller.s", {"RATE": rate, "CPOL": mode >> 1, "CPHA": mode & 1})], seed, **kw)
        self.half = CLK / (2 * rate)
        self.answers = []
        self.dev = SpiTargetDevice(mode, self.half, int(self.half) - 3 if delay is None else delay, self._answer)
        self.sent = [[self.rng.getrandbits(8) for _ in range(n)] for n in sizes]
        for f in self.sent:
            self.to_chip[0].extend([0] * self.rng.randrange(2) + [len(f)] + f)      # a frame of 0 bytes is no frame
        self.started = False

    def _answer(self):
        self.answers.append(self.rng.getrandbits(8))
        return self.answers[-1]

    def wires(self, uo, uio, oe):
        self.started |= uo >> 2 & 1            # CS# goes high in the first clock
        miso = self.dev.step(self.c, uo >> 2 & 1, uo & 1, uo >> 1 & 1) if self.started else 1
        return miso | 0xFE, 0xFF

    def finished(self):
        return len(self.dev.frames) == len(self.sent) and len(self.from_chip[0]) == sum(map(len, self.sent))

    def check(self, e):
        assert self.dev.frames == self.sent
        want, i = [], 0
        for f in self.sent:                    # with CPHA = 0 the target also prepares a byte that nobody fetches
            want += self.answers[i:i + len(f)]
            i += len(f) + (not self.dev.cpha)
        assert self.from_chip[0] == want
        if self.push_rate == self.pop_rate == 1 and self.half >= 5:
            assert max(self.dev.phases) <= -(-self.half // 1), "a pause between the bytes"
            assert abs(sum(self.dev.phases) / len(self.dev.phases) - self.half) < .1, "SCK frequency"


class SpiTarget(Scenario):
    """A controller for examples/spi_target.s.  `half`, `lead` (CS# low to the first edge), `gap` (CS# high) in clocks, any fraction.
    frames: numbers of bits.  answers: bytes that the host has for the target; the rest is answered with 0xFF."""
    RELEASE = 7                                # clocks from CS# high to MISO released
    leftover, leftover_flags = 0x10, 1

    def __init__(self, mode, half, frames=(8, 24, 16), answers=None, lead=None, gap=None, start=40.0, skew=0.0, noise=False, overflow=False, in_gap=False, seed=0, **kw):
        super().__init__([("spi_target.s", {"CPOL": mode >> 1, "CPHA": mode & 1})], seed, **kw)
        rng, cpol, cpha = self.rng, mode >> 1, mode & 1
        lead, gap = lead or max(half, 8), gap or max(2 * half, 12)
        n_bytes = sum((n + 7) // 8 for n in frames)
        self.overflow = overflow               # the host does not listen before the end
        self.answers = [rng.getrandbits(8) for _ in range(n_bytes if answers is None else answers)]
        self.batches = deque()                 # in_gap: the host has the answers for a frame only after the frame before
        if in_gap:
            left = list(self.answers)
            for n in frames:
                self.batches.append([left.pop(0) for _ in range((n + 7) // 8)])
        else:
            self.to_chip[1].extend(self.answers)
        self.bits = [[rng.getrandbits(1) for _ in range(n)] for n in frames]
        ev, t = [], start + rng.random()       # (time, signal, level); signal "?" is a sample
        for bits in self.bits:
            ev += [(t, "cs", 0)] + ([] if cpha or not bits else [(t, "mosi", bits[0])])
            t += lead
            for i, b in enumerate(bits):
                if cpha:
                    ev += [(t, "sck", 1 - cpol), (t + rng.random() * skew, "mosi", b), (t + half, "sck", cpol), (t + half, "?", 0)]
                else:
                    ev += [(t, "sck", 1 - cpol), (t, "?", 0), (t + half, "sck", cpol)]
                    ev += [(t + half + rng.random() * skew, "mosi", bits[i + 1] if i + 1 < len(bits) else rng.getrandbits(1))]
                t += 2 * half
            ev += [(t, "cs", 1)]
            if noise:                          # somebody else on the same SCK and MOSI
                for i in range(rng.randrange(1, 12)):
                    ev += [(t + (2 * i + 1) * half, "sck", 1 - cpol), (t + (2 * i + 1) * half, "mosi", rng.getrandbits(1)), (t + (2 * i + 2) * half, "sck", cpol)]
                t += 2 * i * half + 2 * half
            t += gap
        self.end = t
        self.events = deque(sorted(ev, key=lambda x: x[0]))
        self.pins = {"cs": 1, "sck": cpol, "mosi": 0}
        self.late = start < 0                  # the thread is started during the first frame, which it has to leave alone
        while self.events[0][0] < 0:
            _, what, v = self.events.popleft()
            self.pins[what] = v
        self.idle = (self._ui(), 0xFF)
        self.miso, self.frame, self.t_cs = [], [], -100

    def _ui(self):
        p = self.pins
        return 0xF1 | p["sck"] << 1 | p["mosi"] << 2 | p["cs"] << 3

    def wires(self, uo, uio, oe):
        driven, level = oe >> 4 & 1, uio >> 4 & 1
        assert oe & 0xEF == 0
        if self.pins["cs"] and self.c > 1 and not 0 <= self.c - self.t_cs <= self.RELEASE:
            assert not driven, "MISO driven without CS#"
        if self.batches and self.pins["cs"] and self.c - self.t_cs >= 20:
            self.to_chip[1].extend(self.batches.popleft())
            self.t_cs = self.c + 10 ** 6       # not again in this gap
        if not self.late and self.c > 6 and 7 <= self.c - self.t_cs:
            assert self.flags & 1 != self.pins["cs"], "flag SELECTED"
        while self.events and self.events[0][0] < self.c + 1:
            _, what, v = self.events.popleft()
            if what == "?" and self.late:
                assert not driven, "MISO driven in a frame that began before the thread"
                continue
            if what == "?":
                assert driven, "MISO not driven at a sampling edge"
                self.frame.append(level)
                continue
            self.pins[what] = v
            if what == "cs":
                self.t_cs = self.c
                if v and self.late:
                    self.late = False
                    self.bits.pop(0)
                elif v:
                    self.miso.append(self.frame)
                    self.frame = []
        return self._ui(), 0xFF

    def host(self, e):
        self.pop_rate = 0.0 if self.overflow and self.c < self.end else self.pop_rate or 1.0
        return super().host(e)

    def finished(self):
        return self.c > self.end and not self.events

    def check(self, e):
        def number(bits):
            return int("".join(map(str, bits)), 2)
        want_rx, left = [], list(self.answers)
        for bits, miso in zip(self.bits, self.miso, strict=True):
            want_rx += [number(bits[i:i + 8]) for i in range(0, len(bits) - 7, 8)]
            for i in range(0, len(bits), 8):       # every byte of which a bit was sent takes one from the host
                b = left.pop(0) if left else 0xFF
                got = miso[i:i + 8]
                assert got == [b >> k & 1 for k in range(7, 7 - len(got), -1)], f"answer {got}, expected {b:08b}"
        kept = want_rx[:8] if self.overflow else want_rx
        assert self.from_chip[1] == kept, (self.from_chip[1], kept)
        assert e.th[1].rxovf == (len(kept) < len(want_rx)) and not e.flags & 1
        assert len(e.tx[1].q) + (e.th[1].osr & 0xFF == 0 and bool(left)) == len(left), "answers left for the next frame"


class SpiLoop(Scenario):
    """Both SPI programs in one chip, wired to each other."""

    def __init__(self, mode, rate, sizes=(2, 3), seed=0, **kw):
        d = {"CPOL": mode >> 1, "CPHA": mode & 1}
        super().__init__([("spi_controller.s", {"RATE": rate, **d}), ("spi_target.s", d)], seed, **kw)
        rng, self.sizes = self.rng, sizes
        self.a, self.b = [[rng.getrandbits(8) for _ in range(sum(sizes))] for _ in range(2)]
        i = 0
        for n in sizes:
            self.to_chip[0].extend([n] + self.a[i:i + n])
            i += n
        self.to_chip[1].extend(self.b)

    def host(self, e):
        if self.c < 5 and self.to_chip[1]:     # the target needs its first answer before the controller starts
            return {"thr": 1, "push": self.to_chip[1].popleft()}
        return super().host(e)

    def wires(self, uo, uio, oe):
        miso = uio >> 4 & 1 if oe >> 4 & 1 else 1
        return 0xF0 | (uo & 7) << 1 | miso, 0xFF

    def finished(self):
        return len(self.from_chip[0]) == len(self.from_chip[1]) == sum(self.sizes)

    def check(self, e):
        assert self.from_chip == [self.b, self.a]


# ================================================================== I2C
# Minimum times in ns, from the I2C-bus specification (UM10204), table of the bus timing: up to 100 kHz, 400 kHz, 1 MHz
I2C_TIMES = {
    100_000:   dict(low=4700, high=4000, hd_sta=4000, su_sta=4700, su_dat=250, su_sto=4000, buf=4700),
    400_000:   dict(low=1300, high=600, hd_sta=600, su_sta=600, su_dat=100, su_sto=600, buf=1300),
    1_000_000: dict(low=500, high=260, hd_sta=260, su_sta=260, su_dat=50, su_sto=260, buf=500),
}


class I2cBus:
    """Two wires with pull-ups that need `rise` clocks, and a monitor that decodes them: log = ["S", (byte, ninth bit), ..., "P"]."""

    def __init__(self, rise=0, rate=None):
        self.rise = rise
        self.up = {"scl": 10 ** 6, "sda": 10 ** 6}            # clocks since the last device released the wire
        self.scl = self.sda = None                           # nothing seen yet
        self.log, self.bits, self.active = [], [], False
        self.times = {k: v * CLK / 1e9 for k, v in I2C_TIMES[rate].items()} if rate else {}
        self.t = dict.fromkeys(("rise", "fall", "sda", "start", "stop"), -10 ** 6)
        self.periods = []

    def least(self, now, since, name):
        if name in self.times:                               # one clock less: both events are seen with a resolution of a clock
            assert now - self.t[since] >= self.times[name] - 1, f"{name}: {now - self.t[since]} clocks, at least {self.times[name]:.1f}"

    def step(self, now, pull_scl, pull_sda):
        for w, pull in (("scl", pull_scl), ("sda", pull_sda)):
            self.up[w] = 0 if pull else self.up[w] + 1
        scl, sda = int(self.up["scl"] > self.rise), int(self.up["sda"] > self.rise)
        t = self.t
        if self.scl is None:
            self.scl, self.sda = scl, sda
        if sda != self.sda:
            if scl and self.scl:
                if not sda:
                    self.least(now, "rise", "su_sta")
                    self.least(now, "stop", "buf")
                    self.log.append("S")
                    self.active, t["start"] = True, now
                else:
                    self.least(now, "rise", "su_sto")
                    self.log.append("P")
                    self.active, t["stop"] = False, now
                self.bits = []
            t["sda"] = now
        if scl and not self.scl:
            self.least(now, "fall", "low")
            if self.active:
                self.least(now, "sda", "su_dat")
            self.periods.append(now - t["rise"])
            t["rise"] = now
            if self.active:
                self.bits.append(sda)
        if self.scl and not scl:
            assert sda == self.sda or not self.times, "SDA and SCL change together"
            self.least(now, "rise", "high")
            self.least(now, "start", "hd_sta")
            t["fall"] = now
            if len(self.bits) == 9:
                self.log.append((int("".join(map(str, self.bits[:8])), 2), self.bits[8]))
                self.bits = []
        self.scl, self.sda = scl, sda
        return scl, sda


class I2cTargetDevice:
    """A target for examples/i2c_controller.s.  Acknowledges its address and `accept` bytes of every write, answers reads from `data`, and
    holds SCL low for a random time after some of its falling edges."""

    def __init__(self, rng, addr, data=(), accept=99, stretch=0, chance=.3):
        self.rng, self.addr, self.data, self.accept, self.stretch, self.chance = rng, addr, list(data), accept, stretch, chance
        self.scl = self.sda = 1
        self.mode, self.n, self.sh, self.count = "idle", 0, 0, 0
        self.pull_sda = self.hold = 0
        self.received = []

    def step(self, scl, sda):
        if scl and self.scl and sda != self.sda:
            self.mode, self.n, self.sh, self.count, self.pull_sda = "idle" if sda else "addr", 0, 0, 0, 0
        elif scl and not self.scl and self.mode != "idle":
            if self.n < 8:
                self.sh = (self.sh << 1 | sda) & 0xFF
            elif self.mode == "send" and sda:
                self.mode = "idle"
            self.n += 1
        elif self.scl and not scl and self.mode != "idle":
            self._fall()
            if self.stretch and (self.rng.random() < self.chance or self.n == 0 and self.rng.random() < .5):    # often before a STOP
                self.hold = self.rng.randrange(1, self.stretch)
        self.scl, self.sda = scl, sda
        self.hold -= self.hold > 0
        return bool(self.hold), self.pull_sda

    def _fall(self):
        if self.n == 9:
            self.n = 0
            self.pull_sda = 0
            if self.mode == "addr":
                self.mode = "send" if self.sh & 1 else "recv"
        if self.mode == "send" and self.n < 8:
            if self.n == 0:
                self.byte = self.data.pop(0) if self.data else 0xFF
            self.pull_sda = 1 - (self.byte >> (7 - self.n) & 1)
        elif self.n == 8:
            if self.mode == "send":
                self.pull_sda = 0
            elif self.mode == "addr":
                self.pull_sda = int(self.sh >> 1 == self.addr)
                if not self.pull_sda:
                    self.mode = "idle"
            else:
                self.received.append(self.sh)
                self.count += 1
                self.pull_sda = int(self.count <= self.accept)


START, STOP, NACK = 1, 2, 0x80


def i2c_write(addr, data, stop=True):
    """The bytes for examples/i2c_controller.s."""
    msg = [addr << 1] + list(data)
    out = []
    for i, b in enumerate(msg):
        out += [NACK | (START if i == 0 else 0) | (STOP if stop and i == len(msg) - 1 else 0), b]
    return out


def i2c_read(addr, n, stop=True):
    out = [NACK | START, addr << 1 | 1]
    for i in range(n):
        last = i == n - 1
        out += [(NACK if last else 0) | (STOP if stop and last else 0), 0xFF]
    return out


class I2cPins(Scenario):
    """Wires the devices, and the programs at uio0/1 and uio2/3, to one bus."""

    def __init__(self, programs, rise, rate, seed, **kw):
        super().__init__(programs, seed, **kw)
        self.limit = 60_000 + 300 * CLK // (rate or 400_000)
        self.bus, self.devices = I2cBus(rise, rate), []
        self.pulls = []

    def wires(self, uo, uio, oe):
        assert not uio & oe, "a pin drives the bus high"
        chip = oe & ~uio
        self.watch(chip)
        if (chip ^ self.chip) & 5:
            self.t_chip_sda = self.c
        self.chip = chip
        scl, sda = self.bus.step(self.c, chip >> 1 & 1 or chip >> 3 & 1 or any(p[0] for p in self.pulls),
                                 chip & 1 or chip >> 2 & 1 or any(p[1] for p in self.pulls))
        self.pulls = [d.step(scl, sda) for d in self.devices]
        return 0xFF, 0xF0 | scl << 3 | sda << 2 | scl << 1 | sda


    chip, t_chip_sda = 0, -100                 # pins that the chip pulls down, and when it last changed an SDA

    def watch(self, chip):
        pass


class I2cController(I2cPins):
    """Writes, a read after a repeated START, an address nobody has, and a target that refuses the third byte.
    loop: examples/i2c_target.s is on the same bus and gets a write and a read, too."""

    def __init__(self, rate, stretch=0, rise=0, seed=0, loop=False, short=False, ack_last=False, **kw):
        mode = min(r for r in I2C_TIMES if r >= rate)
        super().__init__([("i2c_controller.s", {"RATE": rate})] + ([("i2c_target.s", {"ADDR": 0x31})] if loop else []), rise, mode, seed, **kw)
        rng, self.rate, self.stretch, self.loop = self.rng, rate, stretch, loop
        self.leftover = 0x0F if loop else 0x03
        rnd = lambda n: [rng.getrandbits(8) for _ in range(n)]
        w, r = rnd(4), rnd(3)
        self.dev = I2cTargetDevice(rng, 0x5A, r, accept=2, stretch=stretch)
        self.devices.append(self.dev)
        ops = [i2c_write(0x5A, w[:2], stop=False) + i2c_read(0x5A, 2)]
        self.want = ["S", (0xB4, 0), (w[0], 0), (w[1], 0), "S", (0xB5, 0), (r[0], 0), (r[1], 1), "P"]
        self.dev_got = w[:2]
        if not short:
            ops += [i2c_write(0x2C, []), i2c_write(0x5A, w[1:]), i2c_read(0x5A, 1)]
            self.want += ["S", (0x58, 1), "P", "S", (0xB4, 0), (w[1], 0), (w[2], 0), (w[3], 1), "P", "S", (0xB5, 0), (r[2], 1), "P"]
            self.dev_got = self.dev_got + w[1:]
            if ack_last:                       # a read whose last byte is acknowledged: SDA is still low when START is due
                self.dev.data[3:] = [r[0], 0xFF] * 10
                ops += [i2c_read(0x5A, 1, stop=False)[:2] + [0, 0xFF], i2c_write(0x5A, [])] * 10
                self.want += ["S", (0xB5, 0), (r[0], 0), "S", (0xB4, 0), "P"] * 10
        self.loop_got = []
        if loop:
            self.loop_got, answer = rnd(2 if short else 11), rnd(1 if short else 10)
            self.to_chip[1].extend(answer)
            ops += [i2c_write(0x31, self.loop_got), i2c_read(0x31, len(answer))]
            self.want += ["S", (0x62, 0), *((b, 0) for b in self.loop_got), "P", "S", (0x63, 0), *((b, 0) for b in answer[:-1]), (answer[-1], 1), "P"]
        for op in ops:
            self.to_chip[0].extend(op)

    def watch(self, chip):
        """0.3 us from SCL low to SDA low, and a quarter of a microsecond from a new SDA to the release of SCL."""
        if self.c == 3:
            assert not chip, "the bus is not released"
        if chip & ~self.chip & 1 and self.bus.scl == 0:
            assert self.c - self.bus.t["fall"] >= 18, f"SDA low {self.c - self.bus.t['fall']} clocks after SCL"
        if self.chip & ~chip & 2 and self.c > 3:
            assert self.c - self.t_chip_sda >= 15, f"SCL released {self.c - self.t_chip_sda} clocks after SDA has changed"

    def finished(self):
        return self.bus.log.count("P") == self.want.count("P") and len(self.from_chip[0]) == 2 * sum(type(x) is tuple for x in self.want)

    def check(self, e):
        assert self.bus.log == self.want, (self.bus.log, self.want)
        assert self.from_chip[0] == [v for x in self.want if type(x) is tuple for v in x]
        assert self.dev.received == self.dev_got and self.from_chip[1] == self.loop_got
        assert (self.bus.scl, self.bus.sda) == (1, 1)
        if not self.stretch and not self.loop and self.push_rate == self.pop_rate == 1:
            nominal = CLK / self.rate + self.bus.rise
            assert nominal - 2 <= min(self.bus.periods) <= nominal, (min(self.bus.periods), nominal)


class I2cControllerDevice:
    """A controller for examples/i2c_target.s, as a script that is resumed once per clock.  Times in clocks."""

    def __init__(self, rng, script, low, high, setup):
        self.rng, self.low, self.high, self.setup = rng, low, high, setup
        self.pull_scl = self.pull_sda = 0
        self.scl = self.sda = 1
        self.done, self.log = False, []
        self.script = script(self)
        next(self.script)

    def step(self, scl, sda):
        self.scl, self.sda = scl, sda
        if not self.done:
            try:
                next(self.script)
            except StopIteration:
                self.done = True
        return self.pull_scl, self.pull_sda

    def wait(self, n):
        for _ in range(max(int(n), 1)):
            yield

    def release_scl(self):
        self.pull_scl = 0
        yield
        while not self.scl:
            yield

    def start(self):
        """Also repeated, with SCL low."""
        self.pull_sda = 0
        yield from self.wait(self.low)
        yield from self.release_scl()
        yield from self.wait(self.high)
        self.pull_sda = 1
        yield from self.wait(self.high)
        self.pull_scl = 1

    def stop(self):
        self.pull_sda = 1
        yield from self.wait(self.low)
        yield from self.release_scl()
        yield from self.wait(self.high)
        self.pull_sda = 0
        yield from self.wait(self.low)

    def bit(self, v):
        """SDA changes at a random point of the low time, often together with SCL, but at least `setup` before SCL rises.  Returns the level
        on the bus."""
        early = self.rng.choice((0, self.rng.randrange(1, max(int(self.low - self.setup), 2))))
        if early:
            yield from self.wait(early)
        self.pull_sda = 1 - v
        yield from self.wait(self.low - early)
        yield from self.release_scl()
        yield from self.wait(self.high - 1)
        self.pull_scl = 1
        return self.sda

    def byte(self, v, ninth=1):
        got = 0
        for i in range(7, -1, -1):
            got = got << 1 | (yield from self.bit(v >> i & 1))
        ack = yield from self.bit(ninth)
        self.log.append((got, ack))
        return ack


class I2cTarget(I2cPins):
    """Traffic for examples/i2c_target.s: writes, reads, repeated STARTs, other addresses, and transfers that are broken off."""
    leftover, leftover_flags = 0x0C, 2

    def __init__(self, rate=400_000, rise=0, seed=0, n_ops=8, addr=0x42, longest=4, on_demand=False, **kw):
        """on_demand: the host has a byte only when the program asks for it."""
        super().__init__([("i2c_target.s", {"ADDR": addr})], rise, None, seed, **kw)
        self.addr, self.longest, self.on_demand, self.demanded = addr, longest, on_demand, deque()
        self.limit = 60_000 + 300 * CLK // rate
        times = {k: v * CLK / 1e9 for k, v in I2C_TIMES[min(r for r in I2C_TIMES if r >= rate)].items()}
        self.got, self.reads, self.want_log = [], [], []
        # the bus rises `rise` clocks after a release, so the controller has to be that much earlier
        ctl = I2cControllerDevice(self.rng, self.traffic, times["low"], times["high"], times["su_dat"] + rise)
        self.n_ops = n_ops
        self.devices.append(ctl)
        self.ctl = ctl

    def traffic(self, m):
        yield
        rng, write, read = self.rng, self.addr << 1, self.addr << 1 | 1
        yield from m.wait(60)
        kinds = ["write", "read", "other", "empty", "broken write", "broken address", "restart in a byte"]
        plan = kinds + [rng.choice(kinds) for _ in range(self.n_ops - len(kinds))]
        rng.shuffle(plan)
        for i, kind in enumerate(plan[:self.n_ops]):
            yield from m.start()
            if kind == "read":
                n = rng.randrange(1, self.longest + 1)
                data = [rng.getrandbits(8) for _ in range(n)]
                (self.demanded if self.on_demand else self.to_chip[1]).extend(data)
                assert (yield from m.byte(read)) == 0
                for k in range(n):
                    yield from m.byte(0xFF, ninth=int(k == n - 1))
                self.reads += data
                self.want_log += [(read, 0)] + [(b, int(k == n - 1)) for k, b in enumerate(data)]
            elif kind in ("write", "empty", "broken write", "restart in a byte"):
                data = [rng.getrandbits(8) for _ in range(rng.randrange(1, self.longest + 1) if kind == "write" else kind != "empty")]
                ack = yield from m.byte(write)
                assert ack == 0, "address not acknowledged"
                for b in data:
                    yield from m.byte(b)
                self.want_log += [(write, 0)] + [(b, 0) for b in data]
                self.got += data
                if kind[0] in "br":
                    for _ in range(rng.randrange(1, 8)):       # some bits of a byte that never becomes complete
                        yield from m.bit(rng.getrandbits(1))
            elif kind == "broken address":
                for _ in range(rng.randrange(0, 8)):
                    yield from m.bit(rng.getrandbits(1))
            else:                                              # somebody else's traffic: the data look like our address
                a = write ^ rng.choice([2, 0x80, 4, 0x10, 3, 0x81])
                for b in a, write, read, write:
                    yield from m.byte(b)
                    self.want_log.append((b, 1))
            if kind not in ("restart in a byte",) and rng.random() < .7 or i == self.n_ops - 1:
                yield from m.stop()
                yield from m.wait(rng.randrange(1, 100))

    def watch(self, chip):
        assert self.c != 6 or not self.flags & 2, "flag WANTED"
        if self.chip & ~chip & 8 and self.c > 3:
            assert self.c - self.t_chip_sda >= 6, f"SCL released {self.c - self.t_chip_sda} clocks after SDA has changed"

    def host(self, e):
        if self.demanded and e.flags & 2 and e.tx[1].empty and not self.to_chip[1]:
            self.to_chip[1].append(self.demanded.popleft())
        return super().host(e)

    def finished(self):
        return self.ctl.done and len(self.from_chip[1]) == len(self.got)

    def check(self, e):
        assert self.ctl.log == self.want_log, (self.ctl.log, self.want_log)
        assert self.from_chip[1] == self.got
        assert not self.to_chip[1] and not self.demanded and e.tx[1].empty and not e.flags
        assert (self.bus.scl, self.bus.sda, e.uio_oe) == (1, 1, 0)


# ================================================================== 10BASE-T Ethernet
def lsb_first(data):
    return [b >> i & 1 for b in data for i in range(8)]


def fcs(data):
    return list(zlib.crc32(bytes(data)).to_bytes(4, "little"))


def fcs_of_bits(bits):
    r = 0xFFFFFFFF
    for b in bits:
        r = r >> 1 ^ (0xEDB88320 if (r ^ b) & 1 else 0)
    return [(r ^ 0xFFFFFFFF) >> i & 1 for i in range(32)]


def eth_decode(tx):
    """Bytes behind the SFD if this burst on the transmit pair is a frame with perfect timing at 60 MHz, else None."""
    bits, i = [], 0
    while tx[i:i + 6] in ([0, 0, 0, 1, 1, 1], [1, 1, 1, 0, 0, 0]):
        bits.append(tx[i + 3])
        i += 6
    if bits[:64] != [1, 0] * 31 + [1, 1] or len(bits) % 8 or not 15 <= len(tx) - i <= 30 or 0 in tx[i:]:       # at least 250 ns high at the end
        return None
    return [sum(b << k for k, b in enumerate(bits[j:j + 8])) for j in range(64, len(bits), 8)]


class Ethernet(Scenario):
    """Both directions at the same time.  `sizes`: frames for the chip to send.  `frames`: what arrives, as (kind, number of random bytes or list of bytes before the FCS) with
    the kinds good, fcs (one bit is wrong), cut (the last bits are missing), odd (the FCS is right, but there are 4 bits more than whole bytes),
    pulse (a link pulse), noise and sfd (noise that looks like the SFD without a preamble).  stall: (frame, clocks, where): the host pauses in the "middle" of this frame, before its
    "data" or before the high byte of its "length".
    jitter: ns that every edge is off, in either direction; rest: level of the comparator without a signal; lost: bits missing at the start."""
    leftover_flags = 7
    GAP, LINK_NS = 576, 100

    def __init__(self, sizes=(), frames=(), jitter=0.0, ppm=0, rest=0, lost=0, loop=False, stall=None, deaf=None, start=300.0, link=30,
                 pulses=0, seed=0, **kw):
        super().__init__([("ethernet.s", {"LINK": link})], seed, **kw)
        rng = self.rng
        self.sent = [[rng.getrandbits(8) for _ in range(n)] for n in sizes]
        for f in self.sent:
            self.to_chip[0].extend([len(f) & 255, len(f) >> 8] + f)
        self.stall, self.pause = stall, 0
        self.pause_at = -1
        if stall:
            n = len(self.sent[stall[0]])
            self.pause_at = sum(len(f) + 2 for f in self.sent[stall[0] + 1:]) + {"middle": n // 2, "data": n, "length": n + 1}[stall[2]]
        self.deaf, self.loop, self.link, self.pulses = deaf, loop, link, pulses       # deaf: frame that the host does not fetch
        self.expected = [(f + fcs(f), True) for f in self.sent] if loop else []
        ev, t, ns = [], start + rng.random(), CLK / 1e9 / (1 + ppm / 1e6)
        for kind, n in frames:
            data = n if isinstance(n, list) else [rng.getrandbits(8) for _ in range(n)]
            bits = [1, 0] * 31 + [1, 1] + lsb_first(data + fcs(data))
            if kind == "pulse":
                ev += [(t, 1), (t + self.LINK_NS * ns, rest)]
                t += 3000 * ns
            elif kind == "sfd":
                ev += [(t + 50 * i * ns, v) for i, v in enumerate(v for b in (1, 0, 1, 0, 1, 0, 1, 1) for v in (1 - b, b))] + [(t + 800 * ns, rest)]
                t += 3000 * ns
            elif kind == "noise":
                for _ in range(rng.randrange(1, 9)):
                    ev += [(t, 1 - rest), (t + rng.uniform(10, 60) * ns, rest)]
                    t += rng.uniform(80, 900) * ns
                t += 3000 * ns
            else:
                if kind == "odd":
                    some = lsb_first(data) + [rng.getrandbits(1) for _ in range(4)]
                    bits = bits[:64] + some + fcs_of_bits(some)
                if kind == "fcs":
                    bits[rng.randrange(64, len(bits))] ^= 1
                if kind == "cut":
                    del bits[len(bits) - rng.randrange(1, 8):]
                got = [sum(b << k for k, b in enumerate(bits[i:i + 8])) for i in range(64, len(bits) - 7, 8)]
                if t > 0:                          # else it began before the chip was started
                    self.expected.append((got, kind == "good"))
                level = rest
                for i, v in enumerate([v for b in bits[lost:] for v in (1 - b, b)] + [1]):
                    if v != level:
                        ev.append((t + (50 * i + rng.uniform(-jitter, jitter)) * ns, v))
                        level = v
                t += 100 * len(bits[lost:]) * ns
                ev.append((t + 300 * ns, rest))
                t += (9600 + rng.choice((0, 0, rng.uniform(0, 3000)))) * ns
        self.wave, self.end, self.rx = deque(ev), t if frames else 0, rest
        self.line, self.busy, self.dv, self.ends, self.late, self.n_bursts = [], 0, 0, [], [], 0
        self.limit += 60 * sum(sizes) + 2 * int(self.end)

    def before(self):
        """Leaves both ends of the pair high."""
        w = super().before()
        return asm.assemble("mov uo, 0x0303").words[0] + w

    def wires(self, uo, uio, oe):
        uo = uo if self.c > 4 else 0               # until then it is what the program before has left
        tx, txn, dv = uo & 1, uo >> 1 & 1, uo >> 2 & 1
        assert not tx & txn, "both ends of the pair are high"
        assert not oe
        self.line.append((tx, txn))
        if self.busy and not tx | txn:
            if self.busy > 6:
                self.late.append(self.flags & 1)
            self.n_bursts += 1
        self.busy = self.busy + 1 if tx | txn else 0
        if dv and not self.dv:
            assert not self.flags & 6, "GOOD or BAD of the frame before"
        if self.dv and not dv:                     # what the host has so far, what is in the FIFO, and the two flags
            self.ends.append((len(self.from_chip[1]) + self.level, self.flags >> 1 & 3))
        assert dv or not self.ends or self.flags >> 1 & 3 in (0, self.ends[-1][1]), "GOOD or BAD changes after the frame"
        self.dv = dv
        while self.wave and self.wave[0][0] < self.c + 1:
            self.rx = self.wave.popleft()[1]
        return (tx if self.loop else self.rx) | 0xFE, 0xFF

    def observe(self, e):
        super().observe(e)
        self.level = len(e.rx[1].q)

    def host(self, e):
        if len(self.to_chip[0]) == self.pause_at and self.pause < self.stall[1]:
            self.pause += 1
            can, self.to_chip[0] = self.to_chip[0], ()         # it still fetches what the chip has for it
            try:
                return super().host(e)
            finally:
                self.to_chip[0] = can
        if self.deaf is None:
            return super().host(e)
        rate, self.pop_rate = self.pop_rate, 0.0 if len(self.ends) == self.deaf else self.pop_rate
        try:
            return super().host(e)
        finally:
            self.pop_rate = rate

    def finished(self):
        return (self.c > self.end + 100 and len(self.late) == len(self.sent) and len(self.ends) >= len(self.expected)
                and self.n_bursts >= len(self.sent) + self.pulses and not self.level and not self.busy)

    def check(self, e):
        bursts, t = [], 0
        while t < len(self.line):                  # (start, levels of TX)
            n = next((i for i in range(t, len(self.line)) if self.line[i] == (0, 0)), len(self.line)) - t
            if n:
                assert all(a != b for a, b in self.line[t:t + n]), "the pair is not driven to opposite levels"
                bursts.append((t, [a for a, _ in self.line[t:t + n]]))
            t += n + 1
        frames = [(t, tx) for t, tx in bursts if tx != [1] * 6]
        assert len(frames) == len(self.sent)
        for i, ((_, tx), want) in enumerate(zip(frames, self.sent)):
            broken = bool(self.stall) and self.stall[0] == i and self.stall[2] == "middle"
            assert eth_decode(tx) == (None if broken else want + fcs(want)), f"frame {i} on the wire"
            assert self.late[i] == broken, "flag LATE"
        for (t0, a), (t1, b) in zip(bursts, bursts[1:]):
            gap = t1 - t0 - len(a)
            assert gap >= self.GAP, f"only {gap} clocks between two transmissions"
            if len(b) > 6 and self.push_rate == 1 and not self.stall:
                assert gap <= self.GAP + 20, f"{gap} clocks of idle line although a frame is waiting"
            if len(b) == 6:
                assert abs(gap - self.link * self.GAP) < 30, f"link pulse after {gap} clocks"
        assert len(bursts) - len(frames) >= self.pulses
        got, i = [], 0
        for total, flags in self.ends:
            assert flags in (1, 2), "either GOOD or BAD"
            got.append((self.from_chip[1][i:total], flags == 1))
            i = total
        if self.deaf is not None:
            self.expected[self.deaf] = (self.expected[self.deaf][0][:8], False)
        assert i == len(self.from_chip[1]) and got == self.expected, (got, self.expected)


# ================================================================== USB, low speed
OUT, IN, SETUP, DATA0, DATA1, ACK, NAK, STALL = 0xE1, 0x69, 0x2D, 0xC3, 0x4B, 0xD2, 0x5A, 0x1E


def usb_crc(bits, width, poly):
    """As in chapter 8 of the USB 2.0 specification: shifts left, starts with ones, sent inverted with the highest bit first."""
    r, top = (1 << width) - 1, 1 << width - 1
    for b in bits:
        r = (r << 1 ^ (poly if bool(r & top) != bool(b) else 0)) & 2 * top - 1
    return [1 - (r >> i & 1) for i in reversed(range(width))]


def usb_bits(pid, payload=()):
    """The bits of a packet from the PID to the CRC.  payload: bytes, of which a token has two with 11 bits of use."""
    bits = lsb_first(payload)
    if pid & 3 == 1:
        bits = bits[:11] + usb_crc(bits[:11], 5, 0b00101)
    elif pid & 3 == 3:
        bits += usb_crc(bits, 16, 0x8005)
    return lsb_first([pid]) + bits


def usb_stuff(bits):
    out, ones = [], 0
    for b in bits:
        out.append(b)
        ones = ones + 1 if b else 0
        if ones == 6:
            out.append(0)
            ones = 0
    return out


def usb_symbols(bits):
    """K and J of stuffed bits, after J."""
    out, s = [], "J"
    for b in bits:
        s = s if b else "KJ"[s == "K"]
        out.append(s)
    return out


SYNC = [0] * 7 + [1]
LINES = {"J": (0, 1), "K": (1, 0), "0": (0, 0)}    # DP, DM


def usb_ends_with_six_ones(rng):
    """Data whose CRC ends with six ones: a stuffed bit just before the EOP."""
    while True:
        d = [rng.getrandbits(8) for _ in range(rng.randrange(1, 9))]
        if usb_stuff(SYNC + usb_bits(DATA0, d))[-7:] == [1] * 6 + [0]:
            return d


class Usb(Scenario):
    """One bus, on which the chip and another device send packets in turn.  plan: (who, kind, PID, payload) with who = chip or dev.
    Kinds of the chip: good, eop (an EOP alone), late (the host pauses in the middle).  Kinds of the device: good, eop, crc (one bit is wrong), long
    (one byte too many), cut (the last bits are missing), stuff (a 1 instead of the first stuffed 0), last (the same, for a stuffed bit at the
    very end), odd (the CRC is right, but there are 12 bits of data), wrong (just as in `payload`, but not a packet), none (nothing after
    SYNC), joined (it began before the chip was started), ones (the same, and the first bit that the chip sees is a 0 before six ones).
    gap: bits between packets, or a function of the number of packets to go.  full: the FIFO is full just when the packet that is not fetched ends.
    error: how much faster the device is; jitter and skew (DP after DM) in clocks; lost: symbols missing from its SYNC; se0: clocks."""
    idle = (0xFF, 0xFD)
    leftover, leftover_flags = 0x03, 1
    BIT = 40

    def __init__(self, plan, error=0.0, jitter=0.0, skew=0.0, lost=0, se0=80.0, gap=None, deaf=None, full=False, seed=0, **kw):
        super().__init__([("usb_ls.s", {})], seed, **kw)
        self.plan, self.bit, self.jitter, self.skew = deque(plan), self.BIT / (1 + error), jitter, skew
        self.lost, self.se0, self.gap, self.deaf, self.full = lost, se0, gap, deaf, full      # deaf: numbers of packets that the host does not fetch
        self.ev, self.state, self.driving = deque(), [0, 1], False
        self.quiet, self.chip_left, self.need = 0, 0, 0 if plan[0][1] in ("joined", "ones") else 18 * self.BIT     # the receiver takes 16 bits to see that the line is idle
        self.sent, self.expected, self.line, self.oe, self.late = [], [], [], 0, []
        self.pause, self.pause_at = 0, -1
        self.limit = 200_000

    def _device(self, kind, pid, payload):
        rng, bit = self.rng, self.bit
        bits = usb_bits(pid, payload) if pid is not None else []
        if kind == "odd":
            some = [rng.getrandbits(1) for _ in range(12)]
            bits = lsb_first([pid]) + some + usb_crc(some, 16, 0x8005)
        if kind == "crc":
            bits[rng.randrange(8, len(bits))] ^= 1
        if kind == "long":
            bits += [rng.getrandbits(1) for _ in range(8)]
        if kind == "cut":
            del bits[len(bits) - rng.randrange(1, 8):]
        n = len(bits)
        raw = usb_stuff(SYNC + bits)
        if kind == "stuff":
            at = next(i for i in range(14, len(raw)) if raw[i - 6:i] == [1] * 6)       # the first stuffed bit
            raw[at], n = 1, at - 8
        if kind == "last":
            assert raw[-7:] == [1] * 6 + [0]
            raw[-1] = 1
        if kind != "eop":
            data = [sum(b << k for k, b in enumerate(bits[i:i + 8])) for i in range(0, n - 7, 8)]
            if kind not in ("joined", "ones"):
                self.expected.append((data, kind == "good"))
        symbols = usb_symbols(raw)[self.lost:] if kind != "eop" else []
        start = self.c + rng.random()
        if kind == "joined":
            start -= bit * (20 + rng.randrange(len(symbols) - 40))
        if kind == "ones":                         # the first sample is at clock 41
            at = [i for i in range(9, len(raw) - 7) if raw[i:i + 7] == [0] + [1] * 6 and symbols[i] == "K"]
            start += 41 - bit * (rng.choice(at) + rng.uniform(.3, .7))
        ev, now, t = [], "J", start
        for s in symbols + ["0"]:
            if s != now:
                late = rng.uniform(-self.jitter, self.jitter)
                for line, extra in (1, 0), (0, self.skew):
                    if LINES[s][line] != LINES[now][line]:
                        ev.append((t + late + extra, line, LINES[s][line]))
            now, t = s, t + (bit if s != "0" else self.se0)
        ev += [(t, 1, 1), (t + bit, None, 0)]
        self.ev, self.driving = deque(sorted(ev, key=lambda x: x[0])), True

    def _next(self):
        if self.driving or self.oe or self.chip_left or self.quiet < self.need or not self.plan:
            return
        if self.plan[0][0] == "dev":
            _, kind, pid, payload = self.plan.popleft()
            self._device(kind, pid, payload)
        while not self.driving and self.plan and self.plan[0][0] == "chip":       # as many as there are, so that they follow each other
            _, kind, pid, payload = self.plan.popleft()
            data = [] if kind == "eop" else [pid] + list(payload)
            self.to_chip[0].extend([len(data)] + data)
            self.sent.append((kind, pid, payload))
            self.chip_left += 1
            if kind != "eop":
                self.expected.append((None, False) if kind == "late" else
                                     ([sum(b << k for k, b in enumerate(usb_bits(pid, payload)[i:i + 8]))
                                       for i in range(0, len(usb_bits(pid, payload)), 8)], True))
            if kind == "late":
                self.pause, self.pause_at = 0, {IN: 2, SETUP: 1}.get(pid, len(payload) // 2)       # bytes that are still to come
                break
        g = self.gap(len(self.plan)) if callable(self.gap) else self.gap if self.gap is not None else self.rng.choice((2, 2, self.rng.uniform(2, 12)))
        self.need = self.BIT * g + 1

    def wires(self, uo, uio, oe):
        self._next()
        assert oe & 3 in (0, 3), "only one of the lines is driven"
        if self.c < 3:
            oe = 0                                 # still the pins of the program before
        if self.oe and not oe & 3:
            self.chip_left -= 1
            self.late.append(self.flags & 1)
        self.oe = oe & 3
        while self.ev and self.ev[0][0] < self.c + 1:
            _, line, v = self.ev.popleft()
            if line is None:
                self.driving = False
            else:
                self.state[line] = v
        assert not (self.oe and self.driving), "chip and device drive the bus at the same time"
        dp, dm = (uio >> 1 & 1, uio & 1) if self.oe else self.state if self.driving else (0, 1)
        self.quiet = self.quiet + 1 if (dp, dm) == (0, 1) else 0
        self.line.append((dp, dm, self.oe))
        return 0xFF, 0xFC | dp << 1 | dm

    def host(self, e):
        if len(self.to_chip[0]) == self.pause_at and self.pause < 3500:
            self.pause += 1
            can, self.to_chip[0] = self.to_chip[0], ()         # it still fetches what the chip has for it
            try:
                return super().host(e)
            finally:
                self.to_chip[0] = can
        if self.deaf is None:
            return super().host(e)
        now = len(self.expected) - 1               # it fetches again soon after the last of them, so that the next one can be received
        deaf = now in self.deaf and not (now == max(self.deaf) and not self.driving and self.quiet > 3 * self.BIT)
        rate, self.pop_rate = self.pop_rate, 0.0 if deaf else self.pop_rate
        try:
            return super().host(e)
        finally:
            self.pop_rate = rate

    def finished(self):
        return not (self.plan or self.driving or self.chip_left or self.to_chip[0]) and self.quiet > 20 * self.BIT

    def reports(self):
        """[(bytes, intact)] from what thread 1 has told the host."""
        got, now, q = [], [], deque(self.from_chip[1])
        while q:
            tag = q.popleft()
            assert tag in (1, 2, 3), f"{tag} is not the start of a report"
            if tag == 1:
                now.append(q.popleft())
            else:
                got.append((now, tag == 2))
                now = []
        assert not now, "a packet without an end"
        return got

    def check(self, e):
        assert e.rx[1].empty
        spans, t = [], 3
        while t < len(self.line):
            n = next((i for i in range(t, len(self.line)) if not self.line[i][2]), len(self.line)) - t
            if n:
                spans.append((t, n))
            t += n + 1
        assert len(spans) == len(self.sent) == len(self.late)
        for (t, n), (kind, pid, payload), late in zip(spans, self.sent, self.late):
            assert late == (kind == "late"), "flag LATE"
            if late:
                continue
            want = ["J"] + (usb_symbols(usb_stuff(SYNC + usb_bits(pid, payload))) if kind == "good" else []) + ["0", "0", "J"]
            lead = n - self.BIT * (len(want) - 1)            # the first J is a little shorter or longer than a bit
            assert 0 < lead - self.BIT + 5 < 10, f"{n} clocks for {len(want)} symbols"
            for i, s in enumerate(want):
                a = t + (lead + self.BIT * (i - 1) if i else 0)
                cell = {x[:2] for x in self.line[a:t + lead + self.BIT * i]}
                assert cell == {LINES[s]}, f"symbol {i} of {len(want)} is {cell}, not {s}"
        ends = [i for i in range(1, len(self.line)) if self.line[i - 1][:2] == (0, 0) != self.line[i][:2]]
        for (t, _), before in ((s, max((i for i in ends if i <= s[0]), default=None)) for s in spans):
            first = next(i for i in range(t, len(self.line)) if self.line[i][:2] != (0, 1))
            assert before is None or first - before >= 2 * self.BIT, "less than two bits of J between packets"
        got = self.reports()
        if self.deaf is None:
            assert len(got) == len(self.expected), (got, self.expected)
            for g, w in zip(got, self.expected):
                assert g == w or (w[0] is None and not g[1]), (g, w)
        else:
            first, last = min(self.deaf), max(self.deaf)
            tail = self.expected[last + 1:]
            assert got[:first] == self.expected[:first] and tail and got[-len(tail):] == tail, (got, self.expected)
            assert all(g in self.expected if g[1] else any(d[:len(g[0])] == g[0] for d, _ in self.expected) for g in got), (got, self.expected)
            if self.full:
                assert got == self.expected[:last + 1] + [([], False)] + tail, (got, self.expected)
            if sum(2 * len(d) + 1 for d, _ in self.expected[first:last + 1]) <= 8:        # it all fits into the FIFO
                assert got == self.expected, (got, self.expected)
            else:
                assert any(not ok for _, ok in got), (got, self.expected)


def usb_packets(rng, who, n, longest=8):
    """Every kind of packet, long rows of ones, and stuffed bits before the EOP."""
    out = [(rng.choice((OUT, IN, SETUP)), [0xFF, 0x07]), (DATA1, [0xFF] * longest), (DATA0, []), (ACK, []), (DATA0, usb_ends_with_six_ones(rng)),
           (IN, [rng.getrandbits(8), rng.getrandbits(3)]), (NAK, []), (DATA1, [0x00, 0x7E, 0x3F, 0xFC][:longest])]
    while len(out) < n:
        out.append((rng.choice((DATA0, DATA1)), [rng.choice((0xFF, rng.getrandbits(8))) for _ in range(rng.randrange(longest + 1))]))
    rng.shuffle(out)
    return [(who, "good", *p) for p in out[:n]]


def usb_mix(seed):
    rng = random.Random(f"mix-{seed}")
    plan = usb_packets(rng, "chip", 8) + usb_packets(rng, "dev", 8) + [("chip", "eop", None, ()), ("dev", "eop", None, ())]
    rng.shuffle(plan)
    return plan


def usb_no_change(poly, n):
    """n bytes that take a CRC register, shifted right, from 1 to 1."""
    for v in range(1, 1 << 8 * n):
        r = 1
        for i in range(8 * n):
            r = r >> 1 ^ (poly if (r ^ v >> i) & 1 else 0)
        if r == 1:
            return list(v.to_bytes(n, "little"))
    raise ValueError("there are none")


def usb_after_keep_alives(seed):
    """Packets with half a SYNC, each after an EOP alone: together they begin at every phase of a timer that has run since the EOP."""
    rng = random.Random(f"alive-{seed}")
    return [p for _ in range(46) for p in (("dev", "eop", None, ()), ("dev", "good", rng.choice((ACK, NAK, STALL)), ()))]


def usb_quiet_token(pid):
    """A token without 0001 behind its PID, the EOP included, which reads as 010 or 110: after a pause it cannot be taken for a SYNC."""
    for v in range(1, 1 << 11):
        p = [v & 255, v >> 8]
        if "0001" not in "".join(map(str, usb_bits(pid, p)[8:])) + "010":
            return p
    raise ValueError("there is none")


JOINED = ("dev", "joined", DATA0, [0xFF, 0x80, 0x7F, 0xFE, 0, 0, 0, 1])


def usb_faults(seed):
    rng = random.Random(f"faults-{seed}")
    data = [rng.getrandbits(8) for _ in range(4)]
    bad = [("dev", "crc", DATA0, data), ("dev", "crc", IN, [0x15, 2]), ("dev", "long", ACK, ()), ("dev", "cut", DATA1, data), ("dev", "cut", ACK, ()),
           ("dev", "stuff", DATA0, [1, 0xFF, 0xFF, 3]), ("dev", "none", None, ()), ("dev", "long", DATA1, data), ("dev", "cut", SETUP, [0x81, 5])]
    rng.shuffle(bad)
    good = usb_packets(rng, "dev", len(bad), 4)
    bad += [("dev", "last", DATA1, usb_ends_with_six_ones(rng)), ("dev", "odd", DATA0, ())]
    good += usb_packets(rng, "dev", 2, 4)
    # bytes after a handshake with which a CRC register that began with 1 gets back to 1: with the polynomial of the packet before
    after = [("dev", "good", IN, [0x15, 2]), ("dev", "wrong", ACK, usb_no_change(0x14, 1)), ("dev", "good", DATA0, [1]),
             ("dev", "wrong", ACK, usb_no_change(0xA001, 2)), ("dev", "wrong", ACK, usb_no_change(0xFFFF, 2))]
    return [("dev", ("joined", "ones")[seed & 1], *JOINED[2:])] + [p for pair in zip(bad, good) for p in pair] + after


# ================================================================== the race of the rules
def textbook_crc(bits, crc):
    """The bits of a CRC in the order of the wire, by the textbook: the highest power first, in a register that shifts left."""
    if not crc:
        return []
    name, *how = crc.split("+")
    width, poly = {"crc5": (5, 0x05), "crc8": (8, 0x07), "crc15": (15, 0x4599), "crc16": (16, 0x1021)}[name]
    r = (1 << width) - 1 if "ones" in how else 0
    for b in bits:
        r = (r << 1 ^ (poly if (r >> width - 1 ^ b) & 1 else 0)) & (1 << width) - 1
    return [(r >> i & 1) ^ ("inv" in how) for i in range(width - 1, -1, -1)]


def in_order(data, rule, bits=0):
    bits = bits or rule.bits
    return [b >> i & 1 for b in data for i in (range(bits - 1, -1, -1) if rule.msb else range(bits))]


class Talk:
    """One device that sends objects by a rule: its lines as changes [(time, pin, level)], and which bytes they carry.  Written from the protocols."""

    def __init__(self, rng, rule, objects, start, error=0.0, jitter=0.0, gap=(0, 3), damage=0.0, clean=0, cpol=0, glitch=0.0):
        """damage: so many of the objects are broken, but none of the last `clean` ones.  glitch: a short pulse before so many words of a UART."""
        self.rule, self.objects, self.out, self.bad = rule, objects, [], []
        self.rng, self.jitter, self.glitch = rng, jitter, glitch
        self.unit = float(rule.clocks) / (1 + error)
        pin = {r: [i for i, p in enumerate(rule.pins) if p == r] for r in ("data", "clock", "frame")}
        self.data, self.clock, self.frame = pin["data"], pin["clock"], pin["frame"]
        self.cpol, self.t, self.level = cpol, start, {}
        self.rest = {p: 1 ^ rule.datainv for p in self.data} | {p: cpol ^ rule.clkinv for p in self.clock} | {p: 1 for p in self.frame}
        if rule.code == "manchester":
            self.rest = {p: 0 for p in self.data}
        if rule.mode == "differential":
            self.rest[self.data[1]] ^= 1
        for p, v in self.rest.items():
            self._to([p], v)
        self.t += 12 * self.unit
        self.starts = []
        for i, data in enumerate(objects):
            self.starts.append(self.t)
            broken = i < len(objects) - clean and rng.random() < damage or bool(damage) and i == len(objects) - clean - 1      # the last one of them always
            self.bad += [i] * broken
            (self._clocked if rule.mode == "clocked" else self._burst if rule.code == "manchester" else self._uart)(data, broken)
            self.t += rng.uniform(*gap) * self.unit * (rng.random() < .5 or rule.code == "manchester" or rule.mode == "clocked")
        self.end = self.t

    def _to(self, pins, v):
        for i, p in enumerate(pins):
            v = v ^ (i == 1 and self.rule.mode == "differential")
            if self.level.get(p) != v:
                self.level[p] = v
                self.out.append((self.t + self.rng.uniform(-self.jitter, self.jitter), p, v))

    def _uart(self, data, broken):
        """broken: the stop bit of one word is low."""
        wrong = self.rng.randrange(len(data)) if broken else None
        for i, b in enumerate(data):
            if self.rng.random() < self.glitch:
                for v, units in (0, .3), (1, 2):
                    self._to(self.data, v ^ self.rule.datainv)
                    self.t += units * self.unit
            for v in [0, *in_order([b], self.rule), int(i != wrong)]:
                self._to(self.data, v ^ self.rule.datainv)
                self.t += self.unit
            if i == wrong:
                self._to(self.data, 1 ^ self.rule.datainv)
                self.t += 12 * self.unit

    def _clocked(self, data, broken):
        """The data change half a clock before the edge that takes them.  broken: the frame ends inside a word."""
        bits = in_order(data, self.rule)
        bits = bits[:-self.rng.randrange(1, self.rule.bits)] if broken else bits
        self._to(self.frame, 0)
        self.t += 2 * self.unit
        for b in bits:
            self._to(self.clock, 0 ^ self.rule.clkinv)
            self._to(self.data, b ^ self.rule.datainv)
            self.t += self.unit
            self._to(self.clock, 1 ^ self.rule.clkinv)
            self.t += self.unit
        self._to(self.clock, self.cpol ^ self.rule.clkinv)
        self.t += 2 * self.unit
        self._to(self.frame, 1)
        self.t += 8 * self.unit

    def _burst(self, data, broken):
        """Manchester: preamble, sync header, data, CRC, and the end of the signal.  broken: one bit is wrong."""
        body = in_order(data, self.rule)
        body += textbook_crc(body, self.rule.crc)
        if broken:
            body[self.rng.randrange(len(body))] ^= 1
        for b in [1, 0] * 6 + in_order([self.rule.sync], self.rule, 8) + body:
            for v in 1 - b, b:
                self._to(self.data, v ^ self.rule.datainv)
                self.t += self.unit
        self._to(self.data, 1)
        self.t += 5 * self.unit
        self._to(self.data, 0)
        self.t += 30 * self.unit


def has_a_reason(frame):
    """docs/ISA.md, section 7: a frame without a payload is the last one of its lane or says that bytes were lost, and one with more than one object has two bytes or says so.  Proven: formal/told_props.sv."""
    return frame.lost or len(frame.payload) >= (2 if frame.merged else 0 if frame.lost_lead else 1)


def out_of_turn(frames):
    """The first of these frames that does not belong where it is, or None.  docs/ISA.md, section 7: a lead is a frame with bit 0, others of the same lane, slot, DO_ID and mode without it, and one with bit 1; and only then the next lead
    begins.  Bits 0 and 1 can be in one frame.  Only for the frames of one race, from its beginning on.  Proven: formal/leads_props.sv."""
    now = None
    for f in frames:
        who = f.lane, f.slot, f.do_id, f.mode
        if f.won != (now is None) or now not in (None, who):
            return f
        now = None if f.lost_lead else who
    return None


class Race(Scenario):
    """examples/race.s: one device after the other on ui0 to ui3, each with another protocol, and what comes out of uo6.

    talks: [(slot whose rule the device follows, or a Rule that is in no slot; keywords of Talk)], and besides them
        wire    the device sends by this rule, although it is that slot that has to win
        pause   clocks behind it; a negative number lets the next device begin earlier
        latest  so many bytes may be lost before the chip has found the rules
        flawless   no word may be called bad
        strict  nothing else may come out but the last words that the slot has made of the signal before
    bit: clocks per bit of uo6."""
    before_clocks = 60
    limit = 3_000_000
    LEARNED = 0                                # the DO_ID of slot 7

    def __init__(self, rules, talks, seed=0, auto=1, lost_ok=False, bit=20, start=50.0):
        super().__init__([("race.s", {"AUTO": "RACE_AUTO" if auto else 0})], seed)
        self.rules, self.lost_ok, self.BIT = rules, lost_ok, bit
        t, self.talks, events = start, [], []
        self.rest = [1] * 4
        for who, kw in talks:
            kw = dict(kw)
            pause, latest, wire, strict = kw.pop("pause", 4000), kw.pop("latest", None), kw.pop("wire", None), kw.pop("strict", False)
            flawless = kw.pop("flawless", False)
            talk = Talk(self.rng, wire or (who if isinstance(who, Rule) else rules[who]), kw.pop("objects"), t, **kw)
            talk.latest, talk.strict, talk.flawless = latest, strict, flawless
            talk.slot = 7 if isinstance(who, Rule) else who
            events += talk.out
            t = talk.end + pause
            self.talks.append(talk)
        self.events, self.end = deque(sorted(events)), t
        self.idle = (0xF0 | sum(v << i for i, v in enumerate(self.rest)), 0xFF)
        self.levels, self.line = list(self.rest), []

    def before(self):
        src = [f"sput baud, {self.BIT - 1}"]
        for slot, rule in self.rules.items():
            words = rule.words()
            src += [f"sput race, RACE_SLOT | {slot} << 8"] + [f"sput {name}, {w}" for name, w in zip(("rule_d", "rule_n", "rule_line", "rule_frame"), words)]
        if self.LEARNED:
            src += ["sput race, RACE_SLOT | 7 << 8", f"sput rule_n, {self.LEARNED} << 8"]
        return asm.assemble("\n".join(src + ["halt"])).words[0]

    def wires(self, uo, uio, oe):
        self.line.append(uo >> 6 & 1)
        assert not uo & 0x3F and not oe, "it only listens"
        while self.events and self.events[0][0] < self.c + 1:
            _, p, v = self.events.popleft()
            self.levels[p] = v
        return sum(v << i for i, v in enumerate(self.levels)) | self.rng.getrandbits(4) << 4, self.rng.getrandbits(8)

    def finished(self):
        return self.c > self.end + 12_000 and all(self.line[-11 * self.BIT:])

    def frames(self):
        got, starts = uart_decode(self.line[self.line.index(1):], self.BIT)
        assert all(abs((b - a) / self.BIT - round((b - a) / self.BIT)) < 1e-6 or b - a > 10 * self.BIT for a, b in zip(starts, starts[1:]))
        parser = Parser()
        out = parser.feed(bytes(got))
        assert not parser.skipped and not parser.damaged and not parser.buf, "something on uo6 is no frame"
        assert all(map(has_a_reason, out)), f"a frame without a reason: {next(f for f in out if not has_a_reason(f))}"
        assert out_of_turn(out) is None, f"a frame in the middle of another lead: {out_of_turn(out)}"
        return out

    @staticmethod
    def follow(got, sent):
        """How many bytes were sent before the first one that has come out, how many holes there are behind it, and how many other bytes have come out before.
        Backwards from the end."""
        i, k, holes = len(got), len(sent), 0
        while got[:i][-6:] != sent[:k][-6:]:       # behind the end there may be what the next device has sent
            i -= 1
        while i and k:
            if got[i - 1] == sent[k - 1]:
                i, k = i - 1, k - 1
                continue
            piece = got[max(i - 4, 0):i]           # four bytes in a row are no accident
            at = sent.rfind(piece, 0, k)
            if len(piece) < 4 or at < 0:
                break
            k, holes = at + 4, holes + 1
        return k, holes, i

    first = None                               # it has to be this byte

    def check(self, e):
        frames, leading = self.frames(), None
        # A frame that is older than the one in front of it, by a microsecond, puts the clock of the parser 65 ms ahead: then it is later than the chip itself.  formal/order_props.sv
        assert not frames or frames[-1].time <= e.race.now_long, f"the time goes back on uo6: {[f.ts for f in frames]}"
        reigns = []                            # what came out between a won and a lost lead
        for f in frames:
            if f.won:
                assert leading is None, "two leaders"
                leading = [f.slot, [], []]
                reigns.append(leading)
            assert leading and f.slot == leading[0], "a frame of a lane that does not lead"
            leading[1].append(f)
            leading[2] += f.payload
            if f.lost_lead:
                leading = None
        self.reigns = reigns
        for t in self.talks:
            t.sent = [b for i, o in enumerate(t.objects) if i not in t.bad for b in o]
            mine = [r for r in reigns if r[0] == t.slot and any(t.sent[-6:] == r[2][i:i + 6] for i in range(len(r[2]) - 5))]
            assert mine, f"slot {t.slot} has never led to the end of its device: {[(r[0], len(r[2]), len(t.sent)) for r in reigns]}"
            t.reign = mine[0]
            got = bytes(mine[0][2])
            t.missed, holes, strange = self.follow(got, bytes(t.sent))
            assert not t.strict or strange <= 14, f"{strange} bytes that nobody has sent: {got.hex()} {bytes(t.sent).hex()}"
            assert holes <= sum(f.lost for f in mine[0][1]), f"a hole in the data of slot {t.slot} that no frame admits: {got.hex()} {bytes(t.sent).hex()}"
            assert t.latest is None or t.missed <= t.latest, f"the first {t.missed} bytes for slot {t.slot} are lost"
            assert self.first is None or (t.missed, strange) == (self.first, 0), f"{t.missed} bytes missing, {strange} strange ones"
            assert not t.flawless or not any(f.errors for f in mine[0][1]), 'a good word was called bad'
            rule = self.rules.get(t.slot)
            assert all(f.do_id == (rule.do_id if rule else self.LEARNED) and (self.lost_ok or f.won or not f.lost) for f in mine[0][1]), 'lost bytes, or a wrong DO_ID'


class Rules(Scenario):
    """examples/rules.s: what the host sends is in the dictionary afterwards."""

    def __init__(self, seed=0, **kw):
        super().__init__([("rules.s", {"BIT": 7})], seed, **kw)
        self.slots = self.rng.sample(range(8), 5)
        self.want = {s: [self.rng.getrandbits(16) for _ in range(4)] for s in self.slots}
        for s in self.slots:
            self.to_chip[0] += bytes([s]) + b"".join(w.to_bytes(2, "little") for w in self.want[s])

    def wires(self, uo, uio, oe):
        return self.rng.getrandbits(8), self.rng.getrandbits(8)

    def observe(self, e):
        super().observe(e)
        self.empty = e.tx[0].empty

    def finished(self):
        return not self.to_chip[0] and self.empty

    def check(self, e):
        assert not e.out | e.oe and e.rules.slots == [self.want.get(s, [0] * 4) for s in range(8)] and e.race.baud == 6 and not e.race.on


def race_mix(seed):
    """Four protocols, one after the other on the same pins."""
    rng = random.Random(f"mix-{seed}")

    def some(n, size=1):
        return [[rng.getrandbits(8) for _ in range(size)] for _ in range(n)]
    rules = {0: Rule(16.04, ("data",), 0x10), 2: Rule(32.08, ("data",), 0x11), 1: Rule(10, ("clock", "data", "frame"), 0x12, "clocked", msb=bool(seed & 1)),
             3: Rule(9, ("-", "-", "data"), 0x13, code="manchester", sync=0xD5, crc="crc16+ones+inv"), 5: Rule(9.3, ("data",), 0x14, code="manchester", sync=0x3A, crc="crc8", msb=True)}
    order = [(0, some(30)), (1, some(24, 3)), (3, some(12, 5)), (0, some(120)), (5, some(30, 2)), (2, some(60))]
    return Race(rules, [(s, dict(objects=o, jitter=.4, cpol=rng.getrandbits(1))) for s, o in order], seed, bit=7)


def race_hot(seed, pause):
    """The bit rate changes from one word to the next, or in the middle of a line that never rests."""
    rng = random.Random(f"hot-{seed}")
    rules = {0: Rule(21.3, ("-", "data"), 1), 1: Rule(33.9, ("-", "data"), 2)}
    return Race(rules, [(s, dict(objects=[[rng.getrandbits(8)] for _ in range(45)], pause=pause, gap=(0, 1), latest=4)) for s in (1, 0, 1)], seed, bit=8)


def race_unknown(seed, inverted=False, clocked=False, known=True):
    """Nothing in the dictionary fits: the learner has to find the rules.  The second try is with inverted data."""
    rng = random.Random(f"unknown-{seed}")
    rules = {4: Rule(77, ("-", "-", "data"), 9)} if known else {}
    if clocked:                            # an inverted clock cannot be told from this: the words are as whole at the other edge
        rule, objects = Rule(11.7, ("data", "frame", "-", "clock"), mode="clocked", msb=True), [[rng.getrandbits(8) for _ in range(2)] for _ in range(60)]
    else:
        rule, objects = Rule(16.3, ("-", "-", "data"), datainv=inverted), [[rng.getrandbits(8)] for _ in range(300)]
    return Race(rules, [(rule, dict(objects=objects, gap=(0, 9)))], seed, bit=8)


def race_failover(seed):
    """The same words on two pins; then one of the wires breaks, and the other one takes over.  What it has kept covers the time until then."""
    rng = random.Random(f"failover-{seed}")
    a, b = Rule(26.04, ("data",), 0x31, "redundant"), Rule(26.04, ("-", "data"), 0x31, "redundant")
    both = Rule(26.04, ("data", "data"), mode="redundant")
    first, rest = ([[rng.choice((0x55, 0x5A, 0xA5, rng.getrandbits(8)))] for _ in range(n)] for n in (30, 60))
    return Race({0: a, 1: b}, [(0, dict(objects=first, wire=both, pause=0, gap=(0, 1))), (1, dict(objects=rest, gap=(0, 1), latest=0))], seed, lost_ok=True, bit=8)


def race_half_header(seed):
    """The last 6 bits of the CRC, the high level that ends a frame and one bit of silence are the sync header, 0x3A."""
    rng = random.Random(f"half-{seed}")
    rule = Rule(10, ("data",), 3, code="manchester", sync=0x3A, crc="crc8+ones", msb=True)

    def ends_like_it():
        while True:
            data = [rng.getrandbits(8) for _ in range(3)]
            if textbook_crc(in_order(data, rule), rule.crc)[2:] == [0, 0, 1, 1, 1, 0]:
                return data
    return Race({2: rule}, [(2, dict(objects=[ends_like_it() for _ in range(12)], flawless=True, latest=0))], seed, bit=8)


def race_middle(seed):
    """The chip starts in the middle of an SPI frame.  Between two words: the others of this frame are right.  Inside a word: nothing of this frame may count."""
    rng = random.Random(f"middle-{seed}")
    rule = Rule(10, ("clock", "data", "frame"), 3, "clocked", msb=bool(seed & 1))
    word = 16 * rule.clocks
    race = Race({1: rule}, [(1, dict(objects=[[rng.getrandbits(8) for _ in range(4)] for _ in range(8)], latest=4))], seed, bit=8, auto=0, start=-14 * rule.clocks - (1 + seed % 3) * word + 6 - (seed & 1) * 7 * rule.clocks)
    race.first = 4 if seed & 1 else 1 + seed % 3
    return race


def race_noise(seed):
    """Every tenth word is damaged: nothing of it may come out, and the lead must not be lost for long."""
    rng = random.Random(f"noise-{seed}")
    rules = {0: Rule(17, ("data",), 5, "differential", bits=7), 1: Rule(10, ("frame", "-", "data", "clock"), 6, "clocked", bits=5, msb=True, clkinv=True),
             3: Rule(9, ("data",), 7, code="manchester", sync=0xD5, crc="crc8+ones")}
    pair = Rule(17, ("data", "data"), mode="differential", bits=7)
    return Race(rules, [(0, dict(objects=[[rng.getrandbits(7)] for _ in range(70)], damage=.1, clean=25, wire=pair, glitch=.2, strict=True)),
                        (1, dict(objects=[[rng.getrandbits(5) for _ in range(rng.randrange(1, 9))] for _ in range(36)], damage=.12, clean=16, strict=True)),
                        (3, dict(objects=[[rng.getrandbits(8) for _ in range(rng.randrange(1, 9))] for _ in range(25)], damage=.15, clean=9, jitter=1.2, strict=True))], seed, auto=0, lost_ok=True, bit=4)


# ================================================================== from one protocol to another
class Listener:
    """What a receiver that knows the rule makes of lines that somebody else drives.  Written from the protocols, not from the programs: it takes the levels of all
    clocks and gives [(first clock, last clock, bytes)], and it checks that every symbol has its length."""

    def __init__(self, rule, slack=1.01):
        self.rule, self.unit, self.slack = rule, float(rule.clocks), slack
        self.pin = {r: [i for i, p in enumerate(rule.pins) if p == r] for r in ("data", "clock", "frame")}

    def level(self, w, role):
        p = self.pin[role][0]
        return w >> p & 1 ^ (self.rule.datainv if role == "data" else self.rule.clkinv if role == "clock" else 0)

    def words(self, bits):
        n = self.rule.bits
        assert len(bits) % n == 0, f"{len(bits)} bits are no whole number of words"
        return [sum(b << (n - 1 - k if self.rule.msb else k) for k, b in enumerate(bits[i:i + n])) for i in range(0, len(bits), n)]

    def symbol(self, clocks, what):
        """How many symbols that is."""
        k = round(clocks / self.unit)
        assert k and abs(clocks - k * self.unit) <= self.slack, f"{what} of {clocks} clocks, a symbol has {self.unit}"
        return k

    def decode(self, lines):
        for i, w in enumerate(lines):
            for p, r in enumerate(self.rule.pins):
                assert r != "-" or not w >> p & 1, "a pin without a role is high"
            if len(self.pin["data"]) == 2:
                a, b = (w >> p & 1 for p in self.pin["data"])
                assert a ^ b == (self.rule.mode == "differential"), f"clock {i}: the two data pins do not belong together"
        return (self._clocked if self.rule.mode == "clocked" else self._bursts if self.rule.code == "manchester" else self._uart)(lines)

    def _uart(self, lines):
        line, out, t, n = [self.level(w, "data") for w in lines], [], 0, self.rule.bits
        t = line.index(1)
        while 0 in line[t:]:
            t = line.index(0, t)
            if t + (n + 2) * self.unit > len(line):
                break
            for c in range(t + 1, int(t + (n + 1.5) * self.unit)):
                if line[c] != line[c - 1]:
                    self.symbol(c - t, "an edge after the start bit")
            s = [line[int(t + (i + .5) * self.unit)] for i in range(n + 2)]
            assert not s[0] and s[-1], "start and stop bit"
            assert not out or t - out[-1][0] >= (n + 2) * self.unit - self.slack, "the stop bit is too short"
            out.append((t, int(t + (n + 2) * self.unit), self.words(s[1:-1])))
            t = int(t + (n + 1.5) * self.unit)
        return out

    def _clocked(self, lines):
        out, bits, start, last, moved = [], None, 0, {"clock": 0, "data": 0}, 0
        old = {r: self.level(lines[0], r) for r in self.pin}
        for c, w in enumerate(lines):
            now = {r: self.level(w, r) for r in self.pin}
            if now["frame"] != old["frame"]:
                assert not now["clock"] and not old["clock"], "the clock has to rest when a frame begins or ends"
                if not now["frame"]:
                    assert not out or c - out[-1][1] >= 4 * self.unit, "the pause between two frames is too short"
                    bits, start = [], c
                else:
                    assert bits is None or not bits or c - last["clock"] >= self.unit - self.slack, "the frame ends too soon behind the clock"
                    out += [(start, c, self.words(bits))] if bits is not None else []
                    bits = None
            if now["clock"] != old["clock"] and bits is not None:
                assert c - max(last["clock"], start) >= self.unit - self.slack, "half a period is too short"
                if now["clock"]:
                    assert c - last["data"] >= self.unit - self.slack and now["data"] == old["data"], "setup time"
                    bits.append(now["data"])
                last["clock"] = c
            if now["data"] != old["data"]:
                assert not now["clock"], "the data change while the clock is high"
                last["data"] = c
            old = now
        return out

    def _bursts(self, lines):
        """Runs of one or two half bits; three or more are the end of a burst."""
        line, out, c = [self.level(w, "data") for w in lines], [], 0
        edges = [i for i in range(1, len(line)) if line[i] != line[i - 1]] + [len(line)]
        while c < len(edges) - 1:
            if not line[edges[c]]:                             # a burst begins with a rising edge from the level at rest
                c += 1
                continue
            halves, start = [], edges[c]
            while c < len(edges) - 1 and edges[c + 1] - edges[c] < 2.5 * self.unit:
                halves += [line[edges[c]]] * self.symbol(edges[c + 1] - edges[c], "a run")
                c += 1
            if len(halves) < 8:                                # the high level that begins and ends everything
                c += 1
                continue
            assert line[edges[c]] and edges[c + 1] - edges[c] > 4 * self.unit, "a burst ends with a high level"
            assert edges[c + 1] < len(line), "behind that the line rests low"
            end, halves = edges[c], halves + [1] * 2
            # the preamble says where the bits begin: every bit has two different halves
            halves = halves[1:] if any(halves[i] == halves[i + 1] for i in range(0, 14, 2)) else halves
            bits = []
            for a, b in zip(halves[::2], halves[1::2]):
                if a == b:
                    break
                bits.append(b)
            sync = in_order([self.rule.sync], self.rule, 8)
            at = next(i for i in range(6, len(bits)) if bits[i:i + 8] == sync) + 8
            assert all(a != b for a, b in zip(bits[:at - 8], bits[1:at - 8])), "the preamble"
            body, n = bits[at:], len(textbook_crc([0], self.rule.crc))
            if n:
                assert textbook_crc(body[:-n], self.rule.crc) == body[-n:], f"the CRC of {body}"
                body = body[:-n]
            out.append((start, end, self.words(body)))
            c += 1
        return out


class Bridge(Race):
    """race.s in thread 0 and bridge.s in thread 1: what the devices say by the rules of the even slots has to leave uo0 to uo3 by those of another one.

    to: [(slot, first clock for it)]; from the second one on the host says so.  whole: the objects stay whole, because both sides have frames.
    skip: so many objects may be missing at the beginning of a device.  quiet: slots by which nothing leaves.  wild: slots with rules that nobody has checked; what leaves by them is not judged.
    when: how the host chooses the moment for an order."""

    def __init__(self, rules, talks, to, seed=0, bit=8, skip=9, slack=1.01, when=None, quiet=(), wild=(), **kw):
        super().__init__(rules, talks, seed, auto=0, bit=bit, **kw)
        self.when, self.quiet, self.wild = when, quiet, wild
        for name, defines in (("race.s", {"BRIDGE": 1}), ("bridge.s", {"TO": to[0][0]})):
            for t, w in enumerate(words_of(name, defines)):
                self.words[t] = w or self.words[t]
        self.to, self.orders, self.skip, self.slack = to, deque(to[1:]), skip, slack
        self.limit = 300_000
        self.out, self.slot, self.spans = [], [], []

    def observe(self, e):
        super().observe(e)
        self.now = e.race.lane[1].slot if e.race.solo else None
        self.waits = e.race.bridge.level

    def host(self, e):
        if self.orders and self.c >= self.orders[0][1] and (not self.when or self.when(self, e)):
            self.to_chip[1].append(self.orders.popleft()[0])
        return super().host(e)

    def in_a_byte(self, e):
        """Away from slot 3, a UART on uo2: the first time just after an edge.  Later in the stop bit of a byte that came alone, when thread 1 has already seen that the bridge is empty."""
        if self.slot[-1] != 3:
            return True
        unit, line = float(self.rules[3].clocks), [w >> 2 & 1 for w in self.out]
        if len(self.orders) == len(self.to) - 1:
            return line[-1] != line[-2]
        start = len(line) - int(9 * unit + 8)
        return not self.waits and all(line[start - int(10 * unit):start]) and not line[start] and line[-1]

    def before_the_win(self, e):
        """The word is in the bridge with whose report the first words will cross."""
        return e.race.lane[0].score == 4 and e.race.bridge.new

    def wires(self, uo, uio, oe):
        self.out.append(uo & 15)
        self.slot.append(self.now)
        return super().wires(uo & 0x40, uio, oe)

    def finished(self):
        return super().finished() and not self.waits and not self.orders and len(set(self.out[-1500:])) == 1

    def check(self, e):
        super().check(e)
        got, b, strange = [], 0, False                           # all that has left, whatever the rules were
        for (slot, _), nxt in zip(self.to, [s for s, _ in self.to[1:]] + [None]):
            a = self.slot.index(slot, b)
            b = next((i for i in range(a, len(self.slot)) if self.slot[i] != slot), len(self.slot))
            assert nxt is None or self.slot[b] == nxt
            before, strange = strange, slot in self.wild
            if strange:
                continue
            if slot not in self.rules or slot in self.quiet:     # an empty one, or the host was faster than the device
                assert len(set(self.out[a + 3:b])) == 1, "nothing can leave by an empty slot"
                continue
            ears = Listener(self.rules[slot], self.slack)
            assert not got or before or self.rules[got[-1][3]].code == "manchester" or ears.level(self.out[a], "data"), "a change begins with the level at rest"
            part = ears.decode(self.out[a:b])
            self.spans.append((slot, len(part)))
            got += [(a + s, a + t, data, slot) for s, t, data in part]
        assert all(n for _, n in (self.spans[-1:] if self.wild else self.spans)), self.spans
        at, self.missing, self.after = 0, [], []
        for t in self.talks:
            sent = [o for i, o in enumerate(t.objects) if i not in t.bad]
            to = [self.rules[s] for s, _ in self.to if s in self.rules and s not in self.quiet]
            mask = min((1 << r.bits) - 1 for r in to)
            framed = [self.rules[t.slot].mode == "clocked" or self.rules[t.slot].code == "manchester"]
            frames = [g[2] for g in got]
            if framed[0] and all(r.mode == "clocked" or r.code == "manchester" for r in to):
                want = [[b & mask for b in o] for o in sent]
                mine = [i for i in range(at, len(frames)) if frames[i] == want[-1]]
                assert mine, f"the last object of slot {t.slot} has not left the chip: {frames[at:][:4]} {want[-1]}"
                end = mine[-1]
                n = next((k for k in range(len(want)) if k > end - at or frames[end - k] != want[-1 - k]), len(want))
            else:
                want, flat = bytes(b & mask for o in sent for b in o), bytes(b for f in frames[at:] for b in f)
                n = next(k for k in range(len(want), -1, -1) if want[len(want) - k:] in flat)
                assert n >= 4, f"nothing of slot {t.slot} has left the chip: {flat.hex()} {want.hex()}"
                end = at + next(i for i, _ in enumerate(frames[at:]) if want[len(want) - n:] in bytes(b for f in frames[at:at + i + 1] for b in f))
            self.missing.append(len(want) - n)
            assert len(want) - n <= self.skip, f"slot {t.slot}: {len(want) - n} of {len(want)} are missing"
            self.after.append(got[end][1] - t.end)
            at = end + 1
        rest = [f[2] for f in got[at:]]
        assert not rest, f"nobody has sent {rest}"


UART_8, SPI_IN = ("data",), ("clock", "data", "frame")


def bridge_rules():
    return {0: Rule(26.04, ("data",), 0x10), 2: Rule(12, SPI_IN, 0x11, "clocked", msb=True), 4: Rule(10, ("-", "data"), 0x12, code="manchester", sync=0xD5, crc="crc16+ones+inv"),
            1: Rule(20, ("frame", "clock", "data"), 0x20, "clocked", msb=True, clkinv=True), 3: Rule(17.4, ("-", "-", "data", "data"), 0x21, "differential"),
            5: Rule(9.5, ("-", "data"), 0x22, code="manchester", sync=0x3A, crc="crc8", msb=True), 7: Rule(9, ("data",), 0x23, code="manchester", sync=0xD5, crc="crc16+ones+inv")}


def bridge_pair(seed, slot, to, n=24, size=1, gap=(0, 9), other=None, **kw):
    """One device, one other protocol.  other: a rule for that slot instead of the usual one."""
    rng, rules = random.Random(f"pair-{seed}-{slot}-{to}"), bridge_rules()
    rules[to] = other or rules[to]
    objects = [[rng.getrandbits(8) for _ in range(rng.randrange(1, size + 1))] for _ in range(n)]
    return Bridge(rules, [(slot, dict(objects=objects, gap=gap, jitter=.3))], [(to, 0)], seed, **kw)


def bridge_hot(seed):
    """The device changes its protocol twice, and the host changes the other side in the middle: nobody stops, and nobody loads a program."""
    rng, rules = random.Random(f"bridge-hot-{seed}"), bridge_rules()

    def some(n, size):
        return [[rng.getrandbits(8) for _ in range(rng.randrange(1, size + 1))] for _ in range(n)]
    talks = [(0, dict(objects=some(60, 1), gap=(25, 40))), (2, dict(objects=some(30, 5), gap=(20, 60))), (4, dict(objects=some(30, 5), gap=(20, 60)))]
    return Bridge(rules, talks, [(1, 0), (5, 26_000 + 1000 * seed), (3, 48_000)], seed, skip=70)


def bridge_away(seed):
    """The host changes the other side while bytes of a UART leave: in the middle of one, and twice in a stop bit."""
    rng = random.Random(f"bridge-away-{seed}")
    objects = [[rng.getrandbits(8) for _ in range(rng.randrange(1, 4))] for _ in range(60)]
    return Bridge(bridge_rules(), [(2, dict(objects=objects, gap=(40, 60)))], [(3, 0)] + [(s, 14_000 + 4111 * i + 37 * seed) for i, s in enumerate((1, 3, 7, 3, 1))], seed, skip=18, when=Bridge.in_a_byte)


def bridge_empty(seed):
    """The host names slots without a rule, at the beginning and later, while the device goes on."""
    rng = random.Random(f"bridge-empty-{seed}")
    objects = [[rng.getrandbits(8) for _ in range(rng.randrange(1, 4))] for _ in range(60)]
    return Bridge(bridge_rules(), [(2, dict(objects=objects, gap=(40, 60)))], [(6, 0), (3, 12_000 + 37 * seed), (6, 26_000), (1, 40_000)], seed, skip=100)


class NoTicks(Rule):
    """A rule without a rate, which toolchain/rules.py never makes.  If n is 0 the slot is not empty, and its time base stands still; if d is 0 it is empty, whatever
    its other words say."""
    zero = "n"

    def words(self):
        d, n, line, frame = super().words()
        return [d, n & 0xFF00, line, frame] if self.zero == "n" else [0, n, line, frame]


def bridge_no_ticks(seed):
    """The host names slots whose rate is 0, at the beginning and later.  Nothing can leave by them, but thread 1 still has to take the next order."""
    rng, rules = random.Random(f"bridge-no-ticks-{seed}"), bridge_rules()
    for slot in (1, 5):
        rules[slot] = NoTicks(**vars(rules[slot]))
    rules[5].zero = "d"
    objects = [[rng.getrandbits(8) for _ in range(rng.randrange(1, 4))] for _ in range(60)]
    return Bridge(rules, [(2, dict(objects=objects, gap=(40, 60)))], [(5, 0), (3, 12_000 + 37 * seed), (1, 26_000), (7, 40_000)], seed, skip=100, quiet=(1, 5))


def bridge_slow(seed):
    """From a very slow line that has been idle for long to a fast one, just before the first words: nothing of the slow period may be left."""
    rng, rules = random.Random(f"bridge-slow-{seed}"), bridge_rules()
    rules[1] = Rule(20_000, ("data",), 0x20)
    objects = [[rng.getrandbits(8)] for _ in range(30)]
    return Bridge(rules, [(2, dict(objects=objects, gap=(20, 30)))], [(1, 0), (3, 20_000)], seed, quiet=(1,), start=33_000 + 1500 * seed, when=Bridge.before_the_win)


# ================================================================== a relay in a clocked link
def x25(bits):
    """CRC-16/X.25 as the bits that follow the data on the wire."""
    r = 0xFFFF
    for b in bits:
        r = (r << 1 ^ (0x1021 if r >> 15 ^ b else 0)) & 0xFFFF
    return [(r ^ 0xFFFF) >> i & 1 for i in range(15, -1, -1)]


def msb_first(data):
    return [b >> i & 1 for b in data for i in range(7, -1, -1)]


class Relay(Scenario):
    """The two neighbours of examples/inline_stamp_relay.s.  frames: (kind, bytes of payload).  Kinds: good, crc (one bit is wrong), cut (the last 1 to 7 bits are
    missing), short (whole bytes are missing), bare (only a CRC), empty (no clock at all), joined (it began before the chip was started), flood (as it comes:
    whole or damaged), odd (the CRC is right, but the payload has 1 to 7 bits more), stuck (as cut, and the clock stays high until the next frame).  half: half a period of the clock that comes in; gap: clocks between two frames; out: the rate of the clock that goes out."""

    def __init__(self, frames, half=8.0, gap=700, out=5_000_000, jitter=0.0, seed=0, **kw):
        super().__init__([("inline_stamp_relay.s", {"RATE": out})], seed, **kw)
        rng, self.half, self.unit = self.rng, half, CLK / out / 2
        ev, t, self.sent = [], 40.0 + rng.random() * 20, []
        for kind, n in frames:
            data = [rng.getrandbits(8) for _ in range(n)]
            bits = msb_first(data) + x25(msb_first(data)) if kind != "empty" else []
            if kind == "crc":
                bits[rng.randrange(len(bits))] ^= 1
            if kind == "odd":
                bits = msb_first(data) + [rng.getrandbits(1) for _ in range(rng.randrange(1, 8))]
                bits += x25(bits)
            if kind in ("cut", "stuck"):
                del bits[len(bits) - rng.randrange(1, 8):]
            if kind == "short":
                del bits[len(bits) - 8 * rng.randrange(1, max(n, 2)):]
            if kind == "joined":
                t = -half * rng.randrange(20, 2 * len(bits) - 40)
            start = t
            ev.append((t, 2, 0))
            for b in bits:
                ev += [(t + rng.random() * jitter, 0, b), (t + half + rng.random() * jitter, 1, 1), (t + 2 * half, 1, 0)]
                t += 2 * half
            if kind == "stuck":
                ev[-1] = (t + half + gap - 20, 1, 0)
            t += half
            ev.append((t, 2, 1))
            whole = [sum(b << 7 - k for k, b in enumerate(bits[i:i + 8])) for i in range(0, len(bits) - 7, 8)]
            if kind != "joined" and len(whole) > 2:
                self.sent.append((kind, start, t, whole[:-2]))
            t += gap
        self.end, self.ev, self.pins = t, deque(sorted(ev, key=lambda x: x[0])), [1, 0, 1]
        self._move(0)
        self.idle = (self._ui(), 0xFF)
        self.line = []
        self.crowd = gap < 1000 and all(k == "flood" for k, _ in frames)
        self.limit = 400_000

    def _ui(self):
        return 0xF8 | self.pins[2] << 2 | self.pins[1] << 1 | self.pins[0]

    def _move(self, t):
        while self.ev and self.ev[0][0] < t:
            _, p, v = self.ev.popleft()
            self.pins[p] = v

    def wires(self, uo, uio, oe):
        assert not oe and not uo & 0xF8
        self.line.append(uo)
        self._move(self.c + 1)
        return self._ui(), 0xFF

    def finished(self):
        return self.c > self.end and all(w >> 2 & 1 for w in self.line[-1500:])

    def check(self, e):
        rule = Rule(self.unit, ("data", "clock", "frame"), 1, "clocked", msb=True)
        got = Listener(rule).decode(self.line)
        if self.crowd:                                           # frames may be missing, but what looks intact is
            left = iter([d for *_, d in self.sent])
            good = [out[:-4] for _, _, out in got if x25(msb_first(out[:-2])) == msb_first(out[-2:])]
            assert all(g in left for g in good) and len(good) >= 2 and len(got) < len(self.sent), (good, self.sent)
            return
        assert len(got) == len(self.sent), f"{len(got)} frames came out, {len(self.sent)} went in"
        self.poisoned, low, high, before = 0, -1e9, 1e9, 0
        for (kind, start, end, data), (a, b, out) in zip(self.sent, got):
            intact = x25(msb_first(out[:-2])) == msb_first(out[-2:])
            assert len(out) >= 4
            stamp = out[-4] << 8 | out[-3]
            if kind == "flood":
                self.poisoned += not intact
                assert not intact or out[:-4] == data, "a frame with a hole looks intact"
                continue
            assert intact == (kind == "good"), f"{kind}: {bytes(out).hex()}"
            if not intact:
                want = [1 - b for b in x25(msb_first(out[:-2]))]
                assert msb_first(out[-2:]) == want, "a poisoned CRC is the inverse of the right one"
            assert out[:-4] == data, f"{kind}: {bytes(out).hex()} instead of {bytes(data).hex()} and four bytes"
            assert a < max(start + 3 * 16 * self.half, before + 6 * self.unit) + 60, "it has waited for more than three bytes"
            before = b
            assert b < max(end, a + len(out) * (16 * self.unit + 20)) + 5 * 16 * self.unit + 300, "the end of the frame has to come soon"
            low, high = max(low, 60 * stamp - start - 6), min(high, 60 * stamp + 60 - start)       # one phase of the microseconds has to explain all of them
            assert low < high, "the time of its arrival"
        assert self.from_chip == [[], []] and e.race.bridge.level == 0


def relay_flood(seed):
    """What comes in is three times as fast as what can go out."""
    return Relay([("flood", 60), ("good", 9), ("flood", 45), ("good", 3)], 8, 30_000, 1_200_000, seed=seed)


# ================================================================== CAN
def can_crc(bits):
    r = 0
    for b in bits:
        r = (r << 1 ^ (0x4599 if r >> 14 ^ b else 0)) & 0x7FFF
    return [r >> i & 1 for i in range(14, -1, -1)]


def can_bits(ident, data=(), ext=False, rtr=False, dlc=None):
    """From SOF to the last bit of the data."""
    def f(v, n):
        return [v >> i & 1 for i in range(n - 1, -1, -1)]
    dlc = len(data) if dlc is None else dlc
    head = [0] + f(ident >> 18, 11) + [1, 1] + f(ident & 0x3FFFF, 18) + [int(rtr), 0, 0] if ext else [0] + f(ident, 11) + [int(rtr), 0, 0]
    return head + f(dlc, 4) + msb_first(data)


def can_length(bits):
    """How many bits there are before the CRC, or None if that is not known yet."""
    at = 35 if len(bits) > 13 and bits[13] else 15
    if len(bits) < at + 4:
        return None
    dlc = int("".join(map(str, bits[at:at + 4])), 2)
    return at + 4 + (0 if bits[at - 3] else 8 * min(dlc, 8))


class CanNode:
    """Another node on the bus: it sends, takes part in the arbitration, checks everything that it receives, and acknowledges it.  log: (what, bits)"""

    def __init__(self, bit, sample=.8, acks=True):
        self.bit, self.sample, self.acks = bit, sample, acks
        self.queue, self.log = deque(), []
        self.out, self.old, self.high, self.busy, self.sending, self.raw = 1, 1, 0, False, None, []
        self.t0, self.sampled, self.ended, self.moved = 0.0, True, -1e9, 0

    def _begin(self, t):
        self.busy, self.bits, self.raw, self.phase, self.t0, self.sampled, self.high = True, [], [], "stuffed", t, False, 0
        self.stuffed, self.lost, self.acked = False, False, None
        self.next_out = 0

    def _drive(self):
        """The level for the bit that begins now."""
        if self.phase == "stuffed" and self.sending:
            kind, bits = self.sending[:2]
            if len(self.raw) >= 5 and len(set(self.raw[-5:])) == 1:
                wrong = kind == "stuff" and len(self.bits) > 22 or kind == "tail" and len(self.bits) == len(bits) + 15
                return self.raw[-1] if wrong else 1 - self.raw[-1]
            n = len(self.bits)
            whole = bits + (can_crc(bits) if kind != "crc" else [b ^ 1 for b in can_crc(bits)])
            return whole[n] if n < len(whole) else 1
        if self.phase == "delimiter" and self.sending and self.sending[0] == "form":
            return 0
        return int(not (self.phase == "ack" and not self.sending and self.good and self.acks))

    def step(self, t, level):
        """One clock: the level of the bus before it.  Gives back what this node drives."""
        fell, moved, self.old = self.old and not level, self.old != level, level
        self.moved = t - 1 if moved else self.moved
        if not self.busy:
            if fell and self.high >= 9.5 * self.bit:
                assert t - 1 - self.ended > 3.1 * self.bit, "less than three bits between two frames"
                self.sending = None
                self._begin(t - 1)
            elif self.queue and self.high >= 11 * self.bit + 2 and self.queue[0][2] <= t:
                self.sending = self.queue.popleft()
                self._begin(t)
                self.out = 0
            self.high = self.high + 1 if level else 0
            return self.out
        if fell and self.out and abs(self.t0 - (t - 1) + (self.bit if self.sampled else 0)) > 1.5 and not self.sending:
            late = t - 1 - self.t0 - (self.bit if self.sampled else 0)          # resynchronisation by at most a fifth of a bit
            self.t0 += max(-self.bit / 5, min(self.bit / 5, late))
        if not self.sampled and t >= self.t0 + self.sample * self.bit:
            self.sampled = True
            self._bit(t, level)
        elif self.sampled and t >= self.t0 + self.bit:
            self.t0, self.sampled = self.t0 + self.bit, False
            self.out = self._drive()
        return self.out

    def _end(self, what):
        self.log.append((what, self.bits, self.sending and self.sending[0], self.acked))
        self.busy, self.out, self.high, self.sending = False, 1, 0, None

    def _bit(self, t, v):
        if self.sending and v != self.out and not (self.phase == "ack"):
            assert self.out and len(self.bits) < 33, f"the bus is {v} and the node sends {self.out}"
            self.queue.appendleft(self.sending)                # another one was stronger: later again
            self.log.append(("lost", self.sending[1], True, None))
            self.sending = None
            self.lost, self.out = True, 1
        if self.phase == "stuffed":
            self.raw.append(v)
            last = self.raw[-6:]
            if len(last) == 6 and len(set(last)) == 1:
                return self._end("stuff")
            if not (len(last) == 6 and len(set(last[:5])) == 1):
                self.bits.append(v)
            n = can_length(self.bits)
            if n is not None and len(self.bits) == n + 15 and len(set(self.raw[-5:])) > 1:
                self.good = can_crc(self.bits[:n]) == self.bits[n:]
                self.bits, self.phase = self.bits[:n], "delimiter"
        elif self.phase == "delimiter":
            if not v:
                return self._end("form")
            self.phase = "ack"
        elif self.phase == "ack":
            self.acked, self.phase, self.tail = not v, "tail", 0
        else:
            if not v:
                return self._end("form")
            self.tail += 1
            if self.tail == 8:                                 # the delimiter of the acknowledge slot and EOF
                self.ended = t
                self._end("good" if self.good else "crc")
                self.high = 8 * self.bit


class Can(Scenario):
    """examples/can_bus.s and another node.  plan: (who, kind, bits), one after the other.  who: chip, dev or both (at the same time; bits is then a pair).
    Kinds of the chip: good, alone (nobody acknowledges), error (somebody pulls the bus low for six bits, in the data or in the CRC), open (it is not connected).  Kinds of the
    node: good, crc, stuff (six equal bits in the middle), tail (the same behind a CRC that ends with five), form (a low CRC delimiter), early (the chip starts meanwhile),
    deaf (the host does not fetch the reports, and there is no room for the one of the last frame of this list), full (the same, and only the last byte of a report has none), after (the chip is told to send, too: bits is a pair), train (two frames without a pause, also a pair).
    delay: clocks from a node to the bus and back; error: how much faster the other node is."""

    leftover_flags = 1

    def __init__(self, plan, rate=500_000, error=0.0, delay=6, slow=None, seed=0, **kw):
        super().__init__([("can_bus.s", {"RATE": rate})], seed, **kw)
        self.slow, self.fast = slow, self.push_rate                # slow: how eager the host is with a frame that the chip will not get through with
        self.bit, self.plan, self.delay = CLK / rate, deque(plan), delay
        self.node = CanNode(self.bit / (1 + error))
        self.lines, self.bus = deque([1] * (delay + 1)), 1
        self.told, self.reports, self.quiet, self.log = [], [], 0, []
        self.rival = None
        self.later, self.jam, self.open, self.deaf, self.low = None, None, False, False, 0
        if plan[0][1] == "early":
            self.node.high = 1e9
        self.tx, self.edges, self.wait = 1, [], 0
        self.limit = 400_000

    def _tell(self, bits):
        n = len(bits)
        first = n % 8 or 8
        rows = [bits[:first] + [0] * (8 - first)] + [bits[i:i + 8] for i in range(first, n, 8)]
        self.to_chip[0].extend([n] + [int("".join(map(str, r)), 2) for r in rows])

    def _expect(self, bits, tag):
        """What thread 1 has to say about these bits."""
        rows = [[0, 0] + bits[:6], bits[6:14]]
        at = 14
        if bits[13]:
            rows.append(bits[8:14][-7:] + bits[14:15])           # only its last bit is looked at
            at = 15
        else:
            rows.append(bits[11:19])
            at = 19
        rows += [bits[i:i + 8] for i in range(at, len(bits), 8)]
        data = [int("".join(map(str, r)), 2) for r in rows]
        self.reports.append((data, tag, bool(bits[13])))

    def _next(self):
        if not self.plan or (self.quiet < self.wait and self.plan[0][1] != "early") or self.later or self.deaf or self.node.busy or self.node.queue or self.to_chip[0] or len(self.from_chip[0]) < len(self.told):
            return
        who, kind, bits = self.plan.popleft()
        self.wait = self.bit * self.rng.uniform(12, 16)
        self.node.acks = kind != "alone"
        self.push_rate = self.slow if self.slow and who == "both" else self.fast
        if who == "both":
            mine, other = bits
            self._tell(mine)
            chip_first = next(a < b for a, b in zip(mine, other) if a != b)
            self.rival = other, len(self.to_chip[0]) - 2         # the chip begins when it has two bytes
            if chip_first:
                self.told.append(0)
                self._expect(mine, 2)
                self._expect(other, 2)
            else:
                self.told.append(2)
                self._expect(other, 2)
            self.log += [mine, other] if chip_first else [other]
        elif kind in ("error", "open"):
            self._tell(bits)
            self.told.append(2)
            self.open = kind == "open"
            if kind == "error":
                self.jam = [self.rng.choice((14, len(bits) + 4)), 6 * self.bit]
                self.reports.append((None, 3, False))
        elif kind == "deaf":
            self.deaf = True
            for b in bits[:-1]:
                self.node.queue.append(("good", b, self.c))
                self._expect(b, 2)
            self.node.queue.append(("deaf", bits[-1], self.c))
            self.reports.append((None, 3, False))
            self.log += bits
        elif kind in ("after", "train"):
            self.node.queue.append(("good", bits[0], self.c))
            if kind == "after":
                self.later = bits[1]
                self.told.append(0)
            else:
                self.node.queue.append(("good", bits[1], self.c))
            for b in bits:
                self._expect(b, 2)
                self.log.append(b)
        elif who == "chip":
            self._tell(bits)
            self.told.append(int(kind == "alone"))
            self._expect(bits, 2)
            self.log.append(bits)
        else:
            self.deaf = kind == "full"
            kind = "good" if self.deaf else kind
            self.node.queue.append((kind, bits, self.c))
            if kind in ("stuff", "tail", "form"):
                self.reports.append((None, 3, False))
            elif kind != "early":
                self._expect(bits, 2 if kind == "good" else 3)
            if kind not in ("stuff", "tail", "form"):
                self.log.append(bits)
        self.quiet = 0

    def wires(self, uo, uio, oe):
        assert not oe and (not uo & 0xFE)
        self._next()
        tx = uo & 1 if self.c > 3 else 1
        if tx != self.tx and not self.open:
            self.edges.append(self.c)
        if tx < self.tx and self.node.sending and self.node.phase == "ack":
            # The chip counts by its own clock since the last edge.  What the two clocks have drifted apart since then is known, and no receiver could do better.  Apart from that it is 3 to 5 clocks
            # and the delay of the line behind the edge of the slot, whatever the rate.
            drift = (self.c - self.node.moved) * (1 - self.bit / self.node.bit)
            assert not self.node.sampled or self.c >= self.node.t0 + self.node.bit - drift + self.delay + 2, "it acknowledges before the slot"
        self.tx, self.low = tx, 0 if tx else self.low + 1
        assert self.low < 6.5 * self.bit, "it does not let go of the bus"
        dev = self.node.step(self.c, self.bus)
        node = self.node
        if self.rival and len(self.to_chip[0]) <= self.rival[1]:
            node.queue.append(("good", self.rival[0], self.c + 11.25 * self.bit + 6 + self.rng.uniform(-self.delay, self.delay)))
            self.rival = None
        if self.later and len(node.bits if node.busy else ()) > 12:
            self._tell(self.later)
            self.later = None
        if self.jam and (self.jam[1] < 6 * self.bit or node.busy and node.phase == "stuffed" and len(node.bits) >= self.jam[0]):
            dev, self.jam[1] = 0, self.jam[1] - 1
            self.jam = self.jam if self.jam[1] > 0 else None
        if self.open and len(self.from_chip[0]) == len(self.told):
            assert tx, "a sender that has given up is silent"
            self.open = False
        if self.deaf and self.quiet > 14 * self.bit and not node.queue:
            self.deaf, self.quiet = False, -20 * self.bit
        self.lines.append((tx | self.open) & dev)
        self.bus = self.lines.popleft()
        self.quiet = self.quiet + 1 if self.bus else 0
        return 0xFE | self.bus, 0xFF

    def host(self, e):
        threads, self.threads = self.threads, (0,) if self.deaf else self.threads
        try:
            return super().host(e)
        finally:
            self.threads = threads

    def finished(self):
        return not self.plan and not self.later and not self.deaf and not self.node.busy and not self.node.queue and self.quiet > 14 * self.bit and not self.to_chip[0] and len(self.from_chip[0]) == len(self.told)

    def check(self, e):
        assert self.from_chip[0] == self.told, (self.from_chip[0], self.told)
        got, now, q = [], [], deque(self.from_chip[1])
        while q:
            tag = q.popleft()
            assert tag in (1, 2, 3), f"{tag} is not the start of a report"
            if tag == 1:
                now.append(q.popleft())
            else:
                got.append((now, tag))
                now = []
        assert not now and len(got) == len(self.reports), (got, self.reports)
        for (data, tag), (want, wanted, ext) in zip(got, self.reports):
            assert tag == wanted, (data, tag, want, wanted)
            if want is not None:
                if ext:
                    data, want = data[:2] + [data[2] & 1] + data[3:], want[:2] + [want[2] & 1] + want[3:]
                assert data == want, (bytes(data).hex(), bytes(want).hex())
        log = [x for x in self.node.log if x[0] != "lost"]
        assert [x[1] for x in log if x[0] in ("good", "crc")] == self.log, log
        for what, _, own, acked in log:
            if own:
                assert bool(acked) == (own == "good"), f"a frame of the node ({own}): acknowledged {acked}"
            elif what != "stuff":
                assert what == "good", f"a frame of the chip: {what}"
        for a, b in zip(self.edges, self.edges[1:]):             # what the chip drives changes only between two of its bits
            k = (b - a) / self.bit
            assert k > 10 or abs(k - round(k)) * self.bit < 9 or k > 5.5, f"{b - a} clocks between two edges"


def can_some(rng, ext=None, n=None):
    ext = rng.random() < .4 if ext is None else ext
    n = rng.randrange(9) if n is None else n
    pool = (0x00, 0xFF, 0x0F, 0xF0, 0x1F, 0x83, rng.getrandbits(8), rng.getrandbits(8))
    rtr = n and rng.random() < .15
    return can_bits(rng.getrandbits(29 if ext else 11), () if rtr else [rng.choice(pool) for _ in range(n)], ext, rtr, n if rtr else rng.randrange(8, 16) if n == 8 else None)


def can_tail(rng, level):
    """A frame whose CRC ends with five equal bits, so that a stuffed one follows it."""
    while True:
        bits, raw = can_some(rng, n=rng.randrange(3)), []
        for b in bits + can_crc(bits):
            if raw[-5:] in ([0] * 5, [1] * 5):
                raw.append(1 - raw[-1])
            raw.append(b)
        if raw[-5:] == [level] * 5:
            return bits


def can_mix(seed, n=6, kinds=("chip", "dev", "dev"), **kw):
    rng = random.Random(f"can-{seed}")
    return Can([(rng.choice(kinds), "good", can_some(rng)) for _ in range(n)], seed=seed, **kw)


def can_rivals(seed, **kw):
    """Both begin at the same time, and the lower identifier wins."""
    rng = random.Random(f"rivals-{seed}")
    plan = []
    for i in range(5):
        ident = rng.getrandbits(11)
        plan.append(("both", "good", (can_bits(ident, [rng.getrandbits(8) for _ in range(rng.randrange(9))]),
                                      can_bits(ident ^ 1 << rng.randrange(11), [rng.getrandbits(8) for _ in range(3)]))))
        plan += [("chip", "good", can_some(rng, n=1))] * (i == 2)
    return Can(plan, seed=seed, **kw)


def can_faults(seed):
    rng = random.Random(f"can-faults-{seed}")
    full = can_bits(rng.getrandbits(11), [0, 0, 0xFF, rng.getrandbits(8)])
    return Can([("dev", "good", can_some(rng)), ("dev", "crc", can_some(rng)), ("chip", "alone", can_some(rng)), ("dev", "stuff", full), ("dev", "good", can_some(rng)),
                ("dev", "crc", can_some(rng, n=0)), ("chip", "good", can_some(rng, n=2)), ("chip", "alone", can_some(rng, n=0)), ("chip", "good", can_some(rng, n=0))], seed=seed)


def can_ends(seed):
    """Everything about the end of the CRC and the time behind a frame."""
    rng = random.Random(f"can-ends-{seed}")
    ones = can_bits(rng.getrandbits(11), [0x0F, 0xFF, 0xFF])
    return Can([("dev", "early", can_some(rng, n=8)), ("dev", "good", can_tail(rng, 0)), ("dev", "tail", can_tail(rng, 1)), ("chip", "good", can_tail(rng, 1)), ("dev", "tail", can_tail(rng, 0)),
                ("dev", "train", (can_some(rng, n=1), can_some(rng, n=1))), ("dev", "form", can_some(rng, n=1)), ("dev", "stuff", ones), ("dev", "after", (can_some(rng, n=8), can_some(rng, n=0))),
                ("chip", "good", can_tail(rng, 0)), ("dev", "good", can_tail(rng, 1))], seed=seed)


def can_trouble(seed):
    """Somebody destroys what the chip sends, or its transceiver is not there, or nobody fetches what it has received."""
    rng = random.Random(f"can-trouble-{seed}")
    plan = [("chip", "error", can_some(rng, n=2 + i % 3)) for i in range(4)] + [("chip", "open", can_some(rng, n=8)), ("chip", "good", can_some(rng, n=1))]
    rng.shuffle(plan)
    return Can([("dev", "good", can_some(rng, n=1))] + plan + [
        ("dev", "deaf", (can_some(rng, False, 0), can_bits(rng.getrandbits(11), [rng.getrandbits(8) for _ in range(8)]))), ("dev", "good", can_some(rng, n=2)),
        ("dev", "deaf", (can_bits(rng.getrandbits(11), [rng.getrandbits(8) for _ in range(8)]),)), ("dev", "good", can_some(rng, n=1)),
        ("dev", "full", can_bits(rng.getrandbits(11), [rng.getrandbits(8)])), ("dev", "good", can_some(rng, n=2))], seed=seed)


def can_slow(seed):
    """The host is slow, and the other node is always the stronger one."""
    rng = random.Random(f"can-slow-{seed}")
    plan = [("both", "good", (can_bits(1 << 10 | rng.getrandbits(10), [rng.getrandbits(8) for _ in range(8)]), can_bits(rng.getrandbits(10)))) for _ in range(2)]
    return Can(plan + [("chip", "good", can_some(rng, n=0)), ("dev", "good", can_some(rng, n=2))], seed=seed, slow=.0022, pop_rate=.02)


# ================================================================== JTAG
TAP_STATES = {                                 # state: the next one for TMS = 0 and 1
    "reset": ("idle", "reset"), "idle": ("idle", "select dr"),
    "select dr": ("capture dr", "select ir"), "capture dr": ("shift dr", "exit1 dr"), "shift dr": ("shift dr", "exit1 dr"), "exit1 dr": ("pause dr", "update dr"),
    "pause dr": ("pause dr", "exit2 dr"), "exit2 dr": ("shift dr", "update dr"), "update dr": ("idle", "select dr"),
    "select ir": ("capture ir", "reset"), "capture ir": ("shift ir", "exit1 ir"), "shift ir": ("shift ir", "exit1 ir"), "exit1 ir": ("pause ir", "update ir"),
    "pause ir": ("pause ir", "exit2 ir"), "exit2 ir": ("shift ir", "update ir"), "update ir": ("idle", "select dr")}
IDCODE = 0x1CA5F00D


class Tap:
    """A TAP written from the standard, with the registers of examples/jtag_tap.s."""

    def __init__(self, answers=()):
        self.state, self.ir, self.answers, self.seen, self.tdo = "reset", 2, deque(answers), [], None
        self.reg, self.n = 0, 1

    def rise(self, tms, tdi):
        if self.state in ("shift dr", "shift ir"):
            self.reg = self.reg >> 1 | tdi << self.n - 1
        if self.state == "capture ir":
            self.reg, self.n = 1, 4
        if self.state == "capture dr":
            self.reg, self.n = (IDCODE, 32) if self.ir == 2 else (self.answers.popleft() if self.answers else 0, 8) if self.ir == 8 else (0, 1)
        self.state = TAP_STATES[self.state][tms]
        if self.state == "reset":
            self.ir = 2
        if self.state == "update ir":
            self.ir = self.reg
        if self.state == "update dr" and self.ir == 8:
            self.seen.append(self.reg)

    def fall(self):
        self.tdo = self.reg & 1 if self.state in ("shift dr", "shift ir") else None


def jtag_walk(rng, n):
    """(TMS, TDI) for n visits of a register, with pauses, and with ways through the states that shift nothing."""
    out = [(1, 1)] * 5 + [(0, 1)]

    def go(*tms):
        out.extend((t, rng.getrandbits(1)) for t in tms)

    def visit(value, bits, ir):
        go(1, *[1] * ir, 0)                                # from Run-Test/Idle to Capture
        if not bits:
            go(1, *rng.choice(((), (0, 0, 1))), 1)         # Exit1, perhaps Pause and Exit2, Update
        else:
            go(0)
            for i in range(bits):
                last = i == bits - 1
                stop = last or rng.random() < .05
                out.append((int(stop), value >> i & 1))
                if stop and not last:
                    go(*[0] * rng.randrange(1, 4), 1, 0)   # Pause, Exit2, and on
            go(*rng.choice(((), (0, 1), (0, 0, 1))), 1)
        go(*rng.choice(((), (0,), (0, 0), (0, 0, 0))))     # Update may be followed by Select-DR-Scan at once
    for i in range(n):
        kind = rng.random() if i else 1.0                  # the first one reads the register that a reset has chosen
        if kind < .12:
            go(1, 1, 1, *[1] * rng.randrange(3), 0)        # Test-Logic-Reset
        if kind < .75:
            visit(rng.choice((2, 8, 8, 8, 15, rng.getrandbits(4))), 4, 1)
        elif kind < .8:
            visit(0, 0, 1)                                 # what was captured, 1, becomes the instruction
        bits = rng.choice((8, 8, 32, 40, rng.randrange(1, 12), 0)) if i else 40
        visit(rng.getrandbits(40), bits, 0)
    go(0)
    return out


class Jtag(Scenario):
    """examples/jtag_tap.s.  who: controller (thread 0 and the TAP above), tap (thread 1 and a controller) or loop (both, wired together).
    half: half a period of TCK if the device makes it; delay: clocks until TDO is there; deaf: the host fetches nothing before the end."""

    def __init__(self, who, half=30.0, rate=1_000_000, visits=8, answers=10, delay=3, deaf=False, seed=0, **kw):
        super().__init__([("jtag_tap.s", {"RATE": rate})], seed, **kw)
        rng, self.who, self.half, self.delay = self.rng, who, half if who == "tap" else CLK / rate / 2, delay
        self.count = 0
        self.deaf, self.leftover, self.tdo_was = deaf, 0 if who == "controller" else 0x10, None
        self.walk = jtag_walk(rng, visits)
        self.answers = [rng.getrandbits(8) for _ in range(answers)]
        self.tap = Tap(self.answers)                       # the device, or what the chip has to do
        self.tdo, self.old, self.pins, self.changed, self.got, self.wanted = [], 0, [0, 1, 1], [-100, -100, -100], [], []
        if who == "tap":
            self.words[0] = []
        else:
            i = 0
            while i < len(self.walk):
                n = rng.choice((8, 8, rng.randrange(1, 9)))
                part = self.walk[i:i + n]
                self.to_chip[0].extend([len(part), sum(m << k for k, (m, _) in enumerate(part)), sum(d << k for k, (_, d) in enumerate(part))])
                self.wanted.append(len(part))
                i += n
        if who == "controller":
            self.words[1] = []
        else:
            self.to_chip[1].extend(self.answers)
        self.at, self.end = 0, 60 + 2 * self.half * len(self.walk) + 60
        self.lines = deque([1] * (delay + 1))
        self.idle, self.limit = (0xF0 | 0xD, 0xFF), 400_000

    def observe(self, e):
        super().observe(e)
        if self.who == "controller":                       # thread 1 runs something else
            return
        n = len(self.from_chip[1]) + len(e.rx[1].q)
        assert n == self.count or not self.pins[0], "Update-DR works at the falling edge of TCK"
        self.count = n

    def _tck(self):
        """TCK, TMS and TDI of the device."""
        t = self.c - 60
        k = int(t // (2 * self.half)) if t >= 0 else -1
        if 0 <= k < len(self.walk):
            t -= 2 * self.half * k
            wild = int(t < .4 * self.half)                 # what TMS and TDI do long before the edge is nobody's business
            return [int(t >= self.half), self.walk[k][0] ^ wild, self.walk[k][1] ^ wild]
        return [0, 1, 1] if k < 0 else [0, 0, 1]

    def wires(self, uo, uio, oe):
        if self.c < 4:
            uo, oe = 6, 0
        assert not oe & 0xEF and (self.who != "tap" or self.c < 4 or not uo) and not uo & 0xF8
        assert self.who != "controller" or not oe
        pins = self._tck() if self.who == "tap" else [uo & 1, uo >> 1 & 1, uo >> 2 & 1]
        own = (uio >> 4 & 1 if oe >> 4 & 1 else None) if self.who != "controller" else self.tap.tdo
        if self.who != "controller" and self.c > 10:
            assert own == self.tdo_was or not pins[0], "TDO changes only behind the falling edge"
        self.tdo_was = own
        for i, (a, b) in enumerate(zip(self.pins, pins)):
            if a != b:
                if i:
                    assert not pins[0] or self.who == "tap", "TMS and TDI change only while TCK is low"
                self.changed[i] = self.c
        if pins[0] > self.pins[0]:                         # rising edge
            assert self.who == "tap" or self.c - max(self.changed[1:]) >= self.half - 4, "setup time of TMS and TDI"
            assert tuple(pins[1:]) == self.walk[len(self.got)], f"TMS and TDI of bit {len(self.got)}"
            assert (own is None) == (self.tap.tdo is None), f"TDO is driven only while something is shifted: {self.tap.state}"
            assert own == self.tap.tdo, f"TDO is {own} in {self.tap.state}, bit {len(self.got)}"
            self.got.append(1 if own is None else own)
            self.tap.rise(pins[1], pins[2])
        if pins[0] < self.pins[0]:
            self.tap.fall()
        self.pins = pins
        self.lines.append(1 if own is None else own)
        return 0xF0 | pins[2] << 3 | pins[1] << 2 | pins[0] << 1 | self.lines.popleft(), 0xFF

    def host(self, e):
        self.pop_rate = 0.0 if self.deaf and self.c < self.end else self.pop_rate or 1.0
        return super().host(e)

    def finished(self):
        return self.c > self.end if self.who == "tap" else len(self.from_chip[0]) == len(self.wanted)

    def check(self, e):
        assert len(self.got) == len(self.walk)
        if self.who != "tap":
            assert not self.pins[0], "TCK rests low"
            i = 0
            for n, b in zip(self.wanted, self.from_chip[0]):
                assert b >> 8 - n == sum(v << k for k, v in enumerate(self.got[i:i + n])), "TDO as the host gets it"
                i += n
        if self.who != "controller":
            seen = self.tap.seen[:8] if self.deaf else self.tap.seen
            assert self.from_chip[1] == seen and (not self.deaf or len(self.tap.seen) > 8), (self.from_chip[1], self.tap.seen)
            assert len(e.tx[1].q) + len(self.to_chip[1]) == len(self.tap.answers)


# ================================================================== PS/2
class Ps2(Scenario):
    """A keyboard for examples/ps2_host.s.  plan: (what, byte).  dev: good, parity, stop, noise (a clock without a start bit), cut and low (after some bits the clock stays
    high or low; the number can follow, as in cut3).  host: ack, late (the same, and the first clock comes after 5 ms), nak (the device does not acknowledge), dead (it makes
    no clock), jam (it holds the clock low), wedge (it did so long before), halt and hold (it stops after some bits, with a high or a low clock).  clash: a good byte of the device and a command at the
    same time.  deaf: the host fetches nothing before this clock.
    clk: what the program takes for the clock of the chip; with less than 60 MHz everything is that much faster, and the test shorter."""
    idle, leftover = (0xFF, 0xFF), 3

    def __init__(self, plan, clk=6_000_000, khz=12.5, rise=4, deaf=0, seed=0, **kw):
        super().__init__([("ps2_host.s", {"CLK": clk})], seed, **kw)
        self.us, self.half, self.rise, self.plan, self.deaf = clk / 1e6, clk / khz / 2000, rise, deque(plan), deaf
        self.lines, self.up = [1, 1], [100, 100]           # clock and data as they are; how long nobody has pulled them low
        self.dev, self.want, self.old_host = [1, 1], [], (1, 1)
        self.script, self.wait, self.low, self.command, self.again = None, 200, 0, None, None
        self.limit = 2_500_000

    # the device is a generator: it yields (clock, data, clocks to wait) and gets the levels of the lines back
    def _send(self, kind, byte):
        bits = [0] + [byte >> i & 1 for i in range(8)]
        bits += [1 ^ sum(bits) & 1 ^ (kind == "parity"), int(kind != "stop")]
        if kind == "noise":
            yield 0, 1, self.half
            yield 1, 1, self.half
            return
        n = int(kind[3:] or self.rng.randrange(1, 11)) if kind[:3] in ("cut", "low") else 11
        for i, b in enumerate(bits[:n]):
            clk, _ = yield 1, b, self.half / 2
            if not clk:                                    # the host wants to say something: later again
                self.again = (kind, byte)
                return
            if kind[:3] == "low" and i == n - 1:
                yield 0, b, self.half
                yield 0, self.rng.getrandbits(1), 1500 * self.us       # the data line may stay low, too
                break
            yield 0, b, self.half
            clk, _ = yield 1, b, self.half / 2
        yield 1, 1, 1
        if kind[:3] == "low":
            return
        if kind[:3] == "cut":
            yield 1, 1, 1100 * self.us
        else:
            self.want += [1 if kind == "good" else 3, byte]

    def _wedge(self, byte):
        yield 0, 1, 1200 * self.us
        self.to_chip[0].append(byte)
        self.command = ["jam", byte]
        yield 0, 1, 1200 * self.us                         # the request of the host ends this
        raise AssertionError("a clock that stays low must not keep the host from trying")

    def _gave_up(self, byte):
        self.want += [4, byte]
        assert self.deaf or self.from_chip[0][-2:] == [4, byte], "the host has to be told soon"

    def _receive(self, kind, byte):
        if kind in ("dead", "jam"):
            yield int(kind == "dead"), 1, (15_600 if kind == "dead" else 1200) * self.us
            self._gave_up(byte)
            return
        yield 1, 1, 5000 * self.us if kind == "late" else self.half
        got, stop = [], int(kind[4:] or self.rng.randrange(1, 11)) if kind[:4] in ("halt", "hold") else 99
        for i in range(10):
            if i == stop:                                  # after so many clocks
                yield 1, 1, 1200 * self.us
                self._gave_up(byte)
                return
            yield 0, 1, self.half
            if i == stop - 1 and kind[:4] == "hold":
                yield 0, 1, 1200 * self.us
                self._gave_up(byte)
                return
            _, before = yield 1, 1, 1 + self.rise          # it looks at the rising edge, and once more at the end of the high level
            _, after = yield 1, 1, self.half - 1 - self.rise
            assert before == after, "the host changes the data while the clock is high"
            got.append(after)
        assert got == [byte >> i & 1 for i in range(8)] + [1 ^ byte.bit_count() & 1, 1], (got, byte)
        ack = int(kind not in ("ack", "late"))
        yield 1, ack, self.half / 3
        yield 0, ack, self.half
        yield 1, 1, self.half
        self.want += [4 if ack else 2, byte]

    def wires(self, uo, uio, oe):
        assert not oe & 0xFC and not (uio & oe & 3) and not uo, "both lines are open drain"
        host = tuple(1 - (oe >> i & 1) for i in range(2)) if self.c > 3 else (1, 1)      # before that they are still those of the program before
        if self.script is None and self.wait <= 0 and all(self.lines) and host == (1, 1) and not self.command:
            if self.again:
                self.script, self.again = self._send(*self.again), None
            elif self.plan and not self.to_chip[0]:
                kind, byte = self.plan.popleft()
                if kind == "clash":
                    self.to_chip[0].append(byte ^ 0x5A)
                    self.command = ["ack", byte ^ 0x5A]
                    self.script, self.wait = self._send("good", byte), self.rng.randrange(1, 12)
                elif kind in ("ack", "late", "nak", "dead", "jam") or kind[:4] in ("halt", "hold"):
                    self.to_chip[0].append(byte)
                    self.command = [kind, byte]
                elif kind == "wedge":
                    self.script = self._wedge(byte)
                else:
                    self.script = self._send(kind, byte)
            self.arg = None
        if not host[0]:
            self.low += 1
        elif self.low:                                     # the host lets go of the clock: it has to be a request
            assert 100 * self.us <= self.low < 150 * self.us and not host[1], f"clock held low for {self.low} clocks, data {host[1]}"
            assert self.command, "nobody has asked for that"
            self.low, self.script, self.arg, self.wait, self.dev = 0, self._receive(*self.command), None, 0, [1, 1]
            self.command = None
        self.wait -= 1
        if self.script and self.wait <= 0:
            try:
                clk, data, wait = self.script.send(self.arg)
                self.arg = None
                self.dev, self.wait, self.arg = [clk, data], self.wait + wait, True
            except StopIteration:
                self.script, self.wait, self.dev = None, self.half * self.rng.uniform(2, 6), [1, 1]
        for i in range(2):
            self.up[i] = self.up[i] + 1 if host[i] and self.dev[i] else 0
            self.lines[i] = int(self.up[i] > self.rise)
        if self.script and self.arg:
            self.arg = tuple(self.lines)
        return 0xFF, 0xFC | self.lines[1] << 1 | self.lines[0]

    def host(self, e):
        self.pop_rate = 0.0 if self.c < self.deaf else .02 if self.deaf else self.pop_rate
        return super().host(e)

    def finished(self):
        return self.c > self.deaf and not (self.plan or self.script or self.again or self.command or self.to_chip[0]) and self.wait < -20 * self.half

    def check(self, e):
        assert self.from_chip[0] == self.want, (self.from_chip[0], self.want)


# ================================================================== what the tests run
ENDS_LIKE_SFD = [0xE9, 0xAE, 0x42, 0x21, 0xD3, 0xEE]     # the last 15 bits of the FCS and the high level behind it are 8 bits of preamble and the SFD
SCENARIOS = {
    "uart": {
        "115200 baud": lambda s: Uart(115_200, seed=s),
        "3 Mbaud, other side 3 % fast": lambda s: Uart(3_000_000, .03, n=20, seed=s),
        "5.1 Mbaud, other side 3 % slow": lambda s: Uart(5_100_000, -.03, n=20, seed=s),
        "921600 baud, glitches and framing errors": lambda s: Uart(921_600, .02, n=12, seed=s, bad_frames=True, pins=(5, 3)),
        "2 Mbaud, slow host": lambda s: Uart(2_000_000, n=12, seed=s, push_rate=.004, pop_rate=.02),
        "3 Mbaud, host does not listen": lambda s: Uart(3_000_000, n=12, seed=s, overflow=True),
        "2.5 Mbaud, a byte in every clock of a bit": lambda s: Uart(2_500_000, n=30, seed=s, every=401),      # 401 and the 24 clocks of a bit have no common factor
    },
    "auto_uart": {
        "3 Mbaud, then 1.7 Mbaud": lambda s: AutoUart((20, 35.3), seed=s),
        "460800 baud, the host does not listen": lambda s: AutoUart((CLK / 460_800,), deaf=True, seed=s),
        "one rate after the other": lambda s: AutoUart((26.04, 17.1, 61.7, 12.3), seed=s),
        "without pauses, Manchester before": lambda s: AutoUart((23.7, 31.2), dense=True, junk=True, seed=s),
        "everything in the same few clocks": lambda s: AutoUartRaces(seed=s),
    },
    "learn": {
        "UART": lambda s: Learn("uart", 17.3, seed=s),
        "RS-485 pair": lambda s: Learn("rs485", 6.7, seed=s),
        "the same signal twice": lambda s: Learn("redundant", 8.1, seed=s),
        "SPI": lambda s: Learn("spi", 6.2, seed=s),
        "I2C": lambda s: Learn("i2c", 20.4, seed=s),
        "USB": lambda s: Learn("usb", 40, seed=s),
        "Ethernet": lambda s: Learn("manchester", 3, seed=s),
        "CAN": lambda s: Learn("can", 9.4, seed=s),
        "two links": lambda s: Learn("two links", 12.2, seed=s),
        "UART, two orders, the host does not listen": lambda s: Learn("uart", 14.6, twice=True, seed=s),
        "UART, the host wants to know it now": lambda s: Learn("uart", 11.6, stop_at=3500, seed=s),
    },
    "i2c_controller": {
        "100 kHz": lambda s: I2cController(100_000, seed=s, short=True),
        "100 kHz, slow edges": lambda s: I2cController(100_000, rise=60, seed=s, short=True),
        "400 kHz": lambda s: I2cController(400_000, seed=s),
        "400 kHz, stretching, slow edges": lambda s: I2cController(400_000, stretch=700, rise=18, seed=s),
        "1 MHz, bytes sent late": lambda s: I2cController(1_000_000, rise=3, seed=s, push_rate=.0025, ack_last=True),
        "1 MHz, answers fetched late": lambda s: I2cController(1_000_000, seed=s, pop_rate=.0015),
        "1 MHz, stretching, slow edges": lambda s: I2cController(1_000_000, stretch=100, rise=7, seed=s),
        "1 MHz, both programs on one bus": lambda s: I2cController(1_000_000, stretch=60, rise=3, seed=s, loop=True, pop_rate=.02),
    },
    "i2c_target": {
        "100 kHz": lambda s: I2cTarget(100_000, rise=60, seed=s, n_ops=4),
        "400 kHz": lambda s: I2cTarget(400_000, rise=18, seed=s, n_ops=10, addr=0x21),
        "1 MHz": lambda s: I2cTarget(1_000_000, rise=7, seed=s, n_ops=20),
        "1 MHz, answers on demand": lambda s: I2cTarget(1_000_000, seed=s, n_ops=20, addr=0x21, push_rate=.01, on_demand=True),
        "1 MHz, long transfers, slow host": lambda s: I2cTarget(1_000_000, seed=s, n_ops=8, longest=16, push_rate=.002, pop_rate=.001),
    },
    "ethernet": {
        "both directions, line rests low": lambda s: Ethernet((60, 1, 23), [("good", 60), ("good", 9), ("good", 20)], seed=s),
        "8 ns of jitter, 100 ppm fast, line rests high": lambda s: Ethernet((), [("good", 60), ("good", 100), ("good", 31)], 8.0, 100, 1, seed=s),
        "8 ns of jitter, 100 ppm slow, part of the preamble": lambda s: Ethernet((), [("good", 60), ("good", 100), ("good", 31)], 8.0, -100, 0, 41, seed=s),
        "damaged frames, link pulses, noise": lambda s: Ethernet((), [("fcs", 20), ("good", 14), ("pulse", 0), ("cut", 17), ("odd", 12), ("good", 15), ("noise", 0),
                                                                      ("good", 16), ("noise", 0), ("pulse", 0), ("good", 1)], 4.0, 50, s & 1, seed=s),
        "noise that looks like the SFD": lambda s: Ethernet((), [("good", 12), ("sfd", 0), ("good", 7), ("sfd", 0), ("sfd", 0), ("good", 9)], seed=s),
        "started during a frame with an SFD in its data": lambda s: Ethernet((), [("good", [0] * 12 + [0x55, 0x55, 0x55, 0xD5] * 12), ("good", 21)], start=-700 - 97 * s, seed=s),
        "a frame that ends like an SFD": lambda s: Ethernet((), [("good", ENDS_LIKE_SFD), ("good", 9)], seed=s),
        "started during a frame": lambda s: Ethernet((), [("good", 60), ("good", 21), ("good", 22)], 4.0, start=-700 - 97 * s, seed=s),
        "one frame not fetched": lambda s: Ethernet((), [("good", 20), ("good", 30), ("good", 25)], 2.0, deaf=1, seed=s),
        "the host is late with one frame": lambda s: Ethernet((20, 40, 30), stall=(1, 600, "middle"), seed=s),
        "slow host before the data": lambda s: Ethernet((20, 40, 30), stall=(1, 2500, "data"), seed=s),
        "slow host inside the length": lambda s: Ethernet((20, 40, 300), stall=(1, 2500, "length"), seed=s),
        "wired to itself, slow host, link pulses": lambda s: Ethernet((60, 2, 45, 46), loop=True, pulses=3, link=5, push_rate=.2, seed=s),
        "longest frame, wired to itself": lambda s: Ethernet((1514,), loop=True, seed=s),
    },
    "usb_ls": {
        "both sides in turn": lambda s: Usb(usb_mix(s), seed=s),
        "device 1.5 % fast, jitter, half a SYNC": lambda s: Usb(usb_packets(random.Random(s), "dev", 9), .015, 3.0, 2.0, 4, seed=s),
        "device 1.5 % slow, jitter, shortest EOP": lambda s: Usb([JOINED] + usb_packets(random.Random(s), "dev", 9), -.015, 3.0, 0.0, 1, 40.3, 2, seed=s),
        "damaged packets, started during a packet": lambda s: Usb(usb_faults(s), seed=s),
        "a packet at every phase after a keep-alive": lambda s: Usb(usb_after_keep_alives(s), lost=4, gap=lambda n: 7 + n / 80, seed=s),
        "slow host": lambda s: Usb(usb_packets(random.Random(s), "chip", 9), push_rate=.03, seed=s),
        "FIFO full at the end of a packet": lambda s: Usb([("dev", "good", *p) for p in ((ACK, ()), (DATA0, [s]), (IN, [1, 2]), (NAK, ()))],
                                                          deaf=(1,), full=True, gap=20, seed=s),
        "FIFO full between two bytes": lambda s: Usb([("dev", "good", *p) for p in ((ACK, ()), (DATA0, [s, 2, 3]), (IN, [1, 2]), (NAK, ()))],
                                                     deaf=(1,), gap=20, seed=s),
        "FIFO full in the middle of a pair": lambda s: Usb([("dev", "good", *p) for p in ((NAK, ()), (ACK, ()), (DATA0, [7, 8, 9]), (IN, [1, 2]))],
                                                           deaf=(1, 2), gap=20, seed=s),
        "the host is late with one packet": lambda s: Usb([("chip", "good", ACK, ()), ("chip", "late", DATA0, [5] * 12), ("chip", "good", DATA1, [1, 2]),
                                                           ("chip", "late", IN, usb_quiet_token(IN)), ("chip", "good", NAK, ()),
                                                           ("chip", "late", SETUP, usb_quiet_token(SETUP)),
                                                           ("dev", "good", ACK, ())], seed=s),
        "two packets not fetched": lambda s: Usb(usb_packets(random.Random(s), "dev", 8, 6), deaf=(3, 4), gap=20, seed=s),
    },
}
SCENARIOS["rules"] = {"five slots": lambda s: Rules(seed=s), "five slots, slow host": lambda s: Rules(seed=s, push_rate=.05)}
SCENARIOS["race in turn"] = {"UART, SPI and Manchester": race_mix}
SCENARIOS["race hot"] = {
    "another rate after a pause": lambda s: race_hot(s, 3000),
    "another rate without a pause": lambda s: race_hot(s, 0),
}
SCENARIOS["race unknown"] = {
    "a UART that is in no slot": race_unknown,
    "an inverted UART, empty dictionary": lambda s: race_unknown(s, inverted=True, known=False),
    "SPI that is in no slot": lambda s: race_unknown(s, clocked=True),
}
SCENARIOS["race faults"] = {
    "one of two wires breaks": race_failover,
    "damaged words": race_noise,
    "the end of a frame looks like a sync header": race_half_header,
    "started in the middle of a frame": race_middle,
}
SCENARIOS["bridge"] = {
    "UART to an inverted clocked link, words of 6 bits": lambda s: bridge_pair(s, 0, 1, other=Rule(20, ("frame", "clock", "data"), 0x20, "clocked", bits=6, msb=True, clkinv=True)),
    "clocked link to a differential UART": lambda s: bridge_pair(s, 2, 3, size=3, gap=(15, 40), skip=18),
    "clocked link to Manchester, words of 5 bits and CRC-15": lambda s: bridge_pair(s, 2, 7, size=6, gap=(60, 90), other=Rule(9, ("data",), 0x23, code="manchester", bits=5, sync=0xD5, crc="crc15+ones", msb=True)),
    "Manchester to a clocked link, lowest bit first": lambda s: bridge_pair(s, 4, 1, size=6, other=Rule(20, ("frame", "clock", "data"), 0x20, "clocked")),
    "Manchester to Manchester with another CRC": lambda s: bridge_pair(s, 4, 5, size=6),
    "UART to Manchester without a CRC": lambda s: bridge_pair(s, 0, 5, gap=(50, 70), other=Rule(9.5, ("-", "data"), 0x22, code="manchester", sync=0x3A, msb=True)),
    # the shortest symbols of docs/FIRMWARE.md, each exact to the clock.  One clock less, and the instructions between two words make one of them longer
    "clocked link to the fastest UART": lambda s: bridge_pair(s, 2, 3, size=6, gap=(60, 90), skip=45, slack=.01, other=Rule(5, ("-", "-", "data", "data"), 0x21, "differential")),
    "clocked link to the fastest clocked link": lambda s: bridge_pair(s, 2, 1, size=6, gap=(60, 90), slack=.01, other=Rule(8, ("frame", "clock", "data"), 0x20, "clocked", msb=True)),
    "clocked link to the fastest Manchester": lambda s: bridge_pair(s, 2, 7, size=6, gap=(60, 90), slack=.01, other=Rule(9, ("data",), 0x23, code="manchester", sync=0xD5, crc="crc16+ones+inv")),
}
SCENARIOS["bridge hot"] = {"both sides change while it runs": bridge_hot, "away from a UART in the middle of a byte": bridge_away, "empty slots": bridge_empty, "slots without a rate": bridge_no_ticks, "from a slow line to a fast one": bridge_slow}
SCENARIOS["inline_stamp_relay"] = {
    "good and damaged frames": lambda s: Relay([("good", 5), ("crc", 7), ("good", 1), ("cut", 6), ("bare", 0), ("empty", 0), ("good", 12), ("short", 9), ("odd", 4), ("stuck", 5), ("good", 30)], gap=1200, seed=s),
    "the fastest clock, started during a frame": lambda s: Relay([("joined", 30), ("good", 20), ("cut", 4), ("good", 40)], 7.5, 450, jitter=.6, seed=s),
    "a slow link": lambda s: Relay([("good", 4), ("crc", 7), ("good", 6), ("good", 2), ("crc", 1)], 60.3, 2000, seed=s),
    "short pauses": lambda s: Relay([("good", n) for n in (6, 9, 7, 6, 12, 5, 8)], 8, 100, seed=s),
    "more than can go out": relay_flood,
    "much more than can go out, no pauses": lambda s: Relay([("flood", 5 + (7 * i + s) % 9) for i in range(24)], 8, 130, 1_200_000, seed=s),
}
SCENARIOS["can_bus"] = {
    "500 kbit/s": can_mix,
    "1 Mbit/s, long cable": lambda s: can_mix(s, 8, rate=1_000_000, delay=12),
    "node 0.4 % fast": lambda s: can_mix(s, 6, error=.004),
    "node 0.4 % slow": lambda s: can_mix(s, 6, error=-.004),
    "two begin at the same time": can_rivals,
    "two begin at the same time, 1 Mbit/s, long cable": lambda s: can_rivals(s, rate=1_000_000, delay=15),
    "damaged frames, nobody acknowledges": can_faults,
    "the end of a frame": can_ends,
    "error flags, no transceiver, a host that does not listen": can_trouble,
    "slow host": can_slow,
}
SCENARIOS["jtag_tap"] = {
    "both, wired together": lambda s: Jtag("loop", visits=10, seed=s),
    "controller, 1 MHz": lambda s: Jtag("controller", seed=s),
    "controller, 4 MHz, slow host": lambda s: Jtag("controller", rate=4_000_000, push_rate=.02, pop_rate=.02, delay=2, seed=s),
    "controller, answers fetched late": lambda s: Jtag("controller", rate=4_000_000, pop_rate=.002, delay=1, visits=6, seed=s),
    "TAP, the host does not listen": lambda s: Jtag("tap", 14, visits=45, deaf=True, seed=s),
    "TAP, 2.5 MHz": lambda s: Jtag("tap", 12, visits=25, seed=s),
    "TAP, 1 MHz, no answers": lambda s: Jtag("tap", 30.3, visits=15, answers=0, seed=s),
}
SCENARIOS["ps2_host"] = {
    "both directions": lambda s: Ps2([("good", 0x1C), ("ack", 0xED), ("good", 0xFA), ("ack", 2 + s), ("noise", 0), ("good", 0xF0), ("good", 0x80 + s)], khz=10, seed=s),
    "damaged bytes": lambda s: Ps2([("parity", 0x33 + s), ("good", 0xFF), ("cut", 0x55), ("good", 0), ("stop", 0x81), ("nak", 0xF3), ("good", 0x12 + s)], khz=16.7, seed=s),
    "no device, then one": lambda s: Ps2([("dead", 0xFF), ("late", 0xF4), ("good", 0xAA)], 2_000_000, 10, 2, seed=s),
    "the device stops in a byte": lambda s: Ps2([p for n in ("cut1", "cut2", "cut9", "cut10", "low1", "low5", "low10") for p in ((n, 0x5A), ("good", 0x31 + s))], 2_000_000, 16.7, 2, seed=s),
    "the device stops in a command": lambda s: Ps2([p for n in ("halt1", "halt8", "halt9", "halt10", "hold1", "hold4", "hold9", "jam", "wedge") for p in ((n, 0x5A), ("ack", 0x31 + s))], 2_000_000, 16.7, 2, seed=s),
    "the host does not listen": lambda s: Ps2([("good", 0x10 + n) for n in range(5)], deaf=36_000, seed=s),
    "both at the same time": lambda s: Ps2([("clash", 0x1C + s), ("clash", 0x5A), ("clash", 0xE0), ("good", 0x77)], seed=s),
}
for _m in range(4):
    SCENARIOS[f"spi_controller mode {_m}"] = {
        "1.1 MHz": lambda s, m=_m: SpiController(m, 1_100_000, (1, 9, 2), seed=s),
        "6 MHz": lambda s, m=_m: SpiController(m, 6_000_000, (1, 12, 2, 5), seed=s),
        "4.5 MHz, bytes sent late": lambda s, m=_m: SpiController(m, 4_500_000, (2, 6, 1), seed=s, push_rate=.01),
        "4.5 MHz, answers fetched late": lambda s, m=_m: SpiController(m, 4_500_000, (2, 14, 1), seed=s, pop_rate=.003),
        "10 MHz": lambda s, m=_m: SpiController(m, 10_000_000, (3, 9), seed=s),
        "3.75 MHz, both programs wired together": lambda s, m=_m: SpiLoop(m, 3_750_000, (1, 9, 2), seed=s),
    }
    SCENARIOS[f"spi_target mode {_m}"] = {
        "1 MHz": lambda s, m=_m: SpiTarget(m, 30, seed=s),
        "5 MHz, shortest times": lambda s, m=_m: SpiTarget(m, 6, (8, 40, 16, 8, 24), lead=6, gap=8, skew=.5, seed=s),
        "3.1 MHz, broken off, other traffic": lambda s, m=_m: SpiTarget(m, 9.7, (3, 8, 16, 1, 0, 0, 13, 8, 23, 7, 8, 8), noise=True, skew=1, seed=s),
        "few answers": lambda s, m=_m: SpiTarget(m, 12.3, (8, 16, 5, 24, 8), answers=4, seed=s),
        "answers only between the frames": lambda s, m=_m: SpiTarget(m, 8, (16, 0, 8, 32, 0, 5, 8), gap=60, start=60, in_gap=True, seed=s),
        "host does not listen": lambda s, m=_m: SpiTarget(m, 8, (48, 40), overflow=True, seed=s),
        "started during a frame": lambda s, m=_m: SpiTarget(m, 12.7, (32, 8, 16), start=-250, answers=3, seed=s),
    }


def test_names():
    """{name for the make targets: (title, function of the seed)}"""
    return {f"{g.replace(' ', '_')}_{i}": (f"{g}, {title}", make) for g, sc in SCENARIOS.items() for i, (title, make) in enumerate(sc.items())}


if __name__ == "__main__":
    print(*test_names())
