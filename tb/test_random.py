"""Constrained-random tests.

test_boards (on proto_core): the random boards of fuzz.py, with the RTL and model/emu_model.py in lockstep.
test_host_link (on the pins of the top level, also on the netlist): random SPI transactions of every kind and length, at random speeds, broken
off after any bit, while the threads run small programs.  HostModel says what every answer has to be, byte by byte, from docs/HOST.md.
"""
import os
import random
from collections import Counter

import cocotb
from cocotb.triggers import ClockCycles, Timer

import fuzz                                    # also puts toolchain/ and model/ on the path
import asm
from host import CS_N, ID, MOSI, POP, PUSH, RPROG, RUN, SCK, STATUS, WPROG
from test_protocols import run_scenario
from test_top import CLK_PS, GATES, boot, outputs

SHARD = int(os.environ.get("SHARD", "0"))
CLOCKS = int(os.environ.get("RANDOM_CLOCKS", "40000"))
TRANSACTIONS = int(os.environ.get("RANDOM_TRANSACTIONS", "40" if GATES else "250"))


@cocotb.test()
async def test_boards(dut):
    clocks, seen = 0, Counter()
    while clocks < CLOCKS:
        seed = SHARD * 1_000_000 + sum(seen.values())
        name, text, board = fuzz.draw(seed)
        dut._log.info(f"board {seed}: {text}")
        await run_scenario(dut, board)
        clocks += board.c
        seen[name] += 1
    dut._log.info(f"{clocks} clocks of {sum(seen.values())} boards compared: {dict(seen)}")


# ------------------------------------------------------------------ the host link
# What the threads do.  Every program first says with the shared flags that it was started: a thread sets its own one and clears that of the other.
START = "setf {t} | clrf {o}\n"
PROGRAMS = {
    "echo": "l: pull x\n xor x, x, {key}\n push x\n jmp l",
    "echo.nb": "l: pull x\n xor x, x, {key}\n push.nb x\n jmp l",
    "illegal": ".word 0xF0000000",
    "late": "mov per, 1\n tstart\n nop\n nop\n nop\n halt",
}
KEY = (0x5A, 0xC3)
WORDS = {(kind, t): asm.assemble((START + src).format(t=t, o=1 - t, key=KEY[t])).words[0] for kind, src in PROGRAMS.items() for t in range(2)}
FREE = 8                                       # the words from here on belong to no program
DEPTH = 16 if GATES else 64                    # the netlist is slow, and test_program_words_* of test_top.py cover its whole store


class HostModel:
    """The chip as the host sees it.  The threads need less time for what they do than a byte takes on the wire, so they are always done
    with one byte when the next is complete; react() is what they do meanwhile."""

    def __init__(self):
        self.imem = [[None] * 64 for _ in range(2)]
        self.reset()

    def reset(self):
        self.run, self.kind = [0, 0], [None, None]
        self.tx, self.rx, self.hand = [[], []], [[], []], [None, None]
        self.err = [{"halted": 0, "illegal": 0, "rxovf": 0, "overrun": 0} for _ in range(2)]
        self.pc, self.flags = [0, 0], 0
        self.new = ()                          # threads that the last byte has started

    def program(self, t):
        return next((k for k in PROGRAMS if self.imem[t][:len(WORDS[k, t])] == WORDS[k, t]), None)

    def set_run(self, mask):
        new = [t for t in range(2) if mask >> t & 1 and not self.run[t]]
        for t in range(2):
            if not mask >> t & 1 or t in new:
                self.hand[t], self.pc[t], self.err[t] = None, 0, dict.fromkeys(self.err[t], 0)
            self.run[t] = mask >> t & 1
            self.kind[t] = self.program(t)
        self.new = new

    def react(self):
        if self.new:                           # both flags if they were started together: setting wins
            self.flags = self.flags & ~sum(2 >> t for t in self.new) | sum(1 << t for t in self.new)
        for t in range(2):
            if not self.run[t]:
                continue
            kind, e = self.kind[t], self.err[t]
            if kind == "illegal":
                e["illegal"] = e["halted"] = 1
                self.pc[t] = 1
            elif kind == "late":
                e["overrun"] = e["halted"] = 1
                self.pc[t] = 6
            else:
                while True:
                    if self.hand[t] is None and self.tx[t]:
                        self.hand[t] = self.tx[t].pop(0) ^ KEY[t]
                    if self.hand[t] is None or (kind == "echo" and len(self.rx[t]) == 8):
                        break
                    if len(self.rx[t]) < 8:
                        self.rx[t].append(self.hand[t])
                    else:
                        e["rxovf"] = 1
                    self.hand[t] = None
                self.pc[t] = 1 if self.hand[t] is None else 3
        self.new = ()

    def status(self):
        v = 0
        for t in range(2):
            e = self.err[t]
            v |= (bool(self.rx[t]) << 3 | (len(self.tx[t]) == 8) << 2 | e["halted"] << 1 | (e["illegal"] | e["rxovf"] | e["overrun"])) << 4 * t
        return v

    def answer(self, op, t, i):
        """The byte that comes back with data byte i; None if docs/HOST.md does not say."""
        if op == STATUS:
            e = self.err[t]
            return (e["halted"] << 7 | e["illegal"] << 6 | e["rxovf"] << 5 | e["overrun"] << 4 | self.flags, len(self.rx[t]), len(self.tx[t]), self.pc[t])[i % 4]
        if op == RPROG:
            word = self.imem[t][(self.addr + (i - 2) // 4) % 64] if i >= 2 else None
            return None if word is None else word >> 24 - 8 * ((i - 2) % 4) & 0xFF
        if op == POP:
            return self.rx[t][0] if self.rx[t] else 0
        if op == ID:
            return (0x50, 0x45, 0x02, 0x63)[i % 4]
        return self.status() if op in (WPROG, PUSH, RUN) else None

    def first_bit(self, op, t):
        """The host clocks out the first bit of a data byte."""
        if op == POP and self.rx[t]:
            self.rx[t].pop(0)

    def data(self, op, t, i, byte):
        """A data byte is complete."""
        if op in (WPROG, RPROG) and i == 0:
            self.addr, self.word = byte % 64, []
        elif op == WPROG:
            self.word.append(byte)
            if len(self.word) == 4:
                self.imem[t][self.addr] = int.from_bytes(bytes(self.word), "big")
                self.addr, self.word = (self.addr + 1) % 64, []
        elif op == PUSH and len(self.tx[t]) < 8:
            self.tx[t].append(byte)
        elif op == RUN:
            self.set_run(byte & 3)


class Link:
    def __init__(self, dut, h, rng):
        self.dut, self.h, self.rng, self.m, self.seen = dut, h, rng, HostModel(), Counter()
        self.history, self.ran, self.weights = [], Counter(), (6, 6)
        self.selected = False                  # CS# is low although no transaction has begun

    async def transaction(self, op, t, data, cut=None, reset=False):
        """cut: CS# goes high after that many bits, or the chip is reset instead.  Every answer that the document defines is compared, if SCK is
        slow enough for reading."""
        rng, h, m = self.rng, self.h, self.m
        reading = op in (STATUS, RPROG, POP, ID) or rng.random() < .5
        h.half = int(CLK_PS * rng.uniform(3.01 if reading or op == RUN else 2.01, 8 if rng.random() < .8 else 25))
        h.lead = int(CLK_PS * rng.uniform(5, 12))
        cut = 8 * (len(data) + 1) if cut is None else cut
        self.history = self.history[-5:] + [f"op {op} thread {t} data {[f'{b:02x}' for b in data]} cut after {cut} bits, half {h.half} ps"]
        want = m.status()
        if self.selected:                      # CS# has stayed low since a reset
            self.selected = False
        else:
            await h.select()
        for i, byte in enumerate([op << 4 | rng.getrandbits(3) << 1 | t] + list(data)):
            n = min(8, cut - 8 * i)
            if n <= 0:
                break
            if i:
                want = m.answer(op, t, i - 1)
                m.first_bit(op, t)
                if op == POP:
                    m.react()
            if reset and cut <= 8 * i + n:     # the last bit: SCK stays high, and what it causes is still on its way
                await h.bits(byte >> 9 - n, n - 1)
                h._pin(MOSI, byte >> 8 - n & 1)
                await Timer(h.half, unit="ps")
                h._pin(SCK, 1)
                m.data(op, t, i - 1, byte) if i and n == 8 else None
                break
            got = await h.bits(byte >> 8 - n, n)
            if want is not None and reading:
                self.seen["answers"] += 1
                assert got == want >> 8 - n, self.where(f"byte {i}: got {got:#x}, expected {want >> 8 - n:#x}")
            if i and n == 8:
                m.react()                      # what the byte before has caused was over long ago, but not before its answer was chosen
                m.data(op, t, i - 1, byte)
        if reset:
            await self.reset(op, t)
            return
        h.gap = int(CLK_PS * rng.uniform(3, 20))
        if op == RUN:                          # a thread that starts may have a full FIFO to work on
            h.gap += 40 * CLK_PS
        await h.deselect()
        m.react()
        if rng.random() < .3:
            await ClockCycles(self.dut.clk, 12)
            assert int(self.dut.uo_out.value) >> 7 == bool(m.rx[0] or m.rx[1]), self.where("MISO without CS# must tell if a byte is waiting")
            self.seen["waiting line"] += 1
        self.seen[f"op {op}"] += 1
        self.seen["broken off in a byte"] += cut % 8 != 0
        self.seen["broken off in the command"] += cut < 8

    async def reset(self, op, t):
        """At any point of the next clocks.  If CS# stays low all the time, the next bit is the first one of a command."""
        rng, dut, m = self.rng, self.dut, self.m
        await Timer(rng.randrange(1, 9 * CLK_PS), unit="ps")
        dut.rst_n.value = 0
        await Timer(1, unit="ns")
        assert outputs(dut) == (0, 0, 0) and not int(dut.uo_out.value) >> 7, self.where("outputs in reset")
        self.selected = rng.random() < .7
        self.h._pin(CS_N, 1 - self.selected)
        await Timer(rng.randrange(1, 5 * CLK_PS), unit="ps")
        self.h._pin(SCK, 0)
        await Timer(rng.randrange(1, 5 * CLK_PS), unit="ps")
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 8)
        if op == WPROG:                        # the last word may have been written just before the reset, or not
            m.imem[t][m.addr - 1 & 63] = None
        m.reset()
        self.seen["reset"] += 1
        self.seen["reset, CS# stays low"] += self.selected

    def where(self, text):
        return f"{text}; the last transactions: " + " / ".join(self.history)

    async def step(self):
        rng, m = self.rng, self.m
        t = rng.getrandbits(1)
        if rng.random() < .05:                 # for a while the host mostly sends, or mostly fetches
            self.weights = rng.choice(((12, 1), (1, 12), (6, 6)))
        op = rng.choices((STATUS, WPROG, RPROG, PUSH, POP, RUN, ID, rng.randrange(7, 16)), (4, 3, 3, *self.weights, 4, 1, 1))[0]
        if op in (WPROG, RPROG) and m.run[t]:
            t ^= 1
            if m.run[t]:
                op = rng.choice((PUSH, POP, STATUS))
        n = rng.choice((1, 2, 3, 5, rng.randrange(1, 14)))
        if op == WPROG:
            if m.program(t) is None or rng.random() < .3:      # a program, and it stays intact until the next one
                kind = min(PROGRAMS, key=lambda k: (self.ran[k], rng.random()))
                await self.transaction(WPROG, t, [0] + [w >> s & 0xFF for w in WORDS[kind, t] for s in (24, 16, 8, 0)])
                return
            first = rng.randrange(FREE, DEPTH)
            data = [first | rng.getrandbits(2) << 6] + list(rng.randbytes(min(4 * rng.randrange(1, 5) + rng.choice((0, 0, 1, 3)), 4 * (DEPTH - first))))
        elif op == RPROG:
            data = [rng.randrange(256) if DEPTH == 64 else rng.randrange(DEPTH - 4)] + list(rng.randbytes(1 + 4 * rng.randrange(1, 5)))
        elif op == RUN:
            if None in (m.program(0), m.program(1)):
                return
            data = [rng.getrandbits(8) for _ in range(rng.choice((1, 1, 2, 3)))]
        else:
            data = rng.randbytes(n)
        cut = rng.randrange(1, 8 * len(data) + 8) if rng.random() < .25 else None
        reset = rng.random() < .08             # everything but the programs is gone
        if reset and rng.random() < .5:        # often just when a byte is complete
            cut = 8 * rng.randrange(1, len(data) + 2)
        await self.transaction(op, t, data, cut, reset)
        if reset and rng.random() < .5:        # the same again: nothing of it may have been left
            await self.transaction(op, t, data)
        self.seen["both start at once"] += op == RUN and m.flags == 3
        for t in range(2):
            self.ran[m.kind[t]] += m.run[t]    # the program that has run for the shortest time is loaded next
            self.seen["FIFO to the thread full"] += len(m.tx[t]) == 8
            self.seen["FIFO to the host full"] += len(m.rx[t]) == 8
            self.seen["thread waits with a byte"] += m.hand[t] is not None
            for k, v in m.err[t].items():
                self.seen[k] += v


@cocotb.test()
async def test_host_link(dut):
    rng = random.Random(f"link-{SHARD}")
    link = Link(dut, await boot(dut), rng)
    link.m.react()
    for t in range(2):                         # the store has no reset: a word that was never written has no value to compare
        words = WORDS["echo", t] + [rng.getrandbits(32) for _ in range(DEPTH - len(WORDS["echo", t]))]
        await link.transaction(WPROG, t, [64] + [w >> s & 0xFF for w in words for s in (24, 16, 8, 0)])
    want = [f"op {i}" for i in range(7)] + ["broken off in a byte", "broken off in the command", "waiting line", "SCK without CS#", "both start at once", "reset, CS# stays low",
                                            "FIFO to the thread full", "FIFO to the host full", "thread waits with a byte", "halted", "illegal", "rxovf", "overrun"]
    if GATES:                                  # the netlist is slow: a few short runs, and what they have to contain is up to the RTL
        want = []
    n = 0
    while n < TRANSACTIONS or (n < 8 * TRANSACTIONS and not all(link.seen[k] for k in want)):      # until everything has happened
        n += 1
        if rng.random() < .1 and not link.selected:            # traffic for another chip on the same wires
            await link.h.bits(rng.getrandbits(11), 11)
            link.seen["SCK without CS#"] += 1
        await link.step()
    for t in range(2):                         # what is in the program store in the end
        await link.transaction(RUN, 0, [0])
        await link.transaction(RPROG, t, [0, 0] + [0] * 4 * DEPTH)
    seen = link.seen
    dut._log.info(f"{n} transactions, {seen['answers']} answers compared, {dict(sorted(seen.items()))}")
    missing = [k for k in want if not seen[k]]
    assert not missing, f"not exercised: {missing}"
