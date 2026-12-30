"""proto_core and model/emu_model.py side by side: the same inputs in every clock, and every register compared in every clock."""
import random

from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

from board import ILLEGAL, advance         # also puts toolchain/ and model/ on the path
from emu_model import CRCS, HUNT, N_THREADS, ROLES, Emu, Learner

CLK_PS = 16666                            # 60 MHz
# name, width: the order of `dbg` in src/proto_thread.sv, highest bits first
FIELDS = [("x", 16), ("y", 16), ("z", 16), ("osr", 16), ("isr", 16), ("per", 16), ("frac", 8), ("cfg", 16), ("crc", 32), ("poly", 32),
          ("pc", 16), ("tcnt", 16), ("tacc", 8), ("tick", 1), ("overrun", 1), ("rxovf", 1), ("illegal", 1), ("halted", 1),
          ("phase", 1), ("ones", 3), ("rx_last", 1), ("stufferr", 1), ("pad", 1)]


def pack(th):
    v = 0
    for name, width in FIELDS:
        v = v << width | int(getattr(th, name, 0))
    return v


def pack_units(e):
    """The signal units, in the order of `dbg` in proto_core.sv, and of `dbg` and `dbg_counts` in proto_learner.sv."""
    ln, th = e.learner, e.th
    v = 0
    for name, width in Learner.FIELDS:
        v = v << width | int(getattr(ln, name))
    counts = sum(ln.m[i][j] << 8 * (4 * i + j) for i in range(4) for j in range(4)) << 48 | sum(n << 8 * i for i, n in enumerate(ln.q))
    counts = counts << 24 | ln.read(ROLES) << 16 | sum(b << i for i, b in enumerate(ln.diff)) << 10 | sum(b << i for i, b in enumerate(ln.same)) << 4
    race = 0
    for value, width in ((e.race.solo, 1), (e.race.on, 1), (e.race.auto, 1), (e.race.locked, 1), (e.race.leader, 1), (e.race.learning, 1), (e.race.flip, 1), (e.race.tried[1], 1), (e.race.tried[0], 1),
                     *((getattr(e.race.lane[t], name), width) for name, width in (("slot", 3), ("score", 4), ("miss", 2), ("idle", 8), ("drain", 1)) for t in (1, 0))):
        race = race << width | int(value)
    race = race << 6 | e.race.begun[1] << 5 | e.race.begun[0] << 4 | e.race.first[1] << 2 | e.race.first[0]
    r, h, stream, rings = e.race, e.race.head, 0, 0
    for value, width in ((r.now, 16), (r.cycles % 60, 6), (r.frame is not None, 1), (r.src, 1), (h["idx"], 4), (h["left"], 5), (h["flags"], 6), (h["stamp"], 16), (h["crc"], 8),
                     (r.baud, 8), (r.div, 8), (r.bits, 4), (r.sh, 9)):
        stream = stream << width | int(value)
    for t in (1, 0):
        n = r.lane[t]
        assert len(n.valid) == n.cp - n.rp & 31 and len(n.new) == n.wp - n.cp & 31
        for name, width in (("wp", 5), ("cp", 5), ("rp", 5), ("ts", 16), ("want", 1), ("first", 1), ("lost", 1), ("merged", 1), ("errs", 1), ("cut", 1)):
            rings = rings << width | int(getattr(n, name))
    words = sum(w << 16 * (4 * s + i) for s, slot in enumerate(e.rules.slots) for i, w in enumerate(slot))
    b = e.race.bridge
    bridge = 0
    for v5 in (b.wp, b.cp, b.vp, b.rp):
        bridge = bridge << 5 | v5
    bridge = bridge << 18 | b.cut << 17 | b.hole << 16 | sum(v << i for i, v in enumerate(b.last))
    return [t.pll_n << 33 | t.pll_d << 17 | t.pll_acc << 1 | t.pll_tick for t in th] + [v, counts, e.hunter.read(CRCS), e.hunter.read(HUNT), race, stream, rings, words, bridge]


def unpack(v, fields=FIELDS):
    out = {}
    for name, width in reversed(fields):
        out[name], v = v & (1 << width) - 1, v >> width
    return out


class Lockstep:
    def __init__(self, dut):
        self.dut = dut
        self.emu = Emu()
        self.dbg = [dut.g_thr[t].u_thread.dbg for t in range(N_THREADS)]
        self.units = [dut.g_thr[t].dbg for t in range(N_THREADS)] + [dut.u_learner.dbg, dut.u_learner.dbg_counts, dut.crcs, dut.hunt_q, dut.u_race.dbg,
                                                                    dut.u_stream.dbg, dut.u_stream.dbg_rings, dut.u_dict.mem, dut.u_bridge.dbg]
        self.ui = self.uio = 0
        self.compared = 0
        self._idle()

    def _idle(self):
        """Host inputs for the coming clock; the methods below replace some of them."""
        self.h = {"thr": 0, "run": None, "prog": None, "push": None, "pop": False}

    async def start(self):
        d = self.dut
        d.rst_n.value = 0
        d.h_prog_re.value = 0
        self._apply()
        Clock(d.clk, CLK_PS, unit="ps").start()
        for _ in range(3):
            await RisingEdge(d.clk)
        d.rst_n.value = 1
        await RisingEdge(d.clk)            # the first clock out of reset clears the threads, which have no reset of their own
        self.emu.reset()
        self._model()

    def _apply(self):
        d, h = self.dut, self.h
        d.ui_in.value, d.uio_in.value = self.ui, self.uio
        d.h_thr.value = h["thr"]
        d.h_run_we.value, d.h_run.value = h["run"] is not None, h["run"] or 0
        d.h_prog_we.value = h["prog"] is not None
        d.h_addr.value, d.h_prog_d.value = h["prog"] or (0, 0)
        d.h_push.value, d.h_push_d.value = h["push"] is not None, h["push"] or 0
        d.h_pop.value = h["pop"]

    def _model(self):
        """One clock edge of the model with the inputs that the RTL has seen."""
        advance(self.emu, self.ui, self.uio, self.h)

    def compare(self):
        d, e, t = self.dut, self.emu, self.h["thr"]
        for i in range(N_THREADS):
            got, want = int(self.dbg[i].value), pack(e.th[i])
            if got != want:
                g, w = unpack(got), unpack(want)
                diff = {k: f"rtl {g[k]:#x}, model {w[k]:#x}" for k in g if g[k] != w[k]}
                raise AssertionError(f"clock {e.cycle}, thread {i}: {diff}; last instructions {self.last(i)}")
        want = pack_units(e)
        got = [int(s.value) for s in self.units]
        if got != want:
            names = ("time base 0", "time base 1", "learner", "matrix", "CRC hypotheses", "hunt", "race", "data objects", "rings", "rules", "bridge")
            diff = {n: f"rtl {g:#x}, model {w:#x}" for n, g, w in zip(names, got, want) if g != w}
            if got[2] != want[2]:
                g, w = (unpack(v[2], Learner.FIELDS) for v in (got, want))
                diff["learner"] = {k: f"rtl {g[k]:#x}, model {w[k]:#x}" for k in g if g[k] != w[k]}
            raise AssertionError(f"clock {e.cycle}: {diff}; last instructions {self.last(0)} {self.last(1)}")
        got = {"uo": d.uo_out, "uio": d.uio_out, "oe": d.uio_oe, "flags": d.h_flags, "run": d.run, "in": d.in_lvl, "edge": d.in_edge,
               "tx level": d.h_tx_level, "rx level": d.h_rx_level, "rx_avail": d.rx_avail, "tx_full": d.tx_full, "pc": d.h_pc}
        want = {"uo": e.uo_out, "uio": e.uio_out, "oe": e.uio_oe, "flags": e.flags, "run": e.run[0] | e.run[1] << 1, "in": e.s2,
                "edge": e.s2 ^ e.s3, "tx level": len(e.tx[t].q), "rx level": len(e.rx[t].q),
                "rx_avail": sum((not e.rx[i].empty) << i for i in range(2)), "tx_full": sum(e.tx[i].full << i for i in range(2)), "pc": e.th[t].pc}
        if not e.rx[t].empty:
            got["head"], want["head"] = d.h_pop_d, e.rx[t].q[0]
        bad = {k: f"rtl {got[k].value}, model {want[k]:#x}" for k in want if int(got[k].value) != want[k]}
        assert not bad, f"clock {e.cycle}: {bad}; last instructions {self.last(0)} {self.last(1)}"
        self.compared += 1

    def last(self, t):
        return [f"{c}:{pc}:{w:08x}" for c, th, pc, w in (self.emu.trace or [])[-12:] if th == t]

    async def clock(self, ui=None, uio=None, **host_inputs):
        """One clock with these inputs.  The state is compared just before the edge that ends it."""
        self.ui = self.ui if ui is None else ui
        self.uio = self.uio if uio is None else uio
        self._idle()
        self.h.update(host_inputs)
        self._apply()
        await RisingEdge(self.dut.clk)
        self.compare()
        self._model()

    async def load(self, thread, words):
        """The rest of the bank is filled with reserved words, so that leaving the program shows up."""
        for a in range(self.emu.depth):
            await self.clock(thr=thread, prog=(a, words[a] if a < len(words) else ILLEGAL))


# ------------------------------------------------------------------ random programs
def program(rng, depth):
    """Random instructions.  Most branches lead a little forwards: with targets anywhere a thread is soon caught in a tiny loop."""
    words = [word(rng) for _ in range(depth)]
    for a in range(1, depth - 1):                             # a constant and a branch on it: random values are never equal
        if rng.random() < 0.07:
            r, k = rng.randrange(5), rng.choice((0, 1, 1, 2, 0xFFF))
            words[a] = 0x81000000 | r << 20 | k
            words[a + 1] = 0x90000000 | rng.choice((1, 2, 3, 4, 5, 6, 9)) << 24 | r << 20 | rng.choice((k, k, rng.randrange(4))) << 8
    for a, w in enumerate(words):
        if (not w >> 31 or w >> 28 == 9) and rng.random() < 0.85:
            words[a] = w & ~0xFF | (a + rng.randrange(2, 7)) & 0xFF
    for a in range(2, depth - 3):                             # fill a FIFO until it is full, or empty it: a loop of three
        if rng.random() < 0.02:
            push = rng.getrandbits(1)
            words[a] = 0xA4000000 | push << 27 | rng.randrange(5) << 20
            words[a + 1] = 0x90000000 | (10 + push) << 24 | a + 3
            words[a + 2] = 0x00000200 | a
    if rng.random() < 0.8:                                    # a running timer, or the first wait for a tick is the last instruction
        words[0] = 0x81500000 | rng.randrange(1, 40)
    if rng.random() < 0.4:                                    # a line code with rows of ones, in both directions
        a = rng.randrange(3, depth - 8)
        cfg = rng.getrandbits(11) | rng.choice((1, 2, 2, 3, 3, 3, 3)) << 11
        shift = rng.choice((4 << 21, 5 << 21, 7 << 21, 1 << 10, 1 << 10, 1 << 10, 1 << 10, 4 << 21 | 1 << 10)) | rng.getrandbits(4) << 17 | rng.choice((0, 1 << 28))
        words[a:a + 4] = [0x81700000 | cfg, 0x81300000 | rng.choice((0xFFFF, rng.getrandbits(16) | rng.getrandbits(16))),
                          0x81000000 | rng.randrange(8, 40), shift | 1 << 8 | a + 3]
    if rng.random() < 0.4:                                    # the rational time base instead of the timer
        a = rng.randrange(3, depth - 8)
        words[a:a + 3] = [0xC9000000 | rng.randrange(1, 9), 0xC9010000 | rng.randrange(1, 90), 0x81700000 | 1 << 13 | rng.getrandbits(13)]
    for a in rng.sample(range(2, 14), 3):                     # each signal register now and then, early enough to be reached
        put = rng.random() < .4
        number = rng.choice((1, 2, 7, 10, 11, 12, 12, 16, 17, 18, 19) if put else (*range(14), *range(16, 30)))
        words[a] = 0xC0000000 | put << 27 | (number >> 4) << 25 | (rng.getrandbits(1) << 24 if put else rng.randrange(5) << 20) | (number & 15) << 16 | rng.getrandbits(16)
    if rng.random() < 0.5:                                    # a CRC register that is not 0
        words[1] = 0x81800000 | rng.getrandbits(16)
    return words


def word(rng):
    """A random instruction.  Every bit can be anything, but the mix keeps the threads running and the timer busy."""
    r = rng.random()
    w = rng.getrandbits(32)
    if r < 0.42:                                              # event
        w &= 0x7FFFFFFF
        if rng.random() < 0.6:
            w &= ~(7 << 28)                                   # no wait
        return w
    if r < 0.66:                                              # ALU
        w = 1 << 31 | w & 0x0FFFFFFF
        k = rng.random()
        if k < 0.35:                                          # mov or add of a small constant
            w = w & ~(6 << 25) | 1 << 24
            w = w & ~0xFFFF | rng.randrange(12)
        if k < 0.12:
            w = w & ~(0xF << 20) | rng.choice((5, 0)) << 20   # a short period or loop
        elif k > 0.85:
            w = 1 << 31 | 1 << 24 | 7 << 20 | rng.getrandbits(16)      # mov cfg
        elif rng.random() < 0.6 and w >> 20 & 15 == 12:
            w ^= 8 << 20                                      # fewer jumps to anywhere
        return w
    if r < 0.80:                                              # branch
        w = 0x90000000 | w & 0x0FFFFFFF
        if rng.random() < 0.5:
            w = w & ~(0xFFF << 8) | rng.randrange(4) << 8
        if rng.random() < 0.2:
            w = w & ~(15 << 24) | rng.choice((10, 11, 12, 13)) << 24      # FIFO states and flags, which change rarely
        if w >> 24 & 15 == 15 and rng.random() < 0.95:
            w &= ~(1 << 24)
        return w
    if r < 0.88:                                              # signal units: mostly their registers, and fractions that give many ticks
        w = 0xC0000000 | w & 0x0FFFFFFF
        if rng.random() < 0.9:
            put, number = w >> 27 & 1, rng.randrange(14) if rng.random() < 0.7 else rng.randrange(16, 30)
            if put:
                number = rng.choice((0, 1, 2, 7, 10, 11, 12, 16, 17, 18, 19) if rng.random() < 0.97 else (9,))      # a race starts the threads again and again
            w = w & ~(1 << 25 | 15 << 16) | (number & 15) << 16 | (number >> 4) << 25
        if rng.random() < 0.7 and w >> 16 & 15 < 2 and not w >> 25 & 1:
            w = w & ~0xFFFF | rng.randrange(1, 40)
        if w >> 27 & 1 == 0 and w >> 20 & 15 == 12 and rng.random() < 0.8:
            w ^= 8 << 20
        return w
    if r < 0.94:                                              # FIFO
        w = 0xA0000000 | w & 0x0FFFFFFF
        return w | 1 << 26 if rng.random() < 0.7 else w       # more that do not block: a FIFO can be empty or full for long
    if r < 0.985:                                            # control
        w = 0xB0000000 | w & 0x0FFFFFFF
        if rng.random() < 0.9:
            w &= ~(1 << 5)                                    # rarely halt
        if rng.random() < 0.5:
            w &= ~3
        if rng.random() < 0.6:
            w &= ~(1 << 6)
        if rng.random() < 0.5:
            w &= ~(15 << 8)                                   # setting wins, so the flags would mostly be set
        return w
    return w


def describe(w):
    """The coverage points of an instruction, from the bit positions in docs/ISA.md."""
    if not w >> 31:
        return [f"wait {w >> 28 & 7}", f"slot A {w >> 21 & 7}", f"slot B {w >> 15 & 3}", f"in {w >> 10 & 1}", f"next {w >> 8 & 3}"]
    fmt = w >> 28 & 7
    if fmt == 0:
        return [f"alu {w >> 25 & 7} imm {w >> 24 & 1}", f"rd {w >> 20 & 15}", f"ra {w >> 16 & 15}"]
    if fmt == 1:
        return [f"branch {w >> 24 & 15}"]
    if fmt == 2:
        return [f"fifo push {w >> 27 & 1} nb {w >> 26 & 1} high {w >> 25 & 1}"]
    if fmt == 3:
        return [f"control wait {w >> 21 & 7}"] + [f"control bit {i}" for i in range(16) if w >> i & 1 and i != 7]
    if fmt == 4:
        n = w >> 16 & 15 | (w >> 25 & 1) << 4
        return [f"sput {n} imm {w >> 24 & 1}" if w >> 27 & 1 else f"sget {n}"]
    return ["reserved"]


def new_rng(shard, salt):
    return random.Random(f"{salt}-{shard}")
