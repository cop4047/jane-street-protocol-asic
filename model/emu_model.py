"""Cycle-accurate golden model of the pin-protocol processor (docs/ISA.md).

One call of Emu.step() is one rising clock edge.  Everything an instruction reads is the state before the edge, everything
it writes is visible after it, exactly as flip-flops behave; the RTL is compared with this model clock by clock.

The instruction words are decoded here from the bit positions in docs/ISA.md, on purpose without toolchain/isa.py.
"""
from collections import deque

M16 = 0xFFFF
N_THREADS = 2
CFG_MASK = 0x3FFF              # the other bits are reserved: they read as zero

# register numbers
X, Y, Z, OSR, ISR, PER, FRAC, CFG, CRCL, CRCH, POLYL, POLYH, PC, PINS, UO, UIO = range(16)
W_NONE, W_TICK, W_RISE, W_FALL, W_EDGE, W_HIGH, W_LOW, W_EDGE_OR_TICK = range(8)
A_NOP, A_LO, A_HI, A_TGL, A_OUT, A_OUTOD, A_Z, A_OUTDIFF = range(8)
B_NOP, B_LO, B_HI, B_Z = range(4)
LC_NONE, LC_NRZI, LC_MANCH, LC_USB = range(4)          # line codes, cfg bits 12:11
# registers of sget and sput
PLL_N, PLL_D, LEARN, ROLES, UNIT_N, UNIT_D, PAIRS, HUNT, CRCS = range(9)
SINGLE, CLOCKED, DIFFERENTIAL, REDUNDANT = range(4)    # redundancy mode of the learner
QUIET, CLOCK, DATA, FRAME = range(4)                   # what it takes a pin for


def crc_step(crc, poly, bit):
    """One bit through the right-shifting LFSR.  The highest power of the remainder is in bit 0."""
    return (crc >> 1) ^ (poly if (crc ^ bit) & 1 else 0)


def width_mask(poly):
    """Ones in every bit at or below the highest one of the polynomial: the CRC's width follows from it."""
    return (1 << poly.bit_length()) - 1


def pll_step(acc, n, d, load=False, half=False):
    """One clock of the rational time base: n/d ticks per clock.  Returns the new accumulator and whether the next clock has a tick."""
    if d == 0:
        return 0, False
    acc = (d // 2 if half else 0) if load else acc
    acc += n
    return ((acc - d) & M16, True) if acc >= d else (acc, False)


class Learner:
    """What is on ui[3:0]?  Finds the busiest pin, measures its shortest symbol, then counts 128 edges and compares all pins (docs/ISA.md, 6).

    A pin has to keep a new level for two clocks, else it was a glitch.  An edge is compared with the levels of the clock after it, so that a partner pin may
    change one clock later."""
    IDLE, FIND, TMIN, AVG, MEAS, EVAL = range(6)
    PAIRS = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)]
    # name, width: the order of `dbg` in src/proto_learner.sv, highest bits first
    FIELDS = [("state", 3), ("done", 1), ("mask", 4), ("f", 4), ("e1", 4), ("prim", 2), ("synced", 1), ("rc", 16), ("tmin", 16), ("cnt", 6), ("n", 8), ("d", 16),
              ("acc", 16), ("tick", 1), ("u", 4), ("w0", 8), ("w1", 8), ("hm", 8), ("hg", 8), ("sync", 1), ("sc", 3), ("susp", 1), ("syncbad", 1), ("fn", 8), ("fd", 16),
              ("k", 4),
              ("mode", 2), ("partner", 2), ("code", 2), ("ok", 1)]

    def __init__(self):
        for name, _ in self.FIELDS:
            setattr(self, name, 0)
        self.role = [QUIET] * 4
        self.diff, self.same = [0] * 6, [0] * 6
        self._clear()

    def _clear(self):
        self.m = [[0] * 4 for _ in range(4)]   # m[i][j]: edges of pin j while pin i is low; m[j][j]: all edges of pin j
        self.q = [0] * 6                       # per pair (a, b): edges of b after which both have the same level

    def read(self, r):
        if r == LEARN:
            return self.mode | self.code << 2 | self.prim << 4 | self.partner << 6 | self.ok << 8 | (self.state != self.IDLE) << 14 | self.done << 15
        if r == ROLES:
            return sum(v << 2 * i for i, v in enumerate(self.role))
        if r == PAIRS:
            return sum(v << i for i, v in enumerate(self.diff)) | sum(v << 8 + i for i, v in enumerate(self.same))
        return self.n if r == UNIT_N else self.d

    def step(self, lvl, edges, command):
        """lvl, edges: ui[3:0] as the threads see them in this clock.  command: what a thread writes to `learn`, or None."""
        arm, stop = command is not None and command & 1, command is not None and command & 2
        before, self.f = self.f, self.f & edges | lvl & ~edges
        if arm:
            f = self.f
            self.__init__()
            self.mask, self.state, self.f = command >> 4 & 15 or 15, self.FIND, f
            return
        if self.state == self.IDLE:
            self.e1 = self.acc = self.tick = self.u = 0
            return
        level = [self.f >> i & 1 for i in range(4)]
        e1, self.e1 = self.e1, (self.f ^ before) & self.mask
        state, run, pe = self.state, self.rc, e1 >> self.prim & 1
        u = min(self.u + self.tick, 10)
        self.rc = 1 if pe else min(run + 1, M16)
        if state == self.MEAS:                 # units of the run so far, rounded: the time base starts half a unit ahead
            self.acc, self.tick = pll_step(self.acc, self.n, self.d, pe, True)
            self.u = 0 if pe else u
        else:
            self.acc = self.tick = self.u = 0
        e = [self.m[i][i] for i in range(4)]
        short = pe and self.synced and run < self.tmin - self.tmin // 4

        if stop and state != self.EVAL:
            if state == self.MEAS and self.synced:
                self.state, self.k = self.EVAL, 0
            else:
                self.state, self.done = self.IDLE, 1
        elif state == self.FIND:
            self._count(e1, level)
            self._begin([i for i in range(4) if e[i] >= 16])
        elif state == self.TMIN and pe:
            if self.synced:
                self.tmin = min(self.tmin, run)
                self.cnt += 1
                if self.cnt == 16:
                    self.state = self.AVG
                    self._average()
            self.synced = 1
        elif state == self.AVG and pe:
            unit = run <= self.tmin + self.tmin // 2 + (self.tmin < 4)
            if short:                          # the runs before were not the shortest ones
                self.tmin = run
                self._average()
            else:
                full = unit and self.d + run > M16
                if unit and not full:
                    self.n, self.d = self.n + 1, self.d + run
                self.cnt += 1
                if self.n == 16 or full or self.cnt == 64:
                    if self.n == 0:
                        self.n, self.d = 1, self.tmin
                    self.state, self.synced, self.cnt = self.MEAS, 0, 0
        elif state == self.MEAS:
            if pe and not self.synced:
                self.synced = 1
            elif short:
                self.tmin, self.state = run, self.AVG
                self._average()
                self._clear()
            elif max(e) >= 128:
                if e[self.prim] >= 96:
                    self.state, self.k = self.EVAL, 0
                else:                          # another pin is the busiest one now
                    self._forget()
                    self._begin([i for i in range(4) if e[i] >= 128])
            elif self.synced:
                self._count(e1, level)
                if pe:
                    self._classify(u, level[self.prim] ^ 1, run)
        elif state == self.EVAL:
            self._evaluate(e)

    def _begin(self, busy):
        if busy:
            self.prim, self.synced, self.cnt, self.tmin, self.state = busy[0], 0, 0, M16, self.TMIN
            self._clear()

    def _average(self):
        """The runs of the busiest pin say nothing any more, because its symbol is measured again."""
        self.n = self.d = self.cnt = 0
        self._forget()

    def _forget(self):
        self.w0 = self.w1 = self.hm = self.hg = self.sync = self.sc = self.susp = self.syncbad = self.fn = self.fd = 0

    def _count(self, e1, level):
        for j in range(4):
            if e1 >> j & 1:
                for i in range(4):
                    self.m[i][j] += i == j or not level[i]
        for k, (a, b) in enumerate(self.PAIRS):
            self.q[k] += e1 >> b & 1 and level[a] == level[b]

    def _classify(self, u, was, run):
        """A run of the busiest pin with that level has ended, u units long (10: or longer)."""
        u = max(u, 1)                          # not much shorter than the shortest run: one unit, even if that is a bit longer on average
        if u != 10 and run != M16 and self.fd + run <= M16 and self.fn + u <= 255:
            self.fn, self.fd = self.fn + u, self.fd + run
        if u != 1:
            if was:
                self.w1 += 1
            else:
                self.w0 += 1
        self.hg += u == 10                     # the longest run of a UART has 9 units, of USB 7 and the EOP
        self.hm += u not in (1, 2, 10)
        if u == 10:                            # a pause: does the next burst begin like a SYNC, with six single units and then a longer run?
            self.sc, self.susp = 7, 0
        elif self.sc == 7 and u != 1 and not self.susp:
            self.susp = 1                      # a single pulse between two pauses is no burst
        elif self.sc:
            if self.susp or (u == 1) != (self.sc > 1):
                self.syncbad, self.sc, self.susp = 1, 0, 0
            else:
                self.sc -= 1
                self.sync |= self.sc == 0

    def _evaluate(self, e):
        k, p = self.k, self.prim
        ep, wide = e[p], self.w0 + self.w1
        self.k += 1
        if k < 6:
            a, b = self.PAIRS[k]
            if min(e[a], e[b]) >= 32 and 2 * e[a] >= e[b] and 2 * e[b] >= e[a]:
                self.diff[k] = int(4 * self.q[k] <= e[b])
                self.same[k] = int(4 * (e[b] - self.q[k]) <= e[b])
                if p in (a, b) and self.mode == SINGLE and (self.diff[k] or self.same[k]):
                    self.mode, self.partner = DIFFERENTIAL if self.diff[k] else REDUNDANT, a + b - p
        elif k < 10:
            j = k - 6
            low, during = self.m[p][j], self.m[j][p]
            if j == p or e[j] == 0:
                pass
            elif 16 * min(during, ep - during) <= ep and 4 * e[j] <= ep:
                self.role[j] = FRAME
            else:
                self.role[j] = DATA
                if 16 * min(self.w0, self.w1) <= ep and e[j] >= 8 and 8 * min(low, e[j] - low) <= 3 * e[j] and self.mode != CLOCKED:
                    self.mode, self.partner = CLOCKED, j
        else:
            ones, twos = ep - wide, wide - self.hm - self.hg
            self.role[p] = CLOCK if self.mode == CLOCKED else DATA
            if self.mode != CLOCKED:
                if 16 * self.hm <= ep and 8 * twos >= ep:
                    self.code = LC_MANCH
                elif self.sync and not self.syncbad:
                    self.code = LC_USB
            self.ok = int((self.n >= 4 or self.d >= 1 << 15) and self.fn > 0 and ep >= 16 and 8 * ones >= ep)
            if self.fn and self.mode != CLOCKED:
                self.n, self.d = self.fn, self.fd
            self.state, self.done, self.k = self.IDLE, 1, 0


class CrcHunter:
    """Which CRC do the frames end with?  Hypothesis 4 p + 2 o + i: polynomial p, register starts with ones if o, sent inverted if i."""
    POLYS = (0x14, 0xE0, 0x4CD1, 0x8408)       # CRC-5 (USB), CRC-8 (0x07), CRC-15 (CAN), CRC-16 (CCITT), written as in `poly`

    def __init__(self):
        self.crc = [[0, width_mask(p)] for p in self.POLYS]
        self.alive, self.frames, self.seen, self.source, self.on = 0, 0, 0, 0, 0
        self.magic = []                        # what is left if the CRC was sent inverted
        for p in self.POLYS:
            r = 0
            for _ in range(p.bit_length()):
                r = crc_step(r, p, 1)
            self.magic.append(r)

    def read(self, r):
        if r == CRCS:
            return self.alive
        return (max(self.alive.bit_length() - 1, 0) | (self.alive != 0) << 4 | (bin(self.alive).count("1") == 1) << 5
                | self.frames << 8)

    def step(self, bits, command):
        """bits: per thread, the bit that its `in` has just delivered, or None.  command: what a thread writes to `hunt`, or None."""
        bit = bits[self.source] if self.on else None
        start = end = arm = 0
        if command is not None:
            start, end, arm, self.source, self.on = (command >> i & 1 for i in range(5))
        if arm:
            self.alive, self.frames = M16, 0
        elif end and self.seen:
            left = [reg == want for p in range(4) for reg in self.crc[p] for want in (0, self.magic[p])]
            self.alive &= sum(v << i for i, v in enumerate(left))
            self.frames = min(self.frames + 1, 15)
        if arm or end or start:
            self.seen = 0
        if arm or start:
            self.crc = [[0, width_mask(p)] for p in self.POLYS]
        elif bit is not None:
            self.crc = [[crc_step(r, p, bit) for r in regs] for p, regs in zip(self.POLYS, self.crc)]
            self.seen = 1


class Fifo:
    """Same rules as mdp_fifo: a write while full is dropped, even if a word is read in the same clock."""

    def __init__(self, depth):
        self.depth = depth
        self.q = deque()

    empty = property(lambda s: not s.q)
    full = property(lambda s: len(s.q) >= s.depth)


class Thread:
    def __init__(self):
        self.x = self.y = self.z = 0
        self.osr = self.isr = 0
        self.per = self.frac = self.cfg = 0
        self.crc = self.poly = 0
        self.pc = 0
        self.tcnt = self.tacc = 0
        self.tick = False                      # an expiry nobody has waited for yet
        self.overrun = self.rxovf = self.illegal = False
        self.halted = False
        self.phase = False                     # the second of two line symbols comes next; USB receiver: a stuffed bit; Manchester receiver: window open
        self.ones = 0                          # USB: ones in a row so far, up to 5
        self.rx_last = 0                       # level of the receive pin at the last `in`
        self.stufferr = False
        self.pll_n = self.pll_d = self.pll_acc = 0     # the second time base
        self.pll_tick = False


class Emu:
    def __init__(self, imem_depth=64, fifo_depth=8):
        if imem_depth & (imem_depth - 1) or not 1 <= imem_depth <= 256:
            raise ValueError("imem_depth must be a power of two up to 256")
        self.depth = imem_depth
        self.imem = [[0] * imem_depth for _ in range(N_THREADS)]
        self.fifo_depth = fifo_depth
        self.trace = None                      # set to a list to record (cycle, thread, pc, word) of every completed instruction
        self.reset()

    def reset(self):
        """rst_n low.  The program store has no reset and keeps its contents."""
        self.th = [Thread() for _ in range(N_THREADS)]
        self.run = [False] * N_THREADS
        self.tx = [Fifo(self.fifo_depth) for _ in range(N_THREADS)]    # host -> thread
        self.rx = [Fifo(self.fifo_depth) for _ in range(N_THREADS)]    # thread -> host
        self.out = 0                           # bits 7:0 uo, bits 15:8 uio
        self.oe = 0                            # uio only
        self.flags = 0
        self.learner, self.hunter = Learner(), CrcHunter()
        self.s1 = self.s2 = self.s3 = 0        # synchroniser (s1, s2) and the previous value of s2
        self.cycle = 0

    # ---------------------------------------------------------- host side (between clock edges)
    def load(self, thread, words):
        if len(words) > self.depth:
            raise ValueError("program does not fit")
        self.imem[thread][:len(words)] = [w & 0xFFFFFFFF for w in words]

    def start(self, thread):
        """run 0 -> 1.  A thread that is not running is held in reset, so it always starts from the same state."""
        self.th[thread] = Thread()
        self.run[thread] = True

    def stop(self, thread):
        self.th[thread] = Thread()
        self.run[thread] = False

    def host_push(self, thread, byte):
        f = self.tx[thread]
        if f.full:
            return False
        f.q.append(byte & 0xFF)
        return True

    def host_pop(self, thread):
        f = self.rx[thread]
        return None if f.empty else f.q.popleft()

    uo_out = property(lambda s: s.out & 0xFF)
    uio_out = property(lambda s: s.out >> 8)
    uio_oe = property(lambda s: s.oe)

    def pads(self, external):
        """Level of the uio pads when `external` is what the outside world (with its pull-ups) puts on the undriven ones."""
        return (self.uio_out & self.oe) | (external & ~self.oe & 0xFF)

    # ---------------------------------------------------------- one clock
    def step(self, ui_in=0, uio_in=0):
        pin_writes = [None] * N_THREADS
        setf = clrf = 0
        self.bits, self.commands = [None] * N_THREADS, {}      # what `in` delivers to the CRC hunter, and what `sput` writes to the shared units
        for t in range(N_THREADS):
            if self.run[t]:
                pin_writes[t], s, c = self._thread(t)
                setf |= s
                clrf |= c
        # Thread 0 is applied last, so it wins when both drive the same pin.
        for w in reversed(pin_writes):
            for pin, val, oe in w or ():
                if val is not None:
                    self.out = self.out & ~(1 << pin) | val << pin
                if pin >= 8 and oe is not None:
                    self.oe = self.oe & ~(1 << (pin - 8)) | oe << (pin - 8)
        self.flags = self.flags & ~clrf | setf
        self.learner.step(self.s2 & 15, (self.s2 ^ self.s3) & 15, self.commands.get(LEARN))
        self.hunter.step(self.bits, self.commands.get(HUNT))
        self.s1, self.s2, self.s3 = (uio_in & 0xFF) << 8 | ui_in & 0xFF, self.s1, self.s2
        self.cycle += 1

    def _read(self, th, r):
        return {X: th.x, Y: th.y, Z: th.z, OSR: th.osr, ISR: th.isr, PER: th.per, FRAC: th.frac, CFG: th.cfg,
                CRCL: th.crc & M16, CRCH: th.crc >> 16, POLYL: th.poly & M16, POLYH: th.poly >> 16,
                PC: th.pc, PINS: self.s2, UO: self.uo_out, UIO: self.oe << 8 | self.uio_out}[r]

    def _write(self, th, r, v, pins):
        if r == X:
            th.x = v
        elif r == Y:
            th.y = v
        elif r == Z:
            th.z = v
        elif r == OSR:
            th.osr = v
        elif r == ISR:
            th.isr = v
        elif r == PER:
            th.per = v
        elif r == FRAC:
            th.frac = v & 0xFF
        elif r == CFG:
            th.cfg = v & CFG_MASK
        elif r == CRCL:
            th.crc = th.crc & 0xFFFF0000 | v
        elif r == CRCH:
            th.crc = th.crc & M16 | v << 16
        elif r == POLYL:
            th.poly = th.poly & 0xFFFF0000 | v
        elif r == POLYH:
            th.poly = th.poly & M16 | v << 16
        elif r in (UO, UIO):                   # high byte: which pins, low byte: their new levels
            base = 0 if r == UO else 8
            pins += [(base + i, v >> i & 1, 1) for i in range(8) if v >> (8 + i) & 1]
        # PC is handled by the caller, PINS ignores writes

    def _sig_read(self, th, r):
        if r in (PLL_N, PLL_D):
            return th.pll_n if r == PLL_N else th.pll_d
        if r in (HUNT, CRCS):
            return self.hunter.read(r)
        return self.learner.read(r) if r <= PAIRS else 0

    def _thread(self, t):
        """One clock of thread t.  Returns its pin writes [(pin, level, oe)] and the flags it sets and clears."""
        th = self.th[t]
        if th.halted:                          # the timer stands still too, so the error flags tell what happened before
            return [], 0, 0
        w = self.imem[t][th.pc]

        def f(hi, lo):
            return w >> lo & ((1 << (hi - lo + 1)) - 1)

        def level(pin):
            return self.s2 >> pin & 1

        code = th.cfg >> 11 & 3
        manch_rx = code == LC_MANCH and bool(th.cfg >> 10 & 1)
        shut = manch_rx and not th.phase       # edges do not count, and the next expiry only opens the window

        def edge(pin):
            return 0 if shut else (self.s2 ^ self.s3) >> pin & 1

        # the timer as it is during this clock
        per, frac = th.per, th.frac            # a new period counts from the next clock on
        expire = per != 0 and th.tcnt == 0
        due = th.pll_tick if th.cfg >> 13 & 1 else expire      # the time base that the program has chosen
        pll = th.pll_n, th.pll_d
        ticks = due and not shut
        avail = th.tick or ticks
        resync = th.cfg >> 10 & 1 and edge(th.cfg & 15)
        consume = restart = half = tclr = clrerr = False
        overrun = rxovf = stufferr = False
        again = False                          # line code: a second pass of the same instruction follows

        pins, setf, clrf = [], 0, 0
        pc, nxt, done = th.pc, (th.pc + 1) % self.depth, True

        def waited(kind, pin):
            return (kind == W_NONE or (kind == W_TICK and avail) or (kind == W_RISE and edge(pin) and level(pin))
                    or (kind == W_FALL and edge(pin) and not level(pin)) or (kind == W_EDGE and edge(pin)) or (kind == W_HIGH and level(pin))
                    or (kind == W_LOW and not level(pin)) or (kind == W_EDGE_OR_TICK and (edge(pin) or avail)))

        fmt = f(30, 28)
        if not f(31, 31):                      # ---- event
            kind, wpin, aop, apin, bop, bpin, rx, cond, target = (f(30, 28), f(27, 24), f(23, 21), f(20, 17), f(16, 15), f(14, 11),
                                                                  f(10, 10), f(9, 8), f(7, 0))
            done = bool(waited(kind, wpin))
            if done:
                consume = kind in (W_TICK, W_EDGE_OR_TICK)
                cfg, crc = th.cfg, th.crc
                txcrc = cfg >> 8 & 1
                sends = aop in (A_OUT, A_OUTOD, A_OUTDIFF)
                if sends:
                    bit = (crc ^ cfg >> 9) & 1 if txcrc else th.osr >> 15 if cfg >> 4 & 1 else th.osr & 1
                if rx:
                    lvl = level(cfg & 15)
                    got = int(lvl == th.rx_last) if code in (LC_NRZI, LC_USB) else lvl
                    th.rx_last = lvl
                # which pass is this, and what is on the line in it?
                if code == LC_MANCH and not manch_rx and sends:
                    line = bit if th.phase else bit ^ 1
                    th.phase = again = not th.phase
                elif code == LC_USB and (sends or rx):
                    toggle = th.phase or bit == 0 if sends else 0
                    if th.phase:               # the stuffed bit: sent after the sixth one, but received before the bit that follows it
                        th.phase, th.ones = False, 0
                        again = not sends
                        stufferr = again and got == 1
                    elif (bit if sends else got) and th.ones == 5:
                        th.phase, th.ones = True, 0
                        again = sends
                    else:
                        th.ones = th.ones + 1 if (bit if sends else got) else 0
                    if sends:
                        line = self.out >> apin & 1 ^ toggle
                elif code == LC_NRZI and sends:
                    line = self.out >> apin & 1 ^ bit ^ 1
                elif sends:
                    line = bit
                # slot B first: slot A wins on the same pin
                if bop == B_LO:
                    pins.append((bpin, 0, 1))
                elif bop == B_HI:
                    pins.append((bpin, 1, 1))
                elif bop == B_Z:
                    pins.append(self._release(bpin))
                if sends:
                    if again:
                        pass
                    elif txcrc:
                        th.crc = crc >> 1
                    else:
                        th.osr = th.osr << 1 & M16 if cfg >> 4 & 1 else th.osr >> 1
                        if cfg >> 6 & 3 == 1:
                            th.crc = crc_step(crc, th.poly, bit)
                    if aop == A_OUTOD and line:
                        pins.append(self._release(apin))
                    else:
                        pins.append((apin, line, 1))
                    if aop == A_OUTDIFF:
                        pins.append((apin ^ 1, line ^ 1, 1))
                elif aop == A_LO:
                    pins.append((apin, 0, 1))
                elif aop == A_HI:
                    pins.append((apin, 1, 1))
                elif aop == A_TGL:
                    pins.append((apin, (self.out >> apin & 1) ^ 1, 1))
                elif aop == A_Z:
                    pins.append(self._release(apin))
                if rx and not again:
                    self.bits[t] = got
                    th.isr = th.isr << 1 & M16 | got if cfg >> 5 & 1 else th.isr >> 1 | got << 15
                    if cfg >> 6 & 3 == 2 and not txcrc:
                        th.crc = crc_step(crc, th.poly, got)
                take = cond == 2 or (cond == 3 and kind == W_EDGE_OR_TICK and not edge(wpin))
                if again:
                    take, nxt = False, pc
                elif cond == 1:
                    th.x = th.x - 1 & M16
                    take = th.x != 0
                if take:
                    nxt = target % self.depth

        elif fmt == 0:                         # ---- ALU
            op, imm, rd, ra, b = f(27, 25), f(24, 24), f(23, 20), f(19, 16), f(15, 0)
            a = self._read(th, ra)
            b = b if imm else self._read(th, b & 15)
            r = (b, a + b, a - b, a & b, a | b, a ^ b, a << (b & 15), a >> (b & 15))[op] & M16
            if rd == PC:
                nxt = r % self.depth
            else:
                self._write(th, rd, r, pins)

        elif fmt == 1 and f(27, 24) != 15:     # ---- branch
            cond, sel, imm, target = f(27, 24), f(23, 20), f(19, 8), f(7, 0)
            r = self._read(th, sel)
            if cond == 9:
                self._write(th, sel, r - 1 & M16, pins)
                take = r != 1
            else:
                take = (th.crc == 0, r == imm, r != imm, r < imm, r >= imm, r >> (imm & 15) & 1, not r >> (imm & 15) & 1,
                        level(sel), not level(sel), None, self.tx[t].empty, self.rx[t].full, self.flags >> (sel & 3) & 1,
                        not self.flags >> (sel & 3) & 1, th.stufferr if sel & 2 else th.rxovf if sel & 1 else th.overrun)[cond]
            if take:
                nxt = target % self.depth

        elif fmt == 2:                         # ---- FIFO
            push, nb, hi, r = f(27, 27), f(26, 26), f(25, 25), f(23, 20)
            fifo = self.rx[t] if push else self.tx[t]
            ready = not (fifo.full if push else fifo.empty)
            done = bool(ready or nb)
            if ready and push:
                v = self._read(th, r)
                fifo.q.append(v >> 8 if hi else v & 0xFF)
            elif ready:
                v = fifo.q.popleft() << (8 if hi else 0)
                if r == PC:
                    nxt = v % self.depth
                else:
                    self._write(th, r, v, pins)
            elif push and nb:
                rxovf = True

        elif fmt == 3:                         # ---- control
            kind, wpin, c = f(23, 21), f(27, 24), f(15, 0)
            done = bool(waited(kind, wpin))
            if done:
                consume = kind in (W_TICK, W_EDGE_OR_TICK)
                restart, half, tclr, clrerr = bool(c & 3), bool(c & 2), bool(c & 64), bool(c & 16)
                if c & 12:
                    th.crc = width_mask(th.poly) if c & 8 else 0
                setf, clrf = c >> 8 & 15, c >> 12 & 15
                if c & 32:
                    th.halted = True
                    nxt = pc

        elif fmt == 4:                         # ---- signal units
            put, imm, rd, r, b = f(27, 27), f(24, 24), f(23, 20), f(19, 16), f(15, 0)
            if put:
                v = b if imm else self._read(th, b & 15)
                if r == PLL_N:
                    th.pll_n = v
                elif r == PLL_D:
                    th.pll_d = v
                elif r in (LEARN, HUNT):
                    self.commands.setdefault(r, v)     # thread 0 comes first, so it wins
            elif rd == PC:
                nxt = self._sig_read(th, r) % self.depth
            else:
                self._write(th, rd, self._sig_read(th, r), pins)

        else:                                  # ---- reserved: stop here
            th.illegal = th.halted = True
            nxt = pc

        # ---- timer
        if restart or resync:
            n = per >> 1 if half or not (restart or manch_rx) else per
            th.tcnt, th.tacc, th.tick = max(n - 1, 0), 0, False
            if restart or manch_rx:
                th.phase = False
        else:
            pending = th.tick + ticks - (consume and avail)
            overrun = pending == 2 and not tclr
            th.tick = pending > 0 and not tclr
            if due:
                th.phase = th.phase or manch_rx
            if expire:
                acc = th.tacc + frac
                th.tcnt, th.tacc = per - 1 + (acc >> 8), acc & 0xFF
            elif per:
                th.tcnt -= 1
        th.pll_acc, th.pll_tick = pll_step(th.pll_acc, *pll, restart or resync, half or not (restart or manch_rx))

        th.overrun = th.overrun and not clrerr or overrun
        th.rxovf = th.rxovf and not clrerr or rxovf
        th.stufferr = th.stufferr and not clrerr or stufferr

        if done:
            th.pc = nxt
            if self.trace is not None:
                self.trace.append((self.cycle, t, pc, w))
        return pins, setf, clrf

    @staticmethod
    def _release(pin):
        """uio: stop driving and leave the output flop alone, so a pad never drives high on its way to high-impedance.
        uo has no enable, there a released pin is a high one."""
        return (pin, None, 0) if pin >= 8 else (pin, 1, None)
