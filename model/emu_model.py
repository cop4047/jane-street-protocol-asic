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
PLL_N, PLL_D, LEARN, ROLES, UNIT_N, UNIT_D, PAIRS, HUNT, CRCS, RACE, DO, BAUD, BRIDGE, NOW = range(14)
RULE_D, RULE_N, RULE_LINE, RULE_FRAME, R_CFG, R_POLY, R_INIT, R_LEFT, R_LEN, R_SHIFT, R_N, T_CFG, T_SHIFT, T_CRC = range(16, 30)      # the slot of the own lane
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
        self.magic = [self.left_over(p) for p in self.POLYS]

    @staticmethod
    def left_over(poly):
        """What is in the register behind a message and its CRC if the CRC was sent inverted."""
        r = 0
        for _ in range(poly.bit_length()):
            r = crc_step(r, poly, 1)
        return r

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


class Rules:
    """The rule dictionary: eight slots of four words (docs/ISA.md, section 7)."""

    def __init__(self):
        self.slots = [[0] * 4 for _ in range(8)]

    def valid(self, slot):
        return self.slots[slot][0] != 0

    def roles(self, slot):
        return [self.slots[slot][2] >> 2 * p & 3 for p in range(4)]

    def mode(self, slot):
        return self.slots[slot][2] >> 8 & 3

    def do_id(self, slot):
        return self.slots[slot][1] >> 8

    def crc(self, slot):
        """(polynomial, starts with ones, sent inverted) or None"""
        v = self.slots[slot][3] >> 8 & 31
        return (CrcHunter.POLYS[v >> 2 & 3], v >> 1 & 1, v & 1) if v & 16 else None

    def pins(self, slot, lvl, edges):
        """Levels and edges of the pins as a program sees them during a race: ui0 is the first data pin, ui1 the clock, ui2 the frame signal, ui3 the other data
        pins.  A role that no pin has reads as 0."""
        role, frame = self.roles(slot), self.slots[slot][3]
        data = [p for p in range(4) if role[p] == DATA]
        groups = data[:1], [p for p in range(4) if role[p] == CLOCK], [p for p in range(4) if role[p] == FRAME], data[1:]
        turned = frame >> 15 & 1, frame >> 14 & 1, 0, 0
        level = sum((any(lvl >> p & 1 for p in g) ^ turned[i]) << i for i, g in enumerate(groups))
        return lvl & ~15 | level, edges & ~15 | sum(any(edges >> p & 1 for p in g) << i for i, g in enumerate(groups))

    def outputs(self, slot, out):
        """uo3 to uo0 if a sender follows this rule: its uo0 is the data, uo1 the clock and uo2 the frame signal.  A pin without a role is 0."""
        data, clock, frame = out & 1 ^ self.slots[slot][3] >> 15 & 1, out >> 1 & 1 ^ self.slots[slot][3] >> 14 & 1, out >> 2 & 1
        role, level = self.roles(slot), 0
        for p in range(4):
            second = role[p] == DATA and DATA in role[:p]
            level |= {QUIET: 0, CLOCK: clock, FRAME: frame, DATA: data ^ (second and self.mode(slot) == DIFFERENTIAL)}[role[p]] << p
        return level

    def read(self, slot, r):
        words, crc = self.slots[slot], self.crc(slot)
        code, length, msb = words[2] >> 10 & 3, words[2] >> 12 or 16, words[3] >> 13 & 1
        if r <= RULE_FRAME:
            return words[r - RULE_D]
        if r == R_CFG:                         # a clocked rule has no use for the time base
            return (self.mode(slot) != CLOCKED) << 13 | code << 11 | (code != 0) << 10 | (crc is not None) << 7 | msb << 5
        if r == R_LEN:
            return length
        if r == R_SHIFT:
            return 0 if msb else 16 - length
        if r == R_N:
            return words[1] & 0xFF
        if r == T_CFG:                         # for a sender: bit 5 only says that there is a clock
            return 1 << 13 | code << 11 | (crc is not None and crc[2]) << 9 | (crc is not None) << 6 | (self.mode(slot) == CLOCKED) << 5 | msb << 4
        if r == T_SHIFT:
            return 16 - length if msb else 0
        if crc is None or r > T_CRC:
            return 0
        if r == T_CRC:
            return crc[0].bit_length()
        poly, ones, inverted = crc
        if r == R_POLY:
            return poly
        if r == R_INIT:
            return width_mask(poly) if ones else 0
        return CrcHunter.left_over(poly) if inverted else 0


class Lane:
    """What one thread does in a race: its slot, how good its rules are, and the bytes that it has received with them."""

    def __init__(self, slot):
        self.slot, self.score, self.miss, self.idle, self.drain = slot, 0, 0, 0, 0
        self.ts = 0                            # when the first object that waits was complete
        self.empty()

    def empty(self):
        self.valid, self.new = [], []          # bytes that a good report has confirmed; bytes that nothing has been said about
        self.wp = self.cp = self.rp = 0        # the pointers of the RTL, for the comparison only
        self.want = self.first = self.lost = self.merged = self.errs = self.cut = 0


class Bridge:
    """The words on their way from thread 0 to thread 1 (docs/ISA.md, section 8).  In a race with a bridge an object crosses as a whole or not at all, and only
    if the rules that have found it good lead."""
    DEPTH = 16

    def __init__(self):
        self.last = [0] * self.DEPTH           # the marks of the RTL, for the comparison only
        self.clear()

    def clear(self):
        self.visible, self.good, self.new = [], [], []         # words (byte, last one, something is missing in front of it) that thread 1 can take; those that wait for a win; those that wait for a report
        self.rp = 0
        self.cut = self.hole = 0

    level = property(lambda s: len(s.visible) + len(s.good) + len(s.new))
    vp = property(lambda s: s.rp + len(s.visible) & 31)
    cp = property(lambda s: s.vp + len(s.good) & 31)
    wp = property(lambda s: s.cp + len(s.new) & 31)

    def read(self):
        return 1 << 15 | self.visible[0][2] << 14 | self.visible[0][1] << 8 | self.visible[0][0] if self.visible else 0

    def _put(self, queue, byte, last, full):
        if full or self.cut:
            self.hole = 1
            return False
        self.last[self.wp % self.DEPTH] = last
        queue.append((byte, last, self.hole))
        self.hole = 0
        return True

    def step(self, take, write=None, race=None):
        """write: what thread 0 has put in outside of a race.  race: what its lane has done in one with a bridge."""
        full = self.level == self.DEPTH
        if take and self.visible:
            self.visible.pop(0)
            self.rp = self.rp + 1 & 31
        if write is not None:
            self._put(self.visible, write & 0xFF, write >> 8 & 1, full)
        if race is None:
            return
        if race["push"] is not None and not self._put(self.new, race["push"] & 0xFF, 0, full):
            self.cut = 1                       # the others of this object are of no use without it
        if race["good"] and not self.cut and len(self.new) > race["crc"]:
            keep = self.new[:len(self.new) - race["crc"]]
            keep[-1] = keep[-1][0], 1, keep[-1][2]
            self.last[self.cp + len(keep) - 1 & 15] = 1
            self.good, self.new = self.good + keep, []
        if race["good"] or race["bad"] or race["trip"]:
            self.hole |= bool(self.new or race["bad"] or race["trip"])
            self.new, self.cut = [], 0
        if race["over"] or (race["bad"] and not race["lead"]):
            self.good, self.new, self.cut, self.hole = [], [], 0, 1
        elif race["lead"] or race["win"]:
            self.visible, self.good = self.visible + self.good, []


class Race:
    """Both threads receive the same signal, each with the rules of another slot; the one that is clearly ahead leads, and its bytes are sent as data objects."""
    GOOD, PROOF, BAD, ON, OFF, SLOT, AUTO, SOLO = (1 << i for i in range(8))
    RING, KEEP, AHEAD, LEAD_BY, PATIENCE = 16, 14, 8, 4, (256, 64)       # patience: edges without a sign of life; the second one for a leader and for clocked rules
    SYNC = (0xAA, 0x55)

    def __init__(self, rules):
        self.rules = rules
        self.on = self.solo = self.auto = self.leader = self.learning = self.flip = 0      # solo: with a bridge, lane 1 does not receive
        self.bridge = Bridge()
        self.tried = [False, False]            # the lane has tried all of its slots, and nobody leads
        self.begun, self.first = [False, False], [0, 0]        # a lap through them has begun, with this one
        self.locked = False
        self.lane = [Lane(0), Lane(0)]
        self.cycles = 0                        # since the reset
        self.baud = 19
        self.frame, self.src = None, 0         # bytes of the frame that are still to come, its last one is the CRC; its lane
        self.head = {"idx": 0, "left": 0, "flags": 0, "stamp": 0, "crc": 0}
        self.div = self.bits = 0
        self.sh = 0x1FF

    leads = property(lambda s: [bool(s.locked and s.leader == t) for t in range(2)])
    now = property(lambda s: s.cycles // 60 & M16)
    now_long = property(lambda s: s.cycles // 60)          # without the overflow, for the tests
    tx = property(lambda s: s.sh & 1)

    def read(self, t):
        return self.on | self.locked << 1 | self.leads[t] << 2 | self.lane[t].slot << 4 | self.lane[t].score << 8

    def _next(self, t, after):
        """The next slot of this lane that is not empty."""
        for i in range(1, 4):
            n = (after + i) % 4
            if self.rules.valid(2 * n + t):
                return 2 * n + t
        return 2 * after + t

    def step(self, run, edge, commands, pushes, baud, learner, take=False, write=None):
        """One clock.  commands, pushes: what the threads write to `race` and `do`, or None.  Returns which threads start again, whether the learner
        has to begin, and whether its verdict is taken over.  take, write: thread 1 reads from the bridge, thread 0 writes to it."""
        cmd = [c or 0 for c in commands]
        off = any(c & self.OFF for c in cmd) or not all(run)
        baud_now, self.baud = self.baud, self.baud if baud is None else baud
        now = self.now
        self.cycles += 1
        if self.solo:
            cmd[1] &= ~(self.GOOD | self.PROOF | self.BAD)
        if not all(run):
            self.bridge.clear()
        elif not self.on or off:
            nothing = dict.fromkeys(("good", "bad", "crc", "lead", "win", "trip"), 0) | {"push": None, "over": 1}
            self.bridge.step(take, None if self.on else write, nothing if self.solo else None)
        if not self.on or off:
            start = any(c & self.ON for c in cmd) and not off
            alone = int(start and any(c & self.ON and c & self.SOLO for c in cmd))
            slots = [n.slot for n in self.lane]
            if not self.on:
                self.begun, self.first = [True, True], [self._next(t, 3) >> 1 for t in range(2)]
                slots = [self._next(t, 3) if start and not (alone and t) else c >> 8 & 7 if c & self.SLOT else s for t, (c, s) in enumerate(zip(cmd, slots))]
            old = self.lane
            self.lane = [Lane(s) for s in slots]
            for n, o in zip(self.lane, old):
                n.ts = o.ts
            self.on, self.solo = int(self.on == 0 and start), alone if self.on == 0 else 0
            self.auto = int(self.on and not alone and any(c & self.ON and c & self.AUTO for c in cmd))
            self.leader = self.learning = self.flip = 0
            self.tried = [False, False]
            self.locked, self.frame, self.sh = False, None, 0x1FF
            return [False] * 2, False, False

        leads = self.leads
        works, win, out, trip = self._decide(cmd, pushes, edge)
        # a frame that has ended, or the next byte of one
        drained, popped = [False, False], None
        start = fix = None
        self.keeps = [self.frame is not None and self.src == t and (self.head["idx"] >= 4 or (self.head["idx"] == 3 and not self.div and not self.bits)) for t in range(2)]
        if self.frame is None:
            other = 1 - self.leader
            pick = other if self.lane[other].drain else self.leader
            if self.lane[pick].drain or (leads[pick] and self.lane[pick].want):
                start = pick
        elif self.div:
            self.div -= 1
        else:
            self.div = baud_now
            if self.bits:
                self.sh, self.bits = self.sh >> 1 | 0x100, self.bits - 1
            elif self.head["idx"] == 9:
                self.frame = None
                drained[self.src] = bool(self.head["flags"] & 2)
            else:
                fix = self.src if self.head["idx"] == 3 else None
                popped = self._next_byte()

        # Without its sync header nobody can receive a burst, and without a frame signal nobody knows where the words of a clocked link begin.
        usable = learner.ok and learner.code == LC_NONE and (learner.mode != CLOCKED or FRAME in learner.role)
        learned = self.learning and learner.done and usable and not self.locked and not any(win) and not self.lane[1].drain
        tried, begun, first = list(self.tried), list(self.begun), list(self.first)
        kill = [bool(out[t] or trip[t] or self.lane[t].drain or (learned and t == 1)) for t in range(2)]
        snapshot = [(len(n.valid), n.ts, n.errs << 5 | n.merged << 4 | n.lost << 3 | t << 2 | n.drain << 1 | n.first) for t, n in enumerate(self.lane)]
        slots = [n.slot for n in self.lane]
        self.bridge.step(take, None, {"push": pushes[0], "good": cmd[0] & (self.GOOD | self.PROOF) and not cmd[0] & self.BAD, "bad": cmd[0] & self.BAD, "crc": self._crc_bytes(0, cmd[0]),
                                      "lead": leads[0], "win": win[0], "trip": trip[0], "over": out[0] or drained[0]} if self.solo else None)
        for t, n in enumerate(self.lane):
            if popped == t:
                n.valid.pop(0)
                n.rp = n.rp + 1 & 31
            if fix == t:
                n.want = n.first = n.lost = n.merged = n.errs = 0
            if out[t] or drained[t] or (learned and t == 1):
                slot = self._next(t, slots[t] // 2)
                if out[t]:
                    tried[t] |= begun[t] and slot >> 1 == first[t]
                    begun[t], first[t] = True, first[t] if begun[t] else slot >> 1
                elif drained[t]:
                    begun[t], first[t] = True, slot >> 1
                ts = n.ts
                self.lane[t] = Lane(7 if learned and t == 1 else slot)
                self.lane[t].ts = ts
                continue
            self._report(n, cmd[t], None if trip[t] else pushes[t], leads[t], works[t], now)
            if win[t]:
                n.want = n.first = 1
                n.ts, n.miss = now, 0
            if trip[t]:
                n.wp, n.new = n.cp, []
                n.score = n.miss = n.idle = 0
                n.ts, n.drain = now, 1
            elif n.drain:
                n.idle = 0
            elif self.alive[t]:
                n.idle = 0
            else:
                n.idle = n.idle + edge & 255   # only a thread that sends gets that far
        if self.solo and cmd[1] & self.SLOT:
            self.lane[1].slot = cmd[1] >> 8 & 7
        if fix is not None:
            self.head["left"], self.head["stamp"], self.head["flags"] = snapshot[fix]
        if start is not None:
            self.src, self.frame = start, True
            self.head |= {"idx": 0, "crc": 0}
            self.div = self.bits = 0
        empty = [not any(self.rules.valid(2 * n + t) for n in range(4)) for t in range(2)]
        arm = bool(self.auto and not self.learning and not self.locked and not any(win) and all(a or b for a, b in zip(tried, empty)))
        self.learning = int(arm or (self.learning and not self.locked and not any(win) and not learned and not (learner.done and not usable)))
        restart = arm or learned or self.locked or any(win)    # what a slot was in the middle of does not count as a try: the lap begins with the next one
        self.tried = [False, False] if restart else tried
        self.begun, self.first = [False, bool(learned)] if restart else begun, [self.first[0] if restart else first[0], 3 if learned else self.first[1] if restart else first[1]]
        if learned:
            self._install(learner)
        if any(win):
            self.locked, self.leader = True, int(win[1])
        elif any(trip):
            self.locked = False
        return kill, arm, learned

    def _strip(self, t, c):
        """How many bytes at the end are the CRC, if it has whole bytes.  If the end of the object was lost, the first half of the CRC may still be there."""
        return max(self._crc_bytes(t, c) - self.lane[t].cut, 0)

    def _crc_bytes(self, t, c):
        crc = self.rules.crc(self.lane[t].slot)
        return {0xE0: 1, 0x8408: 2}.get(crc[0], 0) if crc and c & self.PROOF else 0

    def _decide(self, cmd, pushes, edge):
        """(the good report counts, the lane wins, its rules have failed, it loses the lead), one of each per lane"""
        leads = self.leads
        self.fresh = [len(n.new) for n in self.lane]
        self.full = [len(n.new) >= self.KEEP or bool(n.cut) for n in self.lane]      # a frame that is longer than the buffer, or one that never ends
        self.held = [len(n.valid) + len(n.new) for n in self.lane]
        bad = [c & self.BAD for c in cmd]
        works = [bool(c & (self.GOOD | self.PROOF) and not b and self.fresh[t] > self._strip(t, c)) for t, (c, b) in enumerate(zip(cmd, bad))]
        self.alive = [bool(works[t] or bad[t] or (cmd[t] & (self.GOOD | self.PROOF) and n.cut) or (pushes[t] is not None and not self.full[t])) for t, n in enumerate(self.lane)]      # the words of a lost object were good, too
        silent = [edge and n.idle >= self.PATIENCE[(leads[t] or self.rules.mode(n.slot) == CLOCKED) and not self.full[t]] - 1 and not self.alive[t]
                  for t, n in enumerate(self.lane)]
        out = [not (self.solo and t) and not leads[t] and not n.drain and bool((bad[t] and n.miss == 3) or silent[t]) for t, n in enumerate(self.lane)]
        # Ahead, or as good as it can be with better proof than the other one.  If both are as good while nobody leads, there must be a decision, too: lane 0.
        a, b = self.lane
        strong = [self.rules.mode(n.slot) == CLOCKED or self.rules.crc(n.slot) is not None for n in self.lane]
        ahead = [x.score >= self.AHEAD and x.score >= y.score + self.LEAD_BY or x.score == 15 and strong[t] and not strong[1 - t] for t, (x, y) in enumerate(((a, b), (b, a)))]
        may = [not (self.solo and t) and not leads[t] and not bad[t] and n.idle < self.PATIENCE[1] - 1 for t, n in enumerate(self.lane)]
        win = [may[0] and (ahead[0] or (not self.locked and a.score == 15 and not ahead[1])), False]
        win[1] = may[1] and (ahead[1] or (not self.locked and b.score == 15 and not win[0]))
        trip = [leads[t] and bool((bad[t] and n.score < self.AHEAD) or silent[t] or win[1 - t]) for t, n in enumerate(self.lane)]
        return works, win, out, trip

    def _report(self, n, c, byte, leads, works, now):
        """A byte that the thread has received, or what it says about the bytes since its last report."""
        t = self.lane.index(n)
        if byte is not None:
            held = self.held[t]                # before a byte of the payload is taken in this clock
            if n.cut or (self.keeps[t] and held == self.RING):
                n.lost = n.cut = 1             # what is being sent stays; and without this byte the CRC of its object would pass for data
            else:
                if not self.keeps[t] and held >= self.KEEP:
                    n.lost = 1
                    if n.cp == n.rp:
                        n.new.pop(0)
                        n.cp = n.cp + 1 & 31
                    else:
                        n.valid.pop(0)
                    n.rp = n.rp + 1 & 31
                n.new.append(byte & 0xFF)
                n.wp = n.wp + 1 & 31
        if c & self.BAD:
            if leads:
                n.wp, n.new, n.cut, n.errs = n.cp, [], 0, 1
                n.score = max(n.score - self.AHEAD, 0)
            else:
                n.empty()
                n.score, n.miss = 0, n.miss + 1
        elif c & (self.GOOD | self.PROOF):
            if works:
                n.valid += n.new[:len(n.new) - self._strip(t, c)]
                n.cp = n.wp - self._strip(t, c) & 31
                n.score = min(n.score + (4 if c & self.PROOF and self.rules.crc(n.slot) or self.rules.mode(n.slot) == CLOCKED else 1), 15)
                if n.want:
                    n.merged = 1
                else:
                    n.want, n.ts = 1, now
            n.wp, n.new, n.cut = n.cp, [], 0

    def _next_byte(self):
        """The next byte of the frame goes into the shift register.  Returns the lane if it is one of the payload."""
        h, lane, popped = self.head, self.lane[self.src], None
        i = h["idx"]
        if i == 8 and h["left"]:
            b, popped = lane.valid[0], self.src
            h["left"] -= 1
        else:
            b = (*self.SYNC, self.rules.do_id(lane.slot), lane.slot, self.rules.mode(lane.slot) << 6 | h["flags"], h["stamp"] & 0xFF, h["stamp"] >> 8,
                 h["left"], h["crc"])[i]
            h["idx"] += 1
        if i >= 2:
            c = h["crc"] ^ b
            for _ in range(8):
                c = c << 1 & 0xFF ^ (7 if c & 0x80 else 0)
            h["crc"] = c
        self.sh, self.bits = b << 1, 9
        return popped

    def _install(self, learner):
        """The verdict of the learner becomes slot 7.  Its DO_ID stays."""
        clocked, s = learner.mode == CLOCKED, self.rules.slots[7]
        s[0], s[1] = learner.d, s[1] & 0xFF00 | learner.n
        s[2] = 8 << 12 | learner.code << 10 | learner.mode << 8 | learner.read(ROLES)
        s[3] = (self.flip and not clocked) << 15 | clocked << 13      # at the wrong edge of a clock the words are as whole: no use trying it
        self.flip ^= 1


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
        self.rules = Rules()
        self.race = Race(self.rules)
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

    @property
    def uo_out(self):
        """The data objects take uo6 during a race, and with a bridge the rules of thread 1 say where its data, clock and frame signal go."""
        if not self.race.on:
            return self.out & 0xFF
        low = self.rules.outputs(self.race.lane[1].slot, self.out) if self.race.solo else self.out & 15
        return self.out & 0xB0 | self.race.tx << 6 | low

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
        self.takes, self.puts = False, None    # thread 1 reads from the bridge, thread 0 writes to it
        self.said, self.dos, self.bauds, self.rule = [None] * N_THREADS, [None] * N_THREADS, [], []
        for t in range(N_THREADS):
            if self.run[t] and not self.race.lane[t].drain:
                self.pins = self.s2, self.s2 ^ self.s3
                if self.race.on and not (self.race.solo and t == 1):
                    self.pins = self.rules.pins(self.race.lane[t].slot, *self.pins)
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
        slots = [n.slot for n in self.race.lane]
        racing = self.race.on                  # then nobody changes the rules or the speed but the learner
        kill, arm, learned = self.race.step(self.run, int((self.s2 ^ self.s3) & 15 != 0), self.said, self.dos, self.bauds[0] & 0xFF if self.bauds and not racing else None,
                                            self.learner, self.takes, self.puts)
        for t, r, v in self.rule[:1]:          # thread 0 comes first, so it wins
            if not racing:
                self.rules.slots[slots[t]][r - RULE_D] = v
        for t in range(N_THREADS):
            if self.run[t] and kill[t]:
                self.th[t] = Thread()
        self.learner.step(self.s2 & 15, (self.s2 ^ self.s3) & 15, 1 if arm else self.commands.get(LEARN))
        self.hunter.step(self.bits, self.commands.get(HUNT))
        self.s1, self.s2, self.s3 = (uio_in & 0xFF) << 8 | ui_in & 0xFF, self.s1, self.s2
        self.cycle += 1

    def _read(self, th, r):
        return {X: th.x, Y: th.y, Z: th.z, OSR: th.osr, ISR: th.isr, PER: th.per, FRAC: th.frac, CFG: th.cfg,
                CRCL: th.crc & M16, CRCH: th.crc >> 16, POLYL: th.poly & M16, POLYH: th.poly >> 16,
                PC: th.pc, PINS: self.pins[0], UO: self.out & 0xFF, UIO: self.oe << 8 | self.uio_out}[r]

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
        t = self.th.index(th)
        if r == RACE:
            return self.race.read(t)
        if r == BRIDGE:
            self.takes = t == 1
            return self.race.bridge.read() if t else self.race.bridge.level
        if r == NOW:
            return self.race.now
        if r >= RULE_D:
            return self.rules.read(self.race.lane[t].slot, r)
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
            return self.pins[0] >> pin & 1

        code = th.cfg >> 11 & 3
        manch_rx = code == LC_MANCH and bool(th.cfg >> 10 & 1)
        shut = manch_rx and not th.phase       # edges do not count, and the next expiry only opens the window

        def edge(pin):
            return 0 if shut else self.pins[1] >> pin & 1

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
            put, imm, rd, r, b = f(27, 27), f(24, 24), f(23, 20), f(25, 25) << 4 | f(19, 16), f(15, 0)
            if put:
                v = b if imm else self._read(th, b & 15)
                if r == PLL_N:
                    th.pll_n = v
                elif r == PLL_D:
                    th.pll_d = v
                elif r in (LEARN, HUNT):
                    self.commands.setdefault(r, v)     # thread 0 comes first, so it wins
                elif r == RACE:
                    self.said[t] = v
                elif r == DO:
                    self.dos[t] = v
                elif r == BRIDGE and t == 0:
                    self.puts = v
                elif r == BAUD:
                    self.bauds.append(v)
                elif RULE_D <= r <= RULE_FRAME:
                    self.rule.append((t, r, v))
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
