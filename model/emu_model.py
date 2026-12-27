"""Cycle-accurate golden model of the pin-protocol processor (docs/ISA.md).

One call of Emu.step() is one rising clock edge.  Everything an instruction reads is the state before the edge, everything
it writes is visible after it, exactly as flip-flops behave; the RTL is compared with this model clock by clock.

The instruction words are decoded here from the bit positions in docs/ISA.md, on purpose without toolchain/isa.py.
"""
from collections import deque

M16 = 0xFFFF
N_THREADS = 2
CFG_MASK = 0x1FFF              # the other bits are reserved: they read as zero

# register numbers
X, Y, Z, OSR, ISR, PER, FRAC, CFG, CRCL, CRCH, POLYL, POLYH, PC, PINS, UO, UIO = range(16)
W_NONE, W_TICK, W_RISE, W_FALL, W_EDGE, W_HIGH, W_LOW, W_EDGE_OR_TICK = range(8)
A_NOP, A_LO, A_HI, A_TGL, A_OUT, A_OUTOD, A_Z, A_OUTDIFF = range(8)
B_NOP, B_LO, B_HI, B_Z = range(4)
LC_NONE, LC_NRZI, LC_MANCH, LC_USB = range(4)          # line codes, cfg bits 12:11


def crc_step(crc, poly, bit):
    """One bit through the right-shifting LFSR.  The highest power of the remainder is in bit 0."""
    return (crc >> 1) ^ (poly if (crc ^ bit) & 1 else 0)


def width_mask(poly):
    """Ones in every bit at or below the highest one of the polynomial: the CRC's width follows from it."""
    return (1 << poly.bit_length()) - 1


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
        ticks = expire and not shut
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
            if expire:
                th.phase = th.phase or manch_rx
                acc = th.tacc + frac
                th.tcnt, th.tacc = per - 1 + (acc >> 8), acc & 0xFF
            elif per:
                th.tcnt -= 1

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
