"""Golden model: every rule of docs/ISA.md that has a number in it, and small protocols checked by independent receivers."""
import binascii
import os
import random
import zlib

import pytest

import asm
import emu_model
from asm import assemble
from emu_model import Emu


class Rig:
    """Runs a program and records the outputs.  out[n] is the state of the pins during clock n."""

    def __init__(self, src, threads=(0,), **kw):
        self.e = Emu(**kw)
        p = assemble(src, self.e.depth)
        for t, words in enumerate(p.words):
            self.e.load(t, words)
        self.e.trace = []
        self.out, self.oe = [], []
        for t in threads:
            self.e.start(t)

    def run(self, n, ui=0, uio=0):
        """ui and uio: a level, or a function of the clock number."""
        for _ in range(n):
            c = self.e.cycle
            self.out.append(self.e.out)
            self.oe.append(self.e.oe)
            self.e.step(ui(c) if callable(ui) else ui, uio(c) if callable(uio) else uio)
        return self

    def edges(self, pin):
        """[(clock of the change, new level)], starting from the reset level 0."""
        v = [o >> pin & 1 for o in self.out]
        return [(i, v[i]) for i in range(1, len(v)) if v[i] != v[i - 1]]

    def times(self, pc, t=0):
        """Clocks in which the instruction at address pc completed."""
        return [c for c, th, a, _ in self.e.trace if (th, a) == (t, pc)]

    @property
    def th(self):
        return self.e.th[0]


def regs(src, n=60, **kw):
    return Rig(src + "\n halt", **kw).run(n).th


# ------------------------------------------------------------------ one clock per instruction
def test_instruction_n_changes_the_pin_after_clock_n():
    r = Rig("hi uo0\n lo uo0\n nop\n l: tgl uo0 | jmp l").run(8)
    assert r.edges(0) == [(1, 1), (2, 0), (4, 1), (5, 0), (6, 1), (7, 0)]    # a taken branch costs nothing


def test_input_latency_and_edges():
    for kind, lvl in (("rise", 1), ("fall", 0), ("edge", 0), ("edge", 1), ("high", 1), ("low", 0)):
        r = Rig(f"nop\nnop\nnop\nnop\nwait {kind} ui3 | hi uo0\n halt").run(40, ui=lambda c: 8 * (lvl if c >= 20 else 1 - lvl))
        assert r.times(4) == [22] and r.edges(0) == [(23, 1)], kind
    for kind, lvl in (("rise", 1), ("fall", 0), ("edge", 1)):      # an edge that came before the wait is over
        assert not Rig("nop\n" * 30 + f"wait {kind} ui3").run(60, ui=lambda c: 8 * (lvl if c >= 20 else 1 - lvl)).times(30)
    # the wrong edge does not end the wait
    assert Rig("nop\nnop\nnop\nwait rise uio0").run(40, uio=lambda c: c < 10 or c >= 30).times(3) == [32]
    assert Rig("nop\nnop\nnop\nwait fall uio0").run(40, uio=lambda c: 10 <= c < 30).times(3) == [32]


def test_waiting_instruction_has_no_effect():
    r = Rig("mov x, 5\n mov osr, 3\n mov poly" + "l, 1\n mov cfg, CRC_TX\n wait high ui0 | out uo1 | hi uo2 | in | djnz 4\n").run(30)
    assert (r.th.x, r.th.osr, r.th.isr, r.th.crc, r.th.pc, r.e.out) == (5, 3, 0, 0, 4, 0)
    r = Rig("wait high ui0 | setf 1 | crc1 | halt | tstart").run(30)
    assert r.e.flags == 0 and not r.th.halted


# ------------------------------------------------------------------ timer
@pytest.mark.parametrize("per,frac", [(1, 0), (2, 0), (3, 0), (40, 0), (520, 213), (7, 128), (5, 255)])
def test_ticks_do_not_drift(per, frac):
    r = Rig(f"mov per, {per}\n mov frac, {frac}\n tstart\n l: wait tick | jmp l").run(3 + 60 * (per + 1))
    t = r.times(3)
    assert len(t) >= 60 and not r.th.overrun
    assert [x - 2 for x in t[:60]] == [per * (k + 1) + (frac * k >> 8) for k in range(60)]   # start is clock 2


@pytest.mark.parametrize("per", [2, 3, 7, 40, 1000])
def test_half_period(per):
    r = Rig(f"mov per, {per}\n thalf\n l: wait tick | jmp l").run(20 + 3 * per)
    assert r.times(2)[:3] == [1 + per // 2 + per * k for k in range(3)]


def test_restart_in_the_clock_of_the_event():
    r = Rig("mov per, 50\n nop\n nop\n wait rise ui0 | thalf\n wait tick").run(100, ui=lambda c: c >= 33)
    assert r.times(3) == [35] and r.times(4) == [60]


def test_one_tick_is_kept_and_the_second_is_an_overrun():
    body = "mov per, 10\n tstart\n{}\n wait tick\n wait tick\n halt"
    r = Rig(body.format("nop\n" * 17)).run(60)      # ticks at 11, 21, 31; the first wait is reached at 19
    assert (r.times(19), r.times(20), r.th.overrun) == ([19], [21], False)
    r = Rig(body.format("nop\n" * 19)).run(22)      # reached in the clock of the second tick: takes the first, the second is kept
    assert (r.times(21), r.th.overrun) == ([21], False)
    r = Rig(body.format("nop\n" * 20)).run(60)      # one clock later it is lost
    assert (r.times(22), r.times(23), r.th.overrun) == ([22], [31], True)


def test_overrun_flag_and_tclr():
    r = Rig("mov per, 4\n tstart\n" + "nop\n" * 12 + "berr overrun, bad\n halt\n bad: tclr | clrerr\n wait tick\n berr overrun, bad\n halt").run(40)
    assert r.times(16) == [15] and r.times(17) == [17] and r.th.pc == 19      # ticks at 5, 9, 13, 17


def test_timer_stops_at_period_zero():
    assert not Rig("wait tick").run(50).e.trace
    r = Rig("mov per, 9\n tstart\n nop\n mov per, 0\n wait tick").run(80)
    assert not r.times(4)


def test_new_period_counts_from_the_next_reload():
    r = Rig("mov per, 20\n tstart\n mov per, 5\n l: wait tick | jmp l").run(50)
    assert r.times(3) == [21, 26, 31, 36, 41, 46]


def test_resync_moves_the_sampling_point():
    src = "mov cfg, inpin(ui2) | RESYNC\n mov per, 40\n tstart\n l: wait tick | in | jmp l"
    r = Rig(src).run(200, ui=lambda c: 4 * (c >= 53))        # the edge is seen in clock 55
    assert r.times(3) == [42, 75, 115, 155, 195]
    r = Rig(src.replace(" | RESYNC", "")).run(200, ui=lambda c: 4 * (c >= 53))
    assert r.times(3) == [42, 82, 122, 162]
    r = Rig(src).run(200, ui=lambda c: 8 * (c >= 53))        # another pin
    assert r.times(3) == [42, 82, 122, 162]


def test_edge_or_tick():
    src = "mov per, 30\n tstart\n wait edge_or_tick ui0 | jtick 5\n hi uo0\n halt\n hi uo1\n halt"
    assert Rig(src).run(60, ui=lambda c: c >= 10).e.out == 1
    late = Rig(src).run(60)
    assert late.e.out == 2 and late.times(2) == [31] and not late.th.tick
    both = Rig(src).run(33, ui=lambda c: c >= 29)            # edge and tick in the same clock: an edge, and the tick is taken
    assert both.e.out == 1 and both.times(2) == [31] and not both.th.tick


# ------------------------------------------------------------------ registers and branches
def test_alu():
    r = random.Random(2)
    fn = {"add": lambda a, b: a + b, "sub": lambda a, b: a - b, "and": lambda a, b: a & b, "or": lambda a, b: a | b,
          "xor": lambda a, b: a ^ b, "shl": lambda a, b: a << b % 16, "shr": lambda a, b: a >> b % 16}
    for op, f in fn.items():
        for _ in range(20):
            a, b = r.getrandbits(16), r.getrandbits(16)
            b = b % 16 if op in ("shl", "shr") and r.random() < .5 else b
            th = regs(f"mov y, {a}\n mov z, {b}\n {op} x, y, z")
            assert th.x == f(a, b) & 0xFFFF
            if op not in ("shl", "shr") or b < 16:
                assert regs(f"mov y, {a}\n {op} y, y, {b}").y == f(a, b) & 0xFFFF


def test_register_file():
    names = ["x", "y", "z", "osr", "isr", "per", "crcl", "crch", "polyl", "polyh"]
    src = "\n".join(f"mov {n}, {0x1111 * (i + 1)}" for i, n in enumerate(names))
    th = regs(src)
    assert [th.x, th.y, th.z, th.osr, th.isr, th.per] == [0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666]
    assert (th.crc, th.poly) == (0x88887777, 0xAAAA9999)
    for i, n in enumerate(names):
        assert regs(src + f"\n mov z, {n}").z == 0x1111 * (i + 1)
    # a write to one half leaves the other one alone, also when bits have to be cleared
    ones = "mov crcl, 0xFFFF\n mov crch, 0xFFFF\n mov polyl, 0xFFFF\n mov polyh, 0xFFFF\n"
    th = regs(ones + "mov crcl, 0x1234\n mov polyl, 0x5678")
    assert (th.crc, th.poly) == (0xFFFF1234, 0xFFFF5678)
    th = regs(ones + "mov crch, 0x1234\n mov polyh, 0x5678")
    assert (th.crc, th.poly) == (0x1234FFFF, 0x5678FFFF)
    assert regs("mov cfg, 0xFFFF\n mov z, cfg").z == 0x3FFF
    assert regs("mov frac, 0xFFFF\n mov z, frac").z == 0xFF
    assert regs("nop\n nop\n mov z, pc").z == 2
    r = Rig("mov uo, 0xFFA5\n mov uo, 0x0F0A\n mov uio, 0x3C18\n nop\n mov x, uo\n mov y, uio\n mov z, pins\n halt").run(20, ui=0x5A, uio=0xC3)
    assert (r.th.x, r.th.y, r.th.z) == (0xAA, 0x3C18, 0xC35A) and (r.e.uo_out, r.e.uio_out, r.e.uio_oe) == (0xAA, 0x18, 0x3C)


@pytest.mark.parametrize("cond,taken,not_taken", [
    ("beq y, 7, {}", 7, 0x1007), ("bne y, 7, {}", 0x1007, 7), ("bltu y, 7, {}", 6, 7), ("bgeu y, 7, {}", 7, 6),
    ("bltu y, 7, {}", 0, 0xFFFF), ("bbs y, 15, {}", 0x8000, 0x7FFF), ("bbc y, 0, {}", 0xFFFE, 1), ("djnz y, {}", 2, 1), ("djnz y, {}", 0, 1)])
def test_register_branches(cond, taken, not_taken):
    for v, z in ((taken, 1), (not_taken, 0)):
        assert regs(f"mov y, {v}\n {cond.format(4)}\n halt\n nop\n mov z, 1").z == z, v


def test_bit_branches_for_every_bit():
    for b in range(16):
        r = Rig(f"mov y, {1 << b}\n" + "\n".join(f"bbs y, {k}, {k + 2}" for k in range(16)) + "\n halt")
        r.run(1)
        for k in range(16):                    # each branch on its own, taken or not
            for op in (5, 6):
                r.e.imem[0][1] = 0x90000000 | op << 24 | 1 << 20 | k << 8 | 40
                r.e.th[0].pc = 1
                r.run(1)
                assert (r.th.pc == 40) == ((k == b) == (op == 5))


def test_bank_size():
    for bad in (0, 3, 65, 512):
        with pytest.raises(ValueError):
            Emu(imem_depth=bad)
    for good in (1, 64, 256):
        e = Emu(imem_depth=good)
        e.load(0, [0] * good)
        with pytest.raises(ValueError):
            e.load(0, [0] * (good + 1))


def test_reserved_fields_are_ignored():
    """Bits the document shows as 0 change nothing."""
    for word, extra in ((asm.encode("pull x", {}, 64), 0x010FFFFF), (asm.encode("setf 2", {}, 64), 0x001F0080), (asm.encode("bcrcz 5", {}, 64), 0x00FFFF00),
                        (asm.encode("mov x, y", {}, 64), 0x000FFFF0)):
        states = []
        for w in (word, word | extra):
            e = Emu()
            e.load(0, [w])
            e.start(0)
            e.host_push(0, 0x77)
            e.th[0].y = 5
            e.step()
            states.append((vars(e.th[0]), e.flags, e.out, e.oe, len(e.tx[0].q)))
        assert states[0] == states[1]


def test_each_control_bit_does_only_its_own_work():
    setup = """mov per, 2
        push.nb x
        push.nb x
        nop
        nop
        mov per, 0
        tclr
        mov polyl, 0x8408
        mov crcl, 0x1234
        setf 0
        {}
        nop
        halt"""
    def after(clause):
        r = Rig(setup.format(clause), fifo_depth=1).run(30)
        return r.th.overrun, r.th.rxovf, r.th.crc, r.e.flags
    base = (True, True, 0x1234, 1)
    for clause in ("nop", "tstart", "thalf", "tclr", "setf 0", "clrf 1"):
        assert after(clause) == base, clause
    assert after("clrerr") == after("clrerr | tstart") == (False, False, 0x1234, 1)
    assert after("crc0") == after("crc0 | tstart") == after("crc0 | tclr") == (True, True, 0, 1)
    assert after("crc1") == after("crc1 | thalf") == (True, True, 0xFFFF, 1)
    assert after("clrf 0") == (True, True, 0x1234, 0)


def test_error_flags_are_only_set_by_errors():
    r = Rig("pull.nb x\n pull.nb y.h\n in | hi uo1\n in | hi uo0\n halt")
    r.run(1)
    r.e.host_push(0, 0x35)
    r.run(20)
    assert (r.th.x, r.th.y) == (0, 0x3500) and not (r.th.rxovf or r.th.overrun or r.th.illegal)
    r = Rig("pull.nb x\n halt")
    r.e.host_push(0, 0x35)
    assert r.run(9).th.x == 0x35


def test_the_crc_only_takes_the_selected_bits():
    src = "mov polyl, 1\n mov cfg, inpin(ui0) | {}\n mov osr, 1\n nop\n out uo0 | in\n halt"
    got = [[Rig(src.format(c)).run(9, ui=ui).th.crc for ui in (0, 1)] for c in ("0", "CRC_TX", "CRC_RX", "CRC_TX | CRC_RX")]
    assert got == [[0, 0], [1, 1], [0, 1], [0, 0]]


def test_slot_b_does_not_sample():
    for pin in range(8):
        assert Rig(f"nop\n nop\n lo uo{pin} | hi uo{pin ^ 1}\n halt").run(9, ui=1).th.isr == 0


def test_state_after_reset():
    assert Rig("mov per, 10\n l: wait tick | jmp l").run(30).times(1) == [1, 11, 21]       # not started: the first tick is there at once
    e = Emu()
    assert [e.host_push(0, i) for i in range(9)] == [True] * 8 + [False]


def test_restart_needs_its_own_bits():
    r = Rig("mov per, 10\n tstart\n nop\n setf 0 | clrf 1\n clrerr\n crc0\n crc1\n wait tick").run(30)
    assert r.times(7) == [11]
    r = Rig("mov per, 4\n tstart\n nop\n nop\n nop\n setf 0\n wait tick").run(30)       # only tclr drops the tick of clock 5
    assert r.times(6) == [6]


def test_other_branches():
    def z(cond, **kw):
        r = Rig(f"mov x, 1\n nop\n nop\n {cond} 6\n halt\n nop\n mov z, 1\n halt", fifo_depth=2)
        for b in kw.get("tx", ()):
            assert r.e.host_push(0, b)
        r.e.rx[0].q.extend(kw.get("rx", ()))
        r.e.th[0].crc = kw.get("crc", 0)
        r.e.flags = kw.get("flags", 0)
        return r.run(20, ui=kw.get("ui", 0)).th.z
    assert (z("bph ui4,", ui=16), z("bph ui4,", ui=239), z("bpl ui4,", ui=16), z("bpl ui4,", ui=239)) == (1, 0, 0, 1)
    assert (z("btxe"), z("btxe", tx=[1])) == (1, 0)
    assert (z("brxf", rx=[1, 2]), z("brxf", rx=[1])) == (1, 0)
    assert (z("bcrcz"), z("bcrcz", crc=1 << 31), z("bcrcz", crc=1)) == (1, 0, 0)
    assert (z("bfs 2,", flags=4), z("bfs 2,", flags=11), z("bfc 2,", flags=4), z("bfc 2,", flags=11)) == (1, 0, 0, 1)


def test_loop_counts():
    for n in (1, 2, 9):
        assert len(Rig(f"mov x, {n}\n l: nop | djnz l\n halt").run(30).times(1)) == n
    assert len(Rig("l: djnz l\n halt").run(65600).times(0)) == 65536


def test_subroutine():
    r = Rig("mov y, b\n jmp send\n b: mov y, c\n jmp send\n c: halt\n send: tgl uo0\n add z, z, 1\n mov pc, y").run(30)
    assert r.th.z == 2 and r.th.pc == 4 and r.edges(0) == [(3, 1), (8, 0)]


def test_addresses_wrap():
    r = Rig("nop\nadd x, x, 1\nnop\nnop", imem_depth=4).run(12)
    assert r.th.x == 3


# ------------------------------------------------------------------ pins
def test_pin_operations():
    r = Rig("hi uio0 | lo uio1\n z uio0 | z uio1\n tgl uio1\n tgl uio0\n hi uo0 | z uo1\n z uo2 | lo uo0").run(8)
    assert [(o >> 8 & 3, e) for o, e in zip(r.out, r.oe)][:5] == [(0, 0), (1, 3), (1, 0), (3, 2), (2, 3)]
    assert [o & 7 for o in r.out][5:7] == [0b011, 0b110]


def test_open_drain_never_drives_high():
    r = Rig("mov osr, 0b0110100110010110\n mov x, 16\n l: outod uio4 | outod" .replace(" | outod", "") + " | djnz l\n z uio4\n halt").run(30)
    assert all(not (o >> 12 & 1) for o in r.out)
    assert [e >> 4 & 1 for e in r.oe][3:20] == [1 - (0b0110100110010110 >> i & 1) for i in range(16)] + [0]
    r = Rig("mov osr, 5\n outod uo1\n outod uo1\n outod uo1\n outod uo1").run(8)
    assert r.edges(1) == [(2, 1), (3, 0), (4, 1), (5, 0)] and r.e.oe == 0


def test_differential_output():
    for pin, other in ((4, 5), (5, 4)):
        r = Rig(f"mov cfg, TXMSB\n mov osr, 0xB000\n mov x, 5\n l: outdiff uo{pin} | djnz l").run(9)
        assert [(o >> pin & 1, o >> other & 1) for o in r.out[4:9]] == [(1, 0), (0, 1), (1, 0), (1, 0), (0, 1)]


def test_thread_0_wins_a_pin_conflict():
    src = "nop\n{}\n halt\n.thread 1\n nop\n{}\n halt"
    assert Rig(src.format("hi uo0", "lo uo0 | hi uo1"), (0, 1)).run(6).e.out == 0b11
    assert Rig(src.format("lo uo0", "hi uo0 | hi uo1"), (0, 1)).run(6).e.out == 0b10
    r = Rig(src.format("z uio0", "hi uio0"), (0, 1)).run(6)
    assert (r.e.uio_out, r.e.uio_oe) == (1, 0)


def test_slot_a_wins_within_an_instruction():
    r = Rig("nop\n nop").run(0)
    r.e.load(0, [0b0_000_0000_001_0011_10_0011_0_00_00000000])       # lo uo3, hi uo3
    assert r.run(3).e.out == 0


# ------------------------------------------------------------------ shifting, FIFOs, flags
def test_shift_directions():
    pattern = [1, 0, 0, 1, 1, 1, 0, 1]
    ui = lambda c: pattern[c] << 6 if c < 8 else 0
    src = "mov cfg, inpin(ui6){}\n mov x, 8\n l: in | djnz l\n push isr{}\n halt"        # the first bit is seen in clock 2
    msb, lsb = int("".join(map(str, pattern)), 2), int("".join(map(str, pattern[::-1])), 2)
    assert Rig(src.format(" | RXMSB", "")).run(20, ui=ui).e.host_pop(0) == msb
    assert Rig(src.format("", ".h")).run(20, ui=ui).e.host_pop(0) == lsb
    for cfg, h, bits in (("0", "", 0xA7), ("TXMSB", ".h", int(f"{0xA7:08b}"[::-1], 2))):
        r = Rig(f"mov cfg, {cfg}\n pull osr{h}\n mov x, 9\n l: out uo0 | djnz l\n halt")
        r.e.host_push(0, 0xA7)
        r.run(20)
        assert sum((o & 1) << i for i, o in enumerate(r.out[4:13])) == bits      # the ninth bit is 0


def test_fifo():
    r = Rig("l: pull x\n push x\n jmp l", fifo_depth=4)
    r.run(5)
    assert r.th.pc == 0
    sent, got = [], []
    rng = random.Random(3)
    for i in range(3000):
        slow = (i // 300) % 2
        if rng.random() < (.5, .2)[slow] and r.e.host_push(0, i & 255):
            sent.append(i & 255)
        if rng.random() < (.2, .5)[slow]:
            b = r.e.host_pop(0)
            got += [] if b is None else [b]
        r.run(1)
    got += list(r.e.rx[0].q)
    left = list(r.e.tx[0].q) + ([r.th.x] if r.th.pc == 1 else [])
    assert len(got) > 300 and sorted(got + left) == sorted(sent) and got == sent[:len(got)]


def test_fifo_corner_cases():
    r = Rig("mov x, 0x1234\n push x\n push.nb x.h\n push.nb x\n berr rxovf, 6\n halt\n push x\n halt", fifo_depth=2).run(20)
    assert list(r.e.rx[0].q) == [0x34, 0x12] and r.th.rxovf and r.th.pc == 6      # stuck in the blocking push
    r.e.host_pop(0)
    r.run(3)
    assert list(r.e.rx[0].q) == [0x12, 0x34] and r.th.pc == 7
    r = Rig("mov x, 9\n pull.nb x\n pull y\n pull z.h\n pull pc", fifo_depth=2).run(5)
    assert r.th.x == 9 and r.th.pc == 2
    assert [r.e.host_push(0, b) for b in (1, 2, 3)] == [True, True, False]
    r.run(3)
    r.e.host_push(0, 40)
    r.run(1)
    assert (r.th.y, r.th.z, r.th.pc) == (1, 0x200, 40)


def test_flags_between_threads():
    r = Rig("nop\n nop\n nop\n setf 1\n halt\n.thread 1\n l: bfc 1, l\n clrf 1\n hi uo0\n halt", (0, 1)).run(20)
    assert r.edges(0) == [(7, 1)] and r.e.flags == 0       # set in 3, seen in 4, cleared in 5, pin written in 6
    r = Rig("nop\n setf 2\n halt\n.thread 1\n nop\n clrf 2\n halt", (0, 1)).run(9)
    assert r.e.flags == 4


def test_halt_illegal_and_restart():
    r = Rig("mov x, 3\n wait high ui0 | halt | setf 0\n hi uo0").run(20)
    assert not r.th.halted
    r.run(20, ui=1)
    assert r.th.halted and (r.th.pc, r.th.x, r.e.out, r.e.flags) == (1, 3, 0, 1)
    r.e.stop(0)
    r.run(3)
    assert r.th.x == 0 and r.e.flags == 1
    r.e.start(0)
    assert r.run(2).th.x == 3
    for w in (0xD0000000, 0xE0000000, 0xFFFFFFFF, 0x9F000000):
        r = Rig(f"nop\n .word {w}\n hi uo0").run(20)
        assert r.th.illegal and r.th.halted and r.th.pc == 1 and r.e.out == 0


def test_halt_stops_the_timer():
    r = Rig("mov per, 10\n mov cfg, RESYNC\n tstart\n nop\n halt").run(100, ui=lambda c: c >= 50)
    assert not r.th.overrun and not r.th.tick and r.th.tcnt == 7


def test_reset_keeps_only_the_program():
    r = Rig("mov uo, 0xFFFF\n mov uio, 0xFFFF\n setf 3\n push x\n halt").run(20)
    r.e.reset()
    fresh = Emu()
    for name in ("out", "oe", "flags", "run", "cycle", "s1", "s2", "s3"):
        assert getattr(r.e, name) == getattr(fresh, name)
    assert r.e.rx[0].empty and vars(r.e.th[0]) == vars(fresh.th[0]) and r.e.imem[0][0]


# ------------------------------------------------------------------ CRC
def bitrev(v, w):
    return int(f"{v:0{w}b}"[::-1], 2)


def crc_program(poly, seed, inv, n_bytes, width, msb):
    return f"""
        .equ MODE {'TXMSB' if msb else '0'}
        mov polyl, {poly & 0xFFFF}
        mov polyh, {poly >> 16}
        crc{seed}
        mov y, {n_bytes}
        mov cfg, MODE | CRC_TX
 byte:  pull osr{'.h' if msb else ''}
        mov x, 8
 bit:   out uo0 | hi uo1 | djnz bit
        lo uo1
        djnz y, byte
        mov z, crcl
        mov cfg, MODE | TXCRC{' | CRCINV' if inv else ''}
        mov x, {width}
 crc:   out uo0 | hi uo1 | djnz crc
        lo uo1
        halt"""


def crc_bits(poly, seed, inv, data, width, msb):
    r = Rig(crc_program(poly, seed, inv, len(data), width, msb), fifo_depth=64)
    for b in data:
        r.e.host_push(0, b)
    r.run(40 + 14 * len(data) + width)
    assert r.th.halted
    return [o & 1 for o in r.out if o & 2]                      # uo1 marks the clocks that carry a bit


CHECK = b"123456789"


@pytest.mark.parametrize("seed", range(3))
def test_crc32_and_ccitt_against_the_python_library(seed):
    data = CHECK if not seed else random.Random(seed).randbytes(33)
    bits = crc_bits(0xEDB88320, 1, True, data, 32, False)
    message = [b >> i & 1 for b in data for i in range(8)]
    assert bits[:len(message)] == message
    assert sum(b << i for i, b in enumerate(bits[len(message):])) == zlib.crc32(data)
    # MSB first, CRC sent with its highest bit first: XMODEM
    bits = crc_bits(0x8408, 0, False, data, 16, True)
    message = [b >> i & 1 for b in data for i in range(7, -1, -1)]
    assert bits[:len(message)] == message
    assert int("".join(map(str, bits[len(message):])), 2) == binascii.crc_hqx(data, 0)


def test_crc_usb_and_can_against_long_division():
    def divide(bits, width, poly, ones):
        """The textbook left-shifting register, polynomial in normal notation."""
        reg = (1 << width) - 1 if ones else 0
        for b in bits:
            top = reg >> (width - 1) & 1 ^ b
            reg = (reg << 1 & (1 << width) - 1) ^ (poly if top else 0)
        return reg
    rng = random.Random(4)
    for width, normal, reflected, ones in ((16, 0x8005, 0xA001, 1), (5, 0x05, 0x14, 1), (15, 0x4599, 0x4CD1, 0)):
        assert bitrev(normal, width) == reflected              # the values in docs/ISA.md
        for _ in range(5):
            data = rng.randbytes(7)
            bits = crc_bits(reflected, ones, bool(ones), data, width, False)
            want = divide([b >> i & 1 for b in data for i in range(8)], width, normal, ones) ^ ((1 << width) - 1 if ones else 0)
            assert int("".join(map(str, bits[56:])), 2) == want


def test_receiver_crc_residue_and_parity():
    src = """mov polyl, 0x8320
        mov polyh, 0xEDB8
        crc1
        mov cfg, inpin(ui0) | CRC_RX
        mov x, {n}
        l: in | djnz l
        halt"""
    data = b"residue"
    frame = data + zlib.crc32(data).to_bytes(4, "little")
    bits = [b >> i & 1 for b in frame for i in range(8)]
    ui = lambda c: bits[c - 3] if 3 <= c < 3 + len(bits) else 0         # the first `in` is clock 5
    assert Rig(src.format(n=len(bits))).run(200, ui=ui).th.crc == 0xDEBB20E3
    for v in range(256):
        assert crc_bits(1, 0, False, [v], 1, False)[8] == bin(v).count("1") % 2


# ------------------------------------------------------------------ protocols
UART = """
        .equ RATE {rate}
        .equ RX ui1
        .equ TX uo4
        hi TX                       ; thread 0: transmitter
        mov per, period(60000000, RATE)
        mov frac, frac(60000000, RATE)
        tstart
next:   pull osr
        mov x, 8
        tclr | clrerr
        wait tick | lo TX
bit:    wait tick | out TX | djnz bit
        wait tick | hi TX
        wait tick
        berr overrun, late
        jmp next
late:   halt
        .thread 1                   ; receiver
        mov cfg, inpin(RX)
        mov per, period(60000000, RATE)
        mov frac, frac(60000000, RATE)
idle:   wait high RX
        wait fall RX | thalf | clrerr
        wait tick
        bph RX, idle                ; a glitch, not a start bit
        mov x, 8
rbit:   wait tick | in | djnz rbit
        wait tick
        bpl RX, idle                ; framing error: drop the byte
        berr overrun, late
        push isr.h
        jmp idle
late:   halt
"""


@pytest.mark.parametrize("rate", [115200, 921600, 3000000])
def test_uart_loopback_and_independent_receiver(rate):
    data = random.Random(rate).randbytes(6)
    r = Rig(UART.format(rate=rate), (0, 1))
    for b in data:
        r.e.host_push(0, b)
    for _ in range(int(6 * 12 * 60e6 / rate) + 100):
        r.run(1, ui=(r.e.uo_out >> 4 & 1) << 1)
    assert bytes(r.e.rx[1].q) == data and not r.e.th[0].halted and not r.e.th[1].halted
    # the wire, read by code that knows nothing about the processor
    line, bit, t, got = [o >> 4 & 1 for o in r.out], 60e6 / rate, 10, []
    while len(got) < len(data):
        t = line.index(0, t)
        s = [line[int(t + (i + .5) * bit)] for i in range(10)]
        assert s[0] == 0 and s[9] == 1
        got.append(sum(b << i for i, b in enumerate(s[1:9])))
        t = int(t + 9.5 * bit)
    assert bytes(got) == data


def test_uart_receiver_tolerates_rate_error_and_rejects_glitches():
    data = [0x00, 0xFF, 0x55, 0x80, 0x01]
    for error in (-.03, 0, .03):
        bit = 60e6 / 921600 * (1 + error)
        wave = [1] * 200 + [0] * 8 + [1] * 200                    # 8 clocks of 65 are a glitch
        for b in data:
            for k, v in enumerate([0] + [b >> i & 1 for i in range(8)] + [1]):
                wave += [v] * (round(bit * (k + 1)) - round(bit * k))
        r = Rig(UART.format(rate=921600), (1,)).run(len(wave) + 50, ui=lambda c: 2 * (wave[c] if c < len(wave) else 1))
        assert list(r.e.rx[1].q) == data, error


@pytest.mark.parametrize("mode", range(4))
def test_spi_controller(mode):
    cpol, cpha = mode >> 1, mode & 1
    idle, act = ("hi", "lo") if cpol else ("lo", "hi")
    bit = (f"bit: wait tick | out uo1 | {act} uo0\n wait tick | in | {idle} uo0 | djnz bit" if cpha else
           f"bit: wait tick | out uo1 | {idle} uo0\n wait tick | in | {act} uo0 | djnz bit")
    r = Rig(f"""{idle} uo0 | hi uo2
        mov cfg, inpin(ui0) | TXMSB | RXMSB
        mov per, 5                  ; 6 MHz
        pull osr.h
        mov x, 8
        tstart
        lo uo2
        {bit}
        wait tick | {idle} uo0
        wait tick | hi uo2
        push isr
        halt""")
    mosi, miso = 0xB1, 0x6D
    r.e.host_push(0, mosi)
    got, sck, cs, shift, line = [], cpol, 1, [miso >> i & 1 for i in range(7, -1, -1)], 0
    for _ in range(140):                                          # an SPI target
        r.run(1, ui=line)
        s, c, d = r.e.uo_out & 1, r.e.uo_out >> 2 & 1, r.e.uo_out >> 1 & 1
        if r.e.cycle > 2 and cs and not c:
            assert s == cpol
            if not cpha:
                line = shift.pop(0)
        elif not c and s != sck:
            if (s != cpol) != bool(cpha):
                got.append(d)
            elif shift:
                line = shift.pop(0)
        if r.e.cycle > 2:
            sck, cs = s, c
    assert int("".join(map(str, got)), 2) == mosi and len(got) == 8 and r.e.host_pop(0) == miso


@pytest.mark.parametrize("ack", [0, 1])
def test_i2c_address_byte_with_clock_stretching(ack):
    r = Rig("""
        .equ SDA uio0
        .equ SCL uio1
        mov cfg, inpin(SDA) | TXMSB | RXMSB
        mov per, 75                 ; half of a 400 kHz bit
        pull osr.h
        or osr, osr, 0x80           ; ninth bit: release SDA for the acknowledge
        mov x, 9
        tstart
        wait tick | lo SDA          ; start
bit:    wait tick | lo SCL
        nop                         ; hold time of SDA after SCL falls
        outod SDA
        wait tick | z SCL
        wait high SCL | tstart      ; stretching: the high time counts from the real edge
        in | djnz bit
        wait tick | lo SCL
        lo SDA
        wait tick | z SCL
        wait high SCL | tstart
        wait tick | z SDA           ; stop
        push isr
        push isr.h
        halt""")
    r.e.host_push(0, 0xA6)
    got, scl0, sda0, starts, stops, stretch, target_sda, falls, highs, rise_t = [], 1, 1, 0, 0, 0, 1, 0, [], None
    for _ in range(6000):
        pads = r.e.pads(0xFF)
        scl = pads >> 1 & 1 & (stretch == 0)
        sda = pads & 1 & target_sda
        if scl and scl0 and sda != sda0:
            starts, stops = starts + (not sda), stops + sda
        if scl and not scl0:
            got.append(sda)
            rise_t = r.e.cycle
        if not scl and scl0:
            falls += 1
            if rise_t is not None:
                highs.append(r.e.cycle - rise_t)
            target_sda = ack if falls == 9 else 1                  # SCL falls once after the start, then after each bit
            stretch = 400 if falls == 5 else 0
        stretch -= stretch > 0
        scl0, sda0 = scl, sda
        r.run(1, uio=0xFC | scl << 1 | sda)
    assert r.th.halted and (starts, stops) == (1, 1)
    assert got == [int(b) for b in f"{0xA6:08b}"] + [ack, 0]
    assert r.e.host_pop(0) == (0xA6 << 1 | ack) & 0xFF and r.e.host_pop(0) == 1
    assert min(highs) >= 75
    assert not any(o & e << 8 for o, e in zip(r.out, r.oe))        # nothing on the bus is ever driven high


# ------------------------------------------------------------------ whole machine
def random_word(rng):
    """Any instruction, reserved ones rarely, with fields that make things happen often."""
    k = rng.random()
    if k < .5:
        kind = rng.choice([0, 0, 0, 1, 1, 2, 3, 4, 5, 6, 7])
        return kind << 28 | rng.getrandbits(28)
    if k < .72:
        return 0x80000000 | rng.getrandbits(28)
    if k < .85:
        return 0x90000000 | rng.randrange(15) << 24 | rng.getrandbits(24)
    if k < .93:
        return 0xA0000000 | rng.getrandbits(28)
    if k < .97:
        return 0xB0000000 | rng.getrandbits(28) & ~(0x20 if rng.random() < .9 else 0)
    return 0xC0000000 | rng.getrandbits(28)


def random_run(seed, clocks=400, second=True, check=None):
    rng = random.Random(seed)
    e = Emu(fifo_depth=4)
    e.trace = []
    programs = [[random_word(rng) for _ in range(64)] for _ in range(2)]
    stim = [(rng.getrandbits(8) if rng.random() < .3 else None, rng.random(), rng.getrandbits(8)) for _ in range(clocks)]
    ui = 0
    for t in range(2):
        e.load(t, programs[t])
        if t == 0 or second:
            e.start(t)
    for new, p, b in stim:
        ui = ui if new is None else new
        for t in range(2):
            if p < .1:
                e.host_push(t, b)
            elif p > .9:
                e.host_pop(t)
        e.step(ui, b if new is not None else 0)
        if check:
            check(e)
    return e


def test_state_stays_within_its_flip_flops():
    def check(e):
        assert 0 <= e.out < 1 << 16 and 0 <= e.oe < 256 and 0 <= e.flags < 16
        for t in range(2):
            th = e.th[t]
            assert all(0 <= v < 1 << 16 for v in (th.x, th.y, th.z, th.osr, th.isr, th.per, th.tcnt))
            assert 0 <= th.frac < 256 and 0 <= th.tacc < 256 and th.cfg & ~0x3FFF == 0 and 0 <= th.pc < 64 and 0 <= th.ones <= 5
            assert 0 <= th.crc < 1 << 32 and 0 <= th.poly < 1 << 32
            assert all(0 <= v < 1 << 16 for v in (th.pll_n, th.pll_d, th.pll_acc))
            assert len(e.tx[t].q) <= 4 and len(e.rx[t].q) <= 4
    done = sum(len(random_run(s, check=check).trace) for s in range(300))
    assert done > 5000


def test_threads_do_not_disturb_each_others_timing():
    """Without the shared state (flags, and reading back output flops) thread 0 does the same with and without thread 1."""
    def private(w):
        if w >> 31 == 0:
            return w >> 21 & 7 not in (3, 4, 5, 7)         # with NRZI `out` depends on the flop
        if w >> 28 == 8:
            return not (w >> 16 & 15 >= 14 or (not w >> 24 & 1 and w & 15 >= 14))
        if w >> 28 == 9:
            return w >> 24 & 15 not in (12, 13) and w >> 20 & 15 < 14
        return not (w >> 28 == 10 and w >> 27 & 1 and w >> 20 & 15 >= 14)
    checked = 0
    for s in range(400):
        both, alone = random_run(s), random_run(s, second=False)
        a, b = [x for x in both.trace if x[1] == 0], alone.trace
        if all(private(x[3]) for x in b):       # judged by the run without thread 1, so a disturbance cannot hide itself
            checked += len(b)
            assert a == b and vars(both.th[0]) == vars(alone.th[0])
    assert checked > 2000


# ------------------------------------------------------------------ line codes
def ones_and_zeros(rng, n):
    """Mostly ones, in rows of every length."""
    return [int(rng.random() < .85) for _ in range(n)]


def send(code, bits, pin="uo0", op="out", start="lo uo0"):
    """The level of the pin in every symbol, one per tick."""
    value = sum(b << i for i, b in enumerate(bits))
    r = Rig(f"mov cfg, {code}\n {start}\n mov per, 3\n mov osr, {value}\n mov x, {len(bits)}\n tstart\n l: wait tick | {op} {pin} | djnz l\n halt").run(200)
    assert r.th.halted and r.th.osr == 0 and not r.th.overrun
    end = r.times(7)[0]
    return r, [r.out[c + 1] & 0xFFFF for c in range(8, end, 3)]      # tstart is in clock 5, the first tick in clock 8


def test_nrzi_changes_the_level_for_a_zero():
    for start, level in ("lo uo0", 0), ("hi uo0", 1):
        want = []
        for b in [0, 1, 1, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1]:
            level ^= not b
            want.append(int(level))
        r, got = send("NRZI", [0, 1, 1, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1], start=start)
        assert [g & 1 for g in got] == want


def test_manchester_sends_the_complement_first():
    bits = [1, 0, 0, 1, 1, 1, 0, 1]
    r, got = send("MANCH", bits, op="outdiff")
    assert got == [2 - v for b in bits for v in (1 - b, b)]          # uo0 is the bit, uo1 its complement
    r = Rig("mov cfg, MANCH\n mov osr, 1\n outod uio0\n out uio1 | in\n halt").run(10, ui=1)
    assert [r.oe[c] for c in range(3, 7)] == [1, 0, 2, 2] and [r.out[c] >> 9 & 1 for c in (5, 6)] == [1, 0]
    assert r.times(2) == [2, 3] and r.times(3) == [4, 5] and r.th.isr == 0x8000, "two passes, and one bit received"


def test_manchester_feeds_the_crc_once_per_bit():
    src = "mov polyl, 0xA001\n crc1\n mov osr, 0x5C3A\n mov cfg, CRC_TX{}\n mov x, 16\n l: out uo0 | djnz l"
    assert regs(src.format("")).crc == regs(src.format(" | MANCH")).crc == regs(src.format(" | USB")).crc == regs(src.format(" | NRZI")).crc != 0xFFFF


def test_usb_sends_a_zero_after_six_ones():
    rng = random.Random(4)
    for _ in range(60):
        bits, want, ones, level = ones_and_zeros(rng, 16), [], 0, 0
        for b in bits:
            level ^= 1 - b
            want.append(level)
            ones = ones + 1 if b else 0
            if ones == 6:
                level, ones = 1 - level, 0
                want.append(level)
        r, got = send("USB", bits)
        assert [g & 1 for g in got] == want


def receive(symbols):
    """`symbols` are levels of ui0, one per tick.  Ends right after the last one."""
    n = len(symbols)
    return Rig("mov cfg, inpin(ui0) | USB | RXMSB\n mov per, 3\n tstart\n l: wait tick | in | jmp l").run(
        3 + 3 * n, ui=lambda c: symbols[min(max((c - 1) // 3, 0), n - 1)]).th


def test_usb_receiver_drops_the_stuffed_bit():
    rng = random.Random(5)
    for _ in range(60):
        bits, level, symbols, ones = [0] + ones_and_zeros(rng, 15), 0, [], 0
        for b in bits:
            level ^= 1 - b
            symbols.append(level)
            ones = ones + 1 if b else 0
            if ones == 6:
                level, ones = 1 - level, 0
                symbols.append(level)
        th = receive(symbols)
        assert th.isr == int("".join(map(str, bits)), 2) and not th.stufferr


def test_usb_sixth_one_arrives_at_once_and_a_seventh_is_an_error():
    for n, isr, error in (6, 0x1F, False), (7, 0x3F, False), (8, 0x3F, True), (9, 0x7F, True):
        th = receive([1] * n)                                # the level was 0 before: a 0, then ones
        assert (th.isr, th.stufferr) == (isr, error), n
    src = "mov cfg, USB\n" + "in\n" * 9 + "{}\n berr stuff, bad\n halt\n bad: mov y, 1"
    th = regs(src.format("nop"))                             # the level is 0 all the time: ones from the start
    assert (th.y, th.isr, th.ones) == (1, 0xFF80, 3)
    assert regs(src.format("clrerr")).y == 0


def test_every_in_remembers_the_level_for_nrzi():
    src = "nop\n nop\n nop\n in\n mov cfg, NRZI\n mov isr, 0\n nop\n nop\n nop\n in\n halt"
    for first, second in (0, 0), (0, 1), (1, 0), (1, 1):     # whatever the code was at the first `in`
        r = Rig(src).run(20, ui=lambda c: first if c < 4 else second)
        assert r.th.isr == (0x8000 if first == second else 0)


def test_manchester_receiver_ignores_edges_inside_the_window():
    src = "mov cfg, inpin(ui0) | MANCH | RESYNC\n mov per, 6\n tstart\n l: wait edge_or_tick ui0 | jmp l"
    flips = [30, 33, 38, 41, 47]                             # seen two clocks later; 33 and 41 are less than 6 clocks after a counted one
    r = Rig(src).run(80, ui=lambda c: sum(c >= f for f in flips) & 1)
    seen = [c for c in r.times(3) if c > 30]
    assert seen[:3] == [32, 40, 49]
    assert seen[3:] == [61, 67, 73, 79], "without edges the first tick comes after two periods, then one per period"
    assert r.th.overrun is False


def test_manchester_window_and_waits_for_edges():
    r = Rig("mov cfg, inpin(ui0) | MANCH | RESYNC\n mov per, 6\n tstart\n wait rise ui0\n wait fall ui0\n halt").run(
        80, ui=lambda c: sum(c >= f for f in (30, 33, 39, 46)) & 1)
    assert r.times(3) == [32] and r.times(4) == [48], "the falling edge at 33 is inside the window"


def test_model_does_not_share_the_assemblers_tables():
    with open(emu_model.__file__, encoding="utf-8") as f:
        assert not [ln for ln in f if ln.startswith(("import", "from")) and ("isa" in ln or "asm" in ln)]


def test_example_in_the_isa_document():
    with open(os.path.join(os.path.dirname(emu_model.__file__), "..", "docs", "ISA.md"), encoding="utf-8") as f:
        src = f.read().split("## 5.")[1].split("```")[1]
    r = Rig(src)
    r.e.host_push(0, 0x4B)
    r.run(12 * 521)
    line = [o & 1 for o in r.out]
    t = line.index(0, 5)
    assert [line[int(t + (i + .5) * 60e6 / 115200)] for i in range(11)] == [0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 1] and not r.th.halted


def test_driving_a_pin_enables_only_that_pin():
    for p in range(8):
        for op in ("lo", "hi", "tgl", "out"):
            assert Rig(f"{op} uio{p}\n halt").run(3).e.oe == 1 << p
            other = (p + 3) % 8
            for b in ("lo", "hi"):
                r = Rig(f"{op} uio{p} | {b} uio{other}\n halt").run(3)
                assert r.e.oe == 1 << p | 1 << other and r.e.uio_out >> other & 1 == (b == "hi")


def test_conflicting_control_bits():
    r = Rig("mov per, 20\n mov polyl, 0x14\n .word 0xB000000F\n wait tick").run(40)
    assert r.times(3) == [12] and r.th.crc == 0x1F
