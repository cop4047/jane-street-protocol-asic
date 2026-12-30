"""The signal units on proto_core: rational time base, learner, CRC hunter, race and data objects, all registers compared with model/emu_model.py in every clock.

What the units have to find out is known here from signals.py and from the definitions of the CRCs, not from the model.
"""
import os
import random
from collections import Counter

import cocotb

from lockstep import Lockstep
import asm
from emu_model import CRCS, HUNT, Learner
from signals import KINDS, Board, leap, slow_line

SHARD = int(os.environ.get("SHARD", "0"))
CLOCKS = int(os.environ.get("UNIT_CLOCKS", "30000"))


async def begin(dut, *sources, ui=0):
    ls = Lockstep(dut)
    ls.ui = ui
    await ls.start()
    for t, src in enumerate(sources):
        await ls.load(t, asm.assemble(src).words[0])
    return ls


# ------------------------------------------------------------------ time base
@cocotb.test()
async def test_ticks_come_when_they_are_due(dut):
    """Tick k comes ceil(k d / n) clocks after a start, and half a period earlier after half a start: calculated here with whole numbers."""
    src = """
        mov cfg, DPLL
        sput pll_n, {n}
        sput pll_d, {d}
        nop
        {start}
        l: wait tick | tgl uo0 | jmp l"""
    ls = await begin(dut)
    for n, d in (1, 1), (6, 3125), (7, 16), (2, 3), (65535, 65535), (999, 1000), (40000, 65535), (1, 300), (3, 0), (255, 4999):
        for start in "tstart", "thalf":
            await ls.clock(run=0)
            await ls.load(0, asm.assemble(src.format(n=n, d=d, start=start)).words[0])
            await ls.clock(run=1)
            level, got = None, []
            for c in range(700):
                await ls.clock()
                now = int(dut.uo_out.value) & 1
                if level is not None and now != level:
                    got.append(c)
                level = now
            first = d - (d // 2 if start == "thalf" else 0)
            want = [-(-(first + k * d) // n) for k in range(700)] if d else []
            # the start is in clock 4 of the program, and the pin is seen one clock after the tick
            want = [t + 5 for t in want if t + 5 < 700]
            assert got == want, (n, d, start, got[:5], want[:5])


@cocotb.test()
async def test_an_edge_sets_the_phase_in_one_clock(dut):
    """RESYNC works with this time base as with the timer: the next tick comes half a period after the clock in which the edge is seen."""
    ls = await begin(dut, """
        mov cfg, DPLL | RESYNC | inpin(ui2)
        sput pll_n, 3
        sput pll_d, 100
        tstart
        l: wait tick | tgl uo3 | jmp l""")
    rng = random.Random(5)
    await ls.clock(run=1)
    for _ in range(12):
        await ls.clock()
    for _ in range(40):
        ls.ui ^= 4
        before, seen = int(dut.uo_out.value) >> 3 & 1, []
        for c in range(rng.randrange(22, 90)):
            await ls.clock()
            now = int(dut.uo_out.value) >> 3 & 1
            if now != before:
                seen.append(c)
            before = now
        # two flip-flops, then ceil(50 / 3) = 17 clocks, and one to see the pin; a tick of before can still come until the edge is seen
        assert [c for c in seen if c > 3][0] == 2 + 17 + 1, seen


# ------------------------------------------------------------------ learner
LEARN = "l: pull y\n sput learn, y\n jmp l"


@cocotb.test()
async def test_signals(dut):
    """Every kind of signal at the shortest symbol it is promised for, and at one more length."""
    ls = await begin(dut, LEARN)
    await ls.clock(run=1)
    for i, (kind, (_, least)) in enumerate(KINDS.items()):
        for unit in (least + .1, least * random.Random(f"{SHARD}-{kind}").uniform(1.2, 3)):
            b = Board(kind, unit, SHARD, .3)
            await ls.clock(ui=b.rest, thr=0, push=1)
            for c, level in enumerate(b.waveform()):
                await ls.clock(ui=level | (ls.emu.cycle & 15) << 4, thr=0)
                if ls.emu.learner.done and c > 10:             # until then this is the verdict of before
                    break
            await ls.clock()                                   # what is read here is from before the edge
            await ls.clock()
            u, d = dut.u_learner, lambda s: int(s.value)
            bad = b.problems(d(u.result), d(u.roles), d(u.pairs), d(u.unit_n), d(u.unit_d))
            assert not bad, (kind, unit, bad)


@cocotb.test()
async def test_very_slow_signals(dut):
    """Down to 1400 symbols per second the length is right, though a run does not fit into 16 bits any more; below that nothing is claimed.
    The quiet clocks are left out, in the RTL and in the model alike."""
    ls = await begin(dut, LEARN)
    await ls.clock(run=1)
    rng = random.Random(f"slow-{SHARD}")
    for unit, credible in (6250, 1), (21_000, 1), (31_000, 1), (42_500, 1), (90_000, 0), (200_000, 0):
        await ls.clock(ui=0, thr=0, push=0x11)
        for _ in range(8):
            await ls.clock()
        runs, before = slow_line(rng, unit), ls.compared
        while not ls.emu.learner.done:
            left = runs.popleft()
            ls.ui ^= 1
            while left > 0 and not ls.emu.learner.done:
                ln = ls.emu.learner
                quiet = ls.emu.s1 == ls.emu.s2 == ls.emu.s3 and ls.ui & 15 == ls.emu.s1 & 15 and ln.f == ls.emu.s2 & 15 and not ln.e1 and ln.state != Learner.IDLE
                skipped = leap(ln, left - 1) if quiet and left > 1 else 0
                if skipped:
                    dut.u_learner.rc.value = ln.rc
                    dut.u_learner.u_unit.acc.value = ln.acc
                left -= skipped + 1
                await ls.clock()
        for _ in range(3):
            await ls.clock()
        u = dut.u_learner
        result, n, d = int(u.result.value), int(u.unit_n.value), int(u.unit_d.value)
        assert result == 0x8000 | credible << 8, (unit, hex(result))
        assert not credible or abs(d / n / unit - 1) < .001, (unit, n, d)
        dut._log.info(f"{unit} clocks per symbol: {d}/{n}, {ls.compared - before} clocks compared")


@cocotb.test()
async def test_learner_soak(dut):
    """Signals that change from one to another at any time, glitches, commands at any time.  Every state has to be left in every way."""
    rng = random.Random(f"soak-{SHARD}")
    ls = await begin(dut, LEARN)
    await ls.clock(run=1)
    seen, last = Counter(), 0
    want = ["0 to 1", "1 to 0", "1 to 2", "2 to 0", "2 to 1", "2 to 3", "3 to 0", "3 to 4", "4 to 2", "4 to 3", "4 to 5", "5 to 0", "mode 0", "credible",
            "not credible"]
    while ls.compared < CLOCKS or (ls.compared < 8 * CLOCKS and not all(seen[k] for k in want)):
        kind = rng.choice(list(KINDS))
        b = Board(kind, rng.uniform(1.5, 7), rng.random(), rng.uniform(0, 1.2))
        wave = b.waveform()
        a = rng.randrange(len(wave) // 2)
        wave = wave[a:a + rng.choice((60, 400, 1500, 4000))]
        if rng.random() < .15:                 # a pin that begins and stops, and one that goes on
            a, b, slow = *rng.sample(range(4), 2), rng.randrange(4, 9)
            wave = [(c // 3 & 1 if c < 150 else 0) << a | (c // slow & 1) << b for c in range(3000)]
        hurry = rng.choice((0, .001, .02))
        noise = rng.choice((0, 0, .01))
        for level in wave:
            ln = ls.emu.learner
            h = {}
            if (ln.state == Learner.IDLE and rng.random() < .1) or rng.random() < (.003 if ln.state in (Learner.TMIN, Learner.AVG) else hurry):
                h = {"push": rng.choice((1, 1, 2, 3)) | rng.choice((0, 15, rng.getrandbits(4))) << 4 | rng.getrandbits(2) << 2}
            await ls.clock(ui=level ^ (rng.getrandbits(4) if rng.random() < noise else 0), thr=0, **h)
            now = ls.emu.learner
            if now.state != last:
                seen[f"{last} to {now.state}"] += 1
                last = now.state
            if now.done and now.state == 0:
                seen[f"mode {now.mode}"] += 1
                seen[f"code {now.code}"] += 1
                seen["credible" if now.ok else "not credible"] += 1
    dut._log.info(f"{ls.compared} clocks compared, {dict(sorted(seen.items()))}")
    missing = [k for k in want if not seen[k]]
    assert not missing, f"not exercised: {missing}"


def near(rng, *values):
    """One of the values or a neighbour of it, as an 8-bit count."""
    return min(max(rng.choice(values) + rng.choice((-1, 0, 0, 1)), 0), 255)


def corner(rng, ln):
    """Puts values into the registers of a learner that lie on or next to the limits of its decisions.  Only what can occur together: no more runs of a kind than
    runs, no more edges at a level than edges."""
    ln.prim, ln.synced, ln.state = rng.randrange(4), 1, rng.choice((Learner.EVAL,) * 3 + (Learner.MEAS, Learner.MEAS, Learner.AVG, Learner.TMIN))
    ep = rng.choice((15, 16, 17, 32, 48, 64, 80, 96, 127, 128))
    e = [near(rng, 0, 7, 8, 31, 32, ep // 4, ep // 2, ep // 2, ep, ep, min(2 * ep, 128)) for _ in range(4)]
    e[ln.prim] = ep
    for i in range(4):
        for j in range(4):
            part = min(near(rng, 0, e[j] // 16, 3 * e[j] // 8, e[j] // 2, e[j] - 3 * e[j] // 8, e[j] - e[j] // 16, e[j]), e[j])
            ln.m[i][j] = e[i] if i == j else part
    for k, (_, b) in enumerate(ln.PAIRS):
        ln.q[k] = min(near(rng, 0, e[b] // 4, e[b] - e[b] // 4, e[b]), e[b])
    wide = min(near(rng, ep // 16, ep // 8, ep - ep // 8, ep // 2), ep)
    ln.w0 = min(near(rng, ep // 16, *(wide // 2, wide // 3, 2 * wide // 3) * rng.randrange(3), wide - ep // 16), wide)
    ln.w1 = wide - ln.w0
    ln.hm = min(near(rng, 0, ep // 16), wide)
    ln.hg = min(max(near(rng, 0, wide - ln.hm - ep // 8), 0), wide - ln.hm)
    ln.sync, ln.syncbad, ln.susp, ln.sc = rng.getrandbits(1), rng.random() < .3, rng.getrandbits(1), rng.randrange(8)
    ln.fn = rng.choice((0, 0, 1, 100, 245, 246, 254, 255))
    ln.fd = rng.choice((0, 1000, 65500, 65530)) if ln.fn else 0
    ln.tmin = rng.choice((2, 3, 4, 5, 6, 7, 8, 12, 16, 0xFFFF))
    ln.cnt = rng.choice((0, 14, 15, 62, 63)) if ln.state == Learner.AVG else rng.randrange(16)
    ln.n = rng.choice((0, 3, 14, 15)) if ln.state == Learner.AVG else rng.choice((1, 2, 3, 4, 5, 16))
    ln.d = rng.choice((0x7FFF, 0x8000, 0xFFF0, 0xFFFF)) if rng.random() < .4 else ln.n * ln.tmin * rng.randrange(4, 7) // 4 + rng.randrange(2) & 0xFFFF
    ln.rc = rng.choice((1, 2, 3, 5, 8, 0xFFFD, 0xFFFF))
    if ln.state == Learner.MEAS:
        ln.u, ln.acc = rng.choice((0, 0, 1, 2, 8, 9, 10)), rng.randrange(max(ln.d, 1))
    ln.susp &= ln.sc == 7
    if ln.state in (Learner.TMIN, Learner.AVG):              # nothing is counted yet
        ln._forget()
        ln._clear()


def deposit(u, ln):
    for name in ("prim", "synced", "state", "w0", "w1", "hm", "hg", "sync", "syncbad", "susp", "sc", "fn", "fd", "cnt", "rc", "u"):
        getattr(u, name).value = int(getattr(ln, name))
    u.tm.value, u.unit_n.value, u.unit_d.value, u.u_unit.acc.value = ln.tmin, ln.n, ln.d, ln.acc
    u.m.value = sum(ln.m[i][j] << 8 * (4 * i + j) for i in range(4) for j in range(4))
    u.q.value = sum(n << 8 * i for i, n in enumerate(ln.q))


@cocotb.test()
async def test_corner_values(dut):
    """Real signals are far from the limits of the decisions, on purpose.  Here the counters start with values on both sides of every limit."""
    rng = random.Random(f"corner-{SHARD}")
    ls = await begin(dut, LEARN)
    await ls.clock(run=1)
    seen = Counter()
    for _ in range(1200):
        await ls.clock(thr=0, push=1)
        while ls.emu.learner.state != Learner.FIND:
            await ls.clock()
        ln, level, left = ls.emu.learner, ls.ui & 15, [0] * 4
        corner(rng, ln)
        deposit(dut.u_learner, ln)
        kind, pace = ln.state, rng.choice((3, 6, 14))
        for _ in range(14 if kind == Learner.EVAL else 40):
            for p in range(4):
                left[p] -= 1
                if left[p] < 0:
                    left[p] = rng.randrange(1, pace)
                    level ^= 1 << p
            await ls.clock(ui=level)
        ln = ls.emu.learner
        if kind == Learner.EVAL:
            assert ln.done
            seen.update([f"mode {ln.mode}", f"code {ln.code}", f"credible {ln.ok}"] + [f"role {r}" for r in ln.role])
        else:
            seen[f"{kind} to {ln.state}"] += 1
            await ls.clock(thr=0, push=2)
            while ln.state != Learner.IDLE:
                await ls.clock()
    dut._log.info(f"{ls.compared} clocks compared, {dict(sorted(seen.items()))}")
    rare = [k for k in [f"{k} {i}" for k in ("mode", "role") for i in range(4)] + ["code 0", "code 2", "code 3", "credible 0", "credible 1"] if seen[k] < 20]
    assert not rare, f"not exercised: {rare}"


@cocotb.test()
async def test_both_threads_write_at_once(dut):
    """Thread 0 wins, for each unit by itself.  A write to a register that only reads does nothing."""
    src = "wait rise ui4\n sput learn, {a}\n nop\n sput hunt, {b}\n sget x, hunt\n sput learn, {c}\n .word 0xC903FFFF\n .word 0xC9080000\n halt"
    ls = await begin(dut, src.format(a=0x31, b=4 | 16, c=2), src.format(a=0xC1, b=16, c=0xF1))
    await ls.clock(run=3)
    for c in range(20):
        await ls.clock(ui=16 * (c > 5))
        if ls.emu.learner.state == Learner.FIND:
            assert ls.emu.learner.mask == 3
    assert ls.emu.learner.done and int(dut.crcs.value) == 0xFFFF
    # one after the other: both count
    ls = await begin(dut, "wait rise ui4\n sput learn, 0x31\n halt", "wait rise ui4\n nop\n sput learn, 0xC1\n halt")
    await ls.clock(run=3)
    for c in range(20):
        await ls.clock(ui=16 * (c > 5))
    assert ls.emu.learner.mask == 12


@cocotb.test()
async def test_a_reset_in_the_middle(dut):
    """A reset while everything is busy leaves nothing behind: the bits before the hunter is on, and the end of a frame that never began, do not count."""
    src = "mov cfg, 0\n sput learn, 1\n sput hunt, HUNT_ARM | HUNT_START | HUNT_ON\nl: in | jmp l"
    rng = random.Random(f"reset-{SHARD}")
    for _ in range(12):
        ls = await begin(dut, src, src)
        await ls.clock(run=3)
        for c in range(rng.randrange(20, 1500)):
            await ls.clock(ui=c // 3 & 1 | (c // 6 & 1) << 1)
        ls = await begin(dut, "in\n in\n sput hunt, HUNT_END | HUNT_ON\n sput learn, 1\n halt", ui=rng.getrandbits(4))
        assert ls.emu.learner.state == Learner.IDLE and int(dut.learn_q.value) == 0
        await ls.clock(run=1)
        for _ in range(40):
            await ls.clock()
        assert int(dut.hunt_q.value) == 0


# ------------------------------------------------------------------ CRC hunter
CRC = [(5, 0x05), (8, 0x07), (15, 0x4599), (16, 0x1021)]          # width, polynomial as it is printed in the standards


def with_crc(bits, width, poly, ones, inverted):
    """The bits and their CRC in the order of the wire, by the textbook: the highest power first, in a register that shifts left."""
    r = (1 << width) - 1 if ones else 0
    for b in bits:
        r = (r << 1) ^ (poly if (r >> width - 1 ^ b) & 1 else 0)
        r &= (1 << width) - 1
    return bits + [(r >> i & 1) ^ inverted for i in range(width - 1, -1, -1)]


HUNTER = """
        mov cfg, inpin(ui0)
        sput hunt, HUNT_ARM | HUNT_ON | {t} * HUNT_T1
bit:    wait rise ui2 | in
        bpl ui1, bit
        sput hunt, HUNT_END | HUNT_START | HUNT_ON | {t} * HUNT_T1
        jmp bit"""


async def send(ls, frame):
    for i, b in enumerate(frame):
        last = 2 * (i == len(frame) - 1)
        await ls.clock(ui=b | last)
        await ls.clock(ui=b | last | 4)
        await ls.clock(ui=b | last | 4)
        await ls.clock(ui=b | last)


@cocotb.test()
async def test_every_crc_is_found(dut):
    rng = random.Random(f"crc-{SHARD}")
    for h in range(16):
        width, poly = CRC[h >> 2]
        t = rng.getrandbits(1)
        busy = "l: in | jmp l"                                 # the other thread also takes bits in, which must not matter
        ls = await begin(dut, *(HUNTER.format(t=t) if i == t else busy for i in range(2)))
        await ls.clock(run=3)
        for _ in range(5):
            await ls.clock(ui=0)
        for n in range(1, 7):
            await send(ls, with_crc([rng.getrandbits(1) for _ in range(rng.randrange(12, 50))], width, poly, h >> 1 & 1, h & 1))
            for _ in range(6):
                await ls.clock()
            assert int(dut.crcs.value) >> h & 1, f"hypothesis {h} was given up after {n} frames"
        got = int(dut.hunt_q.value)
        assert got == h | 0x30 | 6 << 8, f"hypothesis {h}: {got:#x}, left {int(dut.crcs.value):#x}"
        await send(ls, [1, 0, 1, 1, 0, 1, 0, 0, 1, 1, 1])      # not a frame of this kind
        for _ in range(6):
            await ls.clock()
        assert int(dut.crcs.value) == 0 and int(dut.hunt_q.value) == 7 << 8


@cocotb.test()
async def test_hunter_soak(dut):
    """Bits and commands at any time, from either thread, with every line code."""
    rng = random.Random(f"hunt-{SHARD}")
    src = """
        pull x
        shl x, x, 11
        mov cfg, x
l:      in | jmp m
m:      btxe l
        pull y
        sput hunt, y
        jmp l"""
    ls = await begin(dut, src, src)
    seen = Counter()
    for _ in range(max(CLOCKS // 6000, 2)):
        await ls.clock(run=0)
        for t in range(2):
            for _ in range(9):                                 # what is left in the FIFOs would be taken for the line code
                await ls.clock(run=3)
        for t in range(2):
            await ls.clock(thr=t, push=rng.randrange(4))
        await ls.clock(run=0)
        await ls.clock(run=3)
        for c in range(1500):
            if c % 100 == 0:
                ones = rng.choice((0, 0, .5, 1))               # after nothing but zeros a register that began with zeros is still 0
            h = {"thr": rng.getrandbits(1)}
            if rng.random() < .06:
                h["push"] = rng.choice((1, 2, 3, 3, 4, 6, rng.randrange(8))) | rng.getrandbits(1) << 3 | 16 * (rng.random() < .9)
            await ls.clock(ui=int(rng.random() < ones), **h)
            alive = ls.emu.hunter.read(CRCS)
            seen[f"left {min(bin(alive).count('1'), 3)}"] += 1
            seen["15 frames"] += ls.emu.hunter.read(HUNT) >> 8 == 15
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert seen["left 0"] and seen["left 3"]


# ------------------------------------------------------------------ race and data objects
def puppet(rng, on="RACE_ON | RACE_AUTO"):
    """A thread that says what the test tells it to, whatever is on the pins.  A byte from the host: with bit 7 a report, without it so many bytes of data."""
    reads = ("race", "r_cfg", "r_poly", "r_init", "r_left", "r_len", "r_shift", "r_n", "rule_d", "rule_n", "rule_line", "rule_frame")
    return f"""
        sput race, {on}
        mov cfg, inpin(ui{rng.randrange(4)})
next:   in
        sget y, {rng.choice(reads)}
        pull x
        bbs x, 7, report
data:   sput do, isr
        add isr, isr, 0x4D
        djnz x, data
        jmp next
report: sput race, x
        jmp next"""


# how the rules of a lane do: how often a report is good, how often the thread says anything in a clock, and the most bytes in front of a report
TEMPERS = {"good": (1, .1, 4), "slow": (1, .015, 3), "shaky": (.85, .08, 4), "bad": (0, .15, 3), "mute": (1, 0, 0), "long": (.95, .1, 24), "hurry": (1, .5, 2), "even": (1, .1, 1)}


def say(rng, temper):
    """One object for the puppet, as bytes from the host."""
    if temper == "even":
        return [1, 0x81]
    good, _, most = TEMPERS[temper]
    if rng.random() < .001:
        return [0x80 | rng.getrandbits(7)]                     # any command, also one that ends the race
    data = [rng.randrange(1, most + 1)] if most and rng.random() < .95 else []
    report = 0x80 | (rng.choice((1, 1, 2, 2, 3)) if rng.random() < good else rng.choice((4, 4, 5)))
    return data + [report]


def dictionary(rng, plain=False, valid=range(8)):
    """Both threads write rules, sometimes the same word in the same clock.  valid: the other slots are empty."""
    src = [f"sput baud, {rng.choice((0, 1, 1, 2, 7))}"]
    for slot in rng.sample(range(8), 8):
        words = [rng.choice((0, 300, rng.getrandbits(16))) * (slot in valid), rng.getrandbits(16), rng.getrandbits(16), rng.getrandbits(16)]
        words[2] = words[2] & ~0x300 | (0 if plain else rng.choice((0, 0, 1, 2, 3))) << 8
        words[3] = words[3] & ~0x1000 if plain else words[3] | rng.choice((0, 0x1000))
        src += [f"sput race, RACE_SLOT | {slot} << 8"] + [f"sput {n}, {w}" for n, w in rng.sample(list(zip(("rule_d", "rule_n", "rule_line", "rule_frame"), words)), 4)]
    return "\n".join(src + ["halt"])


class Watch:
    """Counts what happens in the race of the model."""

    def __init__(self, race):
        self.race, self.seen = race, Counter()
        self.decide, self.step = race._decide, race.step
        race._decide, race.step = self._decide, self._step

    def _decide(self, cmd, pushes, edge):
        r, seen = self.race, self.seen
        works, win, out, trip = got = self.decide(cmd, pushes, edge)
        for t, n in enumerate(r.lane):
            bad = bool(cmd[t] & r.BAD)
            seen[f"lane {t} wins{' while the other one leads' if r.locked else ''}"] += win[t]
            seen[f"lane {t} loses the lead: {'bad words' if bad else 'the other one is better' if win[1 - t] else 'silence'}"] += trip[t]
            seen[f"lane {t} out: {'bad words' if bad else 'silence'}"] += out[t]
            seen["too silent to win"] += not r.locked and n.idle >= 63 and n.score >= 8 and n.score >= r.lane[1 - t].score + 4
            seen[f"both good, lane {t} wins with 15"] += win[t] and r.lane[1 - t].score >= 12
            other = r.lane[1 - t]
            seen[f"lane {t} says after 64 edges that lost bytes were good"] += r.leads[t] and n.cut and not n.new and n.idle >= 64 and cmd[t] & 7 in (1, 2, 3)
            seen[f"lane {t}: a bad word instead of the win"] += bad and not r.leads[t] and n.score >= 8 and n.score >= other.score + 4
            seen["lane 1 wins with 15 against 15, by its proof"] += t == 1 and win[t] and n.score == other.score == 15
            held = len(n.valid) + len(n.new)
            if works[t]:
                seen[f"strip {r._strip(t, cmd[t])}"] += 1
                seen["merged"] += n.want
                seen["CRC not stripped, bytes are missing"] += n.cut and bool(cmd[t] & r.PROOF)
            if pushes[t] is not None and not n.drain:
                seen["a byte is lost during a frame"] += r.keeps[t] and held == 16
                seen["the oldest byte is dropped" + ("" if n.valid else ", nothing was confirmed") + (" by a leader" if r.leads[t] else "")] += not r.keeps[t] and held >= 14
        seen["both lose or have lost"] += all(n.drain for n in r.lane)
        seen["waits for the frame of the other lane"] += any(win) and any(n.drain for n in r.lane)
        return got

    def _step(self, run, edge, commands, pushes, baud, learner):
        r, on, sending = self.race, self.race.on, self.race.frame is not None
        asked = r.learning and learner.done
        for t, n in enumerate(r.lane):
            self.seen[f"a verdict while lane {t} waits"] += asked and n.drain
        kill, arm, learned = self.step(run, edge, commands, pushes, baud, learner)
        self.seen["on"] += r.on and not on
        self.seen["off" + (" during a frame" if sending else "") + ("" if all(run) else ", a thread was stopped")] += on and not r.on
        self.seen["learner armed"] += arm
        self.seen["a verdict is refused"] += asked and r.on and not r.learning and not r.locked and not learned
        self.seen["learned: " + ("clocked" if learner.mode == 1 else "not clocked") + (", second try" if not r.flip else "")] += learned
        return kill, arm, learned


@cocotb.test()
async def test_race_soak(dut):
    """Both threads say anything about anything: every way through the race, and frames that begin and end at any time."""
    rng = random.Random(f"race-{SHARD}")
    seen = Counter()
    want = [f"lane {t} {what}" for t in range(2) for what in ("wins", "wins while the other one leads", "loses the lead: bad words", "loses the lead: the other one is better",
                                                             "loses the lead: silence", "out: bad words", "out: silence")]
    want += [f"strip {i}" for i in range(3)] + ["too silent to win", "both good, lane 0 wins with 15", "merged", "CRC not stripped, bytes are missing", "a byte is lost during a frame", "the oldest byte is dropped", "the oldest byte is dropped by a leader",
             "the oldest byte is dropped, nothing was confirmed", "waits for the frame of the other lane", "off during a frame", "off", "learner armed", "learned: clocked", "learned: not clocked",
             "learned: not clocked, second try", "learned: clocked, second try"]
    ls = await begin(dut)
    watch = Watch(ls.emu.race)
    while ls.compared < CLOCKS or (ls.compared < 10 * CLOCKS and not all(watch.seen[k] for k in want)):
        goal = rng.choice([k for k in want if not watch.seen[k]] or want)      # what this round shall bring
        lost = "learn" in goal                                   # nothing fits, so the learner is asked
        mute = int(goal[5]) if "silence" in goal else None       # this lane falls silent in the middle
        both = goal.startswith("both")                           # no lane is ever better than the other one
        await ls.clock(run=0)
        for t in range(2):
            await ls.load(t, asm.assemble(dictionary(rng, both)).words[0])
        await ls.clock(run=rng.choice((1, 3)))
        while not all(ls.emu.th[t].halted for t in range(2) if ls.emu.run[t]):
            await ls.clock()
        await ls.clock(run=0)
        src = [puppet(rng, "RACE_ON | RACE_AUTO" if lost else rng.choice(("RACE_ON | RACE_AUTO", "RACE_ON", "0"))) for _ in range(2)]
        for t in range(2):
            await ls.load(t, asm.assemble(src[t]).words[0])
        await ls.clock(run=3)
        kinds = ("spi",) if ": clocked" in goal else ("uart", "rs485", "redundant")
        wave = Board(rng.choice(kinds) if lost else rng.choice(list(KINDS)), rng.uniform(4, 6), rng.random(), .3).waveform()
        a, queue, temper = rng.randrange(len(wave) // 3), [[], []], ["bad"] * 2 if lost else [rng.choice(("good", "hurry", "shaky"))] * 2
        if "out: silence" in goal:
            temper[mute] = "mute"
        for c, level in enumerate((wave[a:] + wave * 4)[:9000 if lost else 4000]):
            for t in range(2):
                if goal == "too silent to win":
                    if c == 1000:
                        mute = 1 - ls.emu.race.leader
                    temper[t] = "even" if c < 1000 else "mute" if t == mute else "even" if c < 2000 else "bad"
                elif "silence" in goal and c > 1000:
                    temper[t] = "mute" if t == mute else "bad"
                elif both:
                    temper[t] = "even"
                elif rng.random() < (.0005 if temper[t] == "mute" else .002):
                    temper[t] = "bad" if lost else rng.choice(list(TEMPERS))
                if len(queue[t]) < 4 and rng.random() < TEMPERS[temper[t]][1]:
                    queue[t] += say(rng, temper[t])
            t = rng.getrandbits(1)
            h = {"thr": t, "push": queue[t].pop(0)} if queue[t] and not ls.emu.tx[t].full else {}
            if rng.random() < .0002:
                h["run"] = rng.choice((0, 1, 2, 3))
            await ls.clock(ui=level | rng.getrandbits(4) << 4, **h)
            if ls.emu.run != [True, True]:
                break
        if rng.random() < .8:                                    # a program ends the race
            t = rng.getrandbits(1)
            while ls.emu.tx[t].full and ls.emu.run[t]:
                await ls.clock()
            await ls.clock(thr=t, push=0x90)
            for _ in range(200):
                await ls.clock()
    seen = watch.seen
    dut._log.info(f"{ls.compared} clocks compared, {dict(sorted(seen.items()))}")
    missing = [k for k in want if not seen[k]]
    assert not missing, f"not exercised: {missing}"


@cocotb.test()
async def test_race_corners(dut):
    """What the soak meets too rarely: reports in every clock and in the same clock from both lanes, lanes with one slot or none, commands that begin a race
    with only half of what the other thread says, and verdicts that are refused or have to wait."""
    rng = random.Random(f"corners-{SHARD}")
    ls = await begin(dut)
    watch = Watch(ls.emu.race)
    want = [f"lane {t}: a bad word instead of the win" for t in range(2)] + ["lane 1 wins with 15 against 15, by its proof", "both good, lane 0 wins with 15",
                                                                             *(f"a verdict while lane {t} waits" for t in range(2)), "a verdict is refused",
                                                                             *(f"lane {t} says after 64 edges that lost bytes were good" for t in range(2)), "learned: not clocked"]

    async def rules(valid, slots, plain=False, more=""):
        """Fills the dictionary, and says which slots the lanes have before the race."""
        await ls.clock(run=0)
        for t in range(2):
            await ls.load(t, asm.assemble(dictionary(rng, plain, valid)[:-4] + more + "halt" if t == 0 else "halt").words[0])
        await ls.clock(run=3)
        while not ls.emu.th[0].halted:
            await ls.clock()
        await ls.clock(run=0)
        return [f"sput race, RACE_SLOT | {s} << 8" for s in slots]

    def objects(what):
        """Data and reports, one instruction each."""
        lines = {"good": ("sput do, x", "sput race, RACE_GOOD"), "proof": ("sput do, x", "sput do, y", "sput race, RACE_PROOF"), "bad": ("sput race, RACE_BAD",), "nop": ("nop",)}
        return [line for w in what for line in lines[w]]

    single = [((2 * n + t,), True) for n in range(4) for t in range(2)]
    for k in range(40):
        valid, auto = single[k] if k < len(single) else (rng.sample(range(8), rng.randrange(1, 9)), rng.random() < .5)
        even = k >= 24                                           # nobody is better for long
        proof = even and k % 4 == 3                              # only lane 1 has rules with a CRC
        first = await rules(range(8) if proof else valid, (2 * rng.randrange(4), 2 * rng.randrange(4) + 1), even and k & 1,
                            "sput race, RACE_SLOT | 1 << 8\nsput rule_d, 300\nsput rule_frame, 0x1000\n" if proof else "")
        what = ["good"] * 28 if even else rng.choices(("good", "proof", "bad", "nop"), (12, 3, 1, 1), k=18)
        for t in range(2):
            mine = list(what)
            if not even:
                mine[8:9] = ["bad"] * rng.getrandbits(1)
                mine[rng.randrange(17)] = rng.choice(("bad", "nop"))
            if k in range(8, 12):                                # the word behind the one that is enough, 2 or 8, is bad
                mine = ["good"] * 2 + ["bad"] + ["good"] * 8 + ["bad"] if t == k & 1 else ["nop", "bad"] * 3
            on = "sput race, RACE_ON | RACE_AUTO" if auto and k < len(single) or even else f"sput race, {rng.choice(('RACE_ON', 'RACE_ON | RACE_AUTO', 'RACE_AUTO', '0'))}"
            src = first[t:t + 1] + ["nop"] * (0 if even else rng.randrange(2)) + [on] + ["nop"] * 2 + objects(mine)
            await ls.load(t, asm.assemble("\n".join(src[:62] + ["sput race, RACE_ON", "l: jmp 2"])).words[0])
        await ls.clock(run=3)
        for c in range(260):
            await ls.clock(ui=(c // 5 & 1) * rng.randrange(16))
    # The learner answers while the last frame of a lane is still on the line, or nobody can use the answer.  Last: a leader for whose bytes there is no space.
    for lane, kind in [(0, "uart"), (1, "uart"), (None, "usb"), (1, "usb"), (None, "uart"), (0, "no space"), (1, "no space")]:
        await rules((), (0, 1))
        await ls.load(0, asm.assemble("sput baud, 24\nhalt").words[0])
        await ls.clock(run=3)
        for _ in range(9):
            await ls.clock()
        await ls.clock(run=0)
        for t in range(2):
            await ls.load(t, asm.assemble(puppet(rng)).words[0])
        await ls.clock(run=3)
        if kind == "no space":
            say = {**{20 * i + j: b for i in range(8) for j, b in ((0, 1), (9, 0x81))}, **{1200 + 20 * i + j: b for i in range(12) for j, b in ((0, 1), (9, 0x81))}, 1500: 1, 1900: 0x81}
            for c in range(2100):
                await ls.clock(ui=(c > 1500 and c // 5 & 1) << lane, **({"thr": lane, "push": say[c]} if c in say else {}))
            assert ls.emu.race.leads[lane], "it has only lost some bytes"
            continue
        queue = [] if lane is None else [1, 0x81] * 13 + [0x84] * 2
        wave = Board(kind, 6 if kind == "usb" else 4.4, rng.random(), .3).waveform()
        for level in (wave * 3)[:7500]:
            h = {"thr": lane, "push": queue.pop(0)} if queue and not ls.emu.tx[lane].full else {}
            await ls.clock(ui=level | rng.getrandbits(4) << 4, **h)
    dut._log.info(f"{ls.compared} clocks compared, {dict(sorted(watch.seen.items()))}")
    missing = [k for k in want if not watch.seen[k]]
    assert not missing, f"not exercised: {missing}"


@cocotb.test()
async def test_a_reset_in_the_middle_of_a_race(dut):
    """A reset during a frame leaves nothing behind: the dictionary is empty, the line is at rest."""
    rng = random.Random(f"race-reset-{SHARD}")
    for _ in range(6):
        ls = await begin(dut, dictionary(rng), dictionary(rng))
        await ls.clock(run=3)
        for _ in range(60):
            await ls.clock()
        await ls.clock(run=0)
        for t in range(2):
            await ls.load(t, asm.assemble(puppet(rng)).words[0])
        await ls.clock(run=3)
        for c in range(rng.randrange(200, 900)):
            await ls.clock(ui=c // 3 & 1 | (c // 6 & 1) << 1, thr=c >> 2 & 1, push=0x83 if c & 8 else 2)
        assert ls.emu.race.on
        ls = await begin(dut)
        assert not int(dut.u_dict.mem.value) and not int(dut.uo_out.value)
        for _ in range(30):
            await ls.clock()
