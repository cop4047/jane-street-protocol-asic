"""The signal units on proto_core: rational time base, learner, CRC hunter, race, data objects and the bridge between the threads, all registers compared with model/emu_model.py in every clock.

What the units have to find out is known here from signals.py and from the definitions of the CRCs, not from the model.
"""
import copy
import os
import random
from collections import Counter
from itertools import permutations

import cocotb

from lockstep import Lockstep
import asm
import isa
from board import out_of_turn, uart_decode
from do_parser import Parser
from emu_model import CRCS, FRAME, HUNT, Emu, Learner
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
async def test_a_program_reads_the_whole_verdict(dut):
    """The answer as a host gets it, 8 bytes from examples/learn.s.  test_signals looks at the learner itself, so a wire between it and `sget` could be broken; the pairs are read by no other program."""
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "examples", "learn.s"), encoding="utf-8") as f:
        ls = await begin(dut, f.read())
    await ls.clock(run=1)
    told = set()
    for kind, (_, least) in KINDS.items():
        b = Board(kind, least * 1.5, SHARD, .3)
        await ls.clock(ui=b.rest, thr=0, push=1)
        for level in b.waveform():
            await ls.clock(ui=level, thr=0)
            if len(ls.emu.rx[0].q) == 8:
                break
        got = []
        while not ls.emu.rx[0].empty:
            await ls.clock(thr=0, pop=True)
            got.append(int(dut.h_pop_d.value))           # as it was before the edge that takes the byte
        assert len(got) == 8, (kind, got)
        result, roles, pairs, n, d = got[0] | got[1] << 8, got[2], got[3] | got[4] << 8, got[5], got[6] | got[7] << 8
        bad = b.problems(result, roles, pairs, n, d)
        assert not bad, (kind, bad)
        told |= {i for i, byte in enumerate(got) if byte}
    assert told == set(range(8)), f"these bytes were always 0: {set(range(8)) - told}"


@cocotb.test()
async def test_the_verdict_is_read_while_it_is_made(dut):
    """learn.s waits for the end of the measurement, and a register that is a clock late is right again by then.  Here the two threads look by turns, so in every clock one of them reads, all the time until the verdict is there."""
    rng, last = random.Random(f"while-{SHARD}"), Counter()
    for kind, (_, least) in KINDS.items():
        for name in ("learn", "roles", "pairs", "unit_n", "unit_d"):
            ls = await begin(dut, f"sput learn, 1\nnop\nl: sget x, {name}\njmp l", f"nop\nnop\nnop\nl: sget x, {name}\njmp l")
            b = Board(kind, least * 1.5, SHARD, .3)
            await ls.clock(ui=b.rest, run=3)
            read = []
            for level in b.waveform():
                await ls.clock(ui=level)
                read = (read + [tuple(th.x for th in ls.emu.th)])[-8:]
                if ls.emu.learner.done and len(set(read[-4:])) == 1:
                    break
            assert ls.emu.learner.done
            last[name] += read[0] != read[-1] or read[-1] != (0, 0)
        ls.ui = rng.getrandbits(4)
    dut._log.info(f"something else than 0 was read: {dict(last)}")
    assert len(last) == 5 and all(last.values())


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
async def test_a_busier_pin_at_the_same_time(dut):
    """Another pin has its 128 edges before the one that is measured, so the learner begins again with that one: in the very clock of a run that is too short, or of `LEARN_STOP`, and with a pin that is
    just busy enough or not.  Real signals do not meet in one clock like this, so leaving out one of these conditions went unnoticed."""
    rng, seen = random.Random(f"busier-{SHARD}"), Counter()
    ls = await begin(dut, LEARN)
    await ls.clock(run=1)
    u = dut.u_learner
    wires = {name: getattr(u, name) for name in ("full", "pe", "stop", "restart", "refind", "short")}
    want = [f"{what}, {ep}" for what in ("another pin is full", "and the run is too short", "and it has to stop") for ep in ("few", "32", "64", "96")] + ["a stop while it evaluates"]
    rounds = 0
    while rounds < 400 or (rounds < 4000 and not all(seen[k] for k in want)):
        rounds += 1
        await ls.clock(thr=0, push=1)
        while ls.emu.learner.state != Learner.FIND:
            await ls.clock()
        ln, level = ls.emu.learner, ls.ui & 15
        corner(rng, ln)
        ln.state, ln.cnt = Learner.MEAS, 0
        other = (ln.prim + rng.randrange(1, 4)) % 4
        ep = rng.choice((1, 15, 31, 33, 50, 62, 65, 80, 94, 97, 100, 126))           # one edge more in the clock that counts does not make another class of it
        for i in range(4):
            ln.m[i][i] = min(ln.m[i][i], 100)
        ln.m[ln.prim][ln.prim], ln.m[other][other] = ep, 127
        edges = [ln.m[i][i] for i in range(4)]                        # only what can occur together, as in corner()
        ln.m = [[min(n, edges[j]) for j, n in enumerate(row)] for row in ln.m]
        ln.q = [min(n, edges[b]) for n, (_, b) in zip(ln.q, ln.PAIRS)]
        ln.w0, ln.w1, ln.hm, ln.hg = min(ln.w0, ep // 2), min(ln.w1, ep // 2), 0, 0
        ln.tmin, ln.n, ln.d, ln.rc = 200, 1, 200, rng.choice((20, 20, 250))
        deposit(u, ln)
        first = ln.prim
        begin_, late, stop = rng.randrange(2, 5), rng.choice((0, 1, 1, 1, 2)), rng.choice((None, None, *range(20)))      # the last ones come while it evaluates, and have no effect
        for c in range(24):
            level ^= (c == begin_) << other | (c == begin_ + late) << first
            was, edges = ls.emu.learner.state, ls.emu.learner.m[first][first]            # the wires are those of the clock that ends now
            await ls.clock(ui=level, **({"thr": 0, "push": 2} if c == stop else {}))
            now = {name: int(w.value) for name, w in wires.items()}
            seen["a stop while it evaluates"] += now["stop"] and was == Learner.EVAL
            if now["full"] and was == Learner.MEAS:
                group = "few" if edges < 32 else "32" if edges < 64 else "64" if edges < 96 else "96"
                seen[f"another pin is full, {group}"] += 1
                seen[f"and the run is too short, {group}"] += now["short"]
                seen[f"and it has to stop, {group}"] += now["stop"]
        if ls.emu.learner.state != Learner.IDLE:
            await ls.clock(thr=0, push=2)
        while ls.emu.learner.state != Learner.IDLE:
            await ls.clock()
    dut._log.info(f"{ls.compared} clocks compared, {dict(sorted(seen.items()))}")
    missing = [k for k in want if not seen[k]]
    assert not missing, f"not exercised: {missing}"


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
    # the race asks the learner only without a bridge; the program can stop it in every kind of race
    for kind in ("RACE_ON", "RACE_ON | RACE_BRIDGE"):
        ls = await begin(dut, f"sput race, {kind}\n nop\n sput learn, 1\n nop\n nop\n sput learn, 2\nl: jmp l", "l: jmp l")
        await ls.clock(run=3)
        seen = set()
        for _ in range(12):
            await ls.clock()
            seen.add(ls.emu.learner.state)
        assert ls.emu.race.on and bool(ls.emu.race.solo) == ("BRIDGE" in kind)
        assert Learner.FIND in seen and ls.emu.learner.done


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
    reads = ("race", "r_cfg", "r_poly", "r_init", "r_left", "r_len", "r_shift", "r_n", "rule_d", "rule_n", "rule_line", "rule_frame", "bridge", "t_cfg", "t_shift", "t_crc")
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

    def _step(self, run, edge, commands, pushes, baud, learner, *bridge):
        r, on, sending = self.race, self.race.on, self.race.frame is not None
        asked = r.learning and learner.done
        for t, n in enumerate(r.lane):
            self.seen[f"a verdict while lane {t} waits"] += asked and n.drain
        kill, arm, learned = self.step(run, edge, commands, pushes, baud, learner, *bridge)
        self.seen["on"] += r.on and not on
        self.seen["off" + (" during a frame" if sending else "") + ("" if all(run) else ", a thread was stopped")] += on and not r.on
        self.seen["learner armed"] += arm
        self.seen["refused: a clock without a frame"] += asked and not learned and learner.ok and learner.mode == 1 and learner.code == 0 and FRAME not in learner.role
        self.seen["learned: a pair"] += learned and learner.mode in (2, 3)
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
                                                                             *(f"lane {t} says after 64 edges that lost bytes were good" for t in range(2)), "learned: not clocked",
                                                                             "learned: a pair", "refused: a clock without a frame"]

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
    for lane, kind in [(0, "uart"), (1, "uart"), (None, "usb"), (1, "usb"), (None, "uart"), (0, "no space"), (1, "no space"), (None, "i2c"), (None, "rs485")]:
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
        wave = Board(kind, {"usb": 6, "i2c": 8}.get(kind, 4.4), rng.random(), .3).waveform()
        for level in (wave * 3)[:7500]:
            h = {"thr": lane, "push": queue.pop(0)} if queue and not ls.emu.tx[lane].full else {}
            await ls.clock(ui=level | rng.getrandbits(4) << 4, **h)
    dut._log.info(f"{ls.compared} clocks compared, {dict(sorted(watch.seen.items()))}")
    missing = [k for k in want if not watch.seen[k]]
    assert not missing, f"not exercised: {missing}"


# ------------------------------------------------------------------ the bridge between the threads
@cocotb.test()
async def test_what_counts_as_a_command(dut):
    """Both threads give a command in the same clock, and only one of them begins the race: what the other one has on its operand, for another signal or without `RACE_ON`, must not choose the bridge or the
    learner.  A thread 1 that only sends reports nothing, from the first clock on.  And a command that is no report says nothing about the bytes that wait for one."""
    rng = random.Random(f"commands-{SHARD}")
    ls = await begin(dut)
    other = ["sput rule_n, 0x88", "sput rule_n, 0xC8", "sput race, 0x80", "sput race, 0x40", "sput race, 0xC0", "nop", "sput race, 0x88", "sput race, 0x48"]
    starts = [(t, on, line) for t in range(2) for on in (0x08, 0x48, 0x88) for line in other]
    for t, on, line in rng.sample(starts, len(starts)):
        await ls.clock(run=0)
        for i, src in enumerate((dictionary(rng), "halt")):
            await ls.load(i, asm.assemble(src).words[0])
        await ls.clock(run=3)
        while not ls.emu.th[0].halted:
            await ls.clock()
        await ls.clock(run=0)
        for i in range(2):
            src = ["nop", f"sput race, {on}" if i == t else line, rng.choice(("nop", "sput race, RACE_BAD", "sput race, RACE_GOOD", "sput do, x"))]      # also a report in the first clock of the race
            for _ in range(12):                    # some bytes, a command that is no report, then any
                src += ["sput do, x"] * rng.randrange(3) + [f"sput race, {rng.choice((0, 0x08, 0x20 | rng.randrange(8) << 8, 0x40, 0x80))}"]
                src += rng.choice(([], [f"sput race, {rng.choice((1, 1, 2, 4))}"], ["nop"]))
            await ls.load(i, asm.assemble("\n".join([*src, "l: jmp l"])).words[0])
        await ls.clock(run=3)
        on_ = False
        for _ in range(70):
            await ls.clock(ui=rng.getrandbits(1))
            if ls.emu.race.on and not on_:
                on_ = True
                both = line in other[-2:]
                assert ls.emu.race.solo == int(on == 0x88 or both and line.endswith("0x88")), (t, on, line)
                assert ls.emu.race.auto == int(not ls.emu.race.solo and (on == 0x48 or both and line.endswith("0x48"))), (t, on, line)
        assert on_
    dut._log.info(f"{ls.compared} clocks compared")


@cocotb.test()
async def test_every_role_has_its_own_edges(dut):
    """A rule can name a second data pin, and no receiver in examples/ waits for an edge there, or on the frame signal.  Here both threads wait for an edge on each of the four roles in turn, while one pin
    at a time changes: whoever sees the edge of another role goes on too early."""
    rng = random.Random(f"roles-{SHARD}")
    ls = await begin(dut)
    passed = Counter()
    for roles in rng.sample(list(permutations((1, 2, 2, 3))), 24)[:12]:       # clock, data, data, frame
        line = sum(role << 2 * pin for pin, role in enumerate(roles))
        fill = [f"sput race, RACE_SLOT | {slot} << 8\nsput rule_d, 300\nsput rule_n, 1\nsput rule_line, {line}\nsput rule_frame, {rng.getrandbits(2) << 14}" for slot in range(8)]
        await ls.clock(run=0)
        for t, src in enumerate(("\n".join(fill + ["halt"]), "halt")):
            await ls.load(t, asm.assemble(src).words[0])
        await ls.clock(run=3)
        while not ls.emu.th[0].halted:
            await ls.clock()
        await ls.clock(run=0)
        for t in range(2):
            order = rng.sample(range(4), 4)
            await ls.load(t, asm.assemble("\n".join(["sput race, RACE_ON", "l: nop"] + [f"wait edge ui{p}" for p in order] + ["jmp l"])).words[0])
        await ls.clock(run=3)
        for c in range(400):
            await ls.clock(ui=ls.ui ^ (1 << rng.randrange(4) if c % 6 == 0 else 0))
            for t in range(2):
                passed[t] += ls.emu.race.on and ls.emu.th[t].pc == 1
    dut._log.info(f"{ls.compared} clocks compared, {dict(passed)}")
    assert min(passed[t] for t in range(2)) > 12, passed


def had_an_object(race, t):
    """Points come from good objects only, so a lane that has none of them has no points either.  A test that gives it some asks about a chip that cannot be."""
    return bool(race.lane[t].want or race.leads[t])


@cocotb.test()
async def test_the_last_edge_of_a_silent_lane(dut):
    """A word or a report in the very clock of the edge that ends the patience with a lane saves it, and a lane that has been silent for 63 edges does not win.  Registers get values next to the limits."""
    rng, seen = random.Random(f"last-edge-{SHARD}"), Counter()
    ls = await begin(dut, "sput baud, 1\nsput race, RACE_SLOT\nsput rule_d, 300\nsput race, RACE_SLOT | 1 << 8\nsput rule_d, 300\n"
                          "sput race, RACE_SLOT | 2 << 8\nsput rule_d, 300\nsput rule_line, 0x100\nsput race, RACE_SLOT | 3 << 8\nsput rule_d, 300\nsput rule_line, 0x100\nhalt", "halt")
    await ls.clock(run=3)
    while not ls.emu.th[0].halted:
        await ls.clock()
    r, u = ls.emu.race, dut.u_race
    plain = r._decide

    def decide(cmd, pushes, edge):
        leads, was, got = r.leads, [(n.idle, n.score) for n in r.lane], plain(cmd, pushes, edge)
        works, win, out, trip = got
        for t, n in enumerate(r.lane):
            other = was[1 - t]
            last = r.PATIENCE[(leads[t] or r.rules.mode(n.slot) == 1) and not r.full[t]] - 1
            if edge and n.idle == last:
                what = "a good report" if works[t] else "a bad report" if cmd[t] & r.BAD else "a word" if r.alive[t] else "nothing"
                seen[f"lane {t}, {last}{' as the leader' if leads[t] else ''}: {what}"] += 1
            seen[f"lane {t} is ahead, and silent for 63"] += not leads[t] and n.idle == 63 and n.score >= 8 and n.score >= other[1] + 4 and not cmd[t] & r.BAD
        return got

    def last_step(run, edge, commands, *more):
        if r.on and edge and all(run) and any((c or 0) & r.OFF for c in commands):            # nothing is decided in this clock any more
            for t, n in enumerate(r.lane):
                seen[f"the race ends in the clock that would end lane {t}"] += commands[t] is None and len(n.new) < r.KEEP and not n.cut and n.idle == r.PATIENCE[r.leads[t] or r.rules.mode(n.slot) == 1] - 1
        return step(run, edge, commands, *more)
    step, r._decide, r.step = r.step, decide, last_step
    want = [f"lane {t}, {last}: {what}" for t in range(2) for last in ("63", "255", "63 as the leader") for what in ("a good report", "a word", "nothing")] + [f"lane {t} is ahead, and silent for 63" for t in range(2)]
    want += [f"the race ends in the clock that would end lane {t}" for t in range(2)]
    rounds = 0
    while rounds < 300 or (rounds < 3000 and not all(seen[k] for k in want)):
        if rounds % 20 == 0 or not r.on:           # another race
            await ls.clock(run=0)
            for t in range(2):
                await ls.load(t, asm.assemble(f"sput race, RACE_ON\nsput do, x\nsput race, RACE_GOOD\nl: wait rise ui{4 + t}\nsput do, x\nwait fall ui{4 + t}\nsput race, {rng.choice((1, 1, 1, 4, 0x10, 0x10))}\njmp l").words[0])
            await ls.clock(run=3)
            for _ in range(8):
                await ls.clock()
        rounds += 1
        who = rng.randrange(1, 4) << 4
        for now in (who, 0):                       # a word, then the report about it
            level, edge = ls.ui & 15, rng.randrange(1, 6)
            for t, n in enumerate(r.lane):
                if r.on and not n.drain:
                    strict = r.leads[t] or r.rules.mode(n.slot) == 1       # these never get beyond 63 without a full buffer
                    n.idle, n.score = rng.choice((62, 63, 63) if strict else (62, 63, 63, 254, 255, 255)), rng.choice((0, 3, 4, 7, 8, 11, 12, 15)) * had_an_object(r, t)
            u.idle.value = sum(n.idle << 8 * t for t, n in enumerate(r.lane))
            u.score.value = sum(n.score << 4 * t for t, n in enumerate(r.lane))
            for c in range(9):
                await ls.clock(ui=level ^ (c >= edge) | (now if c else who ^ now))
    dut._log.info(f"{ls.compared} clocks compared, {dict(sorted(seen.items()))}")
    missing = [k for k in want if not seen[k]]
    assert not missing, f"not exercised: {missing}"


@cocotb.test()
async def test_the_learner_at_the_wrong_moment(dut):
    """The race ends, or a lane wins, in the very clock in which the learner would be asked or its verdict would become slot 7.  The registers of the race get values at random, the learner those of a verdict."""
    rng, seen = random.Random(f"wrong-moment-{SHARD}"), Counter()
    ls = await begin(dut, LEARN)
    await ls.clock(run=1)
    b = Board("uart", 20, SHARD, .3)
    await ls.clock(ui=b.rest, thr=0, push=1)
    for level in b.waveform():
        await ls.clock(ui=level)
        if ls.emu.learner.done:
            break
    verdict = copy.deepcopy(vars(ls.emu.learner))
    assert verdict["done"] and verdict["ok"] and verdict["code"] == 0 and verdict["mode"] != 1
    r, u, v = ls.emu.race, dut.u_race, dut.u_learner

    def put(auto):
        """A moment of a race.  It may be one that a race leaves at once; RTL and model have to agree about it, too."""
        ln = ls.emu.learner
        vars(ln).update(copy.deepcopy(verdict))
        if rng.random() < .5:                      # another verdict: not credible, with a line code, or about a clocked link with a frame signal or without
            ln.ok, ln.code, ln.mode, ln.role = rng.getrandbits(1), rng.choice((0, 0, 1, 2)), rng.choice((0, 1, 1, 1, 2, 3)), [rng.randrange(3) for _ in range(4)]
            if rng.random() < .7:
                ln.role[rng.randrange(4)] = 3
        deposit(v, ln)
        for name in ("done", "mask", "f", "e1", "k", "mode", "partner", "code", "ok"):
            getattr(v, name).value = int(getattr(ln, name))
        v.u_unit.tick.value = ln.tick
        v.roles.value, v.pdiff.value, v.psame.value = (sum(int(n) << w * i for i, n in enumerate(x)) for x, w in ((ln.role, 2), (ln.diff, 1), (ln.same, 1)))
        for t, n in enumerate(r.lane):
            n.idle, n.score, n.miss = rng.choice((0, 62, 63, 255)), rng.choice((0, 0, 4, 8, 12, 15)) * had_an_object(r, t), rng.randrange(4)
            if r.rules.mode(n.slot) == 1:
                n.idle = min(n.idle, 63)
        r.learning = int(auto and rng.random() < .5)
        r.tried = [rng.random() < .7 for _ in range(2)]
        r.begun, r.first = [rng.random() < .8 for _ in range(2)], [rng.randrange(4) if rng.random() < .3 else n.slot >> 1 for n in r.lane]
        for name, width in (("idle", 8), ("score", 4), ("miss", 2)):
            getattr(u, name).value = sum(getattr(n, name) << width * t for t, n in enumerate(r.lane))
        u.learning.value, u.done.value, u.begun.value = r.learning, sum(x << t for t, x in enumerate(r.tried)), sum(x << t for t, x in enumerate(r.begun))
        u.first.value = sum(x << 2 * t for t, x in enumerate(r.first))

    def step(run, edge, commands, pushes, baud, learner, *more):
        on, off = r.on and not r.locked, any((c or 0) & r.OFF for c in commands) or not all(run)
        empty = [not any(r.rules.valid(2 * n + t) for n in range(4)) for t in range(2)]
        asks = on and r.auto and not r.learning and all(a or b for a, b in zip(r.tried, empty))
        usable = learner.ok and learner.code == 0 and (learner.mode != 1 or 3 in learner.role)
        has = on and r.learning and learner.done and usable
        if on and not off and r.learning and learner.done and not any(n.drain for n in r.lane):
            seen["a verdict that is not credible"] += not learner.ok and learner.code == 0 and learner.mode != 1
            seen["a verdict with a line code"] += bool(learner.ok and learner.code)
            for i in range(4):
                seen[f"a clocked verdict, the frame signal is ui{i}"] += bool(usable and learner.mode == 1 and learner.role[i] == 3)
            seen["a clocked verdict without a frame signal"] += bool(learner.ok and not learner.code and not usable)
        seen["off instead of a question"] += bool(asks and off)
        seen["off instead of the verdict"] += bool(has and off)
        got = plain(run, edge, commands, pushes, baud, learner, *more)
        won = on and not off and r.locked
        seen["a win instead of a question"] += bool(asks and won)
        seen["a win instead of the verdict"] += bool(has and won)
        seen["a question"] += bool(got[1])
        seen["a verdict"] += bool(got[2])
        return got
    plain, r.step = r.step, step
    want = ["off instead of a question", "off instead of the verdict", "a win instead of a question", "a win instead of the verdict", "a question", "a verdict", "a verdict that is not credible", "a verdict with a line code",
            "a clocked verdict without a frame signal", *(f"a clocked verdict, the frame signal is ui{i}" for i in range(4))]
    rounds = 0
    while rounds < 800 or (rounds < 4000 and not all(seen[k] >= 10 for k in want)):
        if rounds % 40 == 0:
            await ls.clock(run=0)
            for t, src in enumerate((dictionary(rng, valid=rng.sample(range(8), rng.randrange(9))), "halt")):
                await ls.load(t, asm.assemble(src).words[0])
            await ls.clock(run=3)
            while not ls.emu.th[0].halted:
                await ls.clock()
            await ls.clock(run=0)
            auto = rounds % 160 != 120
            for t in range(2):
                await ls.load(t, asm.assemble(f"sput race, RACE_ON{' | RACE_AUTO' * auto}\nsput do, x\nsput race, RACE_GOOD\nwait rise ui{4 + t}\nsput race, RACE_OFF\nl: jmp l").words[0])
        rounds += 1
        await ls.clock(run=0, ui=0)
        for _ in range(3):
            await ls.clock()
        await ls.clock(run=3)
        for _ in range(6):
            await ls.clock()
        when, edge, who = rng.randrange(2, 7), rng.randrange(6), rng.choice((0, 16, 32, 48))
        for c in range(9):
            if c == when and r.on and not r.locked and not any(n.drain for n in r.lane):
                put(auto)
            await ls.clock(ui=(c >= edge) | who)
    dut._log.info(f"{ls.compared} clocks compared, {dict(sorted(seen.items()))}")
    missing = [k for k in want if not seen[k]]
    assert not missing, f"not exercised: {missing}"


@cocotb.test()
async def test_bridge_between_two_programs(dut):
    """Outside of a race: what thread 0 puts in comes out of thread 1 in the same order, with its marks, and every hole is announced by the word behind it."""
    rng = random.Random(f"bridge-{SHARD}")
    writer = """
l:      pull x
        pull y
        bbc y, 7, one                   ; so many words, one in each clock
        and y, y, 0x7F
again:  sput bridge, x
        add x, x, 0x101
        djnz y, again
        sget z, bridge
        push.nb z
        jmp l
one:    shl y, y, 8
        or x, x, y
        sput bridge, x
        jmp l"""
    reader = """
l:      sget x, bridge
        bbc x, 15, l
        push x
        push x.h
        jmp l"""
    ls = await begin(dut, writer, reader)
    seen = Counter()
    for _ in range(4):
        await ls.clock(run=0)
        while any(q.q for q in (*ls.emu.tx, *ls.emu.rx)):                       # nothing is left of the round before
            for t in range(2):
                await ls.clock(thr=t, pop=True)
            if ls.emu.tx[0].q:
                await ls.clock(run=1)
                await ls.clock(run=0)
        await ls.clock(run=3)
        sent, got, queue, half = [], [], [], None
        for c in range(4000):
            if not queue and c < 3000:
                b, many = rng.getrandbits(8), rng.random() < .15
                n = rng.randrange(1, 40) if many else rng.getrandbits(1)
                queue = [b, n | 0x80 * many]
                sent += [((b + i) & 0xFF, (b + 0x101 * i) >> 8 & 1) for i in range(n)] if many else [(b, n)]
            h = {"thr": 1}
            if c % 3 == 0 and queue and not ls.emu.tx[0].full:
                h = {"thr": 0, "push": queue.pop(0)}
            elif c % 3 == 1:
                h = {"thr": 0, "pop": True}
            elif not ls.emu.rx[1].empty and (c // 500 % 2 or c > 3000 or rng.random() < .1):
                v = ls.emu.rx[1].q[0]
                h["pop"] = True
                if half is None:
                    half = v
                else:
                    assert v & 0xBE == 0x80, v
                    got.append((half, v & 1, v >> 6 & 1))
                    half = None
            await ls.clock(**h)
        at = {0}                                                 # how many of the words sent can have been before this one: a word can occur twice
        for b, last, hole in got:
            seen["words"] += 1
            seen["holes"] += hole
            at = {i + 1 for i in (range(min(at) + 1, len(sent)) if hole else at) if i < len(sent) and sent[i] == (b, last)}
            assert at, f"{(b, last)} is not what comes next"
        assert len(sent) in at or len(sent) - min(at) < 40, "words are missing at the end"
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert seen["words"] > 600 and seen["holes"] > 5


class WatchBridge:
    """Counts what happens in the bridge of the model."""

    def __init__(self, race):
        self.race, self.seen, self.step = race, Counter(), race.bridge.step
        race.bridge.step = self._step

    def _step(self, take, write=None, race=None):
        b, r, seen = self.race.bridge, race, self.seen
        full, before = b.level == 16, len(b.visible)
        if r and not r["over"]:
            whole = r["good"] and not b.cut and len(b.new) > r["crc"]
            who = "leader" if r["lead"] else "candidate"
            seen[f"a {who}: an object with {r['crc']} bytes of CRC"] += bool(whole)
            seen[f"a {who}: no room"] += r["push"] is not None and full and not b.cut
            seen[f"a {who}: a good object of which a byte was lost"] += bool(r["good"] and b.cut)
            seen[f"a {who}: nothing but its CRC"] += bool(r["good"] and not b.cut and 0 < len(b.new) <= r["crc"])
            seen["a leader: a bad word behind good ones"] += bool(r["bad"] and r["lead"] and b.new and b.visible)
            seen["a candidate: a bad word behind good ones"] += bool(r["bad"] and not r["lead"] and b.new and b.good)
            seen["a win with words that wait"] += bool(r["win"] and b.good)
            seen["the lead is lost with words that wait"] += bool(r["trip"] and b.new and b.visible)
            seen["byte in and byte out"] += bool(r["push"] is not None and take and b.visible)
        seen["other rules while words wait"] += bool(r and r["over"] and self.race.on and b.good and b.visible)
        seen["a hole is announced"] += bool(take and b.visible and b.visible[0][2])
        self.step(take, write, race)
        seen["taken"] += len(b.visible) < before


@cocotb.test()
async def test_bridge_soak(dut):
    """Races with a bridge.  Thread 0 says anything about anything, thread 1 takes words fast or slowly, changes its slot and its pins, and what it says
    about words of its own must not matter."""
    rng = random.Random(f"bridge-soak-{SHARD}")
    want = [f"a {w}: an object with {n} bytes of CRC" for w in ("leader", "candidate") for n in range(3)] + [f"a {w}: {x}" for w in ("leader", "candidate") for x in (
        "no room", "a good object of which a byte was lost", "nothing but its CRC", "a bad word behind good ones")]
    want += ["a win with words that wait", "the lead is lost with words that wait", "byte in and byte out", "other rules while words wait", "a hole is announced", "taken"]
    ls = await begin(dut)
    seen, roles, slots = Counter(), Counter(), Counter()
    while ls.compared < CLOCKS or (ls.compared < 10 * CLOCKS and not all(seen[k] for k in want)):
        await ls.clock(run=0)
        await ls.load(0, asm.assemble(dictionary(rng)).words[0])
        await ls.clock(run=1)
        while not ls.emu.th[0].halted:
            await ls.clock()
        await ls.clock(run=0)
        first = rng.choice(("RACE_ON | RACE_BRIDGE", "RACE_ON | RACE_BRIDGE", "RACE_ON | RACE_BRIDGE | RACE_AUTO", "RACE_ON"))
        slow = rng.random() < .5
        await ls.load(0, asm.assemble(puppet(rng, first)).words[0])
        await ls.load(1, asm.assemble(f"""
        sput race, {'RACE_ON | RACE_BRIDGE | ' if first == 'RACE_ON' else ''}RACE_SLOT | {rng.randrange(8)} << 8
next:   {'pull x' if slow else 'nop'}
        sget y, bridge
        {'btxe next' if not slow else 'nop'}
        {'pull x' if not slow else 'nop'}
        bbs x, 7, report
        shl z, x, 5                     ; bits 2:0 are a slot, bits 6:3 the pins
        shr z, z, 8
        or z, z, 0x0F00
        mov uo, z
        shl x, x, 8
        or x, x, RACE_SLOT
        bbs y, 0, next
        sput race, x
        jmp next
report: sput do, y
        sput race, x
        jmp next""").words[0])
        watch = WatchBridge(ls.emu.race)
        await ls.clock(run=3)
        queue, temper = [[], []], rng.choice(("good", "good", "hurry", "long", "even"))
        chance, plan, step = rng.choice((.02, .1, .5)), rng.random() < .5 or not seen["other rules while words wait"], 0
        for c in range(3000):
            race, b = ls.emu.race, ls.emu.race.bridge
            if plan and race.solo:                               # nobody takes what the first rules have brought, and the next ones fall silent behind a good word
                step += (race.leads[0], not race.leads[0] and not race.lane[0].drain, bool(b.good), False)[step]
                temper, chance = ("even", "bad", "even", "mute")[step], 0
                queue[0] = [] if step == 3 else queue[0]
            elif rng.random() < .003:
                temper = rng.choice(list(TEMPERS) + ["good"] * 4)
            if len(queue[0]) < 4 and rng.random() < TEMPERS[temper][1]:
                queue[0] += say(rng, temper)
            if len(queue[1]) < 2 and rng.random() < chance:
                queue[1] += [0x80 | rng.randrange(8) if rng.random() < .2 else rng.getrandbits(7)]
            t = rng.getrandbits(1)
            h = {"thr": t, "push": queue[t].pop(0)} if queue[t] and not ls.emu.tx[t].full else {}
            await ls.clock(ui=(c // (2 if plan else 7) & 1) * rng.randrange(16) | rng.getrandbits(4) << 4, **h)
            race = ls.emu.race
            if race.solo:
                assert not race.lane[1].score and not race.leads[1], "thread 1 is no candidate"
                slots[race.lane[1].slot] += 1
                for p, r in enumerate(race.rules.roles(race.lane[1].slot)):
                    roles[p, r, ls.emu.uo_out >> p & 1] += 1
        for k, n in watch.seen.items():
            seen[k] += n
        ls.emu.race.bridge.step = watch.step
        if rng.random() < .5:                                    # a program ends the race, and both go on without it
            await ls.clock(thr=rng.getrandbits(1), push=0x90)
            for _ in range(150):
                await ls.clock()
    dut._log.info(f"{ls.compared} clocks compared, {dict(sorted(seen.items()))}")
    missing = [k for k in want if not seen[k]] + [s for s in range(8) if not slots[s]] + [(p, r, v) for p in range(4) for r in range(4) for v in range(2) if (r or not v) and not roles[p, r, v]]
    assert not missing, f"not exercised: {missing}"
    assert not any(roles[p, 0, 1] for p in range(4)), "a pin without a role is 0"


@cocotb.test()
async def test_bridge_corners(dut):
    """What the soak meets by chance or not at all: a race that ends in the clock of a win, or while an object without room is on its way, and what is left in the
    bridge when a race without one begins."""
    rng = random.Random(f"bridge-corners-{SHARD}")
    ls = await begin(dut)
    race, seen = ls.emu.race, Counter()
    bridge, step = race.bridge, race.bridge.step

    def watch(take, write=None, race_=None):
        r, was = race_ or {}, (bridge.cut, bool(bridge.good), bridge.level)
        step(take, write, race_)
        seen["silence, with an object without room"] += bool(was[0] and (r.get("over") or r.get("trip")))
        seen["a win"] += bool(r.get("win") and was[1])
        seen["an object without room begins with the win"] += bool(r.get("win") and not was[0] and bridge.cut)
        seen["words from before a race without a bridge"] += bool(race.on and not race.solo and take and was[2])
        seen["thread 0 reads the level during a race"] += bool(race.on and race.solo and was[2] and ls.emu.th[0].x == was[2])
    bridge.step = watch

    async def play(a, b, clocks, busy=0):
        await ls.clock(run=0)
        for t, src in enumerate((a, b)):
            await ls.load(t, asm.assemble(src).words[0])
        await ls.clock(run=3)
        for c in range(clocks):
            await ls.clock(ui=(c // 3 & 1) * busy)

    async def rules():
        await play("\n".join(f"sput race, RACE_SLOT | {s} << 8\nsput rule_d, {300 + s}\nsput rule_n, 1\nsput rule_line, 0x8002\nsput rule_frame, 0" for s in range(8)) + "\nhalt", "halt", 45)
    await rules()
    read = "l: sget y, bridge\nadd z, z, y\njmp l"
    # an object of 17 bytes, and the end of the race, by either thread; then words outside of it
    for who in range(2):
        end = "sput race, RACE_OFF"
        await play(f"sput race, RACE_ON | RACE_BRIDGE\nmov x, 19\na: sput do, x\ndjnz x, a\nsget x, bridge\n{end if not who else 'nop'}\nmov x, 9\nw: djnz x, w\nsput bridge, 0x5A\nsput bridge, 0x15B\nsget x, bridge\nhalt",
                   f"mov x, 26\nw: djnz x, w\n{end if who else 'nop'}\nmov x, 24\nv: djnz x, v\n{read}", 140)
        seen["the race ends with an object without room"] += not race.on
        assert ls.emu.th[1].z == (0xC05A + 0x815B) & 0xFFFF, "both words have to arrive behind the race"
    # the same object, and then nothing but edges: the next rules begin with an empty bridge
    await play("sput race, RACE_ON | RACE_BRIDGE\nmov x, 19\na: sput do, x\ndjnz x, a\nb: jmp b", read, 2200, busy=15)
    # the race ends in every clock around that of a win, by either thread
    good = "sput race, RACE_ON | RACE_BRIDGE\nnop\n" + "sput do, 0x33\nsput race, RACE_GOOD\n" * 9
    for k in range(12):
        for who in range(2):
            off = ["nop"] * k + ["sput race, RACE_OFF"]
            mine = good.split("\n")
            if not who:                                          # a report cannot be in the clock of the end, but the win comes behind it
                mine = mine[:2 + 2 * 8] + off
            await play("\n".join(mine + ["sget x, bridge", "sput bridge, 1", "sget x, bridge", "h: jmp h"]),
                       "\n".join((["nop"] * 12 + off if who else ["nop"]) + ["mov x, 20", "w: djnz x, w", read]), 110)
    # the bridge is full when the rules win, and in that clock the next object begins: its first byte has no room, so the others must not cross, although there is room for them soon
    await play("sput race, RACE_ON | RACE_BRIDGE\n" + "sput do, 0x33\nsput do, 0x44\nsput race, RACE_GOOD\n" * 8 + "sput do, 0x55\n" + "nop\n" * 20 + "sput do, 0x66\nsput do, 0x77\nsput race, RACE_GOOD\nh: jmp h",
               "mov x, 0\nl: sget y, bridge\nbbc y, 15, l\nmov z, y\nadd x, x, 1\njmp l", 160)
    assert (ls.emu.th[1].x, ls.emu.th[1].z) == (16, 0x8144), "the eight objects of the winner, and nothing of the one without room"
    # thread 1 begins the race while thread 0 says nothing; and what it says about a bridge without beginning one does not matter
    for on, solo in (("RACE_ON | RACE_BRIDGE", 1), ("RACE_ON", 0), ("RACE_BRIDGE", 0)):
        await play("nop\n" * 6 + ("sput race, RACE_ON\n" if on == "RACE_BRIDGE" else "") + "halt", "nop\n" * 6 + f"sput race, {on}\nhalt", 12)
        assert (ls.emu.race.on, ls.emu.race.solo) == (1, solo), on
        seen["thread 1 begins"] += solo
    # words that were put in before a race without a bridge
    await play("sput bridge, 1\nsput bridge, 2\nsput bridge, 0x103\nsput race, RACE_ON\nh: sget x, bridge\njmp h", "mov x, 12\nw: djnz x, w\nsget x, bridge\nsget y, bridge\nsget z, bridge\nh: jmp h", 60)
    assert (ls.emu.th[1].x, ls.emu.th[1].y, ls.emu.th[1].z) == (0x8001, 0x8002, 0x8103)
    # what happens in a race without a bridge is not its business: the first word behind it has no mark that something is missing
    for report in ("sput do, 0x33\nsput race, RACE_BAD\n", "sput do, 0x33\nsput race, RACE_GOOD\n" * 9, ""):
        await play(f"sput race, RACE_ON\n{report}sput race, RACE_OFF\nnop\nsput bridge, 0x15A\nh: jmp h", "l: sget x, bridge\nbbc x, 15, l\nh: jmp h", 60)
        seen["a word behind a race without a bridge"] += ls.emu.th[1].x == 0x815A
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert seen["a word behind a race without a bridge"] == 3, "a mark, or no word at all"
    missing = [k for k in ("the race ends with an object without room", "silence, with an object without room", "a win", "an object without room begins with the win", "words from before a race without a bridge",
                           "thread 0 reads the level during a race", "thread 1 begins") if not seen[k]]
    assert not missing, f"not exercised: {missing}"


CLOCKED_RULES = "\n".join(f"sput race, RACE_SLOT | {s} << 8\nsput rule_d, 300\nsput rule_n, 1\nsput rule_line, 0x8102\nsput rule_frame, 0" for s in range(2))


def side_by_side(most, apart, fails):
    """Lane 1 leads until it has waited `fails` clocks.  Lane 0 has a byte every `apart` clocks, without end, in objects of `most` bytes."""
    good = "sput do, 0x11\nsput race, RACE_GOOD\n" * 4
    return (f"sput race, RACE_ON\n" + "nop\n" * 10 + f"{good}mov per, {apart}\nmov x, {most}\ntstart\nl: wait tick\nsput do, y\nadd y, y, 1\ndjnz x, l\nsput race, RACE_GOOD\nmov x, {most}\njmp l",
            f"sput race, RACE_ON\n{good}mov per, {fails}\ntstart\nwait tick\nsput race, RACE_BAD\nh: jmp h")


def told_too_late(line):
    """Whether a frame of slot 0 behind the first one of its lead says that bytes were lost; the line has one clock per bit."""
    frames = [f for f in Parser().feed(bytes(uart_decode(line[line.index(1):], 1)[0])) if f.slot == 0]
    assert len(frames) > 3 and frames[0].won and not any(f.won or f.lost_lead for f in frames[1:])
    return any(f.lost for f in frames[1:])


def on_the_model(programs, clocks):
    """uo6 in every clock of a race that begins with these programs, without the RTL."""
    e = Emu()
    e.load(0, asm.assemble(f"sput baud, 0\n{CLOCKED_RULES}\nhalt").words[0])
    e.start(0)
    while not e.th[0].halted:
        e.step()
    e.stop(0)
    e.step()
    for t in range(2):
        e.load(t, asm.assemble(programs[t]).words[0])
    for t in range(2):
        e.start(t)
    line = []
    for _ in range(clocks):
        e.step()
        line += [e.uo_out >> 6 & 1] if e.race.on else []
    return line


@cocotb.test()
async def test_how_close_bytes_may_come(dut):
    """The numbers of docs/FIRMWARE.md, "How fast `uo6` has to be", by programs: nothing is lost behind the first frame of a lead if bytes keep this distance, whenever the lead begins, and one bit less loses a byte.
    The moment that hurts is looked for on the model, and then the RTL goes there."""
    ls = await begin(dut)
    for most, apart, close in ((1, 26, 25), (8, 26, 25), (13, 103, None)):
        first = 16 * apart
        moments = range(first, first + most * apart, 1 if most == 1 else 7)
        hurts = [k for k in moments if close and told_too_late(on_the_model(side_by_side(most, close, k), k + 40 * close))][:1]
        assert hurts or not close, f"{most} bytes, {close} bits apart: nothing was lost"
        for distance, when in [(close, k) for k in hurts] + [(apart, k) for k in hurts + random.Random(f"close-{most}-{SHARD}").sample(moments, 3)]:
            await ls.clock(run=0)
            await ls.load(0, asm.assemble(f"sput baud, 0\n{CLOCKED_RULES}\nhalt").words[0])
            await ls.clock(run=1)
            while not ls.emu.th[0].halted:
                await ls.clock()
            await ls.clock(run=0)
            for t, src in enumerate(side_by_side(most, distance, when)):
                await ls.load(t, asm.assemble(src).words[0])
            await ls.clock(run=3)
            line = []
            for _ in range(when + max(40, 5 * most) * distance):
                await ls.clock()
                line += [ls.emu.uo_out >> 6 & 1] if ls.emu.race.on else []
            assert told_too_late(line) == (distance == close), (most, distance, when)
    dut._log.info(f"{ls.compared} clocks compared")


@cocotb.test()
async def test_thread_1_keeps_pace_with_thread_0(dut):
    """formal/pace_props.sv on the chip: objects without a pause between them, and a thread 1 that takes one word between any two bytes.  Up to 15 bytes nothing is missing; of 16 bytes something is, unless it takes a word just between two objects."""
    ls = await begin(dut)
    await ls.load(0, asm.assemble(f"{CLOCKED_RULES}\nhalt").words[0])
    await ls.clock(run=1)
    while not ls.emu.th[0].halted:
        await ls.clock()
    missing = {}
    for size in (1, 2, 14, 15, 16):
        for phase in range(8):
            await ls.clock(run=0)
            await ls.load(0, asm.assemble("sput race, RACE_ON | RACE_BRIDGE\nnop\n" + "sput do, 0x11\nsput race, RACE_GOOD\n" * 3 + f"mov per, 40\ntstart\nwait tick\nmov per, 8\nmov x, {size}\ntstart\n"
                                          f"l: wait tick\nsput do, 0x22\ndjnz x, l\nsput race, RACE_GOOD\nmov x, {size}\njmp l").words[0])
            await ls.load(1, asm.assemble("nop\n" * (phase + 1) + "mov per, 8\ntstart\nl: wait tick\nsget y, bridge\nor z, z, y\nbbc y, 8, l\nadd x, x, 1\njmp l").words[0])
            await ls.clock(run=3)
            for _ in range(150 + 8 * max(8, 5 * size)):
                await ls.clock()
            assert ls.emu.race.leads[0] and ls.emu.th[1].x >= 5, "the objects do not arrive"
            missing[size, phase] = ls.emu.th[1].z >> 14 & 1
    dut._log.info(f"{ls.compared} clocks compared, {missing}")
    assert not any(v for (size, _), v in missing.items() if size < 16)
    assert any(v for (size, _), v in missing.items() if size == 16), "an object of 16 bytes fills the bridge, and nothing was lost"


@cocotb.test()
async def test_how_far_thread_1_may_fall_behind(dut):
    """formal/lag_props.sv on the chip: objects without a pause between them, and a thread 1 that stands still for a while, as if it sent a header, and then takes one word for each byte.  A byte is lost only if the bytes of an
    object and the words that it owed when that byte came are more than 15 together, and both sides of this limit are visited."""
    ls = await begin(dut)
    await ls.load(0, asm.assemble(f"{CLOCKED_RULES}\nhalt").words[0])
    await ls.clock(run=1)
    while not ls.emu.th[0].halted:
        await ls.clock()
    edge = Counter()
    for size in (1, 5, 8, 13):
        for lag in (14 - size, 15 - size, 16 - size, 17 - size):
            await ls.clock(run=0)
            await ls.load(0, asm.assemble("sput race, RACE_ON | RACE_BRIDGE\nnop\n" + "sput do, 0x11\nsput race, RACE_GOOD\n" * 3 + f"mov per, 80\ntstart\nwait tick\nmov per, 8\nmov x, {size}\ntstart\n"
                                          f"l: wait tick\nsput do, 0x22\ndjnz x, l\nsput race, RACE_GOOD\nmov x, {size}\njmp l").words[0])
            await ls.load(1, asm.assemble(f"mov x, 3\na: sget y, bridge\nbbc y, 15, a\ndjnz x, a\nb: sget y, bridge\nbbc y, 15, b\nmov per, {8 * lag + 2}\ntstart\nwait tick\nmov per, 8\ntstart\n"
                                          "l: sget y, bridge\nwait tick | jmp l").words[0])
            await ls.clock(run=3)
            owes, worst, calm = 0, 0, False
            for _ in range(200 + 8 * (size + lag + 4 * size + 24)):
                b = ls.emu.race.bridge
                there, rp, wp, full = bool(b.visible), b.rp, b.wp, b.level == 16
                await ls.clock()
                b = ls.emu.race.bridge
                lost = bool(b.cut)
                came, gone = lost or b.wp != wp, b.rp != rp
                calm = ls.emu.race.leads[0] and (calm or not there)
                if not calm:
                    continue
                if came and there:
                    worst = max(worst, owes)
                assert not lost or (full and size + worst > 15), f"{size} bytes, {worst} words owed, and a byte had no room"
                if lost:
                    break
                owes = int(came) if not there else max(owes + came - gone, 0)
            edge[size + worst, lost] += 1
    dut._log.info(f"{ls.compared} clocks compared, {sorted(edge.items())}")
    assert edge[15, False] and any(total == 16 and lost for total, lost in edge), "the limit was not visited from both sides"


@cocotb.test()
async def test_thread_1_stands_still_for_once(dut):
    """formal/again_props.sv on the chip: objects without a pause, and a thread 1 that takes nothing until the bridge is full and bytes are lost.  Then it takes one word between any two bytes, which is only just enough, so the bridge stays as full as it is.
    The object that was on its way is lost, and no byte of a later one, for objects of up to 15 bytes."""
    ls, later, hurt = await begin(dut), Counter(), Counter()
    await ls.load(0, asm.assemble(f"{CLOCKED_RULES}\nhalt").words[0])
    await ls.clock(run=1)
    while not ls.emu.th[0].halted:
        await ls.clock()
    for size in (1, 8, 15, 16):
        for stall in random.Random(f"stall-{size}-{SHARD}").sample(range(18, 40), 6):
            await start_again(ls, ("sput race, RACE_ON | RACE_BRIDGE\nnop\n" + "sput do, 0x11\nsput race, RACE_GOOD\n" * 3 + f"mov per, 8\nmov x, {size}\ntstart\n"
                                   f"l: wait tick\nsput do, 0x22\ndjnz x, l\nsput race, RACE_GOOD\nmov x, {size}\njmp l",
                                   f"mov per, {8 * stall + stall % 8 + 1}\ntstart\nwait tick\nmov per, 8\ntstart\nmov x, 1\nl: sget y, bridge\nwait tick | jmp l"), 0)
            back, whole = None, False
            for at in range(8 * stall + 8 * (4 * size + 30)):
                cut = bool(ls.emu.race.bridge.cut)
                await ls.clock()
                b = ls.emu.race.bridge
                hurt[size] += back is None and bool(b.cut)
                back = at if back is None and ls.emu.th[1].x == 1 else back
                if back is None or at < back + 10:             # it has taken a word in front of the next byte
                    continue
                later[size] += bool(b.cut) and not cut
                whole |= not b.cut
            assert ls.emu.race.leads[0] and whole
    dut._log.info(f"{ls.compared} clocks compared, lost later: {dict(later)}")
    assert all(hurt[size] for size in (1, 8, 15, 16)), "the bridge was never full"
    assert not (later[1] or later[8] or later[15]) and later[16], dict(later)


def burst_then(most, apart, per, objects, pause, size, rest):
    """Lane 0 leads and sends `objects` of them with a byte every `per` clocks, and then goes on with one every `apart` clocks.  `z` is 99 from the clock behind the last byte of the burst on, so there are fewer objects than that.
    The objects of the burst have `size` bytes, and it ends inside of one, of which `rest` bytes are still to come."""
    return ("sput race, RACE_ON\n" + "nop\n" * 10 + "sput do, 0x11\nsput race, RACE_GOOD\n" * 3 + f"mov x, {pause}\np: djnz x, p\nmov z, {objects}\nmov per, {per}\ntstart\n"
            f"o: mov x, {size}\nb: wait tick\nsput do, y\nadd y, y, 1\ndjnz x, b\nsput race, RACE_GOOD\ndjnz z, o\nmov x, {most - rest}\nc: wait tick\nsput do, y\nadd y, y, 1\ndjnz x, c\nmov z, 99\nmov per, {apart}\ntstart\n"
            f"mov x, {rest}\nl: wait tick\nsput do, y\nadd y, y, 1\ndjnz x, l\nsput race, RACE_GOOD\nmov x, {most}\njmp l", "h: jmp h")


class Settles:
    """Counts the frames whose contents are fixed behind the burst, and which of them say that bytes were lost."""

    def __init__(self):
        self.line, self.was, self.fixed, self.before = [], False, 0, None

    def look(self, emu):
        race = emu.race
        self.line += [emu.uo_out >> 6 & 1] if race.on else []
        if self.before is None and emu.th[0].z == 99:
            self.before = self.fixed
        now = bool(race.on and race.src == 0 and race.frame and race.keeps[0])
        self.fixed, self.was = self.fixed + (now and not self.was), now

    def last(self):
        """the number of the last frame with bit 3, 0: none"""
        frames = Parser().feed(bytes(uart_decode(self.line[self.line.index(1):], 1)[0]))
        assert self.before is not None and len(frames) - self.before > 4
        return max((n for n, f in enumerate(frames[self.before:], 1) if f.lost), default=0)


# (bytes of an object, distance behind the burst and in it, objects, pause, bytes of an object in the burst, bytes of the last one that come behind it).  They need all three frames; found on the model among some 2,000 drawn at random
THREE_FRAMES = [(8, 26, 10, 10, 39, 6, 2), (8, 26, 4, 13, 12, 1, 1), (8, 26, 7, 17, 38, 7, 3), (8, 26, 9, 16, 45, 3, 1), (8, 26, 6, 3, 2, 4, 2), (8, 26, 11, 14, 34, 4, 2)]


@cocotb.test()
async def test_three_frames_behind_a_burst(dut):
    """formal/settle_props.sv on the chip: a signal that is too fast for a while, and then keeps the distance of docs/FIRMWARE.md.  At most three frames behind the burst say that bytes were lost, and there are bursts that need all three."""
    ls, rng, seen = await begin(dut), random.Random(f"burst-{SHARD}"), Counter()
    drawn = [(most, apart, rng.choice((6, 7, 9, 14)), rng.randrange(3, 20), rng.randrange(1, 60), rng.randrange(1, most + 1), rng.randrange(1, most)) for most, apart in ((8, 26), (8, 26), (9, 29), (13, 103))]
    for job in THREE_FRAMES[SHARD % 3::3] + drawn:
        await start_again(ls, (f"sput baud, 0\n{CLOCKED_RULES}\nhalt", "halt"), 60)
        await start_again(ls, burst_then(*job), 0)
        s = Settles()
        while s.before is None or s.fixed < s.before + 7:
            await ls.clock()
            s.look(ls.emu)
        n = s.last()
        assert n == 3 if job in THREE_FRAMES else n <= 3, (job, n)
        seen[n] += 1
    dut._log.info(f"{ls.compared} clocks compared, the last frame that tells of a loss: {dict(seen)}")


@cocotb.test()
async def test_two_rules_and_one_frame(dut):
    """formal/apart_props.sv on the chip, as a race: two rules that differ in the inversion of the data, the first value of the CRC or the inversion of the CRC, and the right one is in lane 1.  It wins, whatever the difference is and whatever the
    length of the frames.  But if all three differ, and for one length only, each frame is good by both of them, and then lane 0 wins with the wrong one."""
    ls, seen = await begin(dut), Counter()
    rng = random.Random(f"apart-{SHARD}")
    program = ("sput race, RACE_ON\nsget cfg, r_cfg\nsget polyl, r_poly\nf: sget crcl, r_init\nb: wait rise ui2 | in\nbpl ui1, b\nsget y, r_left\nxor y, y, crcl\nbne y, 0, wrong\n"
               "sput do, 1\nsput do, 2\nsput do, 3\nsput race, RACE_PROOF\njmp f\nwrong: sput race, RACE_BAD\njmp f")
    for p in range(SHARD % 2, 4, 2) if SHARD else range(4):
        (width, poly), blind = CRC[p], {5: 9, 8: 2, 15: None, 16: 4}[CRC[p][0]]
        for d in range(1, 8):
            for size in (2, 3, 4, 9):
                if 8 * size <= width:
                    continue
                right = rng.randrange(8)                     # 4 the data are inverted, 2 the CRC begins with ones, 1 it is sent inverted
                frames = [0x1000 | p << 10 | (v & 3) << 8 | (v >> 2) << 15 for v in (right ^ d, right)]
                await start_again(ls, ("\n".join(f"sput race, RACE_SLOT | {s} << 8\nsput rule_d, 300\nsput rule_n, 1\nsput rule_line, 0x8036\nmov x, {w & 0xFF}\nmov y, {w >> 8}\nshl y, y, 8\nor x, x, y\nsput rule_frame, x"
                                                 for s, w in enumerate(frames)) + "\nhalt", "halt"), 40)
                await start_again(ls, (program, program), 12)
                for _ in range(5):                       # until one leads; behind that, 64 edges without a report would take the lead away again
                    bits = with_crc([rng.getrandbits(1) for _ in range(8 * size - width)], width, poly, right >> 1 & 1, right & 1)
                    await send(ls, [b ^ right >> 2 for b in bits])
                    for _ in range(20):
                        await ls.clock()
                    if any(ls.emu.race.leads):
                        break
                both = d == 7 and size == blind
                assert list(ls.emu.race.leads) == [both, not both], (width, d, size, right)
                seen["nobody can tell" if both else "the right one wins"] += 1
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert seen["the right one wins"] > 30 and seen["nobody can tell"] >= 1


@cocotb.test()
async def test_what_a_new_slot_says_at_once(dut):
    """docs/ISA.md, sections 7 and 8: behind a write of the slot, or of a word of the rule, everything that is read from it is there in the next clock, and so are the pins of a sender.  The programs of examples/ take their time, so
    a field that is a clock late would not hurt them.  Here both threads read each register in the very next instruction; then thread 1 changes its slot while it drives its pins, in a race with a bridge."""
    ls, rng, fresh = await begin(dut), random.Random(f"at-once-{SHARD}"), Counter()
    names = [n for n, i in isa.SIGS.items() if i >= isa.SIGS["rule_d"]] + ["race"]
    for _ in range(6):
        await start_again(ls, (dictionary(rng), "halt"), 60)
        for _ in range(4):
            asked = [rng.sample(names, len(names)) for _ in range(2)]
            slots = [[rng.randrange(8) for _ in names] for _ in range(2)]
            await start_again(ls, tuple("\n".join(f"sput race, RACE_SLOT | {s} << 8\nsget x, {n}" for s, n in zip(slots[t], asked[t])) + "\nhalt" for t in range(2)), 0)
            rules, was = ls.emu.rules, [None, None]
            for _ in range(2 * len(names) + 4):
                before = [ls.emu.race.lane[t].slot for t in range(2)]
                await ls.clock()
                for t in range(2):                 # did this read depend on the new slot?
                    n = asked[t][min(ls.emu.th[t].pc // 2, len(names) - 1)]
                    if n != "race" and before[t] != ls.emu.race.lane[t].slot:
                        fresh[n] += rules.read(before[t], isa.SIGS[n]) != rules.read(ls.emu.race.lane[t].slot, isa.SIGS[n])
            assert all(th.halted for th in ls.emu.th)
        words = [rng.sample(("rule_line", "rule_frame", "rule_d", "rule_n"), 4) for _ in range(5)]
        await start_again(ls, ("\n".join(f"sput {w}, {rng.getrandbits(16)}\nsget y, {rng.choice(names[:-1])}" for some in words for w in some) + "\nhalt", "halt"), 50)
        await start_again(ls, ("sput race, RACE_ON | RACE_BRIDGE\nl: jmp l", "nop\nnop\n" + "\n".join(rng.choice((f"{rng.choice(('hi', 'lo'))} uo{rng.randrange(3)}", f"sput race, RACE_SLOT | {rng.randrange(8)} << 8")) for _ in range(56)) + "\nhalt"), 0)
        pins = set()
        for _ in range(64):
            await ls.clock(ui=rng.getrandbits(8))
            pins.add(ls.emu.uo_out & 15)
        assert ls.emu.race.solo and len(pins) > 2
    dut._log.info(f"{ls.compared} clocks compared, reads that depend on the new slot: {dict(fresh)}")
    assert all(fresh[n] >= 3 for n in names[:-1]), dict(fresh)


@cocotb.test()
async def test_a_load_that_stops_in_the_middle(dut):
    """examples/rules.s replaces rules as docs/HOST.md says, the host stops it in any clock, and begins again with another rule.  The slot is always empty or whole, and the others stay as they are."""
    rng, ls = random.Random(f"replace-{SHARD}"), await begin(dut)
    with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "examples", "rules.s"), encoding="utf-8") as f:
        words, drain = asm.assemble(f.read()).words[0], asm.assemble("l: pull x\njmp l").words[0]
    await ls.load(0, words)
    seen, full = Counter(), [[0] * 4 for _ in range(8)]
    for n in range(50):
        slot, want = rng.randrange(8), [rng.randrange(1, 1 << 16)] + [rng.getrandbits(16) for _ in range(3)]
        once = bytes([slot]) + b"".join(w.to_bytes(2, "little") for w in want)
        queue, before = list(once[:1] + bytes(2) + once[3:] + once), full[slot]
        assert ls.emu.tx[0].empty
        await ls.clock(run=1)
        for _ in range(rng.randrange(4, 120)):
            free = bool(queue) and not ls.emu.tx[0].full
            await ls.clock(push=queue.pop(0) if free else None)
            now = list(ls.emu.rules.slots[slot])
            assert now in (before, want) or not now[0], f"half a rule: {now}"
        await ls.clock(run=0)
        await ls.clock()
        if not ls.emu.tx[0].empty:             # a stop does not empty the FIFO, and what it has not taken would be the beginning of the next load
            await ls.load(0, drain)
            await ls.clock(run=1)
            while not ls.emu.tx[0].empty:
                await ls.clock()
            await ls.clock(run=0)
            await ls.load(0, words)
        full[slot] = list(ls.emu.rules.slots[slot])
        seen["whole" if full[slot] == want else "empty" if not full[slot][0] else "old"] += 1
        assert [list(s) for s in ls.emu.rules.slots] == full
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert seen["whole"] > 5 and seen["empty"] > 5, "it was never stopped in the middle"


async def start_again(ls, programs, clocks):
    """Both threads are stopped, get these programs and start in one clock."""
    await ls.clock(run=0)
    for t, src in enumerate(programs):
        for a, w in enumerate(asm.assemble(src).words[0]):
            await ls.clock(thr=t, prog=(a, w))
    await ls.clock(run=3)
    for _ in range(clocks):
        await ls.clock()


@cocotb.test()
async def test_a_rule_that_is_read_while_it_is_replaced(dut):
    """formal/reread_props.sv on the chip, with a writer that has a word in every clock.  Four reads one after the other are always one rule.  With pauses between them they can be words of two, and a fifth one, of rule_d, tells,
    unless both rules have the same rate."""
    rng, ls, seen = random.Random(f"reread-{SHARD}"), await begin(dut), Counter()
    words, slot = ("rule_d", "rule_n", "rule_line", "rule_frame"), rng.randrange(8)
    there = [0] * 4
    for same_rate in range(2):
        for gap in (0, 1, 2, 4):
            for writer in range(2):
                for phase in range(0, 14 + 4 * gap, 1 if gap < 2 else 2):
                    old = list(there)
                    new = [old[0] if same_rate and old[0] else rng.randrange(1, 1 << 16)] + [rng.getrandbits(16) for _ in range(3)]
                    begin_ = f"sput race, RACE_SLOT | {slot} << 8\n"
                    wait = 8 + 4 * gap
                    load = begin_ + "nop\n" * wait + "".join(f"sput {w}, {v}\n" for w, v in zip(words * 2, [0, *new[1:], *new])) + "halt"
                    read = begin_ + "nop\n" * (phase + wait - 4 * gap - 4) + ("nop\n" * gap).join(f"sget {r}, {w}\n" for r, w in zip(("x", "y", "z", "isr", "osr"), (*words, "rule_d"))) + "halt"
                    await start_again(ls, (read, load) if writer else (load, read), 40 + 8 * gap)
                    th, there = ls.emu.th[1 - writer], list(ls.emu.rules.slots[slot])
                    assert th.halted and there == new
                    got = [th.x, th.y, th.z, th.isr]
                    whole, again = got in (old, new), th.osr == th.x != 0
                    if th.x and not gap:
                        assert whole, f"four reads in four clocks: {got}, and the rules are {old} and {new}"
                    if again and old[0] != new[0]:
                        assert whole, f"{got}, and rule_d was the same twice; the rules are {old} and {new}"
                    seen["old"] += got == old and bool(old[0])
                    seen["new"] += got == new
                    seen["empty"] += not th.x
                    seen["the writer is right behind"] += got == old and not th.osr and not gap
                    seen["two rules, and rule_d tells"] += bool(th.x) and not whole and not again
                    seen["two rules of the same rate"] += not whole and again
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert len(seen) == 6 and all(seen.values()), f"not exercised: {[k for k, v in seen.items() if not v]}"


@cocotb.test()
async def test_two_writers(dut):
    """formal/checked_props.sv on the chip: thread 1 replaces a rule while thread 0 writes into other slots, as often as in every clock, and wins each conflict.  If thread 1 reads each word back and writes it again until it is there, its slot is
    empty or has the whole new rule from then on; if it does not, a word is missing."""
    rng, ls, seen = random.Random(f"writers-{SHARD}"), await begin(dut), Counter()
    words, mine = ("rule_d", "rule_n", "rule_line", "rule_frame"), rng.randrange(8)
    for n in range(40):
        checked, old, new = n % 4 != 3, list(ls.emu.rules.slots[mine]), [rng.randrange(1, 1 << 16) for _ in range(4)]
        other = f"sput race, RACE_SLOT | {(mine + rng.randrange(1, 8)) % 8} << 8\n" + "".join("nop\n" * rng.choice((0, 0, 1, 2, rng.randrange(6))) + f"sput {rng.choice(words)}, {rng.getrandbits(16)}\n" for _ in range(20))
        source = f"sput race, RACE_SLOT | {mine} << 8\n" + "".join(
            f"l{i}: sput {w}, {v}\n" + (f"sget x, {w}\nxor x, x, {v}\nbne x, 0, l{i}\n" if checked else "nop\n") for i, (w, v) in enumerate(zip((*words, "rule_d"), (0, *new[1:], new[0]))))
        for t, src in enumerate((other, source)):
            await ls.clock(run=0)
            await ls.load(t, asm.assemble(src + "halt").words[0])
        await ls.clock(run=3)
        half = False
        while not all(th.halted for th in ls.emu.th):
            await ls.clock()
            now = list(ls.emu.rules.slots[mine])
            half |= bool(now[0]) and now not in (old, new)
            assert ls.emu.cycle < 1_000_000
        now = list(ls.emu.rules.slots[mine])
        assert not checked or (not half and now == new), f"{now}, and the rule is {new}"
        seen["checked" if checked else "half a rule" if half else "a word is missing" if now != new else "lucky"] += 1
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert seen["checked"] == 30 and seen["half a rule"] >= 2, f"a writer that does not look has to fail, or the other one proves nothing: {dict(seen)}"


@cocotb.test()
async def test_whatever_thread_1_does(dut):
    """formal/twin_props.sv on the chip: the same race with a bridge again and again, each time out of a reset, and thread 1 does something else each time.  uo6 is the same in every clock.  So are the words that go into the bridge, unless it
    was full.  Without a bridge thread 1 is a receiver itself, and then uo6 is another one."""
    rng = random.Random(f"twin-{SHARD}")
    noise = "".join(rng.choice(("sput do, 0x5A\n", "sput race, RACE_GOOD\n", "sput race, RACE_BAD\n", "sget y, bridge\n", f"sput race, RACE_SLOT | {rng.randrange(8)} << 8\n", "sput rule_d, 77\n", "sput baud, 3\n", "sput bridge, 1\n"))
                    for _ in range(50))
    others = {"takes all": "l: sget x, bridge\njmp l", "takes now and then": "mov per, 7\ntstart\nl: wait tick\nsget x, bridge\njmp l", "takes nothing": "l: jmp l", "says anything": f"l: {noise}jmp l", "says that all is good": "l: sput do, 0x77\nsput race, RACE_GOOD\njmp l"}
    seen = Counter()
    for n in range(2):
        size, per = rng.randrange(1, 6), rng.randrange(8, 14)
        order = "RACE_ON | RACE_BRIDGE"
        receiver = (f"sput race, {{}}\nmov per, {per}\ntstart\nr: mov z, {rng.randrange(9, 20)}\no: mov x, {size}\nb: wait tick\nsput do, y\nadd y, y, 1\ndjnz x, b\nsput race, RACE_GOOD\ndjnz z, o\n"
                    + "wait tick\nsput do, 0xEE\nsput race, RACE_BAD\n" * rng.randrange(1, 4) + "jmp r")
        lines, stores = {}, {}
        for name, source in (*others.items(), ("takes all, no bridge", others["takes all"]), ("another receiver, no bridge", others["says that all is good"])):
            ls = await begin(dut, f"sput baud, 1\n{CLOCKED_RULES}\nhalt")
            await ls.clock(run=1)
            for _ in range(20):
                await ls.clock()
            await ls.clock(run=0)
            for t, src in enumerate((receiver.format("RACE_ON" if "no bridge" in name else order), ("" if "no bridge" not in name else "sput race, RACE_ON\n") + source)):
                await ls.load(t, asm.assemble(src).words[0])
            await ls.clock(run=3)
            line, store, full = [], [], False
            for _ in range(2500):
                await ls.clock()
                b = ls.emu.race.bridge
                line.append(int(dut.uo_out.value) >> 6 & 1)
                full |= b.level == 16
                store.append((b.wp, b.cp, b.vp, b.cut, b.hole))
            lines[name], stores[name] = line, None if full else store
            seen["full"] += full
            seen["compared"] += ls.compared
        first = lines["takes all"]
        assert 0 in first[first.index(1):] and all(lines[name] == first for name in others), f"uo6 depends on thread 1: {[name for name in others if lines[name] != first]}"
        calm = [stores[name] for name in others if stores[name]]
        assert stores["takes all"] and len(calm) >= 2 and all(s == calm[0] for s in calm), "what goes into the bridge depends on when thread 1 takes it"
        seen["another line without a bridge"] += lines["another receiver, no bridge"] != lines["takes all, no bridge"]
    dut._log.info(f"{dict(seen)}")
    assert seen["full"] >= 2 and seen["another line without a bridge"] == 2, f"not exercised: {dict(seen)}"


def lost_twice(fill, late, bit):
    """Thread 0 leads with an object of `fill` bytes in the frame that is fixed just before it loses, and the rest of 16 bytes behind it.  Thread 1 has 14 good bytes, takes over `late` clocks after its start, and loses at once."""
    good = "sput race, RACE_GOOD\n"
    return (f"sput race, RACE_ON\nsput do, 1\n{good}sput do, 2\n{good}mov x, {fill - 2}\na: sput do, x\ndjnz x, a\n{good}mov per, {32 * bit + 6}\ntstart\nwait tick\n"
            + (f"mov x, {16 - fill}\nb: sput do, x\ndjnz x, b\n{good}" if fill < 16 else "") + "sput race, RACE_BAD\nh: jmp h",
            f"sput race, RACE_ON\nmov x, 6\na: sput do, x\ndjnz x, a\n{good}mov x, 7\nb: sput do, x\ndjnz x, b\n{good}mov per, {late}\ntstart\nwait tick\nsput do, 5\n{good}nop\nsput race, RACE_BAD\nnop\nsput race, RACE_BAD\nh: jmp h")


def held_clocks(race, was, held):
    """Called once in each clock.  [(lane, clocks, whether the other one waited already when it began)] of the waits that are over."""
    done = []
    for t, lane in enumerate(race.lane):
        if lane.drain:
            if not was[t]:
                held[t] = [0, bool(race.lane[1 - t].drain)]
            held[t][0] += 1
        elif was[t]:
            done.append((t, *held[t]))
    was[:] = [bool(lane.drain) for lane in race.lane]
    return done


@cocotb.test()
async def test_how_long_a_lane_that_has_lost_waits(dut):
    """formal/held_props.sv on the chip: 310 bits of uo6 and 4 clocks, or 540 and 4 if the other lane waits already.  The worst moment is looked for on the model, and the RTL goes there."""
    ls, worst = await begin(dut), {}
    for bit in (1, 3, 20):
        rules = CLOCKED_RULES + f"\nsput baud, {bit - 1}\nhalt"

        def on_model(fill, late):
            e, was, held, done = Emu(), [False] * 2, [[0, False], [0, False]], []
            e.load(0, asm.assemble(rules).words[0])
            e.start(0)
            for _ in range(20):
                e.step()
            e.stop(0)
            e.step()
            for t, src in enumerate(lost_twice(fill, late, bit)):
                e.load(t, asm.assemble(src).words[0])
            for t in range(2):
                e.start(t)
            for _ in range(600 * bit + 200):
                e.step()
                done += held_clocks(e.race, was, held)
            return done
        found = [(clocks, both, fill, late) for fill in (8, 14) for late in range(32 * bit, 32 * bit + 60, 4 if bit < 20 else 12) for _, clocks, both in on_model(fill, late)]
        for both, limit in ((False, 310), (True, 540)):
            clocks, _, fill, late = max(x for x in found if x[1] == both)
            await start_again(ls, (rules, "halt"), 20)
            await start_again(ls, lost_twice(fill, late, bit), 0)
            was, held, done, line = [False] * 2, [[0, False], [0, False]], [], []
            for _ in range(600 * bit + 200):
                await ls.clock()
                done += held_clocks(ls.emu.race, was, held)
                line.append(int(dut.uo_out.value) >> 6 & 1)
            frames = Parser().feed(bytes(uart_decode(line[line.index(1):], bit)[0]))
            assert out_of_turn(frames) is None and len({f.lane for f in frames}) == 2, (bit, [str(f) for f in frames])      # formal/leads_props.sv: here one lane has won while the other one still sends
            assert all(c <= (540 if b else 310) * bit + 4 for _, c, b in done), (bit, done)
            worst[bit, limit] = max(c for _, c, b in done if b == both)
    dut._log.info(f"{ls.compared} clocks compared, {worst}")
    assert all(clocks > limit * bit - 4 * bit - 60 for (bit, limit), clocks in worst.items()), f"{worst}: the limit is larger than it has to be, or this test does not go there"


CRC_RULES = {"crc16": 0x1F00, "crc8": 0x1400, "clocked": 0, "plain": 0}


def one_rule(kind, slot=0):
    return f"sput race, RACE_SLOT | {slot} << 8\nsput rule_d, 300\nsput rule_n, 1\nsput rule_line, {0x8102 if kind == 'clocked' else 0x8002}\nsput rule_frame, {CRC_RULES[kind]}"


@cocotb.test()
async def test_what_waits_for_the_win(dut):
    """formal/early_props.sv on the chip: objects that begin with the race, when nobody leads yet.  Two of them win if they have a CRC or the rules are clocked, eight if not, and until then all of them have to fit into the bridge.
    Up to 8 bytes do, with a CRC-8 or without one, 9 with a CRC-16, and 2 of a plain rule.  With one byte more those that do not fit any more are lost as a whole, and thread 1 is told.
    If more of them follow without a pause, and thread 1 takes a word as often as a byte comes, what has waited has to leave one word free."""
    ls, seen = await begin(dut), Counter()
    for kind, crc, wins, most, steady in (("crc16", 2, 2, 9, 9), ("crc8", 1, 2, 8, 8), ("clocked", 0, 2, 8, 7), ("plain", 0, 8, 2, 1)):
        await start_again(ls, (f"{one_rule(kind)}\nhalt", "halt"), 15)
        for size in (most - 1, most, most + 1):                  # as fast as a program can say it, and then silence
            report = "RACE_PROOF" if crc else "RACE_GOOD"
            send = f"sput race, RACE_ON | RACE_BRIDGE\nmov z, {wins}\no: mov x, {size}\nl: sput do, y\nadd y, y, 1\ndjnz x, l\nsput race, {report}\ndjnz z, o\n"
            send += f"mov x, 60\nw: djnz x, w\nsput do, 0xE0\n{'sput do, 0xE1' + chr(10) if crc else ''}{'sput do, 0xE2' + chr(10) if crc == 2 else ''}sput race, {report}\nh: jmp h"
            await start_again(ls, (send, "l: sget y, bridge\nbbc y, 15, l\npush y\npush y.h\njmp l"), 0)
            got, early = [], 0
            for _ in range(wins * (3 * size + 4) + 260):
                rx = ls.emu.rx[1]
                if not rx.empty:
                    got.append(rx.q[0])
                await ls.clock(thr=1, pop=not rx.empty)
                early += bool(got) and not any(ls.emu.race.leads)
            words, objects, now = list(zip(got[::2], got[1::2])), [], []
            for byte, high in words:
                now.append((byte, high >> 6 & 1))
                if high & 1:
                    objects.append(now)
                    now = []
            fits = size <= most
            want = [[size * n + i & 0xFF for i in range(size - crc)] for n in range(wins if fits else (16 - size) // (size - crc) + 1)] + [[0xE0]]
            assert not early and not now and [[b for b, _ in o] for o in objects] == want, (kind, size, objects)
            assert [h for o in objects for _, h in o] == [0] * (len(words) - 1) + [int(not fits)], "what is missing is told, in front of the next object"
            seen[kind, "fits" if fits else "is lost"] += 1
        # a byte every eight clocks without a pause, and a thread 1 that takes a word as often, in each phase
        for size, whole in ((steady, True), (steady + 1, False)):
            send = f"sput race, RACE_ON | RACE_BRIDGE\nmov per, 8\nmov x, {size}\ntstart\nl: wait tick\nsput do, y\nadd y, y, 1\ndjnz x, l\nsput race, {report}\nmov x, {size}\njmp l"
            lost = []
            for phase in range(8):
                await start_again(ls, (send, "nop\n" * (phase + 1) + "mov per, 8\ntstart\nl: sget y, bridge\nwait tick | jmp l"), 0)
                cut = False
                for _ in range(8 * size * (wins + 12)):
                    await ls.clock()
                    cut |= bool(ls.emu.race.bridge.cut)
                assert ls.emu.race.leads[0]
                lost.append(cut)
            assert not any(lost) if whole else any(lost), (kind, size, lost)
            seen[kind, "goes on" if whole else "is too fast"] += 1
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert len(seen) == 16


@cocotb.test()
async def test_bits_too_many_at_the_ends_of_a_frame(dut):
    """The last part of formal/dict_props.sv on the chip: a program checks frames by the rule of its slot, for each of the 16 CRCs, and the frames have bits too many or too few in front or behind, all of them equal.
    Nobody notices zeros in front if the CRC begins with zeros, or behind if it is not inverted; otherwise the register has to come back to where it was, after 31 bits or 127, and 254 for ones.  CRC-16 does so after 32,767: tests/test_race.py."""
    rng, ls, seen = random.Random(f"ends-{SHARD}"), await begin(dut), Counter()
    program = "sget cfg, r_cfg\nsget polyl, r_poly\nf: sget crcl, r_init\nb: wait rise ui2 | in\nbpl ui1, b\nsget y, r_left\nxor y, y, crcl\npush y\npush y.h\njmp f"
    for h in range(SHARD % 2, 16, 2) if SHARD else range(16):
        (width, poly), ones, inverted = CRC[h >> 2], h >> 1 & 1, h & 1
        await start_again(ls, (f"{one_rule('plain')}\nsput rule_frame, {0x1000 | h << 8}\nhalt", "halt"), 15)
        await start_again(ls, (program, "halt"), 8)
        period = {0: {5: 31}.get(width, 127), 1: {5: 31}.get(width, 254)}
        for behind in range(2):
            for bit in range(2):
                comes_back = 1 if not bit and not (inverted if behind else ones) else period[bit]      # from 0 a zero leads to 0
                there_and_back = width == 5 or (width < 16 and ((h >> 1) % 2 == behind if not bit else ones and inverted and not behind))        # the long ones, of the 8 and 15 bits not each at both ends
                for k in (-8, -1, 0, 1, 8, *((period[bit] - 1, period[bit]) if there_and_back else ())):
                    message = [rng.getrandbits(1) for _ in range(12)]
                    if k < 0 and not behind:
                        message = [bit] * -k + message
                    frame = with_crc(message, width, poly, ones, inverted)
                    if k < 0 and behind:                         # a frame that ends with such bits: one is looked for
                        while frame[k:] != [bit] * -k:
                            frame = with_crc([rng.getrandbits(1) for _ in range(20)], width, poly, ones, inverted)
                    frame = (frame[:k] if behind else frame[-k:]) if k < 0 else frame + [bit] * k if behind else [bit] * k + frame
                    await send(ls, frame)
                    got = []
                    for _ in range(14):
                        rx = ls.emu.rx[0]
                        if not rx.empty:
                            got.append(rx.q[0])
                        await ls.clock(thr=0, pop=not rx.empty)
                    passes = got == [0, 0]
                    assert len(got) == 2 and passes == (k % comes_back == 0), (h, "behind" if behind else "in front", bit, k, got)
                    seen["whole" if not k else "passes" if passes else "is noticed"] += 1
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert min(seen.values()) > 10 and len(seen) == 3


@cocotb.test()
async def test_words_of_a_program_in_front_of_a_race(dut):
    """formal/taker_props.sv on the chip: what a program has put into the bridge is still there when the race begins.  If its last word has the mark, thread 1 finds the beginning of each object of the race.
    If not, it takes the first one that crosses for the rest of the program's, and no other."""
    ls, seen = await begin(dut), Counter()
    await start_again(ls, (f"{CLOCKED_RULES}\nhalt", "halt"), 20)
    for marked, spoilt in ((0, 0), (1, 0), (0, 1), (1, 1)):          # spoilt: the first object of the race is bad, and the rules do not lead yet
        for own in (1, 2, 5):
            for wait in (1, 7, 30, 60):
                sends = "".join(f"sput bridge, {0x10 + i}{' | BRIDGE_LAST' if marked and i == own - 1 else ''}\n" for i in range(own))
                race = "sput race, RACE_ON | RACE_BRIDGE\n" + "".join("".join(f"sput do, {16 * n + i}\n" for i in range(3)) + f"sput race, {'RACE_BAD' if spoilt and n == 4 else 'RACE_GOOD'}\n" for n in range(4, 7 + spoilt)) + "h: jmp h"
                await start_again(ls, (sends + race, f"mov x, {wait}\nw: djnz x, w\nl: sget y, bridge\nbbc y, 15, l\npush y\npush y.h\njmp l"), 0)
                got = []
                for _ in range(150 + 4 * wait):
                    rx = ls.emu.rx[1]
                    if not rx.empty:
                        got.append(rx.q[0])
                    await ls.clock(thr=1, pop=not rx.empty)
                objects, now, missing = [], [], []
                for byte, high in zip(got[::2], got[1::2]):
                    if high & 0x40:
                        missing.append(byte)
                    now.append(byte)
                    if high & 1:
                        objects.append(now)
                        now = []
                raced, mine = [[16 * n + i for i in range(3)] for n in range(4 + spoilt, 7 + spoilt)], [0x10 + i for i in range(own)]
                assert missing == [raced[0][0]] * spoilt, "the word behind a bad object says that something is missing, and no other"
                assert not now and objects == ([mine, *raced] if marked else [mine + raced[0], *raced[1:]]), (marked, own, wait, objects)
                seen[marked, spoilt] += 1
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")


@cocotb.test()
async def test_a_lane_that_waits_takes_no_words(dut):
    """The first instruction of thread 1 is `sget bridge`.  In a race without a bridge, with words of a program of thread 0 still in it, thread 1 leads and loses the lead.  While it waits for its last frame the store shows it that instruction, and both threads run,
    so nothing empties the bridge.  No word may be taken until it starts again, and then one."""
    ls, waited = await begin(dut), 0
    await start_again(ls, (f"{CLOCKED_RULES}\nsput baud, 1\nhalt", "halt"), 20)
    for own in (1, 2, 5):
        for ahead in (0, 1, 9):                                     # clocks between the words and the race
            first = "".join(f"sput bridge, {0x10 + i}\n" for i in range(own)) + "nop\n" * ahead
            second = f"sget y, bridge\nbbc y, 15, go\npush y\ngo: mov x, {own + ahead + 9}\nw: djnz x, w\nsput do, 0xA1\nsput race, RACE_GOOD\nsput do, 0xA2\nsput race, RACE_GOOD\nmov x, 90\nv: djnz x, v\nsput race, RACE_BAD\nsput race, RACE_BAD\nh: jmp h"
            await start_again(ls, (f"{first}sput race, RACE_ON\nh: jmp h", second), 0)
            got = []
            for _ in range(700 * (own + 1)):
                waited += ls.emu.race.lane[1].drain
                rx = ls.emu.rx[1]
                if not rx.empty:
                    got.append(rx.q[0])
                await ls.clock(thr=1, pop=not rx.empty)
            assert got == [0x10 + i for i in range(own)], (own, ahead, got)
    assert waited > 1000, "the lane has to wait, or this says nothing"
    dut._log.info(f"{ls.compared} clocks compared, {waited} of them with a lane that waits")


@cocotb.test()
async def test_a_frame_without_a_payload(dut):
    """formal/told_props.sv on the chip.  Two good bytes win the race.  Then more come that nobody has judged when the contents of the first frame are fixed, and push them out one after the other.  Behind it the lane loses the lead."""
    ls, seen = await begin(dut), Counter()
    for bit in (3, 4):
        for more in range(18):
            await start_again(ls, (f"{CLOCKED_RULES}\nsput baud, {bit - 1}\nhalt", "halt"), 20)
            push = f"mov x, {more}\na: sput do, x\ndjnz x, a\n" if more else ""
            lose = f"mov per, {60 * bit}\ntstart\nwait tick\nsput race, RACE_BAD\nsput race, RACE_BAD\n"
            await start_again(ls, (f"sput race, RACE_ON\nsput do, 0xA1\nsput race, RACE_GOOD\nsput do, 0xA2\nsput race, RACE_GOOD\n{push}{lose}h: jmp h", "sput race, RACE_ON\nh: jmp h"), 0)
            line = []
            for _ in range(330 * bit):
                await ls.clock()
                line.append(int(dut.uo_out.value) >> 6 & 1)
            first, last, *_ = Parser().feed(bytes(uart_decode(line[line.index(1):], bit)[0]))
            # (and behind these the thread has started again, and may have won again)
            left = [0xA1, 0xA2][max(more - 12, 0):]                # a ring keeps 14 while no frame of its lane is fixed
            assert list(first.payload) == left and first.won and not first.lost_lead and first.lost == (more > 12) and first.merged, (bit, more, first)
            assert not last.payload and last.lost_lead and last.errors and not last.won and not last.lost and not last.merged, (bit, more, last)
            seen[f"{len(left)} bytes are left"] += 1
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert len(seen) == 3


@cocotb.test()
async def test_a_verdict_while_its_slot_is_read(dut):
    """formal/agree_props.sv on the chip: thread 1 reads slot 7 word by word during a race, with pauses, and the learner fills it meanwhile.  Whenever it has four words, they are those of the slot."""
    ls, seen, rng = await begin(dut), Counter(), random.Random(f"verdict-{SHARD}")
    wrong = "\n".join(f"sput race, RACE_SLOT | {s} << 8\nsput rule_d, 300\nsput rule_n, 0x{s}01\nsput rule_line, 0x8002\nsput rule_frame, 0x8000" for s in (0, 7))
    for gap in (5, 20, 31):
        pause = f"mov per, {gap}\ntstart\nwait tick\n"
        read = pause.join(f"sget {r}, {w}\n" for r, w in zip(("x", "y", "z", "isr"), ("rule_d", "rule_n", "rule_line", "rule_frame")))
        source = f"sput race, RACE_ON | RACE_AUTO\nl: {read}"
        before, after = len(asm.assemble("sput race, RACE_ON | RACE_AUTO\nl: sget x, rule_d").words[0]), len(asm.assemble(source).words[0])
        await start_again(ls, (f"{wrong}\nhalt", "halt"), 30)
        await start_again(ls, ("sput race, RACE_ON | RACE_AUTO\nh: jmp h", f"{source}jmp l"), 0)
        rules, race = ls.emu.rules, ls.emu.race
        enough = seen["a verdict in the middle"] + 2
        wave = Board("uart", KINDS["uart"][1] + 1, rng.randrange(1000), .3).waveform()
        for level in wave * 20:
            if seen["a verdict in the middle"] >= enough and seen["read, and it is a verdict"] >= enough:
                break
            slot, at = list(rules.slots[7]), ls.emu.th[1].pc
            await ls.clock(ui=level)
            th = ls.emu.th[1]                                  # a thread that starts again is another object
            if rules.slots[7] != slot:
                seen["a verdict"] += 1
                seen["a verdict in the middle"] += before <= at < after
                assert th.pc == 0 and not (th.x or th.y or th.z or th.isr), "thread 1 starts again, with nothing in its registers"
            if th.pc == after and race.lane[1].slot == 7:
                assert [th.x, th.y, th.z, th.isr] == rules.slots[7], (gap, rules.slots[7])
                seen["read"] += 1
                seen["read, and it is a verdict"] += rules.slots[7][0] != 300
    dut._log.info(f"{ls.compared} clocks compared, {dict(seen)}")
    assert all(seen[k] >= 3 for k in ("a verdict in the middle", "read", "read, and it is a verdict")), f"not exercised: {dict(seen)}"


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
