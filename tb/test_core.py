"""proto_core against the golden model, clock by clock.  Directed programs, then random ones with random pins and host traffic."""
import os
from collections import Counter

import cocotb

from lockstep import Lockstep, describe, new_rng, program, word
import asm

SHARD = int(os.environ.get("SHARD", "0"))
PROGRAMS = int(os.environ.get("CORE_PROGRAMS", "300"))

UART_LOOP = """
        .thread 0
        hi uo0
        mov per, 7
        mov frac, 77
        tstart
next:   pull osr
        mov x, 8
        tclr | clrerr
        wait tick | lo uo0
bit:    wait tick | out uo0 | djnz bit
        wait tick | hi uo0
        wait tick
        jmp next
        .thread 1
        mov cfg, inpin(ui0)
        mov per, 7
        mov frac, 77
start:  wait fall ui0 | thalf
        wait tick
        bph ui0, start
        mov x, 8
bit:    wait tick | in | djnz bit
        wait tick
        push isr.h
        jmp start
"""

CRC = """
        mov cfg, CRC_TX | TXMSB
        mov polyl, 0x8320
        mov polyh, 0xEDB8
        crc1
        mov y, 9
again:  mov osr, 0xA5C3
        add osr, osr, y
        mov x, 16
bit:    out uio3 | djnz bit
        djnz y, again
        mov cfg, CRC_TX | TXCRC | CRCINV
        mov x, 32
crc:    outdiff uo4 | djnz crc
        bcrcz good
        halt
good:   mov cfg, CRC_RX | RXMSB | inpin(uio3)
        mov polyh, 0
        mov polyl, 0x14
        crc1
        mov x, 40
rx:     in | tgl uio6 | djnz rx
        push isr
        push isr.h
        halt
"""

EDGES_OF_THE_TIMER = """
        mov per, 1
        tstart
        mov x, 5
a:      wait tick | tgl uo1 | djnz a
        mov per, 0xFFFF
        mov frac, 255
        tstart
        mov per, 2
        thalf
        wait tick | thalf
        wait tick
        mov per, 0
        nop
        mov per, 3
        thalf
        mov x, 9
b:      wait tick | outod uio1 | z uio2 | djnz b
        nop
        nop
        nop
        nop
        nop
        nop
        berr overrun, lost
        jmp 63
lost:   clrerr | tclr | setf 2 | clrf 1
        bfs 2, wrap
        halt
wrap:   mov pc, 62
"""


async def finish(ls, n, **kw):
    for _ in range(n):
        await ls.clock(**kw)


@cocotb.test()
async def test_directed_uart_loopback(dut):
    ls = Lockstep(dut)
    await ls.start()
    for t, words in enumerate(asm.assemble(UART_LOOP).words):
        await ls.load(t, words)
    data = [0x00, 0xFF, 0x55, 0xA7, 0x01, 0x80, 0x3C]
    for b in data:
        await ls.clock(thr=0, push=b)
    await ls.clock(run=2)                                     # the receiver first
    await ls.clock(run=3)
    got = []
    for _ in range(900):
        thr1 = ls.emu.rx[1]
        if not thr1.empty and ls.emu.cycle % 5 == 0:
            got.append(thr1.q[0])
            await ls.clock(ui=int(dut.uo_out.value) & 1, thr=1, pop=True)
        else:
            await ls.clock(ui=int(dut.uo_out.value) & 1, thr=ls.emu.cycle & 1)
    assert got == data, got


@cocotb.test()
async def test_directed_crc_and_timer_corners(dut):
    ls = Lockstep(dut)
    await ls.start()
    for t, src in enumerate((CRC, EDGES_OF_THE_TIMER)):
        await ls.load(t, asm.assemble(src).words[0])
    ls.emu.trace = []
    await ls.clock(run=3)
    rng = new_rng(0, "corners")
    for _ in range(700):
        await ls.clock(uio=rng.getrandbits(8), thr=rng.getrandbits(1))
    assert ls.emu.th[0].halted and len(ls.emu.rx[0].q) == 2, "the CRC program did not end"
    assert ls.emu.flags & 4 and any(pc == 62 for _, t, pc, _ in ls.emu.trace if t == 1), "the timer program did not end"


@cocotb.test()
async def test_directed_all_wide_registers(dut):
    """Every value of a few in all registers and through every ALU operation, with nothing waiting: pure datapath."""
    ls = Lockstep(dut)
    await ls.start()
    rng = new_rng(0, "wide")
    for _ in range(12):
        words = []
        for _ in range(63):
            v = rng.choice((0, 1, 0x7FFF, 0x8000, 0xFFFF, rng.getrandbits(16)))
            rd = rng.choice([r for r in range(16) if r != 12])
            words.append(1 << 31 | rng.randrange(8) << 25 | rng.getrandbits(1) << 24 | rd << 20 | rng.randrange(16) << 16 | v)
        await ls.load(0, words + [0xB0000020])
        await ls.clock(run=1)
        await finish(ls, 66)
        assert ls.emu.th[0].halted and not ls.emu.th[0].illegal
        await ls.clock(run=0)


@cocotb.test()
async def test_directed_a_start_while_the_host_writes_to_the_other_thread(dut):
    """Each thread has a store of its own, so a word for one of them, in the very clock in which the other one starts, does not change where that one begins."""
    ls = Lockstep(dut)
    await ls.start()
    words = [asm.assemble("\n".join(f"mov x, {100 * t + i}" for i in range(8)) + "\nhalt").words[0] for t in range(2)]
    for t in range(2):
        await ls.load(t, words[t])
    for a in range(1, 8):
        for t in range(2):
            ls.emu.trace = []
            await ls.clock(run=1 << t, thr=1 - t, prog=(a, words[1 - t][a]))
            for _ in range(12):
                await ls.clock()
            assert [(th, pc) for _, th, pc, _ in ls.emu.trace][:2] == [(t, 0), (t, 1)] and ls.emu.th[t].x == 100 * t + 7
            await ls.clock(run=0)
            await ls.clock()


@cocotb.test()
async def test_directed_the_delay_input_of_the_srams(dut):
    """The datasheet wants A_DLY at 1.  IHP's model works the same with 0: it only prints a message and calls $stop, and Icarus goes on without a terminal."""
    ls = Lockstep(dut)
    await ls.start()
    for t in range(2):
        store = dut.g_thr[t].u_imem
        assert str(store.u_lo.A_DLY.value) == str(store.u_hi.A_DLY.value) == "1", f"thread {t}"


@cocotb.test()
async def test_random_programs(dut):
    ls = Lockstep(dut)
    await ls.start()
    rng = new_rng(SHARD, "random")
    seen = Counter()
    for _ in range(PROGRAMS):
        for t in range(2):
            await ls.load(t, program(rng, ls.emu.depth))
        ls.emu.trace = []
        toggle, push, pop = rng.choice((0.05, 0.2, 0.5)), rng.choice((0, 0.01, 0.5)), rng.choice((0, 0.01, 0.5))
        await ls.clock(run=3 if rng.random() < 0.7 else rng.choice((1, 2)))
        for _ in range(rng.choice((150, 300, 600))):
            ui = ls.ui ^ sum((rng.random() < toggle) << i for i in range(8))
            uio = ls.uio ^ sum((rng.random() < toggle) << i for i in range(8))
            h = {"thr": rng.getrandbits(1)}
            if rng.random() < push:
                h["push"] = rng.getrandbits(8)
            if rng.random() < pop:
                h["pop"] = True
            if ls.emu.run != [True, True] and rng.random() < 0.1:       # restarts single threads while the other one goes on
                h["run"] = 3
            elif rng.random() < 0.005:
                h["run"] = rng.getrandbits(2)
            elif rng.random() < 0.05:                                  # a running thread takes no notice of a write, and a stopped one keeps it
                h["prog"] = (rng.randrange(64), word(rng))
                seen["written while it runs"] += ls.emu.run[h["thr"]]
                seen["written while it stands still"] += not ls.emu.run[h["thr"]]
            for i in range(2):
                th = ls.emu.th[i]
                seen["overrun"] += th.overrun
                seen["rxovf"] += th.rxovf
                seen["halted"] += th.halted
                seen["illegal"] += th.illegal
                w, code, resync = ls.emu.imem[i][th.pc], th.cfg >> 11 & 3, th.cfg >> 10 & 1
                sends, takes = w >> 31 == 0 and w >> 21 & 7 in (4, 5, 7), w >> 31 == 0 and w >> 10 & 1
                if not th.halted and ls.emu.run[i] and w >> 28 & 7 == 0 and (sends or takes):
                    seen[f"code {code} {'out' if sends else 'in'} phase {int(th.phase)}"] += 1
                    seen["sixth one"] += code == 3 and th.ones == 5
                seen[f"window {int(th.phase)}"] += code == 2 and resync
                seen["window of the rational time base"] += code == 2 and resync and th.cfg >> 13 & 1 and th.pll_tick
                seen["stufferr"] += th.stufferr
                seen["tick of the rational time base"] += th.pll_tick and th.cfg >> 13 & 1 and not th.halted
            seen["host full"] += "push" in h and ls.emu.tx[h["thr"]].full
            seen["host empty"] += "pop" in h and ls.emu.rx[h["thr"]].empty
            await ls.clock(ui=ui, uio=uio, **h)
        await ls.clock(run=0)
        for t in range(2):
            steps = [(pc, w) for _, th, pc, w in ls.emu.trace if th == t]
            for i, (pc, w) in enumerate(steps):
                seen.update(describe(w))
                if w >> 28 == 9 and i + 1 < len(steps) and steps[i + 1][0]:      # 0 may be a restart
                    seen[f"branch {w >> 24 & 15} {'on' if steps[i + 1][0] == (pc + 1) % 64 else 'taken'}"] += 1
    want = ([f"wait {i}" for i in range(8)] + [f"slot A {i}" for i in range(8)] + [f"slot B {i}" for i in range(4)]
            + ["in 0", "in 1"] + [f"next {i}" for i in range(4)] + [f"alu {o} imm {i}" for o in range(8) for i in range(2)]
            + [f"rd {i}" for i in range(16)] + [f"ra {i}" for i in range(16)]
            + [f"branch {c} {way}" for c in range(15) for way in ("on", "taken")]
            + [f"fifo push {p} nb {n} high {h}" for p in range(2) for n in range(2) for h in range(2)]
            + [f"control wait {i}" for i in range(8)] + [f"control bit {i}" for i in range(16) if i != 7]
            + [f"code {c} {way} phase 0" for c in range(4) for way in ("out", "in")] + [f"code {c} phase 1" for c in ("2 out", "3 out", "3 in")]
            + [f"sget {i}" for i in (*range(14), *range(16, 30))]
            + [f"sput {i} imm {k}" for i in (0, 1, 2, 7, 10, 11, 12, 16, 17, 18, 19) for k in range(2)] + ["tick of the rational time base", "window of the rational time base"]
            + ["sixth one", "window 0", "window 1", "stufferr"]
            + ["overrun", "rxovf", "halted", "illegal", "host full", "host empty", "reserved", "written while it runs", "written while it stands still"])
    missing = [k for k in want if seen[k] < 3]
    dut._log.info(f"{ls.compared} clocks compared, {sum(seen[f'wait {i}'] for i in range(8))} events, rarest: "
                  f"{sorted((seen[k], k) for k in want)[:6]}")
    assert not missing, f"not exercised: {missing}"
