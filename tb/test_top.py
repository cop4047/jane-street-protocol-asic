"""The Tiny Tapeout top level, through its pins only: this file also runs on the synthesised netlist (make gates)."""
import os
import random
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer
from cocotb.utils import get_sim_time

import host
from host import CS_N, ID, IDLE, POP, PUSH, SCK, STATUS, WPROG, Host
import asm
from board import Listener, Relay, Rule, Talk, Tap, can_bits, i2c_read, i2c_write, uart_decode, words_of
from do_parser import Parser
from emu_model import Emu

GATES = os.environ.get("GATES") == "1"
TIMING = os.environ.get("TIMING") == "1"  # the routed netlist with its delays (timing.py)
CLK_PS = 16666                            # 60 MHz
SCK_8 = 4 * CLK_PS + 37                   # half a period of SCK a little slower than clk/8: the phase drifts through every position
SCK_6 = 3 * CLK_PS + 37
SCK_4 = 2 * CLK_PS + 37


async def _log_resets(dut):
    """For timing.violations()."""
    while True:
        await FallingEdge(dut.rst_n)
        dut._log.info(f"rst_n falls at {get_sim_time('ns'):.3f} ns")


async def boot(dut, half=SCK_8):
    """Power on: the outputs must be off before there is any clock."""
    dut.ena.value = 1
    dut.uio_in.value = 0
    dut.ui_in.value = IDLE
    dut.rst_n.value = 0
    dut.clk.value = 0
    await Timer(100, unit="ns")
    assert (int(dut.uo_out.value), int(dut.uio_out.value), int(dut.uio_oe.value)) == (0, 0, 0), "outputs in reset without a clock"
    Clock(dut.clk, CLK_PS, unit="ps").start()
    if TIMING:
        cocotb.start_soon(_log_resets(dut))
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)
    return Host(dut, half, CLK_PS)


def outputs(dut):
    return int(dut.uo_out.value) & 0x7F, int(dut.uio_out.value), int(dut.uio_oe.value)


async def outputs_off(dut, where=""):
    """After rst_n has fallen: all output pins go to 0, MISO too, without waiting for the clock.  With real delays that takes as long as the way through the reset tree and the output buffers."""
    for n in range(100 if TIMING else 1):
        await Timer(100 if TIMING else 1000, unit="ps")
        if outputs(dut) == (0, 0, 0) and not int(dut.uo_out.value) >> 7:
            if TIMING:
                dut._log.info(f"outputs off after {(n + 1) / 10} ns")
            return
    raise AssertionError(f"outputs in reset: {outputs(dut)} {where}")


@cocotb.test()
async def test_identity_and_status_after_reset(dut):
    h = await boot(dut)
    assert await h.command(ID, 0, [0] * 5) == (0, [0x50, 0x45, 0x04, 0x63, 0x50])
    for t in range(2):
        assert set((await h.status(t)).values()) == {0}
    assert outputs(dut) == (0, 0, 0)


@cocotb.test()
async def test_reset_goes_through_two_flip_flops(dut):
    """The reset begins at once and ends with the second clock edge, whenever the pin changes.  One flip-flop less would work here just as
    well, because nothing is metastable in a simulation: so this looks at the reset inside the chip."""
    await boot(dut)
    rng = random.Random(3)
    for _ in range(40):
        await RisingEdge(dut.clk)
        await Timer(rng.randrange(100, CLK_PS - 1100), unit="ps")
        dut.rst_n.value = 0
        await Timer(1, unit="ns")              # the cells of the netlist need some time; the next edge comes later
        assert dut.rst_s_n.value == 0, "the reset waits for the clock"
        await ClockCycles(dut.clk, rng.randrange(1, 4))
        await Timer(rng.randrange(3000 if TIMING else 100, CLK_PS - 100), unit="ps")       # with real delays the edge before needs up to 3 ns to reach the flip-flops
        dut.rst_n.value = 1
        for edge, before in (1, 0), (2, 0), (3, 1):
            await RisingEdge(dut.clk)          # the value from before the edge
            assert dut.rst_s_n.value == before, f"in front of edge {edge} after the release"


async def _part_of_the_store(dut, part):
    thread, first = part >> 2, 16 * (part & 3)
    h = await boot(dut, SCK_4)
    rng = random.Random(part)
    want = [rng.getrandbits(32) for _ in range(16)]
    await h.load(thread, [0])                                  # the dummy byte of a readback comes from word 0
    await h.load(thread, want, addr=first)
    await h.load(1 - thread, [~w & 0xFFFFFFFF for w in want[:2]], addr=first)       # the same addresses in the other bank
    await h.load(thread, [5, 6], addr=first ^ 32)                                   # and in the other half of this one
    h.half = SCK_6
    assert await h.read_program(thread, 16, addr=first) == want


for _p in range(8):                       # the netlist is slow: its 128 words are divided among eight tests that can run side by side
    async def _test(dut, part=_p):
        await _part_of_the_store(dut, part)
    globals()[f"test_program_words_{_p}"] = cocotb.test(name=f"test_program_words_{_p}", skip=not GATES)(_test)


@cocotb.test(skip=GATES)
async def test_every_program_word(dut):
    """All 128 words written and read back in one go, at the highest speed documented for each direction."""
    h = await boot(dut)
    rng = random.Random(1)
    want = [[rng.getrandbits(32) for _ in range(64)] for _ in range(2)]
    h.half = SCK_4
    for t in range(2):
        await h.load(t, want[t])
    h.half = SCK_6
    for t in range(2):
        got = await h.read_program(t, 64)
        assert got == want[t], [(i, hex(g), hex(w)) for i, (g, w) in enumerate(zip(got, want[t])) if g != w][:4]

@cocotb.test()
async def test_partial_and_wrapping_loads(dut):
    """One word in the middle, and a transaction that goes on from the last address to the first."""
    h = await boot(dut)
    rng = random.Random(2)
    await h.load(1, [0])                                       # the dummy byte of a readback comes from word 0
    a, b = [rng.getrandbits(32) for _ in range(3)], [rng.getrandbits(32) for _ in range(6)]
    await h.load(1, a, addr=16)
    await h.load(1, [a[1] ^ 0xFFFFFFFF], addr=17)
    await h.load(0, b, addr=61)
    await h.load(0, [1, 2, 3], addr=62)
    h.half = SCK_6
    assert await h.read_program(1, 3, addr=16) == [a[0], a[1] ^ 0xFFFFFFFF, a[2]]
    assert await h.read_program(0, 6, addr=61) == [b[0], 1, 2, 3, b[4], b[5]]


@cocotb.test()
async def test_a_running_thread_keeps_its_program(dut):
    """Its store has one port, which it needs in every clock.  What the host writes meanwhile is lost, and no clock of the program either: a pin that changes
    in every loop of 5 clocks goes on doing so."""
    h = await boot(dut)
    rng = random.Random(9)
    loop = asm.assemble("""
        l: tgl uo2
        nop
        nop
        nop
        jmp l""").words[0]
    rest = [rng.getrandbits(32) for _ in range(64 - len(loop))]
    other = [rng.getrandbits(32) for _ in range(64)]
    await h.load(0, loop + rest)
    await h.load(1, other)
    await h.run(1)
    level, since, on = None, 0, True

    async def pin():
        nonlocal level, since
        while on:
            await RisingEdge(dut.clk)
            now = int(dut.uo_out.value) >> 2 & 1
            assert since < 5 or now != level, "the program has lost a clock"
            assert level is None or now == level or since == 5 or not steady, f"a change after {since} clocks"
            level, since = now, 1 if now != level else since + 1
    steady = False
    watch = cocotb.start_soon(pin())
    await ClockCycles(dut.clk, 12)
    steady = True
    for i in range(3):
        h.half = SCK_4 + rng.randrange(CLK_PS)
        await h.load(0, [0xF0000000 + i] * 64)
        await h.load(1, [other[i]], addr=i)                    # the other store is free
    on = False
    await watch
    await h.run(0)
    h.half = SCK_6
    assert await h.read_program(0, 64) == loop + rest
    assert await h.read_program(1, 64) == other


@cocotb.test()
async def test_programs_survive_a_reset(dut):
    """The store has no reset (docs/ISA.md): only what a reset cuts off in the middle is lost.  One thread runs, the other one stands still, and the host is in the middle
    of a word, whose first bytes must not get into the store."""
    h = await boot(dut, SCK_4)
    rng = random.Random(10)
    for t in range(2):
        await h.load(t, [rng.getrandbits(32) for _ in range(64)])          # it runs, so every word needs a value
    h.half = SCK_6
    for n in range(2 if GATES else 6):
        first = 0 if n % 2 else rng.randrange(1, 60)
        want = [[rng.getrandbits(32) for _ in range(4)] for _ in range(2)]
        for t in range(2):
            await h.load(t, [want[t][0]])
            await h.load(t, want[t], addr=first)
        zero = [w[0] for w in want]
        await h.run(1 << (n & 1))
        await h.select()
        await h.bits(WPROG << 4 | (~n & 1))                    # to the thread that stands still
        await h.bits(first)
        await h.bits(rng.getrandbits(8), 8)
        await h.bits(rng.getrandbits(15) | 1, 8 + rng.randrange(1, 8))
        await Timer(rng.randrange(CLK_PS), unit="ps")
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, rng.randrange(3, 9))
        await Timer(rng.randrange(1, CLK_PS), unit="ps")
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 6)
        await h.deselect()
        for t in range(2):
            assert await h.read_program(t, 1) == [zero[t]], f"word 0 of thread {t}"
            assert await h.read_program(t, 4, addr=first) == want[t], f"thread {t} at {first}"


@cocotb.test()
async def test_shortest_chip_select_times(dut):
    """5 clocks from CS# to SCK and 3 clocks between transactions, at every phase of the core clock."""
    h = await boot(dut, SCK_6)
    h.lead, h.gap = 5 * CLK_PS, 3 * CLK_PS
    await h.load(1, [0xF0000000])
    await h.run(2)
    for i in range(60):
        await Timer(CLK_PS + i * CLK_PS // 60, unit="ps")
        assert await h.command(ID, i & 1, [0] * 4) == (0x30, [0x50, 0x45, 0x04, 0x63]), i
        assert (await h.command(STATUS, 1, [0]))[1] == [0xC0], i


@cocotb.test(skip=GATES)
async def test_miso_moves_two_to_three_clocks_after_sck(dut):
    """docs/HOST.md, "Speed".  A chip that is a clock slower passes everything else here: at clk / 6 there is a clock to spare, and the phases of these tests leave it unused."""
    h = await boot(dut)
    step, took = CLK_PS // 8, []
    for i in range(40):
        await h.select()
        await Timer(1 + i * CLK_PS // 40, unit="ps")
        await h.bits(ID << 4)
        for byte in (0x50, 0x45, 0x04, 0x63):
            for bit in range(7, -1, -1):
                await Timer(h.half, unit="ps")
                level = int(dut.uo_out.value) >> 7
                assert level == byte >> bit & 1
                h._pin(SCK, 1)
                left = h.half
                while left > step and bit:             # behind the last bit of a byte the next answer is loaded
                    await Timer(step, unit="ps")
                    left -= step
                    if int(dut.uo_out.value) >> 7 != level:
                        took.append((h.half - left) / CLK_PS)
                        break
                await Timer(left, unit="ps")
                h._pin(SCK, 0)
        await h.deselect()
    dut._log.info(f"MISO moves {min(took):.2f} to {max(took):.2f} clocks after SCK, {len(took)} times")
    assert len(took) == 40 * sum((b >> n ^ b >> n - 1) & 1 for b in (0x50, 0x45, 0x04, 0x63) for n in range(1, 8))
    assert 2 <= min(took) < 2.3 and 2.8 < max(took) <= 3 + step / CLK_PS


@cocotb.test()
async def test_aborted_transactions(dut):
    h = await boot(dut)
    await h.load(0, [0x11111111, 0x22222222])
    # 31 bits of a word, then CS# goes high: nothing is written; the next command starts from its first bit
    await h.select()
    for b in (WPROG << 4, 0, 0xFF, 0xFF, 0xFF):
        await h.bits(b)
    await h.bits(0x7F, 7)
    await h.deselect()
    assert await h.read_program(0, 2) == [0x11111111, 0x22222222]
    # a byte that is cut short is not pushed, and SCK without CS# does nothing
    await h.push(0, [0xAB])
    await h.select()
    await h.bits(PUSH << 4)
    await h.bits(0x55, 7)
    await h.deselect()
    await h.bits(PUSH << 4)
    await h.bits(0x55)
    assert (await h.status(0))["tx"] == 1
    # unknown commands
    for op in range(7, 16):
        await h.command(op, 0, [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF])
    s = await h.status(0)
    assert (s["tx"], s["rx"], s["flags"]) == (1, 0, 0)
    assert await h.read_program(0, 2) == [0x11111111, 0x22222222]


@cocotb.test()
async def test_sck_that_rises_with_chip_select(dut):
    """The host ends a `pop` behind its command byte, and SCK rises in the same moment as CS#, for another chip on these wires.  docs/HOST.md: a byte leaves the FIFO when the host clocks out its
    first bit, and nobody has.  Nor does an eighth bit that comes too late make a byte."""
    h = await boot(dut)

    async def both():
        h.pins |= 1 << CS_N | 1 << SCK
        h.drive()
        await Timer(h.half, unit="ps")
        h._pin(SCK, 0)
        await Timer(h.gap, unit="ps")
    await h.load(0, asm.assemble("mov x, 5\nl: push x\ndjnz x, l\nhalt").words[0])
    await h.run(1)
    for i in range(12):
        await Timer(CLK_PS + i * CLK_PS // 12, unit="ps")      # at every phase of the core clock
        await h.select()
        assert await h.bits(POP << 4) & 8, "a byte has to be waiting"
        await Timer(h.half, unit="ps")
        await both()
        assert (await h.status(0))["rx"] == 5, i
        await h.select()
        await h.bits(PUSH << 4)
        await h.bits(0x55, 7)
        await Timer(h.half, unit="ps")
        await both()
        assert (await h.status(0))["tx"] == 0, i
    assert await h.pop(0, 6) == [5, 4, 3, 2, 1, 0]


@cocotb.test()
async def test_fifos_and_the_attention_line(dut):
    """A program that returns every byte plus 1.  FIFO levels, full and empty, and MISO as the 'byte waiting' line."""
    h = await boot(dut)
    echo = asm.assemble("""
        l: pull x
        add x, x, 1
        push x
        jmp l""").words[0]
    await h.load(1, echo)
    status = await h.push(1, range(10, 20))                    # ten bytes into eight places: the last two are dropped
    assert (await h.status(1))["tx"] == 8
    assert [s >> 6 & 1 for s in status] == [0] * 8 + [1, 1], "'full' in the answers"      # each answer is from before its own byte
    assert not int(dut.uo_out.value) >> 7
    await h.run(2)
    await ClockCycles(dut.clk, 60)
    assert int(dut.uo_out.value) >> 7, "MISO must tell that bytes are waiting"
    assert (await h.status(1))["rx"] == 8 and (await h.status(0))["rx"] == 0
    assert await h.pop(0, 2) == [0, 0]                         # the other thread's FIFO is empty
    first, data = await h.command(POP, 1, [0, 0, 0])
    assert first >> 7 and data == [11, 12, 13]
    assert (await h.status(1))["rx"] == 5
    h.half = SCK_6
    assert await h.pop(1, 7) == [14, 15, 16, 17, 18, 0, 0]
    assert not int(dut.uo_out.value) >> 7
    for i in range(0, 40, 5):                                  # and a stream that goes around the FIFOs
        await h.push(1, [i, i + 1, i + 2, i + 3, i + 4])
        await ClockCycles(dut.clk, 30)
        assert await h.pop(1, 5) == [i + 1, i + 2, i + 3, i + 4, i + 5]


@cocotb.test()
async def test_no_byte_is_lost_while_the_host_polls(dut):
    """The host reads without asking for the level, while bytes arrive at every point of its transfers.  An empty FIFO answers 0 and
    must not take a byte with it that has arrived since."""
    n = 40 if GATES else 200
    h = await boot(dut, SCK_6)
    await h.load(0, asm.assemble(f"""
        mov per, 149
        tstart
        mov x, {n}
        mov y, 1
        l: wait tick
        push y
        add y, y, 1
        djnz x, l
        halt""").words[0])
    await h.run(1)
    got = await h.pop(0, n * 149 // 48 + 40)
    assert [b for b in got if b] == list(range(1, n + 1))
    assert got.count(0) > n // 2


@cocotb.test()
async def test_run_stop_and_errors(dut):
    h = await boot(dut)
    await h.load(0, asm.assemble("""
        hi uio2 | z uo3
        setf 1 | setf 3
        nop
        wait high ui1
        push.nb pc
        mov x, 8
        l: push.nb x | djnz l""".replace("push.nb x | djnz l", "push.nb x\n djnz x, l") + "\n halt").words[0])
    await h.load(1, [0xF0000000])
    await h.run(3)
    s = await h.status(0)
    assert (s["halted"], s["flags"], s["pc"]) == (0, 0b1010, 3)
    s = await h.status(1)
    assert (s["halted"], s["illegal"], s["pc"]) == (1, 1, 0)
    assert outputs(dut) == (8, 4, 4)
    first, _ = await h.command(STATUS)
    assert first == 0b0011_0000                                # thread 1: halted, error
    h.set_user(2)
    await ClockCycles(dut.clk, 60)
    s = await h.status(0)
    assert (s["halted"], s["rxovf"], s["rx"], s["pc"]) == (1, 1, 8, 8)
    assert await h.pop(0, 8) == [4, 8, 7, 6, 5, 4, 3, 2]
    await h.run(1)                                             # stop thread 1; thread 0 was running already: no restart
    assert (await h.status(1))["illegal"] == 0
    assert (await h.status(0))["halted"] == 1
    await h.command(host.RUN, 0, [0, 1])                       # restart in one transaction
    s = await h.status(0)
    assert (s["halted"], s["rx"]) == (1, 8)
    # "halted" and "error" of the status byte do not mean the same, and neither is that of the other thread: both threads in each of four states.  Elsewhere whoever halts has an error, too
    states = {"halt": 0b10, ".word 0xF0000000": 0b11, "mov x, 9\n l: push.nb x\n djnz x, l\n e: jmp e": 0b01, "mov per, 4\n tstart\n e: jmp e": 0b01}
    for one, bits_1 in states.items():
        await h.run(0)
        await h.load(1, asm.assemble(one).words[0])
        for zero, bits_0 in states.items():
            await h.run(0)
            await h.load(0, asm.assemble(zero).words[0])
            await h.run(3)
            await ClockCycles(dut.clk, 60)
            first, _ = await h.command(STATUS)
            assert first & 0x33 == bits_1 << 4 | bits_0, (one, zero, f"{first:08b}")
    dut.rst_n.value = 0                                        # reset in the middle: outputs off at once
    await outputs_off(dut)


@cocotb.test()
async def test_waveform_is_that_of_the_model(dut):
    """A UART transmitter and its receiver, loaded over SPI: received bytes, and every output pin in every clock as in the model."""
    src = """
        .thread 0
        .equ TX uo0
        hi TX
        mov per, 8
        mov frac, 173                   ; 60 MHz / 6.92 Mbaud
        tstart
next:   pull osr
        mov x, 8
        tclr | clrerr
        wait tick | lo TX | hi uio5
bit:    wait tick | out TX | djnz bit
        wait tick | hi TX | z uio5
        wait tick
        jmp next
        .thread 1
        mov cfg, inpin(ui0)
        mov per, 8
        mov frac, 173
start:  wait fall ui0 | thalf | setf 0
        wait tick
        bph ui0, start
        mov x, 8
bit:    wait tick | in | tgl uo1 | djnz bit
        wait tick
        push isr.h
        jmp start"""
    prog = asm.assemble(src)
    h = await boot(dut)
    text = b"Hi, IHP!"
    for t in range(2):
        await h.load(t, prog.words[t])
    await h.push(0, text)

    trace, n = [], 1100

    async def monitor():                                       # also the wire from uo0 to ui0
        while len(trace) < 20000:
            await RisingEdge(dut.clk)
            trace.append(outputs(dut))
            if TIMING:                                         # the clock needs more than 1 ns from its pin to the flip-flops: a change at the edge would still be seen by this edge
                await FallingEdge(dut.clk)
            h.set_user(trace[-1][0] & 1)
    m = cocotb.start_soon(monitor())
    await h.run(3)
    await ClockCycles(dut.clk, n + 100)
    m.cancel()
    assert await h.pop(1, len(text)) == list(text)

    e = Emu()
    for t in range(2):
        e.load(t, prog.words[t])
    for b in text:
        e.host_push(0, b)
    for _ in range(4):
        e.step()
    e.start(0)
    e.start(1)
    model, wire = [], 0
    for _ in range(n):
        out = (e.uo_out & 0x7F, e.uio_out, e.uio_oe)
        model.append(out)
        e.step(ui_in=wire | IDLE, uio_in=0)                    # the RTL sees the level that the monitor has set after the edge before
        wire = out[0] & 1
    start = next(i for i, v in enumerate(trace) if v != trace[0])
    first = next(i for i, v in enumerate(model) if v != model[0])
    got, want = trace[start:start + n - first], model[first:]
    diff = [(i, g, w) for i, (g, w) in enumerate(zip(got, want)) if g != w]
    assert len(got) == len(want) and not diff, f"{len(diff)} clocks differ, first {diff[:3]}"
    assert len(set(want)) >= 6


# ------------------------------------------------------------------ the programs of examples/, wired to each other outside the chip
async def _examples(dut, programs, wires, push, want, clocks):
    """Loads the programs over SPI, runs them for that many clocks and pops the results.  Then the model gets the inputs that the chip has
    had, and its pins have to be the same in every clock."""
    words = [[], []]
    for name, defines in programs:
        words = [a or b for a, b in zip(words, words_of(name, defines))]
    words = [w or [0xB0000020] for w in words]                   # halt: the store of a thread without a program is not initialised
    h = await boot(dut, SCK_4)
    ins, outs = [], []

    async def board():
        while True:
            await FallingEdge(dut.clk)
            outs.append(outputs(dut))
            ui, uio = wires(*outs[-1])
            h.set_user(ui)
            dut.uio_in.value = uio
            ins.append((ui & 0x1F | IDLE, uio))
    b = cocotb.start_soon(board())
    for t in range(2):
        await h.load(t, words[t])
        await h.push(t, push[t])
    h.half = SCK_6
    first_out = len(outs)
    await h.run(3)
    await ClockCycles(dut.clk, clocks)
    b.cancel()
    for t in range(2):
        assert (await h.status(t))["rx"] == len(want[t])
        got = await h.pop(t, len(want[t]))
        assert got == want[t], (t, got, want[t])

    def model(skip):
        """Pins of the model if the threads start in clock `skip` of the recording."""
        e = Emu()
        for t in range(2):
            e.load(t, words[t])
            for v in push[t]:
                e.host_push(t, v)
        for i in ins[skip - 4:skip]:
            e.step(*i)
        for t in range(2):
            e.start(t)
        trace = []
        for i in ins[skip:]:
            trace.append((e.uo_out & 0x7F, e.uio_out, e.uio_oe))
            e.step(*i)
        return trace, e
    change = next(i for i in range(first_out, len(outs)) if outs[i] != outs[first_out])
    trace, _ = model(first_out)
    skip = change - next(i for i, v in enumerate(trace) if v != trace[0])      # nothing depends on the inputs until then
    trace, e = model(skip)
    diff = [(i, g, w) for i, (g, w) in enumerate(zip(outs[skip:], trace, strict=True)) if g != w]
    assert not diff, f"{len(diff)} of {len(trace)} clocks differ, first {diff[:3]}"
    assert [list(e.rx[t].q) for t in range(2)] == want and len(trace) >= clocks
    dut._log.info(f"{len(trace)} clocks compared, {len(set(trace))} different states of the pins")


@cocotb.test()
async def test_example_uart(dut):
    text = [0x4A, 0x00, 0xFF, 0x53]
    await _examples(dut, [("uart.s", {"RATE": 5_000_000})], lambda uo, uio, oe: (uo & 1, 0xFF), [text, []], [[], text], 700)


async def _example_spi(dut, mode):
    d = {"CPOL": mode >> 1, "CPHA": mode & 1}
    a, b = [0x81, 0x3C, 0xF5], [0x1E, 0xD3, 0x70]
    await _examples(dut, [("spi_controller.s", {"RATE": 3_750_000, **d}), ("spi_target.s", d)],
                    lambda uo, uio, oe: ((uo & 7) << 1 | (uio >> 4 & 1 if oe >> 4 & 1 else 1), 0xFF), [[3] + a, b], [b, a], 600)


@cocotb.test()
async def test_example_spi_mode_0(dut):
    await _example_spi(dut, 0)


@cocotb.test()
async def test_example_spi_mode_1(dut):
    await _example_spi(dut, 1)


@cocotb.test()
async def test_example_spi_mode_2(dut):
    await _example_spi(dut, 2)


@cocotb.test()
async def test_example_spi_mode_3(dut):
    await _example_spi(dut, 3)


@cocotb.test()
async def test_example_ethernet(dut):
    """The transmit pair on the receive pin: a frame of four bytes comes back with its FCS."""
    data = [0x00, 0xFF, 0xA5, 0x1E]
    await _examples(dut, [("ethernet.s", {})], lambda uo, uio, oe: (uo & 1, 0xFF), [[4, 0] + data, []],
                    [[], data + list(zlib.crc32(bytes(data)).to_bytes(4, "little"))], 1500)


@cocotb.test()
async def test_example_usb(dut):
    """Both threads on one bus.  The receiver starts in the middle of an ACK, so it reports the token after it, which has stuffed bits."""
    def bus(uo, uio, oe):
        assert oe & 3 in (0, 3)
        return 0, 0xFC | (uio & 3 if oe & 3 else 1)
    await _examples(dut, [("usb_ls.s", {})], bus, [[1, 0xD2, 3, 0x69, 0xFF, 0x07], []], [[], [1, 0x69, 1, 0xFF, 1, 0x47, 2]], 3400)


@cocotb.test()
async def test_example_i2c(dut):
    def bus(uo, uio, oe):
        assert not uio & oe, "a pin drives the bus high"
        sda, scl = not oe & 5, not oe & 10
        return 0, 0xF0 | scl << 3 | sda << 2 | scl << 1 | sda
    await _examples(dut, [("i2c_controller.s", {"RATE": 1_000_000}), ("i2c_target.s", {})], bus,
                    [i2c_write(0x42, [0xA7]) + i2c_read(0x42, 1), [0x5C]], [[0x84, 0, 0xA7, 0, 0x85, 0, 0x5C, 1], [0xA7]], 3400)


@cocotb.test()
async def test_example_race(dut):
    """The host fills the dictionary with rules.s and starts race.s.  A UART talks, then an SPI controller on the same pins; what they said leaves the chip on uo6."""
    bit, rng = 6, random.Random(7)
    rules = {2: Rule(16.3, ("data",), 0x21), 5: Rule(8.1, ("clock", "data", "frame"), 0x35, "clocked", msb=True, clkinv=True)}
    uart, spi = [[rng.getrandbits(8)] for _ in range(14)], [[rng.getrandbits(8) for _ in range(4)] for _ in range(9)]
    first = Talk(rng, rules[2], uart, 20)
    second = Talk(rng, rules[5], spi, first.end + 300)
    events = sorted(first.out + second.out)
    h = await boot(dut, SCK_4)
    await h.load(0, words_of("rules.s", {"BIT": bit})[0])
    await h.run(1)
    for slot, rule in rules.items():
        await h.push(0, rule.to_bytes(slot)[:5])
        await h.push(0, rule.to_bytes(slot)[5:])
    await ClockCycles(dut.clk, 60)
    h.half = SCK_6
    assert (await h.status(0))["tx"] == 0
    h.half = SCK_4
    await h.run(0)
    for t, words in enumerate(words_of("race.s")):
        await h.load(t, words)
    assert not outputs(dut)[0]
    await h.run(3)
    line, levels = [], [1, 1, 1, 0]
    for c in range(int(second.end) + 45 * 10 * bit):
        await FallingEdge(dut.clk)
        line.append(int(dut.uo_out.value) >> 6 & 1)
        while events and events[0][0] < c + 1:
            _, pin, v = events.pop(0)
            levels[pin] = v
        h.set_user(sum(v << i for i, v in enumerate(levels)))
    got, _ = uart_decode(line[line.index(1):], bit)
    parser = Parser()
    frames = parser.feed(bytes(got))
    assert not (parser.skipped or parser.damaged or parser.buf)
    ids = [f.do_id for f in frames]
    assert ids == sorted(ids) and [f.do_id for f in frames if f.won] == [0x21, 0x35], ids
    data = {i: b"".join(f.payload for f in frames if f.do_id == i) for i in (0x21, 0x35)}
    want = bytes(b for word in uart for b in word), bytes(b for frame in spi for b in frame)
    assert data[0x21].startswith(want[0]), (data, want)          # what the UART makes of the SPI signal may follow
    assert data[0x35] and want[1].endswith(data[0x35]) and len(data[0x35]) >= 20, (data, want)
    for f in frames:
        assert (f.slot, f.mode, f.lane, f.lost) == ((2, "single", 0, False) if f.do_id == 0x21 else (5, "clocked", 1, f.lost and f.won))
    dut._log.info("\n".join(map(str, frames)))


@cocotb.test()
async def test_example_can(dut):
    """Both threads on a bus without anybody else: the frame comes back, and nobody has acknowledged it."""
    bits = can_bits(0x7C3)                                       # five ones in the identifier: there are stuffed bits
    data = [int("".join(map(str, r)), 2) for r in (bits[:3] + [0] * 5, bits[3:11], bits[11:])]
    back = [int("".join(map(str, r)), 2) for r in (bits[:6], bits[6:14], bits[11:])]
    await _examples(dut, [("can_bus.s", {"RATE": 1_000_000})], lambda uo, uio, oe: (0xFE | uo & 1, 0xFF), [[19] + data, []], [[1], [1, back[0], 1, back[1], 1, back[2], 2]], 3600)


@cocotb.test()
async def test_example_jtag(dut):
    """The controller reads half of the IDCODE of the TAP."""
    tms = [0, 1, 0, 0] + [0] * 12
    tap, got = Tap(), []
    for m in tms:
        got.append(1 if tap.tdo is None else tap.tdo)
        tap.rise(m, 1)
        tap.fall()
    want = [sum(v << k for k, v in enumerate(got[i:i + 8])) for i in (0, 8)]
    assert want[0] == 0xDF and want[1] == 0x00, [hex(w) for w in want]
    await _examples(dut, [("jtag_tap.s", {"RATE": 2_000_000})], lambda uo, uio, oe: ((uo & 7) << 1 | (uio >> 4 & 1 if oe >> 4 & 1 else 1), 0xFF),
                    [[8, 0b0010, 0xFF, 8, 0, 0xFF], []], [want, []], 700)


@cocotb.test()
async def test_example_ps2(dut):
    """Nobody is there: the host is told so.  The program takes the clock for a slow one, so that its 15 ms are short."""
    await _examples(dut, [("ps2_host.s", {"CLK": 200_000})], lambda uo, uio, oe: (0xFF, 0xFC | ~oe & 3), [[0xED], []], [[4, 0xED], []], 3600)


@cocotb.test()
async def test_example_relay(dut):
    """No host: frames go in, and come out with a time and a new CRC."""
    s = Relay([("good", 5), ("crc", 3), ("good", 2)], half=9, gap=600, seed=1)
    h = await boot(dut, SCK_4)
    for t, words in enumerate(s.words):
        await h.load(t, words)
    h.set_user(s.idle[0])
    await h.run(3)
    s.line = [5] * 40
    for _ in range(20_000):                    # a chip that never gets there has failed; it must not hang the test
        if int(dut.uo_out.value) & 7 == 5:
            break
        await FallingEdge(dut.clk)
    else:
        raise AssertionError("the program never drives the idle line")
    while not s.finished():
        assert s.c < 200_000, "the relay does not come to an end"
        await FallingEdge(dut.clk)
        uo, uio, oe = outputs(dut)
        h.set_user(s.wires(uo, uio, oe)[0])
        s.c += 1
    s.line = s.line[40:]
    h.half = SCK_6
    assert (await h.status(0))["rx"] == (await h.status(1))["rx"] == 0

    class Nothing:
        class race:
            class bridge:
                level = 0
    s.check(Nothing)


@cocotb.test()
async def test_example_bridge(dut):
    """The host fills the dictionary, starts both programs and does nothing any more: what a UART says leaves uo0 to uo2 as frames of a clocked link."""
    bit, rng = 6, random.Random(8)
    rules = {0: Rule(16.3, ("data",), 0x21), 1: Rule(5, ("data", "clock", "frame"), 0x35, "clocked", msb=True, clkinv=True)}
    said = [[rng.getrandbits(8)] for _ in range(24)]
    talk = Talk(rng, rules[0], said, 20)
    events = sorted(talk.out)
    h = await boot(dut, SCK_4)
    await h.load(0, words_of("rules.s", {"BIT": bit})[0])
    await h.run(1)
    for slot, rule in rules.items():
        await h.push(0, rule.to_bytes(slot)[:5])
        await h.push(0, rule.to_bytes(slot)[5:])
    await ClockCycles(dut.clk, 60)
    h.half = SCK_6
    assert (await h.status(0))["tx"] == 0
    h.half = SCK_4
    await h.run(0)
    await h.load(0, words_of("race.s", {"BRIDGE": 1})[0])
    await h.load(1, words_of("bridge.s", {"TO": 1})[1])
    await h.run(3)
    lines, levels = [], [1, 1, 1, 0]
    for c in range(int(talk.end) + 2500):
        await FallingEdge(dut.clk)
        lines.append(int(dut.uo_out.value) & 15)
        while events and events[0][0] < c + 1:
            _, pin, v = events.pop(0)
            levels[pin] = v
        h.set_user(sum(v << i for i, v in enumerate(levels)))
    got = [data for _, _, data in Listener(rules[1]).decode(lines[60:])]
    assert len(got) >= len(said) - 9 and got == said[len(said) - len(got):], (got, said)
