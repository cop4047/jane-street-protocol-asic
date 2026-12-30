"""Signal units on the golden model: the time base against whole numbers, the learner against many signals, the CRC hunter against published check values."""
import os
import random
import sys

import pytest

import asm
from emu_model import CLOCKED, CRCS, FRAME, HUNT, LEARN, PAIRS, ROLES, UNIT_D, UNIT_N, CrcHunter, Emu, Learner, pll_step

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tb"))
from signals import KINDS, Board  # noqa: E402


# ------------------------------------------------------------------ time base
@pytest.mark.parametrize("n,d", [(6, 3125), (1, 1), (3, 7), (65535, 65535), (12345, 54321), (1, 65535)])
def test_the_time_base_never_drifts(n, d):
    acc, ticks, clocks = 0, 0, 400_000
    for c in range(1, clocks + 1):
        acc, tick = pll_step(acc, n, d)
        ticks += tick
        assert ticks == c * n // d


def test_the_time_base_stands_still_without_a_period():
    assert pll_step(77, 5, 0) == (0, False)


# ------------------------------------------------------------------ learner
def verdict(wave, rest, command=1, stop=None):
    """What a new learner says about these levels: (verdict registers, clocks) or None."""
    ln, s = Learner(), [rest] * 3
    for c, level in enumerate(wave):
        ln.step(s[1] & 15, (s[1] ^ s[2]) & 15, command if c == 0 else 2 if c == stop else None)
        s = [level] + s[:2]
        if ln.done:
            return [ln.read(r) for r in (LEARN, ROLES, PAIRS, UNIT_N, UNIT_D)], c
    return None


@pytest.mark.parametrize("kind", KINDS)
def test_verdict(kind):
    least = KINDS[kind][1]
    for seed in range(int(os.environ.get("SIGNAL_SEEDS", "12"))):
        for unit in (least + .1, least * 1.37, 11.3, 24, 40.7):
            b = Board(kind, unit, seed, .3)
            v = verdict(b.waveform(), b.rest)
            assert v, (seed, unit, "not finished")
            assert not b.problems(*v[0]), (seed, unit, b.problems(*v[0]))


def test_the_frame_signal_is_found():
    """Board.problems() lets a CS# pass that rests during the window: here every one that moves has to be found."""
    found = 0
    for seed in range(20):
        b = Board("spi", 7.7, seed)
        (_, roles, *_), end = verdict(b.waveform(), b.rest)
        found += roles >> 2 * b.pins[2] & 3 == FRAME
        # within the last 128 edges of SCK there are 64 bits: a frame that begins there has to be noticed
        moved = sum(1 for t, pin in b.events if pin == b.pins[2] and end - 100 * b.unit < t < end - 20)
        assert roles >> 2 * b.pins[2] & 3 == FRAME or not moved, seed
    assert found >= 15


def test_a_busier_pin_takes_over():
    """Pin 0 begins and stops, pin 1 goes on for ever: the verdict must be about pin 1."""
    wave = [c // 6 & 1 | (c // 50 & 1) << 1 if c < 300 else (c // 50 & 1) << 1 for c in range(40_000)]
    (result, _, _, n, d), _ = verdict(wave, 0)
    assert result >> 4 & 3 == 1 and result >> 8 & 1 and abs(d / n - 50) < .1


def test_slow_signal():
    """9600 baud: the sum of clocks does not fit into 16 bits, so it is a sum of fewer symbols."""
    b = Board("uart", 6250, 1, .3)
    v, _ = verdict(b.waveform(), b.rest)
    assert not b.problems(*v) and v[4] > 1 << 14


@pytest.mark.parametrize("mask", range(1, 16))
def test_pins_that_are_not_in_the_mask_do_not_exist(mask):
    b = Board("spi", 9.3, 3)
    v = verdict(b.waveform(), b.rest, 1 | mask << 4)
    if v:
        (result, roles, pairs, *_), _ = v
        assert mask >> (result >> 4 & 3) & 1 and all(mask >> p & 1 or not roles >> 2 * p & 3 for p in range(4))
        assert result & 3 != CLOCKED or mask >> (result >> 6 & 3) & 1


def test_nothing_is_claimed_without_edges():
    v, c = verdict([5] * 500, 5, stop=400)
    assert v == [0x8000, 0, 0, 0, 0] and c == 400
    assert verdict([5] * 500, 5) is None


def test_noise_is_not_credible_and_no_pair():
    rng = random.Random(1)
    for _ in range(40):
        p = rng.uniform(.02, .3)
        level, wave = 0, []
        for _ in range(60_000):
            level ^= sum((rng.random() < p) << i for i in range(4))
            wave.append(level)
        (result, _, pairs, *_), _ = verdict(wave, 0)
        assert result & 3 == 0 and pairs == 0


def test_a_glitch_is_ignored():
    """A pulse of a single clock is not taken for the shortest symbol."""
    b = Board("uart", 20, 4)
    wave = b.waveform()
    for c in range(700, len(wave), 701):
        wave[c] ^= 1 << b.pins[0]
    (result, *_, n, d), _ = verdict(wave, b.rest)
    assert result & 0xF == 0 and abs(d / n - 20) < 3


# ------------------------------------------------------------------ CRC hunter
def lsb_first(data):
    return [b >> i & 1 for b in data for i in range(8)]


def msb_first(data):
    return [b >> i & 1 for b in data for i in range(7, -1, -1)]


CHECK = b"123456789"
# the catalogue of parametrised CRC algorithms: name, hypothesis, bit order, width, check value for "123456789"
CATALOGUE = [("CRC-5/USB", 0b0011, lsb_first, 5, 0x19), ("CRC-8/SMBUS", 0b0100, msb_first, 8, 0xF4), ("CRC-15/CAN", 0b1000, msb_first, 15, 0x059E),
             ("CRC-16/XMODEM", 0b1100, msb_first, 16, 0x31C3), ("CRC-16/IBM-3740", 0b1110, msb_first, 16, 0x29B1),
             ("CRC-16/IBM-SDLC", 0b1111, lsb_first, 16, 0x906E), ("CRC-16/GENIBUS", 0b1111, msb_first, 16, 0xD64E)]


@pytest.mark.parametrize("name,hypothesis,order,width,check", CATALOGUE)
def test_published_check_values(name, hypothesis, order, width, check):
    crc = [check >> i & 1 for i in (range(width) if order is lsb_first else range(width - 1, -1, -1))]
    h = CrcHunter()
    h.step([None, None], 4 | 16)
    for bit in order(CHECK) + crc:
        h.step([bit, 1 - bit], None)
    h.step([None, None], 2 | 16)
    assert h.read(CRCS) >> hypothesis & 1 and h.read(HUNT) >> 8 == 1
    longest = max(i for i in range(16) if h.read(CRCS) >> i & 1)
    assert h.read(HUNT) & 0x1F == 0x10 | longest


def test_an_empty_frame_is_not_judged():
    h = CrcHunter()
    for command in (4 | 16, 3 | 16, 3 | 16, 2 | 16):
        h.step([None, None], command)
    assert (h.read(CRCS), h.read(HUNT)) == (0xFFFF, 0x10 | 15)


# ------------------------------------------------------------------ instructions
def test_sget_and_sput():
    e = Emu()
    e.load(0, asm.assemble("""
        mov y, 0x1234
        sput pll_n, y
        sput pll_d, 0xABCD
        sget x, pll_n
        sget z, pll_d
        sput hunt, HUNT_ARM
        sget isr, crcs
        sget osr, hunt
        .word 0xC00F0000 | 1 << 20     ; there is no register 15
        sget pc, pll_n
        """).words[0])
    e.load(1, asm.assemble("sget x, pll_n\n halt").words[0])
    e.start(0)
    e.start(1)
    for _ in range(10):
        e.step()
    th = e.th[0]
    assert (th.x, th.z, th.isr, th.osr, th.y, th.pc) == (0x1234, 0xABCD, 0xFFFF, 0x1F, 0, 0x34)
    assert e.th[1].x == 0, "each thread has a time base of its own"
    e.stop(0)
    e.start(0)
    assert e.th[0].pll_n == 0


@pytest.mark.parametrize("line,word", [
    ("sget x, learn", 0xC0020000), ("sget uio, crcs", 0xC0F80000), ("sput pll_d, z", 0xC8010002), ("sput learn, LEARN_ARM | 3 << 4", 0xC9020031),
    ("sput hunt, HUNT_END | HUNT_START | HUNT_T1 | HUNT_ON", 0xC907001B)])
def test_encoding(line, word):
    assert asm.assemble(line).words[0] == [word]
    assert asm.assemble(asm.isa.disasm(word)).words[0] == [word]


@pytest.mark.parametrize("line,message", [
    ("sput roles, 1", "read-only"), ("sget x, nothing", "not a signal register"), ("sget pins, learn", "read-only"), ("sput pll_n, 65536", "outside"),
    ("sget x", "2 operand")])
def test_refused(line, message):
    with pytest.raises(asm.AsmError, match=message):
        asm.assemble(line)
