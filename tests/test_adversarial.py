"""The hostile scenarios of tb/adversary.py on the golden model, and the controls: each of them has to fail when there is a reason to.
tb/test_adversarial.py plays them on the RTL."""
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tb"))
import adversary as adv  # noqa: E402
from board import run_on_model  # noqa: E402

SEEDS = int(os.environ.get("ADVERSARIAL_SEEDS", "8"))


def fails(scenario, words=None):
    try:
        run_on_model(scenario, words)
    except Exception:                          # an assertion, or a device that got something it cannot make sense of
        return True
    return False


@pytest.mark.parametrize("kind", adv.KINDS)
def test_attacks(kind):
    failures = [f for f in (adv.play((kind, seed))[2] for seed in range(SEEDS)) if f]
    assert not failures, "\n".join(failures)


def test_a_seed_always_gives_the_same_attack():
    a, b = adv.draw("malformed_do", 7), adv.draw("malformed_do", 7)
    assert (a.wave, a.expected) == (b.wave, b.expected) and a.wave != adv.draw("malformed_do", 8).wave


# ------------------------------------------------------------------ controls: too much of it has to be too much
def test_wider_bouncing_is_noticed():
    assert sum(fails(adv.NoisyEdges(500_000, .1, .7, seed)) for seed in range(10)) >= 8


def test_without_rest_after_a_storm_bytes_are_lost():
    assert sum(fails(adv.LineStorm(1_000_000, [("noise", 40)], seed, rest=0.5)) for seed in range(20)) >= 5


@pytest.mark.parametrize("part", ["z uio2 | z uio3", "z uio4", "clrf 0 | clrf 1", "pull x"])
def test_a_shift_needs_the_whole_sweep(part):
    """Stopping a thread leaves its pins, flags and FIFO alone, so the next protocol finds what the one before has left."""
    assert part in adv.SWEEP
    for seed in range(60):
        s = adv.draw("hot_shift", seed)
        s.sweep = adv.asm.assemble(adv.SWEEP.replace(part, "halt" if part == "pull x" else "nop")).words[1]
        if fails(s):
            return
    raise AssertionError(f"nobody misses {part!r}")


def test_the_frame_parser_knows_a_crc():
    """The check value of this CRC-8 (reflected 0x07, from 0) worked out bit by bit as a polynomial division, and one frame by hand."""
    data = b"123456789"
    bits = [b >> i & 1 for b in data for i in range(8)] + [0] * 8
    for i in range(len(bits) - 8):             # x^8 + x^2 + x + 1
        if bits[i]:
            for k in (0, 6, 7, 8):
                bits[i + k] ^= 1
    assert adv.crc8(data) == sum(b << i for i, b in enumerate(bits[-8:]))
    body = [1, 2, 3, 0, 4, 2, 0xAA, 0x55]
    too_long = [(b, 1) for b in [0xAA, 0x55, 1, 2, 3, 0, 4, adv.LONGEST + 1]]
    assert adv.do_parse(too_long + [(b, 1) for b in adv.do_frame(random.Random(0), [])])[0][1][0]      # nothing is swallowed
    assert adv.do_parse([(0xAA, 1), (0x55, 0), *((b, 1) for b in body), (adv.crc8(body), 1)])[0] == []        # 55 has a wrong stop bit
    line = [(b, 1) for b in [9, 0xAA, 0xAA, 0x55, *body, adv.crc8(body), 7]]
    assert adv.do_parse(line) == ([(True, body)], [*body, 1], 0)
    assert adv.do_parse(line[:-3])[2] == 2


# ------------------------------------------------------------------ is every instruction of the test programs needed?
SPARE = {                                      # instructions that make no difference, with the reason
    "AUTOBAUD": {
        "mov cfg, inpin(ui0)": "ui0 is pin 0, and cfg is 0 after a start",
        "wait high ui0": "`start` waits for a falling edge anyway",
    },
    "DO_GATE": {
        "mov frac, frac(60000000, RATE)": "less than one clock of 60 per bit: 0.16 bits at the last sample, and there is more room than that",
    },
}


MAKERS = {
    "AUTOBAUD": [lambda s=s: adv.draw("unknown_baud", s) for s in range(12)],
    "DO_GATE": [lambda: adv.MalformedDo(1_000_000, ["stop bit"] * 8, 12, 0),
                lambda: adv.MalformedDo(1_000_000, ["double sync"] * 6, 12, 0),
                lambda: adv.MalformedDo(1_000_000, ["crc", "empty", "double sync", "half sync", "garbage", "long len"], 60, 1),
                *(lambda s=s: adv.draw("malformed_do", s) for s in range(6))],
}


@pytest.mark.parametrize("name", MAKERS)
def test_every_instruction_matters(name):
    source = getattr(adv, name)
    n = len(adv.asm.assemble(source).words[1])
    left = []
    assert not any(fails(make()) for make in MAKERS[name]), "it has to pass as it is, or a failure means nothing"
    for a in range(n):
        for make in MAKERS[name]:
            s = make()
            words = [list(w) for w in s.words]
            words[1][a] = 0                    # nop
            if fails(s, words):
                break
        else:
            left.append(a)
    text = [line.split(";")[0].split(":", 1)[-1].strip() for line in source.split("\n")]
    text = [t for t in text if t and not t.startswith(".")]
    assert {text[a] for a in left} <= set(SPARE[name]), [(a, text[a]) for a in left]


def test_damage_is_what_it_says():
    """Every kind but the harmless ones breaks the frame, except where a CRC of 8 bits cannot know."""
    harmless = {"good", "empty", "frame in frame", "double sync"}
    rng = random.Random(1)
    accepted = {k: 0 for k in adv.DAMAGE}
    for kind in adv.DAMAGE:
        for _ in range(400):
            line = adv.do_damage(kind, rng, 40)
            frames, _, need = adv.do_parse(line)
            accepted[kind] += any(good for good, _ in frames)
            if kind in harmless:
                assert frames[-1][0] and not need
    assert all(accepted[k] == 0 for k in ("crc", "bit", "stop bit", "no sync", "half sync", "cut"))
    assert all(accepted[k] <= 12 for k in set(adv.DAMAGE) - harmless), accepted       # 1 in 256 slips through
