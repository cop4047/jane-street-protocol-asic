"""The hostile scenarios of tb/adversary.py on the golden model, and the controls: each of them has to fail when there is a reason to.
tb/test_adversarial.py plays them on the RTL."""
import multiprocessing
import os
import random
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tb"))
import adversary as adv  # noqa: E402
from board import run_on_model  # noqa: E402
import do_parser  # noqa: E402
import emu_model  # noqa: E402
from rules import Rule  # noqa: E402

SEEDS = int(os.environ.get("ADVERSARIAL_SEEDS", "8"))
WORKERS = min(8, max((os.cpu_count() or 1) // 2, 1))



def parallel(function, jobs):
    """In processes that are copies of this one.  Others would have to import this file, and there is one of the same name in tb/."""
    if "fork" not in multiprocessing.get_all_start_methods():
        return list(map(function, jobs))
    with ProcessPoolExecutor(WORKERS, multiprocessing.get_context("fork")) as pool:
        return list(pool.map(function, jobs))


def why(scenario, words=None):
    """The reason why it fails, or an empty text."""
    try:
        run_on_model(scenario, words)
    except Exception as e:                          # an assertion, or a device that got something it cannot make sense of
        return f"{type(e).__name__} {e}"
    return ""


def fails(scenario, words=None):
    return bool(why(scenario, words))


@pytest.mark.parametrize("kind", adv.KINDS)
def test_attacks(kind):
    results = parallel(adv.play, [(kind, seed) for seed in range(SEEDS)])
    failures = [f for _, _, f, _ in results if f]
    assert not failures, "\n".join(failures)
    assert sum(strange for *_, strange in results) <= 1 + SEEDS // 50, "mutilated frames were called good: the CRC allows 1 in 256"


def test_a_seed_always_gives_the_same_attack():
    a, b = adv.draw("malformed_do", 7), adv.draw("malformed_do", 7)
    assert (a.wave, a.expected) == (b.wave, b.expected) and a.wave != adv.draw("malformed_do", 8).wave


# ------------------------------------------------------------------ controls: too much of it has to be too much
def test_wider_bouncing_is_noticed():
    assert sum(fails(adv.NoisyEdges(500_000, .1, .7, seed)) for seed in range(10)) >= 8


def test_without_rest_after_a_storm_bytes_are_lost():
    assert sum(fails(adv.LineStorm(1_000_000, [("noise", 40)], seed, rest=0.5)) for seed in range(20)) >= 5


def learner_after(wrong, seed, **kw):
    """The learner has taken a square wave for the signal, with symbols `wrong` times as long as the bits that follow."""
    return adv.HostileLearner(12, [("square", 400 * wrong, wrong)], seed, **kw)


@pytest.mark.parametrize("wrong, never", [(2.5, {"slow": 1}), (1.1, {"dense": 0, "gaps": (1, 3)})], ids=["pauses", "gaps"])
def test_a_wrong_rate_can_stay_for_ever(wrong, never):
    """Two limits of examples/auto_uart.s that docs/FIRMWARE.md does not have.  Without pauses of eleven of its own long bits it never looks for a start bit again, so it never sees a
    wrong stop bit either.  And if its bits are 10 % too long, each gap of a bit or more looks like a stop bit."""
    for seed in range(3):
        assert not fails(learner_after(wrong, seed))
        reason = why(learner_after(wrong, seed, **never))
        assert "not found in 12 blocks" in reason, reason
        d, n = map(int, reason.rsplit(" ", 1)[1].split("/"))
        assert any(abs(d / n * ticks / 12 - wrong) < .02 for ticks in (1, 2)), reason       # still the wrong rate; two ticks per bit while it waits for a pause


def test_the_learner_begins_again_because_of_the_stop_bit():
    s = learner_after(2.5, 0)
    a = adv.asm.assemble(open(os.path.join(os.path.dirname(adv.__file__), "..", "examples", "auto_uart.s"), encoding="utf-8").read()).labels[1]["check"]
    s.words[1][a] = 0                          # nop
    assert fails(s)


@pytest.mark.parametrize("gap, least, most", [(0, -.001, .001), (.25, .02, .035), (.4, .035, .056)])
def test_pauses_are_in_the_measured_rate(gap, least, most):
    """The learner counts whole bits, so the clocks of a pause below half a bit are there and its bits are not.  A pause of g bits behind every byte makes its bit about g / 10 too long, on a
    clean line.  That still receives, but it answers with the wrong rate, and learning again would not help."""
    for seed in range(3):
        s = adv.HostileLearner(30, [("break", 60)], seed, dense=0, gaps=(gap, gap + .02 * (gap > 0)))
        e = run_on_model(s)
        assert s.pure and least <= e.th[1].pll_d / e.th[1].pll_n / 30 - 1 <= most, e.th[1].pll_d / e.th[1].pll_n


def test_with_half_a_bit_behind_every_byte_it_may_never_settle():
    """1.5 stop bits, a gap of .5, are an ordinary setting of a UART.  auto_uart.s needs whole ones, or bytes without a gap: docs/FIRMWARE.md."""
    def reason(gap, seed):
        return why(adv.HostileLearner(12.5, [("break", 60)], seed, dense=0, gaps=(gap, gap)))
    assert all("not found in 12 blocks" in reason(.45, seed) for seed in range(3))
    assert any("not found in 12 blocks" in reason(.5, seed) for seed in range(6))
    assert not any(reason(gap, seed) for gap in (0, 1) for seed in range(3))


class SpoiledLearner(adv.HostileLearner):
    wrong = 1.03
    def observe(self, e):
        super().observe(e)
        ln = e.learner
        if ln.done and ln.ok and getattr(self, "spoiled", None) != (ln.n, ln.d):
            ln.d = round(ln.d * self.wrong)
            self.spoiled = ln.n, ln.d


def test_a_clean_measurement_has_to_be_right():
    """3 % off is too little to lose a byte, and so is 2 % in the other direction.  Behind attacks that the learner cannot take for a signal the oracle has to see it all the same."""
    for attack in "break", "needles":
        assert not fails(adv.HostileLearner(30, [(attack, 100)], 0))
        for wrong in 1.03, .98:
            s = SpoiledLearner(30, [(attack, 100)], 0)
            s.wrong = wrong
            reason = why(s)
            assert "learned after the attack" in reason, reason


def stalled(job):
    source, seed = job
    s = adv.StalledHost(1_000_000, 6, (0, 2), seed, source=source)
    run_on_model(s)
    return len(s.strange)


def stalled_fails(job):
    source, begin, heads = job
    return fails(adv.StalledHost(1_000_000, 6, (0, 2), 3, source=source, begin=begin, heads=heads))


def test_a_mutilated_frame_needs_the_crc():
    """One stall mutilates one frame, and most of those have a wrong stop bit as well, so it takes many runs to see what the CRC is good for."""
    without = adv.DO_GATE.replace("bcrcz whole", "jmp whole")
    assert without != adv.DO_GATE
    strange = parallel(stalled, [(source, seed) for source in (adv.DO_GATE, without) for seed in range(24)])
    assert sum(strange[:24]) <= 1 and sum(strange[24:]) >= 5, strange


@pytest.mark.parametrize("push", ["h3:     push isr.h", "h4:     push isr.h", "h5:     push isr.h", "bad:    push x", "        push x\n        jmp hunt\nbyte:"])
def test_every_push_of_the_frames_has_to_wait(push):
    """The host stops in one byte after the other, so each push of the program finds the FIFO full in some run.  One that does not wait would tear a hole into the stream."""
    assert adv.DO_GATE.count(push) == 1
    source = adv.DO_GATE.replace(push, push.replace("push", "push.nb"))
    where = [(begin + .5, heads) for begin in range(8) for heads in range(3)]
    assert not any(parallel(stalled_fails, [(adv.DO_GATE, *w) for w in where]))
    assert any(parallel(stalled_fails, [(source, *w) for w in where]))


@pytest.mark.parametrize("name, old, new", [
    ("no stop bit check", "check:  bpl RX, start", "check:  nop"),
    ("starts at a level", "wait fall RX | thalf", "wait low RX | thalf"),
    ("no glitch check", "bph RX, start", "nop"),
])
def test_a_break_and_a_glitch_are_no_bytes(name, old, new):
    """Each of these receivers is right as long as the line is."""
    with open(os.path.join(adv.asm_dir, "uart.s"), encoding="utf-8") as f:
        text = f.read()
    assert text.count(old) == 1
    for seed in range(4):
        s = adv.LineStorm(1_000_000, [], seed)
        assert not fails(adv.LineStorm(1_000_000, [], seed))
        words = adv.asm.assemble(text.replace(old, new), defines={"RATE": 1_000_000}).words
        assert "after the storm" in why(s, words), name


@pytest.mark.parametrize("half", [.7, 1.0, 1.7, 2.4])
def test_a_manchester_signal_is_no_uart(half):
    """1.0: its halves are as long as the bits that come later, so the wrong answer would do no harm, and only the flag can tell."""
    s = adv.HostileLearner(14, [("manchester", 900, half)], 1)
    assert s.no_uart and not fails(s)
    with open(os.path.join(adv.asm_dir, "auto_uart.s"), encoding="utf-8") as f:
        text = f.read()
    assert text.count("0x10C") == 1
    reason = why(adv.HostileLearner(14, [("manchester", 900, half)], 1), adv.asm.assemble(text.replace("0x10C", "0x100")).words)
    assert "a Manchester signal is no UART" in reason, reason


@pytest.mark.parametrize("left", ["z uio2", "z uio3", "z uio4", "clrf 0", "clrf 1", "clrf 2", "clrf 3"])
def test_the_sweep_is_checked_itself(left):
    """No protocol here would miss each of the flags.  So the harness looks at what is left behind DIRTY."""
    sweep = adv.SWEEP.replace(f"{left} | ", "") if f"{left} | " in adv.SWEEP else adv.SWEEP.replace(f" | {left}", "").replace(left, "nop")
    assert left in adv.SWEEP and left not in sweep
    s = adv.draw("hot_shift", 0)
    s.sweep = adv.asm.assemble(sweep).words[1]
    assert "the sweep has left something" in why(s)


@pytest.mark.parametrize("part", ["z uio2 | z uio3", "z uio4", "clrf 0 | clrf 1 | clrf 2 | clrf 3", "pull x"])
def test_a_shift_needs_the_whole_sweep(part):
    """Stopping a thread leaves its pins, flags and FIFO alone, so the next protocol finds what the one before has left."""
    assert part in adv.SWEEP

    def attack(seed):
        if "uio2" not in part:
            return adv.draw("hot_shift", seed)
        # An I2C target pulls SDA low only for its answers, too rarely for random clocks.  So one transfer is broken off at every 12th clock from shortly before the first answer on.
        # i2c_target.s releases the bus itself when it starts; it is another protocol that finds the pins driven.
        plan = [(lambda: adv.I2cTarget(rate=1_000_000, rise=2, n_ops=2, addr=0x2A, seed="first"), 2200 + 12 * seed), (lambda: adv.SpiTarget(mode=0, half=10, frames=[16, 16], seed="second"), None)]
        return adv.HotShift(1_000_000, plan, seed)
    for seed in range(60):
        s = attack(seed)
        s.strict = False                       # the next protocol has to notice, not the harness
        s.sweep = adv.asm.assemble(adv.SWEEP.replace(part, "halt" if part == "pull x" else "nop")).words[1]
        if fails(s):
            return
    raise AssertionError(f"nobody misses {part!r}")


@pytest.mark.parametrize("limit, kind", [("LONGEST", "limit"), ("LONGEST + 2", "over")])
def test_the_limit_for_the_length_is_exact(limit, kind):
    assert "bgeu z, LONGEST + 1, bad" in adv.DO_GATE
    wrong = adv.DO_GATE.replace("bgeu z, LONGEST + 1, bad", f"bgeu z, {limit}, bad")
    assert not fails(adv.MalformedDo(1_000_000, [kind] * 4, seed=0))
    assert fails(adv.MalformedDo(1_000_000, [kind] * 4, seed=0, source=wrong))


def test_the_frame_parser_knows_a_crc():
    """The CRC-8 of docs/ISA.md, section 7, worked out as a polynomial division, its published check value, and one frame by hand.  And it is the format that toolchain/do_parser.py reads."""
    data = b"123456789"
    bits = [b >> i & 1 for b in data for i in range(7, -1, -1)] + [0] * 8
    for i in range(len(bits) - 8):             # x^8 + x^2 + x + 1
        if bits[i]:
            for k in (0, 6, 7, 8):
                bits[i + k] ^= 1
    assert adv.crc8(data) == int("".join(map(str, bits[-8:])), 2) == 0xF4
    frame = bytes(adv.do_frame(random.Random(3), [7, 8, 9]))
    (f,) = adv.Parser().feed(frame)
    assert f.payload == bytes([7, 8, 9]) and f.to_bytes() == frame and adv.LONGEST == do_parser.MAX_PAYLOAD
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


def spare(job):
    """Does nobody notice when this instruction is a nop?"""
    name, a = job
    for make in MAKERS[name]:
        s = make()
        words = [list(w) for w in s.words]
        words[1][a] = 0
        if fails(s, words):
            return False
    return True


@pytest.mark.parametrize("name", MAKERS)
def test_every_instruction_matters(name):
    source = getattr(adv, name)
    n = len(adv.asm.assemble(source).words[1])
    assert not any(fails(make()) for make in MAKERS[name]), "it has to pass as it is, or a failure means nothing"
    left = [a for a, s in enumerate(parallel(spare, [(name, a) for a in range(n)])) if s]
    text = [line.split(";")[0].split(":", 1)[-1].strip() for line in source.split("\n")]
    text = [t for t in text if t and not t.startswith(".")]
    assert {text[a] for a in left} <= set(SPARE[name]), [(a, text[a]) for a in left]


# ------------------------------------------------------------------ the race: with these mistakes some storm has to win
def raced(seed, change=None):
    """Why this race fails.  `change` breaks the chip or the receiver after it has been drawn."""
    s = adv.draw("hostile_race", seed)
    if change:
        change(s)
    return why(s)


def race_fails(job):
    name, seed = job
    with pytest.MonkeyPatch.context() as m:
        return raced(seed, lambda s: BROKEN[name](s, m))


def receiver(old, new):
    with open(os.path.join(adv.asm_dir, "race.s"), encoding="utf-8") as f:
        text = f.read()
    assert text.count(old) == 1
    return lambda s, m: setattr(s, "words", adv.asm.assemble(text.replace(old, new), defines={"AUTO": "RACE_AUTO" if s.auto else 0}).words)


BROKEN = {
    "a stop bit that is low is good": receiver("bpl ui0, stop", "nop"),
    "a wrong CRC is good": receiver("bne y, 0, wrong", "nop"),
    "a leader is never too silent": lambda s, m: m.setattr(emu_model.Race, "PATIENCE", (1 << 30, 1 << 30)),
}


def test_a_microsecond_back_behind_a_storm_is_noticed(monkeypatch):
    """The other limits for the times have a slack of three microseconds.  This one has none."""
    step = emu_model.Race.step

    def older(self, *a, **kw):
        was, before = self.head["idx"], self.head["stamp"]
        result = step(self, *a, **kw)
        if was == 3 and self.head["idx"] == 4 and self.head["flags"] & 2:
            self.head["stamp"] = before - 1 & 0xFFFF
        return result
    monkeypatch.setattr(emu_model.Race, "step", older)
    assert "is older than the frame in front of it" in raced(0)


@pytest.mark.parametrize("name", BROKEN)
def test_a_broken_race_is_noticed(name):
    assert any(parallel(race_fails, [(name, seed) for seed in range(16)])), name


# ------------------------------------------------------------------ the bridge: with these mistakes something has to leave that nobody has sent, or too little
def crossing(**changes):
    """The bridge of the model, told something else about what lane 0 has done."""
    def broken(s, m):
        step = emu_model.Bridge.step
        m.setattr(emu_model.Bridge, "step", lambda self, take, write=None, race=None: step(self, take, write, race and {**race, **{k: f(race) for k, f in changes.items()}}))
    return broken


BROKEN_BRIDGE = {
    "the CRC crosses as data": crossing(crc=lambda r: 0),
    "a bad object crosses": crossing(good=lambda r: r["good"] or r["bad"], bad=lambda r: 0),
    "a bad object stays in front of the next one": crossing(bad=lambda r: 0),
    "nothing from before the win crosses": crossing(over=lambda r: r["over"] or r["win"]),
    "what the storm has brought crosses": crossing(lead=lambda r: 1),
    "an object is one byte short": crossing(crc=lambda r: r["crc"] + 1),
}


BRIDGE_SEEDS = range(4)


def bridge_fails(job):
    """The first reason why it fails, with any of the seeds."""
    name, seeds = job
    for seed in seeds:
        with pytest.MonkeyPatch.context() as m:
            s = adv.draw("hostile_bridge", seed)
            if name:
                BROKEN_BRIDGE[name](s, m)
            if reason := why(s):
                return reason
    return ""


def test_a_broken_bridge_is_noticed():
    """And the same seeds pass with the bridge as it is."""
    good, broken = [("", [seed]) for seed in BRIDGE_SEEDS], [(name, BRIDGE_SEEDS) for name in BROKEN_BRIDGE]
    results = parallel(bridge_fails, good + broken)
    assert not any(results[:len(good)]), "it has to pass as it is, or a failure means nothing"
    assert not [name for (name, _), reason in zip(broken, results[len(good):]) if not reason.startswith("AssertionError")], "not noticed"


# ------------------------------------------------------------------ rules that nobody has checked: with these mistakes a wrong rule does harm, or outlives its race
def after_step(change):
    """The race of the model, which does something more at the end of a clock."""
    def broken(m):
        step = emu_model.Race.step

        def more(self, *a, **kw):
            result = step(self, *a, **kw)
            change(self)
            return result
        m.setattr(emu_model.Race, "step", more)
    return broken


def forgets(race):
    tried = [n.slot for n in race.lane]
    for old, new in zip(getattr(race, "tried_before", tried), tried):
        if race.on and old != new:
            race.rules.slots[old][0] = 0
    race.tried_before = tried


def renames(race):
    if race.on and race.leads[1]:
        race.rules.slots[race.lane[1].slot][1] ^= 0x100


def lives_on(race):
    """The lead of a race that was stopped is there when the next one begins."""
    if race.on:
        race.kept = (race.locked, race.leader)
        if race.cycles - getattr(race, "ended", -9) == 1 and race.before[0]:
            race.locked, race.leader = race.before
    else:
        race.before, race.ended = getattr(race, "kept", (False, 0)), race.cycles


BROKEN_RULES = {
    "a slot whose rules have failed is emptied": after_step(forgets),
    "a slot that leads gets another DO_ID": after_step(renames),
    "the lead outlives its race": after_step(lives_on),
    "an empty slot is tried": lambda m: m.setattr(emu_model.Rules, "valid", lambda self, slot: True),
}
RULE_SEEDS = (1, 5, 8, 22)                       # in the first three a wrong rule leads, in the last two an empty slot would


def rules_fail(job):
    name, seed = job
    with pytest.MonkeyPatch.context() as m:
        if name:
            BROKEN_RULES[name](m)
        s = adv.draw("hostile_rules", seed)
        return why(s), len(s.junk_frames or ())


def test_wrong_rules_do_lead_and_do_no_harm():
    """The controls.  And without a lead of a wrong rule in some of the runs the attack would be none."""
    jobs = [(name, seed) for name in ("", *BROKEN_RULES) for seed in RULE_SEEDS]
    results = dict(zip(jobs, parallel(rules_fail, jobs)))
    assert not [r for (name, _), (r, _) in results.items() if not name and r], "it has to pass as it is, or a failure means nothing"
    assert sum(frames > 0 for (name, _), (_, frames) in results.items() if not name) >= 3, "no wrong rule has ever led"
    missed = [name for name in BROKEN_RULES if not any(results[name, s][0].startswith("AssertionError") for s in RULE_SEEDS)]
    assert not missed, "not noticed"


# ------------------------------------------------------------------ rules for the sending side that nobody has checked
def sender(old, new):
    with open(os.path.join(adv.asm_dir, "bridge.s"), encoding="utf-8") as f:
        text = f.read()
    assert text.count(old) == 1, old
    return lambda s, m: s.words.__setitem__(1, adv.asm.assemble(text.replace(old, new), defines={"TO": s.to[0][0]}).words[1])


def both_lanes(race):
    """The order of the host goes to the receiver as well."""
    slot = race.lane[1].slot
    if race.on and race.solo and slot != getattr(race, "sends_by", slot):
        race.lane[0].slot = slot
    race.sends_by = slot


BROKEN_TARGET = {
    "a slot without ticks is used": sender("beq x, 0, order                 ; no ticks", "nop ; no ticks"),
    "what was left by the slot before is not looked at": sender("sget y, pll_d", "sget y, rule_d"),
    "the receiver gets the slot of the sender": lambda s, m: after_step(both_lanes)(m),
}
TARGET_SEEDS = range(12)


def target_fails(job):
    name, seed = job
    with pytest.MonkeyPatch.context() as m:
        s = adv.draw("hostile_target", seed)
        if name:
            BROKEN_TARGET[name](s, m)
        return why(s), getattr(s, "judged", 0)


def test_the_sending_side_takes_every_order():
    """The controls.  The first two are how examples/bridge.s was: a slot with a d and without an n stopped thread 1 for good.  And in most runs there have to be objects behind the last order."""
    jobs = [(name, seed) for name in ("", *BROKEN_TARGET) for seed in TARGET_SEEDS]
    results = dict(zip(jobs, parallel(target_fails, jobs)))
    assert not [r for (name, _), (r, _) in results.items() if not name and r], "it has to pass as it is, or a failure means nothing"
    assert sum(judged >= 5 for (name, _), (_, judged) in results.items() if not name) >= len(TARGET_SEEDS) * 3 / 4, "nothing was sent behind the last order"
    missed = [name for name in BROKEN_TARGET if not any(results[name, s][0].startswith("AssertionError") for s in TARGET_SEEDS)]
    assert not missed, "not noticed"


# ------------------------------------------------------------------ a host that stops: with these mistakes something outlives it
def outlives(keep):
    """What a race has left when a thread is stopped is there again when the next one begins."""
    def broken(m):
        step = emu_model.Race.step

        def more(self, run, *a, **kw):
            was = keep(self) if self.on else getattr(self, "kept", None)
            result = step(self, run, *a, **kw)
            if self.on and not getattr(self, "was_on", 0) and was:
                was(self)
            self.kept, self.was_on = was, self.on
            return result
        m.setattr(emu_model.Race, "step", more)
    return broken


def words_of_the_bridge(race):
    words = list(race.bridge.visible)
    return words and (lambda new: new.bridge.visible.extend(words))


def bytes_for_uo6(race):
    lane = race.lane[0]
    data = list(lane.valid)
    return data and (lambda new: new.lane[0].valid.extend(data))


def the_score(race):
    score = race.lane[0].score
    return score and (lambda new: setattr(new.lane[0], "score", score))


def an_object_that_waits(race):
    words = list(race.bridge.good)
    return words and (lambda new: new.bridge.good.extend(words))


def crosses_later(m):
    """A word of the life before is there again when its rules have the lane and the bridge is empty, and its bits are not those that the device sends next."""
    step = emu_model.Race.step

    def more(self, run, *a, **kw):
        b, slot, on = self.bridge, self.lane[0].slot, self.on
        if on and b.good + b.visible:
            self.old = slot, b.good + b.visible
        result = step(self, run, *a, **kw)
        if not self.on:
            self.late = getattr(self, "old", None)
        elif on and getattr(self, "late", None) and self.lane[0].slot == self.late[0] and self.leads[0] and not b.level:
            b.visible.extend((byte ^ 0x55, 1, 0) for byte, *_ in self.late[1][-1:])
            self.late = None
        return result
    m.setattr(emu_model.Race, "step", more)


def the_slot(race):
    slot = race.lane[0].slot
    return slot and (lambda new: setattr(new.lane[0], "slot", slot))


def clears(*left):
    """A stop empties the bridge but for these.  Without `cut`: these links never fill the bridge, so no object is without room.  formal/thread_bridge_props.sv and test_bridge_corners have that one."""
    def broken(m):
        clear = emu_model.Bridge.clear

        def some(self):
            kept = {k: getattr(self, k) for k in left if hasattr(self, k)}
            clear(self)
            vars(self).update(kept)
        m.setattr(emu_model.Bridge, "clear", some)
    return broken


BROKEN_STOP = {
    "a stop does not empty the bridge": clears("visible", "good", "new", "rp", "cut", "hole"),
    "the mark of a hole outlives a stop": clears("hole"),
    "an object that waits for the win outlives a stop": outlives(an_object_that_waits),
    "an object that nobody has sent crosses": crosses_later,
    "the slot outlives a stop": outlives(the_slot),
    "one thread that stops does not end the race": lambda m: m.setattr(emu_model.Race, "step", (lambda step: lambda self, run, *a, **kw: step(self, [any(run)] * 2, *a, **kw))(emu_model.Race.step)),
    "the words of the life before cross": outlives(words_of_the_bridge),
    "the bytes of the life before leave on uo6": outlives(bytes_for_uo6),
    "the score outlives a stop": outlives(the_score),
}
STOP_SEEDS = range(12)


def stop_fails(job):
    name, seed = job
    with pytest.MonkeyPatch.context() as m:
        if name:
            BROKEN_STOP[name](m)
        s = adv.draw("hostile_stop", seed)
        return why(s), getattr(s, "judged", 0), s.met


def test_nothing_outlives_a_stop():
    """The controls.  Every moment has to be met, and in most runs there have to be objects that the last life owes."""
    jobs = [("", seed) for seed in STOP_SEEDS] + [(name, seed) for name in BROKEN_STOP for seed in STOP_SEEDS[:6]]
    results = dict(zip(jobs, parallel(stop_fails, jobs)))
    sound = [r for (name, _), r in results.items() if not name]
    assert not [reason for reason, *_ in sound if reason], "it has to pass as it is, or a failure means nothing"
    assert sum(judged >= 5 for _, judged, _ in sound) >= len(STOP_SEEDS) * 3 / 4, "nothing was sent behind the last start"
    assert all(any(met[k] for *_, met in sound) for k in adv.HostileStop.MOMENTS), [met for *_, met in sound]
    missed = [name for name in BROKEN_STOP if not any(results[name, s][0].startswith("AssertionError") for s in STOP_SEEDS[:6])]
    assert not missed, "not noticed"


# ------------------------------------------------------------------ rules that are replaced while a program reads them
def once(m):
    """The easy way: the rule is written once, from word 0 on."""
    bytes_of = adv.HostileLoad.bytes_of
    m.setattr(adv.HostileLoad, "bytes_of", staticmethod(lambda slot, words: bytes_of(slot, words)[9:]))


def no_zero(m):
    """A dictionary that does not take a 0."""
    class Words(list):
        def __setitem__(self, i, v):
            if v:
                super().__setitem__(i, v)
    init = emu_model.Rules.__init__

    def more(self):
        init(self)
        self.slots = [Words(s) for s in self.slots]
    m.setattr(emu_model.Rules, "__init__", more)


BROKEN_LOAD = {
    "a rule is written once": once,
    "a slow reader believes four words": lambda m: m.setattr(adv.HostileLoad, "believes", staticmethod(lambda words: words[0] != 0)),
    "a word of 0 is not written": no_zero,
}


def load_fails(job):
    name, seed = job
    with pytest.MonkeyPatch.context() as m:
        if name:
            BROKEN_LOAD[name](m)
        s = adv.draw("hostile_load", seed)
        return why(s), s.seen


# ------------------------------------------------------------------ a device that is too fast for uo6 for a while
def report(change):
    """change(lane, its bit 3 before, its `cut` before, the report) behind every report of a lane"""
    def broken(m):
        step = emu_model.Race._report

        def more(self, n, c, *a):
            lost, cut = n.lost, n.cut
            step(self, n, c, *a)
            change(n, lost, cut, c)
        m.setattr(emu_model.Race, "_report", more)
    return broken


def refused(n, lost, cut, c):
    if n.cut:
        n.lost = lost


def pushed_out(n, lost, cut, c):
    if not n.cut:
        n.lost = lost


def never_whole(n, lost, cut, c):
    if cut and c & emu_model.Race.GOOD:
        n.cut = 1


BROKEN_BURST = {
    "a byte that finds no room is not told": report(refused),
    "a byte that is pushed out is not told": report(pushed_out),
    "a ring that has refused a byte refuses the next object": report(never_whole),
    "behind the burst the bytes come twice as fast as the table allows": lambda m: m.setattr(adv, "ENOUGH", {most: apart // 2 for most, apart in adv.ENOUGH.items()}),
}
BURST_SEEDS = (3, 5, 14, 18)


def burst_fails(job):
    name, seed = job
    with pytest.MonkeyPatch.context() as m:
        if name:
            BROKEN_BURST[name](m)
        s = adv.draw("hostile_burst", seed)
        return why(s), s.told


def test_a_burst_is_told_and_then_over():
    """The controls of `hostile_burst`.  And without bytes that are lost behind the burst, too, it would be none."""
    jobs = [(name, seed) for name in ("", *BROKEN_BURST) for seed in BURST_SEEDS]
    results = dict(zip(jobs, parallel(burst_fails, jobs)))
    assert not [reason for (name, _), (reason, _) in results.items() if not name and reason], "it has to pass as it is, or a failure means nothing"
    assert max(n for (name, _), (_, told) in results.items() if not name for n in told) >= 2, "no burst was hard enough"
    missed = [name for name in BROKEN_BURST if not any(results[name, s][0].startswith("AssertionError") for s in BURST_SEEDS)]
    assert not missed, "not noticed"


def chatty(race):
    """A leader that sends a frame for a bad report, too, although it has nothing to say."""
    for t, n in enumerate(race.lane):
        if race.leads[t] and n.errs:
            n.want = 1


def squeezed(race):
    """Every frame says that it has more than one object."""
    for n in race.lane:
        n.merged = n.want


def reopens(race):
    """A leader says again that it has won, whenever it has a bad report."""
    for t, n in enumerate(race.lane):
        if race.leads[t] and n.errs:
            n.first = 1


def unannounced(race):
    """A slot wins, and no frame says so."""
    for n in race.lane:
        n.first = 0


def nothing_to_say(job):
    change, seed = job
    with pytest.MonkeyPatch.context() as m:
        if change:
            after_step(change)(m)
        return why(adv.draw("hostile_race", seed))


def test_every_frame_has_a_reason_and_a_place():
    """The controls of `has_a_reason` and `out_of_turn` in tb/board.py: a frame without a payload is the last one of its lane or tells of a loss, and one with two objects has two bytes; and a host that opens something with bit 0 and closes
    it with bit 1 never has two open."""
    controls = {chatty: "a frame without a reason", squeezed: "a frame without a reason", reopens: "in the middle of another lead", unannounced: "in the middle of another lead"}
    jobs = [(change, seed) for change in (None, *controls) for seed in range(6)]
    results = dict(zip(jobs, parallel(nothing_to_say, jobs)))
    assert not [r for (change, _), r in results.items() if change is None and r], "it has to pass as it is, or a failure means nothing"
    for change, text in controls.items():
        assert any(text in results[change, seed] for seed in range(6)), change.__name__


def test_nobody_reads_half_a_rule():
    """The controls of `hostile_load`.  It has to meet a stop in the middle, an empty slot, and a slow reader that has words of two rules and knows it."""
    jobs = [(name, seed) for name in ("", *BROKEN_LOAD) for seed in range(8)]
    results = dict(zip(jobs, parallel(load_fails, jobs)))
    assert not [reason for (name, _), (reason, _) in results.items() if not name and reason], "it has to pass as it is, or a failure means nothing"
    seen = sum((s for (name, _), (_, s) in results.items() if not name), Counter())
    assert all(seen[k] >= 10 for k in ("stops", "empty", "torn and refused", "another rule")), seen
    missed = [name for name in BROKEN_LOAD if not any(results[name, s][0].startswith("AssertionError") for s in range(8))]
    assert not missed, "not noticed"


BROKEN_WRITERS = {
    "thread 1 reads nothing back": lambda m: m.setattr(adv.HostileWriters, "source", "\n".join(line for line in adv.CHECKED.split("\n") if "bne" not in line)),
    "it does not make the slot empty first": lambda m: m.setattr(adv.HostileWriters, "source", adv.CHECKED.replace("sput rule_d, 0", "nop").replace("bne x, 0, empty", "nop")),
}


def writers_fail(job):
    name, seed = job
    with pytest.MonkeyPatch.context() as m:
        if name:
            BROKEN_WRITERS[name](m)
        s = adv.draw("hostile_writers", seed)
        return why(s), s.seen


def test_two_writers_do_not_harm_each_other():
    """The controls of `hostile_writers`.  The two have to meet in one clock, often, or there is nothing to lose."""
    jobs = [(name, seed) for name in ("", *BROKEN_WRITERS) for seed in range(8)]
    results = dict(zip(jobs, parallel(writers_fail, jobs)))
    assert not [reason for (name, _), (reason, _) in results.items() if not name and reason], "it has to pass as it is, or a failure means nothing"
    assert all(seen["both write"] >= 5 for (name, _), (_, seen) in results.items() if not name), [dict(s) for _, s in results.values()]
    missed = [(name, s) for name in BROKEN_WRITERS for s in range(8) if "half a rule" not in results[name, s][0]]
    assert not missed, "not noticed"


def test_what_the_learner_makes_of_a_known_link():
    """It cannot see the order of the bits.  So a link whose lowest bit comes first, which a rule in the dictionary describes, can come out with its bits reversed behind a storm, from slot 7."""
    rule = Rule(20, ("clock", "data", "frame"), 4, "clocked")
    assert adv.as_learned(rule, [[0x01, 0xE4]]) == [[0x80, 0x27]]
    assert adv.as_learned(Rule(20, ("clock", "data", "frame"), 4, "clocked", bits=4, msb=True, datainv=True), [[1, 2], [3]]) == [[0xED]]
    s = in_lane(0, "lanes-3057")
    run_on_model(s)
    first = s.talks[0]
    assert s.shadowed == 1 and first.slot == 7 and first.rule.mode == "clocked" and not first.rule.msb
    assert {f.do_id for f in first.reign[1]} == {s.LEARNED}, "the verdict leaves the DO_ID of slot 7 alone"


def in_lane(uarts, name, behind=None):
    """A race with RACE_AUTO.  The signal is the same for both lanes, only the numbers of the slots are not."""
    return adv.hostile_race(random.Random(name), int(name.split("-")[1]), False, uarts, 1, behind)


def test_with_the_learner_the_uart_rules_belong_into_the_odd_slots():
    """Behind a storm the learner found a UART on a pin of a clocked link.  Its bytes are all 00, but their stop bits are good, so slot 7 keeps the lead, and the right rules, in the same lane, are never tried."""
    with pytest.raises(AssertionError, match="slot 7 has never led to the end"):
        run_on_model(in_lane(0, "hostile_race-2049", 0))
    run_on_model(in_lane(1, "hostile_race-2049", 0))


# ------------------------------------------------------------------ the data objects on their way to the host
def test_the_parser_loses_no_whole_frame():
    """Thousands of damaged captures.  A CRC of 8 bits lets something through now and then; as long as it does not, every whole frame has to be found."""
    rng, strange, damaged = random.Random(5), 0, 0
    for _ in range(3000):
        sent = [do_parser.DataObject(rng.getrandbits(8), rng.randrange(8), rng.getrandbits(8), rng.getrandbits(16), bytes(rng.choice((0xAA, 0x55, rng.getrandbits(8))) for _ in range(rng.randrange(17)))).to_bytes()
                for _ in range(8)]
        data, whole = adv.damaged_wire(rng, sent, .5)
        damaged += len(sent) - len(whole)
        strange += len(adv.judge(sent, whole, adv.parsed(rng, data)))
    assert damaged > 5000 and strange < damaged / 100, (strange, damaged)


def test_a_parser_that_skips_a_damaged_frame_is_noticed(monkeypatch):
    """The easy mistake: to go on behind the end that a damaged header has claimed."""
    def skip(self, n):
        del self.buf[:9 if n == 1 and self.buf[:2] == do_parser.SYNC else n]
    monkeypatch.setattr(do_parser.Parser, "_skip", skip)
    with pytest.raises(AssertionError, match="has cost a whole one"):
        test_the_parser_loses_no_whole_frame()


LEN_BITS = range(5 * 8, 6 * 8)                 # of the bits behind AA 55


def flipped(raw, bits):
    """The frame with these bits wrong, counted from the first one of DO_ID, highest first: the order of the CRC."""
    raw = bytearray(raw)
    for i in bits:
        raw[2 + i // 8] ^= 0x80 >> i % 8
    return bytes(raw)


def test_two_wrong_bits():
    """Every pair, in frames with 0, 8, 9 and 16 bytes of payload, and what the parser makes of them.  The polynomial repeats after 127 bits, so two errors just so far apart cancel each other, and no others do.
    Five of these pairs make a slot above 7 of it, which the parser refuses.
    A frame with up to 8 bytes of payload is too short for that.  Wrong bits in LEN are left out: they move the place where the CRC is looked for, see `len bit` above."""
    rng = random.Random(3)
    for size in (0, 8, 9, 16):
        raw = do_parser.DataObject(*(rng.getrandbits(n) for n in (8, 3, 8, 16)), bytes(rng.getrandbits(8) for _ in range(size))).to_bytes()
        n = 8 * (len(raw) - 2)
        places = [i for i in range(n) if i not in LEN_BITS]
        assert do_parser.Parser().feed(raw), "the frame as it is"
        through = {(a, b) for a in places for b in places if a < b and do_parser.Parser().feed(flipped(raw, (a, b)))}
        assert through == {(a, a + 127) for a in places if a + 127 in places and a not in range(8, 13)}
        assert len(through) == {0: 0, 8: 0, 9: 1, 16: 44}[size]


def test_an_odd_number_of_wrong_bits_and_a_short_burst():
    """1 or 3 wrong bits anywhere, and any damage within 8 bits in a row, never get through, also in the longest frame."""
    rng, raw = random.Random(4), do_parser.DataObject(0x10, 3, 1, 0x1234, bytes(range(0xA0, 0xB0))).to_bytes()
    n = 8 * (len(raw) - 2)
    bursts = [[a + i for i in range(8) if pattern >> i & 1] for a in range(n - 7) for pattern in range(1, 256, 2)]
    odd = [[i] for i in range(n)] + [rng.sample(range(n), 3) for _ in range(10_000)]
    for bits in bursts + odd:
        if not set(bits) & set(LEN_BITS):
            assert not do_parser.Parser().feed(flipped(raw, bits)), bits


def within(bits, after):
    """Every pattern of wrong data bits in a byte and the next one whose first and last one are within `bits` bit times of uo6.  The line sends the lowest bit first, and between the two bytes are a stop bit and a start bit, which are right.
    after: whether there is a next one that may be wrong."""
    for low in range(8):
        for rest in range(1 << 7 - low):
            one = (rest << 1 | 1) << low
            yield one, 0
            room = bits - (10 - low)                         # bits of the next byte
            if after and room > 0:
                for two in range(1, 1 << room):
                    yield one, two


def test_a_disturbance_of_the_wire():
    """formal/damage_props.sv: wrong bits that lie within 9 bit times of uo6 are always noticed, for a frame of any length and with a byte boundary anywhere, and of those within 10 two kinds are not.  These are neighbours on the wire.
    The CRC takes the bits of a byte the other way round, so this is not what test_an_odd_number_of_wrong_bits_and_a_short_burst says."""
    rng = random.Random(5)
    for size in (0, 1, 16):
        raw = do_parser.DataObject(0x21, 2, 1, 0x4321, bytes(rng.getrandbits(8) for _ in range(size))).to_bytes()
        for at in range(2, len(raw)):
            if at == 7:                                    # LEN
                continue
            after = at + 1 < len(raw) and at + 1 != 7
            for bits, known in ((9, set()), (10, {(0x6C, 0x03), (0xD8, 0x06)} if after else set())):
                through = set()
                for one, two in within(bits, after):
                    wrong = bytearray(raw)
                    wrong[at] ^= one
                    if two:
                        wrong[at + 1] ^= two
                    if not do_parser.crc8(wrong[2:]):       # the whole parser is slower, and has its say below
                        through.add((one, two))
                assert through == known, (size, at, bits)
                for one, two in known:
                    wrong = bytearray(raw)
                    wrong[at] ^= one
                    wrong[at + 1] ^= two
                    assert bool(do_parser.Parser().feed(bytes(wrong))) == (wrong[3] <= 7), "a slot above 7 is refused all the same"


def test_damage_is_what_it_says():
    """Every kind but the harmless ones breaks the frame, except where a CRC of 8 bits cannot know."""
    harmless = {"good", "limit", "empty", "frame in frame", "double sync"}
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
