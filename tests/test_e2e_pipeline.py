"""From the pins of the RTL to the three programs that read its data objects: toolchain/do_parser.py, scripts/demo_cli.py and tools/protocol_visualizer.py.

The other tests of these programs take their bytes from model/emu_model.py, and the tests of the RTL in tb/ have the parser only.  Here the files of src/ run in Icarus (tb/pipe.v), a host loads the programs and the rules over SPI, devices
talk on ui0 to ui3, and what the three programs get is what uo6 has done.  The model never stands in for the chip: `Rtl` takes the place
of the chip of the demo, which then judges the RTL by its own rules, all of them.  Two of these are about the words of a rule, and there the demo asks the model what they mean to a receiver: `ends` and `twins`.  The visualizer has the learner of the model.
"""
import contextlib
import io
import json
import os
import random
import re
import shutil
import subprocess
import sys
from collections import deque
from dataclasses import replace

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import asm  # noqa: E402
import demo_cli  # noqa: E402
import do_parser  # noqa: E402
from board import Listener, Talk, bridge_rules, in_order, textbook_crc, uart_decode, words_of  # noqa: E402
from do_parser import Parser  # noqa: E402
from rules import Rule  # noqa: E402
from signals import Board  # noqa: E402

pytestmark = pytest.mark.skipif(not (shutil.which("iverilog") and shutil.which("vvp")), reason="needs Icarus Verilog")

STATUS, WPROG, PUSH, POP, RUN = 0, 1, 3, 4, 5           # docs/HOST.md
SCK, MOSI, CS_N = 0x20, 0x40, 0x80
HALF = 4                                                # clocks: SCK is clk / 8
BIT = demo_cli.BAUD
TURN = 60 * 65536                                       # clocks until TS begins again


def build(work, *change):
    """The chip, or one with a mistake: (file, old, new)."""
    sources = []
    for name in sorted(f for f in os.listdir(os.path.join(ROOT, "src")) if f.endswith(".sv") or f == "tt_um_cop4047_proto_emu.v"):
        path = os.path.join(ROOT, "src", name)
        if change and change[0] == name:
            with open(path, encoding="utf-8") as f:
                text = f.read()
            assert text.count(change[1]) == 1, change
            path = os.path.join(work, name)
            with open(path, "w", encoding="utf-8") as f:
                f.write(text.replace(*change[1:]))
        sources.append(path)
    assert not change or os.path.join(work, change[0]) in sources
    sources += [os.path.join(ROOT, "tb", "ihp", f) for f in ("RM_IHPSG13_1P_core_behavioral.v", "RM_IHPSG13_1P_64x16_c2.v")]
    out = os.path.join(work, "chip.vvp")
    subprocess.run(["iverilog", "-g2012", "-DFUNCTIONAL", "-s", "pipe", "-o", out, *sources, os.path.join(ROOT, "tb", "pipe.v")], check=True, capture_output=True, text=True)
    return out


class Pins:
    """What the demo asks its chip for besides the pins, answered by the host link."""

    def __init__(self, chip):
        self.chip, self.mask = chip, 0
        self.tx = [Level(chip, t) for t in range(2)]

    def stop(self, t):
        self.mask &= ~(1 << t)

    def start(self, t):
        self.mask |= 1 << t

    def load(self, t, words):
        self.chip.settle()
        assert not self.chip.running >> t & 1, "its program store belongs to the thread"
        self.chip.command(WPROG, t, [0] + [w >> s & 0xFF for w in words for s in (24, 16, 8, 0)])


class Level:
    def __init__(self, chip, t):
        self.chip, self.t = chip, t

    empty = property(lambda s: s.chip.status(s.t)["tx"] == 0)


class Rtl(demo_cli.Chip):
    """demo_cli.Chip with the RTL behind it, through its pins.  Only `step` and `until` are new; a transaction of the host takes its time, so a step can be longer than it was asked for."""

    def __init__(self, program, *plusargs):
        super().__init__()
        self.e, self.running = Pins(self), 0                                    # no model from here on
        self.racing, self.miso, self.sent, self.pins = False, 0, 0, CS_N
        self.out = []                                                           # uo3 to uo0 in the clocks of uo6
        self.sim = subprocess.Popen(["vvp", "-n", program, *plusargs], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1 << 16)
        self.play([(10, CS_N)])                                                 # the reset goes through two flip-flops

    def close(self):
        self.sim.stdin.close()
        rest = self.sim.stdout.read()
        self.sim.stdout.close()
        assert self.sim.wait(60) == 0 and not rest, rest

    # ------------------------------------------------------------------ the pipe
    def play(self, phases):
        """[(clocks, ui[7:5])], and the devices on ui[3:0] go on meanwhile.  Returns uo7 at the end of each phase."""
        orders, ends = [], []
        for n, pins in phases:
            end = self.c + n
            while self.c < end:
                while self.events and self.events[0][0] <= self.c:
                    _, pin, level = self.events.popleft()
                    self.levels[pin] = level
                until = end
                if self.events:                                                 # the next clock that begins at or behind the change
                    until = min(end, max(self.c + 1, int(-(-self.events[0][0] // 1))))
                orders.append(f"{until - self.c} {pins | 0x10 | sum(v << i for i, v in enumerate(self.levels)):02x}\n")
                self.c = until
            ends.append(self.c)
        seen = self.c - sum(n for n, _ in phases)
        ends, miso = deque(ends), []
        for i in range(0, len(orders), 1000):                                   # what the pipe can hold, so neither side waits for the other
            self.sim.stdin.write("".join(orders[i:i + 1000]) + "0 0\n")
            self.sim.stdin.flush()
            while (line := self.sim.stdout.readline()) != ".\n":
                if line.startswith("VCD info: "):
                    continue
                m = re.fullmatch(r"(\d+) ([0-3]) ([0-9a-f]{2})\n", line)        # an x is no level
                assert m, f"the simulator says {line!r}"
                n, drain, uo = int(m[1]), int(m[2]), int(m[3], 16)
                seen += n
                while ends and ends[0] <= seen:
                    miso.append(uo >> 7)
                    ends.popleft()
                if self.racing:
                    self.uo6.extend([uo >> 6 & 1] * n)
                    self.out.extend([uo & 15] * n)
                if drain or self.waiting:
                    for _ in range(n):
                        self.watch([bool(drain & 1), bool(drain & 2)])
        assert seen == self.c and not ends
        self.miso = miso[-1]
        return miso

    def sleep(self, clocks):
        """So many clocks without a race, in no time: 65 ms would take the simulator minutes.  test_to_sleep_is_to_wait compares it with the real thing."""
        assert not self.running and not self.events and clocks > 0
        self.sim.stdin.write(f"{-clocks} 0\n0 0\n")
        self.sim.stdin.flush()
        assert self.sim.stdout.readline() == ".\n"
        self.c += clocks
        if not self.uo6:
            self.race_at = self.c

    def command(self, op, thread=0, data=()):
        """One SPI transaction, mode 0: what came back with each byte, sampled at the rising edge."""
        phases = [(5, 0)]
        for bit in (b >> i & 1 for b in (op << 4 | thread, *data) for i in range(7, -1, -1)):
            phases += [(HALF, bit * MOSI), (HALF, bit * MOSI | SCK)]
        miso = self.play([*phases, (HALF, 0), (8, CS_N)])[1:-2:2]
        return [int("".join(map(str, miso[i:i + 8])), 2) for i in range(0, len(miso), 8)][1:]

    def status(self, t):
        self.settle()
        flags, rx, tx, _ = self.command(STATUS, t, [0] * 4)
        return {"error": flags >> 5, "rx": rx, "tx": tx}                        # halted, illegal, rxovf.  Not overrun: docs/ISA.md sets it for a tick that nobody wanted, too, and a receiver that waits for a start bit wants none

    # ------------------------------------------------------------------ what the demo calls
    def settle(self):
        """Threads that were started together start in the same clock: one byte has both run bits."""
        if self.running != self.e.mask:
            self.running = self.e.mask
            self.command(RUN, 0, [self.running])

    def load(self, name, defines=None):
        super().load(name, defines)
        if name == "race.s":
            self.racing, self.race_at = True, self.c                            # uo6[0] is the next clock

    def step(self, n=1):
        end = self.c + n
        self.settle()
        for t in range(2):
            while self.to_chip[t]:
                room = 8 - self.status(t)["tx"]
                if room:
                    self.command(PUSH, t, [self.to_chip[t].popleft() for _ in range(min(room, len(self.to_chip[t])))])
        if self.miso:                                                           # CS# is high: a byte is waiting
            for t in range(2):
                self.from_chip[t] += self.command(POP, t, [0] * n) if (n := self.status(t)["rx"]) else []
        if self.c < end:
            self.play([(end - self.c, CS_N)])

    def until(self, what, limit):
        """The limits of the demo are for a host that has a byte in one clock.  One byte over SPI takes 64, and the question whether there is one 340."""
        end = self.c + 400 * limit
        while not what() and self.c < end:
            self.step(16)
        return bool(what())


@pytest.fixture(scope="module")
def chip(tmp_path_factory):
    return build(str(tmp_path_factory.mktemp("rtl")))


def run(*command):
    r = subprocess.run([sys.executable, *command], cwd=ROOT, capture_output=True, text=True, encoding="utf-8")
    assert r.returncode == 0, r.stderr[-3000:]
    return r


def the_same_frames(frames, seen):
    """What tools/protocol_visualizer.py has found, field by field, against the parser."""
    assert len(frames) == len(seen)
    for f, v in zip(frames, seen):
        assert (f.do_id, f.slot, f.lane, f.mode, f.flags, f.ts, f.time, f.payload.hex(" "), f.to_bytes().hex(" ")) == \
               (v["do_id"], v["slot"], v["lane"], v["mode"], v["flags_raw"], v["ts_raw"], v["time_us"], v["payload_hex"], v["wire_hex"])


# ------------------------------------------------------------------ the whole demo on the RTL
def test_the_demo_judges_the_rtl(chip, tmp_path, monkeypatch, capsys):
    """Eight rules over SPI, four devices one after the other, the last one by a rule that is in no slot.  Every check of scripts/demo_cli.py has to pass, and its capture goes through the command lines of the other two."""
    made, talks = [], []

    class Seen(Rtl):
        def load(self, name, defines=None):
            super().load(name, defines)
            if name == "race.s":                                                # the chip has run for a while, so TS overflows in the middle of the demo
                self.sleep(TURN - 60 * 5000 - self.c)

        def attach(self, some):
            talks.extend(some)
            super().attach(some)
    monkeypatch.setattr(demo_cli, "Chip", lambda: made.append(Seen(chip)) or made[-1])
    wire, page, report = (str(tmp_path / name) for name in ("uo6.bin", "report.html", "report.json"))
    code = demo_cli.main(["stream", "--json", "--capture", wire])
    said = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    (rtl,) = made
    rtl.close()
    assert code == 0 and not [x for x in said if x.get("ok") is False]
    assert {x["kind"] for x in said} >= {"object", "frame", "times", "ages", "bare", "leads", "waits", "totals", "device", "learned", "result"}, "a check is missing"

    with open(wire, "rb") as f:
        data = f.read()
    parser = Parser()
    frames = parser.feed(data)
    assert len(frames) > 50 and not (parser.skipped or parser.damaged or parser.buf)
    assert [a.ts > b.ts for a, b in zip(frames, frames[1:])].count(True) == 1 and frames[0].time < 65536 < frames[-1].time, "TS has not overflowed"
    (totals,) = (x for x in said if x["kind"] == "totals")
    assert (totals["frames"], totals["bytes"]) == (len(frames), len(data))

    parsed = run("toolchain/do_parser.py", "--json", wire)
    assert [json.loads(line) for line in parsed.stdout.splitlines()] == [f.as_dict() for f in frames]
    assert "0 bytes outside of frames, 0 damaged frames" in parsed.stderr

    run("tools/protocol_visualizer.py", "analyze", wire, "--json-out", report, "--html", page, "--streams")
    with open(report, encoding="utf-8") as f:
        seen = json.load(f)
    the_same_frames(frames, seen["frames"])
    assert (seen["summary"]["skipped_bytes"], seen["summary"]["damaged_frames"], seen["summary"]["trailing_bytes"]) == (0, 0, 0)
    assert os.path.getsize(page) > 10_000

    # and in the report there is what the devices have said: of each the last quarter at least, as the demo asks
    streams = {x["slot"]: bytes.fromhex(x["payload_hex"]) for x in seen["streams"]}
    for slot, talk in zip((1, 0, 2, demo_cli.SLOT_LEARNED), talks, strict=True):
        sent = bytes(b for o in talk.objects for b in o)
        assert sent[-(len(sent) // 4):] in streams[slot], slot


# ------------------------------------------------------------------ the other two parts of the demo: the learner and the dictionary
class Turns(Rtl):
    """These two parts count on a host that has a byte in one clock.  Behind SPI it takes 64, so 32 of their clocks are one turn here, however long that is: up to four bytes for each thread, and then everything that it has to say.
    `stream` sends all at once, but a thread that waits for room meanwhile sees nothing of what the other one does."""

    def step(self, n=1):
        for _ in range(-(-n // 32)):
            later = [[q.pop() for _ in range(len(q) - 4)][::-1] for q in self.to_chip]
            super().step(16)
            for q, more in zip(self.to_chip, later):
                q.extend(more)

    def until(self, what, limit):
        return super().until(what, min(limit, 2_500))                           # a chip with a mistake may never answer.  The right one does so within 60,000 clocks


def a_part_of_the_demo(name, program, work, monkeypatch, capsys):
    """(the exit code, its lines without the last one, [(a chip that it has asked for, the recording of its pins)])"""
    made, tapes = [], []

    def one_more():
        tapes.append(os.path.join(work, f"{name}{len(tapes)}.vcd"))
        made.append(Turns(program, f"+vcd={tapes[-1]}"))
        return made[-1]
    monkeypatch.setattr(demo_cli, "Chip", one_more)
    code = demo_cli.main([name, "--json"])
    for rtl in made:
        rtl.close()
    *said, last = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert last == {"kind": "result", "ok": code == 0}
    return code, said, list(zip(made, tapes))


def verdict_of_the_visualizer(tape):
    report = tape + ".json"
    run("tools/protocol_visualizer.py", "learn", tape, "--signal", "ui_in[3:0]", "--json-out", report)
    with open(report, encoding="utf-8") as f:
        return json.load(f)


def pairs_of(answer):
    return answer[3] | answer[4] << 8


def test_the_learner_of_the_rtl_and_the_visualizer_agree(chip, tmp_path, monkeypatch, capsys):
    """Four signals that nobody has described.  The demo compares what the chip answers over SPI with the device; the visualizer gets the recording of ui0 to ui3 and has to find the same pins, pairs, mode and line code.  It looks at another piece
    of the signal, because it begins with the recording and the chip with the order of the host, so the two rates are not the same number."""
    code, said, chips = a_part_of_the_demo("learn", chip, str(tmp_path), monkeypatch, capsys)
    assert code == 0 and [x["kind"] for x in said] == ["learn"] * 4 and all(x["ok"] for x in said), said
    assert {(x["mode"], x["code"]) for x in said} == {("single", "levels"), ("clocked", "levels"), ("differential", "levels"), ("single", "manchester")}
    for x, (rtl, tape) in zip(said, chips, strict=True):
        seen = verdict_of_the_visualizer(tape)
        roles = ["-" if seen["roles"][f"ui{i}"] == "quiet" else seen["roles"][f"ui{i}"] for i in range(4)]
        assert seen["credible"] and (seen["mode"], seen["code"], roles) == (x["mode"], x["code"], x["pins"]), x["signal"]
        assert seen["raw_registers"]["pairs"] == pairs_of(rtl.from_chip[0]) and bool(seen["diff_pairs"]) == (x["mode"] == "differential"), x["signal"]
        assert abs(seen["symbol_clocks"] / x["true_clocks"] - 1) < .01 and abs(x["clocks"] / x["true_clocks"] - 1) < .01, x["signal"]


class Wave:
    """A signal of tb/signals.py as changes of the pins."""

    def __init__(self, wave, start):
        self.out = [(start + i, p, w >> p & 1) for i, (old, w) in enumerate(zip([None, *wave], wave)) for p in range(4) if old is None or (old ^ w) >> p & 1]


def learned(program, kind, tape):
    """(what is wrong with the answer of the chip, by tb/signals.py, which knows the protocol and no model; the answer)"""
    board, rtl = Board(kind, {"usb": 16}.get(kind, 20), 1, .3), Turns(program, f"+vcd={tape}")
    rtl.load("learn.s")
    rtl.step()
    rtl.attach([Wave(board.waveform(), rtl.c + 100)])
    rtl.to_chip[0].append(demo_cli.LEARN_ARM)
    assert rtl.until(lambda: len(rtl.from_chip[0]) == 8, 400_000), "no answer"
    rtl.close()
    answer = rtl.from_chip[0]
    lo, hi, roles, p_lo, p_hi, n, d_lo, d_hi = answer
    return board.problems(lo | hi << 8, roles, p_lo | p_hi << 8, n, d_lo | d_hi << 8), answer


@pytest.mark.parametrize("kind", ("redundant", "usb"))
def test_a_redundant_pair_and_usb_are_recognized(kind, chip, tmp_path):
    """What the demo does not show: the other two verdicts."""
    tape = str(tmp_path / "pins.vcd")
    bad, answer = learned(chip, kind, tape)
    assert not bad, bad
    seen = verdict_of_the_visualizer(tape)
    assert seen["credible"] and seen["raw_registers"]["pairs"] == pairs_of(answer) and seen["raw_registers"]["roles"] == answer[2]
    assert (seen["mode"], seen["code"]) == {"redundant": ("redundant", "levels"), "usb": ("differential", "usb")}[kind]


@pytest.mark.parametrize("kind, change", (("redundant", ("wire       is_same = alike && ", "wire       is_same = 1'b0 && ")), ("usb", ("wire       is_usb   = sync && !syncbad;", "wire       is_usb   = 1'b0;")),
                                          ("redundant", ("assign pairs  = {2'd0, psame, 2'd0, pdiff};", "assign pairs  = 16'd0;"))))
def test_a_wrong_verdict_is_noticed(kind, change, tmp_path):
    """The controls, named by the second model for the first version, which had passed them."""
    assert learned(build(str(tmp_path), "proto_learner.sv", *change), kind, str(tmp_path / "pins.vcd"))[0]


def test_the_dictionary_of_the_rtl_is_read_back(chip, tmp_path, monkeypatch, capsys):
    """Eight rules over SPI and back.  Then one is replaced while the other thread reads it again and again: the old rule, an empty slot, the new rule, and never half a rule (formal/whole_props.sv, here with the programs of a host
    and a reader that waits for it).  The visualizer gets the words that the chip has given back and has to name what the demo had asked for."""
    code, said, _ = a_part_of_the_demo("rules", chip, str(tmp_path), monkeypatch, capsys)
    assert code == 0 and all(x["ok"] for x in said), said
    words = {x["slot"]: x["words"] for x in said if x["kind"] == "rule"}
    (replaced,) = (x for x in said if x["kind"] == "replaced")
    assert set(words) == set(range(8)) and list(replaced["seen"]) == ["old", "empty", "new"]

    report = str(tmp_path / "rules.json")
    run("tools/protocol_visualizer.py", "rule-decode", "--bytes", *(bytes([slot, *(b for w in words[slot] for b in (w & 0xFF, w >> 8))]).hex() for slot in words), "--json-out", report)
    with open(report, encoding="utf-8") as f:
        seen = {x["slot"]: x for x in json.load(f)}
    for slot, rule in demo_cli.dictionary(random.Random("stream-1")).items():   # seed 1 of the demo
        x = seen[slot]
        assert x["valid"] == (rule is not None) and x["do_id"] == (rule.do_id if rule else 0x77)
        if rule:
            assert (x["do_id"], x["mode"], x["code"], x["bits"], x["sync"], x["crc"], x["msb"]) == (rule.do_id, rule.mode, rule.code, rule.bits, rule.sync, rule.crc or None, rule.msb), slot
            assert [x["roles"][f"ui{i}"].replace("quiet", "-") for i in range(4)] == list(rule.pins) and abs(x["symbol_clocks"] / float(rule.clocks) - 1) < .001, slot


DEAF = {
    "no pair is differential": ("learn", ("proto_learner.sv", "wire       is_diff = alike && ", "wire       is_diff = 1'b0 && "), ["RS-485 pair"]),
    "no pin is a frame signal": ("learn", ("proto_learner.sv", "roles[{pj, 1'b0} +: 2] <= is_frame ? FRAME : DATA;", "roles[{pj, 1'b0} +: 2] <= DATA;"), ["SPI-like link"]),
    "no line code is Manchester": ("learn", ("proto_learner.sv", "code <= is_manch ? LC_MANCH : is_usb", "code <= is_usb"), ["Manchester bursts"]),
    "a slot cannot be emptied": ("rules", ("rule_dict.sv", "if (|we) mem", "if (|we && {w_at[1:0], w_d} != 18'd0) mem"), ["replaced"]),
}


@pytest.mark.parametrize("name", DEAF)
def test_a_mistake_in_the_learner_or_the_dictionary_is_noticed(name, tmp_path, monkeypatch, capsys):
    """The controls: each costs just the one answer that it has to, and all others stay right."""
    part, change, what = DEAF[name]
    code, said, _ = a_part_of_the_demo(part, build(str(tmp_path), *change), str(tmp_path), monkeypatch, capsys)
    wrong = [x for x in said if not x["ok"]]
    assert code == 1 and [x.get("signal", x["kind"]) for x in wrong] == what
    if part == "rules":
        assert list(wrong[0]["seen"]) == ["old", "half a rule", "new"]          # and not for want of a look at the slot in time


# ------------------------------------------------------------------ the two orders to the learner that the demo never gives: these pins only, and answer now
STOP = 2                                                # examples/learn.s: 1 + 16 * pins begins, 2 ends


def asked(program, tape, talks, pins=0, stop=None):
    """(the answer, the clock in which the recording has the order to stop, or None).  With `stop` nothing may come before it: an answer that is there without the order says nothing about it."""
    rtl = Turns(program, f"+vcd={tape}")
    rtl.load("learn.s")
    rtl.step()
    rtl.attach([talk(rtl.c + 400) for talk in talks])
    rtl.to_chip[0].append(demo_cli.LEARN_ARM | pins << 4)
    if stop is not None:
        rtl.step(stop)
        while rtl.events:
            rtl.step(320)
        assert not rtl.from_chip[0], "it has answered by itself"
        stop = rtl.c
        rtl.to_chip[0].append(STOP)
    there = rtl.until(lambda: len(rtl.from_chip[0]) == 8, 100_000 if stop is None else 100)
    rtl.close()
    return (rtl.from_chip[0] if there else None), stop


def verdict_by_order(tape, *order):
    report = tape + ".json"
    if os.path.exists(report):                          # or an old one could be read again
        os.remove(report)
    run("tools/protocol_visualizer.py", "learn", tape, "--signal", "ui_in[3:0]", "--json-out", report, *order)
    with open(report, encoding="utf-8") as f:
        return json.load(f)


CALM, BUSY = Rule(41.3, ("-", "-", "data")), Rule(13.7, ("data",))      # without pauses, as in the demo: those of a part of a symbol make the symbol longer, docs/ISA.md, section 6, here by up to 1.3 %


OTHERS = Rule(19.1, ("-", "data")), Rule(27.9, ("-", "-", "-", "data"))


def four_uarts(program, tape, pins):
    rng = random.Random(17)
    return asked(program, tape, [lambda t: Talk(rng, CALM, [[rng.getrandbits(8)] for _ in range(90)], t, gap=(0, 0)), lambda t: Talk(rng, BUSY, [[rng.getrandbits(8)] for _ in range(270)], t, gap=(0, 0)),
                                 *(lambda t, rule=rule: Talk(rng, rule, [[rng.getrandbits(8)] for _ in range(130)], t, gap=(0, 0)) for rule in OTHERS)], pins)[0]


def the_same_answer(seen, answer):
    """All but the two numbers of the rate, which depend on the clock of the order to begin."""
    registers = seen["raw_registers"]
    return (registers["learn"], registers["roles"], registers["pairs"]) == (answer[0] | answer[1] << 8, answer[2], pairs_of(answer))


def what_is_measured(answer, rule):
    """What is wrong with this answer, if the chip was asked for the device with this rule; or None."""
    if answer is None:
        return "no answer"
    lo, hi, roles, p_lo, p_hi, n, d_lo, d_hi = answer
    if hi != 0x81:                                      # done, not busy any more, and credible
        return "not credible"
    pin = rule.pins.index("data")
    if lo >> 4 & 3 != pin or not .99 < (d_lo | d_hi << 8) / n / float(rule.clocks) < 1.01:
        return "another device"
    return None if roles >> 2 * pin & 3 == 2 and not (lo & 0xCF or p_lo or p_hi) else "the verdict"


def test_the_learner_looks_only_at_the_pins_it_is_told(chip, tmp_path):
    """Four UARTs that have nothing to do with each other.  Without an order for the pins the busiest one is measured; with one the slowest, and the other three pins count as quiet.  The visualizer says the same of the recording, with --mask."""
    for pins, rule in ((0, BUSY), (1 << 2, CALM)):
        tape = str(tmp_path / f"pins{pins}.vcd")
        answer = four_uarts(chip, tape, pins)
        assert what_is_measured(answer, rule) is None, answer
        assert answer[2] == (2 << 4 if pins else 0xAA)
        seen = verdict_by_order(tape, "--mask", str(pins))
        assert the_same_answer(seen, answer) and abs(seen["symbol_clocks"] / float(rule.clocks) - 1) < .01


def a_short_message(program, tape, size=24):
    rng = random.Random(8)
    return asked(program, tape, [lambda t: Talk(rng, CALM, [[rng.getrandbits(8)] for _ in range(size)], t, gap=(0, 0))], stop=2000)


def test_the_learner_answers_when_it_is_told_to(chip, tmp_path):
    """A device that says too little and is silent then: no answer for ever, docs/ISA.md, section 6, until the host asks for one.  It is as good as any other, and the visualizer has it for the same clock.  A line that has said nothing at all gets an answer, too: not credible."""
    tape = str(tmp_path / "short.vcd")
    answer, stop = a_short_message(chip, tape)
    assert what_is_measured(answer, CALM) is None, answer
    seen = verdict_by_order(tape, "--stop-cycle", str(stop))
    assert answer[2] == 2 << 4 and the_same_answer(seen, answer) and abs(seen["symbol_clocks"] / float(CALM.clocks) - 1) < .01      # the chip has the order some hundred clocks later, by SPI, and the line has been still since
    assert not verdict_by_order(tape)["done"], "it would have had an answer without the order"

    tape = str(tmp_path / "silent.vcd")
    answer, stop = a_short_message(chip, tape, 0)
    assert what_is_measured(answer, CALM) == "not credible" and answer[1] >> 7 and answer[2] == 0
    seen = verdict_by_order(tape, "--stop-cycle", str(stop))
    assert seen["done"] and not seen["credible"] and seen["raw_registers"]["roles"] == 0
    assert not verdict_by_order(tape)["done"]


ORDERS = {
    "all pins are looked at": ("mask  <= (arm_mask == 4'd0) ? 4'd15 : arm_mask;", "mask  <= 4'd15;", "another device"),
    "two pins are always looked at": ("mask  <= (arm_mask == 4'd0) ? 4'd15 : arm_mask;", "mask  <= (arm_mask == 4'd0) ? 4'd15 : arm_mask | 4'b1010;", "another device"),
    "the order to stop is lost": ("if (stop && state != EVAL) begin", "if (1'b0) begin", "no answer"),
    "the order to stop throws the measurement away": ("if (state == MEAS && synced)\n", "if (1'b0)\n", "not credible"),
}


@pytest.mark.parametrize("name", ORDERS)
def test_an_order_that_is_not_obeyed_is_noticed(name, tmp_path):
    """The controls, each with the one verdict that it has to get."""
    old, new, what = ORDERS[name]
    wrong, tape = build(str(tmp_path), "proto_learner.sv", old, new), str(tmp_path / "pins.vcd")
    if "pins" in name:
        assert what_is_measured(four_uarts(wrong, tape, 1 << 2), CALM) == what
    else:
        assert what_is_measured(a_short_message(wrong, tape)[0], CALM) == what


# ------------------------------------------------------------------ a short race, recorded by the simulator
RULES = {2: Rule(16.3, ("data",), 0x21), 5: Rule(8.1, ("clock", "data", "frame"), 0x35, "clocked", msb=True, clkinv=True)}


def short_race(program, *plusargs):
    """A UART, then an SPI controller on the same pins: ([(what each has sent, its first and its last clock)], the bytes on uo6)."""
    rng = random.Random(7)
    chip = Rtl(program, *plusargs)
    demo_cli.fill(chip, RULES)
    chip.load("race.s")
    begin = chip.c + 400
    uart = Talk(rng, RULES[2], [[rng.getrandbits(8)] for _ in range(40)], begin)
    spi = Talk(rng, RULES[5], [[rng.getrandbits(8) for _ in range(4)] for _ in range(12)], uart.end + 3000)
    chip.levels[2] = 1
    chip.attach([uart, spi])
    chip.step(int(spi.end) + 3000 - chip.c)
    assert not any(chip.status(t)["error"] for t in range(2))
    chip.close()
    line = chip.uo6[chip.uo6.index(1):]
    return [(bytes(b for o in talk.objects for b in o), first, talk.end) for talk, first in ((uart, begin), (spi, uart.end + 3000))], bytes(uart_decode(line, BIT)[0])


def verdict(sent, data):
    """What is wrong with these bytes, or None."""
    parser = Parser()
    frames = parser.feed(data)
    if parser.skipped or parser.damaged or not frames:
        return "the line"
    for slot, (want, _, _) in zip((2, 5), sent):
        got = b"".join(f.payload for f in frames if f.slot == slot and f.do_id == RULES[slot].do_id)
        if want[-20:] not in got:
            return f"slot {slot}"
    if any(f.mode != RULES[f.slot].mode for f in frames if f.slot in RULES):
        return "the mode"
    size = {2: 1, 5: 4}                                 # bytes of an object
    if any(f.merged != (len(f.payload) > size[f.slot]) for f in frames if f.slot in size):
        return "the flags"
    times = [f.ts for f in frames]                      # microseconds since the reset, 60 clocks each; the race is over in 2 ms: no overflow
    if times != sorted(times):
        return "the order"
    spans = {slot: (first, last) for slot, (_, first, last) in zip((2, 5), sent)}
    for f in frames:                                    # the time of a word that was good, so its device was talking, to the microsecond
        if f.payload and f.slot in spans and not spans[f.slot][0] / 60 - 1 <= f.ts <= spans[f.slot][1] / 60 + 1:
            return "the times"
    return None


@pytest.fixture(scope="module")
def recording(chip, tmp_path_factory):
    vcd = str(tmp_path_factory.mktemp("recording") / "pins.vcd")
    return vcd, *short_race(chip, f"+vcd={vcd}")


def test_the_visualizer_reads_the_recording_of_the_simulator(recording, tmp_path):
    """$dumpvars, and nothing between that and the program: it finds the clock, the UART on uo6 with its rate, and the device on ui0 to ui3 by itself."""
    (vcd, sent, data), report = recording, str(tmp_path / "report.json")
    assert verdict(sent, data) is None
    specs = [f"--rule=slot={slot} {spec}" for slot, spec in ((2, "pins=data clocks=16.3 do=0x21"), (5, "pins=clock,data,frame clocks=8.1 do=0x35 mode=clocked msb clkinv"))]
    text = run("tools/protocol_visualizer.py", "analyze", vcd, "--format", "vcd", "--signal", "uo_out", "--bit-clocks", str(BIT), "--ui-signal", "ui_in[3:0]", "--json-out", report, *specs).stdout
    with open(report, encoding="utf-8") as f:
        seen = json.load(f)
    frames = Parser().feed(data)
    the_same_frames(frames, seen["frames"])
    # uo6 is 0 from the reset to the race, and a serial port takes that for a break, docs/ISA.md, section 7: this one, and no other, and no byte that is not in a frame
    assert seen["summary"]["uart_framing_errors"] == 1
    assert (seen["summary"]["skipped_bytes"], seen["summary"]["damaged_frames"], seen["summary"]["trailing_bytes"]) == (0, 0, 0)
    assert "0x21" in text and "0x35" in text


WRONG = {
    "the CRC has no term x": (("do_stream.sv", "(crc8[7] ? 8'h07 : 8'h00)", "(crc8[7] ? 8'h05 : 8'h00)"), "the line"),
    "a byte goes into the ring with a wrong bit": (("do_stream.sv", "mem[wp[3:0]] <= push_d[l];", "mem[wp[3:0]] <= push_d[l] ^ 8'h10;"), "slot 2"),
    "no frame says that it has more than one object": (("do_stream.sv", "flags <= {errs[src], merged[src], ", "flags <= {errs[src], 1'b0, "), "the flags"),
    "the time stands still": (("do_stream.sv", "now <= now + 16'd1;", "now <= now;"), "the times"),
}


@pytest.mark.parametrize("name", WRONG)
def test_a_mistake_in_the_rtl_arrives_at_the_other_end(name, tmp_path):
    """The controls: a pipeline that the wrong chip passes as well proves nothing about the right one."""
    change, what = WRONG[name]
    assert verdict(*short_race(build(str(tmp_path), *change))) == what


# ------------------------------------------------------------------ a disturbed line between the chip and the programs
def both(data, tmp_path):
    """What the two command lines make of these bytes: (frames, damaged ones) of the parser.  They have to agree, also in what they have refused."""
    wire, report = str(tmp_path / "wire.bin"), str(tmp_path / "wire.json")
    if os.path.exists(report):                          # or an old one could be read again
        os.remove(report)
    with open(wire, "wb") as f:
        f.write(data)
    parsed = [json.loads(line) for line in run("toolchain/do_parser.py", "--json", wire).stdout.splitlines()]
    run("tools/protocol_visualizer.py", "analyze", wire, "--json-out", report)
    with open(report, encoding="utf-8") as f:
        seen = json.load(f)
    parser = Parser()
    frames = parser.feed(data)
    assert parsed == [f.as_dict() for f in frames]
    the_same_frames(frames, seen["frames"])
    assert (seen["summary"]["skipped_bytes"], seen["summary"]["damaged_frames"], seen["summary"]["trailing_bytes"]) == (parser.skipped, parser.damaged, len(parser.buf))
    assert parser.skipped + len(parser.buf) + sum(len(f.to_bytes()) for f in frames) == len(data), "a byte is in a frame, or it is counted"
    return frames, parser.damaged


def disturbed(data, frames, wrong):
    """wrong(number of the frame, its length) gives {place in the frame: wrong bits}."""
    data, at = bytearray(data), 0
    for i, f in enumerate(frames):
        size = len(f.to_bytes())
        assert data[at:at + size] == f.to_bytes()
        for place, bits in wrong(i, size).items():
            data[at + place] ^= bits
        at += size
    assert at == len(data)
    return bytes(data)


def test_a_disturbance_costs_one_frame_and_invents_none(recording, tmp_path):
    """formal/damage_props.sv, with frames of the RTL: wrong data bits within 9 bit times of uo6, but for LEN, in every second frame.  Both programs refuse just these, and find all others."""
    rng, data = random.Random(11), recording[2]
    frames = Parser().feed(data)
    assert len(frames) > 10 and b"".join(f.to_bytes() for f in frames) == data

    def burst(i, size, begin=0):
        while i % 2:
            first = rng.randrange(10 * begin, 10 * size)                                    # in bit times from the start bit of the AA on; each byte has a start bit, bits 0 to 7 and a stop bit
            wrong = {}
            for t in range(first, min(first + 9, 10 * size)):
                if 1 <= t % 10 <= 8 and t // 10 != 7 and rng.getrandbits(1):
                    wrong[t // 10] = wrong.get(t // 10, 0) | 1 << (t % 10 - 1)
            if wrong:
                return wrong
        return {}
    for _ in range(3):
        assert both(disturbed(data, frames, burst), tmp_path)[0] == frames[::2]
    got, damaged = both(disturbed(data, frames, lambda i, size: burst(i, size, 2)), tmp_path)      # behind AA 55, so each of them looks like a frame until its CRC
    assert got == frames[::2] and damaged >= len(frames) // 2

    # the control, one bit time more: bits 2, 3, 5 and 6 of DO_ID and 0 and 1 of SLOT.  The frame is taken, and it is wrong: so it is the CRC that has refused the others
    got, damaged = both(disturbed(data, frames, lambda i, size: {2: 0x6C, 3: 0x03} if i == 4 else {}), tmp_path)
    assert not damaged and len(got) == len(frames) and [i for i, (a, b) in enumerate(zip(frames, got)) if a != b] == [4]
    assert (got[4].do_id, got[4].slot) == (frames[4].do_id ^ 0x6C, frames[4].slot ^ 3)


# ------------------------------------------------------------------ a race with a bridge
TO = 3                                                  # bridge.s sends by this rule: a UART on a differential pair


def bridged_race(program, *plusargs, sends=True):
    """A UART and an SPI controller again, and thread 1 passes on what thread 0 receives, or does nothing at all.  ([what each has sent], uo6, uo3 to uo0)"""
    rng, chip, rules = random.Random(3), Rtl(program, *plusargs), bridge_rules()
    demo_cli.fill(chip, {slot: rules.get(slot) for slot in range(8)})
    sender = words_of("bridge.s", {"TO": TO})[1]
    for t in range(2):
        chip.e.stop(t)
    chip.step(2)
    chip.e.load(0, words_of("race.s", {"BRIDGE": 1})[0])
    chip.e.load(1, sender if sends else asm.assemble(".thread 1\nhere: jmp here").words[1] + sender[1:])      # as many words, so the race begins in the same clock
    for t in range(2):
        chip.e.start(t)
    chip.racing = True
    begin = chip.c + 400
    uart = Talk(rng, rules[0], [[rng.getrandbits(8)] for _ in range(40)], begin)
    spi = Talk(rng, rules[2], [[rng.getrandbits(8) for _ in range(4)] for _ in range(12)], uart.end + 3000)
    chip.levels[2] = 1
    chip.attach([uart, spi])
    chip.step(int(spi.end) + 6000 - chip.c)
    assert not any(chip.status(t)["error"] for t in range(2))
    chip.close()
    return [[bytes(o) for o in talk.objects] for talk in (uart, spi)], chip.uo6, chip.out


def crossed(sent, out):
    """What is wrong with the other side of the bridge, or None.  All that leaves there has come in, in this order, and of each device the last quarter at least."""
    out = out[next(i for i, w in enumerate(out) if w >> 2 in (1, 2)):]           # the pair rests from the setup of bridge.s on
    try:
        out = [b for *_, words in Listener(bridge_rules()[TO]).decode(out) for b in words]
    except AssertionError:                                                      # a symbol without its length, or a pin that has no role
        return "the line"
    came, at = [b for device in sent for o in device for b in o], 0
    for b in out:
        while at < len(came) and came[at] != b:
            at += 1
        if at == len(came):
            return "the order"
        at += 1
    text = bytes(out)
    return None if all(b"".join(device[-(len(device) // 4):]) in text for device in sent) else "too little"


def test_the_sender_of_a_bridge_does_not_disturb_the_receiver(chip, tmp_path):
    """formal/twin_props.sv at the pins: what thread 0 receives leaves on uo6, for both programs, and on uo3 to uo0 by another rule.  If thread 1 hangs instead, uo6 is the same, clock by clock.
    The visualizer reads both sides from one recording, and nobody tells it the rule of the sender."""
    tape, report = str(tmp_path / "pins.vcd"), str(tmp_path / "sides.json")
    sent, line, out = bridged_race(chip, f"+vcd={tape}")
    assert crossed(sent, out) is None
    data = bytes(uart_decode(line[line.index(1):], BIT)[0])
    frames, damaged = both(data, tmp_path)
    assert not damaged and sum(len(f.to_bytes()) for f in frames) == len(data)
    assert all((f.do_id, f.mode) == (bridge_rules()[f.slot].do_id, bridge_rules()[f.slot].mode) for f in frames)
    for slot, device in zip((0, 2), sent):
        assert b"".join(device[-(len(device) // 4):]) in b"".join(f.payload for f in frames if f.slot == slot), slot
    assert {f.lane for f in frames} == {0} and {f.slot for f in frames} <= {0, 2, 4}
    run("tools/protocol_visualizer.py", "analyze", tape, "--format", "vcd", "--signal", "uo_out", "--bit-clocks", str(BIT), "--bridge-signal", "uo_out[3:0]", "--json-out", report)
    with open(report, encoding="utf-8") as f:
        seen = json.load(f)
    the_same_frames(frames, seen["frames"])
    rule, other = bridge_rules()[TO], seen["bridge_verdict"]
    assert other["credible"] and (other["mode"], other["code"], [other["roles"][f"ui{i}"].replace("quiet", "-") for i in range(4)]) == (rule.mode, rule.code, list(rule.pins))
    assert abs(other["symbol_clocks"] / float(rule.clocks) - 1) < .01
    _, alone, _ = bridged_race(chip, sends=False)
    assert alone == line


def test_a_sender_that_is_restarted_is_noticed(tmp_path):
    """The control, and the way from the reset that bounded model checking had not found in 400 s: it begins 64 edges or more behind the start of the race."""
    wrong = build(str(tmp_path), "proto_race.sv", "assign out[l]    = on && !sends && ", "assign out[l]    = on && ")
    sent, _, out = bridged_race(wrong)
    assert crossed(sent, out) == "the line"                                     # it begins again, by the rules of another slot, which has other pins


# ------------------------------------------------------------------ a race that is stopped in the middle of a frame, and the next one
def port(line):
    """A serial port, which nobody tells that a race has ended: it samples each bit in its middle, and behind a byte without a stop bit it waits for a 1.  board.uart_decode wants every edge in its place, and a race can end between two of them."""
    got, t = bytearray(), line.index(1) if 1 in line else len(line)
    while t < len(line):
        if line[t]:
            t += 1
        elif t + 10 * BIT > len(line):
            break
        else:
            bits = [line[t + BIT * i + BIT // 2] for i in range(10)]
            t += 9 * BIT + BIT // 2
            if not bits[0] and bits[9]:
                got.append(sum(b << i for i, b in enumerate(bits[1:9])))
            else:
                while t < len(line) and not line[t]:
                    t += 1
    return bytes(got)


def two_races(program, *plusargs):
    """A UART talks, and the host stops both threads while a frame is on the line.  It starts them again with the same rules, and an SPI controller talks.  ([what each has sent], the bytes on uo6 from both races, how many of them are from the first)"""
    rng, chip = random.Random(5), Rtl(program, *plusargs)
    demo_cli.fill(chip, RULES)
    chip.load("race.s")
    chip.settle()
    uart = Talk(rng, RULES[2], [[rng.getrandbits(8)] for _ in range(60)], chip.c + 400)
    chip.levels[2] = 1
    chip.attach([uart])

    def half_a_frame():
        """Four frames, and of the next one all up to LEN."""
        parser = Parser()
        return len(parser.feed(port(chip.uo6))) >= 4 and len(parser.buf) >= 8
    while not half_a_frame():
        assert chip.c < uart.end, "no frame to be broken off"
        chip.play([(100, CS_N)])
    for t in range(2):
        chip.e.stop(t)
    chip.settle()
    first = port(chip.uo6)
    chip.events.clear()                                     # the UART is unplugged
    chip.levels[:] = [1, 1, 1, 1]
    chip.step(1000)
    for t in range(2):
        chip.e.start(t)
    chip.settle()
    spi = Talk(rng, RULES[5], [[rng.getrandbits(8) for _ in range(4)] for _ in range(12)], chip.c + 400)
    chip.attach([spi])
    chip.step(int(spi.end) + 3000 - chip.c)
    assert not any(chip.status(t)["error"] for t in range(2))
    chip.close()
    return [bytes(b for o in talk.objects for b in o) for talk in (uart, spi)], port(chip.uo6), len(first)


def after_the_break(sent, data, first):
    """What is wrong with these bytes, or None."""
    before, parser = Parser(), Parser()
    whole = before.feed(data[:first])
    frames = parser.feed(data)
    if before.damaged or before.skipped or len(whole) < 4 or len(before.buf) < 8 or any((f.slot, f.do_id, f.mode) != (2, RULES[2].do_id, RULES[2].mode) for f in whole):
        return "the first race"
    if frames[:len(whole)] != whole or parser.damaged != 1 or parser.buf:      # the piece is refused once, and nothing else is
        return "the line"
    behind = frames[len(whole):]
    if not behind or not behind[0].won or any((f.slot, f.do_id, f.mode) != (5, RULES[5].do_id, RULES[5].mode) for f in behind) or any(f.won for f in behind[1:]):
        return "the second race"
    if b"".join(f.to_bytes() for f in behind) != data[first:]:      # the second race sends its own frames, and nothing of the first one
        return "the second race"
    times = [f.time for f in frames]                        # the parser adds up the steps modulo 2^16: one step back would be 65 ms ahead
    if times != sorted(times) or not times[len(whole) - 1] < times[len(whole)] or times[-1] - times[0] > 10_000:
        return "the times"
    for want, got in zip(sent, (whole, behind)):            # formal/told_props.sv: no hole that no frame tells of.  Only the first frame of a lead may do so here, for both devices are slow enough (formal/enough_props.sv)
        if any(f.lost for f in got[1:]) or b"".join(f.payload for f in got) not in want:
            return "the payload"
    return None if sent[1].endswith(b"".join(f.payload for f in behind)[-16:]) else "the end"


def test_a_race_that_is_stopped_in_the_middle_of_a_frame(chip, tmp_path):
    """docs/ISA.md, section 7: "If the race ends, a frame that is being sent breaks off.  The parser finds the next one", and "TS never goes back, also if they are of two races".  For both programs, from their command lines and from a recording."""
    vcd, report = str(tmp_path / "pins.vcd"), str(tmp_path / "pins.json")
    sent, data, first = two_races(chip, f"+vcd={vcd}")
    assert after_the_break(sent, data, first) is None
    frames, damaged = both(data, tmp_path)
    assert damaged == 1
    run("tools/protocol_visualizer.py", "analyze", vcd, "--format", "vcd", "--signal", "uo_out", "--bit-clocks", str(BIT), "--json-out", report)
    with open(report, encoding="utf-8") as f:
        seen = json.load(f)
    the_same_frames(frames, seen["frames"])
    assert (seen["summary"]["damaged_frames"], seen["summary"]["trailing_bytes"]) == (1, 0)


BROKEN = {
    "the clock of the frames begins again with each race": (("do_stream.sv", "if (!rst_n) {now, pre} <= '0;", "if (!rst_n || !on) {now, pre} <= '0;"), "the times"),
    "the next race goes on with the frame of the last one": (("do_stream.sv", "end else if (!on || off) begin\n            busy <= 1'b0;", "end else if (!on || off) begin\n            busy <= busy;"), "the second race"),
}


@pytest.mark.parametrize("name", BROKEN)
def test_what_a_race_leaves_behind_is_noticed(name, tmp_path):
    """The controls."""
    change, what = BROKEN[name]
    assert after_the_break(*two_races(build(str(tmp_path), *change))) == what


# ------------------------------------------------------------------ a device that is too fast for uo6, and then it is not
SLOW = 20                                               # clocks per bit of uo6: 3 Mbaud, what the chip has after a reset
APART = 28                                              # bits of uo6 between two bytes, when there is time: demo_cli.ENOUGH says 26, and the edges move by a clock or two


def too_fast(program):
    """A UART without pauses, a byte in 8 bits of uo6, and then the same one with a pause behind each byte.  No byte comes twice, so each says which one it is.  (what was sent, how many without a pause, the bytes on uo6)"""
    rng, chip = random.Random(9), Rtl(program)
    with pytest.MonkeyPatch.context() as m:
        m.setattr(demo_cli, "BAUD", SLOW)
        demo_cli.fill(chip, RULES)
    chip.load("race.s")
    chip.levels[2] = 1
    sent, fast = rng.sample(range(256), 200), 120
    talks = [Talk(rng, RULES[2], [[b] for b in sent[:fast]], chip.c + 400, gap=(0, 0))]
    begin = talks[0].end
    for i, b in enumerate(sent[fast:]):
        talks.append(Talk(rng, RULES[2], [[b]], begin + i * APART * SLOW))         # a Talk begins with a rest, which is longer than the time from the last fast byte has to be
    chip.attach(talks)
    chip.step(int(talks[-1].end) + 40 * 10 * SLOW - chip.c)
    assert not any(chip.status(t)["error"] for t in range(2))
    chip.close()
    return bytes(sent), fast, bytes(uart_decode(chip.uo6[chip.uo6.index(1):], SLOW)[0])


def holes(sent, frames):
    """[(frame of the byte in front of the hole, frame of the one behind it)]"""
    came = [(sent.index(b), i) for i, f in enumerate(frames) for b in f.payload]
    return [(i, j) for (a, i), (b, j) in zip(came, came[1:]) if b != a + 1]


def what_is_told(sent, fast, data):
    """What is wrong with these bytes, or None: docs/ISA.md, section 7, bit 3, and docs/FIRMWARE.md, "How fast uo6 has to be"."""
    parser = Parser()
    frames = parser.feed(data)
    if parser.skipped or parser.damaged or parser.buf or not frames:
        return "the line"
    if [f.won for f in frames] != [True] + [False] * (len(frames) - 1) or any(f.lost_lead or f.slot != 2 for f in frames):
        return "the lead"
    places = [sent.index(b) for f in frames for b in f.payload]
    if places != sorted(set(places)):
        return "the order"
    # What is in front of a hole between two frames was still there when the first of them was fixed, so the loss came behind that, and this frame cannot be the one that tells of it
    if any(not any(f.lost for f in frames[i + (i < j):j + 1]) for i, j in holes(sent, frames)):
        return "a hole that nobody tells of"
    late = [f for f in frames if any(sent.index(b) >= fast for b in f.payload)]        # all of them are fixed behind the burst, and of those only three can have bit 3
    if any(f.lost for f in late[3:]):
        return "it does not end"
    behind = b"".join(f.payload for f in late[3:])
    return None if len(behind) > 40 and sent.endswith(behind) else "the end"


def test_a_device_that_is_too_fast_for_uo6(chip, tmp_path):
    """formal/told_props.sv and settle_props.sv at the far end: bytes are lost, all three programs are told of it, and behind the burst nothing is lost any more."""
    sent, fast, data = too_fast(chip)
    assert what_is_told(sent, fast, data) is None
    frames, damaged = both(data, tmp_path)
    gaps = holes(sent, frames)
    assert not damaged and len(gaps) >= 3 and sum(len(f.payload) for f in frames) < len(sent) - 20, "nothing was lost, so this has shown nothing"

    # what a person reads, not only the fields of the JSON
    lost = [f for f in frames if f.lost]
    wire = str(tmp_path / "wire.bin")
    lines = run("toolchain/do_parser.py", wire).stdout.splitlines()
    assert lines == [str(f) for f in frames] and [" lost" in line for line in lines] == [f.lost for f in frames]
    said = []
    for f in lost:                                      # the demo reads such a frame by its own calculation of the CRC
        assert demo_cli.anatomy(f, data, lambda text, **more: said.append(more))
    assert len(said) == len(lost) and all(bytes.fromhex(x["bytes"])[4] & 8 for x in said)
    came = b"".join(f.payload for f in frames)
    last = max(sent.index(b) for a, b in zip(came, came[1:]) if sent.index(b) != sent.index(a) + 1)        # the first byte behind the last hole
    assert demo_cli.tail(came, sent) == (len(sent) - last, 0)


SILENT = {
    "a byte that finds no room is not told of": (("do_stream.sv", "lost[l]   <= shed || miss || (lost[l] && !begins);", "lost[l]   <= shed || (lost[l] && !begins);"), "a hole that nobody tells of"),
    "a loss is told of for ever": (("do_stream.sv", "lost[l]   <= shed || miss || (lost[l] && !begins);", "lost[l]   <= shed || miss || lost[l];"), "it does not end"),
}


@pytest.mark.parametrize("name", SILENT)
def test_a_loss_that_is_told_wrongly_is_noticed(name, tmp_path):
    """The controls."""
    change, what = SILENT[name]
    assert what_is_told(*too_fast(build(str(tmp_path), *change))) == what


# ------------------------------------------------------------------ a device with broken objects
SIZE = 4                                                # bytes of an object
BROKEN_ONES = (1, 10, 12, 16, 17, 20, 25, 26)           # the points in front of them: 4 and no lead, 15, 11, 15 and 7, 8, 15 and 7.  Only the second one of a pair costs the lead


def broken_objects(program, *plusargs):
    """An SPI controller whose frame signal ends inside the last word of some objects.  Behind each object there is time for its frame, so none has two of them.  No byte comes twice.  (the objects, when each of them was on the pins, the bytes on uo6)"""
    rng, chip = random.Random(13), Rtl(program, *plusargs)
    demo_cli.fill(chip, RULES)
    chip.load("race.s")
    chip.levels[2] = 1
    values = rng.sample(range(256), 34 * SIZE)
    objects = [bytes(values[i:i + SIZE]) for i in range(0, len(values), SIZE)]
    begin, every = chip.c + 400, (8 + SIZE + 1 + 3) * 10 * BIT + 1000              # a frame, and three bytes more
    talks = [Talk(rng, RULES[5], [list(o)], begin + i * every, damage=float(i in BROKEN_ONES)) for i, o in enumerate(objects)]
    assert [i for i, talk in enumerate(talks) if talk.bad] == list(BROKEN_ONES) and all(a.end < b.out[0][0] for a, b in zip(talks, talks[1:]) if b.out)
    chip.attach(talks)
    chip.step(int(begin + len(talks) * every) + 3000 - chip.c)
    assert not any(chip.status(t)["error"] for t in range(2))
    chip.close()
    return objects, [(talk.starts[0], talk.end) for talk in talks], bytes(uart_decode(chip.uo6[chip.uo6.index(1):], BIT)[0])


def by_the_rules(objects):
    """The frames as docs/ISA.md, section 7, has them, "Race" and the table of FLAGS: [(objects, won, lost_lead, lost, merged, errors, the object whose report gives TS)].  A good report of clocked rules is worth 4 points of at most 15 and a bad one takes 8 from the leader, or the
    lead if there are fewer, and everything from a lane that does not lead.  8 points win, for the other lane has none: its rules are those of a UART."""
    score, leads, waiting, bad, frames = 0, False, [], False, []
    for i in range(len(objects)):
        if i not in BROKEN_ONES:
            score, waiting = min(score + 4, 15), [*waiting, i]
            if leads or score >= 8:
                frames.append((waiting, not leads, False, False, len(waiting) > 1, bad, i))
                leads, waiting, bad = True, [], False
        elif not leads:
            score, waiting = 0, []
        elif score >= 8:
            score, bad = score - 8, True
        else:
            frames.append(([], False, True, False, False, True, i))
            score, leads, bad = 0, False, False
    return frames


def what_is_refused(objects, spans, data):
    """What is wrong with these bytes, or None: "Bytes that a report has called bad are never sent", and every frame is the one that the rules ask for, with just these marks."""
    parser = Parser()
    frames = parser.feed(data)
    if parser.skipped or parser.damaged or parser.buf or not frames or any((f.slot, f.lane, f.do_id, f.mode) != (5, 1, RULES[5].do_id, RULES[5].mode) for f in frames):
        return "the line"
    if any(b in objects[i] for f in frames for b in f.payload for i in BROKEN_ONES):
        return "a broken object"
    want = by_the_rules(objects)
    if [(f.won, f.lost_lead) for f in frames] != [(won, lost_lead) for _, won, lost_lead, *_ in want]:
        return "the lead"
    if [f.errors for f in frames] != [bad for *_, bad, _ in want]:
        return "the errors"
    if [(f.payload, f.lost, f.merged) for f in frames] != [(b"".join(objects[i] for i in some), lost, merged) for some, _, _, lost, merged, *_ in want]:
        return "the payload"
    if not all(spans[i][0] / 60 - 1 <= f.ts <= spans[i][1] / 60 + 1 for f, (*_, i) in zip(frames, want)):
        return "the times"
    return None


def test_a_device_with_broken_objects(chip, tmp_path):
    """No byte of them leaves the chip, bit 5 tells of each at once, and two of them in a row cost the lead.  All three programs say so."""
    objects, spans, data = broken_objects(chip)
    assert what_is_refused(objects, spans, data) is None
    frames, damaged = both(data, tmp_path)
    want = by_the_rules(objects)
    marked = [f for f in frames if f.errors]
    assert not damaged and sum(won for _, won, *_ in want) == 3 and len(marked) == 5 and sum(f.lost_lead for f in marked) == 2, "the signal is not what it is meant to be"

    wire, report = str(tmp_path / "wire.bin"), str(tmp_path / "again.json")
    lines = run("toolchain/do_parser.py", wire).stdout.splitlines()
    assert lines == [str(f) for f in frames] and [" errors" in line for line in lines] == [f.errors for f in frames]

    text = run("tools/protocol_visualizer.py", "analyze", wire, "--json-out", report).stdout
    with open(report, encoding="utf-8") as f:
        seen = json.load(f)
    (said,) = (x for x in seen["anomalies"] if "errors" in x)
    assert said.startswith("5 frame(s) ") and said in text
    (stream,) = seen["streams"]
    assert (stream["slot"], stream["errors"]) == (5, 5) and bytes.fromhex(stream["payload_hex"]) == b"".join(objects[i] for some, *_ in want for i in some)

    told = []
    for f in marked:                                    # the demo reads such a frame by its own calculation of the CRC
        assert demo_cli.anatomy(f, data, lambda text, **more: told.append(more))
    assert len(told) == 5 and all(bytes.fromhex(x["bytes"])[4] & 32 for x in told) and demo_cli.out_of_turn(frames) is None
    behind = b"".join(objects[BROKEN_ONES[-1] + 1:])    # and it finds all of the last lead
    assert demo_cli.tail(b"".join(f.payload for f in frames), behind) == (len(behind), 0)


REFUSED = {
    "what a report has called bad stays in the ring": (("do_stream.sv", "wp <= (good[l] || bad[l] || trip[l]) ?", "wp <= (good[l] || trip[l]) ?"), "a broken object"),
    "no frame tells of a bad report": (("do_stream.sv", "errs[l]   <= bad[l] || (errs[l] && !begins);", "errs[l]   <= errs[l] && !begins;"), "the errors"),
    "a bad report never costs the lead": (("proto_race.sv", "((bad[l] && score[l] < AHEAD) || expire || win[O])", "(expire || win[O])"), "the lead"),
    "a bad report takes all points from the leader": (("proto_race.sv", "score[l] <= lead[l] ? score[l] - AHEAD : 4'd0;", "score[l] <= 4'd0;"), "the lead"),
    "the last frame of a lead has an old time": (("do_stream.sv", "if (win[l] || trip[l] || (works[l]", "if (win[l] || (works[l]"), "the times"),
}


@pytest.mark.parametrize("name", REFUSED)
def test_a_broken_object_that_is_taken_is_noticed(name, tmp_path):
    """The controls."""
    change, what = REFUSED[name]
    assert what_is_refused(*broken_objects(build(str(tmp_path), *change))) == what


# ------------------------------------------------------------------ CRCs that are no whole bytes
# One signal but for the CRC and the order of the bits: the same pin, rate and sync header, which is the same from both ends.  So nothing but the CRC can tell the race which slot is right.
ODD_CRCS = {slot: Rule(9.3, ("data",), 0x50 | slot, code="manchester", sync=0xBD, crc=crc, msb=msb) for slot, crc, msb in ((0, "crc5+ones+inv", False), (2, "crc15", True), (4, "crc5", True), (6, "crc15+ones+inv", False))}
WHOLE = {0: 5, 2: 15}                                   # of these devices each message has whole bytes with its CRC, as a token of USB has with 11 bits; of the others without it


def words_on_the_wire(bits, rule):
    """The whole words of a frame with its CRC, by the textbook.  docs/ISA.md, section 7, takes off a CRC of 8 or 16 bits and no other, so these are the payload; a rest of less than a word is none."""
    bits = bits + textbook_crc(bits, rule.crc)
    return bytes(sum(b << (7 - i if rule.msb else i) for i, b in enumerate(bits[at:at + 8])) for at in range(0, len(bits) - 7, 8))


def odd_crcs(program):
    """Four devices, one after the other.  ({slot: what of each message has to arrive}, the words of each slot as a program reads them, the bytes on uo6)"""
    rng, chip, talks = random.Random(1), Rtl(program), {}
    demo_cli.fill(chip, {slot: ODD_CRCS.get(slot) for slot in range(8)})
    chip.load("race.s")
    at = chip.c + 400
    for slot, rule in ODD_CRCS.items():
        messages = [[rng.getrandbits(1) for _ in range(8 * rng.randrange(4, 7) - WHOLE.get(slot, 0))] for _ in range(20)]
        talks[slot] = Talk(rng, replace(rule, bits=1), messages, at, gap=(10, 20))        # bit by bit, so a message can have any length
        at = talks[slot].end + 2000
    chip.levels[0] = 0
    chip.attach(talks.values())
    chip.step(int(at) + 3000 - chip.c)
    assert not any(chip.status(t)["error"] for t in range(2))
    line = chip.uo6[chip.uo6.index(1):]
    chip.racing = False
    words = {slot: demo_cli.read_back(chip, slot) for slot in ODD_CRCS}
    chip.close()
    return {slot: [words_on_the_wire(o, ODD_CRCS[slot]) for o in talk.objects] for slot, talk in talks.items()}, words, bytes(uart_decode(line, BIT)[0])


def what_the_crcs_let_through(sent, data):
    """What is wrong with these bytes, or None.  Each slot leads once, in the order of the devices, and has sent all objects of its own from some point of the first 15 on, a frame for each behind the first one, and nothing else."""
    parser = Parser()
    frames = parser.feed(data)
    if parser.skipped or parser.damaged or parser.buf or any((f.lane, f.do_id, f.mode, f.lost) != (0, ODD_CRCS[f.slot].do_id, "single", False) for f in frames):
        return "the line"
    if [f.slot for f in frames if f.won] != list(sent):
        return f"the leads: {[f.slot for f in frames if f.won]}"
    for slot, objects in sent.items():
        mine = [f for f in frames if f.slot == slot and f.payload]
        if not any(b"".join(f.payload for f in mine) == b"".join(objects[i:]) for i in range(15)):
            return f"the payload of slot {slot}"
        if any(f.merged != f.won for f in mine) or not all(f.payload in objects for f in mine if not f.won):
            return f"the objects of slot {slot}"
    return None


def test_a_crc_that_is_no_whole_byte(chip, tmp_path):
    """CRC-5 and CRC-15, which the demo does not have.  The race finds each slot by its CRC alone.  The bits of such a CRC stay in the payload, and where these are whole bytes, the visualizer names the CRC from the data objects of the RTL: which of 16, and no other."""
    sent, words, data = odd_crcs(chip)
    assert what_the_crcs_let_through(sent, data) is None
    frames, damaged = both(data, tmp_path)
    assert not damaged and demo_cli.out_of_turn(frames) is None
    said = []
    for slot, rule in ODD_CRCS.items():
        assert words[slot] == rule.words()
        for check in demo_cli.ends, demo_cli.twins:     # what the demo asks about the CRC of a rule, with the words of the RTL
            assert check(slot, rule, words[slot], lambda text, **more: said.append(more)), (slot, said[-1])
        mine = [f for f in frames if f.slot == slot and f.payload and not f.won]
        assert len(mine) >= 4 and all(demo_cli.anatomy(f, data, lambda text, **more: None) for f in mine)
        if slot in WHOLE:
            report = str(tmp_path / f"crc{slot}.json")
            run("tools/protocol_visualizer.py", "crc", *("".join(map(str, in_order(f.payload, rule))) for f in mine), "--json-out", report)
            with open(report, encoding="utf-8") as f:
                seen = json.load(f)
            assert seen["unique"] and seen["best"]["key"] == rule.crc and seen["frames_judged"] == min(len(mine), 15), seen
    assert len(said) == 8


ODD = {
    "a CRC-15 has another polynomial": (("rule_dict.sv", "{16'h8408, 16'h4CD1, 16'h00E0, 16'h0014};      // as in", "{16'h8408, 16'h4CD3, 16'h00E0, 16'h0014};      // as in"), "the leads: [0, 4]"),
    "a CRC-5 that is sent inverted leaves something else": (("rule_dict.sv", "16'h00CF, 16'h0006};", "16'h00CF, 16'h0007};"), "the leads: [2, 4, 6]"),
    "a CRC-15 that is sent inverted leaves something else": (("rule_dict.sv", "{16'hF0B8, 16'h300B,", "{16'hF0B8, 16'h300A,"), "the leads: [0, 2, 4]"),
    "a CRC-15 is taken off as if it had 8 bits": (("proto_race.sv", "crc_id[l] == 2'd3 ? {!cut[l], cut[l]} : 2'd0;", "crc_id[l] == 2'd3 ? {!cut[l], cut[l]} : {1'b0, crc_id[l] == 2'd2};"), "the payload of slot 2"),
    "a CRC-5 is taken off as if it had 8 bits": (("proto_race.sv", "crc_id[l] == 2'd3 ? {!cut[l], cut[l]} : 2'd0;", "crc_id[l] == 2'd3 ? {!cut[l], cut[l]} : {1'b0, crc_id[l] == 2'd0};"), "the payload of slot 0"),
}


@pytest.mark.parametrize("name", ODD)
def test_a_mistake_in_such_a_crc_is_noticed(name, tmp_path):
    """The controls: a slot whose CRC is wrong never leads, and a word too few is missed."""
    change, what = ODD[name]
    sent, _, data = odd_crcs(build(str(tmp_path), *change))
    assert what_the_crcs_let_through(sent, data) == what


# ------------------------------------------------------------------ a CRC that nobody has told the chip
NAMES = ("crc5", "crc8", "crc15", "crc16")              # docs/ISA.md, section 6: hypothesis 4 p + 2 (starts with ones) + (inverted)
SECRET = {0: ("crc16+ones+inv", False), 1: ("crc8", True)}       # by the thread that receives and whose bits the CRC hunter gets


def race_with_the_hunter(t):
    """examples/race.s, only its part for Manchester, for there is no room for more: thread t tells the CRC hunter where the frames begin and end, and the host behind each what is left of the 16 hypotheses, and what the hunter itself makes of that."""
    with open(os.path.join(ROOT, "examples", "race.s"), encoding="utf-8") as f:
        text = f.read()
    text = text[:text.index("        ; ---- UART")]
    on = f"HUNT_ON | {t} * HUNT_T1"
    for old, new in (("        bbc cfg, 13, frame              ; without the time base: clocked\n", ""), ("        bbc cfg, 12, start\n", f"        sput hunt, HUNT_ARM | {on}\n"),
                     ("        sget crcl, r_init\n", f"        sput hunt, HUNT_START | {on}\n        sget crcl, r_init\n"), ("end:    sget y, r_left\n", f"end:    sput hunt, HUNT_END | {on}\n        sget y, r_left\n"),
                     ("        sput race, RACE_PROOF\n", "        sput race, RACE_PROOF\n        sget x, crcs\n        push x\n        push x.h\n        sget x, hunt\n        push x\n        push x.h\n")):
        assert text.count(old) == 1, old
        text = text.replace(old, new)
    return asm.assemble(text.replace(".thread both", f".thread {t}")).words[t]


def a_secret_crc(program, t):
    """A device with a CRC, and a host that knows all of its rule but this.  A first race without a CRC in the rule, then the host writes the one that the chip has found, and examples/race.s races again.
    (the messages of both races, what the chip has said about the CRC, as crcs and hunt behind each frame, the one that the host has written or None, the words of the slot then, the bytes on uo6 from both races)"""
    crc, msb = SECRET[t]
    rule = Rule(9.3, ("-", "data"), 0x60 | t, code="manchester", sync=0xBD, crc=crc, msb=msb)
    rng, chip, parts = random.Random(40 + t), Rtl(program), []
    chip.levels[1] = 0

    def one_race():
        talk = Talk(rng, rule, [[rng.getrandbits(8) for _ in range(rng.randrange(3, 7))] for _ in range(14)], chip.c + 400, gap=(10, 20))
        begin, chip.racing = len(chip.uo6), True
        chip.attach([talk])
        while chip.c < talk.end + 3000:
            chip.step(1000)                             # the host takes the two bytes behind each frame, or the thread would wait for it
        assert not any(chip.status(i)["error"] for i in range(2))
        line, chip.racing = chip.uo6[begin:], False
        parts.append(bytes(uart_decode(line[line.index(1):], BIT)[0]) if 1 in line else b"")
        return [bytes(o) for o in talk.objects]
    demo_cli.fill(chip, {slot: replace(rule, crc="") if slot == t else None for slot in range(8)})
    for i in range(2):
        chip.e.stop(i)
    chip.step(2)
    del chip.from_chip[t][:]
    chip.e.load(t, race_with_the_hunter(t))
    chip.e.load(1 - t, asm.assemble(f".thread {1 - t}\nhere: jmp here").words[1 - t])          # its slots are empty, but a race needs both threads
    for i in range(2):
        chip.e.start(i)
    sent = [one_race()]
    read = [lo | hi << 8 for lo, hi in zip(chip.from_chip[t][::2], chip.from_chip[t][1::2], strict=True)]
    said = list(zip(read[::2], read[1::2], strict=True))
    left = [h for h in range(16) if said and said[-1][0] >> h & 1]
    found = NAMES[left[0] >> 2] + "+ones" * (left[0] >> 1 & 1) + "+inv" * (left[0] & 1) if len(left) == 1 else None
    words = None
    if found:
        demo_cli.fill(chip, {t: replace(rule, crc=found)})
        words = demo_cli.read_back(chip, t)
        chip.load("race.s", {"AUTO": 0})
        sent.append(one_race())
    chip.close()
    return sent, said, found, words, parts


def what_is_found(t, sent, said, found, words, parts):
    """What is wrong with that, or None."""
    (crc, msb), rule = SECRET[t], Rule(crc=SECRET[t][0], msb=SECRET[t][1])
    if len(said) < 8:
        return "no answer"
    if found != crc:
        return "another CRC" if found else "every CRC is ruled out" if not said[-1][0] else "no CRC is ruled out" if said[-1][0] == 0xFFFF else "more than one CRC is left"
    for n, (crcs, hunt) in enumerate(said, 1):            # docs/ISA.md, section 6: 3:0 the best one, which has the highest number, 4 there is one, 5 it is the only one, 11:8 frames judged, up to 15
        alive = [h for h in range(16) if crcs >> h & 1]
        if hunt != (max(alive) | 1 << 4 if alive else 0) | (len(alive) == 1) << 5 | min(n, 15) << 8:
            return "the hunter says something else than its hypotheses"
    with_it = [o + words_on_the_wire(in_order(o, rule), rule)[len(o):] for o in sent[0]]
    # docs/ISA.md, section 7, "Race": 8 points win.  A good report is worth 1, or 4 if the CRC fits.  The first frame has what the ring has kept of all objects until then, and bit 3 if that is not all; behind it each object has a frame of its own
    for name, want, data, until in zip(("the first race", "the second race"), (with_it, sent[1]), parts, (8, 2), strict=True):
        parser = Parser()
        first, *others = parser.feed(data) or [None]
        if first is None or parser.skipped or parser.damaged or parser.buf or any((f.slot, f.lane, f.do_id, f.errors) != (t, t, 0x60 | t, False) for f in (first, *others)):
            return name
        held = b"".join(want[:until])
        if not first.won or not first.merged or first.lost != (first.payload != held) or not held.endswith(first.payload) or len(first.payload) < min(len(held), 14):
            return name
        if [f.payload for f in others] != want[until:] or any(f.won or f.lost or f.merged for f in others):
            return name
    return None


@pytest.mark.parametrize("t", SECRET)
def test_the_chip_finds_a_crc_and_the_next_race_takes_it_off(t, chip, tmp_path):
    """The CRC hunter, which no program of examples/ uses, for the bits of either thread.  The visualizer has only the data objects of the first race, in whose payload the CRC still is, and has to name the same one.  Then it is in the rule, and the payload is what the device has meant."""
    sent, said, found, words, parts = result = a_secret_crc(chip, t)
    assert what_is_found(t, *result) is None
    for data, objects in zip(parts, sent, strict=True):
        frames, damaged = both(data, tmp_path)
        assert not damaged and demo_cli.out_of_turn(frames) is None and all(demo_cli.anatomy(f, data, lambda text, **more: None) for f in frames)
    meant = b"".join(sent[1])
    assert demo_cli.tail(b"".join(f.payload for f in frames), meant) == (len(meant), 0)            # the demo finds all of it
    rule = Rule(9.3, ("-", "data"), 0x60 | t, code="manchester", sync=0xBD, crc=found, msb=SECRET[t][1])
    assert words == rule.words() and all(check(t, rule, words, lambda text, **more: None) for check in (demo_cli.ends, demo_cli.twins))

    mine, report = [f for f in Parser().feed(parts[0]) if f.payload and not f.merged], str(tmp_path / "crc.json")
    assert len(mine) == 6
    run("tools/protocol_visualizer.py", "crc", *("".join(map(str, in_order(f.payload, rule))) for f in mine), "--json-out", report)
    with open(report, encoding="utf-8") as f:
        seen = json.load(f)
    assert seen["unique"] and seen["best"]["key"] == found == SECRET[t][0], seen


HUNTED = {
    "the hunter always takes the bits of thread 0": (1, ("proto_core.sv", "{hunt_on, hunt_t} <= hunt_d[4:3];", "{hunt_on, hunt_t} <= {hunt_d[4], 1'b0};"), "no CRC is ruled out"),
    "a CRC-16 that is sent inverted leaves something else": (0, ("crc_hunter.sv", "{16'hF0B8, 16'h300B,", "{16'hF0B9, 16'h300B,"), "every CRC is ruled out"),
    "the bits in front of a frame count": (1, ("crc_hunter.sv", "end else if (arm || start) begin\n                zeros", "end else if (arm) begin\n                zeros"), "every CRC is ruled out"),
    "the hunter does not say that one CRC is left": (0, ("proto_core.sv", "2'd0, only, |crcs, best}", "2'd0, 1'b0, |crcs, best}"), "the hunter says something else than its hypotheses"),
    "the hunter counts no frames": (1, ("crc_hunter.sv", "frames <= frames + 4'(frames != 4'd15);", "frames <= frames;"), "the hunter says something else than its hypotheses"),
    "a CRC-8 is not taken off": (1, ("proto_race.sv", "!proof ? 2'd0 : crc_id[l] == 2'd1 ? {1'b0, !cut[l]} :", "!proof ? 2'd0 : crc_id[l] == 2'd1 ? 2'd0 :"), "the second race"),
}


@pytest.mark.parametrize("name", HUNTED)
def test_a_mistake_in_the_hunt_for_a_crc_is_noticed(name, tmp_path):
    """The controls, each with the one verdict that it has to get."""
    t, change, what = HUNTED[name]
    assert what_is_found(t, *a_secret_crc(build(str(tmp_path), *change), t)) == what


# ------------------------------------------------------------------ words of more than a byte, and a dictionary that thread 1 writes
# Three devices on the same pins with the same inversions.  Clocked rules know no rate, so nothing but "whole words up to the end of the frame" can tell the race which slot is right.
WIDE = {slot: Rule(clocks, ("frame", "data", "-", "clock"), 0x40 | slot, "clocked", bits=bits, msb=msb, datainv=True) for slot, clocks, bits, msb in ((2, 10.3, 16, True), (5, 12.7, 12, False), (4, 11.1, 13, True))}
WORDS_OF = {2: (1, 2, 4, 2, 1), 5: (1, 2, 3, 5, 1), 4: (1, 2, 3, 5, 1)}     # words of each object: never a number of bits that another slot can divide, and the first two fit into a ring together
WIDE_BIT = 40                                           # clocks per bit of uo6: neither the speed of the other tests nor that behind a reset, and more than 5 bits


def receiver_of_wide_words():
    """examples/race.s, only its clocked part, for there is no room for more.  `do` takes one byte, so a word goes there in two, the high one first.
    Each time it begins it also tries to take the pins out of its rule and to change the speed of uo6, which a race has to ignore."""
    with open(os.path.join(ROOT, "examples", "race.s"), encoding="utf-8") as f:
        text = f.read()
    head, _, rest = text.partition("        bbc cfg, 13, frame ")
    _, _, clocked = rest.partition("        ; ---- clocked.")
    old = "        sput do, isr\n"
    assert head and clocked.count(old) == 1
    return asm.assemble(head + "        sput rule_line, 0\n        sput baud, 5\n        jmp frame\n        ;" + clocked.replace(old, "        shr y, isr, 8\n        sput do, y\n" + old), defines={"AUTO": 0}).words


def wide_words(program, *plusargs):
    """Three devices one after the other, with time for a frame behind each object.  The dictionary and the speed of uo6 come from examples/rules.s in thread 1, and thread 0 runs in a circle meanwhile.
    ({slot: its objects as words}, {slot: [(first clock, last clock) of each object]}, {slot: the four words of each slot, read by thread 0}, uo6)"""
    rng, chip = random.Random(17), Rtl(program, *plusargs)
    with open(os.path.join(ROOT, "examples", "rules.s"), encoding="utf-8") as f:
        text = f.read()
    assert text.count(".thread 0\n") == 1
    chip.e.load(1, asm.assemble(text.replace(".thread 0\n", ".thread 1\n"), defines={"BIT": WIDE_BIT}).words[1])
    chip.e.load(0, asm.assemble(".thread 0\nhere: jmp here").words[0])
    for t in range(2):
        chip.e.start(t)
    for slot in range(8):
        chip.to_chip[1].extend(WIDE[slot].to_bytes(slot) if slot in WIDE else bytes([slot, 0, 0, 0, 0x77, 0, 0, 0, 0]))
    assert chip.until(lambda: not chip.to_chip[1] and chip.e.tx[1].empty, 10_000)
    chip.step(40)
    words = {slot: demo_cli.read_back(chip, slot) for slot in range(8)}
    for t in range(2):
        chip.e.stop(t)
    chip.step(2)
    for t, w in enumerate(receiver_of_wide_words()):
        chip.e.load(t, w)
    for t in range(2):
        chip.e.start(t)
    chip.racing = True
    at, talks = chip.c + 400, {slot: [] for slot in WIDE}
    for slot, rule in WIDE.items():
        for n in WORDS_OF[slot]:
            talks[slot].append(Talk(rng, rule, [[rng.getrandbits(rule.bits) for _ in range(n)]], at))
            at = talks[slot][-1].end + (8 + 2 * n + 1 + 3) * 10 * WIDE_BIT             # its frame, and three bytes more
    chip.levels[:] = [1, 0, 1, 0]                       # the lines at rest, so that the race sees no edge before the first frame
    chip.attach([talk for some in talks.values() for talk in some])
    chip.step(int(at) + 3000 - chip.c)
    assert not any(chip.status(t)["error"] for t in range(2))
    chip.close()
    return {slot: [talk.objects[0] for talk in some] for slot, some in talks.items()}, {slot: [(talk.starts[0], talk.end) for talk in some] for slot, some in talks.items()}, words, chip.uo6


def in_bytes(words):
    return b"".join(w.to_bytes(2, "big") for w in words)


def what_the_wide_words_become(sent, spans, words, line):
    """What is wrong with that, or None.  docs/ISA.md, section 7: a good report of clocked rules is worth 4 points of at most 15, 8 of them win, and a bad one takes 8 from the leader or the lead.  So each slot wins with its second object, and the one before it
    loses the lead with the same object, in a last frame without a payload.  Lane 0 is at slot 4 when its device begins: it goes there when slot 2 has lost, and the device of slot 5 has three objects more, and only the fourth bad report would take it on."""
    if words != {slot: WIDE[slot].words() if slot in WIDE else [0, 0x7700, 0, 0] for slot in range(8)}:
        return "the rules"
    line = line[line.index(1):]
    edges = [i for i in range(1, len(line)) if line[i] != line[i - 1]]
    if edges and min(b - a for a, b in zip(edges, edges[1:])) != WIDE_BIT:
        return "the speed"
    parser = Parser()
    frames = parser.feed(bytes(uart_decode(line, WIDE_BIT)[0]))
    if parser.skipped or parser.damaged or parser.buf or any((f.lane, f.do_id, f.mode, f.lost) != (f.slot & 1, WIDE[f.slot].do_id, "clocked", False) for f in frames if f.slot in WIDE):
        return "the line"
    if [(f.slot, f.won, f.lost_lead) for f in frames if f.won or f.lost_lead] != [(2, True, False), (2, False, True), (5, True, False), (5, False, True), (4, True, False)]:
        return f"the leads: {[f.slot for f in frames if f.won]}"
    want, before = [], None                             # slot, payload, more than one object, a bad report, whose report gives the time
    for slot, objects in sent.items():
        want += [(before, b"", False, True, (slot, 1))] if before else []
        want += [(slot, in_bytes(objects[0] + objects[1]), True, False, (slot, 1))] + [(slot, in_bytes(o), False, False, (slot, i)) for i, o in enumerate(objects) if i > 1]
        before = slot
    if [(f.slot, f.payload) for f in frames] != [w[:2] for w in want]:
        return "the payload of slot " + "".join(str(s) for s in WIDE if [f.payload for f in frames if f.slot == s] != [w[1] for w in want if w[0] == s])
    if [(f.merged, f.errors) for f in frames] != [w[2:4] for w in want]:
        return "the marks"
    if not all(spans[s][i][0] / 60 - 1 <= f.time <= spans[s][i][1] / 60 + 1 for f, (*_, (s, i)) in zip(frames, want)):
        return "the times"
    return None


def test_words_of_16_bits_and_a_dictionary_that_thread_1_writes(chip, tmp_path):
    """ADCs with words of 16, 12 and 13 bits on the same pins.  The race finds each by the length of its words alone; all three programs get the words as two bytes each, and the visualizer names the three rules from what thread 0 has read."""
    vcd, report = str(tmp_path / "pins.vcd"), str(tmp_path / "pins.json")
    sent, spans, words, line = wide_words(chip, f"+vcd={vcd}")
    assert what_the_wide_words_become(sent, spans, words, line) is None
    data = bytes(uart_decode(line[line.index(1):], WIDE_BIT)[0])
    frames, damaged = both(data, tmp_path)
    assert not damaged and demo_cli.out_of_turn(frames) is None and all(demo_cli.anatomy(f, data, lambda text, **more: None) for f in frames)

    run("tools/protocol_visualizer.py", "analyze", vcd, "--format", "vcd", "--signal", "uo_out", "--bit-clocks", str(WIDE_BIT), "--json-out", report)
    with open(report, encoding="utf-8") as f:
        seen = json.load(f)
    the_same_frames(frames, seen["frames"])
    streams = {x["slot"]: bytes.fromhex(x["payload_hex"]) for x in seen["streams"]}
    for slot, objects in sent.items():                  # back to words, as a host does it
        got, meant = streams[slot], in_bytes(w for o in objects for w in o)
        assert [got[i] << 8 | got[i + 1] for i in range(0, len(got), 2)] == [w for o in objects for w in o]
        assert demo_cli.tail(b"".join(f.payload for f in frames if f.slot == slot), meant) == (len(meant), 0)

    run("tools/protocol_visualizer.py", "rule-decode", "--bytes", *(bytes([slot, *(b for w in words[slot] for b in (w & 0xFF, w >> 8))]).hex() for slot in words), "--json-out", report)
    with open(report, encoding="utf-8") as f:
        named = {x["slot"]: x for x in json.load(f)}
    assert {slot for slot, x in named.items() if x["valid"]} == set(WIDE)
    for slot, rule in WIDE.items():
        x = named[slot]
        assert (x["do_id"], x["mode"], x["bits"], x["msb"], [x["roles"][f"ui{i}"].replace("quiet", "-") for i in range(4)]) == (rule.do_id, rule.mode, rule.bits, rule.msb, list(rule.pins)), slot


NARROW = {
    "a word of 16 bits has none": (("rule_dict.sv", "4'd8:    q[l] = {11'd0, len == 4'd0, len};", "4'd8:    q[l] = {11'd0, 1'b0, len};"), "the leads: [5, 4]"),
    "a word of 13 bits has 12": (("rule_dict.sv", "4'd8:    q[l] = {11'd0, len == 4'd0, len};", "4'd8:    q[l] = {11'd0, len == 4'd0, len[3:2], 2'd0};"), "the leads: [2, 5]"),
    "a word that came lowest bit first is not shifted down": (("rule_dict.sv", "q[l] = msb ? 16'd0 : {12'd0, 4'd0 - len};", "q[l] = 16'd0;"), "the payload of slot 5"),
    "a word that came highest bit first is shifted down, too": (("rule_dict.sv", "q[l] = msb ? 16'd0 : {12'd0, 4'd0 - len};", "q[l] = {12'd0, 4'd0 - len};"), "the payload of slot 4"),
    "what thread 1 writes goes into the slot of thread 0": (("rule_dict.sv", "{slot[0], a[0][1:0]} : {slot[1], a[1][1:0]};", "{slot[0], a[0][1:0]} : {slot[0], a[1][1:0]};"), "the rules"),
    "thread 1 cannot set the speed of uo6": (("proto_core.sv", ".baud_we(|baud_we)", ".baud_we(baud_we[0])"), "the speed"),
    "a program changes the speed of uo6 during a race": (("proto_core.sv", "t_sig_r[t] == S_BAUD && !race_on;", "t_sig_r[t] == S_BAUD;"), "the speed"),
    "a program changes its rule during a race": (("proto_core.sv", "t_sig_r[t][4:2] == 3'b100 && !race_on;", "t_sig_r[t][4:2] == 3'b100;"), "the leads: []"),
}


@pytest.mark.parametrize("name", NARROW)
def test_a_mistake_in_wide_words_or_the_writes_of_thread_1_is_noticed(name, tmp_path):
    """The controls."""
    change, what = NARROW[name]
    assert what_the_wide_words_become(*wide_words(build(str(tmp_path), *change))) == what


# ------------------------------------------------------------------ TS overflows, and then there is a long silence
SILENCE = 200_000                                       # microseconds, three times 65,536 and a little


def over_the_overflow(program):
    """A UART talks while TS overflows; the host stops the race, and starts the next one behind a silence, in which an SPI controller talks.  ([(what each has sent, its first and its last clock)], [(byte of uo6, the clock of its start bit)])"""
    rng, chip = random.Random(21), Rtl(program)
    demo_cli.fill(chip, RULES)
    chip.load("race.s")
    chip.sleep(TURN - 60 * 60 - chip.c)
    chip.settle()
    begin = chip.c + 400
    uart = Talk(rng, RULES[2], [[rng.getrandbits(8)] for _ in range(40)], begin)
    chip.levels[2] = 1
    chip.attach([uart])
    chip.step(int(uart.end) + 3000 - chip.c)
    assert not any(chip.status(t)["error"] for t in range(2))
    parts = [(chip.race_at, chip.uo6[:])]
    for t in range(2):
        chip.e.stop(t)
    chip.settle()
    chip.sleep(60 * SILENCE)
    chip.levels[:] = [1, 1, 1, 1]
    for t in range(2):
        chip.e.start(t)
    at, since = len(chip.uo6), chip.c
    chip.settle()
    again = chip.c + 400
    spi = Talk(rng, RULES[5], [[rng.getrandbits(8) for _ in range(4)] for _ in range(12)], again)
    chip.attach([spi])
    chip.step(int(spi.end) + 3000 - chip.c)
    assert not any(chip.status(t)["error"] for t in range(2))
    chip.close()
    parts.append((since, chip.uo6[at:]))
    line = []
    for clock, levels in parts:
        first = levels.index(1)
        line += [(b, clock + first + start) for b, start in zip(*uart_decode(levels[first:], BIT))]
    return [(bytes(b for o in talk.objects for b in o), first, talk.end) for talk, first in ((uart, begin), (spi, again))], line


def by_the_clock(sent, line):
    """What is wrong with these bytes, or None.  A host with a clock knows when each byte has come, and then every time has to be the true one, counted from the reset and not modulo 65,536."""
    parser, frames, place = Parser(), [], 0
    for b, start in line:
        frames += parser.feed(bytes([b]), (start + 10 * BIT) / 60)
    if parser.skipped or parser.damaged or parser.buf or not frames:
        return "the line"
    for f in frames:
        slot_begins = line[place + 3][1]                # when its contents are fixed.  formal/age_props.sv: no time is older then than this
        if not 0 <= slot_begins // 60 - f.time <= (demo_cli.OLDEST * BIT + 4 + 1 + 59) // 60:
            return "the times"
        place += len(f.to_bytes())
    for slot, (want, first, last) in zip((2, 5), sent):
        mine = [f for f in frames if f.slot == slot]
        if want[-20:] not in b"".join(f.payload for f in mine):
            return f"slot {slot}"
        if not all(first / 60 - 1 <= f.time <= last / 60 + 1 for f in mine if f.payload):
            return "the times"
    return None


def test_times_over_the_overflow_and_a_long_silence(chip, tmp_path, monkeypatch, capsys):
    """docs/ISA.md, section 7: TS has 16 bits.  The steps are enough for the overflow in the middle of a race, and behind 200 ms of silence `do_parser.py --clock` is right, and so is the visualizer with what that one writes."""
    sent, line = over_the_overflow(chip)
    assert by_the_clock(sent, line) is None
    data = bytes(b for b, _ in line)
    frames, damaged = both(data, tmp_path)              # without a clock
    assert not damaged
    first = [f for f in frames if f.slot == 2]
    assert any(a.ts > b.ts for a, b in zip(first, first[1:])), "no overflow while the UART talks"

    # the same bytes as a serial port delivers them: in pieces, each of them up to 27 ms late.  The parser allows 30, so no piece goes on behind the silence
    rng, pieces, clock, at = random.Random(4), [], [], 0
    while at < len(line):
        size = rng.randrange(1, 40)
        size = next((i for i in range(1, size) if at + i < len(line) and line[at + i][1] - line[at + i - 1][1] > 60 * 1000), size)
        pieces.append(data[at:at + size])
        at += len(pieces[-1])
        clock.append(max(int((line[at - 1][1] / 60 + 10 * BIT / 60 + rng.uniform(0, 27_000)) * 1000), *clock[-1:], 0))
    port, now = iter([*pieces, b""]), iter(clock)

    class Port(io.BytesIO):
        def read1(self, n=-1):
            return next(port)
    monkeypatch.setattr(do_parser.time, "monotonic_ns", lambda: next(now))
    monkeypatch.setattr(do_parser.sys, "stdin", type("In", (), {"buffer": Port()})())
    assert do_parser.main(["--json", "--clock"]) == 0
    text = capsys.readouterr().out
    told = [json.loads(x) for x in text.splitlines()]
    exact = Parser()
    right = [f for b, start in line for f in exact.feed(bytes([b]), (start + 10 * BIT) / 60)]
    assert told == [f.as_dict() for f in right]
    # and what it costs to have no clock: three overflows, for all frames behind the silence and for no other
    assert [a.time - b.time for a, b in zip(right, frames, strict=True)] == [0 if f.slot == 2 else 3 * 65536 for f in frames]

    log, report = str(tmp_path / "log.jsonl"), str(tmp_path / "log.json")
    with open(log, "w", encoding="utf-8") as f:
        f.write(text)
    run("tools/protocol_visualizer.py", "analyze", log, "--json-out", report)
    with open(report, encoding="utf-8") as f:
        seen = json.load(f)
    the_same_frames(right, seen["frames"])
    assert max(b["time_us"] - a["time_us"] for a, b in zip(seen["frames"], seen["frames"][1:])) >= SILENCE and not any("non-monotonic" in x for x in seen["anomalies"])


def test_to_sleep_is_to_wait(chip):
    """`sleep` writes into two registers, so here is the same race behind a wait, clock by clock.  And the control: a microsecond less is not the same."""
    def race(wait):
        rtl = Rtl(chip)
        demo_cli.fill(rtl, RULES)
        rtl.load("race.s")
        wait(rtl)
        rtl.settle()
        talk = Talk(random.Random(2), RULES[2], [[b] for b in range(20)], rtl.c + 400)
        rtl.levels[2] = 1
        rtl.attach([talk])
        del rtl.uo6[:]
        rtl.step(int(talk.end) + 2000 - rtl.c)
        rtl.close()
        return rtl.uo6
    waited = race(lambda rtl: rtl.play([(20_017, CS_N)]))
    assert 0 in waited[waited.index(1):] and race(lambda rtl: rtl.sleep(20_017)) == waited
    assert race(lambda rtl: rtl.sleep(20_017 - 60)) != waited


LATE = {
    "the clock of the frames stops at its end": ("do_stream.sv", "now <= now + 16'd1;", "now <= now + 16'(now != 16'hFFFF);"),
    "the clock of the frames has 15 bits": ("do_stream.sv", "now <= now + 16'd1;", "now <= {1'b0, now[14:0] + 15'd1};"),
}


@pytest.mark.parametrize("name", LATE)
def test_a_clock_that_overflows_wrongly_is_noticed(name, tmp_path):
    """The controls.  A race of 2 ms behind a reset, as in the tests above, passes with both of them."""
    wrong = build(str(tmp_path), *LATE[name])
    assert verdict(*short_race(wrong)) is None
    assert by_the_clock(*over_the_overflow(wrong)) == "the times"
