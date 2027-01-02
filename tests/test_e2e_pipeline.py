"""From the pins of the RTL to the three programs that read its data objects: toolchain/do_parser.py, scripts/demo_cli.py and tools/protocol_visualizer.py.

The other tests of these programs take their bytes from model/emu_model.py, and the tests of the RTL in tb/ have the parser only.  Here the files of src/ run in Icarus (tb/pipe.v), a host loads the programs and the rules over SPI, devices
talk on ui0 to ui3, and what the three programs get is what uo6 has done.  The model takes no part: `Rtl` stands in for the chip of the demo, which then judges the RTL by its own rules, all of them.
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

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import demo_cli  # noqa: E402
from board import Talk, uart_decode  # noqa: E402
from do_parser import Parser  # noqa: E402
from rules import Rule  # noqa: E402

pytestmark = pytest.mark.skipif(not (shutil.which("iverilog") and shutil.which("vvp")), reason="needs Icarus Verilog")

STATUS, WPROG, PUSH, POP, RUN = 0, 1, 3, 4, 5           # docs/HOST.md
SCK, MOSI, CS_N = 0x20, 0x40, 0x80
HALF = 4                                                # clocks: SCK is clk / 8
BIT = demo_cli.BAUD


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
                if drain or self.waiting:
                    for _ in range(n):
                        self.watch([bool(drain & 1), bool(drain & 2)])
        assert seen == self.c and not ends
        self.miso = miso[-1]
        return miso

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


def test_the_visualizer_reads_the_recording_of_the_simulator(chip, tmp_path):
    """$dumpvars, and nothing between that and the program: it finds the clock, the UART on uo6 with its rate, and the device on ui0 to ui3 by itself."""
    vcd, report = str(tmp_path / "pins.vcd"), str(tmp_path / "report.json")
    sent, data = short_race(chip, f"+vcd={vcd}")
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
