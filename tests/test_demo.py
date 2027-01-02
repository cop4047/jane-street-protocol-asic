"""scripts/demo_cli.py: it runs, what it says is what it has seen, and it notices when something is wrong."""
import contextlib
import io
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import demo_cli  # noqa: E402
from do_parser import LOST, LOST_LEAD, MERGED, WON, DataObject, Parser  # noqa: E402
from rules import Rule  # noqa: E402


def lines(capsys):
    return [json.loads(line) for line in capsys.readouterr().out.splitlines()]


@pytest.mark.parametrize("seed", range(3))
def test_the_learner(seed, capsys):
    assert demo_cli.main(["learn", "--json", "--seed", str(seed)]) == 0
    got = lines(capsys)
    assert [x["kind"] for x in got] == ["learn"] * 4 + ["result"] and all(x["ok"] for x in got)
    assert all(abs(x["clocks"] / x["true_clocks"] - 1) < .01 for x in got[:4])


def test_the_dictionary(capsys):
    assert demo_cli.main(["rules", "--json"]) == 0
    got = lines(capsys)
    assert [x["slot"] for x in got if x["kind"] == "rule"] == list(range(8)) and got[7]["words"] == [0, 0x7700, 0, 0]
    assert [x["kind"] for x in got[8:]] == ["ends", "twins", "ends", "twins", "replaced", "result"]
    assert [(x["slot"], x["unseen"]) for x in got[8:12:2]] == [(2, []), (4, ["00 in front", "00 behind"])]
    assert [(x["slot"], x["both"]) for x in got[9:12:2]] == [(2, [[4, 7]]), (4, [[2, 7]])]
    assert list(got[12]["seen"]) == ["old", "empty", "new"] and sum(got[12]["seen"].values()) == got[12]["reads"] > 20


def test_a_crc_that_begins_with_another_value_is_an_error(monkeypatch, capsys):
    """The chip has a CRC in slot 4 that begins with ones, and the rule says zeros."""
    read_back = demo_cli.read_back
    monkeypatch.setattr(demo_cli, "read_back", lambda chip, slot: [w | (i == 3 and slot == 4) << 9 for i, w in enumerate(read_back(chip, slot))])
    assert demo_cli.main(["rules", "--json"]) == 1
    assert [x["kind"] for x in lines(capsys) if not x["ok"]] == ["rule", "ends", "result"]


def test_a_wrong_end_of_a_crc_is_an_error(monkeypatch, capsys):
    """A receiver that is told the wrong polynomial, or nothing about the inversion of its data, does not tell the rules apart as the proof says."""
    step = demo_cli.crc_step
    for broken in (lambda crc, poly, bit: step(crc, poly, 0), lambda crc, poly, bit: step(crc, poly ^ 1, bit) & 0xFFFF):
        monkeypatch.setattr(demo_cli, "crc_step", broken)
        assert demo_cli.main(["rules", "--json"]) == 1
        assert "twins" in [x["kind"] for x in lines(capsys) if not x["ok"]]


def test_half_a_rule_is_an_error(monkeypatch, capsys):
    """The host writes the new rule only once."""
    monkeypatch.setattr(Rule, "replacing", Rule.to_bytes)
    assert demo_cli.main(["rules", "--json"]) == 1
    got = lines(capsys)
    assert [x["kind"] for x in got if not x["ok"]] == ["replaced", "result"] and "half a rule" in got[12]["seen"]


def test_a_lane_that_waits_for_too_long_is_an_error(replay):
    for waits in ([(1864, False), (3244, True)], [(1865, False)], [(1, False), (3245, True)], []):
        code, said = replay(waits=waits)
        assert (code, wrong(said)) == ((0, []) if len(waits) == 2 and waits[0][0] == 1864 else (1, ["waits"])), waits


def test_the_stream(tmp_path, capsys):
    """And the captured bytes give the same objects to the parser that a host would use."""
    path = tmp_path / "uo6.bin"
    assert demo_cli.main(["stream", "--json", "--capture", str(path)]) == 0
    got = lines(capsys)
    frames = Parser().feed(path.read_bytes())
    assert len(frames) > 50 and {f.slot for f in frames} >= {0, 1, 2, 7}
    shown = [x for x in got if x["kind"] == "object"]
    everything = [f.as_dict() for f in frames]
    assert shown and all({k: v for k, v in x.items() if k != "kind"} in everything for x in shown)
    assert [x["slot"] for x in got if x["kind"] == "device"] == [1, 0, 2, 7]
    told = {x["slot"]: x["bytes"] for x in got if x["kind"] == "false lead"}
    assert told == {s: sum(len(f.payload) for f in frames if f.slot == s) for s in {f.slot for f in frames} - {0, 1, 2, 7}}, "a wrong lead is not told"


def test_how_much_room_a_device_leaves():
    """By hand, with 6 clocks for a bit of uo6.  And the numbers of the proof are those of formal/run.py."""
    data = ("data", "-", "-", "-")
    assert demo_cli.BAUD == 6
    assert demo_cli.room(Rule(30, data), 1) == (49, 26)                                             # 300 clocks
    assert demo_cli.room(Rule(30, data, bits=7), 1) == (44, 26)                                     # 270
    assert demo_cli.room(Rule(10, ("data", "clock", "frame", "-"), mode="clocked"), 4) == (25, 26)      # 160
    assert demo_cli.room(Rule(10, data, code="manchester", sync=0xD5, crc="crc16+ones+inv"), 6) == (25, 26)
    assert demo_cli.room(Rule(10, data, code="manchester", sync=0xD5, crc="crc16+ones+inv"), 7) == (25, 29)      # 9 bytes with its CRC
    assert demo_cli.room(Rule(10, data, code="manchester", sync=0x3A, crc="crc8"), 7) == (25, 26)
    with open(os.path.join(ROOT, "formal", "run.py"), encoding="utf-8") as f:
        assert f"ENOUGH = {demo_cli.ENOUGH}" in f.read()


@pytest.mark.parametrize("seed, slot", [(104, 3), (105, 1)], ids=["of a rule without a device", "of a rule whose device has gone"])
def test_a_wrong_lead_in_front_of_the_unknown_uart(seed, slot, capsys):
    """Then every slot is tried once more before the learner is asked.  The device has to talk for long enough, or the demo calls a chip wrong that does what docs/ISA.md says."""
    assert demo_cli.main(["stream", "--json", "--seed", str(seed)]) == 0
    got = lines(capsys)
    unknown = next(x for x in got if x["kind"] == "device" and x["slot"] == demo_cli.SLOT_LEARNED)
    assert [x["slot"] for x in got if x["kind"] == "false lead"] == [slot] and unknown["sent"] - unknown["right"] > 350, "no wrong lead: this seed does not show it any more"


def test_one_frame_byte_by_byte(tmp_path, capsys):
    """It is the first one with a payload, as the chip has sent it, and the totals are those of the capture."""
    path = tmp_path / "uo6.bin"
    assert demo_cli.main(["stream", "--json", "--seed", "2", "--capture", str(path)]) == 0
    got, wire = lines(capsys), path.read_bytes()
    frames = Parser().feed(wire)
    (one,), (totals,) = ([x for x in got if x["kind"] == kind] for kind in ("frame", "totals"))
    raw = bytes.fromhex(one["bytes"])
    assert raw in wire and Parser().feed(raw)[0].payload == next(f.payload for f in frames if f.payload) and one["crc"] == raw[-1]
    assert totals == {"kind": "totals", "frames": len(frames), "bytes": len(wire), "payload": sum(len(f.payload) for f in frames), "lost": sum(f.lost for f in frames)}


def test_the_age_of_the_times_has_a_limit(monkeypatch, capsys):
    """340 bits of 6 clocks, and a few clocks: 35 us.  A demo that believed in less would call the chip wrong."""
    assert demo_cli.main(["stream", "--json"]) == 0
    (ages,) = (x for x in lines(capsys) if x["kind"] == "ages")
    assert ages["limit"] == 35 and 3 <= ages["oldest"] <= 35
    monkeypatch.setattr(demo_cli, "OLDEST", 20)
    assert demo_cli.main(["stream", "--json"]) == 1
    assert [x["ok"] for x in lines(capsys) if x["kind"] == "ages"] == [False]


def test_a_frame_that_was_not_on_the_wire_is_an_error():
    frame, said = DataObject(0x11, 1, 0x15, 64, b"abc"), []
    for line in (b"\x00" + frame.to_bytes() + b"\x00", frame.to_bytes()[:-1] + b"\x00"):
        demo_cli.anatomy(frame, line, lambda text, **fields: said.append(fields["ok"]))
    assert said == [True, False]


@pytest.mark.parametrize("wrong_part", (None, "rules"))
def test_all_parts_side_by_side(wrong_part, monkeypatch, capsys):
    """What the three say comes in order, and one that is wrong is enough."""
    monkeypatch.setattr(demo_cli, "ProcessPoolExecutor", ThreadPoolExecutor)
    for name, function in (("learn", "learn"), ("rules", "show_rules"), ("stream", "stream")):
        monkeypatch.setattr(demo_cli, function, lambda seed, out, *capture, name=name: out(name, kind=name, seed=seed, capture=list(capture)) or name != wrong_part)
    assert demo_cli.main(["--json", "--seed", "5", "--capture", "x"]) == (wrong_part is not None)
    assert lines(capsys) == [{"kind": "learn", "seed": 5, "capture": []}, {"kind": "rules", "seed": 5, "capture": []}, {"kind": "stream", "seed": 5, "capture": ["x"]}, {"kind": "result", "ok": wrong_part is None}]


def test_a_wrong_verdict_is_an_error(monkeypatch, capsys):
    """The devices are 5 % slower than they say."""
    talk = demo_cli.Talk
    monkeypatch.setattr(demo_cli, "Talk", lambda *a, **kw: talk(*a, **{**kw, "error": -.05}))
    assert demo_cli.main(["learn"]) == 1
    assert "WRONG" in capsys.readouterr().out


@pytest.mark.parametrize("byte, change", [(1, 0x01), (0, 0x01), (0, 0x04), (2, 0xFF)], ids=["not credible", "mode", "line code", "pins"])
def test_each_part_of_a_verdict_counts(byte, change, monkeypatch, capsys):
    """The rate is right, and one other thing is not."""
    class Liar(demo_cli.Chip):
        def until(self, what, limit):
            there = super().until(what, limit)
            self.from_chip[0][byte] ^= change
            return there
    monkeypatch.setattr(demo_cli, "Chip", Liar)
    assert demo_cli.main(["learn", "--json"]) == 1
    got = lines(capsys)
    assert [x["ok"] for x in got] == [False] * 5 and all(abs(x["clocks"] / x["true_clocks"] - 1) < .01 for x in got[:4])


def test_no_answer_is_an_error(monkeypatch, capsys):
    monkeypatch.setattr(demo_cli.Chip, "until", lambda self, what, limit: False)
    assert demo_cli.main(["learn", "--json"]) == 1
    assert [x["ok"] for x in lines(capsys)] == [False] * 5


# ------------------------------------------------------------------ the stream, once, and then again with something wrong in what the chip has said
@pytest.fixture(scope="module")
def replay():
    """Runs the judgement of the demo on one recorded race: replay(bytes of uo6 -> other bytes, words of slot 7 -> other words) gives (exit code, its lines)."""
    class Recorder(demo_cli.Chip):
        def attach(self, talks):
            self.begin = self.c
            super().attach(talks)
    chips, learned = [], []
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(demo_cli, "Chip", lambda: chips.append(Recorder()) or chips[-1])
        read_back = demo_cli.read_back
        mp.setattr(demo_cli, "read_back", lambda chip, slot: learned.append(read_back(chip, slot)) or learned[-1])
        with contextlib.redirect_stdout(io.StringIO()):
            assert demo_cli.main(["stream", "--json"]) == 0
    (chip,), (words,) = chips, learned

    class Recorded:
        c, uo6, race_at, waits = chip.begin, chip.uo6, chip.race_at, chip.waits

        def load(self, *a):
            pass
        attach = step = load

    def again(wire=lambda data: data, slot7=lambda words: words, waits=None):
        with pytest.MonkeyPatch.context() as mp:
            mp.setattr(Recorded, "waits", chip.waits if waits is None else waits)
            decode = demo_cli.uart_decode
            mp.setattr(demo_cli, "Chip", Recorded)
            mp.setattr(demo_cli, "fill", lambda chip, rules: None)
            mp.setattr(demo_cli, "read_back", lambda chip, slot: slot7(list(words)))
            mp.setattr(demo_cli, "uart_decode", lambda *a: (list(wire(bytes((got := decode(*a))[0]))), got[1]))
            with contextlib.redirect_stdout(io.StringIO()) as text:
                code = demo_cli.main(["stream", "--json"])
        return code, [json.loads(line) for line in text.getvalue().splitlines()]
    return again


def wrong(said):
    """What the demo has called wrong, without the line that sums it up."""
    return [x.get("slot", x["kind"]) for x in said if x.get("ok") is False and x["kind"] != "result"]


def test_the_replay_is_the_race(replay):
    """The control for the tests behind it: unchanged, everything is right."""
    code, said = replay()
    assert code == 0 and wrong(said) == [] and sum(x["kind"] == "device" for x in said) == 4


def test_bytes_that_belong_to_no_frame_are_an_error(replay):
    code, said = replay(lambda data: b"\x00" + data)
    assert code == 1 and wrong(said) == ["line"]


def test_a_damaged_frame_is_an_error(replay):
    code, said = replay(lambda data: data[:-1] + bytes([data[-1] ^ 1]))
    assert code == 1 and "line" in wrong(said)


def changed(data, slot, change):
    """The frames of a slot behind the first one of each lead, changed, with a CRC that fits."""
    return b"".join((change(f) if f.slot == slot and not f.won else f).to_bytes() for f in Parser().feed(data))


@pytest.mark.parametrize("slot", (0, 1, 2, 7))
def test_a_byte_that_is_lost_or_wrong_is_an_error(slot, replay):
    code, said = replay(lambda data: changed(data, slot, lambda f: DataObject(f.do_id, f.slot, f.flags | LOST, f.ts, f.payload)))
    assert code == 1 and wrong(said) == [slot]
    code, said = replay(lambda data: changed(data, slot, lambda f: DataObject(f.do_id, f.slot, f.flags, f.ts, bytes(b ^ 0xFF for b in f.payload))))
    assert code == 1 and wrong(said) == [slot]


def test_a_time_that_goes_back_is_an_error(replay):
    """By one microsecond, in one frame, with a CRC that fits.  Nothing else is wrong with it."""
    def older(data):
        frames = Parser().feed(data)
        k = next(i for i, f in enumerate(frames) if i and f.payload)
        frames[k] = DataObject(frames[k].do_id, frames[k].slot, frames[k].flags, frames[k - 1].ts - 1 & 0xFFFF, frames[k].payload)
        return b"".join(f.to_bytes() for f in frames)
    code, said = replay(older)
    assert code == 1 and wrong(said) == ["times"]


@pytest.mark.parametrize("change", (lambda w: [round(w[0] * 1.02), *w[1:]], lambda w: [w[0], w[1] ^ 0x100, *w[2:]]), ids=["rate", "DO_ID"])
def test_a_wrong_slot_7_is_an_error(change, replay):
    code, said = replay(slot7=change)
    assert code == 1 and wrong(said) == ["learned"]


def test_a_time_that_is_too_old_is_an_error(replay):
    """All of them by 40 us, so none goes back."""
    code, said = replay(lambda data: b"".join(DataObject(f.do_id, f.slot, f.flags, f.ts - 40 & 0xFFFF, f.payload).to_bytes() for f in Parser().feed(data)))
    assert code == 1 and wrong(said) == ["ages"]


@pytest.mark.parametrize("which, flag, named", ((lambda f: not f.payload, LOST_LEAD, ["bare", "leads"]), (lambda f: len(f.payload) == 1 and not f.merged, MERGED, ["bare"])), ids=["an empty frame that is not the last", "two objects in one byte"])
def test_a_frame_without_a_reason_is_an_error(which, flag, named, replay):
    """Without its mark the last frame of a lead is an empty frame without a reason, and the lead has no end."""
    def other(data):
        frames = Parser().feed(data)
        k = next(i for i, f in enumerate(frames) if which(f))
        frames[k] = DataObject(frames[k].do_id, frames[k].slot, frames[k].flags ^ flag, frames[k].ts, frames[k].payload)
        return b"".join(f.to_bytes() for f in frames)
    code, said = replay(other)
    assert code == 1 and wrong(said) == named


@pytest.mark.parametrize("which, flag", ((lambda f: f.won, WON), (lambda f: f.lost_lead, LOST_LEAD), (lambda f: not f.won and not f.lost_lead, WON)), ids=["no beginning", "no end", "a second beginning"])
def test_leads_that_mix_are_an_error(which, flag, replay):
    def other(data):
        frames = Parser().feed(data)
        k = [i for i, f in enumerate(frames) if which(f)][1]
        frames[k] = replace(frames[k], flags=frames[k].flags ^ flag)
        return b"".join(f.to_bytes() for f in frames)
    code, said = replay(other)
    assert code == 1 and "leads" in wrong(said)


def test_a_wrong_rule_is_an_error(monkeypatch, capsys):
    fill = demo_cli.fill
    monkeypatch.setattr(demo_cli, "fill", lambda chip, rules: fill(chip, {**rules, 3: rules[1]}))
    assert demo_cli.main(["rules"]) == 1
    assert capsys.readouterr().out.count("WRONG") == 2          # the slot, and the last line


def test_as_a_program():
    r = subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "demo_cli.py"), "rules"], capture_output=True, text=True, cwd=os.path.dirname(ROOT))
    assert r.returncode == 0 and "golden model, not RTL" in r.stdout, r.stderr
    assert subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "demo_cli.py"), "rules", "--capture", "x"], capture_output=True).returncode == 2
