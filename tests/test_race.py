"""Rules, race and data objects: toolchain/rules.py and toolchain/do_parser.py against values written out by hand, and the decisions of the race on the model.
The protocols on the pins are in tb/board.py; test_examples.py runs those."""
import copy
import inspect
import io
import json
import os
import random
import sys
import textwrap
from collections import Counter
from dataclasses import replace
from fractions import Fraction

import pytest

import asm
import do_parser
import emu_model
import isa
import rules
from do_parser import DataObject, Parser, crc8
from emu_model import CrcHunter, Emu, Learner, Race, Rules
from rules import Rule

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tb"))
from board import out_of_turn, race_hot, run_on_model, uart_decode  # noqa: E402

GOOD, PROOF, BAD, ON, OFF, SLOT, AUTO = (1 << i for i in range(7))


# ------------------------------------------------------------------ parser
def frame(payload=b"\x42", do_id=0x10, slot=3, flags=1, ts=0x1234):
    return DataObject(do_id, slot, flags, ts, bytes(payload)).to_bytes()


def test_the_crc_has_its_published_check_value():
    assert crc8(b"123456789") == 0xF4


def test_a_frame_by_hand():
    body = bytes([0x10, 3, 0b01_0_0_1_0_0_1 | 0x40, 0x34, 0x12, 2, 0xDE, 0xAD])
    (f,) = Parser().feed(b"\xAA\x55" + body + bytes([crc8(body)]))
    assert (f.do_id, f.slot, f.ts, f.payload) == (0x10, 3, 0x1234, b"\xDE\xAD")
    assert (f.won, f.lost_lead, f.lane, f.lost, f.merged, f.errors, f.mode) == (True, False, 0, True, False, False, "clocked")
    assert f.to_bytes() == b"\xAA\x55" + body + bytes([crc8(body)])


def test_every_flag_by_itself():
    """docs/ISA.md, section 7, FLAGS: 0 first frame, 1 last one, 2 lane, 3 lost, 4 more than one object, 5 bad words, 7:6 mode.  Each value of the byte, and each name is there if and only if its bit is."""
    names = {"won": 0, "lost_lead": 1, "lost": 3, "merged": 4, "errors": 5}
    for flags in range(256):
        (f,) = Parser().feed(frame(flags=flags))
        told, text = f.as_dict(), str(f).split()
        for name, bit in names.items():
            want = bool(flags >> bit & 1)
            assert (getattr(f, name), told.get(name, False), name in text) == (want, want, want), (flags, name)
        assert f.lane == told["lane"] == flags >> 2 & 1
        assert f.mode == told["mode"] == ("single", "clocked", "differential", "redundant")[flags >> 6]


def test_the_limits_of_a_header_do_not_depend_on_the_crc():
    """The chip never sends LEN above 16 or a slot above 7.  Such a frame is refused although its CRC fits, and as soon as its header is there; the values at the limits are taken."""
    for good in frame(bytes(16), slot=7), frame(b"", slot=0):
        p = Parser()
        assert len(p.feed(good)) == 1 and not (p.damaged or p.skipped or p.buf)
    for bad in frame(bytes(17)), frame(bytes(255)), frame(b"", slot=8), frame(b"", slot=255):
        p = Parser()
        assert p.feed(bad[:8]) == [] and p.damaged == 1 and p.skipped == 8, "it is not refused at once"
        assert Parser().feed(bad) == [], "in one piece, with a CRC that fits"
        assert p.feed(bad[8:]) == [] and [f.payload for f in p.feed(frame(b"ok"))] == [b"ok"]


def test_what_is_thrown_away_is_counted():
    p = Parser()
    broken = bytearray(frame(b"abc"))
    broken[-1] ^= 1
    assert [f.payload for f in p.feed(b"\x01\x02" + bytes(broken) + frame(b"x") + bytes(broken) + frame(b"y"))] == [b"x", b"y"]
    assert (p.damaged, p.skipped) == (2, 2 + 2 * len(broken))


def test_a_piece_may_end_between_aa_and_55():
    """Whatever is in front of the AA.  A serial port cuts the stream anywhere."""
    for junk in b"", b"\x00", b"\x01\x02\x03", b"\xAA":
        p = Parser()
        data = junk + frame(b"ok")
        assert p.feed(data[:len(junk) + 1]) == [] and [f.payload for f in p.feed(data[len(junk) + 1:])] == [b"ok"], junk
        assert (p.skipped, p.damaged) == (len(junk), 0)


def test_every_bit_of_the_time():
    for ts in [0, 0xFFFF, *(1 << i for i in range(16))]:
        p = Parser()
        first, second = p.feed(frame(ts=0) + frame(ts=ts))
        assert (first.ts, second.ts, second.time) == (0, ts, ts)


def test_pieces_of_any_size():
    data = b"".join(frame(bytes(range(n)), ts=n) for n in range(17))
    for size in (1, 2, 3, 7, 1000):
        p, out = Parser(), []
        for i in range(0, len(data), size):
            out += p.feed(data[i:i + size])
        assert [len(f.payload) for f in out] == list(range(17)) and not (p.skipped or p.damaged or p.buf)


def test_sync_bytes_inside_a_payload_do_not_matter():
    data = frame(frame(b"\x01")) + frame(b"\xAA\x55\xAA")
    assert [f.payload for f in Parser().feed(data)] == [frame(b"\x01"), b"\xAA\x55\xAA"]


def test_every_damaged_byte_costs_one_frame_only():
    one, two, three = frame(b"abc", ts=1), frame(b"defg", ts=2), frame(b"hi", ts=3)
    for at in range(len(two)):
        for wrong in (two[at] ^ 0x01, two[at] ^ 0x80, 0xAA, 0x00):
            if wrong != two[at]:
                broken = two[:at] + bytes([wrong]) + two[at + 1:]
                got = Parser().feed(one + broken + three + bytes(30))      # the rest of a wrong length has to come from somewhere
                assert [f.payload for f in got] == [b"abc", b"hi"], (at, wrong)
    for cut in range(1, len(two)):
        got = Parser().feed(one + two[:cut] + three + bytes(30))
        assert [f.payload for f in got] == [b"abc", b"hi"], cut


def test_an_impossible_header_does_not_hold_up_what_follows():
    for head in "AA5500FF00000010", "AA550001000000FF":
        assert [f.payload for f in Parser().feed(bytes.fromhex(head) + frame(b""))] == [b""]


def test_a_capture_that_begins_and_ends_anywhere():
    p = Parser()
    assert [f.payload for f in p.feed(frame(b"xy")[4:] + frame(b"ok") + b"\xAA")] == [b"ok"]
    assert p.buf == b"\xAA", "it may be the first byte of the next frame"
    assert [f.payload for f in p.feed(frame(b"z")[1:])] == [b"z"]


def test_time_goes_on_behind_16_bits():
    p = Parser()
    got = p.feed(b"".join(frame(ts=t) for t in (65000, 65500, 200, 100 + 40000, 10)))
    assert [f.time for f in got] == [65000, 65500, 65736, 105636, 131082]


def test_the_command_line(tmp_path, capsys):
    path = tmp_path / "capture.bin"
    path.write_bytes(b"\x00" + frame(b"\x01\x02", flags=9))
    assert do_parser.main([str(path), "--json"]) == 0
    out, err = capsys.readouterr()
    assert json.loads(out) == {"do": 16, "slot": 3, "lane": 0, "mode": "single", "us": 0x1234, "payload": "0102", "won": True, "lost": True}
    assert err == "1 bytes outside of frames, 0 damaged frames\n"
    assert do_parser.main([str(path)]) == 0
    assert "01 02 won lost" in capsys.readouterr().out


# ------------------------------------------------------------------ rules
def test_the_words_of_a_rule_by_hand():
    r = Rule(Fraction(60_000_000, 115200), ("clock", "-", "data", "frame"), 0xA7, "clocked", "manchester", 7, 0xD5, "crc16+ones+inv", True, True, True)
    #                              len  code mode frame data - clock     datainv clkinv msb crc{valid 11 ones inv} sync
    assert r.words()[2:] == [0b0111_10_01_11_10_00_01, 0b1_1_1_1_11_1_1_11010101]
    d, n = r.words()[0], r.words()[1] & 0xFF
    assert Fraction(d, n) == Fraction(3125, 6) and r.words()[1] >> 8 == 0xA7
    assert Rule(20, ("data",)).words()[2:] == [0b1000_00_00_00_00_00_10, 0]
    assert Rule(20, bits=16).words()[2] >> 12 == 0


@pytest.mark.parametrize("clocks", [15, 26.04, 130.2, 520.8333, 6250, 65535, Fraction(60_000_000, 921600), 2, 2.5, 4000.07, Fraction(100000, 3), 65534.6])
def test_the_bit_time_is_near_enough(clocks):
    n, d = rules.ratio(clocks)
    assert 1 <= n <= 255 and 256 <= d <= 65535 and abs(Fraction(d, n) / Fraction(clocks) - 1) < Fraction(1, 2000)


@pytest.mark.parametrize("bad", [dict(clocks=0.5), dict(clocks=1.9), dict(clocks=70000), dict(clocks=65535.4), dict(clocks=43691, code="manchester"), dict(pins=("-",)), dict(pins=("data", "clock", "clock")),
                                 dict(pins=("data",) * 3), dict(pins=("data", "clok")), dict(mode="clocked", pins=("data", "clock")), dict(bits=0), dict(bits=17), dict(sync=256), dict(do_id=-1), dict(crc="crc7"), dict(crc="crc8+x"),
                                 dict(pins=("data",) * 5)])
def test_rules_that_do_not_fit(bad):
    with pytest.raises(ValueError):
        Rule(**bad).words()


def test_the_command_line_of_the_rules(capsys):
    text = "slot=5 rate=1000000 pins=-,data do=0x21 mode=single code=levels bits=7 crc=crc8 sync=0x11 msb clkinv datainv"
    slot, rule = rules.parse(text)
    assert (slot, rule) == (5, Rule(Fraction(60), ("-", "data"), 0x21, "single", "levels", 7, 0x11, "crc8", True, True, True))
    data = rule.to_bytes(slot)
    assert data[0] == 5 and [data[i] | data[i + 1] << 8 for i in range(1, 9, 2)] == rule.words()
    assert rules.main([text]) == 0 and data.hex(" ") in capsys.readouterr().out
    for wrong in ("rate=9600", "slot=1 colour=red", "slot=1 bits=99", "slot=1 mode=x", "slot=9", "slot=1 rate=0", "slot=1 pins=foo"):
        assert rules.main([wrong]) == 1, wrong
    assert rules.main([]) == 2


# ------------------------------------------------------------------ dictionary
def test_what_a_receiver_reads_from_its_rule():
    e, t = Rules(), {name: isa.SIGS[name] for name in isa.SIGS}
    e.slots[2] = Rule(30, ("data",), 9, code="manchester", bits=7, crc="crc16+ones+inv").words()
    e.slots[3] = Rule(30, ("clock", "data", "frame"), 9, "clocked", bits=8, msb=True).words()
    assert [e.read(2, t[r]) for r in ("r_len", "r_shift", "r_poly", "r_init")] == [7, 9, 0x8408, 0xFFFF]
    assert e.read(2, t["r_cfg"]) == 1 << 13 | 2 << 11 | 1 << 10 | 1 << 7
    assert [e.read(3, t[r]) for r in ("r_len", "r_shift", "r_poly", "r_init", "r_left", "r_cfg")] == [8, 0, 0, 0, 0, 0x0020]
    assert e.read(3, t["r_n"]) == e.slots[3][1] & 0xFF


@pytest.mark.parametrize("name,width,poly", [("crc5", 5, 0x05), ("crc8", 8, 0x07), ("crc15", 15, 0x4599), ("crc16", 16, 0x1021)])
@pytest.mark.parametrize("ones", [0, 1])
@pytest.mark.parametrize("inverted", [0, 1])
def test_what_is_left_in_the_crc_register(name, width, poly, ones, inverted):
    """r_init, r_poly and r_left against the CRC by the textbook."""
    e = Rules()
    e.slots[0] = Rule(30, crc=name + "+ones" * ones + "+inv" * inverted).words()
    bits = [int(b) for b in "1011000111010110010111"]
    r = (1 << width) - 1 if ones else 0
    for b in bits:
        r = (r << 1 ^ (poly if (r >> width - 1 ^ b) & 1 else 0)) & (1 << width) - 1
    bits += [(r >> i & 1) ^ inverted for i in range(width - 1, -1, -1)]
    crc = e.read(0, isa.SIGS["r_init"])
    for b in bits:                             # the register of a thread: shifts right
        crc = crc >> 1 ^ (e.read(0, isa.SIGS["r_poly"]) if (crc ^ b) & 1 else 0)
    assert crc == e.read(0, isa.SIGS["r_left"])


@pytest.mark.parametrize("name, zeros, marks", [("crc5", 31, 31), ("crc8", 127, 254), ("crc15", 127, 254), ("crc16", 32767, 65534)])
def test_bits_too_many_at_an_end(name, zeros, marks):
    """How many equal bits too many, in front of a frame or behind it, nobody notices: from what a receiver reads from the rule.  The table of docs/FIRMWARE.md, and a_ends in formal/dict_props.sv.  On the RTL: test_bits_too_many_at_the_ends_of_a_frame."""
    for ones in range(2):
        for inverted in range(2):
            e = Rules()
            e.slots[0] = Rule(30, crc=name + "+ones" * ones + "+inv" * inverted).words()
            poly, *ends = (e.read(0, isa.SIGS[r]) for r in ("r_poly", "r_init", "r_left"))
            for begin, never in zip(ends, (not ones, not inverted)):
                for bit, period in enumerate((1 if never else zeros, marks)):
                    crc, n = emu_model.crc_step(begin, poly, bit), 1
                    while crc != begin:
                        crc, n = emu_model.crc_step(crc, poly, bit), n + 1
                    assert n == period, (ones, inverted, begin, bit)
    with open(os.path.join(ROOT, "docs", "FIRMWARE.md"), encoding="utf-8") as f:
        assert f"| CRC-{name[3:]} | {zeros:,} | {marks:,} |" in f.read()


def test_the_pins_have_the_names_of_their_roles():
    r = Rules()
    r.slots[0] = Rule(30, ("frame", "data", "clock", "data"), clkinv=True).words()
    for pins in range(16):
        frame_, first, clock, more = (pins >> i & 1 for i in range(4))
        assert r.pins(0, 0xA0 | pins, 0x50 | pins) == (0xA0 | first | (clock ^ 1) << 1 | frame_ << 2 | more << 3, 0x50 | first | clock << 1 | frame_ << 2 | more << 3)
    r.slots[1] = [256, 1, 0, 1 << 15]
    assert r.pins(1, 15, 15) == (1, 0), "a role that no pin has reads as 0, before the inversion"


# ------------------------------------------------------------------ race
class Bench:
    """A race with commands and bytes from the test instead of programs."""

    def __init__(self, slots, auto=0, bit=1):
        self.rules, self.learner = Rules(), Learner()
        for slot, rule in slots.items():
            self.rules.slots[slot] = rule.words()
        self.race, self.log, self.line = Race(self.rules), [], []
        self.race.step((1, 1), False, [ON | auto * AUTO, None], [None, None], bit - 1, self.learner)

    def __call__(self, a=None, b=None, edge=False, push=(None, None), n=1):
        for _ in range(n):
            kill, arm, learned = self.race.step((1, 1), edge, [a, b], list(push), None, self.learner)
            self.log += [f"kill {t}" for t in range(2) if kill[t]] + ["arm"] * arm + ["learned"] * learned
            self.line.append(self.race.tx)

    def word(self, t, report=GOOD, data=0x42):
        for _ in range(2 if report == PROOF else 1):           # one byte alone would be the CRC
            self(push=[data if i == t else None for i in range(2)])
        self(*[report if i == t else None for i in range(2)])

    def leader(self):
        return self.race.leader if self.race.locked else None


WEAK, SURE = Rule(20, ("data",), 1), Rule(20, ("data", "clock", "frame"), 2, "clocked")


def test_a_leader_needs_eight_good_words():
    b = Bench({0: WEAK})
    for i in range(8):
        assert b.leader() is None, i
        b.word(0)
    b()
    assert b.leader() == 0


def test_words_of_a_clocked_or_a_proven_rule_count_four_times():
    for rule, report in ((SURE, GOOD), (Rule(20, crc="crc8"), PROOF)):
        b = Bench({1: rule})
        b.word(1, report)
        assert b.leader() is None and b.race.lane[1].score == 4
        b.word(1, report)
        b()
        assert b.leader() == 1
    b = Bench({1: WEAK})
    b.word(1, PROOF)
    assert b.race.lane[1].score == 1, "without a CRC in the rule there is no proof"


def test_a_good_report_without_a_byte_is_worth_nothing():
    b = Bench({0: WEAK})
    b(GOOD, n=100)
    assert b.race.lane[0].score == 0 and b.leader() is None


def test_nobody_leads_as_long_as_both_are_about_as_good_and_then_lane_0():
    b = Bench({0: WEAK, 1: WEAK})
    for _ in range(14):
        b.word(1)
        b.word(0)
        assert b.leader() is None
    b.word(0)
    b.word(1)
    b(n=2)
    assert b.leader() == 0


def test_better_proof_takes_over_and_worse_does_not():
    b = Bench({0: WEAK, 1: SURE})
    for _ in range(20):
        b.word(0)
    assert b.leader() == 0
    for _ in range(3):
        b.word(1)
    assert b.leader() == 0
    b.word(1)
    b(n=2)
    assert b.leader() == 1
    b(n=1000)                                  # the last frame of lane 0 is out
    for _ in range(40):
        b.word(0)
    assert b.leader() == 1


def test_one_bad_word_is_forgiven_two_are_not():
    b = Bench({0: WEAK})
    for _ in range(20):
        b.word(0)
    b.word(0, BAD)
    assert b.leader() == 0
    for _ in range(8):
        b.word(0)
    b.word(0, BAD)
    assert b.leader() == 0
    b.log.clear()
    b.word(0, BAD)
    assert b.leader() is None and "kill 0" in b.log


def test_the_watchdog_counts_edges_not_time():
    b = Bench({0: WEAK})
    for _ in range(9):
        b.word(0)
    b(n=100_000)
    assert b.leader() == 0, "a line at rest is no reason to look for other rules"
    b(edge=True, n=63)
    assert b.leader() == 0
    b(edge=True)
    assert b.leader() is None


def test_the_next_rules_after_four_bad_words_or_enough_edges():
    b = Bench({0: WEAK, 4: WEAK, 6: WEAK, 3: SURE})
    for expected in (4, 6, 0, 4):
        for _ in range(4):
            b.word(0, BAD)
        assert b.race.lane[0].slot == expected and b.log == ["kill 0"]
        b.log.clear()
    b(edge=True, n=255)
    assert b.race.lane[0].slot == 4
    b(edge=True)
    assert b.race.lane[0].slot == 6
    assert b.race.lane[1].slot == 3 and b.log.count("kill 1") == 4, "a clocked rule has 64 edges, and this lane has no other one"


def test_a_lane_that_lost_tries_its_next_slot_when_its_last_frame_is_out():
    b = Bench({0: WEAK, 2: WEAK})
    for _ in range(9):
        b.word(0)
    b(edge=True, n=64)
    lane = b.race.lane[0]
    assert lane.drain and lane.slot == 0
    b.log.clear()
    b(n=2000)
    assert b.race.lane[0].slot == 2 and not b.race.lane[0].drain and b.log.count("kill 0") > 100, "the thread is held until then"


def test_the_learner_is_asked_when_every_slot_has_failed():
    for auto in 0, 1:
        b = Bench({0: WEAK, 2: WEAK, 1: SURE}, auto)
        for _ in range(8):
            b.word(0, BAD)
        assert "arm" not in b.log, "lane 1 has not tried its rules"
        for _ in range(4):
            b.word(1, BAD)
        assert b.log.count("arm") == auto


def test_after_a_lead_every_slot_is_tried_before_the_learner():
    """The other lane is somewhere among its slots when the signal changes.  What it had begun there does not count."""
    for ahead in range(4):
        b = Bench({0: WEAK, 2: WEAK, 4: WEAK, 6: WEAK, 1: SURE}, auto=1)
        for _ in range(4):
            b.word(1)
        b()
        assert b.leader() == 1
        for _ in range(4 * ahead):
            b.word(0, BAD)
        b(edge=True, n=64)
        assert b.leader() is None and b.race.lane[0].slot == 2 * ahead
        b(n=2000)
        b.log.clear()
        tried = []
        while "arm" not in b.log:
            tried.append(b.race.lane[0].slot)
            for _ in range(4):
                b.word(0, BAD)
                b.word(1, BAD)
        assert set(tried[1:]) == {0, 2, 4, 6}


def test_a_verdict_gets_time_to_prove_itself():
    """The lanes go on with their slots while the learner measures.  That they are through with them again must not count against the new rules."""
    b = Bench({0: WEAK}, 1)
    for _ in range(9):                         # lane 0 is through several times
        b.word(0, BAD)
        b.word(1, BAD)
    b.learner = verdict(1)
    b()
    assert b.log.count("learned") == 1
    b.log.clear()
    for _ in range(12):
        b.word(0, BAD)
    b(edge=True, n=60)
    assert not {"arm", "learned", "kill 1"} & set(b.log)


def test_a_race_needs_both_threads():
    b = Bench({0: WEAK, 1: WEAK})
    b.race.step((1, 0), False, [None] * 2, [None] * 2, None, b.learner)
    assert not b.race.on
    b.race.step((0, 1), False, [None, ON | AUTO], [None] * 2, None, b.learner)
    assert not b.race.on and not b.race.auto
    b.race.step((1, 1), False, [ON | AUTO, OFF | SLOT | 5 << 8], [None] * 2, None, b.learner)
    assert not b.race.on and not b.race.auto and b.race.lane[1].slot == 5


def test_the_crc_of_an_object_with_a_hole_is_not_taken_for_data():
    b = Bench({0: Rule(20, ("data",), 1, crc="crc8")}, bit=20)
    for _ in range(3):
        b.word(0, PROOF)
        b.word(0, PROOF)
    lane = b.race.lane[0]
    while not b.race.keeps[0]:
        b()
    while len(lane.valid) + len(lane.new) < 16:
        b(push=(0xD0, None))
    b(push=(0xEE, None))                       # does not fit any more
    assert lane.cut
    while len(lane.valid) + len(lane.new) > 10:
        b()
    b(push=(0xCC, None), n=2)                  # the CRC would
    b(PROOF)
    assert 0xCC not in lane.valid and lane.lost and not lane.cut


def test_half_a_crc_is_not_taken_for_data():
    b = Bench({0: Rule(20, ("data",), 1, crc="crc16")}, bit=20)
    lane = b.race.lane[0]

    def frame(*data, report=PROOF):
        for v in data:
            b(push=(v, None))
        b(report)
    for i in range(3):
        frame(i, 0xC0, 0xC1)
    assert lane.valid == [0, 1, 2]
    while not b.race.keeps[0]:
        b()
    frame(*range(10, 18), 0xC0, 0xC1)
    frame(*range(20, 24), 0xC0, 0xC1)          # 15 are there: the second half finds no place
    assert lane.valid == [0, 1, 2, *range(10, 18), *range(20, 24)] and lane.lost


def test_a_frame_longer_than_the_buffer_does_not_cost_the_lead_but_one_without_an_end_does():
    b = Bench({1: SURE})
    for _ in range(4):
        b.word(1)
    for _ in range(25):
        b(push=(None, 7))
        b(edge=True, n=16)
    assert b.leader() == 1
    b(None, GOOD)
    assert b.leader() == 1
    for _ in range(40):
        b(push=(None, 7))
        b(edge=True, n=16)
    assert b.leader() is None


def test_a_leader_whose_objects_find_no_space_keeps_the_lead():
    b = Bench({1: SURE}, bit=200)
    lane = b.race.lane[1]
    for _ in range(4):
        b.word(1)
    while not b.race.keeps[1]:
        b()
    while len(lane.valid) < 16:
        b.word(1)
    for _ in range(6):
        for _ in range(8):
            b(push=(None, 7))
            b(edge=True, n=16)                 # an object of 128 edges, and nothing of it is kept
        assert lane.cut and not lane.new
        b(None, GOOD)
        assert not lane.cut and not lane.idle
        b(edge=True, n=3)
        assert b.leader() == 1 and len(lane.valid) == 16


# ------------------------------------------------------------------ how much room on uo6 is enough
ENOUGH = {8: 26, 9: 29, 10: 34, 11: 41, 12: 57, 13: 103}       # bytes of an object: bits of uo6 from one byte to the next, proven by formal/enough_props.sv
TOO_FAST = {1: 25, 8: 25, 9: 28, 10: 32, 11: 40, 12: 55, 13: 100}      # and with these a byte is lost


def steady(most, apart, bit, rng=None):
    """Lane 1 leads and fails at the worst moment for lane 0: 14 bytes are in its ring, and as many of them as one object can have nobody has called good.  From the first frame of lane 0 on its bytes come `apart` bits from
    each other, in objects of `most` bytes.  With `rng` the moment, the sizes and the distances are drawn, and nothing is closer than that.  (bytes lost behind the moment in which that frame was fixed, its frames on uo6)"""
    b = Bench({0: SURE, 1: SURE}, bit=bit)
    lane, size = b.race.lane[0], most if rng is None else rng.randrange(1, most + 1)
    for t in (1, 1, 1, 1, 0, 0, 0, 0):
        b.word(t)
    while len(lane.valid) + len(lane.new) < b.race.KEEP or len(lane.new) < size:
        b(push=(0x55, None))
        if len(lane.valid) + len(lane.new) < b.race.KEEP and len(lane.new) == size:
            b(GOOD)
    if most <= 8 and rng is None:              # here all of them are good, and the next byte comes in the clock in which the frame is fixed
        b(GOOD)
    b(None, BAD)
    trial, wait = copy.deepcopy(b), 0
    while not (trial.race.src == 0 and trial.race.frame and trial.race.keeps[0]):
        trial()
        wait += 1
        assert wait < 1000 * bit
    b(n=wait - 1)
    new, lost = len(lane.new), 0
    due = 0 if not new else 1                  # a report first: a thread writes one register in a clock
    for at in range(110 * apart * bit):
        if at >= due and new < (size if new else most):
            b(push=(at & 0xFF, None))
            lost += lane.cut or (at > 0 and lane.lost)
            due, new = at + apart * bit + (rng.choice((0, 0, rng.randrange(40 * bit))) if rng else 0), new + 1
        elif new and (new >= size) and (rng is None or at + 1 >= due or rng.random() < .1):
            b(GOOD)
            new, size = 0, size if rng is None else rng.randrange(1, most + 1)
        else:
            b()
    assert b.leader() == 0
    line = b.line[b.line.index(1):]
    return lost, [f for f in Parser().feed(bytes(uart_decode(line, bit)[0])) if f.slot == 0]


def only_the_first(frames):
    return frames[0].won and len(frames) > 3 and not any(f.lost for f in frames[1:])


@pytest.mark.parametrize("bit", [1, 3])
def test_bytes_far_enough_apart_are_never_lost(bit):
    """docs/FIRMWARE.md, "Limits": only the first frame of a lead says that something was lost, if the bytes keep this distance."""
    for most, apart in ENOUGH.items():
        for k, rng in enumerate([None] + [random.Random(f"steady-{most}-{i}") for i in range(3)]):
            lost, frames = steady(most, apart, bit, rng)
            assert not lost and only_the_first(frames), (most, apart, k)


def test_a_little_closer_and_a_byte_is_lost():
    """The numbers are not larger than they have to be: 1 bit less is too fast for objects of up to 9 bytes and for 11, and 2 or 3 bits less for the others."""
    for most, apart in TOO_FAST.items():
        lost, frames = steady(most, apart, 1)
        assert lost and not only_the_first(frames), (most, apart)


def test_a_ring_that_is_smaller_is_noticed(monkeypatch):
    monkeypatch.setattr(Race, "KEEP", 13)
    assert any(steady(most, apart, 1)[0] for most, apart in ENOUGH.items())


def test_the_same_numbers_everywhere():
    """In the proof, here, in the attack, and in the table that a user reads."""
    for path in ("formal/run.py", "tb/adversary.py"):
        with open(os.path.join(ROOT, *path.split("/")), encoding="utf-8") as f:
            assert f"ENOUGH = {ENOUGH}" in f.read(), path
    with open(os.path.join(ROOT, "docs", "FIRMWARE.md"), encoding="utf-8") as f:
        text = f.read()
    assert "| up to " + " | ".join(map(str, ENOUGH)) + " |\n" in text and "| " + " | ".join(map(str, ENOUGH.values())) + " |\n" in text


def behind_a_burst(most, apart, bit, rng):
    """Lane 0 leads, and its bytes come far too fast for a while.  From one byte on they come `apart` bits from each other, in objects of up to `most` bytes as before.  Whether bit 3 is set in each frame whose contents were fixed behind this byte."""
    b, lane = Bench({0: SURE, 1: SURE}, bit=bit), 0
    for _ in range(4):
        b.word(lane)
    b(n=rng.randrange(1, 300 * bit))
    fast, until, calm = rng.choice((1, 2, 5, 10, 20)) * bit, rng.randrange(40, 500) * bit, None
    new, size, due, fixed, before = 0, rng.randrange(1, most + 1), 0, 0, 0
    was = b.race.src == lane and b.race.frame and b.race.keeps[lane]
    for at in range(until + 12 * (apart + 20) * bit):
        begins = False
        if at >= due and new < size:
            b(push=(at & 0xFF, None))
            new, begins = new + 1, calm is None and at >= until
            calm = at if begins else calm
            due = at + (rng.randrange(1, fast + 1) if calm is None else apart * bit)
        elif new >= size:
            b(GOOD)
            new, size = 0, rng.choice((most, rng.randrange(1, most + 1)))
        else:
            b()
        now = b.race.src == lane and b.race.frame and b.race.keeps[lane]
        fixed, was = fixed + bool(now and not was), now
        before = fixed if begins else before
    assert b.leader() == lane
    return [f.lost for f in Parser().feed(bytes(uart_decode(b.line[b.line.index(1):], bit)[0]))][-(fixed - before) or None:]


def test_three_frames_behind_a_burst():
    """formal/settle_props.sv: behind a burst the first three frames can say that bytes were lost, and no later one.  Each pair of the table needs all three somewhere.  (The last frame can be cut off, so there is one fewer to be seen, and the limit holds all the more.)"""
    for most, apart in ENOUGH.items():
        last = Counter()
        for i in range(24):
            lost = behind_a_burst(most, apart, 1 + i % 2, random.Random(f"burst-{most}-{i}"))
            last[max((n for n, x in enumerate(lost, 1) if x), default=0)] += 1
        assert max(last) == 3, (most, apart, last)


def races_of(seed, clocks=100_000, ends=.0001):
    """Lanes that win, lose and wait for the line at any time, through several races: (the race, [what was on uo6 during each of them], in how many clocks the line was free while two lanes waited for it
    with different times).  `ends`: how likely a race ends in a clock.
    The chip has run for nearly 65 ms before, so the 16 bits of TS overflow somewhere."""
    rng = random.Random(f"times-{seed}")
    race, learner, lines, waited = Race(Rules()), Learner(), [[]], 0
    for slot, rule in {0: WEAK, 1: SURE, 2: SURE, 3: WEAK}.items():
        race.rules.slots[slot] = rule.words()
    race.cycles = 60 * 65536 - rng.randrange(clocks)
    race.step((1, 1), False, [ON, None], [None, None], rng.randrange(1, 5), learner)
    good = [1, 1]
    for _ in range(clocks):
        cmd, push = [None, None], [None, None]
        for t in range(2):
            if rng.random() < .003:
                good[t] = rng.choice((0, .5, .95, 1))
            if race.lane[t].drain or rng.random() < .8:        # a thread that waits for its last frame says nothing
                continue
            if (race.lane[t].new or race.lane[t].cut) and rng.random() < .6:
                cmd[t] = GOOD if rng.random() < good[t] else BAD
            else:
                push[t] = rng.getrandbits(8)
        if not race.on:
            cmd, push = [ON, None], [None, None]
            lines.append([])
        elif rng.random() < ends:
            cmd[0] = OFF
        race.step((1, 1), False, cmd, push, None, learner)
        lines[-1].append(race.tx)
        old, new = race.lane[1 - race.leader], race.lane[race.leader]
        waited += bool(race.frame is None and old.drain and (new.drain or race.leads[race.leader]) and old.ts != new.ts)
    return race, lines, waited


def times_of(seed):
    """What a host makes of the times: ([the frames of each race], how often two lanes waited, microseconds since the reset)"""
    race, lines, waited = races_of(seed)
    parser = Parser()                          # the one of a host, which hears all races one after the other
    frames = []
    for line in lines:
        data = uart_decode(line[line.index(1):], race.baud + 1)[0] if 0 in line and 1 in line else b""
        frames.append(parser.feed(bytes(data)))
    return [f for f in frames if f], waited, race.cycles // 60


def goes_back(races, clocks=100_000):
    """The first step back of the times, or None.  For the parser it is one of nearly 65 ms ahead, and the whole run is much shorter than that."""
    frames = [f for r in races for f in r]
    assert len(frames) > 50, "too little has happened"
    return next((f"{b} behind {a}" for a, b in zip(frames, frames[1:]) if b.time - a.time > clocks // 60 + 1), None)


def in_the_step(old, new):
    """Race.step of the model with one line changed."""
    source = textwrap.dedent(inspect.getsource(Race.step))
    assert source.count(old) == 1, old
    names = {}
    exec(source.replace(old, new), vars(emu_model), names)
    return names["step"]


def test_the_times_never_go_back():
    """toolchain/do_parser.py adds up the steps of TS, so one microsecond back is 65 ms ahead, for good.  For the RTL: formal/order_props.sv."""
    results = [times_of(seed) for seed in range(4)]
    assert sum(waited for _, waited, _ in results) > 3, "two lanes never waited for the line at the same time: one that has lost, and one that has won later"
    assert any(a.ts > b.ts for races, *_ in results for r in races for a, b in zip(r, r[1:])), "no overflow"
    assert [goes_back(races) for races, *_ in results] == [None] * 4


TOO_OLD = ('self.head["left"], self.head["stamp"], self.head["flags"] = snapshot[fix]', 'old = self.head["stamp"]; self.head["left"], self.head["stamp"], self.head["flags"] = snapshot[fix]; '
           'self.head["stamp"] = old - 1 & M16 if self.head["flags"] & 2 else self.head["stamp"]')


@pytest.mark.parametrize("old, new", [
    ("pick = other if self.lane[other].drain else self.leader", "pick = other if self.lane[other].drain and not (leads[self.leader] and self.lane[self.leader].want) else self.leader"),
    TOO_OLD,
    ("n.ts, n.miss = now, 0", "n.miss = 0")], ids=["a new leader goes first", "a last frame is a microsecond too old", "a slot that has won tells the time of its first object"])
def test_a_time_that_goes_back_is_noticed(old, new, monkeypatch):
    monkeypatch.setattr(Race, "step", in_the_step(old, new))
    assert any(goes_back(times_of(seed)[0]) for seed in range(4))


def test_the_frames_of_two_leads_never_mix():
    """A host opens something with bit 0 and closes it with bit 1.  For the RTL: formal/leads_props.sv."""
    results = [times_of(seed) for seed in range(4)]
    races = [r for rs, *_ in results for r in rs]
    assert [out_of_turn(r) for r in races] == [None] * len(races)
    assert sum(a.lost_lead and b.won and a.lane != b.lane for r in races for a, b in zip(r, r[1:])) > 20 and any(f.won and f.lost_lead for r in races for f in r), "too little has happened"


@pytest.mark.parametrize("old, new", [
    ("pick = other if self.lane[other].drain else self.leader", "pick = other if self.lane[other].drain and not (leads[self.leader] and self.lane[self.leader].want) else self.leader"),
    ("n.want = n.first = n.lost = n.merged = n.errs = 0", "n.want = n.lost = n.merged = n.errs = 0"),
    ("n.ts, n.miss = now, 0", "n.ts, n.miss, n.first = now, 0, 0"),
    ('drained[self.src] = bool(self.head["flags"] & 2)', "drained[self.src] = bool(self.lane[self.src].drain)")],
    ids=["a new leader goes first", "every frame is a first one", "no frame is a first one", "a lane is done with the frame in which it has lost"])
def test_leads_that_mix_are_noticed(old, new, monkeypatch):
    monkeypatch.setattr(Race, "step", in_the_step(old, new))
    assert any(out_of_turn(r) for seed in range(4) for r in times_of(seed)[0])


def test_each_field_of_a_lead_by_hand():
    first, later, last = DataObject(1, 2, 1, 0, b"a"), DataObject(1, 2, 0, 0, b"b"), DataObject(1, 2, 2, 0, b"")
    assert out_of_turn([first, later, later, last, first, last]) is None and out_of_turn([replace(first, flags=3), first]) is None and out_of_turn([]) is None
    assert out_of_turn([later]) is later and out_of_turn([first, last, later]) is later and out_of_turn([first, first]) is first
    for other in (replace(later, do_id=3), replace(later, slot=4), replace(later, flags=4), replace(later, flags=0x40)):
        assert out_of_turn([first, later, other]) is other


def port(line, bit):
    """The bytes that a serial port finds on a line that nobody explains to it: after a falling edge it samples the middle of each bit, and drops a byte without a stop bit."""
    got, t = [], 1
    while (t := next((i for i in range(t, len(line)) if line[i - 1] and not line[i]), len(line))) + 10 * bit <= len(line):
        bits = [line[t + i * bit + bit // 2] for i in range(10)]
        if not bits[0] and bits[9]:
            got.append(sum(b << i for i, b in enumerate(bits[1:9])))
        t += 9 * bit + bit // 2 + 1
    return bytes(got)


def not_told(seed, parser=Parser):
    """Many short races one after the other on one line, which a host hears from the first clock to the last: nobody tells it when one ends.  Between two of them uo6 is an output of the program, high or low.
    (races whose first frame had ten bits of rest in front of it, how many of those lost a frame; races without such a rest, how many of those did; frames that the chip has not sent)"""
    rng = random.Random(f"not-told-{seed}")
    race, lines, _ = races_of(seed, 40_000, .003)
    bit, wire, sent = race.baud + 1, [1], []
    for line in lines:
        wire += line
        if 0 in line:                          # the frames that were sent to their end, from a receiver that begins and ends with the race
            at = line.index(1)
            sent.append((line[at:].index(0) >= 10 * bit if 0 in line[at:] else True, Parser().feed(port(line[at:] + [1] * 10 * bit, bit))))
        wire += [rng.getrandbits(1)] * rng.randrange(1, 15 * bit)
    heard = parser()
    got = [replace(f, time=0) for f in heard.feed(port(wire + [1] * 10 * bit, bit)) + heard.feed(bytes(32))]         # the zeros: a piece of a frame at the end still waits for its LEN
    count, lost = Counter(), Counter()
    for rested, frames in sent:
        whole = True
        for f in (replace(f, time=0) for f in frames):
            if f in got:
                got = got[:got.index(f)] + got[got.index(f) + 1:]
            else:
                whole = False
        count[rested] += bool(frames)
        lost[rested] += not whole
    return count[True], lost[True], count[False], lost[False], len(got)


def test_a_host_is_not_told_that_a_race_ends():
    """"If the race ends, a frame that is being sent breaks off.  The parser finds the next one": with ten bits of rest in front of it, always.  For the serial port on the RTL: formal/resync_props.sv."""
    rested, lost, hurried, lost_then, never_sent = map(sum, zip(*(not_told(seed) for seed in range(6))))
    assert rested > 100 and lost == never_sent == 0
    assert hurried > 20 and lost_then, "without the rest a port can be out of step: if that never happens here, this test does not go where it hurts"


def test_a_parser_that_gives_up_a_whole_frame_is_noticed():
    """It takes as many bytes as the broken frame has announced, and they are those of the next one."""
    source, names = inspect.getsource(Parser), {}
    old = "self._skip(1)\n"
    assert source.count(old) == 1
    exec(source.replace(old, "self._skip(size if possible else 1)\n"), vars(do_parser), names)
    assert any(not_told(seed, names["Parser"])[1] for seed in range(6))


def takeover(bit, before, behind):
    """Lane 1 wins just when the frame of lane 0 with `before` bytes has been fixed, and `behind` more are still to come in its last one.  How old the time of lane 1 is when its own frame is fixed: (clocks, microseconds by its TS)."""
    b = Bench({0: WEAK, 1: SURE}, bit=bit)
    for _ in range(8):
        b.word(0)
    while not b.race.keeps[0]:                 # the first frame takes what there is
        b()
    while b.race.frame:
        b()
    for _ in range(before):
        b.word(0)
    for _ in range(3):
        b.word(1)
    while not b.race.keeps[0]:
        b()
    for _ in range(behind):
        b.word(0)
    b(push=(None, 7))
    assert b.leader() == 0
    b(None, GOOD)
    while b.leader() == 0:
        b()
    won = b.race.cycles - 1                    # the clock in which it has won, and in which its time was taken
    assert b.leader() == 1 and b.race.lane[0].drain and len(b.race.lane[0].valid) == before + behind
    while not b.race.keeps[1]:
        b()
    return b.race.cycles - 1 - won, b.race.now - b.race.head["stamp"] & 0xFFFF


@pytest.mark.parametrize("bit", [1, 20, 256])
def test_how_old_a_time_can_be(bit):
    """formal/age_props.sv: 340 bits of uo6 and 4 clocks at most, and a takeover comes as near to that as a few clocks."""
    worst = 0
    for before, behind in ((1, 0), (1, 13), (8, 8), (14, 2)):
        clocks, micros = takeover(bit, before, behind)
        assert clocks <= 340 * bit + 5 and micros <= (340 * bit + 5 + 59) // 60, (before, behind, clocks)
        worst = max(worst, clocks)
    assert worst >= 340 * bit - 3 * bit - 40, f"{worst} clocks: the limit is larger than it has to be, or this test does not go there"


def talk_with_silences(seed, late):
    """(true time, when its bytes arrive, frame): up to `late` microseconds later than the chip has sent them, by a clock that is 50 ppm wrong, with silences of up to a minute"""
    rng, t, out = random.Random(f"silence-{seed}"), rng_start(seed), []
    for _ in range(200):
        t += rng.choice((rng.randrange(1, 3000), rng.randrange(60_000, 140_000), rng.randrange(60_000_000)))
        out.append((t, 777 + round(t * 1.00005) + rng.randrange(2400) + rng.randrange(late + 1), frame(ts=t & 0xFFFF)))
    return [x for i, x in enumerate(out) if i == 0 or x[1] >= out[i - 1][1]]


def rng_start(seed):
    return random.Random(f"start-{seed}").randrange(1 << 20)


def wrong_times(talk, clock=True):
    p, wrong, first = Parser(), 0, None
    for t, arrives, data in talk:
        for piece, when in ((data[:5], arrives - 20), (data[5:], arrives)):
            for f in p.feed(piece, when if clock else None):
                first = f.time - t if first is None else first
                wrong += f.time - t != first
    return wrong


def test_a_host_with_a_clock_is_right_behind_any_silence():
    assert [wrong_times(talk_with_silences(seed, 27_000)) for seed in range(5)] == [0] * 5
    assert all(wrong_times(talk_with_silences(seed, 27_000), clock=False) for seed in range(5)), "no silence was long enough"
    assert any(wrong_times(talk_with_silences(seed, 60_000)) for seed in range(5)), "bytes that are too late do not matter: then the limit says nothing"


def test_the_parser_looks_at_the_clock_only_if_it_is_told_to(monkeypatch, capsys):
    """Two frames with the same TS and 131 ms between them, 2 * 65,536 us."""
    for args, times in (["--json", "--clock"], [5, 131077]), (["--json"], [5, 5]):
        pieces, clock = iter((frame(ts=5), frame(ts=5), b"")), iter((1_000_000_000, 1_131_500_000))
        monkeypatch.setattr(do_parser.time, "monotonic_ns", lambda clock=clock: next(clock))
        monkeypatch.setattr(do_parser.sys, "stdin", type("In", (), {"buffer": type("Pipe", (io.BytesIO,), {"read1": lambda self, n, pieces=pieces: next(pieces)})()}))
        assert do_parser.main(args) == 0
        assert [json.loads(x)["us"] for x in capsys.readouterr().out.splitlines()] == times


# ------------------------------------------------------------------ how far thread 1 may fall behind in the bridge
def refused(most, lag, rng=None):
    """Objects of `most` bytes without a pause, while the rules lead.  Thread 1 takes a word only when the next byte would find it owing more than `lag`; with `rng` at other times, too, and the objects are shorter.  Bytes without room."""
    b = emu_model.Bridge()
    owes = lost = came = 0
    size = most
    for _ in range(600):
        race = dict.fromkeys(("good", "bad", "crc", "trip", "win", "over"), 0) | {"push": None, "lead": 1}
        there, take = bool(b.visible), False
        if came == size:
            race["good"], came, size = 1, 0, rng.randrange(1, most + 1) if rng else most
        elif not there or owes <= lag:
            if not (rng and rng.random() < .3):
                race["push"], came = 0x55, came + 1
        else:
            take = True
        take = take or bool(rng and rng.random() < .1)
        owes = (race["push"] is not None) if not there else max(owes + (race["push"] is not None) - take, 0)
        full = b.level == b.DEPTH or b.cut
        b.step(take, None, race)
        lost += race["push"] is not None and bool(full)
    return lost


def test_how_far_thread_1_may_fall_behind(monkeypatch):
    """formal/lag_props.sv: bytes of an object and words that it owes, 15 together.  One more, whichever it is, and a byte is lost."""
    for most in range(1, 16):
        for lag in range(16 - most):
            assert not refused(most, lag) and not refused(most, lag, random.Random(f"lag-{most}-{lag}")), (most, lag)
    assert all(refused(most, 16 - most) for most in range(1, 17))
    monkeypatch.setattr(emu_model.Bridge, "level", property(lambda s: len(s.visible) + len(s.good) + len(s.new) + 1))
    assert any(refused(most, 15 - most) for most in range(1, 16)), "a smaller bridge is not noticed"


def after_a_stall(size, stall, rng):
    """Objects of `size` bytes without a pause, while the rules lead.  Thread 1 takes nothing until `stall` bytes have come, and then one word between any two bytes.  [the number of the object of each byte that found no room], the object in which it was back"""
    b, lost, came, n, back = emu_model.Bridge(), [], 0, 0, None
    quiet = dict.fromkeys(("good", "bad", "crc", "trip", "win", "over"), 0) | {"push": None, "lead": 1}
    for at in range(stall + 8 * size):
        b.step(False, None, quiet | {"push": 0x55})
        came += 1
        if b.cut:
            lost.append(n)
        if at >= stall:
            back = n + (came == size) if back is None else back
            for take in rng.sample((True, False, False), 3):
                b.step(take, None, quiet)
        if came == size:
            b.step(False, None, quiet | {"good": 1})
            came, n = 0, n + 1
    return lost, back


def test_thread_1_stands_still_for_once():
    """formal/again_props.sv: a full bridge does not have to run empty.  As soon as thread 1 takes a word between any two bytes again, only the object that is on its way is lost.  One of 16 bytes is too much for that."""
    hurt = 0
    for size in range(1, 17):
        later = 0
        for stall in range(1, 60):
            lost, back = after_a_stall(size, stall, random.Random(f"stall-{size}-{stall}"))
            hurt += bool(lost)
            later += sum(n > back for n in lost)
        assert bool(later) == (size == 16), size
    assert hurt > 500


@pytest.mark.parametrize("name, blind", [("crc5", 9), ("crc8", 2), ("crc15", None), ("crc16", 4)])
def test_two_rules_and_one_frame(name, blind):
    """formal/apart_props.sv: rules of one polynomial that differ in the inversion of the data, `+ones` or `+inv`.  A frame that is good by one is never good by the other, but for one length, and only if all three differ."""
    rng = random.Random(f"apart-{name}")
    for a in range(8):
        for d in range(1, 8):
            r = Rules()
            for slot, v in enumerate((a, a ^ d)):
                r.slots[slot] = Rule(20, ("data",), 1, crc=name + "+ones" * (v & 1) + "+inv" * (v >> 1 & 1), datainv=bool(v >> 2)).words()
            (poly, *_), (begin0, left0), (begin1, left1) = [[r.read(s, isa.SIGS[x]) for x in w] for s, w in ((0, ("r_poly",)), (0, ("r_init", "r_left")), (1, ("r_init", "r_left")))]
            width = int(name[3:])
            for size in range(width // 8 + 1, 17):
                c0, c1 = begin0, begin1
                for i in range(8 * size):
                    if i == 8 * size - width:
                        crc = c0                   # the message is over: its CRC, lowest bit of the register first, inverted if the rule says so
                    bit = rng.getrandbits(1) if i < 8 * size - width else crc >> (i - 8 * size + width) & 1 ^ (a >> 1 & 1)
                    c0, c1 = emu_model.crc_step(c0, poly, bit), emu_model.crc_step(c1, poly, bit ^ (d >> 2))
                assert c0 == left0 and (c1 == left1) == (d == 7 and size == blind), (a, d, size)


def first_objects(size, crc, wins, steady=False):
    """A race with a bridge that begins with objects of `size` bytes, `crc` of them their CRC, of which `wins` win.  Whether a byte of the first ones had no room; steady: of any, if they go on without a pause and thread 1 takes a word
    for each byte."""
    b, good, lost = emu_model.Bridge(), 0, False
    for n in range(40 if steady else wins):
        for _ in range(size):
            lead = good >= wins
            b.step(False, None, dict.fromkeys(("good", "bad", "trip", "over"), 0) | {"push": 0x55, "crc": crc, "lead": lead, "win": 0})
            lost |= bool(b.cut)
            b.step(steady and lead, None, dict.fromkeys(("good", "bad", "trip", "over"), 0) | {"push": None, "crc": crc, "lead": lead, "win": 0})
        good += 1
        b.step(False, None, dict.fromkeys(("bad", "trip", "over"), 0) | {"push": None, "good": 1, "crc": crc, "lead": good > wins, "win": 0})
        b.step(False, None, dict.fromkeys(("good", "bad", "trip", "over"), 0) | {"push": None, "crc": crc, "lead": good > wins, "win": good == wins})
    return lost


WAITS = (("CRC-16", 2, 2, 9, 9), ("CRC-8", 1, 2, 8, 8), ("clocked, without a CRC", 0, 2, 8, 7), ("a UART without a CRC", 0, 8, 2, 1))


def test_what_waits_for_the_win():
    """formal/early_props.sv: until the rules lead, all of the objects that win have to fit into the bridge.  The table of docs/FIRMWARE.md; on the RTL: test_what_waits_for_the_win."""
    with open(os.path.join(ROOT, "docs", "FIRMWARE.md"), encoding="utf-8") as f:
        text = f.read()
    for name, crc, wins, most, steady in WAITS:
        assert [first_objects(size, crc, wins) for size in range(crc + 1, 17)] == [size > most for size in range(crc + 1, 17)], name
        assert [first_objects(size, crc, wins, True) for size in range(crc + 1, steady + 1)] == [False] * (steady - crc) and first_objects(steady + 1, crc, wins, True), name
        assert f"| {name} | {wins} | {most} | {steady} |" in text


# ------------------------------------------------------------------ a rule that is half written
def stopped_loads(data, slot, old):
    """What is in the slot if the load of these bytes by examples/rules.s stops, for every clock in which it can."""
    e, queue, seen = Emu(), list(data), []
    with open(os.path.join(ROOT, "examples", "rules.s"), encoding="utf-8") as f:
        e.load(0, asm.assemble(f.read()).words[0])
    e.rules.slots[slot] = list(old)
    e.start(0)
    for _ in range(40 * len(data)):
        if queue and e.host_push(0, queue[0]):
            queue.pop(0)
        e.step()
        if list(e.rules.slots[slot]) not in seen:
            seen.append(list(e.rules.slots[slot]))
    return seen


def test_a_rule_that_is_replaced_is_never_half_there():
    """docs/HOST.md, "Replace a rule".  formal/whole_props.sv proves it for the RTL."""
    old, new = Rule(20, ("data",), 1).words(), Rule(35, ("-", "clock", "data", "frame"), 0x42, "clocked", msb=True)
    seen = stopped_loads(new.replacing(5), 5, old)
    assert seen[0] == old and seen[-1] == new.words() and len(seen) == 6
    assert all(s in (old, new.words()) or s[0] == 0 for s in seen)
    once = stopped_loads(new.to_bytes(5), 5, old)
    assert once[-1] == new.words() and any(s[0] and s not in (old, new.words()) for s in once), "written once it is never half there either: then nobody needs the other way"


def test_the_command_line_for_a_rule_that_is_replaced(capsys):
    text = "slot=3 clocks=300 pins=data do=0x10"
    assert rules.main([text]) == rules.main(["--replace", text]) == 0
    once, twice = (bytes.fromhex(x.split("bytes ")[1]) for x in capsys.readouterr().out.splitlines())
    assert len(once) == 9 and once[1:3] != bytes(2) and twice == once[:1] + bytes(2) + once[3:] + once


def test_every_race_is_asked_for_its_times(monkeypatch):
    """The same look at the clock is in Race.check of tb/board.py, so every scenario with a race has it, also on the RTL."""
    run_on_model(race_hot(0, 4000))
    monkeypatch.setattr(Race, "step", in_the_step(*TOO_OLD))
    with pytest.raises(AssertionError, match="the time goes back on uo6"):
        run_on_model(race_hot(0, 4000))


def test_an_empty_lane_does_not_hold_up_the_learner():
    b = Bench({}, auto=1)
    b(n=2)
    assert b.log.count("arm") == 1
    b = Bench({2: WEAK}, auto=1)
    b(n=2)
    for _ in range(4):
        assert "arm" not in b.log
        b.word(0, BAD)
    assert "arm" in b.log


def verdict(mode, code=0):
    ln = Learner()
    ln.done, ln.ok, ln.mode, ln.code, ln.n, ln.d = True, True, mode, code, 7, 1234
    ln.role = [2, 1, 3, 0]
    return ln


def test_the_verdict_becomes_slot_7_and_is_turned_over_the_second_time():
    for mode, bit in ((0, 15), (1, 99)):       # an inverted clock would look as good, so that is never tried
        b = Bench({7: Rule(9, do_id=0x77)}, 1)
        for turned in 0, 1, 0:
            b.log.clear()
            for _ in range(8):                     # behind a verdict the first four can belong to a slot that was tried on something else
                b.word(0, BAD)
                b.word(1, BAD)
            assert "arm" in b.log and "learned" not in b.log
            b.learner = verdict(mode)
            b()
            assert "learned" in b.log and "kill 1" in b.log and b.race.lane[1].slot == 7
            b.learner = Learner()
            d, n, line, how = b.rules.slots[7]
            assert (d, n, line, how) == (1234, 0x7707, 0x8000 | mode << 8 | b.rules.slots[7][2] & 0xFF, (turned << bit | (mode == 1) << 13) & 0xFFFF)


def test_a_verdict_that_nobody_could_check_is_not_taken():
    b = Bench({7: WEAK}, 1)
    before = list(b.rules.slots[7])
    for _ in range(4):
        b.word(0, BAD)
        b.word(1, BAD)
    b.learner = verdict(0, code=2)             # Manchester, but nobody knows its sync header
    b(n=3)
    assert b.rules.slots[7] == before and "learned" not in b.log
    b.race.learning = 1
    b.learner = verdict(1)
    b.learner.role = [2, 1, 0, 0]              # like I2C: where does a word begin?
    b()
    assert b.rules.slots[7] == before and "learned" not in b.log and not b.race.learning


# ------------------------------------------------------------------ registers and programs
def run(src, clocks=60, emu=None, thread=0):
    e = emu or Emu()
    e.load(thread, asm.assemble(src).words[0])
    e.start(thread)
    for _ in range(clocks):
        e.step()
    return e


def test_the_dictionary_stays_when_the_program_stops():
    e = run("sput race, RACE_SLOT | 5 << 8\n sput rule_d, 77\n sput rule_frame, 0xABCD\n sget x, rule_d\n sget y, race\n halt")
    assert e.rules.slots[5] == [77, 0, 0, 0xABCD] and e.th[0].x == 77 and e.th[0].y == 0x50
    e.stop(0)
    e.step()
    assert e.rules.slots[5] == [77, 0, 0, 0xABCD]


def test_nothing_is_on_uo6_without_a_race_but_what_the_program_puts_there():
    e = run("hi uo6\n halt")
    assert e.uo_out == 0x40
    e = Emu()
    for t in range(2):
        run("lo uo6\n sput race, RACE_ON\n sput baud, 1\n sput rule_d, 9\n l: jmp l", 0, e, t)
    for _ in range(20):
        e.step()
    assert e.race.on and e.uo_out == 0x40, "a UART at rest"
    assert e.race.baud == 19 and e.rules.slots[0][0] == 0, "not during a race"
    e.stop(0)
    e.step()
    e.step()
    assert e.uo_out == 0 and not e.race.on, "one thread alone is no race"


def both(a, b, clocks):
    """A program in each thread."""
    e = Emu()
    for t, src in enumerate((a, b)):
        e.load(t, asm.assemble(f".thread {t}\n{src}").words[t])
    for _ in range(4):
        e.step()
    for t in range(2):
        e.start(t)
    for _ in range(clocks):
        e.step()
    return e


def test_the_bridge_from_thread_0_to_thread_1():
    e = both("sput bridge, 0x42\n sput bridge, BRIDGE_LAST | 0xFF\n halt",
             "a: sget x, bridge\n bbc x, 15, a\n b: sget y, bridge\n bbc y, 15, b\n sget z, bridge\n sput bridge, 7\n halt", 30)
    assert (e.th[1].x, e.th[1].y, e.th[1].z) == (0x8042, 0x81FF, 0) and e.race.bridge.level == 0


def test_a_word_too_many_is_a_hole_in_front_of_the_next_one():
    e = both("mov x, 18\n a: sput bridge, x\n djnz x, a\n sget y, bridge\n setf 0\n b: bfs 0, b\n sput bridge, 0x77\n halt",
             "a: bfc 0, a\n sget x, bridge\n clrf 0\n mov z, 15\n b: sget y, bridge\n djnz z, b\n c: sget z, bridge\n bbc z, 15, c\n halt", 120)
    assert e.th[0].y == 16 and e.th[1].x == 0x8000 | 18 and e.th[1].y == 0x8000 | 3 and e.th[1].z == 0xC077


def test_the_bridge_is_empty_after_a_stop():
    for t in range(2):
        e = both("sput bridge, 1\n sput bridge, 2\n a: jmp a", "a: jmp a", 12)
        assert e.race.bridge.level == 2
        e.stop(t)
        e.step()
        e.step()
        assert e.race.bridge.level == 0


def test_a_clock_of_microseconds():
    e = run("sget x, now\n mov per, 6000\n tstart\n wait tick\n sget y, now\n halt", 6100)
    assert e.th[0].y - e.th[0].x == 100


@pytest.mark.parametrize("rule,cfg,shift,crc", [
    (Rule(20, ("data",), 1), isa.CFG["DPLL"], 0, 0),
    (Rule(20, ("clock", "data", "frame"), 1, "clocked", msb=True), isa.CFG["DPLL"] | isa.CFG["TXMSB"] | 1 << 5, 8, 0),
    (Rule(20, ("data",), 1, code="manchester", sync=0xD5, crc="crc16+ones+inv"), isa.CFG["DPLL"] | isa.CFG["MANCH"] | isa.CFG["CRC_TX"] | isa.CFG["CRCINV"], 0, 16),
    (Rule(20, ("data",), 1, code="manchester", sync=0xD5, crc="crc8", msb=True), isa.CFG["DPLL"] | isa.CFG["MANCH"] | isa.CFG["CRC_TX"] | isa.CFG["TXMSB"], 8, 8),
    (Rule(20, ("data",), 1, code="usb", crc="crc5+ones+inv"), isa.CFG["DPLL"] | 3 << 11 | isa.CFG["CRC_TX"] | isa.CFG["CRCINV"], 0, 5),
    (Rule(20, ("data",), 1, code="nrzi", bits=5, msb=True), isa.CFG["DPLL"] | 1 << 11 | isa.CFG["TXMSB"], 11, 0),
    (Rule(20, ("data",), 1, code="manchester", bits=16, crc="crc15", msb=True), isa.CFG["DPLL"] | isa.CFG["MANCH"] | isa.CFG["CRC_TX"] | isa.CFG["TXMSB"], 0, 15),
])
def test_what_a_sender_reads_from_its_rule(rule, cfg, shift, crc):
    r = Rules()
    r.slots[3] = list(rule.words())
    assert [r.read(3, isa.SIGS[n]) for n in ("t_cfg", "t_shift", "t_crc")] == [cfg, shift, crc]


def test_a_program_for_both_threads():
    p = asm.assemble("nop\n.thread both\nl: jmp l\n.thread 1\nhalt")
    assert [len(w) for w in p.words] == [2, 2] and p.words[0][1] & 0xFF == 1 and p.words[1][0] & 0xFF == 0


@pytest.mark.parametrize("line,message", [("sget x, do", "cannot be read"), ("sget x, baud", "cannot be read"), ("sput now, 3", "only be read|read-only|cannot be written"), ("sput r_len, 3", "only be read|read-only|cannot be written"),
                                          (".thread all", "use: .thread")])
def test_errors(line, message):
    with pytest.raises(asm.AsmError, match=message):
        asm.assemble(line)


@pytest.mark.parametrize("line,bits", [
    #                              1 100 put 0 sig4 I rd sig3..0 value
    ("sget x, r_len",             "1 100 0 0 1 0 0000 1000 0000000000000000"),
    ("sget isr, race",            "1 100 0 0 0 0 0100 1001 0000000000000000"),
    ("sput rule_frame, 0x8001",   "1 100 1 0 1 1 0000 0011 1000000000000001"),
    ("sput do, isr",              "1 100 1 0 0 0 0000 1010 0000000000000100"),
    ("sput baud, 19",             "1 100 1 0 0 1 0000 1011 0000000000010011"),
    ("sput bridge, x",            "1 100 1 0 0 0 0000 1100 0000000000000000"),
    ("sget y, now",               "1 100 0 0 0 0 0001 1101 0000000000000000"),
    ("sget osr, t_crc",           "1 100 0 0 1 0 0011 1101 0000000000000000"),
])
def test_encodings(line, bits):
    word = int(bits.replace(" ", ""), 2)
    assert asm.assemble(line).words[0][0] == word and isa.disasm(word) == line.replace("0x8001", str(0x8001))
    assert isa.disasm(word | 1 << 26).startswith(".word")
