#!/usr/bin/env python3
"""The chip shows what it can do, without a simulator and without hardware:

    python3 scripts/demo_cli.py learn        nobody tells it what is on four pins; it measures the signal and says which pin is what, how long a symbol is and which line code it uses
    python3 scripts/demo_cli.py rules        eight rules go into its dictionary, through the program that a host would use, and are read back
    python3 scripts/demo_cli.py stream       devices with other protocols follow each other on the same pins, the last one by a rule that is in no slot.  The chip finds out which rule fits, or measures one,
                                             and sends what it receives as binary data objects on uo6.  One of them is taken apart byte by byte
    python3 scripts/demo_cli.py              all three, side by side; the text comes in this order

    --seed N          other pins, rates and data
    --json            one JSON object per line instead of the text
    --capture FILE    the bytes from uo6, just as a serial port would deliver them: python3 toolchain/do_parser.py FILE

What runs here are the programs of examples/ on model/emu_model.py, the reference that the RTL is compared with in every clock (docs/VERIFICATION.md).  It is not the RTL, and not a chip.
The devices are those of the testbench, tb/board.py.  They stay inside the limits of docs/FIRMWARE.md; above all, the signals that the learner has to measure have no pauses inside a byte or
between two that are not whole bits.  With such pauses the rate can be up to 5 % wrong, and it takes longer or never settles.  Every answer is compared with what the devices have really sent; the exit code is 1 if a check fails:
a wrong verdict, a rule that is not read back as it was written, half a rule while one is replaced, a time or a wait beyond what is proven, an empty frame without a reason, frames of two leads that mix, bytes lost for lack of space behind the first frame of a lead, or a device of which not even the last quarter arrives whole.  Rules that lead by mistake for a while are listed, and are no failure.
"""
import argparse
import json
import os
import random
import sys
from collections import deque
from concurrent.futures import ProcessPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ("tb", "model", "toolchain"):
    sys.path.insert(0, os.path.join(ROOT, _d))

import asm  # noqa: E402
from board import CLK, Talk, out_of_turn, uart_decode, words_of  # noqa: E402
from do_parser import Parser  # noqa: E402
from emu_model import Emu, Rules, crc_step  # noqa: E402
import isa  # noqa: E402
from rules import CODES, MODES, ROLES, Rule  # noqa: E402

LEARN_ARM, SLOT_LEARNED = 1, 7
OLDEST = 340                                   # bits of uo6: so old is the time in a frame at most when it is fixed.  Proven: formal/age_props.sv
HELD = {False: 310, True: 540}                 # and so long a lane that has lost the lead waits at most until its last frame is out; True: the other one waited already.  Proven: formal/held_props.sv
BAUD = 6                                       # clocks per bit of uo6: 10 Mbaud.  The payload needs room for 9 bytes more in every frame
ENOUGH = {8: 26, 9: 29, 10: 34, 11: 41, 12: 57, 13: 103}      # bytes of an object, with its CRC: with so many bits of uo6 from one byte to the next none is ever lost behind the first frame of a lead.  Proven: formal/enough_props.sv
WORDS = ("rule_d", "rule_n", "rule_line", "rule_frame")


class Chip:
    """The model, with a host at its byte port and something on ui0 to ui3."""

    def __init__(self):
        self.e, self.c = Emu(), 0
        self.levels, self.events, self.uo6, self.race_at = [1] * 4, deque(), [], 0
        self.waits, self.waiting = [], {}      # [(clocks, whether the other lane waited already)] of the lanes that have lost the lead
        self.to_chip, self.from_chip = [deque(), deque()], [[], []]

    def load(self, name, defines=None):
        """Both threads are stopped, get their programs, and start in the same clock."""
        for t in range(2):
            self.e.stop(t)
        self.step(2)
        for t, words in enumerate(words_of(name, defines)):
            if words:
                self.e.load(t, words)
        for t, words in enumerate(words_of(name, defines)):
            if words:
                self.e.start(t)

    def step(self, n=1):
        for _ in range(n):
            while self.events and self.events[0][0] <= self.c:
                _, pin, level = self.events.popleft()
                self.levels[pin] = level
            for t in range(2):
                if self.to_chip[t] and self.e.host_push(t, self.to_chip[t][0]):
                    self.to_chip[t].popleft()
                byte = self.e.host_pop(t)
                if byte is not None:
                    self.from_chip[t].append(byte)
            if self.e.race.on:
                self.race_at = self.race_at or self.e.race.cycles      # the clock of uo6[0]
                self.uo6.append(self.e.uo_out >> 6 & 1)
            self.e.step(0xF0 | sum(v << i for i, v in enumerate(self.levels)), 0xFF)
            self.c += 1
            held = [lane.drain for lane in self.e.race.lane]
            if self.waiting or any(held):
                self.watch(held)

    def watch(self, held):
        already = list(self.waiting)
        for t in range(2):
            if held[t]:
                self.waiting.setdefault(t, [0, 1 - t in already])[0] += 1
            elif t in self.waiting:
                self.waits.append(tuple(self.waiting.pop(t)))

    def until(self, what, limit):
        """Whether it has happened within so many clocks."""
        end = self.c + limit
        while not what() and self.c < end:
            self.step()
        return bool(what())

    def attach(self, talks):
        self.events = deque(sorted((x for t in talks for x in t.out), key=lambda x: x[0]))


def roles_text(pins):
    return " ".join(f"ui{i}={r}" for i, r in enumerate(pins) if r != "-") or "none"


def on_pins(rng, *roles):
    """These roles on pins of their own choice."""
    pins = ["-"] * 4
    for role, p in zip(roles, rng.sample(range(4), len(roles))):
        pins[p] = role
    return tuple(pins)


# ================================================================== 1. the learner
def learn(seed, out):
    """examples/learn.s: one command, eight bytes back."""
    rng, ok = random.Random(f"learn-{seed}"), True
    signals = [("UART", Rule(rng.uniform(20, 140), on_pins(rng, "data"))),
               ("SPI-like link", Rule(rng.uniform(8, 40), on_pins(rng, "clock", "data", "frame"), mode="clocked", msb=True)),
               ("RS-485 pair", Rule(rng.uniform(20, 140), on_pins(rng, "data", "data"), mode="differential")),
               ("Manchester bursts", Rule(rng.uniform(8, 30), on_pins(rng, "data"), code="manchester", sync=0xD5, crc="crc16+ones+inv"))]
    for name, rule in signals:
        chip = Chip()
        single = rule.mode != "clocked" and rule.code != "manchester"
        objects = [[rng.getrandbits(8) for _ in range(1 if single else 4)] for _ in range(400 if single else 60)]
        chip.load("learn.s")
        chip.attach([Talk(rng, rule, objects, 50.0, jitter=.3, gap=(0, 0))])
        chip.to_chip[0].append(LEARN_ARM)
        answered = chip.until(lambda: len(chip.from_chip[0]) >= 8, 400_000)
        if not answered:
            out(f"{name}: no answer", kind="learn", signal=name, ok=False)
            ok = False
            continue
        lo, hi, roles, _, _, n, d_lo, d_hi = chip.from_chip[0][:8]
        verdict = lo | hi << 8                 # docs/ISA.md, section 6, `learn`
        mode, code = list(MODES)[verdict & 3], list(CODES)[verdict >> 2 & 3]
        pins = tuple(list(ROLES)[roles >> 2 * i & 3] for i in range(4))
        clocks = (d_lo | d_hi << 8) / max(n, 1)
        error = clocks / float(rule.clocks) - 1
        right = bool(verdict >> 8 & 1) and (mode, code, pins) == (rule.mode, rule.code, rule.pins) and abs(error) < .01
        ok &= right
        out(f"{name}\n    on the wire   {roles_text(rule.pins):34} {rule.mode:12} {rule.code:10} {float(rule.clocks):8.3f} clocks per symbol\n"
            f"    the chip says {roles_text(pins):34} {mode:12} {code:10} {clocks:8.3f} clocks per symbol ({100 * error:+.2f} %), after {chip.c / 60:.0f} us    {'right' if right else 'WRONG'}",
            kind="learn", signal=name, pins=pins, mode=mode, code=code, clocks=round(clocks, 4), true_clocks=round(float(rule.clocks), 4), us=round(chip.c / 60, 1), ok=right)
    return ok


# ================================================================== 2. the dictionary
def dictionary(rng):
    """Eight rules.  Those of the UARTs are in the odd slots, those with a clock or a CRC in the even ones, as docs/FIRMWARE.md asks.  Slot 7 has only the number of its data object: the learner fills it."""
    bit = rng.uniform(24, 32)
    spi, burst = on_pins(rng, "clock", "data", "frame"), on_pins(rng, "data")
    return {0: Rule(rng.uniform(9, 14), spi, 0x10, "clocked", msb=True),
            2: Rule(rng.uniform(8, 12), burst, 0x12, code="manchester", sync=0xD5, crc="crc16+ones+inv"),
            4: Rule(rng.uniform(16, 22), burst, 0x14, code="manchester", sync=0x3A, crc="crc8", msb=True),
            6: Rule(rng.uniform(9, 14), (*spi[1:], spi[0]), 0x16, "clocked"),
            1: Rule(bit, burst, 0x11), 3: Rule(bit * 1.7, burst, 0x13), 5: Rule(bit * 2.6, burst, 0x15, bits=7), 7: None}


def fill(chip, rules):
    """examples/rules.s, with the bytes that toolchain/rules.py makes."""
    chip.load("rules.s", {"BIT": BAUD})
    for slot, rule in sorted(rules.items()):
        chip.to_chip[0].extend(rule.to_bytes(slot) if rule else bytes([slot, 0, 0, 0, 0x77, 0, 0, 0, 0]))        # rule_d 0: empty; its DO_ID is 77
    chip.until(lambda: not chip.to_chip[0] and chip.e.tx[0].empty, 10_000)
    chip.step(40)


def read_back(chip, slot):
    """The four words of a slot, by a program: rule_d, rule_n, rule_line, rule_frame."""
    source = f".thread 0\nsput race, RACE_SLOT | {slot} << 8\n" + "".join(f"sget x, {w}\npush x\npush x.h\n" for w in WORDS) + "halt"
    for t in range(2):
        chip.e.stop(t)
    chip.step(2)
    chip.e.load(0, asm.assemble(source).words[0])
    chip.from_chip[0].clear()
    chip.e.start(0)
    chip.until(lambda: len(chip.from_chip[0]) == 8, 200)
    b = chip.from_chip[0]
    return [b[i] | b[i + 1] << 8 for i in range(0, len(b) - 1, 2)]


def rate_text(rule):
    if rule.mode == "clocked":
        return f"SCK {CLK / float(rule.clocks) / 2e6:.2f} MHz"
    return f"{CLK / float(rule.clocks) / (2 if rule.code == 'manchester' else 1) / 1e6:.3f} Mbit/s"


def show_rules(seed, out):
    rules, chip, ok = dictionary(random.Random(f"stream-{seed}")), Chip(), True
    fill(chip, rules)
    for slot, rule in sorted(rules.items()):
        got = read_back(chip, slot)
        right = got == (rule.words() if rule else [0, 0x7700, 0, 0])
        ok &= right
        what = f"{rule.mode:12} {rule.code:10} {rate_text(rule):15} {rule.bits} bits {'msb' if rule.msb else 'lsb'}  {rule.crc or 'no crc':15} {roles_text(rule.pins)}" if rule else "empty: the learner puts its verdict here"
        out(f"slot {slot}  DO {got[1] >> 8:#04x}  {' '.join(f'{w:04x}' for w in got)}  {what}{'' if right else '    WRONG'}",
            kind="rule", slot=slot, do=got[1] >> 8, words=got, ok=right)
    for slot, rule in sorted(rules.items()):
        if rule and rule.crc:
            ok &= ends(slot, rule, read_back(chip, slot), out)
            ok &= twins(slot, rule, read_back(chip, slot), out)
    return replace_while_read(chip, 5, rules[5], out) and ok


def ends(slot, rule, words, out):
    """What the CRC of a rule is worth at the ends of a frame, tried with what a receiver reads from its slot: a byte 00 or ff too many, in front and behind."""
    e = Rules()
    e.slots[slot] = words
    poly, begin, left = (e.read(slot, isa.SIGS[r]) for r in ("r_poly", "r_init", "r_left"))

    def over(crc, data):
        for bit in (b >> i & 1 for b in data for i in range(8)):
            crc = crc_step(crc, poly, bit)
        return crc
    unseen = [f"{extra:02x} {where}" for where, start in (("in front", begin), ("behind", left)) for extra in (0x00, 0xFF) if over(start, [extra]) == start]
    right = unseen == [f"00 {where}" for where, safe in (("in front", "+ones" in rule.crc), ("behind", "+inv" in rule.crc)) if not safe]
    out(f"slot {slot}  {rule.crc}: a byte 00 or ff too many at an end of a frame is {'not noticed if it is ' + ' or '.join(unseen) if unseen else 'always noticed'}; as the proof says" + ("" if right else "    WRONG"),
        kind="ends", slot=slot, crc=rule.crc, unseen=unseen, ok=right)
    return right


def twins(slot, rule, words, out):
    """Whoever does not know a CRC exactly writes several rules with its polynomial, and the race has to tell them apart.  Good frames of this rule of every length, tried by the seven that differ from it only in the inversion of the data,
    +ones or +inv, with what their receivers read from the dictionary."""
    width = {"crc5": 5, "crc8": 8, "crc15": 15, "crc16": 16}[rule.crc.split("+")[0]]
    e, rng, both = Rules(), random.Random(f"twins-{slot}"), []
    e.slots[slot] = words
    poly, begin, left = (e.read(slot, isa.SIGS[r]) for r in ("r_poly", "r_init", "r_left"))
    for size in range(width // 8 + 1, 17):
        message, crc = [rng.getrandbits(1) for _ in range(8 * size - width)], begin
        for bit in message:
            crc = crc_step(crc, poly, bit)
        frame = message + [crc >> i & 1 ^ (left != 0) for i in range(width)]             # as examples/bridge.s sends it: the lowest bit of the register first, inverted if the rule says so
        for d in range(8):
            e.slots[slot] = words[:3] + [words[3] ^ (d & 3) << 8 ^ (d >> 2) << 15]
            got = e.read(slot, isa.SIGS["r_init"])
            for bit in frame:
                got = crc_step(got, poly, bit ^ d >> 2)
            if got == e.read(slot, isa.SIGS["r_left"]):
                both.append((size, d))
    itself = [(size, 0) for size in range(width // 8 + 1, 17)]
    fooled = [(size, d) for size, d in both if d]
    right = [x for x in both if not x[1]] == itself and fooled == [(n, 7) for n in {5: [9], 8: [2], 15: [], 16: [4]}[width]]
    text = " and ".join(f"frames of {size} bytes, if {'all three differ' if d == 7 else f'difference {d}'}" for size, d in fooled)
    out(f"slot {slot}  and the seven rules that differ from it only in the inversion of the data, +ones or +inv: a frame that is good by one of them is never good by the other{', but for ' + text if text else ''}; as the proof says" + ("" if right else "    WRONG"),
        kind="twins", slot=slot, crc=rule.crc, both=fooled, ok=right)
    return right


READER = """
        .thread 1
        sput race, RACE_SLOT | SLOT << 8
next:   sget y, rule_d                  ; four words in four clocks: a writer, who goes the same way, never overtakes
        sget z, rule_n
        sget isr, rule_line
        sget osr, rule_frame
""" + "".join(f"        push {r}\n        push {r}.h\n" for r in ("y", "z", "isr", "osr")) + "        jmp next\n"


def replace_while_read(chip, slot, old, out):
    """Thread 0 takes a new rule from the host, as docs/HOST.md says, while thread 1 reads the same slot again and again.  It may find the old rule, an empty slot and the new rule, in this order, and nothing else."""
    new = Rule(float(old.clocks) * 1.5, old.pins, old.do_id, bits=8)
    for t in range(2):
        chip.e.stop(t)
    chip.step(2)
    chip.e.load(0, words_of("rules.s", {"BIT": BAUD})[0])
    chip.e.load(1, asm.assemble(READER.replace("SLOT <<", f"{slot} <<")).words[1])
    chip.from_chip[1].clear()
    for t in range(2):
        chip.e.start(t)
    chip.step(200)
    chip.to_chip[0].extend(new.replacing(slot))
    chip.step(800)
    b = chip.from_chip[1]
    reads = [[b[i + k] | b[i + k + 1] << 8 for k in range(0, 8, 2)] for i in range(0, len(b) - 7, 8)]
    seen = ["old" if r == old.words() else "new" if r == new.words() else "empty" if r[0] == 0 else "half a rule" for r in reads]
    order = [s for i, s in enumerate(seen) if i == 0 or s != seen[i - 1]]
    right = order == ["old", "empty", "new"]
    out(f"Then slot {slot} gets another rate while thread 1 reads it {len(reads)} times: {', '.join(f'{seen.count(s)} x {s}' for s in dict.fromkeys(seen))}{'; half a rule never, that is proven' if right else '    WRONG'}",
        kind="replaced", slot=slot, reads=len(reads), seen={s: seen.count(s) for s in dict.fromkeys(seen)}, ok=right)
    return right


# ================================================================== 3. the race and the data objects
def room(rule, size):
    """(bits of uo6 from one byte of this device to the next, at least; how many are always enough for its objects of `size` bytes)"""
    symbols = (1 if rule.mode == "clocked" or rule.code == "manchester" else 0) + 1          # half a clock period, or half a bit, is one symbol
    clocks = (rule.bits * symbols if symbols == 2 else rule.bits + 2) * float(rule.clocks)   # a UART has a start and a stop bit
    whole = size + {"crc8": 1, "crc1": 2}.get((rule.crc or "")[:4], 0)
    return int(clocks / BAUD) - 1, next(n for most, n in ENOUGH.items() if whole <= most)    # one bit less, 6 clocks: the edges have jitter, and the program sees them a clock earlier or later


def tail(got, sent):
    """(how many of the last bytes that were sent have come without a hole, how many others came behind them).  Behind the end a slot can still make a few words of what the next device sends."""
    for n in range(len(sent), 5, -1):          # fewer than six could be chance
        at = got.rfind(sent[-n:])
        if at >= 0:
            return n, len(got) - at - n
    return 0, 0


def anatomy(frame, line, out):
    """One frame as it is on the wire, field by field.  Just these bytes have to be in what the chip has sent, and the CRC is calculated here once more, bit by bit, and not taken from the parser."""
    raw, crc = frame.to_bytes(), 0
    for bit in (b >> i & 1 for b in raw[2:-1] for i in range(7, -1, -1)):
        crc = (crc << 1 & 0xFF) ^ (0x07 if crc >> 7 ^ bit else 0)
    fields = [("sync", raw[:2], "the same for every frame"), ("DO_ID", raw[2:3], "the number of the data object, from the rule"), ("SLOT", raw[3:4], "the rule that has won"),
              ("FLAGS", raw[4:5], f"{raw[4]:08b}: 0 won, 1 lost the lead, 2 lane, 3 bytes lost, 4 merged, 5 errors, 7:6 mode"), ("TS", raw[5:7], f"{raw[5] | raw[6] << 8} us, low byte first"),
              ("LEN", raw[7:8], "bytes of payload, at most 16"), ("payload", raw[8:-1], "what the device has said"), ("CRC-8", raw[-1:], f"0x07 over DO_ID to payload; calculated here: {crc:02x}")]
    ok = crc == raw[-1] and raw[7] == len(frame.payload) and raw in line
    out(f"\nOne of these frames on the wire, {len(raw)} bytes, each with a start and a stop bit:" + "".join(f"\n    {name:8} {data.hex(' '):47} {what}" for name, data, what in fields) + ("" if ok else "    WRONG"),
        kind="frame", bytes=raw.hex(), crc=crc, ok=ok)
    return ok


def stream(seed, out, capture=None):
    """examples/race.s in both threads.  No host takes part from here on."""
    rng, ok = random.Random(f"stream-{seed}"), True
    rules, chip = dictionary(rng), Chip()
    fill(chip, rules)
    chip.load("race.s")                        # with the learner
    unknown = Rule(float(rules[1].clocks) * 1.31, rules[1].pins)                   # a UART whose rate is in no slot
    plan = [(1, rules[1], 60, 1), (0, rules[0], 40, 4), (2, rules[2], 30, 6), (SLOT_LEARNED, unknown, 1000, 1)]       # long enough for a rule that leads by mistake: behind it every slot is tried once more before the learner is asked
    talks, begins, t = [], [], chip.c + 200.0
    for slot, rule, n, size in plan:
        begins.append(t)
        talks.append(Talk(rng, rule, [[rng.getrandbits(rule.bits) for _ in range(size)] for _ in range(n)], t, jitter=.3, gap=(0, 0) if slot == SLOT_LEARNED else (4, 12)))
        t = talks[-1].end + 3000
    chip.attach(talks)
    end = int(t) + 20_000
    chip.step(end - chip.c)
    at = chip.uo6.index(1)
    data, starts = uart_decode(chip.uo6[at:], BAUD)
    if capture:
        with open(capture, "wb") as f:
            f.write(bytes(data))
    parser = Parser()
    frames = parser.feed(bytes(data))
    shown = 0
    for f in frames:                           # of each lead the first frames and the last one
        shown = 0 if f.won else shown + 1
        if shown < 3 or f.lost_lead or f is frames[-1]:
            out(str(f), kind="object", **f.as_dict())
        elif shown == 3:
            out("           ...")
    if parser.damaged or parser.skipped:
        out(f"{parser.skipped} bytes outside of frames, {parser.damaged} damaged frames", kind="line", ok=False)
        ok = False
    first = next((f for f in frames if f.payload), None)
    ok &= first is not None and anatomy(first, bytes(data), out)
    # The parser adds up the steps of a clock of 16 bits.  A frame that is older than the one in front of it would put it 65 ms ahead, later than it is when the chip stops
    steps = [b.time - a.time for a, b in zip(frames, frames[1:])]
    right = bool(frames) and frames[-1].time <= end // 60
    ok &= right
    out(f"Their times never go back: from {frames[0].time} to {frames[-1].time} us, the longest step {max(steps, default=0)} us" + ("" if right else f"    WRONG, the chip has run for {end // 60} us") if frames else "no frame    WRONG",
        kind="times", first=frames[0].time if frames else None, last=frames[-1].time if frames else None, longest=max(steps, default=0), ok=right)
    # And how old is a time when it leaves?  A host with a clock of its own counts the overflows with it, if that has a limit
    if frames and not parser.skipped and not parser.damaged:                        # else nobody knows which byte is where, and that is an error already
        limit, place, ages = (OLDEST * BAUD + 4 + 1 + 59) // 60, 0, []
        for f in frames:
            fixed = chip.race_at + at + starts[place + 3]                            # SLOT begins
            ages.append(fixed // 60 - f.ts & 0xFFFF)
            place += len(f.to_bytes())
        right = max(ages) <= limit
        ok &= right
        out(f"When SLOT begins, TS is {min(ages)} to {max(ages)} us old; never more than {limit} at this speed, that is proven" + ("" if right else "    WRONG"), kind="ages", oldest=max(ages), limit=limit, ok=right)
    # A frame without a payload is no accident: it is the last one of its lane, or it says that bytes were lost
    bare = [f for f in frames if not f.payload]
    right = all(f.lost_lead or f.lost for f in bare) and all(len(f.payload) > 1 or f.lost for f in frames if f.merged)
    ok &= right
    out(f"{len(bare)} frames have no payload, and each one says why: {sum(f.lost_lead for f in bare)} x the last one of a lead, {sum(f.lost and not f.lost_lead for f in bare)} x all lost; there is no other reason, that is proven" + ("" if right else "    WRONG"),
        kind="bare", count=len(bare), ok=right)
    # What a host can do with bits 0 and 1: open something for each lead and close it again.  Two lanes share the line, and still the frames of two leads never mix
    stray, begun, ended = out_of_turn(frames), sum(f.won for f in frames), sum(f.lost_lead for f in frames)
    right = stray is None and begun - ended in (0, 1)
    ok &= right
    out(f"{begun} leads, one behind the other: each begins with bit 0, {ended} have ended with bit 1{', and the last one goes on' if begun > ended else ''}; frames of two leads never mix, that is proven" + ("" if right else "    WRONG"),
        kind="leads", begun=begun, ended=ended, ok=right)
    # What it costs that nothing good is thrown away: a lane that has lost tries no other rule before its last frame is out
    longest = {both: max((n for n, b in chip.waits if b == both), default=0) for both in HELD}
    right = bool(chip.waits) and all(n <= HELD[both] * BAUD + 4 for both, n in longest.items())
    ok &= right
    out(f"{len(chip.waits)} times a lane has lost the lead, and its last frame was out after {max(longest.values()) / 60:.0f} us at most; never more than {HELD[False] * BAUD / 60:.0f} at this speed, or {HELD[True] * BAUD / 60:.0f} if the other lane waited already, that is proven"
        + ("" if right else "    WRONG"), kind="waits", count=len(chip.waits), clocks=longest[False], clocks_both=longest[True], ok=right)
    payload = sum(len(f.payload) for f in frames)
    out(f"{len(frames)} frames, {len(data)} bytes on the line, {payload} of them payload; {sum(f.lost for f in frames)} frames say that bytes were lost\n",
        kind="totals", frames=len(frames), bytes=len(data), payload=payload, lost=sum(f.lost for f in frames))
    for (slot, rule, _, size), talk in zip(plan, talks):
        sent = bytes(b for o in talk.objects for b in o)
        leads, now = [], None
        for f in frames:
            if f.won:
                now = (f.slot, bytearray(), [])
                leads.append(now)
            if now:
                now[1].extend(f.payload)
                now[2].append(f)
        best = max((x for x in leads if x[0] == slot), key=lambda x: tail(x[1], sent), default=None)
        n, behind = tail(best[1], sent) if best else (0, 0)
        right = n >= len(sent) / 4 and not any(f.lost for f in best[2] if not f.won)
        ok &= right
        apart, enough = room(rule, size)
        what = f"{'unknown ' if slot == SLOT_LEARNED else ''}{'clocked link' if rule.mode == 'clocked' else 'Manchester' if rule.code == 'manchester' else 'UART'}, {rate_text(rule)}"
        out(f"{what:32} slot {slot} leads: the last {n} of {len(sent)} bytes are right, {len(sent) - n} went by while it searched{f', and {behind} came behind the end, made of the next device' if behind else ''}{'' if right else '    WRONG'}\n"
            f"{'':32} a byte every {apart} bits of uo6 or more: {enough} are proven to be enough{'' if apart >= enough else ', so it needs its pauses'}",
            kind="device", slot=slot, sent=len(sent), right=n, behind=behind, apart=apart, enough=enough, ok=right)
    # Rules that do not belong to any device can lead for a while: two UARTs differ in nothing but their stop bits.  What such a slot has sent is wrong, and that is no secret.  docs/FIRMWARE.md, "Limits"
    # Nor is it if the rule is right for a device that has gone: it has won behind the beginning of the next one
    over = {slot: begin for (slot, *_), begin in zip(plan, [*begins[1:], float("inf")])}
    wrong, now, stray = {}, None, True
    for f in frames:
        if f.won:
            now, stray = f.slot, f.time * 60 > over.get(f.slot, -1)
        if stray:
            wrong[now] = wrong.get(now, 0) + len(f.payload)
    for slot, n in wrong.items():
        out(f"{'':32} slot {slot} led for a while, though no device follows it{' any more' if slot in over else ''}: {n} bytes that nobody has sent", kind="false lead", slot=slot, bytes=n)
    learned = read_back(chip, SLOT_LEARNED)
    clocks = learned[0] / max(learned[1] & 0xFF, 1)
    error = clocks / float(unknown.clocks) - 1
    right = abs(error) < .01 and learned[1] >> 8 == 0x77
    ok &= right
    out(f"slot 7 now says {' '.join(f'{w:04x}' for w in learned)}: {clocks:.3f} clocks per bit, the device has {float(unknown.clocks):.3f} ({100 * error:+.2f} %)", kind="learned", words=learned, clocks=round(clocks, 4), ok=right)
    return ok


PARTS = {"learn": "What is on these pins?  Nobody has told the chip.", "rules": "Eight rules in the dictionary", "stream": "Four devices, one after the other on the same pins.  What leaves uo6:"}


def part(name, seed, capture, out):
    out(f"\n== {PARTS[name]}  [golden model, not RTL]")
    return learn(seed, out) if name == "learn" else show_rules(seed, out) if name == "rules" else stream(seed, out, capture)


def recorded(job):
    """A part in a process of its own: what it says, and whether all was right."""
    said = []
    ok = part(*job, lambda text, **fields: said.append((text, fields)))
    return said, ok


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("part", nargs="?", default="all", choices=("learn", "rules", "stream", "all"))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--capture", metavar="FILE")
    a = ap.parse_args(argv)
    if a.capture and a.part not in ("stream", "all"):
        ap.error("--capture belongs to `stream`")

    def out(text, **fields):
        if not a.json:
            print(text, flush=True)
        elif fields:
            print(json.dumps(fields), flush=True)
    if a.part != "all":
        ok = part(a.part, a.seed, a.capture, out)
    else:
        ok = True
        with ProcessPoolExecutor(len(PARTS)) as pool:
            for said, right in pool.map(recorded, [(name, a.seed, a.capture) for name in PARTS]):
                for text, fields in said:
                    out(text, **fields)
                ok &= right
    out(f"\n{'every check has passed' if ok else 'SOMETHING IS WRONG'}", kind="result", ok=ok)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
