#!/usr/bin/env python3
"""Rules for the dictionary of the chip (docs/ISA.md, section 7), as four words of 16 bits.

    python3 toolchain/rules.py "slot=0 rate=115200 pins=data do=0x10" "slot=1 pins=clock,data,frame mode=clocked msb do=0x21"
    python3 toolchain/rules.py --replace "slot=0 ..."        for a slot that is in use: wherever the load stops, the slot is empty or has the whole rule

prints the words of each slot and the bytes for examples/rules.s.  Fields: slot, rate or clocks (per symbol), pins (ui0 first: data, clock, frame or -), mode,
code, bits, sync, crc (crc5, crc8, crc15, crc16, with +ones and +inv), do, and msb, clkinv, datainv.
"""
import sys
from dataclasses import dataclass
from fractions import Fraction

CLK = 60_000_000
ROLES = {"-": 0, "clock": 1, "data": 2, "frame": 3}
MODES = {"single": 0, "clocked": 1, "differential": 2, "redundant": 3}
CODES = {"levels": 0, "nrzi": 1, "manchester": 2, "usb": 3}
MOST_MANCHESTER = 43690                        # race.s takes 3/2 of D, and that has to fit into 16 bits
CRCS = {"crc5": 0, "crc8": 1, "crc15": 2, "crc16": 3}


@dataclass(frozen=True)
class Rule:
    """What one slot says.  clocks: length of a symbol, half a bit for Manchester."""
    clocks: Fraction = Fraction(CLK, 115200)
    pins: tuple = ("data",)
    do_id: int = 0
    mode: str = "single"
    code: str = "levels"
    bits: int = 8
    sync: int = 0
    crc: str = ""
    msb: bool = False
    clkinv: bool = False
    datainv: bool = False

    def words(self):
        n, d = ratio(self.clocks, MOST_MANCHESTER if self.code == "manchester" else 0xFFFF)
        count = {r: self.pins.count(r) for r in ROLES}
        if set(self.pins) - set(ROLES) or not 1 <= count["data"] <= 2 or count["clock"] > 1 or count["frame"] > 1:
            raise ValueError("pins: one or two are data, at most one is clock and one frame, the others are -")
        if self.mode == "clocked" and not (count["clock"] and count["frame"]):
            raise ValueError("a clocked rule needs a clock and a frame signal")
        if not 1 <= self.bits <= 16 or not 0 <= self.sync <= 255 or not 0 <= self.do_id <= 255 or len(self.pins) > 4:
            raise ValueError("bits 1 to 16, sync and do 0 to 255, at most four pins")
        line = sum(ROLES[p] << 2 * i for i, p in enumerate(self.pins)) | MODES[self.mode] << 8 | CODES[self.code] << 10 | (self.bits & 15) << 12
        return [d, self.do_id << 8 | n, line, self.sync | crc_rule(self.crc) << 8 | self.msb << 13 | self.clkinv << 14 | self.datainv << 15]

    def to_bytes(self, slot):
        """For examples/rules.s."""
        if not 0 <= slot <= 7:
            raise ValueError("there are slots 0 to 7")
        return bytes([slot]) + b"".join(w.to_bytes(2, "little") for w in self.words())

    def replacing(self, slot):
        """The same rule twice, the first time without a rate.  Once alone, a load that stops behind the rate leaves the new rate with the old pins, and the slot counts as full (formal/whole_props.sv)."""
        once = self.to_bytes(slot)
        return once[:1] + bytes(2) + once[3:] + once


def ratio(clocks, most=0xFFFF):
    """(n, d) with n below 256 and d from 256 to `most`, d/n as near as possible."""
    clocks = Fraction(clocks)
    if not 2 <= clocks <= most:
        raise ValueError(f"a symbol of {float(clocks)} clocks: from 2 to {most} are possible")
    best = min((abs(Fraction(round(clocks * n), n) - clocks), n) for n in range(1, 256) if 256 <= round(clocks * n) <= most)
    return best[1], round(clocks * best[1])


def crc_rule(text):
    if not text:
        return 0
    name, *how = text.split("+")
    if name not in CRCS or set(how) - {"ones", "inv"}:
        raise ValueError(f"unknown CRC '{text}'")
    return 16 | CRCS[name] << 2 | ("ones" in how) << 1 | ("inv" in how)


def parse(text):
    """(slot, Rule) from 'slot=0 rate=115200 pins=data do=0x10'"""
    slot, given = None, {}
    for part in text.split():
        key, eq, value = part.partition("=")
        if key in ("msb", "clkinv", "datainv") and not eq:
            given[key] = True
        elif key == "slot":
            slot = int(value, 0)
        elif key == "rate":
            given["clocks"] = Fraction(CLK) / Fraction(value)
        elif key == "clocks":
            given["clocks"] = Fraction(value)
        elif key == "pins":
            given["pins"] = tuple(value.split(","))
        elif key in ("mode", "code", "crc"):
            given[key] = value
        elif key in ("bits", "sync", "do"):
            given["do_id" if key == "do" else key] = int(value, 0)
        else:
            raise ValueError(f"unknown field '{part}'")
    if slot is None:
        raise ValueError("slot= is missing")
    return slot, Rule(**given)


def main(argv):
    if not argv:
        print(__doc__)
        return 2
    replace = "--replace" in argv
    try:
        for text in (a for a in argv if a != "--replace"):
            slot, rule = parse(text)
            print(f"slot {slot}: " + " ".join(f"{w:04x}" for w in rule.words()) + "   bytes " + (rule.replacing(slot) if replace else rule.to_bytes(slot)).hex(" "))
    except (ValueError, KeyError, ZeroDivisionError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
