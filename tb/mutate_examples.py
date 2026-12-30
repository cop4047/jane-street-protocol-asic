#!/usr/bin/env python3
"""Do the scenarios of board.py need every instruction of examples/?  Each instruction is changed in several ways and the scenarios of that
program have to fail on the golden model.  Prints the changes that nobody notices; exit code 1 if one is not in EQUIVALENT.

    python3 mutate_examples.py [part of a group name]
"""
import os
import sys
from concurrent.futures import ProcessPoolExecutor

from board import SCENARIOS, run_on_model
import isa

NOP = 0


def mutants(w):
    """(description, word)"""
    yield "original", w
    yield "nop", NOP
    if not w >> 31:
        if w >> 28:
            yield "no wait", w & 0x0FFFFFFF
        if w >> 21 & 7 and w >> 15 & 3:
            yield "without slot B", w & ~(0x3F << 11)
        if w >> 10 & 1:
            yield "without in", w & ~(1 << 10)
        if w >> 8 & 3:
            yield "without branch", w & ~0x3FF
    elif w >> 28 == 0b1000 and w >> 24 & 1:
        for d in (1, -1):
            yield f"immediate {d:+}", w & ~0xFFFF | (w + d) & 0xFFFF
    elif w >> 28 == 0b1001:
        yield "always taken", 0x00000200 | w & 0xFF
        if w >> 24 & 15 in (5, 6):
            yield "other bit", w ^ 1 << 8
    elif w >> 28 == 0b1010:
        yield "blocking or not", w ^ 1 << 26
        yield "other half", w ^ 1 << 25
    elif w >> 28 == 0b1011:
        if w >> 21 & 7:
            yield "no wait", w & ~(7 << 21 | 15 << 24)
        for b in range(16):
            if w >> b & 1 and w & 0xFFFF != 1 << b:
                yield f"without control bit {b}", w & ~(1 << b)
        if w & 3:
            yield "whole or half", w ^ 3


# One program each.  CPOL only changes operands, CPHA selects different instructions of the target.
PROGRAMS = {"uart": ["uart"], "auto_uart": ["auto_uart"], "learn": ["learn"], "ethernet": ["ethernet"], "usb_ls": ["usb_ls"], "i2c_controller": ["i2c_controller"], "i2c_target": ["i2c_target"],
            "spi_controller": [f"spi_controller mode {m}" for m in range(4)],
            "spi_target CPHA 0": ["spi_target mode 0", "spi_target mode 2"], "spi_target CPHA 1": ["spi_target mode 1", "spi_target mode 3"],
            "race": ["race faults", "race hot", "race unknown", "race in turn"], "rules": ["rules"],
            "bridge": ["bridge", "bridge hot"], "inline_stamp_relay": ["inline_stamp_relay"], "can_bus": ["can_bus"], "jtag_tap": ["jtag_tap"], "ps2_host": ["ps2_host"]}
ONLY = {"bridge": 1}                          # the other thread runs race.s, which has scenarios of its own
SAME = {"race"}                                # both threads run the same program: a change is made in both, or the other lane would hide it

# (program, thread, address, change): why it makes no difference
MARGIN = "a constant with some margin"
FRAC = "it is 0 already, or 1/256 clock"
ROOM = "the branch before it has looked: the FIFO is ready"
NO_RX = "the receive pin is not used"
START = "any phase will do, and the timer runs as soon as per is not 0"
EQUIVALENT = {
    ("uart", 0, 2, "immediate +1"): "1/256 clock",
    ("uart", 1, 2, "immediate +1"): "1/256 clock",
    ("auto_uart", 0, 1, "immediate +1"): NO_RX,
    ("auto_uart", 0, 5, "blocking or not"): ROOM,
    ("auto_uart", 0, 17, "without control bit 0"): "any phase will do, and tclr drops the ticks that come too early",
    ("auto_uart", 0, 17, "whole or half"): "any phase will do",
    ("auto_uart", 1, 5, "immediate +1"): "with a single pin there is no other mode",
    ("auto_uart", 1, 5, "immediate -1"): "Manchester and USB both have bit 3",
    ("auto_uart", 1, 13, "immediate +1"): MARGIN,
    ("auto_uart", 1, 13, "immediate -1"): MARGIN,
    ("i2c_controller", 0, 5, "immediate +1"): "bit 0 of osr is never sent",
    ("i2c_controller", 0, 16, "immediate +1"): MARGIN,
    ("i2c_controller", 0, 16, "immediate -1"): MARGIN,
    ("i2c_controller", 0, 28, "whole or half"): MARGIN,
    ("i2c_target", 1, 28, "immediate +1"): MARGIN,
    ("i2c_target", 1, 28, "immediate -1"): MARGIN,
    ("i2c_target", 1, 37, "immediate +1"): "bit 0 of osr is never sent",
    ("i2c_target", 1, 40, "immediate +1"): MARGIN,
    ("i2c_target", 1, 40, "immediate -1"): MARGIN,
    ("ethernet", 0, 4, "immediate +1"): MARGIN,
    ("ethernet", 0, 4, "immediate -1"): MARGIN,
    ("ethernet", 0, 5, "nop"): FRAC,
    ("ethernet", 0, 5, "immediate +1"): FRAC,
    ("ethernet", 0, 5, "immediate -1"): FRAC,
    ("ethernet", 0, 9, "blocking or not"): ROOM,
    ("ethernet", 0, 13, "immediate +1"): NO_RX,
    ("ethernet", 0, 15, "nop"): "it is 0 already",
    ("ethernet", 0, 30, "immediate +1"): NO_RX,
    ("ethernet", 0, 34, "immediate +1"): MARGIN,
    ("ethernet", 0, 34, "immediate -1"): MARGIN,
    ("ethernet", 1, 2, "nop"): MARGIN,
    ("ethernet", 1, 2, "immediate +1"): MARGIN,
    ("ethernet", 1, 2, "immediate -1"): MARGIN,
    ("ethernet", 1, 5, "nop"): START,
    ("ethernet", 1, 5, "whole or half"): START,
    ("ethernet", 1, 6, "immediate +1"): MARGIN,
    ("ethernet", 1, 6, "immediate -1"): MARGIN,
    ("ethernet", 1, 10, "immediate +1"): "the high level at the end of a frame moves this bit out",
    ("ethernet", 1, 10, "immediate -1"): "a row of ones is no more an SFD than a row of zeros",
    ("usb_ls", 0, 2, "nop"): FRAC,
    ("usb_ls", 0, 2, "immediate +1"): FRAC,
    ("usb_ls", 0, 9, "immediate +1"): NO_RX,
    ("usb_ls", 0, 35, "immediate +1"): NO_RX,
    ("usb_ls", 1, 1, "immediate +1"): "every edge restarts the timer",
    ("usb_ls", 1, 1, "immediate -1"): "every edge restarts the timer",
    ("usb_ls", 1, 2, "nop"): FRAC,
    ("usb_ls", 1, 2, "immediate +1"): FRAC,
    ("usb_ls", 1, 2, "immediate -1"): FRAC,
    ("usb_ls", 1, 3, "nop"): START,
    ("usb_ls", 1, 3, "whole or half"): START,
    ("usb_ls", 1, 13, "immediate -1"): "bit 0 moves out before it is looked at",
    ("usb_ls", 1, 28, "nop"): "then it waits two instructions later, and stuffing or CRC tell that bits are missing",
    ("usb_ls", 1, 30, "blocking or not"): ROOM,
    ("usb_ls", 1, 32, "blocking or not"): ROOM,
    ("usb_ls", 1, 53, "blocking or not"): ROOM,
    ("race", 0, 9, "immediate +1"): "5/4 of a symbol instead of 3/2: less room for jitter, but enough for that of the scenarios",
    ("race", 0, 14, "nop"): "one bad report before anything has come: three more are needed until the rules have failed",
    ("race", 0, 14, "without branch"): "one bad report before anything has come: three more are needed until the rules have failed",
    ("race", 0, 16, "immediate +1"): "one bit and then the level at rest: only a header of a few ones and then zeros looks like that, and the next preamble pushes it out",
    ("race", 0, 16, "immediate -1"): "ones and then the level at rest: only a header of ones and then zeros looks like that, and the next preamble pushes it out",
    ("race", 0, 20, "immediate -1"): "the oldest bit of the sync header comes from the preamble in any case",
    ("race", 0, 47, "nop"): "it runs through empty frames instead of waiting, and a good report without a word counts for nothing",
    ("race", 0, 47, "no wait"): "it runs through empty frames instead of waiting, and a good report without a word counts for nothing",
    ("rules", 0, 3, "immediate +1"): "a good report counts for nothing outside of a race",
    ("bridge", 1, 0, "immediate +1"): "the thread that sends has no reports: bit 0 does nothing",
    ("bridge", 1, 10, "whole or half"): "any phase will do",
    ("bridge", 1, 12, "immediate +1"): MARGIN,
    ("bridge", 1, 12, "immediate -1"): MARGIN,
    ("bridge", 1, 17, "immediate +1"): "the thread that sends has no reports: bit 0 does nothing",
    ("bridge", 1, 28, "whole or half"): "the frame signal leads the clock by half a symbol less",
    ("bridge", 1, 44, "immediate +1"): MARGIN,
    ("bridge", 1, 44, "immediate -1"): MARGIN,
    ("bridge", 1, 49, "whole or half"): "the level at rest in front of the preamble is half a symbol shorter",
    ("bridge", 1, 60, "immediate +1"): NO_RX,
    ("inline_stamp_relay", 0, 3, "no wait"): "it looks for a frame every few clocks instead of waiting",
    ("inline_stamp_relay", 1, 0, "immediate -1"): "the level of the data between two frames",
    ("inline_stamp_relay", 1, 1, "immediate +1"): MARGIN,
    ("inline_stamp_relay", 1, 1, "immediate -1"): MARGIN,
    ("inline_stamp_relay", 1, 2, "nop"): FRAC,
    ("inline_stamp_relay", 1, 2, "immediate +1"): FRAC,
    ("inline_stamp_relay", 1, 2, "immediate -1"): FRAC,
    ("inline_stamp_relay", 1, 4, "immediate +1"): NO_RX,
    ("inline_stamp_relay", 1, 6, "immediate +1"): "only bits 14 and 8 are looked at",
    ("inline_stamp_relay", 1, 28, "immediate +1"): NO_RX,
    ("inline_stamp_relay", 1, 28, "immediate -1"): "the receive pin is not used, and the CRC register has no bit order",
    ("inline_stamp_relay", 1, 30, "immediate +1"): NO_RX,
    ("inline_stamp_relay", 1, 30, "immediate -1"): "the receive pin is not used, and the CRC register has no bit order",
    ("inline_stamp_relay", 1, 36, "immediate +1"): MARGIN,
    ("inline_stamp_relay", 1, 36, "immediate -1"): MARGIN,
    ("ps2_host", 0, 2, "immediate +1"): MARGIN,
    ("ps2_host", 0, 2, "immediate -1"): MARGIN,
    ("ps2_host", 0, 13, "whole or half"): MARGIN,
    ("ps2_host", 0, 27, "blocking or not"): "there is one, or it would not be here",
    ("ps2_host", 0, 30, "immediate +1"): MARGIN,
    ("ps2_host", 0, 30, "immediate -1"): MARGIN,
    ("ps2_host", 0, 34, "immediate +1"): MARGIN,
    ("ps2_host", 0, 34, "immediate -1"): MARGIN,
    ("ps2_host", 0, 35, "immediate +1"): NO_RX,
    ("ps2_host", 0, 38, "nop"): "the line rises long before the tick",
    ("ps2_host", 0, 38, "whole or half"): "the line rises long before the tick",
    ("ps2_host", 0, 41, "immediate -1"): MARGIN,
    ("ps2_host", 0, 42, "immediate +1"): MARGIN,
    ("ps2_host", 0, 42, "immediate -1"): MARGIN,
    ("ps2_host", 0, 47, "whole or half"): MARGIN,
    ("ps2_host", 0, 51, "immediate +1"): NO_RX,
    ("can_bus", 0, 4, "nop"): FRAC,
    ("can_bus", 0, 4, "immediate +1"): FRAC,
    ("can_bus", 0, 14, "without control bit 0"): "a tick has just passed: the first bit is 3 clocks shorter",
    ("can_bus", 0, 32, "blocking or not"): "a byte that is not there now is too late in any case",
    ("can_bus", 0, 37, "immediate +1"): MARGIN,
    ("can_bus", 0, 37, "immediate -1"): MARGIN,
    ("can_bus", 0, 39, "no wait"): MARGIN,
    ("can_bus", 0, 41, "blocking or not"): "only behind eight results that nobody has fetched",
    ("can_bus", 0, 52, "other half"): "the byte is thrown away",
    ("can_bus", 1, 1, "immediate +1"): "every edge restarts the timer",
    ("can_bus", 1, 1, "immediate -1"): "every edge restarts the timer",
    ("can_bus", 1, 2, "nop"): FRAC,
    ("can_bus", 1, 2, "immediate +1"): FRAC,
    ("can_bus", 1, 2, "immediate -1"): FRAC,
    ("can_bus", 1, 4, "immediate +1"): MARGIN,
    ("can_bus", 1, 4, "immediate -1"): MARGIN,
    ("can_bus", 1, 52, "immediate +1"): "one bit without an edge to follow",
    ("can_bus", 1, 52, "immediate -1"): "one bit without an edge to follow",
    ("can_bus", 1, 58, "immediate +1"): NO_RX,
    ("can_bus", 1, 58, "immediate -1"): NO_RX,
    ("can_bus", 1, 59, "immediate +1"): MARGIN,
    ("can_bus", 1, 59, "immediate -1"): MARGIN,
    ("can_bus", 1, 61, "immediate +1"): MARGIN,
    ("can_bus", 1, 61, "immediate -1"): MARGIN,
    ("jtag_tap", 0, 0, "nop"): "nobody looks at TMS and TDI before the first clock",
    ("jtag_tap", 0, 0, "without slot B"): "nobody looks at TDI before the first clock",
    ("jtag_tap", 0, 1, "nop"): "it is low after a reset",
    ("jtag_tap", 0, 2, "nop"): "it is 0 already",
    ("jtag_tap", 0, 3, "immediate +1"): MARGIN,
    ("jtag_tap", 0, 4, "nop"): FRAC,
    ("jtag_tap", 0, 4, "immediate +1"): FRAC,
    ("jtag_tap", 0, 4, "immediate -1"): FRAC,
    ("spi_controller", 0, 3, "immediate +1"): "1/256 clock",
    ("spi_controller", 0, 4, "blocking or not"): "n stays 0, and the program asks again",
}


def survives(job):
    program, t, a, what = job
    for group in PROGRAMS[program]:
        for make in SCENARIOS[group].values():
            for seed in range(1 if program in SAME else 2):
                s = make(seed)
                if not s.words[t]:
                    continue
                word = dict(mutants(s.words[t][a])).get(what)
                if word is None or (word == s.words[t][a] and what != "original"):
                    continue
                words = [list(w) for w in s.words]
                words[t][a] = word
                if program in SAME:
                    words[1 - t][a] = word
                try:
                    run_on_model(s, words)
                except Exception:              # an assertion of a device, or a device that got something it cannot make sense of
                    return None
    return job


def main(only=""):
    jobs, text = [], {}
    for program, groups in PROGRAMS.items():
        if only not in program:
            continue
        jobs += [(program, t, 0, "original") for t in range(2)]        # the control: this one has to survive
        for t, words in enumerate(next(iter(SCENARIOS[groups[0]].values()))(0).words[:1 if program in SAME else 2]):
            for a, w in enumerate(words if ONLY.get(program, t) == t else []):
                text[program, t, a] = isa.disasm(w)
                jobs += [(program, t, a, what) for what, m in mutants(w) if m != w]
    with ProcessPoolExecutor(int(os.environ.get("JOBS", max(os.cpu_count() - 4, 1)))) as pool:
        left = [r for r in pool.map(survives, jobs, chunksize=2) if r]
    control = [j for j in jobs if j[3] == "original"]
    assert all(j in left for j in control), "a scenario fails without any change"
    jobs, left = [[j for j in js if j not in control] for js in (jobs, left)]
    new = [r for r in left if r not in EQUIVALENT]
    for r in left:
        print(f"{r[0]}, thread {r[1]}, {r[2]:2d} {text[r[:3]]}: {r[3]}" + (f"  [{EQUIVALENT[r]}]" if r in EQUIVALENT else "  NOT NOTICED"))
    print(f"{len(jobs) - len(left)} of {len(jobs)} changes noticed, {len(left) - len(new)} known to make no difference")
    return 1 if new else 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:2]))
