#!/usr/bin/env python3
"""Data objects from the diagnostic UART uo6 of the chip (docs/ISA.md, section 7):

    AA 55 | DO_ID | SLOT | FLAGS | TS low, high | LEN | PAYLOAD | CRC-8

    python3 toolchain/do_parser.py capture.bin          one line per frame
    python3 toolchain/do_parser.py --json < /dev/ttyACM0      8N1, 3 Mbaud unless a program has changed it
    python3 toolchain/do_parser.py --clock < /dev/ttyACM0     the times are right also behind a silence of more than 65 ms

Feed bytes in pieces of any size.  A damaged frame costs only itself: the search for the next AA 55 goes on behind its first byte, so a frame that began inside
the damaged one is still found.
"""
import argparse
import json
import sys
import time
from dataclasses import dataclass

SYNC = b"\xAA\x55"
HEADER = 8                                     # bytes in front of the payload
MAX_PAYLOAD = 16                               # the ring of a lane
WON, LOST_LEAD, LANE, LOST, MERGED, ERRORS = (1 << i for i in range(6))
MODES = ("single", "clocked", "differential", "redundant")


def crc8(data, crc=0):
    """Polynomial 0x07, begins with 0, highest bit first: CRC-8/SMBUS."""
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc << 1 ^ (7 if crc & 0x80 else 0)) & 0xFF
    return crc


@dataclass(frozen=True)
class DataObject:
    do_id: int
    slot: int
    flags: int
    ts: int                                    # microseconds, 16 bits
    payload: bytes
    time: int = 0                              # the same without the overflow: behind a silence of more than 65 ms only if the parser is told when the bytes arrive

    won = property(lambda s: bool(s.flags & WON))
    lost_lead = property(lambda s: bool(s.flags & LOST_LEAD))
    lane = property(lambda s: s.flags >> 2 & 1)
    lost = property(lambda s: bool(s.flags & LOST))
    merged = property(lambda s: bool(s.flags & MERGED))
    errors = property(lambda s: bool(s.flags & ERRORS))
    mode = property(lambda s: MODES[s.flags >> 6])

    def to_bytes(self):
        body = bytes([self.do_id, self.slot, self.flags, self.ts & 0xFF, self.ts >> 8, len(self.payload)]) + bytes(self.payload)
        return SYNC + body + bytes([crc8(body)])

    def as_dict(self):
        return {"do": self.do_id, "slot": self.slot, "lane": self.lane, "mode": self.mode, "us": self.time, "payload": self.payload.hex(),
                **{k: True for k in ("won", "lost_lead", "lost", "merged", "errors") if getattr(self, k)}}

    def __str__(self):
        marks = "".join(f" {k}" for k in ("won", "lost_lead", "lost", "merged", "errors") if getattr(self, k))
        return f"{self.time:>10} us  DO {self.do_id:#04x}  slot {self.slot}  lane {self.lane}  {self.mode:<12} [{len(self.payload):2}] {self.payload.hex(' ')}{marks}"


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.skipped = self.damaged = 0        # bytes that belong to no frame; frames with a wrong length or CRC
        self.last = self.heard = None          # time of the last frame, and when it has arrived

    def feed(self, data, arrived=None):
        """The frames that are complete with these bytes.  arrived: when the last of them came, in microseconds of any clock.  TS has 16 bits, so a silence of 65.5 ms or more cannot be seen in it, but a frame is never
        older than 340 bits of uo6 when its TS is fixed and 560 at its end, 2.4 ms at the slowest baud rate (formal/age_props.sv).  So the clock of the host says how often TS has overflowed, if bytes never arrive
        more than 30 ms late.  It may drift by as much between two frames: 100 ppm for five minutes."""
        self.buf += data
        out = []
        while True:
            at = self.buf.find(SYNC)
            if at < 0:
                keep = int(self.buf[-1:] == SYNC[:1])
                self._skip(len(self.buf) - keep)
                return out
            self._skip(at)
            if len(self.buf) < HEADER:
                return out
            n = self.buf[HEADER - 1]
            size = HEADER + n + 1
            possible = n <= MAX_PAYLOAD and self.buf[3] <= 7
            if possible and len(self.buf) < size:
                return out
            if not possible or crc8(self.buf[2:size]):
                self.damaged += 1
                self._skip(1)
                continue
            do_id, slot, flags, lo, hi, _ = self.buf[2:HEADER]
            ts = lo | hi << 8
            step = 0 if self.last is None else ts - self.last & 0xFFFF
            if None not in (arrived, self.heard):
                step += max(round((arrived - self.heard - step) / 65536), 0) << 16
            self.last, self.heard = ts if self.last is None else self.last + step, arrived
            out.append(DataObject(do_id, slot, flags, ts, bytes(self.buf[HEADER:size - 1]), self.last))
            del self.buf[:size]

    def _skip(self, n):
        del self.buf[:n]
        self.skipped += n


def main(argv=None):
    ap = argparse.ArgumentParser(description="data objects from the diagnostic UART")
    ap.add_argument("source", nargs="?", default="-", help="file or device, - for stdin")
    ap.add_argument("--json", action="store_true", help="one JSON object per line")
    ap.add_argument("--clock", action="store_true", help="the bytes come live: count the overflows of TS by the clock of this computer")
    args = ap.parse_args(argv)
    parser = Parser()
    f = sys.stdin.buffer if args.source == "-" else open(args.source, "rb", buffering=0)
    with f:
        while data := (f.read1(4096) if hasattr(f, "read1") else f.read(4096)):
            for frame in parser.feed(data, time.monotonic_ns() // 1000 if args.clock else None):
                print(json.dumps(frame.as_dict()) if args.json else frame, flush=True)
    print(f"{parser.skipped} bytes outside of frames, {parser.damaged} damaged frames", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
