#!/usr/bin/env python3
"""Data objects from the diagnostic UART uo6 of the chip (docs/ISA.md, section 7):

    AA 55 | DO_ID | SLOT | FLAGS | TS low, high | LEN | PAYLOAD | CRC-8

    python3 toolchain/do_parser.py capture.bin          one line per frame
    python3 toolchain/do_parser.py --json < /dev/ttyACM0      8N1, 3 Mbaud unless a program has changed it

Feed bytes in pieces of any size.  A damaged frame costs only itself: the search for the next AA 55 goes on behind its first byte, so a frame that began inside
the damaged one is still found.
"""
import argparse
import json
import sys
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
    time: int = 0                              # the same without the overflow, if no more than 65 ms are between two frames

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
        self.last = None

    def feed(self, data):
        """The frames that are complete with these bytes."""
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
            self.last = ts if self.last is None else self.last + (ts - self.last & 0xFFFF)
            out.append(DataObject(do_id, slot, flags, ts, bytes(self.buf[HEADER:size - 1]), self.last))
            del self.buf[:size]

    def _skip(self, n):
        del self.buf[:n]
        self.skipped += n


def main(argv=None):
    ap = argparse.ArgumentParser(description="data objects from the diagnostic UART")
    ap.add_argument("source", nargs="?", default="-", help="file or device, - for stdin")
    ap.add_argument("--json", action="store_true", help="one JSON object per line")
    args = ap.parse_args(argv)
    parser = Parser()
    f = sys.stdin.buffer if args.source == "-" else open(args.source, "rb", buffering=0)
    with f:
        while data := (f.read1(4096) if hasattr(f, "read1") else f.read(4096)):
            for frame in parser.feed(data):
                print(json.dumps(frame.as_dict()) if args.json else frame, flush=True)
    print(f"{parser.skipped} bytes outside of frames, {parser.damaged} damaged frames", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
