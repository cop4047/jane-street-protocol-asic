#!/usr/bin/env python3
"""Interactive protocol-learning and binary DO-frame waveform analyzer.

Decodes binary Data Object (DO) TLV frames from the chip's diagnostic UART uo6
using toolchain/do_parser.py:

    AA 55 | DO_ID | SLOT | FLAGS | TS_LO TS_HI | LEN | PAYLOAD (0..16 B) | CRC-8

Also drives model/emu_model.py (Learner and CrcHunter) on 4-pin ui[3:0] digital
waveforms to visualize protocol discovery, pin roles, differential/redundant
pairs, rational symbol timing, and suggested toolchain/rules.py slot entries.

Outputs:
  * Crisp ASCII timelines, single-frame TLV dissections, and 4-pin logic traces
  * Self-contained offline HTML reports with interactive SVG timelines,
    filtering, byte-level TLV inspection, and 4-channel waveform zoom/pan
  * An interactive REPL for exploring captures and learning waveforms

Examples:
    python3 tools/protocol_visualizer.py demo --html report.html
    python3 tools/protocol_visualizer.py analyze capture.bin --html out.html
    python3 tools/protocol_visualizer.py learn --demo spi --unit 16 --html spi.html
    python3 tools/protocol_visualizer.py interactive
"""
from __future__ import annotations

import argparse
import html as html_lib
import json
import os
import random
import re
import shlex
import sys
from dataclasses import dataclass, field
from fractions import Fraction
from typing import Any, Callable, Iterable, Sequence, TextIO

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _subdir in ("toolchain", "model"):
    _path = os.path.join(REPO_ROOT, _subdir)
    if _path not in sys.path:
        sys.path.insert(0, _path)

import asm  # noqa: E402
import do_parser  # noqa: E402
from do_parser import (  # noqa: E402
    ERRORS,
    HEADER,
    LANE,
    LOST,
    LOST_LEAD,
    MAX_PAYLOAD,
    MERGED,
    MODES as DO_MODES,
    SYNC,
    WON,
    DataObject,
    Parser,
    crc8,
)
import emu_model  # noqa: E402
from emu_model import (  # noqa: E402
    CLOCK,
    CLOCKED,
    CRCS as REG_CRCS,
    CrcHunter,
    DATA,
    DIFFERENTIAL,
    Emu,
    FRAME,
    HUNT,
    LC_MANCH,
    LC_NONE,
    LC_NRZI,
    LC_USB,
    LEARN,
    Learner,
    PAIRS,
    QUIET,
    R_CFG,
    R_INIT,
    R_LEFT,
    R_LEN,
    R_N,
    R_POLY,
    R_SHIFT,
    REDUNDANT,
    ROLES as REG_ROLES,
    Race,
    Rules,
    SINGLE,
    T_CFG,
    T_CRC,
    T_SHIFT,
    UNIT_D,
    UNIT_N,
)
import rules as rule_mod  # noqa: E402
from rules import CLK as DEFAULT_CLK_HZ, Rule, parse as parse_rule_spec  # noqa: E402

FLAG_NAMES = ("won", "lost_lead", "lost", "merged", "errors")
LEARNER_STATE_NAMES = {
    Learner.IDLE: "IDLE",
    Learner.FIND: "FIND",
    Learner.TMIN: "TMIN",
    Learner.AVG: "AVG",
    Learner.MEAS: "MEAS",
    Learner.EVAL: "EVAL",
}
ROLE_NAMES = {QUIET: "quiet", CLOCK: "clock", DATA: "data", FRAME: "frame"}
ROLE_SHORT = {"quiet": "---", "clock": "CLK", "data": "DAT", "frame": "FRM"}
ROLE_TO_RULE_PIN = {"quiet": "-", "clock": "clock", "data": "data", "frame": "frame"}
MODE_NAMES = {SINGLE: "single", CLOCKED: "clocked", DIFFERENTIAL: "differential", REDUNDANT: "redundant"}
CODE_NAMES = {LC_NONE: "levels", LC_NRZI: "nrzi", LC_MANCH: "manchester", LC_USB: "usb"}
PAIR_LABELS = ("ui0-ui1", "ui0-ui2", "ui0-ui3", "ui1-ui2", "ui1-ui3", "ui2-ui3")
CRC_POLY_META = (
    ("crc5", "CRC-5 (USB token)", 0x14, 5),
    ("crc8", "CRC-8 (0x07 / SMBUS)", 0xE0, 8),
    ("crc15", "CRC-15 (CAN)", 0x4CD1, 15),
    ("crc16", "CRC-16 (CCITT / X.25)", 0x8408, 16),
)


# ------------------------------------------------------------------ Data models
@dataclass(frozen=True)
class DecodeResult:
    """Result of feeding a raw DO stream through toolchain/do_parser.Parser."""

    frames: list[DataObject]
    skipped: int
    damaged: int
    trailing_bytes: bytes
    total_bytes: int
    uart_framing_errors: int = 0
    uart_bit_clocks: int | None = None


@dataclass(frozen=True)
class UartDecodeResult:
    """Result of demodulating an 8N1 uo[6] UART logic trace into binary DO TLV frames."""

    raw_bytes: bytes
    decoded: DecodeResult
    bit_clocks: int
    framing_errors: int
    total_samples: int
    byte_offsets: tuple[int, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "bit_clocks": self.bit_clocks,
            "total_samples": self.total_samples,
            "decoded_uart_bytes": len(self.raw_bytes),
            "framing_errors": self.framing_errors,
            "do_frames": len(self.decoded.frames),
            "skipped_bytes": self.decoded.skipped,
            "damaged_frames": self.decoded.damaged,
        }


def _frame_time_us(obj: DataObject) -> int:
    """Return unwrapped microsecond timestamp, falling back to raw ts if constructed manually."""
    return obj.time if (obj.time or obj.ts == 0) else obj.ts


@dataclass(frozen=True)
class FrameRecord:
    """Decoded DO frame enriched with TLV wire dissection and timing delta."""

    index: int
    obj: DataObject
    delta_us: int
    wire_bytes: bytes
    rule_label: str = ""

    @property
    def flag_names(self) -> tuple[str, ...]:
        return tuple(name for name in FLAG_NAMES if getattr(self.obj, name))

    @property
    def crc_byte(self) -> int:
        return self.wire_bytes[-1]

    @property
    def payload_ascii(self) -> str:
        return "".join(chr(b) if 32 <= b <= 126 else "." for b in self.obj.payload)

    def tlv_dict(self) -> dict[str, Any]:
        return {
            "index": self.index,
            "sync": SYNC.hex(" ").upper(),
            "do_id": self.obj.do_id,
            "do_id_hex": f"0x{self.obj.do_id:02X}",
            "slot": self.obj.slot,
            "lane": self.obj.lane,
            "mode": self.obj.mode,
            "flags_raw": self.obj.flags,
            "flags_hex": f"0x{self.obj.flags:02X}",
            "flags": list(self.flag_names),
            "ts_raw": self.obj.ts,
            "time_us": _frame_time_us(self.obj),
            "delta_us": self.delta_us,
            "length": len(self.obj.payload),
            "payload_hex": self.obj.payload.hex(" "),
            "payload_ascii": self.payload_ascii,
            "crc8": self.crc_byte,
            "crc8_hex": f"0x{self.crc_byte:02X}",
            "wire_hex": self.wire_bytes.hex(" "),
            "rule_label": self.rule_label,
        }


@dataclass(frozen=True)
class LeadSegment:
    """A contiguous period during which a single (lane, slot) leads the race."""

    lane: int
    slot: int
    do_id: int
    mode: str
    start_us: int
    end_us: int
    frame_count: int
    byte_count: int
    won_explicit: bool
    lost_explicit: bool
    had_errors: bool
    had_drops: bool
    first_index: int
    last_index: int

    @property
    def duration_us(self) -> int:
        return max(self.end_us - self.start_us, 0)

    def to_dict(self) -> dict[str, Any]:
        return {
            "lane": self.lane,
            "slot": self.slot,
            "do_id": self.do_id,
            "mode": self.mode,
            "start_us": self.start_us,
            "end_us": self.end_us,
            "duration_us": self.duration_us,
            "frame_count": self.frame_count,
            "byte_count": self.byte_count,
            "won_explicit": self.won_explicit,
            "lost_explicit": self.lost_explicit,
            "had_errors": self.had_errors,
            "had_drops": self.had_drops,
            "first_index": self.first_index,
            "last_index": self.last_index,
        }


@dataclass(frozen=True)
class SlotSummary:
    slot: int
    lane: int
    do_ids: tuple[int, ...]
    modes: tuple[str, ...]
    frames: int
    bytes: int
    won: int
    lost_lead: int
    lost: int
    merged: int
    errors: int
    rule_label: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "slot": self.slot,
            "lane": self.lane,
            "do_ids": [f"0x{d:02X}" for d in self.do_ids],
            "modes": list(self.modes),
            "frames": self.frames,
            "bytes": self.bytes,
            "won": self.won,
            "lost_lead": self.lost_lead,
            "lost": self.lost,
            "merged": self.merged,
            "errors": self.errors,
            "rule_label": self.rule_label,
        }


@dataclass(frozen=True)
class LaneSummary:
    lane: int
    slots: tuple[int, ...]
    frames: int
    bytes: int
    won: int
    lost_lead: int
    lost: int
    merged: int
    errors: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "lane": self.lane,
            "slots": list(self.slots),
            "frames": self.frames,
            "bytes": self.bytes,
            "won": self.won,
            "lost_lead": self.lost_lead,
            "lost": self.lost,
            "merged": self.merged,
            "errors": self.errors,
        }


@dataclass(frozen=True)
class StreamSummary:
    """Reassembled DO payload stream and inter-frame latency stats per (slot, do_id)."""

    slot: int
    do_id: int
    lanes: tuple[int, ...]
    modes: tuple[str, ...]
    frame_count: int
    total_bytes: int
    payload: bytes
    min_delta_us: int | None
    avg_delta_us: float | None
    max_delta_us: int | None
    drops: int
    errors: int
    rule_label: str = ""

    @property
    def payload_ascii(self) -> str:
        return "".join(chr(b) if 32 <= b <= 126 else "." for b in self.payload)

    def to_dict(self) -> dict[str, Any]:
        return {
            "slot": self.slot,
            "do_id": self.do_id,
            "do_id_hex": f"0x{self.do_id:02X}",
            "lanes": list(self.lanes),
            "modes": list(self.modes),
            "frame_count": self.frame_count,
            "total_bytes": self.total_bytes,
            "payload_hex": self.payload.hex(" "),
            "payload_ascii": self.payload_ascii,
            "min_delta_us": self.min_delta_us,
            "avg_delta_us": round(self.avg_delta_us, 2) if self.avg_delta_us is not None else None,
            "max_delta_us": self.max_delta_us,
            "drops": self.drops,
            "errors": self.errors,
            "rule_label": self.rule_label,
        }


@dataclass(frozen=True)
class VcdSignalInfo:
    """Metadata for one declared variable inside an IEEE 1364 VCD header."""

    var_type: str
    width: int
    id_code: str
    full_name: str
    short_name: str
    raw_ref: str
    msb: int
    lsb: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "var_type": self.var_type,
            "width": self.width,
            "id_code": self.id_code,
            "full_name": self.full_name,
            "short_name": self.short_name,
            "raw_ref": self.raw_ref,
            "msb": self.msb,
            "lsb": self.lsb,
        }


@dataclass(frozen=True)
class VcdHeaderInfo:
    """Summary of an IEEE 1364 VCD file's timescale, signals, and timestamp range."""

    timescale: str
    signals: tuple[VcdSignalInfo, ...]
    start_time: int | None
    end_time: int | None
    timestamp_count: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "timescale": self.timescale,
            "start_time": self.start_time,
            "end_time": self.end_time,
            "timestamp_count": self.timestamp_count,
            "signals": [s.to_dict() for s in self.signals],
        }


@dataclass(frozen=True)
class TimelineAnalysis:
    """Aggregated protocol race and DO-frame telemetry over a capture."""

    records: list[FrameRecord]
    skipped: int
    damaged: int
    trailing_bytes: bytes
    total_bytes: int
    start_us: int
    end_us: int
    duration_us: int
    total_payload_bytes: int
    bytes_per_sec: float
    frames_per_sec: float
    lanes: dict[int, LaneSummary]
    slots: dict[int, SlotSummary]
    segments: list[LeadSegment]
    anomalies: list[str]
    rules_map: dict[int, Rule] = field(default_factory=dict)
    clk_hz: int = DEFAULT_CLK_HZ
    uart_framing_errors: int = 0
    uart_bit_clocks: int | None = None
    streams: tuple[StreamSummary, ...] = ()

    def filter(
        self,
        *,
        lane: int | None = None,
        slot: int | None = None,
        do_id: int | None = None,
        mode: str | None = None,
        flag: str | None = None,
        payload_contains: str | None = None,
        min_us: int | None = None,
        max_us: int | None = None,
    ) -> TimelineAnalysis:
        """Return a new TimelineAnalysis containing only matching frames."""
        if lane is not None and lane not in (0, 1):
            raise ValueError(f"invalid lane {lane!r} (expected 0 or 1)")
        if slot is not None and not 0 <= slot <= 7:
            raise ValueError(f"invalid slot {slot!r} (expected 0..7)")
        if do_id is not None and not 0 <= do_id <= 255:
            raise ValueError(f"invalid do_id {do_id!r} (expected 0..255)")
        if mode is not None and mode not in DO_MODES:
            raise ValueError(f"unknown mode {mode!r} (choose: {', '.join(DO_MODES)})")
        if flag is not None and flag not in FLAG_NAMES:
            raise ValueError(f"unknown flag {flag!r} (choose: {', '.join(FLAG_NAMES)})")
        if min_us is not None and max_us is not None and min_us > max_us:
            raise ValueError(f"min_us ({min_us}) must be <= max_us ({max_us})")
        needle = payload_contains.lower().strip() if payload_contains else None
        needle_hex = re.sub(r"\s+", "", needle) if needle else None
        kept: list[DataObject] = []
        for rec in self.records:
            obj = rec.obj
            if lane is not None and obj.lane != lane:
                continue
            if slot is not None and obj.slot != slot:
                continue
            if do_id is not None and obj.do_id != do_id:
                continue
            if mode is not None and obj.mode != mode:
                continue
            if flag is not None and not getattr(obj, flag):
                continue
            if min_us is not None and _frame_time_us(obj) < min_us:
                continue
            if max_us is not None and _frame_time_us(obj) > max_us:
                continue
            if needle:
                hex_compact = obj.payload.hex()
                ascii_low = rec.payload_ascii.lower()
                if needle_hex not in hex_compact and needle not in ascii_low:
                    continue
            kept.append(obj)
        decoded = DecodeResult(
            frames=kept,
            skipped=self.skipped,
            damaged=self.damaged,
            trailing_bytes=self.trailing_bytes,
            total_bytes=self.total_bytes,
            uart_framing_errors=self.uart_framing_errors,
            uart_bit_clocks=self.uart_bit_clocks,
        )
        return analyze_frames(decoded, rules_map=self.rules_map, clk_hz=self.clk_hz)

    def to_dict(self) -> dict[str, Any]:
        return {
            "summary": {
                "frame_count": len(self.records),
                "total_payload_bytes": self.total_payload_bytes,
                "total_wire_bytes": self.total_bytes,
                "skipped_bytes": self.skipped,
                "damaged_frames": self.damaged,
                "trailing_bytes": len(self.trailing_bytes),
                "uart_framing_errors": self.uart_framing_errors,
                "uart_bit_clocks": self.uart_bit_clocks,
                "start_us": self.start_us,
                "end_us": self.end_us,
                "duration_us": self.duration_us,
                "bytes_per_sec": round(self.bytes_per_sec, 2),
                "frames_per_sec": round(self.frames_per_sec, 2),
            },
            "lanes": {str(k): v.to_dict() for k, v in sorted(self.lanes.items())},
            "slots": {str(k): v.to_dict() for k, v in sorted(self.slots.items())},
            "segments": [seg.to_dict() for seg in self.segments],
            "streams": [st.to_dict() for st in self.streams],
            "anomalies": list(self.anomalies),
            "frames": [rec.tlv_dict() for rec in self.records],
        }


@dataclass(frozen=True)
class LearnerTransition:
    cycle: int
    from_state: str
    to_state: str


@dataclass(frozen=True)
class LearnVerdict:
    """Decoded protocol-learning verdict from model/emu_model.Learner."""

    done: bool
    credible: bool
    mode: str
    code: str
    busiest_pin: int
    partner_pin: int
    roles: tuple[str, str, str, str]
    diff_pairs: tuple[str, ...]
    same_pairs: tuple[str, ...]
    unit_n: int
    unit_d: int
    symbol_clocks: float | None
    symbol_rate_hz: float | None
    edge_counts: tuple[int, int, int, int]
    cycles_taken: int
    transitions: tuple[LearnerTransition, ...]
    raw_registers: dict[str, int]
    suggested_rule: Rule | None = None
    suggested_rule_spec: str | None = None
    suggested_rule_words: tuple[int, int, int, int] | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "done": self.done,
            "credible": self.credible,
            "mode": self.mode,
            "code": self.code,
            "busiest_pin": f"ui{self.busiest_pin}",
            "partner_pin": f"ui{self.partner_pin}",
            "roles": {f"ui{i}": role for i, role in enumerate(self.roles)},
            "diff_pairs": list(self.diff_pairs),
            "same_pairs": list(self.same_pairs),
            "unit_n": self.unit_n,
            "unit_d": self.unit_d,
            "symbol_clocks": round(self.symbol_clocks, 4) if self.symbol_clocks is not None else None,
            "symbol_rate_hz": round(self.symbol_rate_hz, 2) if self.symbol_rate_hz is not None else None,
            "edge_counts": {f"ui{i}": c for i, c in enumerate(self.edge_counts)},
            "cycles_taken": self.cycles_taken,
            "transitions": [
                {"cycle": t.cycle, "from": t.from_state, "to": t.to_state}
                for t in self.transitions
            ],
            "raw_registers": dict(self.raw_registers),
            "suggested_rule_spec": self.suggested_rule_spec,
            "suggested_rule_words": (
                [f"0x{w:04X}" for w in self.suggested_rule_words]
                if self.suggested_rule_words is not None
                else None
            ),
        }


@dataclass(frozen=True)
class CrcHypothesis:
    index: int
    key: str
    label: str
    poly: int
    width: int
    starts_with_ones: bool
    inverted: bool

    def to_dict(self) -> dict[str, Any]:
        return {
            "index": self.index,
            "key": self.key,
            "label": self.label,
            "poly": f"0x{self.poly:X}",
            "width": self.width,
            "starts_with_ones": self.starts_with_ones,
            "inverted": self.inverted,
        }


@dataclass(frozen=True)
class CrcHuntResult:
    frames_judged: int
    alive_mask: int
    unique: bool
    best: CrcHypothesis | None
    surviving: tuple[CrcHypothesis, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "frames_judged": self.frames_judged,
            "alive_mask": f"0x{self.alive_mask:04X}",
            "unique": self.unique,
            "best": self.best.to_dict() if self.best else None,
            "surviving": [h.to_dict() for h in self.surviving],
        }


# ------------------------------------------------------------------ Decoding
@dataclass(frozen=True)
class DecodedRuleEntry:
    """Decoded 64-bit rule dictionary slot (rule_d, rule_n, rule_line, rule_frame)."""

    words: tuple[int, int, int, int]
    valid: bool
    rule_d: int
    rule_n: int
    do_id: int
    roles: tuple[str, str, str, str]
    mode: str
    code: str
    bits: int
    sync: int
    crc_key: str
    msb: bool
    clkinv: bool
    datainv: bool
    symbol_clocks: float | None
    symbol_rate_hz: float | None
    hw_regs: dict[str, int]

    def to_dict(self) -> dict[str, Any]:
        return {
            "words": [f"0x{w:04X}" for w in self.words],
            "valid": self.valid,
            "rule_d": self.rule_d,
            "rule_n": self.rule_n,
            "do_id": self.do_id,
            "do_id_hex": f"0x{self.do_id:02X}",
            "roles": {f"ui{i}": r for i, r in enumerate(self.roles)},
            "mode": self.mode,
            "code": self.code,
            "bits": self.bits,
            "sync": self.sync,
            "sync_hex": f"0x{self.sync:02X}",
            "crc": self.crc_key or None,
            "msb": self.msb,
            "clkinv": self.clkinv,
            "datainv": self.datainv,
            "symbol_clocks": round(self.symbol_clocks, 4) if self.symbol_clocks is not None else None,
            "symbol_rate_hz": round(self.symbol_rate_hz, 2) if self.symbol_rate_hz is not None else None,
            "hw_regs": {k: f"0x{v:04X}" for k, v in self.hw_regs.items()},
        }


def decode_rule_words(words: Sequence[int], *, clk_hz: int = DEFAULT_CLK_HZ) -> DecodedRuleEntry:
    """Decode four 16-bit rule dictionary words via model/emu_model.Rules."""
    if len(words) != 4:
        raise ValueError(f"expected 4 16-bit rule words, got {len(words)}")
    vals: list[int] = []
    for idx, raw_w in enumerate(words):
        w = int(raw_w)
        if not 0 <= w <= 0xFFFF:
            raise ValueError(f"rule word {idx} value {w} out of 16-bit range 0..0xFFFF")
        vals.append(w)
    w0, w1, w2, w3 = vals
    rules_hw = Rules()
    rules_hw.slots[0] = [w0, w1, w2, w3]
    valid = rules_hw.valid(0)
    n = w1 & 0xFF
    do_id = (w1 >> 8) & 0xFF
    roles = tuple(ROLE_NAMES[r] for r in rules_hw.roles(0))
    mode = MODE_NAMES[rules_hw.mode(0)]
    code = CODE_NAMES[(w2 >> 10) & 3]
    bits = (w2 >> 12) or 16
    sync = w3 & 0xFF
    crc_bits = (w3 >> 8) & 0x1F
    if crc_bits & 0x10:
        crc_key = _crc_hypothesis(crc_bits & 0xF).key
    else:
        crc_key = ""
    msb = bool(w3 >> 13 & 1)
    clkinv = bool(w3 >> 14 & 1)
    datainv = bool(w3 >> 15 & 1)
    sym_clocks = (w0 / n) if (valid and n > 0) else None
    sym_rate = (clk_hz * n / w0) if (valid and n > 0 and w0 > 0) else None
    hw_regs = {
        "r_cfg": rules_hw.read(0, R_CFG),
        "r_poly": rules_hw.read(0, R_POLY),
        "r_init": rules_hw.read(0, R_INIT),
        "r_left": rules_hw.read(0, R_LEFT),
        "r_len": rules_hw.read(0, R_LEN),
        "r_shift": rules_hw.read(0, R_SHIFT),
        "r_n": rules_hw.read(0, R_N),
        "t_cfg": rules_hw.read(0, T_CFG),
        "t_shift": rules_hw.read(0, T_SHIFT),
        "t_crc": rules_hw.read(0, T_CRC),
    }
    return DecodedRuleEntry(
        words=(w0, w1, w2, w3),
        valid=valid,
        rule_d=w0,
        rule_n=n,
        do_id=do_id,
        roles=(roles[0], roles[1], roles[2], roles[3]),
        mode=mode,
        code=code,
        bits=bits,
        sync=sync,
        crc_key=crc_key,
        msb=msb,
        clkinv=clkinv,
        datainv=datainv,
        symbol_clocks=sym_clocks,
        symbol_rate_hz=sym_rate,
        hw_regs=hw_regs,
    )


def decode_rule_bytes(data: bytes, *, clk_hz: int = DEFAULT_CLK_HZ) -> list[tuple[int, DecodedRuleEntry]]:
    """Decode one or more 9-byte examples/rules.s records ([slot, 4x uint16 LE])."""
    raw = bytes(data)
    if not raw or len(raw) % 9 != 0:
        raise ValueError(f"expected a non-empty multiple of 9 bytes for rule records, got {len(raw)} byte(s)")
    out: list[tuple[int, DecodedRuleEntry]] = []
    for off in range(0, len(raw), 9):
        slot = raw[off]
        if not 0 <= slot <= 7:
            raise ValueError(f"rule record at byte {off}: slot {slot} out of range 0..7")
        words = [int.from_bytes(raw[off + 1 + 2 * i : off + 3 + 2 * i], "little") for i in range(4)]
        out.append((slot, decode_rule_words(words, clk_hz=clk_hz)))
    return out


def describe_rule(rule: Rule, clk_hz: int = DEFAULT_CLK_HZ) -> str:
    """Short human-readable summary of a toolchain/rules.Rule."""
    hz = float(Fraction(clk_hz) / Fraction(rule.clocks))
    if hz >= 1_000_000:
        rate_str = f"{hz / 1_000_000:.2f} MHz"
    elif hz >= 1_000:
        rate_str = f"{hz / 1_000:.1f} kHz"
    else:
        rate_str = f"{hz:.1f} Hz"
    parts = [rule.mode, rule.code, rate_str, f"{rule.bits}b"]
    if rule.crc:
        parts.append(rule.crc)
    if rule.msb:
        parts.append("MSB")
    return " ".join(parts)


def decode_do_stream(data: bytes, *, chunk_size: int | None = None) -> DecodeResult:
    """Decode binary DO TLV frames via toolchain/do_parser.Parser."""
    raw = bytes(data)
    parser = Parser()
    frames: list[DataObject] = []
    if chunk_size is None or chunk_size <= 0:
        frames.extend(parser.feed(raw))
    else:
        for offset in range(0, len(raw), chunk_size):
            frames.extend(parser.feed(raw[offset : offset + chunk_size]))
    return DecodeResult(
        frames=frames,
        skipped=parser.skipped,
        damaged=parser.damaged,
        trailing_bytes=bytes(parser.buf),
        total_bytes=len(raw),
    )


def decode_do_hex(text: str) -> DecodeResult:
    """Decode whitespace/comment-tolerant hexadecimal text containing DO frames."""
    cleaned_lines = [line.split("#", 1)[0].split(";", 1)[0] for line in text.lstrip("\ufeff").splitlines()]
    joined = re.sub(r"\b0[xX](?=[0-9a-fA-F])", "", "\n".join(cleaned_lines))
    bad = re.search(r"[^0-9a-fA-F\s,:\-_]", joined)
    if bad:
        raise ValueError(f"invalid character {bad.group(0)!r} in hex input")
    hex_str = re.sub(r"[^0-9a-fA-F]", "", joined)
    if len(hex_str) % 2:
        raise ValueError(f"hex input has an odd number of hex digits ({len(hex_str)})")
    return decode_do_stream(bytes.fromhex(hex_str))


def encode_do_uart_waveform(
    data: bytes,
    *,
    bit_clocks: int = 4,
    idle_before: int = 4,
    idle_after: int = 4,
    bit_index: int | None = None,
) -> list[int]:
    """Encode raw DO bytes into an 8N1 idle-high uo[6] UART logic sample trace."""
    if bit_clocks < 1:
        raise ValueError("bit_clocks must be >= 1")
    if idle_before < 0 or idle_after < 0:
        raise ValueError("idle_before and idle_after must be >= 0")
    if bit_index is not None and not 0 <= bit_index <= 7:
        raise ValueError("bit_index must be in 0..7")
    hi = (1 << bit_index) if bit_index is not None else 1
    out: list[int] = [hi] * idle_before
    for byte_val in data:
        bits = [0] + [(byte_val >> b) & 1 for b in range(8)] + [1]
        for bit in bits:
            lvl = hi if bit else 0
            out.extend([lvl] * bit_clocks)
    out.extend([hi] * idle_after)
    return out


def _parse_bit_clocks_arg(value: int | str) -> int | str:
    """Validate a CLI/REPL bit_clocks argument: 'auto' or a positive integer."""
    if isinstance(value, str):
        low = value.strip().lower()
        if low == "auto":
            return "auto"
        val = int(low, 0)
    else:
        if isinstance(value, bool):
            raise ValueError("bit_clocks must be a positive integer or 'auto'")
        val = int(value)
    if val < 1:
        raise ValueError("bit_clocks must be >= 1 or 'auto'")
    return val


def estimate_uart_bit_clocks(
    samples: Sequence[int],
    *,
    bit_index: int | None = None,
) -> int:
    """Auto-detect integer clocks/bit of an 8N1 uo[6] DO UART trace.

    Uses interior pulse run lengths (every AA 55 DO header produces 1-bit alternating
    runs) and validates candidates by selecting the bit period that maximizes
    CRC-8-verified DO frames with minimal UART framing errors.
    """
    if bit_index is not None and not 0 <= bit_index <= 7:
        raise ValueError("bit_index must be in 0..7")
    shift = bit_index if bit_index is not None else 0
    bits = [(int(s) >> shift) & 1 for s in samples]
    if not bits:
        raise ValueError("cannot auto-detect UART bit_clocks: empty waveform")

    runs: list[int] = []
    cur = bits[0]
    run_len = 1
    for b in bits[1:]:
        if b == cur:
            run_len += 1
        else:
            runs.append(run_len)
            cur = b
            run_len = 1
    runs.append(run_len)

    if len(runs) < 2:
        raise ValueError("cannot auto-detect UART bit_clocks: no signal transitions found")
    interior = runs[1:-1] if len(runs) >= 3 else runs
    counts: dict[int, int] = {}
    for r in interior:
        counts[r] = counts.get(r, 0) + 1

    smallest = sorted(counts.keys())[:8]
    most_common = [k for k, _ in sorted(counts.items(), key=lambda kv: (-kv[1], kv[0]))[:6]]
    cand_set: set[int] = set(smallest) | set(most_common)
    for base in list(smallest[:3]) + list(most_common[:3]):
        if base > 1:
            cand_set.add(base - 1)
        cand_set.add(base + 1)

    fallback = min((r for r, c in counts.items() if c >= 2), default=min(interior))
    best_c: int | None = None
    best_score: tuple[int, int, int, int, int] | None = None
    for cand in sorted(cand_set):
        res = decode_do_uart_waveform(samples, bit_clocks=cand, bit_index=bit_index)
        if not res.decoded.frames:
            continue
        score = (
            len(res.decoded.frames),
            -res.framing_errors,
            -res.decoded.damaged,
            -res.decoded.skipped,
            -abs(cand - fallback),
        )
        if best_score is None or score > best_score:
            best_score = score
            best_c = cand
    return best_c if best_c is not None else fallback


def decode_do_uart_waveform(
    samples: Sequence[int],
    *,
    bit_clocks: int | str = 20,
    bit_index: int | None = None,
) -> UartDecodeResult:
    """Demodulate an 8N1 idle-high uo[6] UART trace and decode its binary DO TLV frames."""
    resolved_bc = _parse_bit_clocks_arg(bit_clocks)
    if resolved_bc == "auto":
        resolved_bc = estimate_uart_bit_clocks(samples, bit_index=bit_index)
    assert isinstance(resolved_bc, int)
    bit_clocks_int = resolved_bc
    if bit_index is not None and not 0 <= bit_index <= 7:
        raise ValueError("bit_index must be in 0..7")
    shift = bit_index if bit_index is not None else 0
    bits = [(int(s) >> shift) & 1 for s in samples]
    n = len(bits)
    raw = bytearray()
    offsets: list[int] = []
    framing_errors = 0
    i = 0
    half = bit_clocks_int // 2
    while i < n:
        if bits[i] == 0:
            first_data = i + bit_clocks_int + half
            stop_idx = i + 9 * bit_clocks_int + half
            if stop_idx >= n:
                break
            val = 0
            for b in range(8):
                val |= bits[first_data + b * bit_clocks_int] << b
            if bits[stop_idx] == 1:
                raw.append(val)
                offsets.append(i)
                i = stop_idx
            else:
                framing_errors += 1
                i = stop_idx + 1
                while i < n and bits[i] == 0:
                    i += 1
        else:
            i += 1
    raw_bytes = bytes(raw)
    base = decode_do_stream(raw_bytes)
    decoded = DecodeResult(
        frames=base.frames,
        skipped=base.skipped,
        damaged=base.damaged,
        trailing_bytes=base.trailing_bytes,
        total_bytes=base.total_bytes,
        uart_framing_errors=framing_errors,
        uart_bit_clocks=bit_clocks_int,
    )
    return UartDecodeResult(
        raw_bytes=raw_bytes,
        decoded=decoded,
        bit_clocks=bit_clocks_int,
        framing_errors=framing_errors,
        total_samples=n,
        byte_offsets=tuple(offsets),
    )


def decode_do_jsonl(text: str) -> DecodeResult:
    """Decode JSON-lines output produced by `toolchain/do_parser.py --json`."""
    frames: list[DataObject] = []
    total_wire = 0
    for line_no, raw_line in enumerate(text.lstrip("\ufeff").splitlines(), 1):
        line = raw_line.strip()
        if not line:
            continue
        try:
            item = json.loads(line)
        except json.JSONDecodeError as exc:
            raise ValueError(f"JSONL line {line_no}: {exc}") from None
        if not isinstance(item, dict):
            raise ValueError(f"JSONL line {line_no}: expected JSON object")
        if "do" not in item or "payload" not in item:
            raise ValueError(f"JSONL line {line_no}: expected DO frame object with 'do' and 'payload' fields")
        mode = item.get("mode", "single")
        if mode not in DO_MODES:
            raise ValueError(f"JSONL line {line_no}: unknown mode '{mode}'")
        try:
            for field_name in ("lane", "us", "slot", "do"):
                if field_name in item and isinstance(item[field_name], bool):
                    raise ValueError(f"{field_name} must be an integer, not bool")
            lane = int(item.get("lane", 0))
            time_us = int(item.get("us", 0))
            slot = int(item.get("slot", 0))
            do_id = int(item.get("do", 0))
            payload_raw = item.get("payload", "")
            if not isinstance(payload_raw, str):
                raise ValueError("payload must be a hex string")
            payload = bytes.fromhex(payload_raw)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"JSONL line {line_no}: {exc}") from None
        if lane not in (0, 1):
            raise ValueError(f"JSONL line {line_no}: lane must be 0 or 1")
        if time_us < 0:
            raise ValueError(f"JSONL line {line_no}: negative timestamp {time_us}")
        flags = (
            (WON if item.get("won") else 0)
            | (LOST_LEAD if item.get("lost_lead") else 0)
            | (LANE if lane else 0)
            | (LOST if item.get("lost") else 0)
            | (MERGED if item.get("merged") else 0)
            | (ERRORS if item.get("errors") else 0)
            | (DO_MODES.index(mode) << 6)
        )
        if len(payload) > MAX_PAYLOAD:
            raise ValueError(f"JSONL line {line_no}: payload length {len(payload)} exceeds {MAX_PAYLOAD}")
        if not (0 <= slot <= 7 and 0 <= do_id <= 255):
            raise ValueError(f"JSONL line {line_no}: slot {slot} or do_id {do_id} out of range")
        obj = DataObject(do_id=do_id, slot=slot, flags=flags, ts=time_us & 0xFFFF, payload=payload, time=time_us)
        frames.append(obj)
        total_wire += len(obj.to_bytes())
    return DecodeResult(frames=frames, skipped=0, damaged=0, trailing_bytes=b"", total_bytes=total_wire)


def load_capture(
    source: str | bytes,
    *,
    fmt: str = "auto",
    bit_clocks: int | str = 20,
    bit_index: int | None = None,
    signal: str | None = None,
    clock: str | None = "auto",
    sample_period: int | None = None,
) -> DecodeResult:
    """Load a binary, hex, JSONL, 8N1 uo[6] UART waveform, or VCD DO-frame capture."""
    if isinstance(source, (bytes, bytearray)):
        raw = bytes(source)
    elif source == "-":
        raw = sys.stdin.buffer.read()
    else:
        with open(source, "rb") as fh:
            raw = fh.read()

    def _decode_vcd_do(vcd_text: str) -> DecodeResult:
        samples, width = parse_vcd_waveform(
            vcd_text,
            signal=signal,
            clock=clock,
            mask=0xFF,
            sample_period=sample_period,
            return_width=True,
        )
        if bit_index is not None and not 0 <= bit_index < width:
            raise ValueError(f"bit_index {bit_index} out of range for {width}-bit VCD signal")
        eff_bit_index = bit_index if bit_index is not None else (6 if width >= 7 else 0)
        return decode_do_uart_waveform(samples, bit_clocks=bit_clocks, bit_index=eff_bit_index).decoded

    if fmt == "bin":
        return decode_do_stream(raw)
    if fmt == "hex":
        return decode_do_hex(raw.decode("utf-8"))
    if fmt == "json":
        return decode_do_jsonl(raw.decode("utf-8"))
    if fmt == "uart":
        samples = _parse_int_samples(raw.decode("utf-8-sig"), mask=0xFF)
        return decode_do_uart_waveform(samples, bit_clocks=bit_clocks, bit_index=bit_index).decoded
    if fmt == "vcd":
        return _decode_vcd_do(raw.decode("utf-8-sig"))
    if fmt != "auto":
        raise ValueError(f"unknown capture format '{fmt}'")

    # Auto-detect: if raw contains SYNC and looks binary (or is empty), parse as binary first.
    if not raw or SYNC in raw:
        return decode_do_stream(raw)
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError:
        return decode_do_stream(raw)
    stripped = text.lstrip("\ufeff \t\r\n")
    if _looks_like_vcd(stripped):
        return _decode_vcd_do(text)
    if stripped.startswith("["):
        samples = _parse_int_samples(text, mask=0xFF)
        return decode_do_uart_waveform(samples, bit_clocks=bit_clocks, bit_index=bit_index).decoded
    if stripped.startswith("{"):
        try:
            obj = json.loads(stripped)
        except json.JSONDecodeError:
            obj = None
        if isinstance(obj, dict) and isinstance(obj.get("samples"), list) and "do" not in obj:
            samples = _parse_int_samples(text, mask=0xFF)
            return decode_do_uart_waveform(samples, bit_clocks=bit_clocks, bit_index=bit_index).decoded
        return decode_do_jsonl(text)
    cleaned = "\n".join(line.split("#", 1)[0].split(";", 1)[0] for line in stripped.splitlines())
    cleaned_no_0x = re.sub(r"\b0[xX](?=[0-9a-fA-F])", "", cleaned)
    if re.search(r"[0-9a-fA-F]", cleaned_no_0x) and re.fullmatch(r"[\s0-9a-fA-F:\-,_]*", cleaned_no_0x):
        return decode_do_hex(text)
    return decode_do_stream(raw)


def parse_rule_specs(specs: Iterable[str]) -> dict[int, Rule]:
    """Parse and validate one or more toolchain/rules.py specification strings into {slot: Rule}."""
    mapping: dict[int, Rule] = {}
    for spec in specs:
        slot, rule = parse_rule_spec(spec)
        if not 0 <= slot <= 7:
            raise ValueError(f"slot {slot} out of range 0..7")
        rule.words()
        mapping[slot] = rule
    return mapping


# ------------------------------------------------------------------ Analytics
def analyze_frames(
    decoded: DecodeResult | Sequence[DataObject],
    *,
    rules_map: dict[int, Rule] | None = None,
    clk_hz: int = DEFAULT_CLK_HZ,
) -> TimelineAnalysis:
    """Compute per-lane, per-slot, leadership segment, and anomaly analytics."""
    if isinstance(decoded, DecodeResult):
        frames = list(decoded.frames)
        skipped = decoded.skipped
        damaged = decoded.damaged
        trailing = decoded.trailing_bytes
        total_bytes = decoded.total_bytes
        uart_framing_errors = decoded.uart_framing_errors
        uart_bit_clocks = decoded.uart_bit_clocks
    else:
        frames = list(decoded)
        skipped = 0
        damaged = 0
        trailing = b""
        total_bytes = sum(len(f.to_bytes()) for f in frames)
        uart_framing_errors = 0
        uart_bit_clocks = None

    rules_dict = dict(rules_map or {})
    records: list[FrameRecord] = []
    prev_time: int | None = None
    anomalies: list[str] = []

    for idx, obj in enumerate(frames):
        t_us = _frame_time_us(obj)
        delta = 0 if prev_time is None else t_us - prev_time
        if prev_time is not None and delta < 0:
            anomalies.append(f"Frame #{idx}: non-monotonic timestamp ({t_us} us < {prev_time} us)")
        prev_time = t_us
        label = describe_rule(rules_dict[obj.slot], clk_hz=clk_hz) if obj.slot in rules_dict else ""
        records.append(FrameRecord(index=idx, obj=obj, delta_us=delta, wire_bytes=obj.to_bytes(), rule_label=label))

    # Per-lane and per-slot rollups
    lane_acc: dict[int, dict[str, Any]] = {}
    slot_acc: dict[int, dict[str, Any]] = {}
    for rec in records:
        obj = rec.obj
        la = lane_acc.setdefault(
            obj.lane,
            {"slots": set(), "frames": 0, "bytes": 0, "won": 0, "lost_lead": 0, "lost": 0, "merged": 0, "errors": 0},
        )
        la["slots"].add(obj.slot)
        la["frames"] += 1
        la["bytes"] += len(obj.payload)
        for flag in FLAG_NAMES:
            la[flag] += int(getattr(obj, flag))

        sa = slot_acc.setdefault(
            obj.slot,
            {
                "lane": obj.lane,
                "lanes_seen": set(),
                "do_ids": set(),
                "modes": set(),
                "frames": 0,
                "bytes": 0,
                "won": 0,
                "lost_lead": 0,
                "lost": 0,
                "merged": 0,
                "errors": 0,
            },
        )
        sa["lanes_seen"].add(obj.lane)
        sa["do_ids"].add(obj.do_id)
        sa["modes"].add(obj.mode)
        sa["frames"] += 1
        sa["bytes"] += len(obj.payload)
        for flag in FLAG_NAMES:
            sa[flag] += int(getattr(obj, flag))

    lanes = {
        k: LaneSummary(
            lane=k,
            slots=tuple(sorted(v["slots"])),
            frames=v["frames"],
            bytes=v["bytes"],
            won=v["won"],
            lost_lead=v["lost_lead"],
            lost=v["lost"],
            merged=v["merged"],
            errors=v["errors"],
        )
        for k, v in sorted(lane_acc.items())
    }
    slots = {
        k: SlotSummary(
            slot=k,
            lane=v["lane"],
            do_ids=tuple(sorted(v["do_ids"])),
            modes=tuple(sorted(v["modes"])),
            frames=v["frames"],
            bytes=v["bytes"],
            won=v["won"],
            lost_lead=v["lost_lead"],
            lost=v["lost"],
            merged=v["merged"],
            errors=v["errors"],
            rule_label=describe_rule(rules_dict[k], clk_hz=clk_hz) if k in rules_dict else "",
        )
        for k, v in sorted(slot_acc.items())
    }

    # Reconstruct contiguous leadership segments
    segments: list[LeadSegment] = []
    active: dict[str, Any] | None = None

    def close_active() -> None:
        nonlocal active
        if active is not None:
            segments.append(LeadSegment(**active))
            active = None

    for rec in records:
        obj = rec.obj
        t_us = _frame_time_us(obj)
        same_owner = (
            active is not None
            and active["lane"] == obj.lane
            and active["slot"] == obj.slot
            and active["do_id"] == obj.do_id
            and active["mode"] == obj.mode
            and not obj.won
        )
        if not same_owner:
            close_active()
            active = {
                "lane": obj.lane,
                "slot": obj.slot,
                "do_id": obj.do_id,
                "mode": obj.mode,
                "start_us": t_us,
                "end_us": t_us,
                "frame_count": 0,
                "byte_count": 0,
                "won_explicit": obj.won,
                "lost_explicit": False,
                "had_errors": False,
                "had_drops": False,
                "first_index": rec.index,
                "last_index": rec.index,
            }
        assert active is not None
        active["start_us"] = min(active["start_us"], t_us)
        active["end_us"] = max(active["end_us"], t_us)
        active["frame_count"] += 1
        active["byte_count"] += len(obj.payload)
        active["had_errors"] |= obj.errors
        active["had_drops"] |= obj.lost
        active["last_index"] = rec.index
        if obj.lost_lead:
            active["lost_explicit"] = True
            close_active()
    close_active()

    # Global metrics and anomalies
    if records:
        start_us = min(_frame_time_us(r.obj) for r in records)
        end_us = max(_frame_time_us(r.obj) for r in records)
        duration_us = max(end_us - start_us, 0)
    else:
        start_us = end_us = duration_us = 0
    total_payload = sum(len(r.obj.payload) for r in records)
    seconds = duration_us / 1_000_000.0 if duration_us > 0 else 0.0
    bps = total_payload / seconds if seconds > 0 else 0.0
    fps = len(records) / seconds if seconds > 0 else 0.0

    if uart_framing_errors:
        anomalies.append(f"{uart_framing_errors} uo[6] UART framing error(s) (low stop bit during demodulation)")
    if damaged:
        anomalies.append(f"{damaged} damaged frame(s) rejected by CRC/header checks")
    if skipped:
        anomalies.append(f"{skipped} byte(s) skipped outside valid AA 55 frames")
    if trailing:
        anomalies.append(f"{len(trailing)} incomplete trailing byte(s) left in parser buffer")
    lost_frames = sum(1 for r in records if r.obj.lost)
    err_frames = sum(1 for r in records if r.obj.errors)
    if lost_frames:
        anomalies.append(f"{lost_frames} frame(s) report buffer drops (FLAGS bit 3: lost)")
    if err_frames:
        anomalies.append(f"{err_frames} frame(s) report bad-word errors since previous frame (FLAGS bit 5: errors)")

    for k, v in sorted(slot_acc.items()):
        if len(v["lanes_seen"]) > 1:
            lane_list = ", ".join(str(x) for x in sorted(v["lanes_seen"]))
            anomalies.append(f"Slot {k} appeared on multiple lanes ({lane_list})")

    # Per-(slot, do_id) reassembled payload streams and inter-frame latency stats
    stream_acc: dict[tuple[int, int], dict[str, Any]] = {}
    for rec in records:
        obj = rec.obj
        key = (obj.slot, obj.do_id)
        t_us = _frame_time_us(obj)
        st = stream_acc.setdefault(
            key,
            {
                "lanes": set(),
                "modes": set(),
                "frame_count": 0,
                "payload": bytearray(),
                "deltas": [],
                "prev_us": None,
                "drops": 0,
                "errors": 0,
            },
        )
        st["lanes"].add(obj.lane)
        st["modes"].add(obj.mode)
        st["frame_count"] += 1
        st["payload"].extend(obj.payload)
        if st["prev_us"] is not None:
            st["deltas"].append(t_us - st["prev_us"])
        st["prev_us"] = t_us
        st["drops"] += int(obj.lost)
        st["errors"] += int(obj.errors)

    streams = tuple(
        StreamSummary(
            slot=sl,
            do_id=did,
            lanes=tuple(sorted(v["lanes"])),
            modes=tuple(sorted(v["modes"])),
            frame_count=v["frame_count"],
            total_bytes=len(v["payload"]),
            payload=bytes(v["payload"]),
            min_delta_us=min(v["deltas"]) if v["deltas"] else None,
            avg_delta_us=(sum(v["deltas"]) / len(v["deltas"])) if v["deltas"] else None,
            max_delta_us=max(v["deltas"]) if v["deltas"] else None,
            drops=v["drops"],
            errors=v["errors"],
            rule_label=describe_rule(rules_dict[sl], clk_hz=clk_hz) if sl in rules_dict else "",
        )
        for (sl, did), v in sorted(stream_acc.items())
    )

    return TimelineAnalysis(
        records=records,
        skipped=skipped,
        damaged=damaged,
        trailing_bytes=trailing,
        total_bytes=total_bytes,
        start_us=start_us,
        end_us=end_us,
        duration_us=duration_us,
        total_payload_bytes=total_payload,
        bytes_per_sec=bps,
        frames_per_sec=fps,
        lanes=lanes,
        slots=slots,
        segments=segments,
        anomalies=anomalies,
        rules_map=rules_dict,
        clk_hz=clk_hz,
        uart_framing_errors=uart_framing_errors,
        uart_bit_clocks=uart_bit_clocks,
        streams=streams,
    )


# ------------------------------------------------------------------ Protocol Learner & CRC Hunter
def _suggest_rule_from_verdict(
    mode: str,
    code: str,
    roles: tuple[str, str, str, str],
    unit_n: int,
    unit_d: int,
    do_id: int = 0x70,
    slot: int = 7,
) -> tuple[Rule | None, str | None, tuple[int, int, int, int] | None]:
    """Build a valid toolchain/rules.Rule from a credible Learner verdict when possible."""
    if unit_n <= 0 or unit_d <= 0:
        return None, None, None
    pins = tuple(ROLE_TO_RULE_PIN[r] for r in roles)
    # Trim trailing quiet pins for concise display while preserving positions of active pins.
    trimmed = list(pins)
    while len(trimmed) > 1 and trimmed[-1] == "-":
        trimmed.pop()
    clocks = Fraction(unit_d, unit_n)
    rule = Rule(
        clocks=clocks,
        pins=tuple(trimmed),
        do_id=do_id,
        mode=mode,
        code=code,
        bits=8,
        msb=(mode == "clocked"),
    )
    try:
        words = tuple(rule.words())
    except ValueError:
        return None, None, None
    spec_parts = [
        f"slot={slot}",
        f"clocks={clocks.numerator}/{clocks.denominator}" if clocks.denominator != 1 else f"clocks={clocks.numerator}",
        f"pins={','.join(trimmed)}",
        f"mode={mode}",
        f"code={code}",
        f"do=0x{do_id:02X}",
    ]
    if rule.msb:
        spec_parts.append("msb")
    return rule, " ".join(spec_parts), (words[0], words[1], words[2], words[3])


def analyze_waveform(
    samples: Sequence[int],
    *,
    rest: int | None = None,
    pin_mask: int = 0,
    stop_cycle: int | None = None,
    clk_hz: int = DEFAULT_CLK_HZ,
    do_id: int = 0x70,
    slot: int = 7,
) -> LearnVerdict:
    """Run model/emu_model.Learner on a 4-pin ui[3:0] sample stream and decode its verdict."""
    if not 0 <= pin_mask <= 0xF:
        raise ValueError(f"pin_mask {pin_mask} out of 4-bit range 0..15")
    if stop_cycle is not None and stop_cycle < 0:
        raise ValueError(f"stop_cycle {stop_cycle} must be >= 0")
    learner = Learner()
    init_level = (samples[0] & 0xF) if (rest is None and samples) else ((rest or 0) & 0xF)
    sync_pipe = [init_level, init_level, init_level]
    arm_cmd = 1 | ((pin_mask & 0xF) << 4)
    transitions: list[LearnerTransition] = []
    edge_counts = [0, 0, 0, 0]
    prev_state = learner.state
    cycles_taken = 0

    for cycle, raw_level in enumerate(samples):
        lvl = raw_level & 0xF
        s_now = sync_pipe[1] & 0xF
        s_edges = (sync_pipe[1] ^ sync_pipe[2]) & 0xF
        for pin in range(4):
            if s_edges >> pin & 1:
                edge_counts[pin] += 1
        cmd = arm_cmd if cycle == 0 else (2 if stop_cycle is not None and cycle == stop_cycle else None)
        learner.step(s_now, s_edges, cmd)
        if learner.state != prev_state:
            transitions.append(
                LearnerTransition(
                    cycle=cycle,
                    from_state=LEARNER_STATE_NAMES[prev_state],
                    to_state=LEARNER_STATE_NAMES[learner.state],
                )
            )
            prev_state = learner.state
        sync_pipe = [lvl, sync_pipe[0], sync_pipe[1]]
        cycles_taken = cycle + 1
        if learner.done:
            break

    reg_learn = learner.read(LEARN)
    reg_roles = learner.read(REG_ROLES)
    reg_pairs = learner.read(PAIRS)
    reg_n = learner.read(UNIT_N)
    reg_d = learner.read(UNIT_D)

    mode_code = reg_learn & 3
    line_code = reg_learn >> 2 & 3
    busiest = reg_learn >> 4 & 3
    partner = reg_learn >> 6 & 3
    credible = bool(reg_learn >> 8 & 1)
    done = bool(reg_learn >> 15 & 1)

    roles = tuple(ROLE_NAMES[reg_roles >> (2 * i) & 3] for i in range(4))
    diff_pairs = tuple(PAIR_LABELS[i] for i in range(6) if reg_pairs >> i & 1)
    same_pairs = tuple(PAIR_LABELS[i] for i in range(6) if reg_pairs >> (8 + i) & 1)

    symbol_clocks = (reg_d / reg_n) if (credible and reg_n > 0) else None
    symbol_rate_hz = (clk_hz * reg_n / reg_d) if (credible and reg_n > 0 and reg_d > 0) else None

    suggested_rule = None
    suggested_spec = None
    suggested_words = None
    if credible:
        suggested_rule, suggested_spec, suggested_words = _suggest_rule_from_verdict(
            MODE_NAMES[mode_code],
            CODE_NAMES[line_code],
            roles,  # type: ignore[arg-type]
            reg_n,
            reg_d,
            do_id=do_id,
            slot=slot,
        )

    return LearnVerdict(
        done=done,
        credible=credible,
        mode=MODE_NAMES[mode_code],
        code=CODE_NAMES[line_code],
        busiest_pin=busiest,
        partner_pin=partner,
        roles=(roles[0], roles[1], roles[2], roles[3]),
        diff_pairs=diff_pairs,
        same_pairs=same_pairs,
        unit_n=reg_n,
        unit_d=reg_d,
        symbol_clocks=symbol_clocks,
        symbol_rate_hz=symbol_rate_hz,
        edge_counts=(edge_counts[0], edge_counts[1], edge_counts[2], edge_counts[3]),
        cycles_taken=cycles_taken,
        transitions=tuple(transitions),
        raw_registers={
            "learn": reg_learn,
            "roles": reg_roles,
            "pairs": reg_pairs,
            "unit_n": reg_n,
            "unit_d": reg_d,
        },
        suggested_rule=suggested_rule,
        suggested_rule_spec=suggested_spec,
        suggested_rule_words=suggested_words,
    )


def _crc_hypothesis(index: int) -> CrcHypothesis:
    p = index >> 2
    ones = bool(index >> 1 & 1)
    inv = bool(index & 1)
    key_base, label, poly, width = CRC_POLY_META[p]
    key = key_base + ("+ones" if ones else "") + ("+inv" if inv else "")
    return CrcHypothesis(
        index=index,
        key=key,
        label=label,
        poly=poly,
        width=width,
        starts_with_ones=ones,
        inverted=inv,
    )


def analyze_crc_frames(bit_frames: Sequence[Sequence[int]]) -> CrcHuntResult:
    """Run model/emu_model.CrcHunter over decoded bit frames (list of 0/1 bits each)."""
    hunter = CrcHunter()
    # HUNT bits: 0=START, 1=END, 2=ARM, 3=T1, 4=ON
    h_start, h_end, h_arm, h_on = 1 << 0, 1 << 1, 1 << 2, 1 << 4
    for frame_idx, bits in enumerate(bit_frames):
        cmd = (h_arm | h_start | h_on) if frame_idx == 0 else (h_start | h_on)
        hunter.step([None, None], cmd)
        for bit in bits:
            hunter.step([int(bit) & 1, None], None)
        hunter.step([None, None], h_end | h_on)

    reg_hunt = hunter.read(HUNT)
    alive_mask = hunter.read(REG_CRCS)
    frames_judged = reg_hunt >> 8 & 0xF
    has_any = bool(reg_hunt >> 4 & 1)
    unique = bool(reg_hunt >> 5 & 1)
    best_idx = reg_hunt & 0xF
    surviving = tuple(_crc_hypothesis(i) for i in range(16) if alive_mask >> i & 1)
    best = _crc_hypothesis(best_idx) if has_any else None
    return CrcHuntResult(
        frames_judged=frames_judged,
        alive_mask=alive_mask,
        unique=unique,
        best=best,
        surviving=surviving,
    )


def parse_crc_frame_tokens(
    tokens: Sequence[str],
    *,
    hex_mode: bool = False,
    lsb_first: bool = False,
) -> list[list[int]]:
    """Parse CLI/REPL frame tokens into bit lists for model/emu_model.CrcHunter."""
    bit_frames: list[list[int]] = []
    for token in tokens:
        cleaned = token.replace("_", "").replace(" ", "")
        if not cleaned:
            raise ValueError(f"empty frame token {token!r}")
        if hex_mode:
            cleaned = re.sub(r"^0[xX]", "", cleaned)
            if len(cleaned) % 2 or re.search(r"[^0-9a-fA-F]", cleaned):
                raise ValueError(f"invalid hex frame {token!r}")
            raw = bytes.fromhex(cleaned)
            bits: list[int] = []
            for byte_val in raw:
                if lsb_first:
                    bits.extend((byte_val >> b) & 1 for b in range(8))
                else:
                    bits.extend((byte_val >> b) & 1 for b in range(7, -1, -1))
            bit_frames.append(bits)
        else:
            if any(ch not in "01" for ch in cleaned):
                raise ValueError(f"invalid bitstring {token!r} (expected only 0 and 1)")
            bit_frames.append([int(ch) for ch in cleaned])
    return bit_frames


def _parse_int_samples(text: str, *, mask: int = 0xF) -> list[int]:
    """Parse integer logic samples from JSON array/object, CSV, or whitespace-delimited text."""
    stripped = text.lstrip("\ufeff").strip()
    if not stripped:
        return []
    if stripped.startswith("[") or stripped.startswith("{"):
        data = json.loads(stripped)
        if isinstance(data, dict) and isinstance(data.get("samples"), list):
            data = data["samples"]
        if not isinstance(data, list):
            raise ValueError("JSON waveform must be a list of integers or an object with a 'samples' list")
        return [int(v) & mask for v in data]
    samples: list[int] = []
    for raw_line in stripped.splitlines():
        line = raw_line.split("#", 1)[0]
        for token in re.split(r"[\s,;]+", line):
            if not token:
                continue
            samples.append(int(token, 0) & mask)
    return samples


_VCD_HEADER_RE = re.compile(r"^\s*\$(?:date|version|timescale|scope|var|enddefinitions|comment)\b")


def _looks_like_vcd(text: str) -> bool:
    """Return True if text begins with a standard IEEE 1364 VCD header directive."""
    return bool(_VCD_HEADER_RE.match(text.lstrip("\ufeff")))


def _parse_vcd_scalar(ch: str) -> int:
    return 1 if ch == "1" else 0


def _parse_vcd_vector(bits: str) -> int:
    val = 0
    for ch in bits:
        val = (val << 1) | (1 if ch == "1" else 0)
    return val


_VCD_RANGE_RE = re.compile(r"\[(\d+):(\d+)\]$")
_VCD_BIT_SELECT_RE = re.compile(r"^(.+)\[(\d+)\]$")
_VCD_SLICE_SELECT_RE = re.compile(r"^(.+)\[(\d+):(\d+)\]$")


def _resolve_vcd_var(
    vcd_vars: Sequence[tuple[str, str, str, str, str, int, int, int]],
    name: str,
) -> tuple[str, str, str, str, str, int, int, int] | None:
    """Match a VCD variable by exact full/raw name, stripped name, or dotted suffix."""
    # Each entry: (full_raw, raw_ref, full_name, short_name, id_code, width, msb_idx, lsb_idx)
    for col in (0, 1, 2, 3):
        for item in vcd_vars:
            if item[col] == name:
                return item
    suffix = "." + name
    for col in (0, 2):
        for item in vcd_vars:
            if item[col].endswith(suffix):
                return item
    return None


def _resolve_vcd_selector(
    vcd_vars: Sequence[tuple[str, str, str, str, str, int, int, int]],
    name: str,
) -> tuple[str, int, int, int] | None:
    """Resolve a VCD signal name or vector bit/slice selector into (id_code, width, shift, mask).

    Checks exact declared variables first (preserving separate 1-bit declarations such as
    `uo_out[6]`), then falls back to slicing a matching vector bus (e.g. `uo_out[6]` or
    `ui_in[3:0]` on an 8-bit `uo_out [7:0]` / `ui_in [7:0]` declaration).
    """
    exact = _resolve_vcd_var(vcd_vars, name)
    if exact is not None:
        w = max(exact[5], 1)
        return exact[4], w, 0, (1 << w) - 1

    m_bit = _VCD_BIT_SELECT_RE.match(name)
    if m_bit:
        base_name, bit_idx = m_bit.group(1), int(m_bit.group(2))
        base = _resolve_vcd_var(vcd_vars, base_name)
        if base is not None:
            msb_i, lsb_i = base[6], base[7]
            lo_b, hi_b = min(msb_i, lsb_i), max(msb_i, lsb_i)
            if not lo_b <= bit_idx <= hi_b:
                raise ValueError(
                    f"VCD bit select {name!r} out of range for {base[2]} [{msb_i}:{lsb_i}]"
                )
            shift = (bit_idx - lsb_i) if msb_i >= lsb_i else (lsb_i - bit_idx)
            return base[4], 1, shift, 1

    m_sl = _VCD_SLICE_SELECT_RE.match(name)
    if m_sl:
        base_name, s_hi, s_lo = m_sl.group(1), int(m_sl.group(2)), int(m_sl.group(3))
        base = _resolve_vcd_var(vcd_vars, base_name)
        if base is not None:
            msb_i, lsb_i = base[6], base[7]
            if msb_i < lsb_i or s_hi < s_lo or s_lo < lsb_i or s_hi > msb_i:
                raise ValueError(
                    f"VCD slice {name!r} out of range for {base[2]} [{msb_i}:{lsb_i}]"
                )
            sl_w = s_hi - s_lo + 1
            return base[4], sl_w, s_lo - lsb_i, (1 << sl_w) - 1

    return None


def parse_vcd_waveform(
    text: str,
    *,
    signal: str | None = None,
    clock: str | None = "auto",
    mask: int = 0xF,
    sample_period: int | None = None,
    return_width: bool = False,
) -> list[int] | tuple[list[int], int]:
    """Parse an IEEE 1364 VCD waveform dump into integer samples.

    When `clock` resolves to a 1-bit clock signal (auto-detecting `clk`/`clock` when
    `clock="auto"`), samples `signal` on every rising edge (0 -> 1) of the clock.
    When `sample_period` is given for a clockless VCD, resamples the held value of
    `signal` uniformly every `sample_period` VCD ticks. Otherwise, records `signal`
    at each value-change timestamp.
    """
    if sample_period is not None and sample_period < 1:
        raise ValueError("sample_period must be >= 1")
    cleaned = text.lstrip("\ufeff")
    tokens = cleaned.split()
    n_tok = len(tokens)
    idx = 0
    scope: list[str] = []
    # (full_raw, raw_ref, full_name, short_name, id_code, width, msb_idx, lsb_idx)
    vcd_vars: list[tuple[str, str, str, str, str, int, int, int]] = []
    header_done = False

    while idx < n_tok:
        tok = tokens[idx]
        idx += 1
        if tok == "$scope":
            # $scope <type> <name> $end
            if idx + 1 < n_tok:
                scope.append(tokens[idx + 1])
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1
        elif tok == "$upscope":
            if scope:
                scope.pop()
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1
        elif tok == "$var":
            # $var <type> <size> <id> <ref> [range] $end
            fields: list[str] = []
            while idx < n_tok and tokens[idx] != "$end":
                fields.append(tokens[idx])
                idx += 1
            idx += 1
            if len(fields) >= 4:
                try:
                    width = int(fields[1])
                except ValueError:
                    width = 1
                id_code = fields[2]
                raw_ref = fields[3]
                if len(fields) >= 5 and fields[4].startswith("["):
                    raw_ref = f"{raw_ref}{''.join(fields[4:])}"
                # Strip bus range [hi:lo] for short_name, while keeping single-bit selects like uo_out[6] distinct
                m_rng = _VCD_RANGE_RE.search(raw_ref)
                if m_rng:
                    msb_idx, lsb_idx = int(m_rng.group(1)), int(m_rng.group(2))
                    short_name = raw_ref[: m_rng.start()]
                else:
                    msb_idx, lsb_idx = max(width - 1, 0), 0
                    short_name = raw_ref
                full_raw = ".".join((*scope, raw_ref)) if scope else raw_ref
                full_name = ".".join((*scope, short_name)) if scope else short_name
                vcd_vars.append((full_raw, raw_ref, full_name, short_name, id_code, width, msb_idx, lsb_idx))
        elif tok == "$enddefinitions":
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1
            header_done = True
            break
        elif tok.startswith("$"):
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1

    if not header_done or not vcd_vars:
        raise ValueError("invalid VCD input: missing $enddefinitions or $var declarations")

    # Resolve clock signal (supports both 1-bit scalars and vector bit-selects like ctrl[0])
    clk_id: str | None = None
    clk_shift = 0
    clk_var_id_for_infer: str | None = None
    if clock == "auto":
        for candidate in ("clk", "clock"):
            clk_found = _resolve_vcd_var(vcd_vars, candidate)
            if clk_found is not None:
                clk_id = clk_found[4]
                clk_var_id_for_infer = clk_found[4]
                break
    elif clock:
        clk_sel = _resolve_vcd_selector(vcd_vars, clock)
        if clk_sel is None:
            avail = ", ".join(v[2] for v in vcd_vars[:12])
            raise ValueError(f"VCD clock signal {clock!r} not found (available: {avail})")
        clk_id, clk_w, clk_shift, _ = clk_sel
        if clk_w != 1:
            raise ValueError(
                f"VCD clock signal {clock!r} must be 1 bit wide (got {clk_w} bits; select a bit like '{clock}[0]')"
            )
        if not (_VCD_BIT_SELECT_RE.match(clock) and _resolve_vcd_var(vcd_vars, clock) is None):
            clk_var_id_for_infer = clk_id

    # Resolve target data signal(s): either a single bus/scalar/slice or comma-separated 1-bit pins
    pin_specs: list[tuple[str, int] | None] | None = None
    sig_id: str | None = None
    sig_width = 1
    sig_shift = 0
    sig_sel_mask = 0xFFFFFFFF
    if signal and "," in signal:
        pin_names = [part.strip() for part in signal.split(",")]
        if not 1 <= len(pin_names) <= 8 or all(p == "-" for p in pin_names):
            raise ValueError(f"invalid multi-pin VCD signal spec {signal!r} (1..8 comma-separated names or '-')")
        pin_specs = []
        for pname in pin_names:
            if pname == "-":
                pin_specs.append(None)
                continue
            sel = _resolve_vcd_selector(vcd_vars, pname)
            if sel is None:
                avail = ", ".join(item[2] for item in vcd_vars[:12])
                raise ValueError(f"VCD signal {pname!r} not found (available: {avail})")
            sel_id, sel_w, sel_shift, _ = sel
            if sel_w != 1 and _VCD_SLICE_SELECT_RE.match(pname):
                raise ValueError(f"multi-pin VCD spec requires 1-bit pin selectors, got {pname!r}")
            pin_specs.append((sel_id, sel_shift))
        sig_width = len(pin_specs)
    elif signal:
        sel = _resolve_vcd_selector(vcd_vars, signal)
        if sel is None:
            avail = ", ".join(v[2] for v in vcd_vars[:12])
            raise ValueError(f"VCD signal {signal!r} not found (available: {avail})")
        sig_id, sig_width, sig_shift, sig_sel_mask = sel
    else:
        sig_var = None
        defaults = ("ui_in", "ui", "pins") if mask == 0xF else ("uo_out", "uo", "uo6", "tx")
        for cand in defaults:
            sig_var = _resolve_vcd_var(vcd_vars, cand)
            if sig_var is not None:
                break
        if sig_var is not None:
            sig_id = sig_var[4]
            sig_width = sig_var[5]
            sig_sel_mask = (1 << max(sig_width, 1)) - 1
        elif mask == 0xF:
            # Check for individual ui0..ui3 scalar pins
            ui_pins = [_resolve_vcd_var(vcd_vars, f"ui{i}") for i in range(4)]
            if any(v is not None for v in ui_pins):
                pin_specs = [(v[4], 0) if v is not None else None for v in ui_pins]
                sig_width = 4
            else:
                non_clk = [v for v in vcd_vars if clk_var_id_for_infer is None or v[4] != clk_var_id_for_infer]
                unique_ids = list(dict.fromkeys(v[4] for v in non_clk))
                if len(unique_ids) == 1:
                    chosen = non_clk[0]
                    sig_id = chosen[4]
                    sig_width = chosen[5]
                    sig_sel_mask = (1 << max(sig_width, 1)) - 1
                else:
                    avail = ", ".join(v[2] for v in vcd_vars[:12])
                    raise ValueError(f"could not infer VCD signal; pass signal=<name> (available: {avail})")
        else:
            non_clk = [v for v in vcd_vars if clk_var_id_for_infer is None or v[4] != clk_var_id_for_infer]
            unique_ids = list(dict.fromkeys(v[4] for v in non_clk))
            if len(unique_ids) == 1:
                chosen = non_clk[0]
                sig_id = chosen[4]
                sig_width = chosen[5]
                sig_sel_mask = (1 << max(sig_width, 1)) - 1
            else:
                avail = ", ".join(v[2] for v in vcd_vars[:12])
                raise ValueError(f"could not infer VCD signal; pass signal=<name> (available: {avail})")

    pin_bit_map: dict[str, list[tuple[int, int]]] = {}
    if pin_specs is not None:
        for dest_pos, spec in enumerate(pin_specs):
            if spec is not None:
                pid, src_shift = spec
                pin_bit_map.setdefault(pid, []).append((dest_pos, src_shift))

    cur_sig = 0
    cur_clk = 0
    prev_clk = 0
    sig_changed = False
    in_dump = False
    has_timestamp = False
    cur_time = 0
    next_sample_time: int | None = None
    samples: list[int] = []

    def update_sig(var_id: str, val: int) -> None:
        nonlocal cur_sig, sig_changed
        if pin_specs is not None:
            mappings = pin_bit_map.get(var_id)
            if mappings:
                for dest_pos, src_shift in mappings:
                    bit = (val >> src_shift) & 1
                    if bit:
                        cur_sig |= 1 << dest_pos
                    else:
                        cur_sig &= ~(1 << dest_pos)
                sig_changed = True
        elif var_id == sig_id:
            cur_sig = (val >> sig_shift) & sig_sel_mask
            sig_changed = True

    def emit_uniform_until(end_time: int) -> None:
        nonlocal next_sample_time
        if sample_period is None or clk_id is not None:
            return
        if next_sample_time is None:
            next_sample_time = cur_time
        val = cur_sig & mask
        while next_sample_time < end_time:
            samples.append(val)
            next_sample_time += sample_period

    def flush_time(new_time: int | None = None) -> None:
        nonlocal prev_clk, sig_changed
        if not has_timestamp:
            return
        if clk_id is not None:
            if prev_clk == 0 and cur_clk == 1:
                samples.append(cur_sig & mask)
            prev_clk = cur_clk
        elif sample_period is not None:
            if new_time is not None:
                emit_uniform_until(new_time)
            elif sig_changed:
                emit_uniform_until(cur_time + 1)
        elif sig_changed:
            samples.append(cur_sig & mask)
        sig_changed = False

    while idx < n_tok:
        tok = tokens[idx]
        idx += 1
        if tok in ("$dumpvars", "$dumpon", "$dumpoff", "$dumpall"):
            in_dump = True
            continue
        if tok == "$end":
            if in_dump:
                prev_clk = cur_clk
                sig_changed = False
                in_dump = False
                if not has_timestamp and sample_period is not None and clk_id is None:
                    has_timestamp = True
                    cur_time = 0
            continue
        if tok.startswith("$"):
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1
            continue
        if tok.startswith("#"):
            try:
                ts_val = int(tok[1:])
            except ValueError:
                ts_val = cur_time
            if has_timestamp:
                flush_time(ts_val)
            else:
                prev_clk = cur_clk
                sig_changed = False
            cur_time = ts_val
            has_timestamp = True
            continue
        if tok[0] in "bB":
            if idx >= n_tok:
                break
            var_id = tokens[idx]
            idx += 1
            val = _parse_vcd_vector(tok[1:])
            update_sig(var_id, val)
            if clk_id is not None and var_id == clk_id:
                cur_clk = (val >> clk_shift) & 1
        elif tok[0] in "rRsS":
            if idx < n_tok:
                idx += 1
        elif tok[0] in "01xXzZ" and len(tok) >= 2:
            var_id = tok[1:]
            val = _parse_vcd_scalar(tok[0])
            update_sig(var_id, val)
            if clk_id is not None and var_id == clk_id:
                cur_clk = (val >> clk_shift) & 1

    if has_timestamp:
        flush_time(None)
    elif clk_id is None and sig_changed:
        samples.append(cur_sig & mask)

    if return_width:
        return samples, sig_width
    return samples


def load_vcd_waveform(
    path: str,
    *,
    signal: str | None = None,
    clock: str | None = "auto",
    mask: int = 0xF,
    sample_period: int | None = None,
) -> list[int]:
    """Load integer logic samples from a VCD file ('-' for stdin)."""
    if path == "-":
        text = sys.stdin.read()
    else:
        with open(path, "r", encoding="utf-8-sig") as fh:
            text = fh.read()
    res = parse_vcd_waveform(text, signal=signal, clock=clock, mask=mask, sample_period=sample_period)
    assert isinstance(res, list)
    return res


def load_waveform_samples(
    path: str,
    *,
    mask: int = 0xF,
    signal: str | None = None,
    clock: str | None = "auto",
    sample_period: int | None = None,
) -> list[int]:
    """Load logic samples from VCD, JSON array/object, CSV, or whitespace-separated integers ('-' for stdin)."""
    if path == "-":
        text = sys.stdin.read()
    else:
        with open(path, "r", encoding="utf-8-sig") as fh:
            text = fh.read()
    if _looks_like_vcd(text):
        res = parse_vcd_waveform(text, signal=signal, clock=clock, mask=mask, sample_period=sample_period)
        assert isinstance(res, list)
        return res
    return _parse_int_samples(text, mask=mask)


def inspect_vcd_header(text: str) -> VcdHeaderInfo:
    """Inspect an IEEE 1364 VCD dump and return its timescale, declared signals, and time span."""
    cleaned = text.lstrip("\ufeff")
    tokens = cleaned.split()
    n_tok = len(tokens)
    idx = 0
    scope: list[str] = []
    timescale = ""
    signals: list[VcdSignalInfo] = []
    header_done = False

    while idx < n_tok:
        tok = tokens[idx]
        idx += 1
        if tok == "$timescale":
            parts: list[str] = []
            while idx < n_tok and tokens[idx] != "$end":
                parts.append(tokens[idx])
                idx += 1
            idx += 1
            timescale = " ".join(parts)
        elif tok == "$scope":
            if idx + 1 < n_tok:
                scope.append(tokens[idx + 1])
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1
        elif tok == "$upscope":
            if scope:
                scope.pop()
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1
        elif tok == "$var":
            fields: list[str] = []
            while idx < n_tok and tokens[idx] != "$end":
                fields.append(tokens[idx])
                idx += 1
            idx += 1
            if len(fields) >= 4:
                var_type = fields[0]
                try:
                    width = int(fields[1])
                except ValueError:
                    width = 1
                id_code = fields[2]
                raw_ref = fields[3]
                if len(fields) >= 5 and fields[4].startswith("["):
                    raw_ref = f"{raw_ref}{''.join(fields[4:])}"
                m_rng = _VCD_RANGE_RE.search(raw_ref)
                if m_rng:
                    msb_idx, lsb_idx = int(m_rng.group(1)), int(m_rng.group(2))
                    short_name = raw_ref[: m_rng.start()]
                else:
                    msb_idx, lsb_idx = max(width - 1, 0), 0
                    short_name = raw_ref
                full_name = ".".join((*scope, short_name)) if scope else short_name
                signals.append(
                    VcdSignalInfo(
                        var_type=var_type,
                        width=width,
                        id_code=id_code,
                        full_name=full_name,
                        short_name=short_name,
                        raw_ref=raw_ref,
                        msb=msb_idx,
                        lsb=lsb_idx,
                    )
                )
        elif tok == "$enddefinitions":
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1
            header_done = True
            break
        elif tok.startswith("$"):
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1

    if not header_done or not signals:
        raise ValueError("invalid VCD input: missing $enddefinitions or $var declarations")

    start_t: int | None = None
    end_t: int | None = None
    ts_count = 0
    while idx < n_tok:
        tok = tokens[idx]
        idx += 1
        if tok in ("$dumpvars", "$dumpon", "$dumpoff", "$dumpall", "$end"):
            continue
        if tok.startswith("$"):
            while idx < n_tok and tokens[idx] != "$end":
                idx += 1
            idx += 1
            continue
        if tok.startswith("#"):
            try:
                t_val = int(tok[1:])
            except ValueError:
                continue
            if start_t is None:
                start_t = t_val
            end_t = t_val
            ts_count += 1
        elif tok[0] in "bBrRsS" and idx < n_tok:
            idx += 1

    return VcdHeaderInfo(
        timescale=timescale or "unknown",
        signals=tuple(signals),
        start_time=start_t,
        end_time=end_t,
        timestamp_count=ts_count,
    )


def write_vcd_waveform(
    ui_samples: Sequence[int],
    *,
    uo_samples: Sequence[int] | None = None,
    timescale: str = "1ns",
    half_period: int = 10,
    scope: str = "proto_emu",
) -> str:
    """Serialize per-cycle ui[7:0] (and optional uo[7:0]) traces to standard IEEE 1364 VCD text."""
    if half_period < 1:
        raise ValueError("half_period must be >= 1")
    n = len(ui_samples)
    if uo_samples is not None and len(uo_samples) != n:
        raise ValueError(f"uo_samples length ({len(uo_samples)}) must match ui_samples length ({n})")

    lines = [
        "$version protocol_visualizer $end",
        f"$timescale {timescale} $end",
        f"$scope module {scope} $end",
        "$var wire 1 ! clk $end",
        '$var wire 8 " ui_in [7:0] $end',
    ]
    if uo_samples is not None:
        lines.append("$var wire 8 # uo_out [7:0] $end")
        lines.append("$var wire 1 $ uo6 $end")
    lines.extend(["$upscope $end", "$enddefinitions $end", "#0", "$dumpvars", "0!"])

    init_ui = (int(ui_samples[0]) & 0xFF) if n else 0
    lines.append(f'b{init_ui:08b} "')
    init_uo = (int(uo_samples[0]) & 0xFF) if (uo_samples is not None and n) else 0
    if uo_samples is not None:
        lines.append(f"b{init_uo:08b} #")
        lines.append(f"{(init_uo >> 6) & 1}$")
    lines.append("$end")

    prev_ui = init_ui
    prev_uo = init_uo
    t = half_period
    for i in range(n):
        ui_v = int(ui_samples[i]) & 0xFF
        lines.append(f"#{t}")
        lines.append("1!")
        if ui_v != prev_ui:
            lines.append(f'b{ui_v:08b} "')
            prev_ui = ui_v
        if uo_samples is not None:
            uo_v = int(uo_samples[i]) & 0xFF
            if uo_v != prev_uo:
                lines.append(f"b{uo_v:08b} #")
                if ((uo_v ^ prev_uo) >> 6) & 1:
                    lines.append(f"{(uo_v >> 6) & 1}$")
                prev_uo = uo_v
        t += half_period
        lines.append(f"#{t}")
        lines.append("0!")
        t += half_period
    return "\n".join(lines) + "\n"


@dataclass(frozen=True)
class SimulationResult:
    """Result of running assembled examples/race.s (and optional examples/bridge.s) on Emu."""

    analysis: TimelineAnalysis
    uart_result: UartDecodeResult
    ui_samples: list[int]
    uo_samples: list[int]
    verdict: LearnVerdict
    rules_map: dict[int, Rule]
    baud_clocks: int
    bridge_to: int | None = None
    auto_learn: bool = False
    cycles_simulated: int = 0
    bridge_verdict: LearnVerdict | None = None
    learned_slot7: DecodedRuleEntry | None = None


def simulate_race_capture(
    rules_map: dict[int, Rule],
    ui_samples: Sequence[int],
    *,
    baud_clocks: int = 20,
    auto_learn: bool = False,
    auto_do_id: int = 0x70,
    bridge_to: int | None = None,
    tail_cycles: int | None = None,
    clk_hz: int = DEFAULT_CLK_HZ,
) -> SimulationResult:
    """Assemble examples/race.s (+ optional examples/bridge.s) and run bit-accurate Emu simulation."""
    if not 1 <= baud_clocks <= 256:
        raise ValueError(f"baud_clocks {baud_clocks} out of range 1..256")
    if not 0 <= auto_do_id <= 255:
        raise ValueError(f"auto_do_id {auto_do_id} out of range 0..255")
    eff_tail = max(4000, baud_clocks * 260) if tail_cycles is None else tail_cycles
    if eff_tail < 0:
        raise ValueError("tail_cycles must be >= 0")
    if auto_learn and bridge_to is not None:
        raise ValueError("auto_learn=True cannot be combined with bridge_to (RACE_AUTO is inactive during RACE_BRIDGE)")
    if bridge_to is not None and not 0 <= bridge_to <= 7:
        raise ValueError(f"bridge_to slot {bridge_to} out of range 0..7")
    if bridge_to is not None and bridge_to not in rules_map:
        raise ValueError(f"bridge_to slot {bridge_to} is not defined in rules_map")
    if not rules_map and not auto_learn:
        raise ValueError("provide at least one rule slot or enable auto_learn=True")

    race_path = os.path.join(REPO_ROOT, "examples", "race.s")
    with open(race_path, "r", encoding="utf-8") as fh:
        race_src = fh.read()
    race_defines: dict[str, int] = {"AUTO": Race.AUTO if auto_learn else 0}
    if bridge_to is not None:
        race_defines["BRIDGE"] = 1
    p_race = asm.assemble(race_src, defines=race_defines)

    emu = Emu()
    emu.load(0, p_race.words[0])
    if bridge_to is not None:
        bridge_path = os.path.join(REPO_ROOT, "examples", "bridge.s")
        with open(bridge_path, "r", encoding="utf-8") as fh:
            bridge_src = fh.read()
        p_bridge = asm.assemble(bridge_src, defines={"TO": bridge_to})
        emu.load(1, p_bridge.words[1])
    else:
        emu.load(1, p_race.words[1])

    for slot_idx, rule_obj in rules_map.items():
        if not 0 <= slot_idx <= 7:
            raise ValueError(f"slot {slot_idx} out of range 0..7")
        emu.rules.slots[slot_idx] = rule_obj.words()
    if auto_learn and 7 not in rules_map:
        # Preserve rule_d=0 (slot empty) while pre-seeding slot 7's DO_ID for hardware RACE_AUTO
        emu.rules.slots[7] = [0, (auto_do_id & 0xFF) << 8, 0, 0]
    emu.race.baud = baud_clocks - 1
    emu.start(0)
    emu.start(1)

    rest_ui = (int(ui_samples[-1]) & 0xF) if ui_samples else 0
    full_ui = [int(s) & 0xF for s in ui_samples] + [rest_ui] * eff_tail
    uo_samples: list[int] = []
    for ui_val in full_ui:
        emu.step(ui_in=ui_val)
        uo_samples.append(emu.uo_out)

    uart_res = decode_do_uart_waveform(uo_samples, bit_clocks=baud_clocks, bit_index=6)
    analysis = analyze_frames(uart_res.decoded, rules_map=rules_map, clk_hz=clk_hz)
    verdict = analyze_waveform(full_ui, clk_hz=clk_hz, do_id=auto_do_id if auto_learn else 0x70)
    learned_slot7: DecodedRuleEntry | None = None
    if auto_learn and emu.rules.valid(7):
        learned_slot7 = decode_rule_words(emu.rules.slots[7], clk_hz=clk_hz)
    bridge_verdict: LearnVerdict | None = None
    if bridge_to is not None:
        bridge_ui = [u & 0xF for u in uo_samples]
        bridge_verdict = analyze_waveform(bridge_ui, clk_hz=clk_hz, slot=bridge_to, do_id=rules_map[bridge_to].do_id)
    return SimulationResult(
        analysis=analysis,
        uart_result=uart_res,
        ui_samples=full_ui,
        uo_samples=uo_samples,
        verdict=verdict,
        rules_map=dict(rules_map),
        baud_clocks=baud_clocks,
        bridge_to=bridge_to,
        auto_learn=auto_learn,
        cycles_simulated=len(full_ui),
        bridge_verdict=bridge_verdict,
        learned_slot7=learned_slot7,
    )


# ------------------------------------------------------------------ Demo synthesizers
def _render_edges_to_samples(lines: Sequence[Sequence[float]], total_cycles: int) -> list[int]:
    """Convert [(init_level, t1, t2, ...), ...] into per-cycle 4-bit ui[3:0] samples."""
    level = 0
    events: list[tuple[int, int]] = []
    for pin, line in enumerate(lines[:4]):
        init = int(line[0]) & 1
        level |= init << pin
        for t in line[1:]:
            cyc = int(round(t))
            if 0 <= cyc < total_cycles:
                events.append((cyc, pin))
    events.sort(key=lambda item: item[0])
    out = [0] * total_cycles
    ev_i = 0
    n_ev = len(events)
    cur = level
    for cyc in range(total_cycles):
        while ev_i < n_ev and events[ev_i][0] == cyc:
            cur ^= 1 << events[ev_i][1]
            ev_i += 1
        out[cyc] = cur
    return out


def synthesize_demo_waveform(kind: str, *, unit: int = 16, seed: int = 7) -> tuple[list[int], int]:
    """Generate deterministic 4-pin ui[3:0] waveforms for interactive learning demos."""
    if int(unit) < 1:
        raise ValueError(f"unit {unit} must be >= 1")
    rng = random.Random(seed)
    u = max(int(unit), 6)
    kind_low = kind.lower()

    if kind_low == "silent":
        return [0xF] * 512, 0xF

    def line_builder(init: int = 1) -> tuple[list[float], Callable[[float, int], None]]:
        buf: list[float] = [float(init)]
        state = [init]

        def set_lvl(t: float, lvl: int) -> None:
            lvl &= 1
            if lvl != state[0]:
                buf.append(t)
                state[0] = lvl

        return buf, set_lvl

    if kind_low in ("uart", "rs485", "redundant"):
        a_buf, set_a = line_builder(1)
        t = 12.0 * u
        msg = b"JaneStreet-Protocol-ASIC-UART-Demo-0123456789!?"
        for idx in range(60):
            b = msg[idx % len(msg)] ^ (rng.getrandbits(8) if idx % 3 == 0 else 0)
            for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
                set_a(t, bit)
                t += u
            if idx % 5 == 4:
                t += 4 * u
        if kind_low == "uart":
            samples = _render_edges_to_samples([a_buf], int(t) + 20 * u)
            return samples, 0b0001
        inv = 1 if kind_low == "rs485" else 0
        b_buf = [float(int(a_buf[0]) ^ inv)] + list(a_buf[1:])
        samples = _render_edges_to_samples([a_buf, b_buf], int(t) + 20 * u)
        return samples, (0b0001 | ((1 ^ inv) << 1))

    if kind_low == "spi":
        sck_buf, set_sck = line_builder(0)
        mosi_buf, set_mosi = line_builder(1)
        cs_buf, set_cs = line_builder(1)
        t = 12.0 * u
        for frame_i in range(12):
            set_cs(t, 0)
            for _ in range(3):
                b = rng.getrandbits(8)
                for bit_i in range(7, -1, -1):
                    set_mosi(t, (b >> bit_i) & 1)
                    t += u
                    set_sck(t, 1)
                    t += u
                    set_sck(t, 0)
            t += u
            set_cs(t, 1)
            t += 6 * u
        # ui0=data (MOSI), ui1=clock (SCK), ui2=frame (CS#)
        samples = _render_edges_to_samples([mosi_buf, sck_buf, cs_buf], int(t) + 16 * u)
        return samples, 0b0101

    if kind_low == "manchester":
        m_buf, set_m = line_builder(0)
        t = 20.0 * u
        for _ in range(10):
            # Preamble (12 alternating bits) + SFD 0xD5 (LSB-first) + 6 payload bytes
            bits = [1, 0] * 6 + [1, 0, 1, 0, 1, 0, 1, 1]
            for _ in range(6):
                b = rng.getrandbits(8)
                bits.extend((b >> i) & 1 for i in range(8))
            for bit in bits:
                set_m(t, bit ^ 1)
                t += u
                set_m(t, bit)
                t += u
            set_m(t, 1)
            t += 5 * u
            set_m(t, 0)
            t += 30 * u
        samples = _render_edges_to_samples([m_buf], int(t) + 20 * u)
        return samples, 0

    if kind_low == "usb":
        dm_buf, set_dm = line_builder(1)
        dp_buf, set_dp = line_builder(0)
        t = 20.0 * u
        for _ in range(18):
            raw_bits = [0, 0, 0, 0, 0, 0, 0, 1]  # USB SYNC
            for _ in range(3):
                b = rng.getrandbits(8)
                raw_bits.extend((b >> i) & 1 for i in range(8))
            # Apply USB bit stuffing (insert 0 after six 1s)
            stuffed: list[int] = []
            ones = 0
            for bit in raw_bits:
                stuffed.append(bit)
                ones = ones + 1 if bit else 0
                if ones == 6:
                    stuffed.append(0)
                    ones = 0
            lvl = 1
            for bit in stuffed:
                lvl ^= 1 - bit
                set_dm(t, lvl)
                set_dp(t, lvl ^ 1)
                t += u
            # EOP (SE0 for 2 bits, then J)
            set_dm(t, 0)
            set_dp(t, 0)
            t += 2 * u
            set_dm(t, 1)
            set_dp(t, 0)
            t += 18 * u
        samples = _render_edges_to_samples([dm_buf, dp_buf], int(t) + 20 * u)
        return samples, 0b0001

    raise ValueError(f"unknown demo signal kind '{kind}' (choose: uart, spi, manchester, rs485, redundant, usb, silent)")


def synthesize_demo_capture() -> tuple[bytes, dict[int, Rule]]:
    """Build a realistic multi-protocol DO-frame race binary stream + rule dictionary."""
    rule_specs = [
        "slot=0 rate=115200 pins=data mode=single code=levels do=0x10",
        "slot=1 rate=2000000 pins=data,clock,frame mode=clocked code=levels msb do=0x21",
        "slot=2 rate=1000000 pins=data mode=single code=manchester sync=0xD5 crc=crc16+ones+inv do=0x32",
    ]
    rules_map = parse_rule_specs(rule_specs)

    mode_single = 0 << 6
    mode_clocked = 1 << 6
    frames = [
        # Lane 0, slot 0 (UART) wins and streams ASCII telemetry
        DataObject(0x10, 0, mode_single | WON, 1000, b"HELLO "),
        DataObject(0x10, 0, mode_single | MERGED, 1420, b"UART-01!"),
        DataObject(0x10, 0, mode_single | ERRORS, 1890, b"OK:42"),
        # Lane 1, slot 1 (SPI clocked) overtakes lane 0
        DataObject(0x10, 0, mode_single | LOST_LEAD, 2350, b"BYE"),
        DataObject(0x21, 1, mode_clocked | LANE | WON, 2410, b"\xDE\xAD\xBE\xEF\x01\x02"),
        DataObject(0x21, 1, mode_clocked | LANE | MERGED, 2760, b"\xCA\xFE\xBA\xBE\x03\x04\x05\x06"),
        DataObject(0x21, 1, mode_clocked | LANE | LOST, 3120, b"\x11\x22\x33\x44\x55\x66\x77\x88"),
        DataObject(0x21, 1, mode_clocked | LANE | LOST_LEAD, 3600, b"\x99\xAA"),
        # Lane 0, slot 2 (Manchester + CRC-16) takes over
        DataObject(0x32, 2, mode_single | WON, 4050, b"MANCH#1"),
        DataObject(0x32, 2, mode_single, 4580, b"MANCH#2"),
    ]
    # Include a couple of stray idle bytes and one intentionally CRC-corrupted frame
    # to demonstrate parser resynchronization.
    corrupted = bytearray(DataObject(0x10, 0, mode_single, 2000, b"BAD").to_bytes())
    corrupted[-1] ^= 0xFF
    chunks = [b"\xFF\x00"]
    for idx, frame in enumerate(frames):
        chunks.append(frame.to_bytes())
        if idx == 2:
            chunks.append(bytes(corrupted))
    return b"".join(chunks), rules_map


# ------------------------------------------------------------------ ASCII Renderers
def render_ascii_timeline(
    analysis: TimelineAnalysis,
    *,
    width: int = 96,
    show_payload: bool = True,
    show_slots: bool = True,
    max_frames: int | None = None,
) -> str:
    """Render a complete ASCII protocol race timeline, slot breakdown, and frame table."""
    width = max(width, 60)
    sep = "=" * width
    sub = "-" * width
    lines: list[str] = [sep, "PROTOCOL DO-FRAME TIMELINE ANALYZER".center(width), sep]

    lines.append(
        f"Frames: {len(analysis.records)}  |  Payload: {analysis.total_payload_bytes} B  |  "
        f"Wire: {analysis.total_bytes} B  |  Span: {analysis.start_us}..{analysis.end_us} us "
        f"({analysis.duration_us} us)"
    )
    lines.append(
        f"Rate: {analysis.frames_per_sec:.1f} frames/s, {analysis.bytes_per_sec:.1f} B/s  |  "
        f"Parser: {analysis.skipped} skipped B, {analysis.damaged} damaged, "
        f"{len(analysis.trailing_bytes)} trailing B"
    )

    if analysis.anomalies:
        lines.append("")
        lines.append("Diagnostics:")
        for note in analysis.anomalies:
            lines.append(f"  [!] {note}")

    if not analysis.records:
        lines.append("")
        lines.append("(no valid DO frames decoded)")
        lines.append(sep)
        return "\n".join(lines)

    # Race swimlane chart (Lane 0 / Lane 1)
    lines.append("")
    lines.append("Race Swimlane Timeline  (legend: W=won  L=lost_lead  !=errors  ~=lost  +=merged  0..7=slot)")
    bar_w = max(width - 14, 30)
    span = max(analysis.duration_us, 1)

    marker_priority = {".": 0, "+": 2, "W": 3, "L": 4, "~": 5, "!": 6}
    for lane in (0, 1):
        row = ["."] * bar_w
        prio = [0] * bar_w
        # Paint leadership segments first (priority 1)
        for seg in analysis.segments:
            if seg.lane != lane:
                continue
            x0 = int((seg.start_us - analysis.start_us) * (bar_w - 1) / span)
            x1 = int((seg.end_us - analysis.start_us) * (bar_w - 1) / span)
            ch = str(seg.slot)
            for pos in range(max(0, x0), min(bar_w - 1, x1) + 1):
                if prio[pos] <= 1:
                    row[pos] = ch
                    prio[pos] = 1
        # Overlay notable frame markers without letting lower-priority flags clobber higher ones
        for rec in analysis.records:
            if rec.obj.lane != lane:
                continue
            pos = int((_frame_time_us(rec.obj) - analysis.start_us) * (bar_w - 1) / span)
            if rec.obj.errors:
                mark = "!"
            elif rec.obj.lost:
                mark = "~"
            elif rec.obj.lost_lead:
                mark = "L"
            elif rec.obj.won:
                mark = "W"
            elif rec.obj.merged:
                mark = "+"
            else:
                continue
            p = marker_priority[mark]
            if p >= prio[pos]:
                row[pos] = mark
                prio[pos] = p
        lines.append(f"  Lane {lane} |{''.join(row)}|")

    t_start = f"{analysis.start_us}us"
    if analysis.duration_us == 0:
        lines.append(f"          {t_start}")
    else:
        t_mid = f"{analysis.start_us + analysis.duration_us // 2}us"
        t_end = f"{analysis.end_us}us"
        mid_pad = max((bar_w - len(t_start) - len(t_mid) - len(t_end)) // 2, 1)
        right_pad = max(bar_w - len(t_start) - len(t_mid) - len(t_end) - mid_pad, 1)
        lines.append(f"          {t_start}{' ' * mid_pad}{t_mid}{' ' * right_pad}{t_end}")

    # Leadership segments summary
    if analysis.segments:
        lines.append("")
        lines.append("Leadership Segments:")
        for seg in analysis.segments:
            tags = []
            if seg.won_explicit:
                tags.append("WON")
            if seg.lost_explicit:
                tags.append("LOST_LEAD")
            if seg.had_drops:
                tags.append("DROPS")
            if seg.had_errors:
                tags.append("ERRORS")
            tag_s = f" [{', '.join(tags)}]" if tags else ""
            lines.append(
                f"  Lane {seg.lane} Slot {seg.slot} (DO 0x{seg.do_id:02X}, {seg.mode:<12}): "
                f"{seg.start_us:>8}..{seg.end_us:<8} us ({seg.duration_us:>6} us)  "
                f"{seg.frame_count:>3} frames, {seg.byte_count:>4} B{tag_s}"
            )

    # Per-slot table
    if show_slots and analysis.slots:
        lines.append("")
        lines.append("Per-Slot Summary:")
        lines.append("  Slot Lane  DO_IDs     Modes           Frames  Bytes  W  L  D  M  E  Rule")
        lines.append("  " + "-" * (width - 2))
        for s in analysis.slots.values():
            do_s = ",".join(f"0x{d:02X}" for d in s.do_ids)
            mode_s = ",".join(s.modes)
            lines.append(
                f"  {s.slot:>4} {s.lane:>4}  {do_s:<9}  {mode_s:<14}  "
                f"{s.frames:>6}  {s.bytes:>5}  {s.won:>1}  {s.lost_lead:>1}  "
                f"{s.lost:>1}  {s.merged:>1}  {s.errors:>1}  {s.rule_label}"
            )

    # Frame event table
    if show_payload:
        lines.append("")
        lines.append("Decoded DO Frames:")
        lines.append("   #     Time(us)  +Delta  DO_ID  S L Mode         Len  Payload (hex)                  ASCII            Flags")
        lines.append("  " + sub[2:])
        shown = analysis.records[:max_frames] if max_frames is not None else analysis.records
        for rec in shown:
            obj = rec.obj
            hex_p = obj.payload.hex(" ")
            if len(hex_p) > 30:
                hex_p = hex_p[:27] + "..."
            asc_p = rec.payload_ascii
            if len(asc_p) > 16:
                asc_p = asc_p[:13] + "..."
            flg = ",".join(rec.flag_names)
            lines.append(
                f"  {rec.index:>3}  {_frame_time_us(obj):>10}  {rec.delta_us:>6}  0x{obj.do_id:02X}   "
                f"{obj.slot} {obj.lane} {obj.mode:<12} {len(obj.payload):>3}  "
                f"{hex_p:<30} {asc_p:<16} {flg}"
            )
        if max_frames is not None and len(analysis.records) > max_frames:
            lines.append(f"  ... ({len(analysis.records) - max_frames} more frame(s) omitted)")

    lines.append(sep)
    return "\n".join(lines)


def render_ascii_streams(analysis: TimelineAnalysis, *, width: int = 96) -> str:
    """Render reassembled per-(slot, DO_ID) payload streams and inter-frame latency stats."""
    width = max(width, 60)
    sep = "=" * width
    lines = [sep, "REASSEMBLED DO PAYLOAD STREAMS".center(width), sep]
    if not analysis.streams:
        lines.append("(no decoded DO streams)")
        lines.append(sep)
        return "\n".join(lines)
    for st in analysis.streams:
        lat = (
            f"delta min/avg/max={st.min_delta_us}/{st.avg_delta_us:.1f}/{st.max_delta_us} us"
            if st.min_delta_us is not None and st.avg_delta_us is not None and st.max_delta_us is not None
            else "single frame"
        )
        lane_s = ",".join(str(x) for x in st.lanes)
        mode_s = ",".join(st.modes)
        lines.append(
            f"  Slot {st.slot}  DO 0x{st.do_id:02X}  lane={lane_s}  mode={mode_s}  "
            f"frames={st.frame_count}  bytes={st.total_bytes}  ({lat})"
        )
        if st.rule_label:
            lines.append(f"    Rule  : {st.rule_label}")
        hex_str = st.payload.hex(" ") if st.payload else "(empty)"
        lines.append(f"    Hex   : {hex_str}")
        lines.append(f"    ASCII : {st.payload_ascii!r}")
        if st.drops or st.errors:
            lines.append(f"    Flags : drops={st.drops}  errors={st.errors}")
    lines.append(sep)
    return "\n".join(lines)


def render_ascii_vcd_info(info: VcdHeaderInfo, *, source: str = "") -> str:
    """Render a formatted ASCII inventory of signals and timing inside an IEEE 1364 VCD file."""
    hdr = f"VCD SIGNAL INVENTORY ({source})" if source else "VCD SIGNAL INVENTORY"
    span_txt = (
        f"{info.start_time}..{info.end_time} ({info.timestamp_count} timestamps)"
        if info.start_time is not None and info.end_time is not None
        else f"none ({info.timestamp_count} timestamps)"
    )
    lines = [
        "=" * 78,
        hdr,
        "=" * 78,
        f"  Timescale : {info.timescale}    Time span: {span_txt}    Signals: {len(info.signals)}",
        "  ID    Type   Width  Range       Full Signal Name",
        "  " + "-" * 74,
    ]
    for sig in info.signals:
        rng = f"[{sig.msb}:{sig.lsb}]" if sig.width > 1 else f"[{sig.lsb}]"
        lines.append(f"  {sig.id_code:<4}  {sig.var_type:<5}  {sig.width:>5}  {rng:<10}  {sig.full_name}")
    lines.append("=" * 78)
    return "\n".join(lines)


def render_ascii_frame_detail(record: FrameRecord) -> str:
    """Render a byte-level TLV wire dissection for a single DO frame."""
    obj = record.obj
    raw = record.wire_bytes
    crc_calc = crc8(raw[2:-1])
    if len(obj.payload) == 0:
        val_range = "[--]  "
    elif len(obj.payload) == 1:
        val_range = "[8]   "
    else:
        val_range = f"[8..{7 + len(obj.payload)}]"
    lines = [
        f"DO Frame #{record.index}  ({len(raw)} wire bytes, {len(obj.payload)} payload bytes)",
        f"  Wire : {raw.hex(' ').upper()}",
        f"  [0..1] SYNC   : {raw[0]:02X} {raw[1]:02X}",
        f"  [2]    DO_ID  : 0x{obj.do_id:02X} ({obj.do_id})",
        f"  [3]    SLOT   : {obj.slot}" + (f"  ({record.rule_label})" if record.rule_label else ""),
        f"  [4]    FLAGS  : 0x{obj.flags:02X} (0b{obj.flags:08b})",
        f"                  bits[7:6] mode      = {obj.flags >> 6} ({obj.mode})",
        f"                  bit[5]    errors    = {int(obj.errors)}",
        f"                  bit[4]    merged    = {int(obj.merged)}",
        f"                  bit[3]    lost      = {int(obj.lost)}",
        f"                  bit[2]    lane      = {obj.lane}",
        f"                  bit[1]    lost_lead = {int(obj.lost_lead)}",
        f"                  bit[0]    won       = {int(obj.won)}",
        f"  [5..6] TS     : 0x{obj.ts:04X} ({obj.ts} us raw, {_frame_time_us(obj)} us unwrapped, +{record.delta_us} us)",
        f"  [7]    LEN    : {len(obj.payload)}",
        f"  {val_range:<6} VALUE  : {obj.payload.hex(' ') if obj.payload else '(empty)'}",
        f"                  ASCII: {record.payload_ascii!r}",
        f"  [{len(raw) - 1}]    CRC-8  : 0x{raw[-1]:02X} (SMBUS poly 0x07 check=0x{crc_calc:02X}, {'OK' if crc_calc == raw[-1] else 'MISMATCH'})",
    ]
    return "\n".join(lines)


def _tlv_field_label(byte_index: int, total_bytes: int) -> str:
    """Return the TLV field tag for wire byte `byte_index` of a DO frame."""
    if byte_index == 0:
        return "SYNC0"
    if byte_index == 1:
        return "SYNC1"
    if byte_index == 2:
        return "DO_ID"
    if byte_index == 3:
        return "SLOT"
    if byte_index == 4:
        return "FLAGS"
    if byte_index == 5:
        return "TS_LO"
    if byte_index == 6:
        return "TS_HI"
    if byte_index == 7:
        return "LEN"
    if byte_index == total_bytes - 1:
        return "CRC8"
    return f"V{byte_index - 8}"


def render_ascii_do_waveform(record: FrameRecord, *, bytes_per_row: int = 6) -> str:
    """Render an annotated 8N1 uo[6] bit-level wire waveform for a single DO TLV frame."""
    raw = record.wire_bytes
    per_row = max(int(bytes_per_row), 1)
    lines = [
        f"DO Frame #{record.index} uo[6] 8N1 UART Wire Waveform ({len(raw)} bytes = {len(raw) * 10} bit times, LSB-first)",
        "  Legend: S=start(0)  0..7=data bits LSB->MSB  P=stop(1)  /=rise  \\=fall  -=high  _=low",
    ]
    total = len(raw)
    for row_start in range(0, total, per_row):
        chunk = raw[row_start : row_start + per_row]
        hdr_parts: list[str] = []
        wave_parts: list[str] = []
        bit_parts: list[str] = []
        prev = 1  # idle high
        for offset, byte_val in enumerate(chunk):
            idx = row_start + offset
            tag = f"{_tlv_field_label(idx, total)}:{byte_val:02X}"
            hdr_parts.append(f"{tag:<10}")
            bits = [0] + [(byte_val >> b) & 1 for b in range(8)] + [1]
            chars: list[str] = []
            for bit in bits:
                if bit != prev:
                    chars.append("/" if bit else "\\")
                else:
                    chars.append("-" if bit else "_")
                prev = bit
            wave_parts.append("".join(chars))
            bit_parts.append("S01234567P")
        lines.append(f"  [{row_start:>2}..{row_start + len(chunk) - 1:<2}] " + " ".join(hdr_parts))
        lines.append("    uo6  |" + "|".join(wave_parts) + "|")
        lines.append("    bits  " + " ".join(bit_parts))
    return "\n".join(lines)


def _first_edge_cycle(samples: Sequence[int], *, min_cycle: int = 0) -> int:
    """Return the first cycle >= min_cycle where ui[3:0] changes level, or min_cycle if constant."""
    start = max(int(min_cycle), 0)
    if len(samples) < start + 2:
        return 0
    first = samples[start] & 0xF
    for idx in range(start + 1, len(samples)):
        if (samples[idx] & 0xF) != first:
            return idx
    return start if start < len(samples) else 0


def render_ascii_waveform(
    samples: Sequence[int],
    *,
    verdict: LearnVerdict | None = None,
    width: int = 72,
    start_cycle: int = 0,
    step: int = 1,
    pin_labels: Sequence[str] | None = None,
    bus_name: str = "ui[3:0]",
) -> str:
    """Render a 4-pin digital logic analyzer trace in plain ASCII."""
    width = max(width, 16)
    step = max(int(step), 1)
    start = max(int(start_cycle), 0)
    if not samples or start >= len(samples):
        return "(empty waveform window)"

    window = [samples[i] & 0xF for i in range(start, min(len(samples), start + width * step), step)]
    end_cyc = start + (len(window) - 1) * step
    lines = [f"Waveform {bus_name}  cycles {start}..{end_cyc}  (step={step} clk/col, {len(window)} cols)"]

    for pin in range(4):
        if pin_labels and pin < len(pin_labels):
            lbl = pin_labels[pin]
        elif verdict is not None:
            role_tag = ROLE_SHORT[verdict.roles[pin]]
            lbl = f"ui{pin} [{role_tag}]"
        else:
            lbl = f"ui{pin}"
        trace_chars: list[str] = []
        prev: int | None = None
        for val in window:
            bit = (val >> pin) & 1
            if prev is None:
                trace_chars.append("-" if bit else "_")
            elif bit != prev:
                trace_chars.append("/" if bit else "\\")
            else:
                trace_chars.append("-" if bit else "_")
            prev = bit
        lines.append(f"  {lbl:<10} |{''.join(trace_chars)}|")

    ruler = [" "] * len(window)
    for col in range(0, len(window), 16):
        mark = str(start + col * step)
        for i, ch in enumerate(mark):
            if col + i < len(ruler):
                ruler[col + i] = ch
    lines.append(f"  {'cycle':<10}  {''.join(ruler)}")
    return "\n".join(lines)


def render_ascii_verdict(verdict: LearnVerdict, *, clk_hz: int = DEFAULT_CLK_HZ, pin_prefix: str = "ui") -> str:
    """Render a formatted ASCII report of a hardware Learner verdict."""
    status = "CREDIBLE" if verdict.credible else ("NOT CREDIBLE" if verdict.done else "INCOMPLETE")
    pf = pin_prefix
    diff_labels = [lbl.replace("ui", pf) for lbl in verdict.diff_pairs]
    same_labels = [lbl.replace("ui", pf) for lbl in verdict.same_pairs]
    lines = [
        "=" * 78,
        f"PROTOCOL LEARNER VERDICT  [{status}]  ({verdict.cycles_taken} clocks @ {clk_hz / 1e6:.1f} MHz)",
        "=" * 78,
        f"  Mode       : {verdict.mode}    Line code: {verdict.code}",
        f"  Busiest pin: {pf}{verdict.busiest_pin}    Partner pin: {pf}{verdict.partner_pin}",
    ]
    if verdict.symbol_clocks is not None and verdict.symbol_rate_hz is not None:
        lines.append(
            f"  Symbol time: {verdict.unit_d}/{verdict.unit_n} = {verdict.symbol_clocks:.3f} clocks  "
            f"({verdict.symbol_rate_hz:,.1f} sym/s)"
        )
    else:
        lines.append(f"  Symbol time: n/a (raw unit_d={verdict.unit_d}, unit_n={verdict.unit_n})")

    lines.append("  Pin roles  : " + ", ".join(f"{pf}{i}={verdict.roles[i]}({verdict.edge_counts[i]} edges)" for i in range(4)))
    lines.append(f"  Diff pairs : {', '.join(diff_labels) if diff_labels else 'none'}")
    lines.append(f"  Same pairs : {', '.join(same_labels) if same_labels else 'none'}")
    if verdict.transitions:
        path = " -> ".join(f"{t.to_state}@{t.cycle}" for t in verdict.transitions)
        lines.append(f"  FSM trace  : IDLE -> {path}")
    if verdict.suggested_rule_spec and verdict.suggested_rule_words:
        words_hex = " ".join(f"{w:04X}" for w in verdict.suggested_rule_words)
        lines.append(f"  Rule spec  : {verdict.suggested_rule_spec}")
        lines.append(f"  Rule words : {words_hex}")
    lines.append("=" * 78)
    return "\n".join(lines)


def render_ascii_rule_words(entry: DecodedRuleEntry, *, slot: int | None = None, clk_hz: int = DEFAULT_CLK_HZ) -> str:
    """Render a formatted ASCII breakdown of a 64-bit rule dictionary entry."""
    hdr = f"RULE DICTIONARY SLOT {slot}" if slot is not None else "RULE DICTIONARY ENTRY"
    status = "VALID" if entry.valid else "EMPTY (rule_d=0)"
    words_hex = " ".join(f"0x{w:04X}" for w in entry.words)
    lines = [
        "=" * 78,
        f"{hdr}  [{status}]  words: {words_hex}",
        "=" * 78,
    ]
    if not entry.valid:
        lines.append("  Slot is empty (rule_d == 0; skipped during race).")
        lines.append("=" * 78)
        return "\n".join(lines)
    rate_txt = (
        f"{entry.rule_d}/{entry.rule_n} = {entry.symbol_clocks:.3f} clocks "
        f"({entry.symbol_rate_hz:,.1f} sym/s @ {clk_hz / 1e6:.1f} MHz)"
        if (entry.symbol_clocks is not None and entry.symbol_rate_hz is not None)
        else f"rule_d={entry.rule_d}, rule_n={entry.rule_n}"
    )
    flags = [name for name, val in (("msb", entry.msb), ("clkinv", entry.clkinv), ("datainv", entry.datainv)) if val]
    lines.extend(
        [
            f"  DO_ID      : 0x{entry.do_id:02X} ({entry.do_id})    Mode: {entry.mode}    Code: {entry.code}    Bits: {entry.bits}",
            f"  Symbol time: {rate_txt}",
            "  Pin roles  : " + ", ".join(f"ui{i}={entry.roles[i]}" for i in range(4)),
            f"  Sync / CRC : sync=0x{entry.sync:02X}    crc={entry.crc_key or 'none'}    flags={','.join(flags) if flags else 'none'}",
            "  RX regs    : "
            + f"r_cfg=0x{entry.hw_regs['r_cfg']:04X} r_poly=0x{entry.hw_regs['r_poly']:04X} "
            + f"r_init=0x{entry.hw_regs['r_init']:04X} r_left=0x{entry.hw_regs['r_left']:04X} "
            + f"r_len={entry.hw_regs['r_len']} r_shift={entry.hw_regs['r_shift']} r_n={entry.hw_regs['r_n']}",
            "  TX regs    : "
            + f"t_cfg=0x{entry.hw_regs['t_cfg']:04X} t_shift={entry.hw_regs['t_shift']} t_crc={entry.hw_regs['t_crc']}",
            "=" * 78,
        ]
    )
    return "\n".join(lines)


def render_ascii_crc(result: CrcHuntResult) -> str:
    """Render a formatted ASCII table of surviving CRC hunter hypotheses."""
    status = "UNIQUE" if result.unique else ("MATCHES" if result.best else "NONE")
    lines = [
        "=" * 78,
        f"CRC HUNTER RESULT  [{status}]  (frames={result.frames_judged}, alive=0x{result.alive_mask:04X})",
        "=" * 78,
    ]
    if result.best is not None:
        lines.append(f"  Best match : {result.best.key}  ({result.best.label})")
    if not result.surviving:
        lines.append("  Surviving  : (none)")
    else:
        lines.append("  Idx  Rule Key         CRC                     Poly    Init   Sent")
        lines.append("  " + "-" * 72)
        for h in result.surviving:
            init_s = "ones" if h.starts_with_ones else "zeros"
            inv_s = "inverted" if h.inverted else "as-is"
            lines.append(f"  {h.index:>3}  {h.key:<15}  {h.label:<22}  0x{h.poly:<4X}  {init_s:<5}  {inv_s}")
    lines.append("=" * 78)
    return "\n".join(lines)


# ------------------------------------------------------------------ Self-Contained HTML Renderer
def _safe_json_for_script(obj: Any) -> str:
    """Serialize JSON safe for inline <script> embedding (no raw </script> breakout)."""
    return (
        json.dumps(obj, separators=(",", ":"))
        .replace("<", "\\u003c")
        .replace(">", "\\u003e")
        .replace("&", "\\u0026")
        .replace("\u2028", "\\u2028")
        .replace("\u2029", "\\u2029")
    )


def _downsample_waveform_for_html(samples: Sequence[int], max_points: int) -> tuple[list[int], int]:
    """Subsample long waveforms while preserving bounded SVG/JSON size."""
    n = len(samples)
    if n <= max_points or max_points <= 0:
        return [s & 0xF for s in samples], 1
    step = max((n + max_points - 1) // max_points, 1)
    return [samples[i] & 0xF for i in range(0, n, step)], step


def _extract_waveform_edges(samples: Sequence[int], max_edges: int = 8000) -> list[list[int]] | None:
    """Encode a 4-pin waveform as exact [cycle, ui_nibble] change points, or None if too dense."""
    if not samples:
        return []
    first = samples[0] & 0xF
    edges: list[list[int]] = [[0, first]]
    prev = first
    for cyc, raw_val in enumerate(samples[1:], 1):
        val = raw_val & 0xF
        if val != prev:
            if len(edges) >= max_edges:
                return None
            edges.append([cyc, val])
            prev = val
    return edges


def render_html_report(
    analysis: TimelineAnalysis | None = None,
    *,
    waveform: Sequence[int] | None = None,
    verdict: LearnVerdict | None = None,
    bridge_waveform: Sequence[int] | None = None,
    bridge_verdict: LearnVerdict | None = None,
    crc_result: CrcHuntResult | None = None,
    rules: dict[int, Rule] | None = None,
    extra_rule_entries: dict[int, DecodedRuleEntry] | None = None,
    title: str = "Protocol Learning & DO-Frame Analyzer",
    clk_hz: int = DEFAULT_CLK_HZ,
    max_wave_samples: int = 1600,
) -> str:
    """Render a completely self-contained offline HTML5 report with SVG + interactive JS."""
    safe_title = html_lib.escape(title)
    wave_seq = waveform or []
    wave_points, wave_step = _downsample_waveform_for_html(wave_seq, max_wave_samples)
    wave_edges = _extract_waveform_edges(wave_seq)

    bwave_seq = [int(v) & 0xF for v in bridge_waveform] if bridge_waveform is not None else []
    bwave_points, bwave_step = _downsample_waveform_for_html(bwave_seq, max_wave_samples)
    bwave_edges = _extract_waveform_edges(bwave_seq)

    effective_rules = dict(rules) if rules is not None else dict(analysis.rules_map if analysis is not None else {})
    extra_entries = dict(extra_rule_entries or {})
    suggested_slot: int | None = None
    if verdict is not None and verdict.suggested_rule is not None:
        s_slot = 7
        if verdict.suggested_rule_spec:
            m_slot = re.search(r"\bslot=(\d+)\b", verdict.suggested_rule_spec)
            if m_slot:
                s_slot = int(m_slot.group(1))
        if s_slot not in effective_rules and s_slot not in extra_entries:
            effective_rules[s_slot] = verdict.suggested_rule
            suggested_slot = s_slot
    rules_payload: list[dict[str, Any]] = []
    all_slots = sorted(set(effective_rules.keys()) | set(extra_entries.keys()))
    for slot_idx in all_slots:
        if slot_idx in extra_entries:
            entry = extra_entries[slot_idx]
            item = entry.to_dict()
            item["slot"] = slot_idx
            item["hw_learned"] = True
            rules_payload.append(item)
        else:
            rule_obj = effective_rules[slot_idx]
            entry = decode_rule_words(rule_obj.words(), clk_hz=clk_hz)
            item = entry.to_dict()
            item["slot"] = slot_idx
            item["rule_label"] = describe_rule(rule_obj, clk_hz=clk_hz)
            if suggested_slot is not None and slot_idx == suggested_slot:
                item["suggested"] = True
            rules_payload.append(item)

    payload_data = {
        "clk_hz": clk_hz,
        "analysis": analysis.to_dict() if analysis is not None else None,
        "verdict": verdict.to_dict() if verdict is not None else None,
        "bridge_verdict": bridge_verdict.to_dict() if bridge_verdict is not None else None,
        "crc": crc_result.to_dict() if crc_result is not None else None,
        "rules": rules_payload,
        "waveform": {
            "samples": wave_points,
            "step": wave_step,
            "original_len": len(waveform) if waveform is not None else 0,
            "edges": wave_edges,
        },
        "bridge_waveform": {
            "samples": bwave_points,
            "step": bwave_step,
            "original_len": len(bwave_seq),
            "edges": bwave_edges,
        }
        if bridge_waveform is not None or bridge_verdict is not None
        else None,
    }
    embedded_json = _safe_json_for_script(payload_data)

    # Server-rendered static fallback KPI summary so even non-JS viewers see key metrics immediately
    kpi_cards: list[str] = []
    if analysis is not None:
        kpi_cards.extend(
            [
                f'<div class="kpi"><div class="kpi-label">DO Frames</div><div class="kpi-val">{len(analysis.records)}</div></div>',
                f'<div class="kpi"><div class="kpi-label">Payload Bytes</div><div class="kpi-val">{analysis.total_payload_bytes}</div></div>',
                f'<div class="kpi"><div class="kpi-label">Time Span</div><div class="kpi-val">{analysis.duration_us} &micro;s</div></div>',
                f'<div class="kpi"><div class="kpi-label">Damaged / Skipped</div><div class="kpi-val">{analysis.damaged} / {analysis.skipped} B</div></div>',
            ]
        )
    if verdict is not None:
        rate_txt = f"{verdict.symbol_rate_hz / 1e3:,.1f} ksym/s" if verdict.symbol_rate_hz else "n/a"
        kpi_cards.extend(
            [
                f'<div class="kpi"><div class="kpi-label">Learned Mode</div><div class="kpi-val">{html_lib.escape(verdict.mode)}</div></div>',
                f'<div class="kpi"><div class="kpi-label">Line Code</div><div class="kpi-val">{html_lib.escape(verdict.code)}</div></div>',
                f'<div class="kpi"><div class="kpi-label">Symbol Rate</div><div class="kpi-val">{html_lib.escape(rate_txt)}</div></div>',
                f'<div class="kpi"><div class="kpi-label">Credible</div><div class="kpi-val">{"YES" if verdict.credible else "NO"}</div></div>',
            ]
        )
    if bridge_verdict is not None:
        brate_txt = f"{bridge_verdict.symbol_rate_hz / 1e3:,.1f} ksym/s" if bridge_verdict.symbol_rate_hz else "n/a"
        kpi_cards.extend(
            [
                f'<div class="kpi"><div class="kpi-label">Bridged uo[3:0]</div><div class="kpi-val">{html_lib.escape(bridge_verdict.mode)}</div></div>',
                f'<div class="kpi"><div class="kpi-label">Bridged Rate</div><div class="kpi-val">{html_lib.escape(brate_txt)}</div></div>',
            ]
        )
    if crc_result is not None:
        best_txt = crc_result.best.key if crc_result.best is not None else "none"
        kpi_cards.extend(
            [
                f'<div class="kpi"><div class="kpi-label">CRC Frames</div><div class="kpi-val">{crc_result.frames_judged}</div></div>',
                f'<div class="kpi"><div class="kpi-label">Surviving CRCs</div><div class="kpi-val">{len(crc_result.surviving)}</div></div>',
                f'<div class="kpi"><div class="kpi-label">Best CRC</div><div class="kpi-val">{html_lib.escape(best_txt)}</div></div>',
                f'<div class="kpi"><div class="kpi-label">CRC Unique</div><div class="kpi-val">{"YES" if crc_result.unique else "NO"}</div></div>',
            ]
        )
    if not kpi_cards:
        kpi_cards.append('<div class="kpi"><div class="kpi-label">Status</div><div class="kpi-val">No data loaded</div></div>')

    anomalies_html = ""
    if analysis is not None and analysis.anomalies:
        items = "".join(f"<li>{html_lib.escape(a)}</li>" for a in analysis.anomalies)
        anomalies_html = f'<section class="card warn-card"><h2>Diagnostics</h2><ul>{items}</ul></section>'

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{safe_title}</title>
<style>
:root {{
  --bg: #0d1117;
  --panel: #161b22;
  --panel-alt: #1c232d;
  --border: #30363d;
  --fg: #e6edf3;
  --muted: #8b949e;
  --accent: #58a6ff;
  --ok: #3fb950;
  --warn: #d29922;
  --err: #f85149;
  --purple: #bc8cff;
  --cyan: #39c5cf;
  --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, "Liberation Mono", monospace;
  --sans: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
}}
* {{ box-sizing: border-box; }}
body {{
  margin: 0;
  padding: 20px;
  background: var(--bg);
  color: var(--fg);
  font-family: var(--sans);
  line-height: 1.45;
}}
.wrap {{ max-width: 1360px; margin: 0 auto; }}
header {{
  display: flex;
  flex-wrap: wrap;
  justify-content: space-between;
  align-items: baseline;
  border-bottom: 1px solid var(--border);
  padding-bottom: 12px;
  margin-bottom: 18px;
}}
header h1 {{ margin: 0; font-size: 1.45rem; letter-spacing: 0.01em; }}
header .meta {{ color: var(--muted); font-size: 0.88rem; font-family: var(--mono); }}
.kpi-grid {{
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(175px, 1fr));
  gap: 12px;
  margin-bottom: 18px;
}}
.kpi {{
  background: var(--panel);
  border: 1px solid var(--border);
  border-radius: 8px;
  padding: 12px 14px;
}}
.kpi-label {{ font-size: 0.78rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.05em; }}
.kpi-val {{ font-size: 1.35rem; font-weight: 600; font-family: var(--mono); margin-top: 4px; color: var(--accent); }}
.card {{
  background: var(--panel);
  border: 1px solid var(--border);
  border-radius: 8px;
  padding: 16px;
  margin-bottom: 18px;
}}
.warn-card {{ border-color: var(--warn); }}
.card h2 {{
  margin: 0 0 12px 0;
  font-size: 1.05rem;
  color: var(--fg);
  display: flex;
  justify-content: space-between;
  align-items: center;
}}
.controls {{
  display: flex;
  flex-wrap: wrap;
  gap: 10px;
  align-items: center;
  margin-bottom: 12px;
}}
.controls label {{ font-size: 0.82rem; color: var(--muted); display: flex; align-items: center; gap: 6px; }}
.controls select, .controls input[type="text"], .controls input[type="range"] {{
  background: var(--panel-alt);
  color: var(--fg);
  border: 1px solid var(--border);
  border-radius: 5px;
  padding: 4px 8px;
  font-family: var(--mono);
  font-size: 0.82rem;
}}
.controls button {{
  background: var(--panel-alt);
  color: var(--fg);
  border: 1px solid var(--border);
  border-radius: 5px;
  padding: 5px 10px;
  cursor: pointer;
  font-size: 0.82rem;
}}
.controls button:hover {{ border-color: var(--accent); color: var(--accent); }}
.svg-box {{
  width: 100%;
  overflow-x: auto;
  background: #0a0e14;
  border: 1px solid var(--border);
  border-radius: 6px;
  padding: 8px;
}}
svg text {{ font-family: var(--mono); user-select: none; }}
.split {{
  display: grid;
  grid-template-columns: 1.55fr 1fr;
  gap: 16px;
}}
@media (max-width: 960px) {{ .split {{ grid-template-columns: 1fr; }} }}
table {{
  width: 100%;
  border-collapse: collapse;
  font-family: var(--mono);
  font-size: 0.82rem;
}}
th, td {{
  text-align: left;
  padding: 6px 8px;
  border-bottom: 1px solid var(--border);
}}
th {{ color: var(--muted); font-weight: 600; background: var(--panel-alt); position: sticky; top: 0; }}
tr.frame-row {{ cursor: pointer; }}
tr.frame-row:hover {{ background: rgba(88, 166, 255, 0.12); }}
tr.frame-row.selected {{ background: rgba(88, 166, 255, 0.24); }}
.table-scroll {{ max-height: 360px; overflow-y: auto; border: 1px solid var(--border); border-radius: 6px; }}
.badge {{
  display: inline-block;
  padding: 1px 6px;
  border-radius: 4px;
  font-size: 0.72rem;
  font-family: var(--mono);
  margin-right: 4px;
  border: 1px solid var(--border);
}}
.b-won {{ background: rgba(63,185,80,0.2); color: var(--ok); border-color: var(--ok); }}
.b-lost_lead {{ background: rgba(210,153,34,0.2); color: var(--warn); border-color: var(--warn); }}
.b-errors {{ background: rgba(248,81,73,0.22); color: var(--err); border-color: var(--err); }}
.b-lost {{ background: rgba(188,140,255,0.2); color: var(--purple); border-color: var(--purple); }}
.b-merged {{ background: rgba(57,197,207,0.18); color: var(--cyan); border-color: var(--cyan); }}
.tlv-bytes {{
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
  margin: 10px 0;
  font-family: var(--mono);
  font-size: 0.8rem;
}}
.tlv-chip {{
  padding: 3px 6px;
  border-radius: 4px;
  border: 1px solid var(--border);
  background: var(--panel-alt);
}}
.tlv-sync {{ border-color: var(--accent); color: var(--accent); }}
.tlv-hdr {{ border-color: var(--cyan); color: var(--cyan); }}
.tlv-val {{ border-color: var(--ok); color: var(--ok); }}
.tlv-crc {{ border-color: var(--purple); color: var(--purple); }}
pre.mono-box {{
  background: #0a0e14;
  border: 1px solid var(--border);
  border-radius: 6px;
  padding: 10px;
  font-family: var(--mono);
  font-size: 0.8rem;
  overflow-x: auto;
  margin: 8px 0 0 0;
}}
.hidden {{ display: none; }}
</style>
</head>
<body>
<div class="wrap">
  <header>
    <h1>{safe_title}</h1>
    <div class="meta">uo6 Binary DO-Frame TLV &amp; ui[3:0] Protocol Learner | {clk_hz / 1e6:.1f} MHz</div>
  </header>

  <div class="kpi-grid">{"".join(kpi_cards)}</div>
  {anomalies_html}

  <section id="sec-timeline" class="card hidden">
    <h2>
      <span>Interactive DO-Frame Protocol Timeline</span>
      <span id="filter-count" style="font-size:0.82rem;color:var(--muted);font-family:var(--mono);"></span>
    </h2>
    <div class="controls">
      <label>Lane <select id="f-lane"><option value="all">All</option><option value="0">0</option><option value="1">1</option></select></label>
      <label>Slot <select id="f-slot"><option value="all">All</option></select></label>
      <label>DO <select id="f-do"><option value="all">All</option></select></label>
      <label>Mode <select id="f-mode"><option value="all">All</option><option value="single">single</option><option value="clocked">clocked</option><option value="differential">differential</option><option value="redundant">redundant</option></select></label>
      <label>Flag <select id="f-flag"><option value="all">All</option><option value="won">won</option><option value="lost_lead">lost_lead</option><option value="lost">lost</option><option value="merged">merged</option><option value="errors">errors</option></select></label>
      <label>Search <input id="f-search" type="text" placeholder="hex or ASCII"></label>
      <label>Zoom <input id="f-zoom" type="range" min="1" max="8" step="0.5" value="1"></label>
      <button id="f-reset" type="button">Reset Filters</button>
      <button id="f-export" type="button">Export JSON</button>
      <button id="f-export-csv" type="button">Export CSV</button>
    </div>
    <div class="svg-box"><svg id="timeline-svg" width="1100" height="190"></svg></div>
  </section>

  <section id="sec-frames" class="card hidden">
    <h2><span>Decoded TLV Packets &amp; Wire Inspector</span></h2>
    <div class="split">
      <div class="table-scroll">
        <table>
          <thead>
            <tr><th>#</th><th>Time (&micro;s)</th><th>+&Delta;</th><th>DO</th><th>Slot</th><th>Lane</th><th>Mode</th><th>Len</th><th>Payload (hex)</th><th>Flags</th></tr>
          </thead>
          <tbody id="frame-tbody"></tbody>
        </table>
      </div>
      <div>
        <div id="inspector-empty" style="color:var(--muted);font-size:0.88rem;">Click any frame in the timeline or table to inspect its AA 55 TLV bytes, FLAGS bitfield, and CRC-8.</div>
        <div id="inspector-body" class="hidden"></div>
      </div>
    </div>
  </section>

  <section id="sec-slots" class="card hidden">
    <h2><span>Per-Slot &amp; Leadership Breakdown</span></h2>
    <div class="table-scroll">
      <table>
        <thead>
          <tr><th>Slot</th><th>Lane</th><th>DO IDs</th><th>Modes</th><th>Frames</th><th>Bytes</th><th>Won</th><th>Lost Lead</th><th>Drops</th><th>Merged</th><th>Errors</th><th>Rule</th></tr>
        </thead>
        <tbody id="slot-tbody"></tbody>
      </table>
    </div>
    <h3 style="margin:14px 0 8px 0;font-size:0.92rem;color:var(--muted);">Leadership Segments</h3>
    <div class="table-scroll">
      <table>
        <thead>
          <tr><th>#</th><th>Lane</th><th>Slot</th><th>DO</th><th>Mode</th><th>Start (&micro;s)</th><th>End (&micro;s)</th><th>Span (&micro;s)</th><th>Frames</th><th>Bytes</th><th>Events</th></tr>
        </thead>
        <tbody id="seg-tbody"></tbody>
      </table>
    </div>
    <h3 style="margin:14px 0 8px 0;font-size:0.92rem;color:var(--muted);">Reassembled DO Payload Streams</h3>
    <div class="table-scroll">
      <table>
        <thead>
          <tr><th>Slot</th><th>DO</th><th>Frames</th><th>Bytes</th><th>&Delta;t min/avg/max (&micro;s)</th><th>Reassembled Hex</th><th>ASCII</th></tr>
        </thead>
        <tbody id="stream-tbody"></tbody>
      </table>
    </div>
  </section>

  <section id="sec-rules" class="card hidden">
    <h2><span>Rule Dictionary (64-bit Slot Words &amp; Derived Hardware Registers)</span></h2>
    <div class="table-scroll">
      <table>
        <thead>
          <tr><th>Slot</th><th>Words (d, n, line, frame)</th><th>DO</th><th>Mode / Code</th><th>Bits</th><th>Symbol Rate</th><th>Pin Roles</th><th>Sync / CRC</th><th>RX / TX Cfg</th></tr>
        </thead>
        <tbody id="rules-tbody"></tbody>
      </table>
    </div>
  </section>

  <section id="sec-waveform" class="card hidden">
    <h2><span>4-Pin Logic Waveform (ui[3:0]) &amp; Protocol Learner</span></h2>
    <div class="controls">
      <label>Window <input id="w-zoom" type="range" min="40" max="1600" step="20" value="400"></label>
      <label>Pan <input id="w-pan" type="range" min="0" max="0" step="1" value="0"></label>
      <button id="w-first-edge" type="button">First Edge</button>
      <button id="w-prev-edge" type="button">Prev Edge</button>
      <button id="w-next-edge" type="button">Next Edge</button>
      <button id="w-reset" type="button">Reset View</button>
      <span id="w-info" style="font-size:0.82rem;color:var(--muted);font-family:var(--mono);"></span>
      <span id="w-cursor" style="font-size:0.82rem;color:var(--cyan);font-family:var(--mono);"></span>
      <span id="w-measure" style="font-size:0.82rem;color:var(--purple);font-family:var(--mono);"></span>
    </div>
    <div class="svg-box"><svg id="wave-svg" width="1100" height="220"></svg></div>
    <div id="verdict-box"></div>
  </section>

  <section id="sec-bridge-waveform" class="card hidden">
    <h2><span>Bridged Output Waveform (uo[3:0]) &amp; Protocol Verification</span></h2>
    <div class="controls">
      <label>Window <input id="bw-zoom" type="range" min="40" max="1600" step="20" value="400"></label>
      <label>Pan <input id="bw-pan" type="range" min="0" max="0" step="1" value="0"></label>
      <button id="bw-first-edge" type="button">First Edge</button>
      <button id="bw-prev-edge" type="button">Prev Edge</button>
      <button id="bw-next-edge" type="button">Next Edge</button>
      <button id="bw-reset" type="button">Reset View</button>
      <span id="bw-info" style="font-size:0.82rem;color:var(--muted);font-family:var(--mono);"></span>
      <span id="bw-cursor" style="font-size:0.82rem;color:var(--cyan);font-family:var(--mono);"></span>
      <span id="bw-measure" style="font-size:0.82rem;color:var(--purple);font-family:var(--mono);"></span>
    </div>
    <div class="svg-box"><svg id="bwave-svg" width="1100" height="220"></svg></div>
    <div id="bverdict-box"></div>
  </section>

  <section id="sec-crc" class="card hidden">
    <h2><span>CRC Hunter Hypotheses</span></h2>
    <div id="crc-box"></div>
  </section>
</div>

<script id="report-data" type="application/json">{embedded_json}</script>
<script>
(function() {{
  const DATA = JSON.parse(document.getElementById("report-data").textContent);
  const SLOT_COLORS = ["#58a6ff", "#3fb950", "#d29922", "#bc8cff", "#39c5cf", "#f778ba", "#ffa657", "#79c0ff"];

  function esc(s) {{
    return String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;").replace(/"/g, "&quot;");
  }}

  function svgEl(tag, attrs, text) {{
    const el = document.createElementNS("http://www.w3.org/2000/svg", tag);
    for (const [k, v] of Object.entries(attrs || {{}})) el.setAttribute(k, String(v));
    if (text !== undefined) el.textContent = String(text);
    return el;
  }}

  // ---- DO-Frame Timeline & Inspector
  if (DATA.analysis) {{
    const A = DATA.analysis;
    document.getElementById("sec-timeline").classList.remove("hidden");
    document.getElementById("sec-frames").classList.remove("hidden");
    document.getElementById("sec-slots").classList.remove("hidden");

    const fLane = document.getElementById("f-lane");
    const fSlot = document.getElementById("f-slot");
    const fDo = document.getElementById("f-do");
    const fMode = document.getElementById("f-mode");
    const fFlag = document.getElementById("f-flag");
    const fSearch = document.getElementById("f-search");
    const fZoom = document.getElementById("f-zoom");
    const fReset = document.getElementById("f-reset");
    const fExport = document.getElementById("f-export");
    const fExportCsv = document.getElementById("f-export-csv");
    const tbody = document.getElementById("frame-tbody");
    const svg = document.getElementById("timeline-svg");
    let selectedIndex = A.frames.length ? A.frames[0].index : null;

    Object.keys(A.slots).sort((a, b) => Number(a) - Number(b)).forEach((s) => {{
      const opt = document.createElement("option");
      opt.value = s;
      opt.textContent = "Slot " + s;
      fSlot.appendChild(opt);
    }});
    if (fDo) {{
      const doSet = Array.from(new Set(A.frames.map((f) => f.do_id))).sort((a, b) => a - b);
      doSet.forEach((did) => {{
        const opt = document.createElement("option");
        opt.value = String(did);
        opt.textContent = "0x" + did.toString(16).toUpperCase().padStart(2, "0");
        fDo.appendChild(opt);
      }});
    }}

    const slotTbody = document.getElementById("slot-tbody");
    const slotValues = Object.values(A.slots);
    if (!slotValues.length) {{
      slotTbody.innerHTML = '<tr><td colspan="12" style="color:var(--muted);">No decoded frames</td></tr>';
    }} else {{
      slotValues.forEach((s) => {{
        const tr = document.createElement("tr");
        tr.className = "frame-row";
        tr.title = "Click to filter timeline to Slot " + s.slot;
        tr.innerHTML = "<td>" + s.slot + "</td><td>" + s.lane + "</td><td>" + esc(s.do_ids.join(", "))
          + "</td><td>" + esc(s.modes.join(", ")) + "</td><td>" + s.frames + "</td><td>" + s.bytes
          + "</td><td>" + s.won + "</td><td>" + s.lost_lead + "</td><td>" + s.lost + "</td><td>" + s.merged
          + "</td><td>" + s.errors + "</td><td>" + esc(s.rule_label || "-") + "</td>";
        tr.addEventListener("click", () => {{
          fSlot.value = fSlot.value === String(s.slot) ? "all" : String(s.slot);
          renderAll();
        }});
        slotTbody.appendChild(tr);
      }});
    }}

    const segTbody = document.getElementById("seg-tbody");
    if (segTbody) {{
      if (!A.segments.length) {{
        segTbody.innerHTML = '<tr><td colspan="11" style="color:var(--muted);">No leadership segments</td></tr>';
      }} else {{
        A.segments.forEach((seg, si) => {{
          const tr = document.createElement("tr");
          tr.className = "frame-row";
          tr.title = "Click to inspect first frame of segment #" + si;
          const ev = [];
          if (seg.won_explicit) ev.push('<span class="badge b-won">won</span>');
          if (seg.lost_explicit) ev.push('<span class="badge b-lost_lead">lost_lead</span>');
          if (seg.had_drops) ev.push('<span class="badge b-lost">drops</span>');
          if (seg.had_errors) ev.push('<span class="badge b-errors">errors</span>');
          tr.innerHTML = "<td>" + si + "</td><td>" + seg.lane + "</td><td>" + seg.slot + "</td><td>0x"
            + seg.do_id.toString(16).toUpperCase().padStart(2, "0") + "</td><td>" + esc(seg.mode)
            + "</td><td>" + seg.start_us + "</td><td>" + seg.end_us + "</td><td>" + seg.duration_us
            + "</td><td>" + seg.frame_count + "</td><td>" + seg.byte_count + "</td><td>"
            + (ev.join("") || "-") + "</td>";
          tr.addEventListener("click", () => {{
            fLane.value = String(seg.lane);
            fSlot.value = String(seg.slot);
            if (fDo) fDo.value = "all";
            fMode.value = "all";
            fFlag.value = "all";
            fSearch.value = "";
            selectedIndex = seg.first_index;
            renderAll();
          }});
          segTbody.appendChild(tr);
        }});
      }}
    }}

    const streamTbody = document.getElementById("stream-tbody");
    if (streamTbody) {{
      const streams = Array.isArray(A.streams) ? A.streams : [];
      if (!streams.length) {{
        streamTbody.innerHTML = '<tr><td colspan="7" style="color:var(--muted);">No reassembled streams</td></tr>';
      }} else {{
        streams.forEach((st) => {{
          const tr = document.createElement("tr");
          tr.className = "frame-row";
          tr.title = "Click to filter timeline to Slot " + st.slot;
          const lat = st.min_delta_us !== null ? (st.min_delta_us + " / " + st.avg_delta_us + " / " + st.max_delta_us) : "-";
          const hexPreview = st.payload_hex.length > 60 ? st.payload_hex.slice(0, 57) + "..." : (st.payload_hex || "(empty)");
          const ascPreview = st.payload_ascii.length > 32 ? st.payload_ascii.slice(0, 29) + "..." : (st.payload_ascii || "(empty)");
          tr.innerHTML = "<td>" + st.slot + "</td><td>" + esc(st.do_id_hex) + "</td><td>" + st.frame_count
            + "</td><td>" + st.total_bytes + "</td><td>" + esc(lat) + "</td><td>" + esc(hexPreview)
            + "</td><td>" + esc(ascPreview) + "</td>";
          tr.addEventListener("click", () => {{
            fSlot.value = String(st.slot);
            if (fDo) fDo.value = String(st.do_id);
            fLane.value = "all";
            fMode.value = "all";
            fFlag.value = "all";
            fSearch.value = "";
            renderAll();
          }});
          streamTbody.appendChild(tr);
        }});
      }}
    }}

    function renderInspector(frame) {{
      const empty = document.getElementById("inspector-empty");
      const body = document.getElementById("inspector-body");
      if (!frame) {{
        empty.classList.remove("hidden");
        body.classList.add("hidden");
        return;
      }}
      empty.classList.add("hidden");
      body.classList.remove("hidden");
      const rawBytes = frame.wire_hex ? frame.wire_hex.split(" ") : [];
      const chips = rawBytes.map((b, i) => {{
        let cls = "tlv-val", lbl = "V" + (i - 8);
        if (i < 2) {{ cls = "tlv-sync"; lbl = i === 0 ? "SYNC0" : "SYNC1"; }}
        else if (i === 2) {{ cls = "tlv-hdr"; lbl = "DO_ID"; }}
        else if (i === 3) {{ cls = "tlv-hdr"; lbl = "SLOT"; }}
        else if (i === 4) {{ cls = "tlv-hdr"; lbl = "FLAGS"; }}
        else if (i === 5) {{ cls = "tlv-hdr"; lbl = "TS_LO"; }}
        else if (i === 6) {{ cls = "tlv-hdr"; lbl = "TS_HI"; }}
        else if (i === 7) {{ cls = "tlv-hdr"; lbl = "LEN"; }}
        else if (i === rawBytes.length - 1) {{ cls = "tlv-crc"; lbl = "CRC8"; }}
        return '<span class="tlv-chip ' + cls + '" title="' + lbl + '">' + lbl + ': ' + esc(b.toUpperCase()) + '</span>';
      }}).join("");

      const bits = frame.flags_raw.toString(2).padStart(8, "0");
      const modeVal = (frame.flags_raw >> 6) & 3;
      const flagDetail = "mode=" + modeVal + "(" + frame.mode + ") lane=" + frame.lane
        + " won=" + (frame.flags_raw & 1) + " lost_lead=" + ((frame.flags_raw >> 1) & 1)
        + " lost=" + ((frame.flags_raw >> 3) & 1) + " merged=" + ((frame.flags_raw >> 4) & 1)
        + " errors=" + ((frame.flags_raw >> 5) & 1);
      body.innerHTML =
        '<div style="font-family:var(--mono);font-size:0.9rem;margin-bottom:6px;"><strong>Frame #' + frame.index + '</strong> &mdash; DO ' + esc(frame.do_id_hex)
        + ' | Slot ' + frame.slot + ' | Lane ' + frame.lane + ' | ' + esc(frame.mode) + '</div>'
        + (frame.rule_label ? '<div style="color:var(--cyan);font-family:var(--mono);font-size:0.8rem;margin-bottom:6px;">Rule: ' + esc(frame.rule_label) + '</div>' : '')
        + '<div class="tlv-bytes">' + chips + '</div>'
        + '<div style="font-size:0.78rem;color:var(--muted);margin:8px 0 4px 0;font-family:var(--mono);">uo[6] 8N1 UART Wire Waveform (' + rawBytes.length + ' B &times; 10 bits, LSB-first)</div>'
        + '<div class="svg-box"><svg id="frame-wave-svg" width="600" height="72"></svg></div>'
        + '<pre class="mono-box">'
        + 'Time     : ' + frame.time_us + ' us (+' + frame.delta_us + ' us, raw ts=0x' + frame.ts_raw.toString(16).padStart(4, "0").toUpperCase() + ')\\n'
        + 'FLAGS    : ' + esc(frame.flags_hex) + ' (0b' + bits + ') [' + esc(frame.flags.join(", ") || "none") + ']\\n'
        + '           ' + esc(flagDetail) + '\\n'
        + 'Payload  : [' + frame.length + ' B] ' + esc(frame.payload_hex || "(empty)") + '\\n'
        + 'ASCII    : ' + esc(frame.payload_ascii || "(empty)") + '\\n'
        + 'CRC-8    : ' + esc(frame.crc8_hex) + ' (SMBUS poly 0x07 verified)'
        + '</pre>';

      // Render bit-level uo[6] 8N1 UART waveform SVG for this frame
      const fwSvg = document.getElementById("frame-wave-svg");
      if (fwSvg && rawBytes.length) {{
        const bitW = 5.5, padL = 36, yHi = 22, yLo = 46;
        const totalBits = rawBytes.length * 10 + 4;
        const fwW = Math.max(420, Math.round(padL + totalBits * bitW + 12));
        fwSvg.setAttribute("width", String(fwW));
        fwSvg.setAttribute("height", "72");
        fwSvg.appendChild(svgEl("text", {{ x: 6, y: 37, fill: "#8b949e", "font-size": 10 }}, "uo6"));
        let cursor = padL;
        // 2 idle-high bit times before SYNC0
        fwSvg.appendChild(svgEl("polyline", {{ points: cursor + "," + yHi + " " + (cursor + 2 * bitW) + "," + yHi, fill: "none", stroke: "#484f58", "stroke-width": 1.4 }}));
        cursor += 2 * bitW;
        let prevBit = 1;
        rawBytes.forEach((hexByte, idx) => {{
          const val = parseInt(hexByte, 16);
          let col = "#3fb950", lbl = "V" + (idx - 8);
          if (idx < 2) {{ col = "#58a6ff"; lbl = idx === 0 ? "S0" : "S1"; }}
          else if (idx === 2) {{ col = "#39c5cf"; lbl = "DO"; }}
          else if (idx === 3) {{ col = "#39c5cf"; lbl = "SL"; }}
          else if (idx === 4) {{ col = "#39c5cf"; lbl = "FL"; }}
          else if (idx === 5) {{ col = "#39c5cf"; lbl = "T0"; }}
          else if (idx === 6) {{ col = "#39c5cf"; lbl = "T1"; }}
          else if (idx === 7) {{ col = "#39c5cf"; lbl = "LN"; }}
          else if (idx === rawBytes.length - 1) {{ col = "#bc8cff"; lbl = "C8"; }}
          const xStart = cursor;
          const bRect = svgEl("rect", {{ x: xStart, y: 16, width: 10 * bitW, height: 36, fill: col, "fill-opacity": 0.08, stroke: "#21262d", "stroke-width": 0.7 }});
          bRect.appendChild(svgEl("title", {{}}, lbl + " = 0x" + hexByte.toUpperCase() + " (0b" + val.toString(2).padStart(8, "0") + ")"));
          fwSvg.appendChild(bRect);
          fwSvg.appendChild(svgEl("text", {{ x: xStart + 5 * bitW, y: 12, fill: col, "font-size": 9, "text-anchor": "middle" }}, lbl));
          fwSvg.appendChild(svgEl("text", {{ x: xStart + 5 * bitW, y: 64, fill: "#8b949e", "font-size": 9, "text-anchor": "middle" }}, hexByte.toUpperCase()));
          const bitsArr = [0];
          for (let b = 0; b < 8; b++) bitsArr.push((val >> b) & 1);
          bitsArr.push(1);
          const pts = [];
          bitsArr.forEach((bit, bi) => {{
            const x0 = xStart + bi * bitW;
            const x1 = x0 + bitW;
            const y = bit ? yHi : yLo;
            if (bi === 0) {{
              if (prevBit !== bit) pts.push(x0.toFixed(1) + "," + (prevBit ? yHi : yLo));
            }} else if (bitsArr[bi - 1] !== bit) {{
              pts.push(x0.toFixed(1) + "," + (bitsArr[bi - 1] ? yHi : yLo));
            }}
            pts.push(x0.toFixed(1) + "," + y);
            pts.push(x1.toFixed(1) + "," + y);
            prevBit = bit;
          }});
          fwSvg.appendChild(svgEl("polyline", {{ points: pts.join(" "), fill: "none", stroke: col, "stroke-width": 1.6 }}));
          cursor += 10 * bitW;
        }});
        fwSvg.appendChild(svgEl("polyline", {{ points: cursor + "," + yHi + " " + (cursor + 2 * bitW) + "," + yHi, fill: "none", stroke: "#484f58", "stroke-width": 1.4 }}));
      }}
    }}

    function getFiltered() {{
      const lane = fLane.value, slot = fSlot.value, doVal = fDo ? fDo.value : "all", mode = fMode.value, flag = fFlag.value;
      const q = fSearch.value.trim().toLowerCase();
      const qHex = q.replace(/\\s+/g, "");
      return A.frames.filter((f) => {{
        if (lane !== "all" && String(f.lane) !== lane) return false;
        if (slot !== "all" && String(f.slot) !== slot) return false;
        if (doVal !== "all" && String(f.do_id) !== doVal) return false;
        if (mode !== "all" && f.mode !== mode) return false;
        if (flag !== "all" && !f.flags.includes(flag)) return false;
        if (q) {{
          const hexC = f.payload_hex.replace(/\\s+/g, "").toLowerCase();
          if (!hexC.includes(qHex) && !f.payload_ascii.toLowerCase().includes(q)) return false;
        }}
        return true;
      }});
    }}

    function renderAll() {{
      const rows = getFiltered();
      document.getElementById("filter-count").textContent = rows.length + " / " + A.frames.length + " frames";
      const sel = rows.find((f) => f.index === selectedIndex) || rows[0] || null;
      selectedIndex = sel ? sel.index : null;

      tbody.innerHTML = "";
      if (!rows.length) {{
        tbody.innerHTML = '<tr><td colspan="10" style="color:var(--muted);">No matching frames</td></tr>';
      }}
      rows.forEach((f) => {{
        const tr = document.createElement("tr");
        tr.className = "frame-row" + (f.index === selectedIndex ? " selected" : "");
        const badges = f.flags.map((fl) => '<span class="badge b-' + fl + '">' + fl + '</span>').join("");
        tr.innerHTML = "<td>" + f.index + "</td><td>" + f.time_us + "</td><td>+" + f.delta_us + "</td><td>"
          + esc(f.do_id_hex) + "</td><td>" + f.slot + "</td><td>" + f.lane + "</td><td>" + esc(f.mode)
          + "</td><td>" + f.length + "</td><td>" + esc(f.payload_hex) + "</td><td>" + badges + "</td>";
        tr.addEventListener("click", () => {{
          selectedIndex = f.index;
          renderAll();
        }});
        tbody.appendChild(tr);
      }});

      renderInspector(sel);

      // Draw SVG swimlane timeline
      const zoom = Number(fZoom.value) || 1;
      const W = Math.round(1080 * zoom);
      const H = 195;
      const padL = 74, padR = 24, innerW = W - padL - padR;
      svg.setAttribute("width", String(W));
      svg.setAttribute("height", String(H));
      svg.innerHTML = "";

      // Legend bar at top of timeline SVG
      let legX = padL;
      Object.keys(A.slots).sort((a, b) => Number(a) - Number(b)).forEach((sk) => {{
        const col = SLOT_COLORS[Number(sk) % SLOT_COLORS.length];
        svg.appendChild(svgEl("rect", {{ x: legX, y: 8, width: 10, height: 10, fill: col, rx: 2 }}));
        svg.appendChild(svgEl("text", {{ x: legX + 14, y: 17, fill: "#c9d1d9", "font-size": 10 }}, "Slot " + sk));
        legX += 68;
      }});
      [["#f85149", "errors"], ["#bc8cff", "lost"]].forEach(([col, name]) => {{
        svg.appendChild(svgEl("circle", {{ cx: legX + 5, cy: 13, r: 4, fill: col }}));
        svg.appendChild(svgEl("text", {{ x: legX + 13, y: 17, fill: "#8b949e", "font-size": 10 }}, name));
        legX += 64;
      }});

      const startUs = A.summary.start_us;
      const spanUs = Math.max(A.summary.duration_us, 1);
      const xOf = (t) => padL + ((t - startUs) / spanUs) * innerW;

      [0, 1].forEach((lane) => {{
        const y = 34 + lane * 62;
        svg.appendChild(svgEl("rect", {{ x: padL, y: y, width: innerW, height: 42, fill: "#131820", stroke: "#262d36", rx: 4 }}));
        svg.appendChild(svgEl("text", {{ x: 12, y: y + 25, fill: "#c9d1d9", "font-size": 12 }}, "Lane " + lane));
      }});

      // Leadership segments
      A.segments.forEach((seg) => {{
        const y = 38 + seg.lane * 62;
        const x0 = xOf(seg.start_us);
        const x1 = Math.max(xOf(seg.end_us), x0 + 10);
        const col = SLOT_COLORS[seg.slot % SLOT_COLORS.length];
        const segMatch = (fLane.value === "all" || String(seg.lane) === fLane.value)
          && (fSlot.value === "all" || String(seg.slot) === fSlot.value)
          && (!fDo || fDo.value === "all" || String(seg.do_id) === fDo.value)
          && (fMode.value === "all" || seg.mode === fMode.value);
        const fillOp = segMatch ? 0.22 : 0.06;
        const strokeOp = segMatch ? 1.0 : 0.25;
        const segW = x1 - x0;
        const segRect = svgEl("rect", {{ x: x0, y: y, width: segW, height: 34, fill: col, "fill-opacity": fillOp, stroke: col, "stroke-opacity": strokeOp, "stroke-width": 1.2, rx: 4, style: "cursor:pointer" }});
        segRect.appendChild(svgEl("title", {{}}, "Lane " + seg.lane + " Slot " + seg.slot + " DO 0x" + seg.do_id.toString(16).toUpperCase().padStart(2, "0") + " (" + seg.mode + ") " + seg.start_us + ".." + seg.end_us + " us, " + seg.frame_count + " frames, " + seg.byte_count + " B (click to inspect)"));
        segRect.addEventListener("click", () => {{
          fLane.value = String(seg.lane);
          fSlot.value = String(seg.slot);
          if (fDo) fDo.value = "all";
          fMode.value = "all";
          fFlag.value = "all";
          fSearch.value = "";
          selectedIndex = seg.first_index;
          renderAll();
        }});
        svg.appendChild(segRect);
        if (segW >= 62) {{
          svg.appendChild(svgEl("text", {{ x: x0 + 4, y: y + 13, fill: col, "fill-opacity": strokeOp, "font-size": 10 }}, "S" + seg.slot + " DO 0x" + seg.do_id.toString(16).toUpperCase().padStart(2, "0")));
        }} else if (segW >= 20) {{
          svg.appendChild(svgEl("text", {{ x: x0 + 3, y: y + 13, fill: col, "fill-opacity": strokeOp, "font-size": 10 }}, "S" + seg.slot));
        }}
      }});

      // Individual frames
      rows.forEach((f) => {{
        const y = 58 + f.lane * 62;
        const cx = xOf(f.time_us);
        const col = f.flags.includes("errors") ? "#f85149" : f.flags.includes("lost") ? "#bc8cff" : SLOT_COLORS[f.slot % SLOT_COLORS.length];
        const r = f.index === selectedIndex ? 7 : 5;
        const circle = svgEl("circle", {{ cx: cx, cy: y, r: r, fill: col, stroke: f.index === selectedIndex ? "#ffffff" : "#0d1117", "stroke-width": f.index === selectedIndex ? 2 : 1, style: "cursor:pointer" }});
        const tip = svgEl("title", {{}}, "#" + f.index + " @" + f.time_us + "us DO " + f.do_id_hex + " S" + f.slot + " [" + f.length + "B] " + f.flags.join(","));
        circle.appendChild(tip);
        circle.addEventListener("click", () => {{ selectedIndex = f.index; renderAll(); }});
        svg.appendChild(circle);
      }});

      // Time axis ticks (deduplicated so zero/tiny duration never overlaps labels)
      const ticks = A.summary.duration_us === 0 ? 0 : 6;
      const seenT = new Set();
      for (let i = 0; i <= ticks; i++) {{
        const t = ticks === 0 ? startUs : Math.round(startUs + (spanUs * i) / ticks);
        if (seenT.has(t)) continue;
        seenT.add(t);
        const x = xOf(t);
        const anchor = (i === 0 || ticks === 0) ? "start" : i === ticks ? "end" : "middle";
        svg.appendChild(svgEl("line", {{ x1: x, y1: 158, x2: x, y2: 164, stroke: "#8b949e" }}));
        svg.appendChild(svgEl("text", {{ x: x, y: 177, fill: "#8b949e", "font-size": 10, "text-anchor": anchor }}, t + " us"));
      }}
    }}

    [fLane, fSlot, fDo, fMode, fFlag, fZoom].filter(Boolean).forEach((el) => el.addEventListener("input", renderAll));
    fSearch.addEventListener("input", renderAll);
    fReset.addEventListener("click", () => {{
      fLane.value = fSlot.value = fMode.value = fFlag.value = "all";
      if (fDo) fDo.value = "all";
      fSearch.value = "";
      fZoom.value = "1";
      renderAll();
    }});
    if (fExport) {{
      fExport.addEventListener("click", () => {{
        const rows = getFiltered();
        const blob = new Blob([JSON.stringify({{ summary: A.summary, frames: rows }}, null, 2)], {{ type: "application/json" }});
        const url = URL.createObjectURL(blob);
        const a = document.createElement("a");
        a.href = url;
        a.download = "do_frames_filtered.json";
        a.click();
        setTimeout(() => URL.revokeObjectURL(url), 1000);
      }});
    }}
    if (fExportCsv) {{
      fExportCsv.addEventListener("click", () => {{
        const rows = getFiltered();
        const csvCell = (v) => '"' + String(v).replace(/"/g, '""') + '"';
        const header = ["index", "time_us", "delta_us", "do_id", "slot", "lane", "mode", "length", "payload_hex", "payload_ascii", "flags", "crc8"];
        const lines = [header.join(",")].concat(rows.map((f) => [
          f.index, f.time_us, f.delta_us, f.do_id_hex, f.slot, f.lane, f.mode,
          f.length, f.payload_hex, f.payload_ascii, f.flags.join("|"), f.crc8_hex
        ].map(csvCell).join(",")));
        const blob = new Blob([lines.join("\\n") + "\\n"], {{ type: "text/csv" }});
        const url = URL.createObjectURL(blob);
        const a = document.createElement("a");
        a.href = url;
        a.download = "do_frames_filtered.csv";
        a.click();
        setTimeout(() => URL.revokeObjectURL(url), 1000);
      }});
    }}
    document.addEventListener("keydown", (ev) => {{
      if (ev.target && (ev.target.tagName === "INPUT" || ev.target.tagName === "SELECT")) return;
      if (ev.key !== "ArrowDown" && ev.key !== "ArrowUp") return;
      const rows = getFiltered();
      if (!rows.length) return;
      const curPos = rows.findIndex((f) => f.index === selectedIndex);
      const nextPos = ev.key === "ArrowDown"
        ? Math.min(curPos < 0 ? 0 : curPos + 1, rows.length - 1)
        : Math.max(curPos < 0 ? 0 : curPos - 1, 0);
      selectedIndex = rows[nextPos].index;
      ev.preventDefault();
      renderAll();
      const selRow = tbody.querySelector("tr.selected");
      if (selRow && typeof selRow.scrollIntoView === "function") selRow.scrollIntoView({{ block: "nearest" }});
    }});
    renderAll();
  }}

  // ---- Rule Dictionary Panel
  if (Array.isArray(DATA.rules) && DATA.rules.length) {{
    document.getElementById("sec-rules").classList.remove("hidden");
    const rTbody = document.getElementById("rules-tbody");
    DATA.rules.forEach((r) => {{
      const tr = document.createElement("tr");
      const rolesStr = Object.entries(r.roles).map(([p, role]) => p + "=" + role).join(" ");
      const rateStr = r.symbol_rate_hz ? (r.symbol_rate_hz >= 1e6 ? (r.symbol_rate_hz / 1e6).toFixed(2) + " MHz" : (r.symbol_rate_hz / 1e3).toFixed(1) + " kHz") : "n/a";
      const flags = [r.msb ? "MSB" : "", r.clkinv ? "CLKINV" : "", r.datainv ? "DATAINV" : ""].filter(Boolean).join(",");
      const syncCrc = "sync=" + r.sync_hex + (r.crc ? " " + r.crc : "") + (flags ? " [" + flags + "]" : "");
      const cfgStr = "r=" + r.hw_regs.r_cfg + " t=" + r.hw_regs.t_cfg;
      const badge = r.hw_learned ? ' <span class="badge b-won">hw-learned</span>' : (r.suggested ? ' <span class="badge b-won">learned</span>' : "");
      tr.innerHTML = "<td>" + r.slot + badge + "</td><td>" + esc(r.words.join(" ")) + "</td><td>" + esc(r.do_id_hex)
        + "</td><td>" + esc(r.mode + " / " + r.code) + "</td><td>" + r.bits + "</td><td>" + esc(rateStr)
        + "</td><td>" + esc(rolesStr) + "</td><td>" + esc(syncCrc) + "</td><td>" + esc(cfgStr) + "</td>";
      rTbody.appendChild(tr);
    }});
  }}

  // ---- 4-Pin Logic Waveform & Learner Verdict (shared for ui[3:0] and bridged uo[3:0])
  function mountWaveformPanel(cfg) {{
    const waveData = cfg.waveData;
    const verdictData = cfg.verdictData;
    const hasData = (waveData && (waveData.samples.length || (Array.isArray(waveData.edges) && waveData.edges.length))) || verdictData;
    if (!hasData) return;
    document.getElementById(cfg.secId).classList.remove("hidden");
    const samples = waveData ? waveData.samples : [];
    const step = waveData ? waveData.step : 1;
    const edges = (waveData && Array.isArray(waveData.edges) && waveData.edges.length) ? waveData.edges : null;
    const origLen = (waveData && waveData.original_len) ? waveData.original_len : samples.length * step;
    const hasWave = edges ? origLen > 0 : samples.length > 0;
    const p = cfg.prefix;
    const wZoom = document.getElementById(p + "-zoom");
    const wPan = document.getElementById(p + "-pan");
    const wFirstEdge = document.getElementById(p + "-first-edge");
    const wPrevEdge = document.getElementById(p + "-prev-edge");
    const wNextEdge = document.getElementById(p + "-next-edge");
    const wReset = document.getElementById(p + "-reset");
    const wInfo = document.getElementById(p + "-info");
    const wCursor = document.getElementById(p + "-cursor");
    const wMeasure = document.getElementById(p + "-measure");
    const wSvg = document.getElementById(cfg.svgId);
    const hoverId = p + "-hover-line";
    const roles = verdictData ? verdictData.roles : {{}};
    const PIN_COLORS = ["#58a6ff", "#3fb950", "#d29922", "#bc8cff"];
    let cursorA = null, cursorB = null;
    let firstEdgePos = 0;
    let firstEdgeIdx = 0;
    let curEdgeIdx = -1;

    function edgeIdxAt(cyc) {{
      let lo = 0, hi = edges.length - 1;
      while (lo < hi) {{
        const mid = (lo + hi + 1) >> 1;
        if (edges[mid][0] <= cyc) lo = mid;
        else hi = mid - 1;
      }}
      return lo;
    }}

    let prevWinSize = 0;
    function syncPanBounds(keepCenter) {{
      if (!hasWave) return;
      const totalSpan = edges ? origLen : samples.length;
      const winSize = Math.min(Number(wZoom.value) || (edges ? 600 : 400), totalSpan);
      const maxStart = Math.max(totalSpan - winSize, 0);
      const oldPan = Number(wPan.value) || 0;
      wPan.max = String(maxStart);
      if (keepCenter && prevWinSize > 0) {{
        const center = oldPan + prevWinSize / 2;
        const target = Math.min(Math.max(Math.round(center - winSize / 2), 0), maxStart);
        wPan.value = String(target);
      }} else {{
        wPan.value = String(Math.min(Math.max(Math.round(oldPan), 0), maxStart));
      }}
      prevWinSize = winSize;
    }}

    if (hasWave) {{
      const totalSpan = edges ? origLen : samples.length;
      const maxWin = Math.max(40, totalSpan);
      const defWin = Math.min(edges ? 600 : 400, maxWin);
      wZoom.min = edges ? "20" : "40";
      wZoom.step = edges ? "10" : "20";
      wZoom.max = String(maxWin);
      wZoom.value = String(defWin);
      prevWinSize = Math.min(defWin, totalSpan);
      wPan.max = String(Math.max(totalSpan - prevWinSize, 0));
      wPan.value = "0";
      if (edges) {{
        const minCyc = cfg.pinPrefix === "uo" ? 32 : 0;
        const foundIdx = edges.findIndex((e, idx) => idx > 0 && e[0] >= minCyc);
        firstEdgeIdx = foundIdx > 0 ? foundIdx : (edges.length > 1 ? 1 : 0);
        firstEdgePos = edges[firstEdgeIdx][0];
        curEdgeIdx = firstEdgeIdx;
      }} else {{
        const minIdx = cfg.pinPrefix === "uo" ? Math.min(Math.floor(32 / Math.max(step, 1)), Math.max(samples.length - 1, 0)) : 0;
        for (let i = minIdx + 1; i < samples.length; i++) {{
          if ((samples[i] & 0xF) !== (samples[minIdx] & 0xF)) {{ firstEdgePos = i; break; }}
        }}
      }}
    }}

    function panToPos(pos) {{
      const totalSpan = edges ? origLen : samples.length;
      const winSize = Math.min(Number(wZoom.value) || (edges ? 600 : 400), totalSpan);
      const maxStart = Math.max(totalSpan - winSize, 0);
      wPan.max = String(maxStart);
      prevWinSize = winSize;
      if (maxStart <= 0) {{ wPan.value = "0"; return; }}
      const lead = edges ? Math.max(4, Math.round(winSize * 0.05)) : 4;
      const target = Math.min(Math.max(pos - lead, 0), maxStart);
      wPan.value = String(target);
    }}

    function renderMeasureReadout() {{
      if (!wMeasure) return;
      if (!hasWave) {{ wMeasure.textContent = ""; return; }}
      if (cursorA !== null && cursorB !== null) {{
        const dc = Math.abs(cursorB - cursorA);
        const us = (dc / (DATA.clk_hz / 1e6)).toFixed(3);
        const freq = dc > 0
          ? (DATA.clk_hz / dc >= 1e6 ? (DATA.clk_hz / dc / 1e6).toFixed(2) + " MHz" : (DATA.clk_hz / dc / 1e3).toFixed(1) + " kHz")
          : "n/a";
        wMeasure.textContent = "A=" + cursorA + " B=" + cursorB + " | \u0394=" + dc + " clk (" + us + " us, " + freq + ")";
      }} else if (cursorA !== null) {{
        wMeasure.textContent = "A=" + cursorA + " clk (click to place B)";
      }} else {{
        wMeasure.textContent = "Click wave to measure \u0394t";
      }}
    }}

    let curSlice = [], curStartIdx = 0, curWinStartCyc = 0, curWinSpanCyc = 1;
    function drawWave() {{
      wSvg.innerHTML = "";
      if (!hasWave) {{
        wSvg.appendChild(svgEl("text", {{ x: 16, y: 30, fill: "#8b949e", "font-size": 12 }}, "No waveform samples supplied."));
        return;
      }}
      const W = 1080, H = 225, padL = 110, padR = 20, innerW = W - padL - padR;
      wSvg.setAttribute("width", String(W));
      wSvg.setAttribute("height", String(H));

      let winStartCyc = 0, winEndCyc = 0, spanCyc = 1;
      if (edges) {{
        const winCyc = Math.min(Number(wZoom.value) || 600, origLen);
        const maxStart = Math.max(origLen - winCyc, 0);
        winStartCyc = Math.min(Math.max(Math.round(Number(wPan.value) || 0), 0), maxStart);
        const winStopCyc = Math.min(winStartCyc + winCyc, origLen);
        winEndCyc = Math.max(winStopCyc - 1, winStartCyc);
        spanCyc = Math.max(winStopCyc - winStartCyc, 1);
        curWinStartCyc = winStartCyc;
        curWinSpanCyc = spanCyc;
        wInfo.textContent = "Cycles " + winStartCyc + " .. " + winEndCyc + " (exact 1-clk)";
      }} else {{
        const winSize = Math.min(Number(wZoom.value) || 400, samples.length);
        const maxStart = Math.max(samples.length - winSize, 0);
        const startIdx = Math.min(Math.max(Math.round(Number(wPan.value) || 0), 0), maxStart);
        const slice = samples.slice(startIdx, startIdx + winSize);
        curSlice = slice;
        curStartIdx = startIdx;
        winStartCyc = startIdx * step;
        winEndCyc = (startIdx + slice.length - 1) * step;
        spanCyc = Math.max(slice.length * step, 1);
        curWinStartCyc = winStartCyc;
        curWinSpanCyc = spanCyc;
        wInfo.textContent = "Cycles " + winStartCyc + " .. " + winEndCyc + " (step=" + step + " clk)";
      }}

      // Shaded A/B measurement span
      if (cursorA !== null && cursorB !== null) {{
        const loC = Math.min(cursorA, cursorB), hiC = Math.max(cursorA, cursorB);
        if (hiC >= winStartCyc && loC <= winStartCyc + spanCyc) {{
          const x0 = Math.max(padL, padL + ((loC - winStartCyc) / spanCyc) * innerW);
          const x1 = Math.min(padL + innerW, padL + ((hiC - winStartCyc) / spanCyc) * innerW);
          if (x1 > x0) {{
            wSvg.appendChild(svgEl("rect", {{ x: x0.toFixed(1), y: 16, width: (x1 - x0).toFixed(1), height: H - 24, fill: "#bc8cff", "fill-opacity": 0.14 }}));
          }}
        }}
      }}

      // Overlay Learner FSM state-transition markers inside the visible window
      if (verdictData && Array.isArray(verdictData.transitions)) {{
        verdictData.transitions.forEach((tr) => {{
          if (tr.cycle >= winStartCyc && tr.cycle <= winEndCyc) {{
            const tx = padL + ((tr.cycle - winStartCyc) / spanCyc) * innerW;
            const nearRight = tx > padL + innerW - 36;
            wSvg.appendChild(svgEl("line", {{ x1: tx.toFixed(1), y1: 16, x2: tx.toFixed(1), y2: H - 8, stroke: "#d29922", "stroke-dasharray": "3,3", "stroke-opacity": 0.65 }}));
            wSvg.appendChild(svgEl("text", {{ x: (nearRight ? tx - 3 : tx + 3).toFixed(1), y: 12, fill: "#d29922", "font-size": 9, "text-anchor": nearRight ? "end" : "start" }}, tr.to));
          }}
        }});
      }}

      for (let pin = 0; pin < 4; pin++) {{
        const yHi = 24 + pin * 46;
        const yLo = yHi + 26;
        const role = roles["ui" + pin] || "";
        const lbl = cfg.pinPrefix + pin + (role ? " [" + role + "]" : "");
        wSvg.appendChild(svgEl("text", {{ x: 10, y: yHi + 17, fill: PIN_COLORS[pin], "font-size": 12 }}, lbl));
        wSvg.appendChild(svgEl("line", {{ x1: padL, y1: yLo + 4, x2: padL + innerW, y2: yLo + 4, stroke: "#1f2630" }}));

        const pts = [];
        if (edges) {{
          const i0 = edgeIdxAt(winStartCyc);
          let prevBit = (edges[i0][1] >> pin) & 1;
          pts.push(padL.toFixed(1) + "," + (prevBit ? yHi : yLo));
          const winStopCyc = winStartCyc + spanCyc;
          for (let k = i0 + 1; k < edges.length && edges[k][0] < winStopCyc; k++) {{
            const bit = (edges[k][1] >> pin) & 1;
            if (bit !== prevBit) {{
              const tx = padL + ((edges[k][0] - winStartCyc) / spanCyc) * innerW;
              pts.push(tx.toFixed(1) + "," + (prevBit ? yHi : yLo));
              pts.push(tx.toFixed(1) + "," + (bit ? yHi : yLo));
              prevBit = bit;
            }}
          }}
          pts.push((padL + innerW).toFixed(1) + "," + (prevBit ? yHi : yLo));
        }} else {{
          const dx = innerW / Math.max(curSlice.length, 1);
          for (let i = 0; i < curSlice.length; i++) {{
            const bit = (curSlice[i] >> pin) & 1;
            const x = padL + i * dx;
            const y = bit ? yHi : yLo;
            if (i > 0) {{
              const prevBit = (curSlice[i - 1] >> pin) & 1;
              if (prevBit !== bit) pts.push(x.toFixed(1) + "," + (prevBit ? yHi : yLo));
            }}
            pts.push(x.toFixed(1) + "," + y);
          }}
          if (curSlice.length) {{
            const lastBit = (curSlice[curSlice.length - 1] >> pin) & 1;
            pts.push((padL + innerW).toFixed(1) + "," + (lastBit ? yHi : yLo));
          }}
        }}
        wSvg.appendChild(svgEl("polyline", {{ points: pts.join(" "), fill: "none", stroke: PIN_COLORS[pin], "stroke-width": 1.7 }}));
      }}

      // Draw A/B cursor lines if visible
      [[cursorA, "#39c5cf", "A"], [cursorB, "#f778ba", "B"]].forEach(([cVal, col, tag]) => {{
        if (cVal !== null && cVal >= winStartCyc && cVal <= winStartCyc + spanCyc) {{
          const cx = padL + ((cVal - winStartCyc) / spanCyc) * innerW;
          const nearRight = cx > padL + innerW - 14;
          wSvg.appendChild(svgEl("line", {{ x1: cx.toFixed(1), y1: 16, x2: cx.toFixed(1), y2: H - 8, stroke: col, "stroke-width": 1.3 }}));
          wSvg.appendChild(svgEl("text", {{ x: (nearRight ? cx - 3 : cx + 3).toFixed(1), y: H - 10, fill: col, "font-size": 10, "text-anchor": nearRight ? "end" : "start" }}, tag));
        }}
      }});

      const hoverLine = svgEl("line", {{ id: hoverId, x1: padL, y1: 16, x2: padL, y2: H - 8, stroke: "#39c5cf", "stroke-width": 1, "stroke-dasharray": "2,2", visibility: "hidden" }});
      wSvg.appendChild(hoverLine);
    }}

    function cycleAndValAtClientX(clientX) {{
      const rect = wSvg.getBoundingClientRect();
      const padL = 110, padR = 20, W = 1080, innerW = W - padL - padR;
      const sx = ((clientX - rect.left) / Math.max(rect.width, 1)) * W;
      if (sx < padL || sx > padL + innerW) return null;
      if (edges) {{
        const cyc = Math.min(Math.max(curWinStartCyc + Math.floor(((sx - padL) / innerW) * curWinSpanCyc), 0), Math.max(origLen - 1, 0));
        const val = edges[edgeIdxAt(cyc)][1] & 0xF;
        return {{ sx, cyc, val }};
      }}
      if (!curSlice.length) return null;
      const pos = Math.min(Math.max(Math.floor(((sx - padL) / innerW) * curSlice.length), 0), curSlice.length - 1);
      return {{ sx, cyc: (curStartIdx + pos) * step, val: curSlice[pos] & 0xF }};
    }}

    wSvg.addEventListener("mousemove", (ev) => {{
      if (!hasWave) return;
      const hit = cycleAndValAtClientX(ev.clientX);
      if (!hit) {{
        if (wCursor) wCursor.textContent = "";
        const hl = document.getElementById(hoverId);
        if (hl) hl.setAttribute("visibility", "hidden");
        return;
      }}
      if (wCursor) wCursor.textContent = "Cursor: cyc " + hit.cyc + " | " + cfg.pinPrefix + "[3:0]=0b" + hit.val.toString(2).padStart(4, "0") + " (0x" + hit.val.toString(16).toUpperCase() + ")";
      const hl = document.getElementById(hoverId);
      if (hl) {{ hl.setAttribute("x1", hit.sx.toFixed(1)); hl.setAttribute("x2", hit.sx.toFixed(1)); hl.setAttribute("visibility", "visible"); }}
    }});
    wSvg.addEventListener("click", (ev) => {{
      if (!hasWave) return;
      const hit = cycleAndValAtClientX(ev.clientX);
      if (!hit) return;
      if (cursorA === null || cursorB !== null) {{
        cursorA = hit.cyc;
        cursorB = null;
      }} else {{
        cursorB = hit.cyc;
      }}
      renderMeasureReadout();
      drawWave();
    }});
    wSvg.addEventListener("mouseleave", () => {{
      if (wCursor) wCursor.textContent = "";
      const hl = document.getElementById(hoverId);
      if (hl) hl.setAttribute("visibility", "hidden");
    }});
    function stepEdge(dir) {{
      if (!hasWave) return;
      if (edges && edges.length > 1) {{
        const curPos = Number(wPan.value) || 0;
        const winCyc = Math.min(Number(wZoom.value) || 600, origLen);
        const lead = Math.max(4, Math.round(winCyc * 0.05));
        const refCyc = curPos + lead;
        if (curEdgeIdx < 0) {{
          let idx = edgeIdxAt(refCyc);
          if (dir < 0 && edges[idx][0] >= refCyc && idx > 0) idx -= 1;
          else if (dir > 0 && idx + 1 < edges.length) idx += 1;
          curEdgeIdx = idx;
        }} else {{
          curEdgeIdx = Math.min(Math.max(curEdgeIdx + dir, 0), edges.length - 1);
        }}
        panToPos(edges[curEdgeIdx][0]);
        drawWave();
      }} else {{
        const curPos = Number(wPan.value) || 0;
        const refIdx = curPos + 4;
        if (dir > 0) {{
          for (let i = Math.min(refIdx + 1, samples.length - 1); i < samples.length; i++) {{
            if ((samples[i] & 0xF) !== (samples[i - 1] & 0xF)) {{ panToPos(i); drawWave(); return; }}
          }}
        }} else {{
          for (let i = Math.max(refIdx - 1, 1); i >= 1; i--) {{
            if ((samples[i] & 0xF) !== (samples[i - 1] & 0xF)) {{ panToPos(i); drawWave(); return; }}
          }}
          panToPos(0);
          drawWave();
        }}
      }}
    }}
    if (wFirstEdge) wFirstEdge.addEventListener("click", () => {{ curEdgeIdx = firstEdgeIdx; panToPos(firstEdgePos); drawWave(); }});
    if (wPrevEdge) wPrevEdge.addEventListener("click", () => stepEdge(-1));
    if (wNextEdge) wNextEdge.addEventListener("click", () => stepEdge(1));
    if (wReset) wReset.addEventListener("click", () => {{
      const totalSpan = edges ? origLen : samples.length;
      wZoom.value = String(Math.min(edges ? 600 : 400, Math.max(40, totalSpan)));
      cursorA = null;
      cursorB = null;
      curEdgeIdx = firstEdgeIdx;
      panToPos(firstEdgePos);
      renderMeasureReadout();
      drawWave();
    }});
    wZoom.addEventListener("input", () => {{ syncPanBounds(true); drawWave(); }});
    wPan.addEventListener("input", () => {{ curEdgeIdx = -1; drawWave(); }});
    if (firstEdgePos > 0) panToPos(firstEdgePos);
    renderMeasureReadout();
    drawWave();

    if (verdictData) {{
      const V = verdictData;
      const pf = cfg.pinPrefix;
      const mapPin = (s) => String(s).replace(/ui/g, pf);
      const fsm = V.transitions.map((t) => t.to + "@" + t.cycle).join(" -> ");
      document.getElementById(cfg.verdictId).innerHTML =
        '<pre class="mono-box">'
        + 'Verdict     : ' + (V.credible ? "CREDIBLE" : (V.done ? "NOT CREDIBLE" : "INCOMPLETE")) + ' (' + V.cycles_taken + ' clocks)\\n'
        + 'Mode / Code : ' + esc(V.mode) + ' / ' + esc(V.code) + '   Busiest: ' + esc(mapPin(V.busiest_pin)) + '   Partner: ' + esc(mapPin(V.partner_pin)) + '\\n'
        + 'Timing      : unit_d/unit_n = ' + V.unit_d + '/' + V.unit_n + (V.symbol_clocks ? ' (' + V.symbol_clocks + ' clk/sym, ' + V.symbol_rate_hz + ' sym/s)' : '') + '\\n'
        + 'Pairs       : diff=[' + esc(V.diff_pairs.map(mapPin).join(", ") || "none") + ']  same=[' + esc(V.same_pairs.map(mapPin).join(", ") || "none") + ']\\n'
        + 'FSM Trace   : IDLE' + (fsm ? ' -> ' + esc(fsm) : '') + '\\n'
        + (V.suggested_rule_spec ? 'Rule Spec   : ' + esc(V.suggested_rule_spec) + '\\nRule Words  : ' + esc((V.suggested_rule_words || []).join(" ")) : 'Rule Spec   : (not representable as a single dictionary rule)')
        + '</pre>';
    }}
  }}

  mountWaveformPanel({{
    secId: "sec-waveform",
    prefix: "w",
    svgId: "wave-svg",
    verdictId: "verdict-box",
    pinPrefix: "ui",
    waveData: DATA.waveform,
    verdictData: DATA.verdict,
  }});
  if (DATA.bridge_waveform || DATA.bridge_verdict) {{
    mountWaveformPanel({{
      secId: "sec-bridge-waveform",
      prefix: "bw",
      svgId: "bwave-svg",
      verdictId: "bverdict-box",
      pinPrefix: "uo",
      waveData: DATA.bridge_waveform,
      verdictData: DATA.bridge_verdict,
    }});
  }}

  // ---- CRC Hunter
  if (DATA.crc) {{
    document.getElementById("sec-crc").classList.remove("hidden");
    const C = DATA.crc;
    const rows = C.surviving.map((h) =>
      "<tr><td>" + h.index + "</td><td>" + esc(h.key) + "</td><td>" + esc(h.label) + "</td><td>" + esc(h.poly)
      + "</td><td>" + (h.starts_with_ones ? "ones" : "zeros") + "</td><td>" + (h.inverted ? "inverted" : "as-is") + "</td></tr>"
    ).join("");
    document.getElementById("crc-box").innerHTML =
      '<div style="font-family:var(--mono);font-size:0.85rem;margin-bottom:8px;">Frames judged: ' + C.frames_judged
      + ' | Alive mask: ' + esc(C.alive_mask) + ' | Unique: ' + (C.unique ? "YES" : "NO")
      + (C.best ? ' | Best: <strong>' + esc(C.best.key) + '</strong>' : '') + '</div>'
      + '<table><thead><tr><th>#</th><th>Rule Key</th><th>CRC</th><th>Poly</th><th>Init</th><th>Sent</th></tr></thead><tbody>'
      + (rows || '<tr><td colspan="6">No surviving hypotheses</td></tr>') + '</tbody></table>';
  }}
}})();
</script>
</body>
</html>
"""


# ------------------------------------------------------------------ Interactive REPL
def _split_command_line(line: str, *, posix: bool | None = None) -> list[str]:
    """Tokenize a REPL command line while preserving Windows backslash paths."""
    use_posix = (os.name != "nt") if posix is None else posix
    tokens = shlex.split(line, posix=use_posix)
    if not use_posix:
        cleaned: list[str] = []
        for tok in tokens:
            if len(tok) >= 2 and tok[0] == tok[-1] and tok[0] in ("'", '"'):
                cleaned.append(tok[1:-1])
            else:
                cleaned.append(tok)
        return cleaned
    return tokens


def _build_sim_stimulus(
    sig_kind: str,
    *,
    unit: int = 20,
    payload: str | None = None,
    rules_map: dict[int, Rule] | None = None,
    auto_learn: bool = False,
) -> tuple[list[int], dict[int, Rule]]:
    """Build ui[3:0] stimulus and default rule map for CLI/REPL race simulations."""
    rmap = dict(rules_map or {})
    if sig_kind == "uart":
        eff_payload = (
            payload
            if payload is not None
            else ("RACE-AUTO-LEARN-DEMO-0123456789!?" * 3 if auto_learn else "RACE-SIM-PAYLOAD!")
        )
        ui_stim = encode_do_uart_waveform(
            eff_payload.encode("utf-8"),
            bit_clocks=max(unit, 4),
            idle_before=max(unit * 2, 20),
            idle_after=max(unit * 2, 20),
            bit_index=0,
        )
        if not rmap and not auto_learn:
            rmap = parse_rule_specs([f"slot=0 clocks={max(unit, 4)} pins=data mode=single code=levels do=0x42"])
        return ui_stim, rmap
    if sig_kind in ("spi", "manchester", "rs485", "redundant"):
        ui_stim, _ = synthesize_demo_waveform(sig_kind, unit=unit)
        if not rmap and not auto_learn:
            if sig_kind == "spi":
                rmap = parse_rule_specs([f"slot=0 clocks={max(unit, 6)} pins=data,clock,frame mode=clocked msb do=0x21"])
            elif sig_kind == "manchester":
                rmap = parse_rule_specs([f"slot=0 clocks={max(unit, 6)} pins=data mode=single code=manchester sync=0xD5 do=0x32"])
            else:
                mode_s = "differential" if sig_kind == "rs485" else "redundant"
                rmap = parse_rule_specs([f"slot=0 clocks={max(unit, 6)} pins=data,data mode={mode_s} do=0x44"])
        return ui_stim, rmap
    raise ValueError(f"unknown simulation signal '{sig_kind}' (choose: uart, spi, manchester, rs485, redundant)")


class InteractiveSession:
    """Interactive command-line session for exploring DO captures and protocol learning."""

    def __init__(self, *, clk_hz: int = DEFAULT_CLK_HZ, out: TextIO | None = None):
        self.clk_hz = clk_hz
        self.out = out if out is not None else sys.stdout
        self.rules_map: dict[int, Rule] = {}
        self.decoded: DecodeResult | None = None
        self.analysis: TimelineAnalysis | None = None
        self.filtered: TimelineAnalysis | None = None
        self._active_filter: dict[str, Any] | None = None
        self.waveform: list[int] | None = None
        self.uo_waveform: list[int] | None = None
        self.verdict: LearnVerdict | None = None
        self.bridge_verdict: LearnVerdict | None = None
        self.learned_slot7: DecodedRuleEntry | None = None
        self.crc_result: CrcHuntResult | None = None

    def _emit(self, text: str) -> None:
        print(text, file=self.out)

    def execute(self, line: str) -> bool:
        """Execute one interactive command; return False to quit."""
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            return True
        try:
            parts = _split_command_line(stripped)
        except ValueError as exc:
            self._emit(f"error: {exc}")
            return True
        cmd, args = parts[0].lower(), parts[1:]

        if cmd in ("quit", "exit", "q"):
            return False

        if cmd in ("help", "?"):
            self._emit(
                "Commands:\n"
                "  demo [race|uart|spi|manchester|rs485|redundant|usb|silent]         load demo capture or signal\n"
                "  load <path> [fmt] [bit_clk] [bit_idx] [sig] [clk] [period]         load DO capture, UART trace, or VCD\n"
                "  rule <slot=... ...>                                                add a toolchain/rules.py slot annotation\n"
                "  rules                                                              list registered rule slots & words\n"
                "  rule-decode <w0> <w1> <w2> <w3> | --bytes <hex...>                 decode 4x16-bit words or 9-byte rules.s hex\n"
                "  summary                                                            show current DO analysis summary\n"
                "  streams                                                            show reassembled per-(slot, DO_ID) payload streams\n"
                "  timeline [width]                                                   render ASCII DO timeline\n"
                "  frame <idx>                                                        dissect a single DO frame's TLV bytes\n"
                "  frame-wave <idx>                                                   render uo[6] 8N1 bit-level waveform of frame\n"
                "  filter [lane=N slot=N do=X mode=M flag=F min_us=T max_us=T text=S | clear]  filter active DO frames\n"
                "  learn <kind|path> [unit|sig] [clk] [period]                        run Learner on demo signal or sample/VCD file\n"
                "  simulate [uart|spi|manchester|rs485|redundant] [unit=N] [baud=N] [bridge_to=N] [auto] [payload=S]\n"
                "                                                                     run assembled race.s (+ bridge.s) on Emu\n"
                "  vcd-info <path>                                                    list signals and time span in a VCD dump\n"
                "  vcd-export <output.vcd>                                            export current ui/uo waveform to IEEE 1364 VCD\n"
                "  crc [--hex] [--lsb] <frame> [frame ...]                            run 16-hypothesis CrcHunter on frames\n"
                "  wave [ui|uo] [start] [step] [width]                                render ASCII 4-pin waveform (ui or bridged uo)\n"
                "  html <output.html>                                                 write self-contained HTML report\n"
                "  json <output.json>                                                 write JSON telemetry summary\n"
                "  quit                                                               exit interactive mode"
            )
            return True

        try:
            if cmd == "demo":
                what = args[0].lower() if args else "race"
                if what == "race":
                    raw, rmap = synthesize_demo_capture()
                    self.rules_map.update(rmap)
                    self.decoded = decode_do_stream(raw)
                    self.analysis = analyze_frames(self.decoded, rules_map=self.rules_map, clk_hz=self.clk_hz)
                    self.filtered = self.analysis
                    self._active_filter = None
                    self.waveform, rest = synthesize_demo_waveform("spi", unit=16)
                    self.uo_waveform = None
                    self.bridge_verdict = None
                    self.learned_slot7 = None
                    self.verdict = analyze_waveform(self.waveform, rest=rest, clk_hz=self.clk_hz)
                    self._emit(f"Loaded demo race ({len(self.analysis.records)} frames) + SPI learning waveform.")
                else:
                    unit = int(args[1]) if len(args) > 1 else 16
                    self.waveform, rest = synthesize_demo_waveform(what, unit=unit)
                    self.uo_waveform = None
                    self.bridge_verdict = None
                    self.learned_slot7 = None
                    self.verdict = analyze_waveform(self.waveform, rest=rest, clk_hz=self.clk_hz)
                    self._emit(render_ascii_verdict(self.verdict, clk_hz=self.clk_hz))
                return True

            if cmd == "load":
                if not args:
                    self._emit("usage: load <path> [auto|bin|hex|json|uart|vcd] [bit_clocks|auto] [bit_index] [signal] [clock] [sample_period]")
                    return True
                fmt = args[1] if len(args) > 1 else "auto"
                bit_clocks: int | str = _parse_bit_clocks_arg(args[2]) if len(args) > 2 else 20
                bit_index = int(args[3]) if len(args) > 3 and args[3].lower() != "auto" else None
                signal_name = args[4] if len(args) > 4 and args[4].lower() != "auto" else None
                raw_clk = args[5] if len(args) > 5 else "auto"
                clock_name = None if raw_clk.lower() == "none" else raw_clk
                sample_period = int(args[6]) if len(args) > 6 else None
                self.decoded = load_capture(
                    args[0],
                    fmt=fmt,
                    bit_clocks=bit_clocks,
                    bit_index=bit_index,
                    signal=signal_name,
                    clock=clock_name,
                    sample_period=sample_period,
                )
                self.analysis = analyze_frames(self.decoded, rules_map=self.rules_map, clk_hz=self.clk_hz)
                self.filtered = self.analysis
                self._active_filter = None
                extra = f", {self.analysis.uart_framing_errors} UART framing err" if self.analysis.uart_framing_errors else ""
                self._emit(
                    f"Loaded {len(self.analysis.records)} frame(s) from {args[0]} "
                    f"({self.analysis.skipped} skipped B, {self.analysis.damaged} damaged{extra})."
                )
                return True

            if cmd == "rule":
                if not args:
                    self._emit("usage: rule slot=0 rate=115200 pins=data do=0x10")
                    return True
                slot, rule = parse_rule_spec(" ".join(args))
                if not 0 <= slot <= 7:
                    raise ValueError(f"slot {slot} out of range 0..7")
                rule.words()
                self.rules_map[slot] = rule
                if self.decoded is not None:
                    self.analysis = analyze_frames(self.decoded, rules_map=self.rules_map, clk_hz=self.clk_hz)
                    self.filtered = self.analysis.filter(**self._active_filter) if self._active_filter else self.analysis
                self._emit(f"Registered slot {slot}: {describe_rule(rule, clk_hz=self.clk_hz)}")
                return True

            if cmd == "rules":
                if not self.rules_map:
                    self._emit("No rules registered. Use 'rule slot=... ...' or 'demo'.")
                else:
                    for slot, rule in sorted(self.rules_map.items()):
                        words_hex = " ".join(f"{w:04X}" for w in rule.words())
                        self._emit(f"  slot {slot}: {words_hex}  |  {describe_rule(rule, clk_hz=self.clk_hz)}")
                return True

            if cmd == "rule-decode":
                if args and args[0] == "--bytes":
                    hex_joined = re.sub(r"\b0[xX]", "", " ".join(args[1:]))
                    hex_clean = re.sub(r"[\s,:\-_]+", "", hex_joined)
                    if not hex_clean or len(hex_clean) % 2 or re.search(r"[^0-9a-fA-F]", hex_clean):
                        raise ValueError("rule-decode --bytes requires valid hex byte pairs (multiples of 9 bytes)")
                    for r_slot, entry in decode_rule_bytes(bytes.fromhex(hex_clean), clk_hz=self.clk_hz):
                        self._emit(render_ascii_rule_words(entry, slot=r_slot, clk_hz=self.clk_hz))
                    return True
                if len(args) != 4:
                    self._emit("usage: rule-decode <w0> <w1> <w2> <w3> | --bytes <hex...>")
                    return True
                words = [int(tok, 16) if not tok.lower().startswith("0x") else int(tok, 0) for tok in args]
                entry = decode_rule_words(words, clk_hz=self.clk_hz)
                self._emit(render_ascii_rule_words(entry, clk_hz=self.clk_hz))
                return True

            if cmd == "summary":
                target = self.filtered or self.analysis
                if target is None:
                    self._emit("No capture loaded. Use 'load <path>' or 'demo'.")
                else:
                    self._emit(render_ascii_timeline(target, show_payload=False))
                return True

            if cmd == "streams":
                target = self.filtered or self.analysis
                if target is None:
                    self._emit("No capture loaded. Use 'load <path>' or 'demo'.")
                else:
                    w = int(args[0]) if args else 96
                    self._emit(render_ascii_streams(target, width=w))
                return True

            if cmd == "vcd-info":
                if not args:
                    self._emit("usage: vcd-info <path.vcd>")
                    return True
                with open(args[0], "r", encoding="utf-8-sig") as fh:
                    info = inspect_vcd_header(fh.read())
                self._emit(render_ascii_vcd_info(info, source=args[0]))
                return True

            if cmd == "vcd-export":
                if not args:
                    self._emit("usage: vcd-export <output.vcd>")
                    return True
                if not self.waveform:
                    self._emit("No waveform loaded. Use 'learn <kind>' or 'demo'.")
                    return True
                uo_seq = self.uo_waveform if (self.uo_waveform is not None and len(self.uo_waveform) == len(self.waveform)) else None
                vcd_text = write_vcd_waveform(self.waveform, uo_samples=uo_seq)
                with open(args[0], "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(vcd_text)
                self._emit(f"Wrote IEEE 1364 VCD waveform to {args[0]} ({len(self.waveform)} cycles).")
                return True

            if cmd == "timeline":
                target = self.filtered or self.analysis
                if target is None:
                    self._emit("No capture loaded. Use 'load <path>' or 'demo'.")
                else:
                    w = int(args[0]) if args else 96
                    self._emit(render_ascii_timeline(target, width=w))
                return True

            if cmd in ("frame", "frame-wave"):
                target = self.filtered or self.analysis
                if target is None or not args:
                    self._emit(f"usage: {cmd} <index>")
                    return True
                if not target.records:
                    self._emit("error: no frames available")
                    return True
                idx = int(args[0])
                if not 0 <= idx < len(target.records):
                    self._emit(f"error: frame index {idx} out of range 0..{len(target.records) - 1}")
                    return True
                if cmd == "frame-wave":
                    self._emit(render_ascii_do_waveform(target.records[idx]))
                else:
                    self._emit(render_ascii_frame_detail(target.records[idx]))
                return True

            if cmd == "filter":
                if self.analysis is None:
                    self._emit("No capture loaded.")
                    return True
                if not args or args[0].lower() == "clear":
                    self.filtered = self.analysis
                    self._active_filter = None
                    self._emit(f"Filter cleared ({len(self.filtered.records)} frames).")
                    return True
                kwargs: dict[str, Any] = {}
                for token in args:
                    k, sep, v = token.partition("=")
                    if not sep:
                        raise ValueError(f"expected key=value, got '{token}'")
                    k = k.lower()
                    if k in ("lane", "slot", "do_id", "min_us", "max_us"):
                        kwargs[k] = int(v, 0)
                    elif k == "do":
                        kwargs["do_id"] = int(v, 0)
                    elif k in ("mode", "flag"):
                        kwargs[k] = v.lower()
                    elif k in ("text", "payload"):
                        kwargs["payload_contains"] = v
                    else:
                        raise ValueError(f"unknown filter key '{k}'")
                self.filtered = self.analysis.filter(**kwargs)
                self._active_filter = kwargs
                self._emit(f"Filter matched {len(self.filtered.records)} / {len(self.analysis.records)} frame(s).")
                return True

            if cmd == "learn":
                target = args[0] if args else "uart"
                if os.path.isfile(target):
                    sig_name = args[1] if len(args) > 1 and args[1].lower() != "auto" else None
                    raw_clk = args[2] if len(args) > 2 else "auto"
                    clk_name = None if raw_clk.lower() == "none" else raw_clk
                    sample_period = int(args[3]) if len(args) > 3 else None
                    self.waveform = load_waveform_samples(
                        target,
                        signal=sig_name,
                        clock=clk_name,
                        sample_period=sample_period,
                    )
                    rest = None
                else:
                    unit = int(args[1]) if len(args) > 1 else 16
                    self.waveform, rest = synthesize_demo_waveform(target, unit=unit)
                self.uo_waveform = None
                self.bridge_verdict = None
                self.learned_slot7 = None
                self.verdict = analyze_waveform(self.waveform, rest=rest, clk_hz=self.clk_hz)
                self._emit(render_ascii_verdict(self.verdict, clk_hz=self.clk_hz))
                return True

            if cmd == "simulate":
                sig_kind = "uart"
                unit = 20
                baud_clocks = 20
                bridge_to: int | None = None
                auto_learn = False
                payload_str: str | None = None
                pos_idx = 0
                for tok in args:
                    if tok.lower() == "auto":
                        auto_learn = True
                        continue
                    k, sep, v = tok.partition("=")
                    if sep:
                        kl = k.lower()
                        if kl == "signal":
                            sig_kind = v.lower()
                        elif kl == "unit":
                            unit = int(v, 0)
                        elif kl in ("baud", "baud_clocks"):
                            baud_clocks = int(v, 0)
                        elif kl == "bridge_to":
                            bridge_to = int(v, 0)
                        elif kl == "payload":
                            payload_str = v
                        elif kl == "auto":
                            auto_learn = v.lower() in ("1", "true", "yes")
                        else:
                            raise ValueError(f"unknown simulate option '{k}'")
                    else:
                        if pos_idx == 0:
                            sig_kind = tok.lower()
                        elif pos_idx == 1:
                            unit = int(tok, 0)
                        elif pos_idx == 2:
                            baud_clocks = int(tok, 0)
                        else:
                            raise ValueError(f"unexpected simulate argument '{tok}'")
                        pos_idx += 1
                ui_stim, rmap = _build_sim_stimulus(
                    sig_kind,
                    unit=unit,
                    payload=payload_str,
                    rules_map=self.rules_map,
                    auto_learn=auto_learn,
                )
                sim = simulate_race_capture(
                    rmap,
                    ui_stim,
                    baud_clocks=baud_clocks,
                    auto_learn=auto_learn,
                    bridge_to=bridge_to,
                    clk_hz=self.clk_hz,
                )
                self.rules_map = dict(sim.rules_map)
                self.decoded = sim.uart_result.decoded
                self.analysis = sim.analysis
                self.filtered = sim.analysis
                self._active_filter = None
                self.waveform = sim.ui_samples
                self.uo_waveform = sim.uo_samples
                self.verdict = sim.verdict
                self.bridge_verdict = sim.bridge_verdict
                self.learned_slot7 = sim.learned_slot7
                extra_parts: list[str] = []
                if bridge_to is not None:
                    extra_parts.append(f"bridge_to=slot {bridge_to}")
                if auto_learn:
                    extra_parts.append("auto=slot 7 learned" if sim.learned_slot7 is not None else "auto")
                extra = f", {', '.join(extra_parts)}" if extra_parts else ""
                self._emit(
                    f"Simulated {sim.cycles_simulated} cycles ({sig_kind}{extra}): "
                    f"{len(sim.analysis.records)} DO frame(s), {sim.analysis.total_payload_bytes} payload B."
                )
                return True

            if cmd == "crc":
                hex_mode = False
                lsb_first = False
                frame_args: list[str] = []
                for tok in args:
                    if tok == "--hex":
                        hex_mode = True
                    elif tok == "--lsb":
                        lsb_first = True
                    else:
                        frame_args.append(tok)
                if not frame_args:
                    self._emit("usage: crc [--hex] [--lsb] <frame> [frame...]")
                    return True
                bit_frames = parse_crc_frame_tokens(frame_args, hex_mode=hex_mode, lsb_first=lsb_first)
                self.crc_result = analyze_crc_frames(bit_frames)
                self._emit(render_ascii_crc(self.crc_result))
                return True

            if cmd == "wave":
                channel = "ui"
                wave_args = list(args)
                if wave_args and wave_args[0].lower() in ("ui", "uo"):
                    channel = wave_args.pop(0).lower()
                if channel == "uo":
                    if not self.uo_waveform:
                        self._emit("No bridged uo[3:0] waveform loaded. Run 'simulate ... bridge_to=N' first.")
                        return True
                    target_wave = [u & 0xF for u in self.uo_waveform]
                    target_verdict = self.bridge_verdict
                    bus_name = "uo[3:0]"
                    pin_labels = (
                        [f"uo{i} [{ROLE_SHORT[target_verdict.roles[i]]}]" for i in range(4)]
                        if target_verdict is not None
                        else [f"uo{i}" for i in range(4)]
                    )
                    min_edge_cyc = 32
                else:
                    if not self.waveform:
                        self._emit("No waveform loaded. Use 'learn <kind>' or 'demo'.")
                        return True
                    target_wave = self.waveform
                    target_verdict = self.verdict
                    bus_name = "ui[3:0]"
                    pin_labels = None
                    min_edge_cyc = 0
                step = int(wave_args[1]) if len(wave_args) > 1 else 2
                width = int(wave_args[2]) if len(wave_args) > 2 else 72
                if len(wave_args) > 0:
                    start = int(wave_args[0])
                else:
                    start = max(_first_edge_cycle(target_wave, min_cycle=min_edge_cyc) - 4 * max(step, 1), 0)
                self._emit(
                    render_ascii_waveform(
                        target_wave,
                        verdict=target_verdict,
                        width=width,
                        start_cycle=start,
                        step=step,
                        pin_labels=pin_labels,
                        bus_name=bus_name,
                    )
                )
                return True

            if cmd == "html":
                if not args:
                    self._emit("usage: html <output.html>")
                    return True
                doc = render_html_report(
                    self.filtered or self.analysis,
                    waveform=self.waveform,
                    verdict=self.verdict,
                    bridge_waveform=self.uo_waveform if self.bridge_verdict is not None else None,
                    bridge_verdict=self.bridge_verdict,
                    crc_result=self.crc_result,
                    rules=self.rules_map or None,
                    extra_rule_entries={7: self.learned_slot7} if self.learned_slot7 is not None else None,
                    clk_hz=self.clk_hz,
                )
                with open(args[0], "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(doc)
                self._emit(f"Wrote self-contained HTML report to {args[0]} ({len(doc)} bytes).")
                return True

            if cmd == "json":
                if not args:
                    self._emit("usage: json <output.json>")
                    return True
                rules_list = [
                    {**decode_rule_words(rule_obj.words(), clk_hz=self.clk_hz).to_dict(), "slot": slot_idx}
                    for slot_idx, rule_obj in sorted(self.rules_map.items())
                ]
                payload = {
                    "analysis": (self.filtered or self.analysis).to_dict() if (self.filtered or self.analysis) else None,
                    "verdict": self.verdict.to_dict() if self.verdict else None,
                    "bridge_verdict": self.bridge_verdict.to_dict() if self.bridge_verdict else None,
                    "learned_slot7": self.learned_slot7.to_dict() if self.learned_slot7 else None,
                    "crc": self.crc_result.to_dict() if self.crc_result else None,
                    "rules": rules_list,
                }
                with open(args[0], "w", encoding="utf-8", newline="\n") as fh:
                    json.dump(payload, fh, indent=2)
                self._emit(f"Wrote JSON telemetry to {args[0]}.")
                return True

            self._emit(f"Unknown command '{cmd}'. Type 'help' for commands.")
        except (ValueError, OSError) as exc:
            self._emit(f"error: {exc}")
        return True

    def run(self, inp: TextIO | None = None) -> int:
        stream = inp if inp is not None else sys.stdin
        is_tty = hasattr(stream, "isatty") and stream.isatty()
        if is_tty:
            self._emit("Protocol & DO-Frame Visualizer REPL (type 'help' for commands, 'quit' to exit)")
        while True:
            if is_tty:
                self.out.write("proto-viz> ")
                self.out.flush()
            line = stream.readline()
            if not line:
                break
            if not self.execute(line):
                break
        return 0


# ------------------------------------------------------------------ CLI
def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="protocol_visualizer",
        description="Interactive protocol-learning and binary DO-frame waveform analyzer",
    )
    ap.add_argument("--clk", type=int, default=DEFAULT_CLK_HZ, help="core clock frequency in Hz (default %(default)s)")
    sub = ap.add_subparsers(dest="command")

    p_an = sub.add_parser("analyze", help="decode binary/hex/JSONL/UART/VCD DO frames and render ASCII/HTML timelines")
    p_an.add_argument("source", nargs="?", default="-", help="capture file or '-' for stdin")
    p_an.add_argument("--format", choices=("auto", "bin", "hex", "json", "uart", "vcd"), default="auto", help="input format")
    p_an.add_argument("--bit-clocks", default="20", help="clocks per UART bit for uart/vcd inputs, or 'auto' (default %(default)s)")
    p_an.add_argument("--bit-index", type=int, default=None, help="bit index 0..7 to extract from multi-bit uart/vcd samples")
    p_an.add_argument("--signal", default=None, help="VCD signal name to sample (default auto: uo_out/uo/uo6)")
    p_an.add_argument("--clock", default="auto", help="VCD clock signal name for rising-edge sampling (default auto; '' for none)")
    p_an.add_argument("--sample-period", type=int, default=None, help="uniform VCD tick period for resampling clockless VCDs")
    p_an.add_argument("--rule", action="append", default=[], help="toolchain/rules.py slot spec (repeatable)")
    p_an.add_argument("--lane", type=int, choices=(0, 1), default=None, help="filter to a single lane")
    p_an.add_argument("--slot", type=int, default=None, help="filter to a single slot (0..7)")
    p_an.add_argument("--do-id", type=lambda s: int(s, 0), default=None, help="filter to a single DO_ID (e.g. 0x10)")
    p_an.add_argument("--mode", choices=DO_MODES, default=None, help="filter by redundancy mode")
    p_an.add_argument("--flag", choices=FLAG_NAMES, default=None, help="filter to frames having a flag")
    p_an.add_argument("--search", default=None, help="filter frames whose hex or ASCII payload contains text")
    p_an.add_argument("--min-us", type=int, default=None, help="filter to frames with timestamp >= MIN_US")
    p_an.add_argument("--max-us", type=int, default=None, help="filter to frames with timestamp <= MAX_US")
    p_an.add_argument("--ui-wave", metavar="PATH", default=None, help="optional 4-pin ui[3:0] sample/VCD file to learn alongside DO frames")
    p_an.add_argument("--ui-signal", default=None, help="VCD signal name for ui[3:0] learning (reads --ui-wave or same VCD source)")
    p_an.add_argument("--bridge-wave", metavar="PATH", default=None, help="optional 4-pin uo[3:0] bridged output sample/VCD file to verify alongside DO frames")
    p_an.add_argument("--bridge-signal", default=None, help="VCD signal name for bridged uo[3:0] verification (reads --bridge-wave or same VCD source)")
    p_an.add_argument("--width", type=int, default=96, help="ASCII output width")
    p_an.add_argument("--frame", type=int, default=None, help="also print detailed TLV dissection of frame N")
    p_an.add_argument("--frame-wave", action="store_true", help="also print uo[6] 8N1 bit-level waveform for --frame N")
    p_an.add_argument("--streams", action="store_true", help="also print reassembled per-(slot, DO_ID) payload streams")
    p_an.add_argument("--html", metavar="PATH", help="write self-contained HTML report")
    p_an.add_argument("--json-out", metavar="PATH", help="write JSON telemetry summary")
    p_an.add_argument("--title", default="DO-Frame Protocol Timeline", help="HTML report title")

    p_ln = sub.add_parser("learn", help="run the hardware Learner on a 4-pin waveform and visualize it")
    p_ln.add_argument("source", nargs="?", help="VCD/JSON/CSV/text file of 4-bit ui[3:0] samples")
    p_ln.add_argument("--signal", default=None, help="VCD signal name to sample (default auto: ui_in/ui/pins)")
    p_ln.add_argument("--clock", default="auto", help="VCD clock signal name for rising-edge sampling (default auto; '' for none)")
    p_ln.add_argument("--sample-period", type=int, default=None, help="uniform VCD tick period for resampling clockless VCDs")
    p_ln.add_argument("--demo", choices=("uart", "spi", "manchester", "rs485", "redundant", "usb", "silent"), help="synthesize a demo waveform")
    p_ln.add_argument("--unit", type=int, default=16, help="clocks per symbol for --demo (default %(default)s)")
    p_ln.add_argument("--seed", type=int, default=7, help="RNG seed for --demo")
    p_ln.add_argument("--mask", type=int, default=0, help="4-bit learner pin mask (0=all four)")
    p_ln.add_argument("--stop-cycle", type=int, default=None, help="issue LEARN_STOP at this cycle")
    p_ln.add_argument("--start", type=int, default=None, help="first cycle for ASCII waveform (default: auto-seek first edge)")
    p_ln.add_argument("--step", type=int, default=2, help="clocks per ASCII waveform column")
    p_ln.add_argument("--width", type=int, default=72, help="ASCII waveform columns")
    p_ln.add_argument("--html", metavar="PATH", help="write self-contained HTML report")
    p_ln.add_argument("--json-out", metavar="PATH", help="write JSON learner verdict summary")
    p_ln.add_argument("--title", default="Protocol Learner Waveform Analysis", help="HTML report title")

    p_crc = sub.add_parser("crc", help="run the 16-hypothesis hardware CrcHunter on decoded frames")
    p_crc.add_argument("frames", nargs="+", help="frame bitstrings (0/1) or hex bytes with --hex")
    p_crc.add_argument("--hex", action="store_true", help="interpret frame arguments as hex bytes instead of bitstrings")
    p_crc.add_argument("--lsb", action="store_true", help="with --hex, feed each byte LSB-first instead of MSB-first")
    p_crc.add_argument("--html", metavar="PATH", help="write self-contained HTML report")
    p_crc.add_argument("--json-out", metavar="PATH", help="write JSON CRC hunter summary")
    p_crc.add_argument("--title", default="CRC Hunter Analysis", help="HTML report title")

    p_rd = sub.add_parser("rule-decode", help="decode four 16-bit rule dictionary words or 9-byte examples/rules.s records")
    p_rd.add_argument("words", nargs="+", help="four 16-bit hex words (e.g. 0c35 1006 8002 0000) or hex bytes with --bytes")
    p_rd.add_argument("--bytes", action="store_true", help="interpret arguments as 9-byte examples/rules.s hex payloads")
    p_rd.add_argument("--slot", type=int, default=None, help="optional slot number label (0..7, ignored with --bytes)")
    p_rd.add_argument("--json-out", metavar="PATH", help="write JSON decoded rule dictionary entry (or list with --bytes)")

    p_vi = sub.add_parser("vcd-info", help="inspect signals, widths, timescale, and time span of an IEEE 1364 VCD file")
    p_vi.add_argument("source", help="VCD file path or '-' for stdin")
    p_vi.add_argument("--json-out", metavar="PATH", help="write JSON VCD signal inventory")

    p_sim = sub.add_parser("simulate", help="run assembled examples/race.s (+ optional bridge.s) on Emu and analyze uo[6] + ui[3:0]")
    p_sim.add_argument("--rule", action="append", default=[], help="toolchain/rules.py slot spec (repeatable)")
    p_sim.add_argument("--signal", choices=("uart", "spi", "manchester", "rs485", "redundant"), default=None, help="built-in ui[3:0] traffic generator")
    p_sim.add_argument("--wave", metavar="PATH", default=None, help="VCD/JSON/CSV ui[3:0] sample file to drive into Emu")
    p_sim.add_argument("--vcd-signal", default=None, help="VCD signal selector when --wave is a VCD file")
    p_sim.add_argument("--clock", default="auto", help="VCD clock signal when --wave is a VCD file")
    p_sim.add_argument("--payload", default=None, help="ASCII payload for --signal uart (default auto-sized)")
    p_sim.add_argument("--unit", type=int, default=20, help="clocks per symbol for --signal generator (default %(default)s)")
    p_sim.add_argument("--baud-clocks", type=int, default=20, help="clocks per uo[6] DO UART bit (default %(default)s = 3 Mbaud)")
    p_sim.add_argument("--auto", action="store_true", help="enable RACE_AUTO hardware learner fallback on slot 7")
    p_sim.add_argument("--auto-do-id", type=lambda s: int(s, 0), default=0x70, help="DO_ID pre-seeded into slot 7 for --auto (default 0x70)")
    p_sim.add_argument("--bridge-to", type=int, default=None, help="run examples/bridge.s on thread 1 targeting slot N (0..7)")
    p_sim.add_argument("--tail-cycles", type=int, default=None, help="idle flush cycles after ui[3:0] stimulus (default auto)")
    p_sim.add_argument("--width", type=int, default=96, help="ASCII output width")
    p_sim.add_argument("--vcd-out", metavar="PATH", help="write full clk/ui_in/uo_out IEEE 1364 VCD dump")
    p_sim.add_argument("--html", metavar="PATH", help="write self-contained HTML report")
    p_sim.add_argument("--json-out", metavar="PATH", help="write JSON simulation telemetry")
    p_sim.add_argument("--title", default="Protocol ASIC Race Simulation", help="HTML report title")

    p_dm = sub.add_parser("demo", help="run a self-contained multi-protocol race + waveform demo")
    p_dm.add_argument("--signal", choices=("uart", "spi", "manchester", "rs485", "redundant", "usb"), default="spi")
    p_dm.add_argument("--unit", type=int, default=16, help="clocks per symbol for demo waveform")
    p_dm.add_argument("--width", type=int, default=96, help="ASCII output width")
    p_dm.add_argument("--html", metavar="PATH", help="write self-contained HTML report")
    p_dm.add_argument("--json-out", metavar="PATH", help="write JSON demo telemetry summary")
    p_dm.add_argument("--title", default="Protocol ASIC Demo Analysis", help="HTML report title")

    sub.add_parser("interactive", help="start the interactive protocol analyzer REPL")
    return ap


def main(argv: Sequence[str] | None = None) -> int:
    ap = build_arg_parser()
    args = ap.parse_args(argv)
    if args.command is None:
        ap.print_help()
        return 2

    try:
        if args.clk <= 0:
            raise ValueError("--clk must be positive")
        if args.command == "interactive":
            return InteractiveSession(clk_hz=args.clk).run()

        if args.command == "analyze":
            if args.frame_wave and args.frame is None:
                raise ValueError("--frame-wave requires --frame <index>")
            if args.ui_signal and args.ui_wave is None and args.source == "-":
                raise ValueError("--ui-signal with stdin requires --ui-wave <path>")
            if args.bridge_signal and args.bridge_wave is None and args.source == "-":
                raise ValueError("--bridge-signal with stdin requires --bridge-wave <path>")
            rmap = parse_rule_specs(args.rule)
            clk_arg = args.clock if args.clock != "" else None
            bit_clocks_arg = _parse_bit_clocks_arg(args.bit_clocks)
            decoded = load_capture(
                args.source,
                fmt=args.format,
                bit_clocks=bit_clocks_arg,
                bit_index=args.bit_index,
                signal=args.signal,
                clock=clk_arg,
                sample_period=args.sample_period,
            )
            analysis = analyze_frames(decoded, rules_map=rmap, clk_hz=args.clk)
            if any(
                v is not None
                for v in (args.lane, args.slot, args.do_id, args.mode, args.flag, args.search, args.min_us, args.max_us)
            ):
                analysis = analysis.filter(
                    lane=args.lane,
                    slot=args.slot,
                    do_id=args.do_id,
                    mode=args.mode,
                    flag=args.flag,
                    payload_contains=args.search,
                    min_us=args.min_us,
                    max_us=args.max_us,
                )
            ui_samples: list[int] | None = None
            ui_verdict: LearnVerdict | None = None
            if args.ui_wave or args.ui_signal:
                ui_src = args.ui_wave if args.ui_wave is not None else args.source
                if ui_src == "-":
                    raise ValueError("--ui-signal with stdin requires --ui-wave <path>")
                ui_samples = load_waveform_samples(
                    ui_src,
                    signal=args.ui_signal,
                    clock=clk_arg,
                    sample_period=args.sample_period,
                )
                ui_verdict = analyze_waveform(ui_samples, clk_hz=args.clk)
            bridge_samples: list[int] | None = None
            bridge_verdict: LearnVerdict | None = None
            if args.bridge_wave or args.bridge_signal:
                br_src = args.bridge_wave if args.bridge_wave is not None else args.source
                if br_src == "-":
                    raise ValueError("--bridge-signal with stdin requires --bridge-wave <path>")
                bridge_samples = load_waveform_samples(
                    br_src,
                    signal=args.bridge_signal,
                    clock=clk_arg,
                    sample_period=args.sample_period,
                )
                bridge_verdict = analyze_waveform(bridge_samples, clk_hz=args.clk)
            print(render_ascii_timeline(analysis, width=args.width))
            if args.streams:
                print()
                print(render_ascii_streams(analysis, width=args.width))
            if args.frame is not None:
                if not 0 <= args.frame < len(analysis.records):
                    raise ValueError(f"frame index {args.frame} out of range")
                print()
                print(render_ascii_frame_detail(analysis.records[args.frame]))
                if args.frame_wave:
                    print()
                    print(render_ascii_do_waveform(analysis.records[args.frame]))
            if ui_verdict is not None and ui_samples is not None:
                print()
                print(render_ascii_verdict(ui_verdict, clk_hz=args.clk))
                print()
                auto_start = max(_first_edge_cycle(ui_samples) - 8, 0)
                print(render_ascii_waveform(ui_samples, verdict=ui_verdict, width=min(args.width, 76), start_cycle=auto_start, step=2))
            if bridge_verdict is not None and bridge_samples is not None:
                print()
                print("Bridged Output uo[3:0]:")
                print(render_ascii_verdict(bridge_verdict, clk_hz=args.clk, pin_prefix="uo"))
                print()
                b_start = max(_first_edge_cycle(bridge_samples, min_cycle=32) - 8, 0)
                print(
                    render_ascii_waveform(
                        bridge_samples,
                        verdict=bridge_verdict,
                        width=min(args.width, 76),
                        start_cycle=b_start,
                        step=2,
                        pin_labels=[f"uo{i} [{ROLE_SHORT[bridge_verdict.roles[i]]}]" for i in range(4)],
                        bus_name="uo[3:0]",
                    )
                )
            if args.html:
                doc = render_html_report(
                    analysis,
                    waveform=ui_samples,
                    verdict=ui_verdict,
                    bridge_waveform=bridge_samples,
                    bridge_verdict=bridge_verdict,
                    title=args.title,
                    clk_hz=args.clk,
                )
                with open(args.html, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(doc)
            if args.json_out:
                out_obj = analysis.to_dict()
                if ui_verdict is not None:
                    out_obj["verdict"] = ui_verdict.to_dict()
                if bridge_verdict is not None:
                    out_obj["bridge_verdict"] = bridge_verdict.to_dict()
                with open(args.json_out, "w", encoding="utf-8", newline="\n") as fh:
                    json.dump(out_obj, fh, indent=2)
            return 0

        if args.command == "learn":
            if args.demo:
                samples, rest = synthesize_demo_waveform(args.demo, unit=args.unit, seed=args.seed)
            elif args.source:
                samples = load_waveform_samples(
                    args.source,
                    signal=args.signal,
                    clock=args.clock if args.clock != "" else None,
                    sample_period=args.sample_period,
                )
                rest = None
            else:
                raise ValueError("specify a sample file or --demo <kind>")
            verdict = analyze_waveform(
                samples,
                rest=rest,
                pin_mask=args.mask,
                stop_cycle=args.stop_cycle,
                clk_hz=args.clk,
            )
            print(render_ascii_verdict(verdict, clk_hz=args.clk))
            print()
            auto_start = max(_first_edge_cycle(samples) - 4 * max(args.step, 1), 0)
            start_cyc = args.start if args.start is not None else auto_start
            print(render_ascii_waveform(samples, verdict=verdict, width=args.width, start_cycle=start_cyc, step=args.step))
            if args.html:
                doc = render_html_report(waveform=samples, verdict=verdict, title=args.title, clk_hz=args.clk)
                with open(args.html, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(doc)
            if args.json_out:
                with open(args.json_out, "w", encoding="utf-8", newline="\n") as fh:
                    json.dump(verdict.to_dict(), fh, indent=2)
            return 0

        if args.command == "crc":
            bit_frames = parse_crc_frame_tokens(args.frames, hex_mode=args.hex, lsb_first=args.lsb)
            result = analyze_crc_frames(bit_frames)
            print(render_ascii_crc(result))
            if args.html:
                doc = render_html_report(crc_result=result, title=args.title, clk_hz=args.clk)
                with open(args.html, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(doc)
            if args.json_out:
                with open(args.json_out, "w", encoding="utf-8", newline="\n") as fh:
                    json.dump(result.to_dict(), fh, indent=2)
            return 0

        if args.command == "rule-decode":
            if args.bytes:
                hex_joined = re.sub(r"\b0[xX]", "", " ".join(args.words))
                hex_clean = re.sub(r"[\s,:\-_]+", "", hex_joined)
                if not hex_clean or len(hex_clean) % 2 or re.search(r"[^0-9a-fA-F]", hex_clean):
                    raise ValueError("--bytes requires valid hex byte pairs (multiples of 9 bytes)")
                decoded_rules = decode_rule_bytes(bytes.fromhex(hex_clean), clk_hz=args.clk)
                for idx_r, (r_slot, entry) in enumerate(decoded_rules):
                    if idx_r:
                        print()
                    print(render_ascii_rule_words(entry, slot=r_slot, clk_hz=args.clk))
                if args.json_out:
                    out_list = [{**entry.to_dict(), "slot": r_slot} for r_slot, entry in decoded_rules]
                    with open(args.json_out, "w", encoding="utf-8", newline="\n") as fh:
                        json.dump(out_list, fh, indent=2)
                return 0
            if len(args.words) != 4:
                raise ValueError(f"expected 4 16-bit rule words (or pass --bytes), got {len(args.words)}")
            if args.slot is not None and not 0 <= args.slot <= 7:
                raise ValueError(f"slot {args.slot} out of range 0..7")
            words = [int(w, 16) if not w.lower().startswith("0x") else int(w, 0) for w in args.words]
            entry = decode_rule_words(words, clk_hz=args.clk)
            print(render_ascii_rule_words(entry, slot=args.slot, clk_hz=args.clk))
            if args.json_out:
                with open(args.json_out, "w", encoding="utf-8", newline="\n") as fh:
                    json.dump(entry.to_dict(), fh, indent=2)
            return 0

        if args.command == "vcd-info":
            if args.source == "-":
                vcd_text = sys.stdin.read()
            else:
                with open(args.source, "r", encoding="utf-8-sig") as fh:
                    vcd_text = fh.read()
            info = inspect_vcd_header(vcd_text)
            print(render_ascii_vcd_info(info, source=args.source))
            if args.json_out:
                with open(args.json_out, "w", encoding="utf-8", newline="\n") as fh:
                    json.dump(info.to_dict(), fh, indent=2)
            return 0

        if args.command == "simulate":
            rmap = parse_rule_specs(args.rule)
            if args.wave:
                clk_arg = args.clock if args.clock != "" else None
                ui_stim = load_waveform_samples(args.wave, signal=args.vcd_signal, clock=clk_arg)
            else:
                sig_kind = args.signal or "uart"
                ui_stim, rmap = _build_sim_stimulus(
                    sig_kind,
                    unit=args.unit,
                    payload=args.payload,
                    rules_map=rmap,
                    auto_learn=args.auto,
                )
            sim = simulate_race_capture(
                rmap,
                ui_stim,
                baud_clocks=args.baud_clocks,
                auto_learn=args.auto,
                auto_do_id=args.auto_do_id,
                bridge_to=args.bridge_to,
                tail_cycles=args.tail_cycles,
                clk_hz=args.clk,
            )
            print(render_ascii_timeline(sim.analysis, width=args.width))
            if sim.analysis.streams:
                print()
                print(render_ascii_streams(sim.analysis, width=args.width))
            print()
            print(render_ascii_verdict(sim.verdict, clk_hz=args.clk))
            if sim.learned_slot7 is not None:
                print()
                print(render_ascii_rule_words(sim.learned_slot7, slot=7, clk_hz=args.clk))
            if sim.bridge_verdict is not None:
                print()
                print(f"Bridged Output uo[3:0] (slot {sim.bridge_to}):")
                print(render_ascii_verdict(sim.bridge_verdict, clk_hz=args.clk, pin_prefix="uo"))
                uo_low = [u & 0xF for u in sim.uo_samples]
                b_start = max(_first_edge_cycle(uo_low, min_cycle=32) - 8, 0)
                print()
                print(
                    render_ascii_waveform(
                        uo_low,
                        verdict=sim.bridge_verdict,
                        width=min(args.width, 76),
                        start_cycle=b_start,
                        step=2,
                        pin_labels=[f"uo{i} [{ROLE_SHORT[sim.bridge_verdict.roles[i]]}]" for i in range(4)],
                        bus_name="uo[3:0]",
                    )
                )
            if args.vcd_out:
                with open(args.vcd_out, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(write_vcd_waveform(sim.ui_samples, uo_samples=sim.uo_samples))
            if args.html:
                doc = render_html_report(
                    sim.analysis,
                    waveform=sim.ui_samples,
                    verdict=sim.verdict,
                    bridge_waveform=sim.uo_samples if sim.bridge_verdict is not None else None,
                    bridge_verdict=sim.bridge_verdict,
                    extra_rule_entries={7: sim.learned_slot7} if sim.learned_slot7 is not None else None,
                    title=args.title,
                    clk_hz=args.clk,
                )
                with open(args.html, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(doc)
            if args.json_out:
                out_obj = {
                    "cycles_simulated": sim.cycles_simulated,
                    "baud_clocks": sim.baud_clocks,
                    "bridge_to": sim.bridge_to,
                    "auto_learn": sim.auto_learn,
                    "analysis": sim.analysis.to_dict(),
                    "verdict": sim.verdict.to_dict(),
                    "bridge_verdict": sim.bridge_verdict.to_dict() if sim.bridge_verdict is not None else None,
                    "learned_slot7": sim.learned_slot7.to_dict() if sim.learned_slot7 is not None else None,
                }
                with open(args.json_out, "w", encoding="utf-8", newline="\n") as fh:
                    json.dump(out_obj, fh, indent=2)
            return 0

        if args.command == "demo":
            raw, rmap = synthesize_demo_capture()
            decoded = decode_do_stream(raw)
            analysis = analyze_frames(decoded, rules_map=rmap, clk_hz=args.clk)
            samples, rest = synthesize_demo_waveform(args.signal, unit=args.unit)
            verdict = analyze_waveform(samples, rest=rest, clk_hz=args.clk)
            print(render_ascii_timeline(analysis, width=args.width))
            print()
            print(render_ascii_verdict(verdict, clk_hz=args.clk))
            print()
            auto_start = max(_first_edge_cycle(samples) - 8, 0)
            print(render_ascii_waveform(samples, verdict=verdict, width=min(args.width, 76), start_cycle=auto_start, step=2))
            if args.html:
                doc = render_html_report(analysis, waveform=samples, verdict=verdict, title=args.title, clk_hz=args.clk)
                with open(args.html, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(doc)
            if args.json_out:
                rules_list = [
                    {**decode_rule_words(rule_obj.words(), clk_hz=args.clk).to_dict(), "slot": slot_idx}
                    for slot_idx, rule_obj in sorted(rmap.items())
                ]
                with open(args.json_out, "w", encoding="utf-8", newline="\n") as fh:
                    json.dump({"analysis": analysis.to_dict(), "verdict": verdict.to_dict(), "rules": rules_list}, fh, indent=2)
            return 0
    except (ValueError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
