#!/usr/bin/env python3
"""Declarative Protocol Spec-to-Microcode Compiler for the pin-protocol ASIC.

Takes a concise YAML or JSON timing and framing specification for an arbitrary
serial protocol, solves exact Bresenham N/D parameters and 8-rule Dictionary
encoding, synthesizes VLIW assembly for toolchain/asm.py, and validates the
compiled microcode cycle-by-cycle on model/emu_model.py.

Usage:
    python3 toolchain/spec_compiler.py examples/ws2812b_spec.json
    python3 toolchain/spec_compiler.py spec.yaml --asm-out out.s --hex-out out.hex
    python3 toolchain/spec_compiler.py spec.json --json
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from fractions import Fraction
import json
import math
import os
import re
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
for _p in (_HERE, os.path.join(_ROOT, "model")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import asm  # noqa: E402
import emu_model  # noqa: E402
import isa  # noqa: E402
import rules as rule_mod  # noqa: E402

try:
    import yaml as _yaml
except ImportError:  # pragma: no cover - fallback parser handles simple YAML
    _yaml = None

DEFAULT_CLK = rule_mod.CLK  # 60_000_000 Hz
HOST_RESERVED_IN = {"ui5", "ui6", "ui7"}
HOST_RESERVED_OUT = {"uo7"}
PROTOCOLS = {"pulse_width", "uart", "clocked", "spi", "manchester", "nrzi", "usb"}
PIN_RE = re.compile(r"^(ui|uo|uio)([0-7])$")

# Supported hardware CRC rules (matching toolchain/rules.py and docs/ISA.md)
CRC_TABLE = {
    "crc5": (0x14, 5),
    "crc8": (0xE0, 8),
    "crc15": (0x4CD1, 15),
    "crc16": (0x8408, 16),
}


class SpecError(ValueError):
    """Raised when a protocol specification is malformed or unrealizable."""


@dataclass(frozen=True)
class BresenhamSolution:
    n: int
    d: int
    target_clocks: Fraction
    actual_clocks: Fraction
    error_clocks: Fraction
    error_ppm: float
    max_jitter_clocks: float
    exact: bool

    def to_dict(self):
        return {
            "n": self.n,
            "d": self.d,
            "target_clocks": float(self.target_clocks),
            "target_ratio": f"{self.target_clocks.numerator}/{self.target_clocks.denominator}",
            "actual_clocks": float(self.actual_clocks),
            "actual_ratio": f"{self.d}/{self.n}",
            "error_clocks": float(self.error_clocks),
            "error_ppm": round(self.error_ppm, 6),
            "max_jitter_clocks": round(self.max_jitter_clocks, 6),
            "exact": self.exact,
        }


@dataclass(frozen=True)
class PulseWidthPlan:
    tx_pll: BresenhamSolution
    rx_pll: BresenhamSolution
    k1: int
    k2: int
    k3: int
    total_ticks_per_bit: int
    reset_ticks: int
    compact: bool
    invert_bits: bool
    realized_ns: dict
    max_error_ns: float
    tolerance_ns: float

    def to_dict(self):
        return {
            "tx_pll": self.tx_pll.to_dict(),
            "rx_pll": self.rx_pll.to_dict(),
            "phase_ticks": {"k1": self.k1, "k2": self.k2, "k3": self.k3},
            "total_ticks_per_bit": self.total_ticks_per_bit,
            "reset_ticks": self.reset_ticks,
            "compact": self.compact,
            "invert_bits": self.invert_bits,
            "realized_ns": {k: round(v, 4) for k, v in self.realized_ns.items()},
            "max_error_ns": round(self.max_error_ns, 4),
            "tolerance_ns": round(self.tolerance_ns, 4),
        }


@dataclass(frozen=True)
class CrcSpec:
    name: str
    poly: int
    width: int
    init_ones: bool
    invert: bool
    init_value: int
    residue: int
    rule_str: str

    def to_dict(self):
        return {
            "name": self.name,
            "poly": f"0x{self.poly:x}",
            "width": self.width,
            "init_ones": self.init_ones,
            "invert": self.invert,
            "init_value": f"0x{self.init_value:x}",
            "residue": f"0x{self.residue:x}",
            "rule_str": self.rule_str,
        }


@dataclass(frozen=True)
class DictionaryEncoding:
    slot: int
    do_id: int
    words: list
    hex_words: list
    loader_bytes: bytes
    replace_bytes: bytes
    rules_map: dict
    hw_regs: dict
    pll: BresenhamSolution
    race_compatible: bool

    def to_dict(self):
        return {
            "slot": self.slot,
            "do_id": self.do_id,
            "words": self.words,
            "hex_words": self.hex_words,
            "loader_bytes_hex": self.loader_bytes.hex(" "),
            "replace_bytes_hex": self.replace_bytes.hex(" "),
            "rules": self.rules_map,
            "hw_regs": {k: f"0x{v:04x}" for k, v in self.hw_regs.items()},
            "pll": self.pll.to_dict(),
            "race_compatible": self.race_compatible,
        }


@dataclass
class ValidationReport:
    passed: bool
    cycles: int
    t0_instructions: int
    t1_instructions: int
    imem_depth: int
    fits_imem: bool
    sent_bytes: list
    received_bytes: list
    payload_match: bool
    dictionary_verified: bool
    errors: list = field(default_factory=list)
    timing_measurements: dict = field(default_factory=dict)
    flags: dict = field(default_factory=dict)

    def to_dict(self):
        return {
            "passed": self.passed,
            "cycles": self.cycles,
            "t0_instructions": self.t0_instructions,
            "t1_instructions": self.t1_instructions,
            "imem_depth": self.imem_depth,
            "fits_imem": self.fits_imem,
            "sent_hex": bytes(self.sent_bytes).hex(),
            "received_hex": bytes(self.received_bytes).hex(),
            "payload_match": self.payload_match,
            "dictionary_verified": self.dictionary_verified,
            "errors": list(self.errors),
            "timing_measurements": self.timing_measurements,
            "flags": self.flags,
        }


@dataclass
class ProtocolSpec:
    name: str
    description: str
    protocol: str  # pulse_width, uart, clocked, manchester, nrzi, usb
    clock_hz: int
    timing: dict
    framing: dict
    pins: dict
    dictionary: dict
    validation: dict
    crc: CrcSpec | None = None


@dataclass
class CompiledProtocol:
    spec: ProtocolSpec
    tx_pll: BresenhamSolution
    rx_pll: BresenhamSolution
    pulse_width_plan: PulseWidthPlan | None
    dictionary: DictionaryEncoding
    assembly: str
    program: asm.Program
    hex_image: str
    listing: str
    validation: ValidationReport | None = None

    def to_dict(self):
        out = {
            "name": self.spec.name,
            "description": self.spec.description,
            "protocol": self.spec.protocol,
            "clock_hz": self.spec.clock_hz,
            "tx_pll": self.tx_pll.to_dict(),
            "rx_pll": self.rx_pll.to_dict(),
            "pulse_width_plan": self.pulse_width_plan.to_dict() if self.pulse_width_plan else None,
            "crc": self.spec.crc.to_dict() if self.spec.crc else None,
            "dictionary": self.dictionary.to_dict(),
            "instructions": {
                "thread_0": len(self.program.words[0]),
                "thread_1": len(self.program.words[1]),
            },
            "assembly": self.assembly,
        }
        if self.validation is not None:
            out["validation"] = self.validation.to_dict()
        return out


# ------------------------------------------------------------------ YAML/JSON loading
def _strip_yaml_comment(line):
    """Strip an unquoted '#' comment from a single YAML line."""
    in_single = False
    in_double = False
    for i, ch in enumerate(line):
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "#" and not in_single and not in_double:
            return line[:i]
    return line


def _parse_simple_yaml(text):
    """Minimal pure-Python YAML subset parser used only if PyYAML is unavailable."""
    lines = []
    for raw in text.splitlines():
        stripped = _strip_yaml_comment(raw).rstrip()
        if stripped.strip():
            indent = len(raw) - len(raw.lstrip(" "))
            lines.append((indent, stripped.strip()))

    def parse_scalar(val):
        v = val.strip()
        if v == "{}":
            return {}
        if v.startswith("[") and v.endswith("]"):
            inner = v[1:-1].strip()
            return [parse_scalar(x) for x in inner.split(",")] if inner else []
        if (v.startswith('"') and v.endswith('"')) or (v.startswith("'") and v.endswith("'")):
            return v[1:-1]
        low = v.lower()
        if low in ("true", "yes"):
            return True
        if low in ("false", "no"):
            return False
        if low in ("null", "none", "~"):
            return None
        try:
            return int(v, 0)
        except ValueError:
            pass
        try:
            return float(v)
        except ValueError:
            return v

    def parse_block(idx, base_indent):
        if idx >= len(lines):
            return {}, idx
        if lines[idx][1].startswith("- "):
            arr = []
            while idx < len(lines) and lines[idx][0] == base_indent and lines[idx][1].startswith("- "):
                arr.append(parse_scalar(lines[idx][1][2:]))
                idx += 1
            return arr, idx
        obj = {}
        while idx < len(lines) and lines[idx][0] >= base_indent:
            ind, content = lines[idx]
            if ind > base_indent:
                raise SpecError(f"unexpected YAML indentation at '{content}'")
            key, sep, rest = content.partition(":")
            if not sep:
                raise SpecError(f"invalid YAML line '{content}'")
            key = key.strip()
            rest = rest.strip()
            idx += 1
            if rest:
                obj[key] = parse_scalar(rest)
            elif idx < len(lines) and lines[idx][0] > base_indent:
                val, idx = parse_block(idx, lines[idx][0])
                obj[key] = val
            else:
                obj[key] = None
        return obj, idx

    data, _ = parse_block(0, lines[0][0] if lines else 0)
    return data


def parse_spec_text(text, fmt="auto"):
    """Parse JSON or YAML text into a raw dict."""
    if fmt == "json":
        try:
            data = json.loads(text)
        except json.JSONDecodeError as e:
            raise SpecError(f"invalid JSON: {e}") from None
    elif fmt in ("yaml", "yml"):
        if _yaml is not None:
            try:
                data = _yaml.safe_load(text)
            except Exception as e:
                raise SpecError(f"invalid YAML: {e}") from None
        else:
            data = _parse_simple_yaml(text)
    else:
        try:
            data = json.loads(text)
        except json.JSONDecodeError:
            if _yaml is not None:
                try:
                    data = _yaml.safe_load(text)
                except Exception as e:
                    raise SpecError(f"could not parse specification as JSON or YAML: {e}") from None
            else:
                data = _parse_simple_yaml(text)
    if not isinstance(data, dict):
        raise SpecError("protocol specification root must be a mapping/object")
    return data


def load_spec_file(path):
    """Load a YAML or JSON specification from disk."""
    ext = os.path.splitext(path)[1].lower().lstrip(".")
    fmt = ext if ext in ("json", "yaml", "yml") else "auto"
    with open(path, encoding="utf-8") as f:
        return parse_spec_text(f.read(), fmt=fmt)


# ------------------------------------------------------------------ validation & normalization
def _check_pin(name, direction, allow_host_reserved=False):
    if not isinstance(name, str):
        raise SpecError(f"pin must be a string, got {name!r}")
    m = PIN_RE.fullmatch(name.strip().lower())
    if not m:
        raise SpecError(f"invalid pin '{name}'; expected ui0..7, uo0..7, or uio0..7")
    bank, idx = m[1], int(m[2])
    pin = f"{bank}{idx}"
    if direction == "in" and bank == "uo":
        raise SpecError(f"pin '{pin}' is an output-only pin and cannot be used as input")
    if direction == "out" and bank == "ui":
        raise SpecError(f"pin '{pin}' is an input-only pin and cannot be used as output")
    if not allow_host_reserved:
        if direction == "in" and pin in HOST_RESERVED_IN:
            raise SpecError(f"pin '{pin}' is reserved for the host SPI interface (ui5..ui7)")
        if direction == "out" and pin in HOST_RESERVED_OUT:
            raise SpecError(f"pin '{pin}' is reserved for the host SPI interface (uo7)")
    return pin


def _pin_code(pin_str):
    bank, idx = PIN_RE.fullmatch(pin_str).groups()
    return (8 if bank == "uio" else 0) + int(idx)


def _parse_crc_spec(raw):
    if not raw:
        return None
    if isinstance(raw, str):
        text = raw.strip().lower()
        parts = text.split("+")
        name, mods = parts[0], set(parts[1:])
        if name not in CRC_TABLE or mods - {"ones", "inv"}:
            raise SpecError(f"unsupported CRC '{raw}'; expected crc5|crc8|crc15|crc16 with optional +ones/+inv")
        poly, width = CRC_TABLE[name]
        init_ones = "ones" in mods
        invert = "inv" in mods
        init_val = emu_model.width_mask(poly) if init_ones else 0
        residue = emu_model.CrcHunter.left_over(poly) if invert else 0
        rule_str = name + ("+ones" if init_ones else "") + ("+inv" if invert else "")
        return CrcSpec(name, poly, width, init_ones, invert, init_val, residue, rule_str)
    raise SpecError(f"crc specification must be a string, got {raw!r}")


def _require_mapping(raw, key):
    val = raw.get(key)
    if val is None:
        return {}
    if not isinstance(val, dict):
        raise SpecError(f"'{key}' section must be a mapping/object, got {type(val).__name__}")
    return dict(val)


def _to_int(val, what):
    if isinstance(val, bool):
        raise SpecError(f"{what} must be an integer, got boolean {val!r}")
    if isinstance(val, int):
        return val
    if isinstance(val, str):
        try:
            return int(val.strip(), 0)
        except ValueError:
            pass
    raise SpecError(f"{what} must be an integer, got {val!r}")


def _to_float(val, what):
    if isinstance(val, bool) or not isinstance(val, (int, float, str, Fraction)):
        raise SpecError(f"{what} must be numeric, got {val!r}")
    try:
        out = float(val)
    except ValueError:
        raise SpecError(f"invalid {what} '{val}'") from None
    if not math.isfinite(out):
        raise SpecError(f"{what} must be finite, got {val!r}")
    return out


def _to_fraction(val, what):
    if isinstance(val, bool) or not isinstance(val, (int, float, str, Fraction)):
        raise SpecError(f"{what} must be numeric, got {val!r}")
    try:
        frac = Fraction(str(val)) if isinstance(val, float) else Fraction(val)
    except (ValueError, ZeroDivisionError) as e:
        raise SpecError(f"invalid {what} '{val}': {e}") from None
    if frac <= 0:
        raise SpecError(f"{what} must be positive, got {val}")
    return frac


def _to_nonneg_fraction(val, what):
    if isinstance(val, bool) or not isinstance(val, (int, float, str, Fraction)):
        raise SpecError(f"{what} must be numeric, got {val!r}")
    try:
        frac = Fraction(str(val)) if isinstance(val, float) else Fraction(val)
    except (ValueError, ZeroDivisionError) as e:
        raise SpecError(f"invalid {what} '{val}': {e}") from None
    if frac < 0:
        raise SpecError(f"{what} cannot be negative, got {val}")
    return frac


def normalize_spec(raw):
    """Validate and normalize a raw dict into a ProtocolSpec."""
    if not isinstance(raw, dict):
        raise SpecError("spec must be a dict")

    name = str(raw.get("name") or "custom_protocol").strip()
    description = str(raw.get("description") or f"Declarative {name} protocol")
    proto_raw = str(raw.get("protocol") or "").strip().lower()
    if proto_raw not in PROTOCOLS:
        raise SpecError(f"unsupported protocol '{proto_raw}'; expected one of {sorted(PROTOCOLS)}")
    protocol = "clocked" if proto_raw == "spi" else proto_raw

    clock_hz = _to_int(raw.get("clock_hz", DEFAULT_CLK), "clock_hz")
    if clock_hz <= 0:
        raise SpecError(f"clock_hz must be positive, got {clock_hz}")

    timing_in = _require_mapping(raw, "timing")
    framing_in = _require_mapping(raw, "framing")
    pins_in = _require_mapping(raw, "pins")
    dict_in = _require_mapping(raw, "dictionary")
    val_in = _require_mapping(raw, "validation")

    # Normalize framing
    bits_per_word = _to_int(framing_in.get("bits_per_word", 8), "framing.bits_per_word")
    if not 1 <= bits_per_word <= 16:
        raise SpecError(f"bits_per_word must be 1..16, got {bits_per_word}")

    default_order = "msb" if protocol in ("pulse_width", "clocked") else "lsb"
    bit_order = str(framing_in.get("bit_order", default_order)).strip().lower()
    if bit_order not in ("msb", "lsb"):
        raise SpecError(f"bit_order must be 'msb' or 'lsb', got '{bit_order}'")

    default_idle = 1 if protocol in ("uart", "nrzi", "usb") else 0
    idle_level = _to_int(framing_in.get("idle_level", default_idle), "framing.idle_level")
    if idle_level not in (0, 1):
        raise SpecError(f"idle_level must be 0 or 1, got {idle_level}")

    default_lc = {
        "pulse_width": "levels",
        "uart": "levels",
        "clocked": "levels",
        "manchester": "manchester",
        "nrzi": "nrzi",
        "usb": "usb",
    }[protocol]
    line_code = str(framing_in.get("line_code", default_lc)).strip().lower()
    if line_code not in rule_mod.CODES:
        raise SpecError(f"unsupported line_code '{line_code}'; expected one of {sorted(rule_mod.CODES)}")
    if line_code != default_lc:
        raise SpecError(f"protocol '{protocol}' requires line_code='{default_lc}', got '{line_code}'")

    differential = bool(framing_in.get("differential", False))
    if differential and protocol == "clocked":
        raise SpecError("clocked protocol does not support differential mode")
    if protocol == "manchester":
        default_sync = 0x2A if idle_level == 1 else 0xD5
    elif protocol in ("nrzi", "usb"):
        default_sync = 0x80
    else:
        default_sync = 0
    sync_header = _to_int(framing_in.get("sync_header", default_sync), "framing.sync_header")
    if not 0 <= sync_header <= 255:
        raise SpecError(f"sync_header must be 0..255, got {sync_header}")
    if protocol in ("nrzi", "usb") and sync_header == 0xFF:
        raise SpecError(f"{protocol} sync_header cannot be 0xFF (contains no transitions)")
    if protocol == "manchester" and sync_header == (0xFF if idle_level == 1 else 0x00):
        raise SpecError(
            f"manchester sync_header cannot be 0x{sync_header:02x} (conflicts with idle_level={idle_level} line)"
        )

    crc = _parse_crc_spec(framing_in.get("crc", ""))
    if crc is not None and protocol in ("pulse_width", "uart"):
        raise SpecError(
            f"protocol '{protocol}' does not support framed CRC '{crc.rule_str}'"
            + (" (use framing.parity for UART parity)" if protocol == "uart" else "")
        )
    words_per_frame = framing_in.get("words_per_frame")
    if words_per_frame is not None:
        words_per_frame = _to_int(words_per_frame, "framing.words_per_frame")
        if not 1 <= words_per_frame <= 0xFFFF:
            raise SpecError(f"words_per_frame must be 1..65535, got {words_per_frame}")

    framing = {
        "bits_per_word": bits_per_word,
        "bit_order": bit_order,
        "msb": bit_order == "msb",
        "idle_level": idle_level,
        "line_code": line_code,
        "differential": differential,
        "sync_header": sync_header,
        "words_per_frame": words_per_frame,
        "stop_bits": _to_int(framing_in.get("stop_bits", 1), "framing.stop_bits"),
        "parity": str(framing_in.get("parity", "none")).strip().lower(),
        "preamble_bits": _to_int(framing_in.get("preamble_bits", 16), "framing.preamble_bits"),
        "eof_idle_symbols": _to_int(framing_in.get("eof_idle_symbols", 8), "framing.eof_idle_symbols"),
    }
    if framing["stop_bits"] not in (1, 2):
        raise SpecError(f"stop_bits must be 1 or 2, got {framing['stop_bits']}")
    if framing["parity"] not in ("none", "even", "odd"):
        raise SpecError(f"parity must be 'none', 'even', or 'odd', got '{framing['parity']}'")
    if protocol == "uart" and framing["bits_per_word"] < 5:
        raise SpecError("uart bits_per_word must be 5..16")
    if protocol == "manchester":
        if not 1 <= framing["preamble_bits"] <= 64:
            raise SpecError(f"manchester preamble_bits must be 1..64, got {framing['preamble_bits']}")
        if not 3 <= framing["eof_idle_symbols"] <= 0xFFFF:
            raise SpecError(f"manchester eof_idle_symbols must be 3..65535, got {framing['eof_idle_symbols']}")
        first_pre = 0 if idle_level == 1 else 1
        preamble_seq = [first_pre ^ (i & 1) for i in range(framing["preamble_bits"])]
        sync_bits = [(sync_header >> (7 - i if framing["msb"] else i)) & 1 for i in range(8)]
        prefix = [idle_level] * 8 + preamble_seq + sync_bits[:-1]
        if any(prefix[i : i + 8] == sync_bits for i in range(len(prefix) - 7)):
            raise SpecError(
                f"manchester sync_header 0x{sync_header:02x} collides with idle/preamble bit stream "
                f"(bit_order='{bit_order}', preamble_bits={framing['preamble_bits']}, idle_level={idle_level})"
            )

    # Normalize timing
    timing = dict(timing_in)
    if protocol == "pulse_width":
        if "t0h_ns" not in timing or "t1h_ns" not in timing:
            raise SpecError("pulse_width timing requires 't0h_ns' and 't1h_ns'")
        t0h_ns = _to_fraction(timing["t0h_ns"], "t0h_ns")
        t1h_ns = _to_fraction(timing["t1h_ns"], "t1h_ns")
        if t0h_ns == t1h_ns:
            raise SpecError("pulse_width t0h_ns and t1h_ns must differ")
        if "t0l_ns" in timing and "t1l_ns" in timing:
            t0l_ns = _to_fraction(timing["t0l_ns"], "t0l_ns")
            t1l_ns = _to_fraction(timing["t1l_ns"], "t1l_ns")
            bit_period_ns = t0h_ns + t0l_ns
            if bit_period_ns != t1h_ns + t1l_ns:
                raise SpecError(
                    f"pulse_width bit 0 period ({float(bit_period_ns)} ns) != bit 1 period ({float(t1h_ns + t1l_ns)} ns)"
                )
        elif "bit_period_ns" in timing:
            bit_period_ns = _to_fraction(timing["bit_period_ns"], "bit_period_ns")
            t0l_ns = bit_period_ns - t0h_ns
            t1l_ns = bit_period_ns - t1h_ns
        elif "bit_rate_hz" in timing:
            bit_rate_hz = _to_fraction(timing["bit_rate_hz"], "bit_rate_hz")
            bit_period_ns = Fraction(1_000_000_000) / bit_rate_hz
            t0l_ns = bit_period_ns - t0h_ns
            t1l_ns = bit_period_ns - t1h_ns
        else:
            raise SpecError("pulse_width timing requires t0l_ns/t1l_ns, bit_period_ns, or bit_rate_hz")
        if t0l_ns <= 0 or t1l_ns <= 0:
            raise SpecError("pulse_width low durations t0l_ns and t1l_ns must be positive")
        if "bit_period_ns" in timing:
            declared = _to_fraction(timing["bit_period_ns"], "bit_period_ns")
            if declared != bit_period_ns:
                raise SpecError(f"bit_period_ns ({float(declared)}) conflicts with t0h+t0l ({float(bit_period_ns)})")
        if "bit_rate_hz" in timing:
            declared_rate = _to_fraction(timing["bit_rate_hz"], "bit_rate_hz")
            expected_period = Fraction(1_000_000_000) / declared_rate
            if abs(expected_period - bit_period_ns) > Fraction(1, 1000):
                raise SpecError("bit_rate_hz conflicts with bit_period_ns / t0h+t0l")
        min_gap = min(t0h_ns, t1h_ns, abs(t1h_ns - t0h_ns), t0l_ns, t1l_ns)
        tol_ns = _to_fraction(timing["tolerance_ns"], "tolerance_ns") if "tolerance_ns" in timing else min_gap / 2
        has_rns = "reset_ns" in timing and timing["reset_ns"] is not None
        has_rus = "reset_us" in timing and timing["reset_us"] is not None
        rns = _to_nonneg_fraction(timing["reset_ns"], "reset_ns") if has_rns else None
        rus_ns = _to_nonneg_fraction(timing["reset_us"], "reset_us") * 1000 if has_rus else None
        if rns is not None and rus_ns is not None and rns != rus_ns:
            raise SpecError(
                f"reset_ns ({float(rns)} ns) conflicts with reset_us ({float(rus_ns)} ns)"
            )
        reset_ns = rns if rns is not None else (rus_ns if rus_ns is not None else Fraction(0))
        timing = {
            "t0h_ns": t0h_ns,
            "t0l_ns": t0l_ns,
            "t1h_ns": t1h_ns,
            "t1l_ns": t1l_ns,
            "bit_period_ns": bit_period_ns,
            "bit_rate_hz": Fraction(1_000_000_000) / bit_period_ns,
            "tolerance_ns": tol_ns,
            "reset_ns": reset_ns,
            "prefer_compact": bool(timing.get("prefer_compact", False)),
        }
    else:
        derived = []
        if timing.get("symbol_clocks") is not None:
            sym_clks = _to_fraction(timing["symbol_clocks"], "symbol_clocks")
            b_clks = sym_clks * 2 if protocol in ("clocked", "manchester") else sym_clks
            derived.append(("symbol_clocks", b_clks, Fraction(clock_hz) / b_clks))
        if timing.get("bit_rate_hz") is not None:
            b_rate = _to_fraction(timing["bit_rate_hz"], "bit_rate_hz")
            derived.append(("bit_rate_hz", Fraction(clock_hz) / b_rate, b_rate))
        if timing.get("bit_period_ns") is not None:
            bp = _to_fraction(timing["bit_period_ns"], "bit_period_ns")
            derived.append((
                "bit_period_ns",
                Fraction(clock_hz) * bp / Fraction(1_000_000_000),
                Fraction(1_000_000_000) / bp,
            ))
        if not derived:
            raise SpecError(f"{protocol} timing requires 'bit_rate_hz', 'bit_period_ns', or 'symbol_clocks'")
        ref_name, bit_clks, bit_rate_hz = derived[0]
        for other_name, other_clks, _ in derived[1:]:
            if abs(other_clks - bit_clks) > bit_clks * Fraction(1, 1_000_000):
                raise SpecError(
                    f"{other_name} ({float(other_clks):.6f} clks/bit) conflicts with "
                    f"{ref_name} ({float(bit_clks):.6f} clks/bit)"
                )
        tol_ppm = _to_float(timing.get("tolerance_ppm", 5000.0), "timing.tolerance_ppm")
        if tol_ppm < 0:
            raise SpecError(f"tolerance_ppm cannot be negative, got {tol_ppm}")
        timing = {
            "bit_rate_hz": bit_rate_hz,
            "bit_clocks": bit_clks,
            "cpol": _to_int(timing.get("cpol", 0), "timing.cpol"),
            "cpha": _to_int(timing.get("cpha", 0), "timing.cpha"),
            "cs_active_low": bool(timing.get("cs_active_low", True)),
            "tolerance_ppm": tol_ppm,
        }
        if timing["cpol"] not in (0, 1) or timing["cpha"] not in (0, 1):
            raise SpecError("clocked cpol and cpha must be 0 or 1")

    # Normalize pins
    allow_reserved = bool(pins_in.get("allow_host_reserved", False))
    pins = {}
    if protocol == "clocked":
        pins["tx"] = _check_pin(pins_in.get("mosi", pins_in.get("tx", "uo0")), "out", allow_reserved)
        pins["sck"] = _check_pin(pins_in.get("sck", "uo1"), "out", allow_reserved)
        pins["cs"] = _check_pin(pins_in.get("cs", pins_in.get("frame", "uo2")), "out", allow_reserved)
        pins["miso"] = _check_pin(pins_in.get("miso", "ui3"), "in", allow_reserved)
        pins["rx"] = _check_pin(pins_in.get("rx", pins_in.get("rx_data", "ui0")), "in", allow_reserved)
        pins["rx_sck"] = _check_pin(pins_in.get("rx_sck", "ui1"), "in", allow_reserved)
        pins["rx_cs"] = _check_pin(pins_in.get("rx_cs", "ui2"), "in", allow_reserved)
        if len({pins["tx"], pins["sck"], pins["cs"]}) != 3:
            raise SpecError("clocked output pins (mosi/tx, sck, cs) must be distinct")
        if len({pins["rx"], pins["rx_sck"], pins["rx_cs"]}) != 3:
            raise SpecError("clocked input pins (rx, rx_sck, rx_cs) must be distinct")
    else:
        pins["tx"] = _check_pin(pins_in.get("tx", "uo0"), "out", allow_reserved)
        pins["rx"] = _check_pin(pins_in.get("rx", "ui0"), "in", allow_reserved)
        if differential:
            tx_code = _pin_code(pins["tx"])
            partner_idx = (tx_code ^ 1) % 8
            partner_bank = "uio" if tx_code >= 8 else "uo"
            partner_pin = f"{partner_bank}{partner_idx}"
            _check_pin(partner_pin, "out", allow_reserved)
            if partner_pin == pins["rx"]:
                raise SpecError(
                    f"differential partner pin '{partner_pin}' collides with rx pin '{pins['rx']}'"
                )
            pins["tx_n"] = partner_pin

    # Normalize dictionary section
    slot = _to_int(dict_in.get("slot", 0), "dictionary.slot")
    if not 0 <= slot <= 7:
        raise SpecError(f"dictionary slot must be 0..7, got {slot}")
    do_id = _to_int(dict_in.get("do_id", 0x10), "dictionary.do_id")
    if not 0 <= do_id <= 255:
        raise SpecError(f"dictionary do_id must be 0..255, got {do_id}")

    default_mode = "clocked" if protocol == "clocked" else ("differential" if differential else "single")
    mode = str(dict_in.get("mode", default_mode)).strip().lower()
    if mode not in rule_mod.MODES:
        raise SpecError(f"unsupported dictionary mode '{mode}'; expected one of {sorted(rule_mod.MODES)}")

    def _ui_index(pin_str):
        m = PIN_RE.fullmatch(pin_str)
        if m and m[1] == "ui" and int(m[2]) <= 3:
            return int(m[2])
        return None

    def _derive_default_roles():
        if mode == "clocked" and protocol == "clocked":
            idxs = (_ui_index(pins["rx"]), _ui_index(pins["rx_sck"]), _ui_index(pins["rx_cs"]))
            if all(i is not None for i in idxs):
                arr = ["-", "-", "-", "-"]
                arr[idxs[0]] = "data"
                arr[idxs[1]] = "clock"
                arr[idxs[2]] = "frame"
                while len(arr) > 1 and arr[-1] == "-":
                    arr.pop()
                return tuple(arr)
            return ("data", "clock", "frame")
        if mode == "single":
            rx_i = _ui_index(pins["rx"])
            if rx_i is not None:
                arr = ["-"] * (rx_i + 1)
                arr[rx_i] = "data"
                return tuple(arr)
            return ("data",)
        if mode in ("differential", "redundant"):
            rx_i = _ui_index(pins["rx"])
            if rx_i is not None:
                pair_lo = rx_i & ~1
                arr = ["-"] * (pair_lo + 2)
                arr[pair_lo] = "data"
                arr[pair_lo + 1] = "data"
                return tuple(arr)
            return ("data", "data")
        return ("data", "clock", "frame")

    default_roles = _derive_default_roles()
    raw_roles = dict_in.get("pin_roles", default_roles)
    if isinstance(raw_roles, str):
        pin_roles = tuple(r.strip().lower() for r in raw_roles.split(",") if r.strip())
    elif isinstance(raw_roles, (list, tuple)):
        pin_roles = tuple(str(r).strip().lower() for r in raw_roles)
    else:
        raise SpecError("dictionary pin_roles must be a list or comma-separated string")

    clkinv = bool(
        dict_in.get(
            "clkinv",
            bool(timing.get("cpol", 0) ^ timing.get("cpha", 0)) if protocol == "clocked" else False,
        )
    )
    datainv = bool(dict_in.get("datainv", (framing["idle_level"] == 0) if protocol == "uart" else False))

    dictionary = {
        "slot": slot,
        "do_id": do_id,
        "mode": mode,
        "pin_roles": pin_roles,
        "clkinv": clkinv,
        "datainv": datainv,
    }

    # Normalize validation section
    if "payload_hex" in val_in:
        try:
            payload = list(bytes.fromhex(str(val_in["payload_hex"]).replace(" ", "")))
        except ValueError as e:
            raise SpecError(f"invalid validation.payload_hex: {e}") from None
    elif "payload" in val_in:
        if not isinstance(val_in["payload"], list):
            raise SpecError("validation.payload must be a list of integers")
        payload = [_to_int(b, "validation.payload item") for b in val_in["payload"]]
    else:
        if framing["bits_per_word"] <= 8:
            mask = (1 << framing["bits_per_word"]) - 1
            base = [0xA5, 0x3C, 0x81, 0x5A]
            if framing["words_per_frame"]:
                base = (base * ((framing["words_per_frame"] + 3) // 4))[: framing["words_per_frame"]]
            payload = [b & mask for b in base]
        else:
            mask = (1 << framing["bits_per_word"]) - 1
            base = [0xA53C & mask, 0x1234 & mask]
            if framing["words_per_frame"]:
                base = (base * ((framing["words_per_frame"] + 1) // 2))[: framing["words_per_frame"]]
            payload = base
    if not payload:
        raise SpecError("validation payload must not be empty")
    word_max = (1 << framing["bits_per_word"]) - 1
    if any(not 0 <= w <= word_max for w in payload):
        raise SpecError(f"validation payload values must be in 0..0x{word_max:x} for {framing['bits_per_word']}-bit words")
    if (
        protocol in ("clocked", "manchester", "nrzi", "usb")
        and framing["words_per_frame"] is None
        and len(payload) > 255
    ):
        raise SpecError(
            f"dynamic-length {protocol} validation payload cannot exceed 255 words (got {len(payload)})"
        )
    if (
        protocol in ("clocked", "manchester", "nrzi", "usb")
        and framing["words_per_frame"] is not None
        and len(payload) % framing["words_per_frame"] != 0
    ):
        raise SpecError(
            f"validation payload length ({len(payload)}) must be a multiple of words_per_frame ({framing['words_per_frame']})"
        )
    max_cycles = None
    if "max_cycles" in val_in and val_in["max_cycles"] is not None:
        max_cycles = _to_int(val_in["max_cycles"], "validation.max_cycles")
        if max_cycles <= 0:
            raise SpecError(f"validation.max_cycles must be positive, got {max_cycles}")
    validation = {
        "payload": payload,
        "loopback": bool(val_in.get("loopback", True)),
        "check_reset": bool(val_in.get("check_reset", protocol == "pulse_width" and timing.get("reset_ns", 0) > 0)),
        "max_cycles": max_cycles,
    }

    return ProtocolSpec(
        name=name,
        description=description,
        protocol=protocol,
        clock_hz=clock_hz,
        timing=timing,
        framing=framing,
        pins=pins,
        dictionary=dictionary,
        validation=validation,
        crc=crc,
    )


# ------------------------------------------------------------------ Bresenham N/D solvers
def solve_bresenham(target_clocks, max_n=0xFFFF, min_d=1, max_d=0xFFFF):
    """Find optimal integer (n, d) with 1 <= n <= max_n, min_d <= d <= max_d, n <= d
    such that d / n is as close as possible to target_clocks (clocks per tick).
    """
    target = Fraction(target_clocks)
    if target < 1:
        raise SpecError(f"target period {float(target):.4f} clocks/tick is below 1 clock")
    if target > max_d:
        raise SpecError(f"target period {float(target):.4f} clocks/tick exceeds max_d={max_d}")

    best_key = None
    best_pair = None

    def consider(n, d):
        nonlocal best_key, best_pair
        if not (1 <= n <= max_n and min_d <= d <= max_d and n <= d):
            return
        err = abs(Fraction(d, n) - target)
        # Prefer smallest absolute error, then smallest n (lowest jitter / simplest ratio)
        key = (err, n, d)
        if best_key is None or key < best_key:
            best_key = key
            best_pair = (n, d)

    # First check exact reduced ratio (and minimal scale-up to satisfy min_d)
    inv = Fraction(1, target)  # exact n / d
    en, ed = inv.numerator, inv.denominator
    if ed < min_d:
        scale = (min_d + ed - 1) // ed
        consider(en * scale, ed * scale)
    else:
        consider(en, ed)

    if best_key is None or best_key[0] != 0:
        if max_n <= 255:
            # Exhaustive search over all 8-bit n (matches toolchain/rules.py semantics)
            for n in range(1, max_n + 1):
                ideal_d = target * n
                d_lo = max(min_d, min(max_d, math.floor(ideal_d)))
                d_hi = max(min_d, min(max_d, math.ceil(ideal_d)))
                consider(n, d_lo)
                consider(n, d_hi)
        else:
            def consider_scaled(an, ad):
                if an < 1 or ad < 1:
                    return
                if ad < min_d:
                    scale = (min_d + ad - 1) // ad
                    consider(an * scale, ad * scale)
                else:
                    consider(an, ad)

            # Best rational approximation of target = d/n with n <= min(max_n, floor(max_d/target)+1)
            max_n_eff = min(max_n, int(max_d // target) + 1)
            for lim in {max_n_eff, max(1, max_n_eff - 1)}:
                approx_t = target.limit_denominator(lim)
                consider_scaled(approx_t.denominator, approx_t.numerator)

            # Best rational approximation of 1/target = n/d with d <= max_d
            approx_inv = inv.limit_denominator(max_d)
            consider_scaled(approx_inv.numerator, approx_inv.denominator)

            # Enumerate continued-fraction convergents and boundary semiconvergents of target
            p_prev, p_cur = 0, 1
            q_prev, q_cur = 1, 0
            rem = target
            while True:
                a = rem.numerator // rem.denominator
                # Check boundary semiconvergent that fits within (max_n, max_d)
                if a > 1:
                    k_lim = a
                    if q_cur > 0:
                        k_lim = min(k_lim, (max_n - q_prev) // q_cur)
                    if p_cur > 0:
                        k_lim = min(k_lim, (max_d - p_prev) // p_cur)
                    if k_lim >= 1:
                        consider_scaled(q_prev + k_lim * q_cur, p_prev + k_lim * p_cur)
                p_next = a * p_cur + p_prev
                q_next = a * q_cur + q_prev
                if q_next > max_n or p_next > max_d:
                    break
                consider_scaled(q_next, p_next)
                p_prev, p_cur = p_cur, p_next
                q_prev, q_cur = q_cur, q_next
                rem_frac = rem - a
                if rem_frac == 0:
                    break
                rem = Fraction(1, rem_frac)

            # Also check simple small-n candidates in case min_d constrains scaling
            for n in range(1, min(max_n, 256) + 1):
                ideal_d = target * n
                d_lo = max(min_d, min(max_d, math.floor(ideal_d)))
                d_hi = max(min_d, min(max_d, math.ceil(ideal_d)))
                consider(n, d_lo)
                consider(n, d_hi)

    if best_pair is None:
        raise SpecError(
            f"no Bresenham (n, d) fits target={float(target):.4f} clocks in n<= {max_n}, {min_d}<=d<={max_d}"
        )

    n, d = best_pair
    actual = Fraction(d, n)
    err = actual - target
    ppm = float(err / target) * 1_000_000.0
    g = math.gcd(n, d)
    jitter = 0.0 if d % n == 0 else (n // g - 1) / (n // g)
    return BresenhamSolution(
        n=n,
        d=d,
        target_clocks=target,
        actual_clocks=actual,
        error_clocks=err,
        error_ppm=ppm,
        max_jitter_clocks=jitter,
        exact=(err == 0),
    )


def solve_pulse_width_timing(spec):
    """Solve exact Bresenham N/D tick quantum and phase counts (k1, k2, k3) for a
    fixed-period 1-wire pulse-width protocol (e.g. WS2812B, SK6812, WS2811).
    """
    clk = spec.clock_hz
    t = spec.timing
    t0h_ns, t0l_ns = t["t0h_ns"], t["t0l_ns"]
    t1h_ns, t1l_ns = t["t1h_ns"], t["t1l_ns"]
    bit_ns = t["bit_period_ns"]
    tol_ns = float(t["tolerance_ns"])
    reset_ns = t["reset_ns"]
    prefer_compact = t["prefer_compact"]

    # If bit 0 is wider than bit 1, invert logical bits inside TX/RX so hardware `out`
    # keeps active level during phase 2 for the longer pulse.
    invert_bits = t0h_ns > t1h_ns
    short_h_ns = t1h_ns if invert_bits else t0h_ns
    long_h_ns = t0h_ns if invert_bits else t1h_ns

    c_bit = bit_ns * clk / Fraction(1_000_000_000)
    c_p1 = short_h_ns * clk / Fraction(1_000_000_000)
    c_p2 = (long_h_ns - short_h_ns) * clk / Fraction(1_000_000_000)
    c_p3 = c_bit - c_p1 - c_p2
    if c_bit < 12:
        raise SpecError(f"pulse_width bit period ({float(c_bit):.2f} clocks) is too short for 3-phase synthesis")

    # Exact cycle-budget lower bound on T_q so byte-boundary fetch never overruns or slips
    f = spec.framing
    bits = f["bits_per_word"]
    msb = f["msb"]
    tx_inv = (f["idle_level"] == 1) ^ invert_bits
    fast_pull = bits <= 8 and not tx_inv and (not msb or bits == 8)
    pull_insns = 1 if fast_pull else (
        (1 if (not msb or bits == 8) else 2) if bits <= 8 else (3 if (not msb or bits == 16) else 4)
    ) + (1 if tx_inv else 0)
    min_tq_multi = 3 if fast_pull else max(3, math.ceil((pull_insns + 4) / 2))
    min_tq_compact = pull_insns + 5

    # Verify RX has enough clocks between midpoint sample and next word's rising edge
    c_sample = (c_p1 + (c_p1 + c_p2)) / 2
    rx_inv = (f["idle_level"] == 1) ^ invert_bits
    rx_need = _push_word_insns(bits, msb, rx_inv) + 3
    if c_bit - c_sample < rx_need:
        raise SpecError(
            f"pulse_width RX inter-word gap ({float(c_bit - c_sample):.2f} clocks) is too short for {bits}-bit capture "
            f"(needs >= {rx_need} clocks)"
        )

    # Maximum M such that each tick quantum T_q = c_bit / M meets the cycle budget
    rx_nom = solve_bresenham(c_sample, max_n=1, min_d=1, max_d=0xFFFF)
    max_m = min(64, max(3, int(c_bit // min_tq_multi)))
    candidates = []
    rx_sep_failed = False
    rx_gap_failed = False
    for m in range(3, max_m + 1):
        tq = c_bit / m
        if m == 3:
            if tq < min_tq_compact:
                continue
            k1, k2, k3 = 1, 1, 1
        else:
            if tq < min_tq_multi:
                continue
            k1 = max(1, round(c_p1 / tq))
            k2 = max(1, round(c_p2 / tq))
            k3 = m - k1 - k2
            if k3 < 2:
                continue

        pll = solve_bresenham(tq, max_n=0xFFFF, min_d=1, max_d=0xFFFF)
        act_tq = pll.actual_clocks
        if m == 3:
            if math.floor(act_tq) < min_tq_compact:
                continue
        else:
            if math.floor(act_tq) < min_tq_multi:
                continue
            if fast_pull:
                # Case A: pull happens before tick 1; after tick 1 we need 2*k3 clocks <= (k3-1)*act_tq
                if k3 >= 3 and math.floor((k3 - 1) * act_tq) < 2 * k3:
                    continue
            else:
                # Case B: pull happens after tick 1
                if k3 == 2:
                    if math.floor(act_tq) < pull_insns + 3:
                        continue
                else:
                    if math.floor(2 * act_tq) < pull_insns + 4:
                        continue
                    if math.floor((k3 - 1) * act_tq) < pull_insns + 2 * k3:
                        continue

        actual_tq_ns = float(act_tq * Fraction(1_000_000_000, clk))
        real_short_h = k1 * actual_tq_ns
        real_long_h = (k1 + k2) * actual_tq_ns
        real_short_l = (k2 + k3) * actual_tq_ns
        real_long_l = k3 * actual_tq_ns
        real_bit = (k1 + k2 + k3) * actual_tq_ns

        if invert_bits:
            real_t0h, real_t1h = real_long_h, real_short_h
            real_t0l, real_t1l = real_long_l, real_short_l
        else:
            real_t0h, real_t1h = real_short_h, real_long_h
            real_t0l, real_t1l = real_short_l, real_long_l

        max_err = max(
            abs(real_t0h - float(t0h_ns)),
            abs(real_t1h - float(t1h_ns)),
            abs(real_t0l - float(t0l_ns)),
            abs(real_t1l - float(t1l_ns)),
        )
        # Also verify worst-case Bresenham 1-tick edge jitter stays inside tolerance
        jitter_ns = pll.max_jitter_clocks * 1e9 / clk
        effective_err = max_err + jitter_ns
        nominal_mid_ns = float(t0h_ns + t1h_ns) / 2.0
        if effective_err <= tol_ns + 1e-9:
            # Verify single-shot n=1 RX midpoint sampling separates realized short/long pulses,
            # keeps every realized 0/1 pulse strictly on its side of the spec midpoint threshold,
            # and leaves enough clocks before the next rising edge for word capture.
            max_short_clks = math.ceil(k1 * act_tq)
            min_long_clks = math.floor((k1 + k2) * act_tq)
            if (
                max_short_clks >= min_long_clks
                or not (max_short_clks * 1e9 / clk < nominal_mid_ns < min_long_clks * 1e9 / clk)
            ):
                rx_sep_failed = True
                continue
            real_c_bit = m * act_tq
            d_lo = max_short_clks
            d_hi = min(min_long_clks - 1, math.floor(real_c_bit) - rx_need)
            if d_lo > d_hi:
                rx_gap_failed = True
                continue
            if d_lo <= rx_nom.d <= d_hi:
                rx_pll_cand = rx_nom
                rx_nom_pen = 0
            else:
                c_real_mid = ((2 * k1 + k2) * act_tq) / 2
                d_mid = min(d_hi, max(d_lo, round(c_real_mid)))
                rx_pll_cand = solve_bresenham(Fraction(d_mid, 1), max_n=1, min_d=1, max_d=0xFFFF)
                rx_nom_pen = 1

            # Score: prefer compact (M=3) if requested, otherwise minimum phase error then nominal RX & smallest M
            score = (
                (0 if (prefer_compact and m == 3) else 1),
                round(effective_err, 6),
                rx_nom_pen,
                0 if pll.exact else 1,
                m,
                pll.n,
            )
            candidates.append((score, pll, rx_pll_cand, k1, k2, k3, m, effective_err, {
                "t0h_ns": real_t0h,
                "t0l_ns": real_t0l,
                "t1h_ns": real_t1h,
                "t1l_ns": real_t1l,
                "bit_period_ns": real_bit,
            }))

    if not candidates:
        if rx_gap_failed:
            raise SpecError(
                f"pulse_width realized RX inter-word gap is too short for {bits}-bit capture "
                f"(needs >= {rx_need} clocks)"
            )
        if rx_sep_failed:
            raise SpecError(
                "pulse_width RX midpoint sample cannot cleanly separate realized short and long pulses"
            )
        raise SpecError(
            f"cannot synthesize pulse_width timing within tolerance {tol_ns:.1f} ns at {clk} Hz"
        )
    candidates.sort(key=lambda item: item[0])
    _, tx_pll, rx_pll, k1, k2, k3, m, max_err, realized_ns = candidates[0]

    # Reset hold ticks (strictly >= reset_ns)
    c_reset = reset_ns * clk / Fraction(1_000_000_000)
    reset_ticks = math.ceil(c_reset / tx_pll.actual_clocks) if c_reset > 0 else 0
    if reset_ticks > 0xFFFF * 0xFFFF:
        raise SpecError(f"pulse_width reset duration requires {reset_ticks} ticks, exceeding 32-bit nested counter limit")
    realized_ns["reset_us"] = float(reset_ticks * tx_pll.actual_clocks) * 1e6 / clk
    realized_ns["rx_sample_ns"] = float(rx_pll.actual_clocks) * 1e9 / clk

    return PulseWidthPlan(
        tx_pll=tx_pll,
        rx_pll=rx_pll,
        k1=k1,
        k2=k2,
        k3=k3,
        total_ticks_per_bit=m,
        reset_ticks=reset_ticks,
        compact=(k1 == 1 and k2 == 1 and k3 == 1),
        invert_bits=invert_bits,
        realized_ns=realized_ns,
        max_error_ns=max_err,
        tolerance_ns=tol_ns,
    )


# ------------------------------------------------------------------ 8-Rule Dictionary Encoder
def encode_dictionary(spec):
    """Solve the 8-rule Dictionary encoding (4 x 16-bit words) for the spec and
    cross-verify hardware register derivations against model/emu_model.py.
    """
    d_cfg = spec.dictionary
    f_cfg = spec.framing
    slot = d_cfg["slot"]
    do_id = d_cfg["do_id"]
    mode = d_cfg["mode"]
    code = f_cfg["line_code"]
    bits = f_cfg["bits_per_word"]
    sync = f_cfg["sync_header"]
    crc_str = spec.crc.rule_str if spec.crc else ""
    msb = f_cfg["msb"]
    clkinv = d_cfg["clkinv"]
    datainv = d_cfg["datainv"]
    pin_roles = d_cfg["pin_roles"]

    # Symbol length in clocks (half-bit for Manchester and clocked SCK; full bit otherwise)
    if spec.protocol == "pulse_width":
        symbol_clocks = spec.timing["bit_period_ns"] * spec.clock_hz / Fraction(1_000_000_000)
    elif spec.protocol in ("clocked", "manchester"):
        symbol_clocks = spec.timing["bit_clocks"] / 2
    else:
        symbol_clocks = spec.timing["bit_clocks"]

    try:
        rule_obj = rule_mod.Rule(
            clocks=symbol_clocks,
            pins=pin_roles,
            do_id=do_id,
            mode=mode,
            code=code,
            bits=bits,
            sync=sync,
            crc=crc_str,
            msb=msb,
            clkinv=clkinv,
            datainv=datainv,
        )
        words = rule_obj.words()
        loader_bytes = rule_obj.to_bytes(slot)
        replace_bytes = rule_obj.replacing(slot)
    except ValueError as e:
        raise SpecError(f"8-rule dictionary encoding failed: {e}") from None

    rule_d = words[0]
    rule_n = words[1] & 0xFF
    actual_clocks = Fraction(rule_d, rule_n)
    err = actual_clocks - symbol_clocks
    g = math.gcd(rule_n, rule_d)
    pll = BresenhamSolution(
        n=rule_n,
        d=rule_d,
        target_clocks=symbol_clocks,
        actual_clocks=actual_clocks,
        error_clocks=err,
        error_ppm=float(err / symbol_clocks) * 1_000_000.0,
        max_jitter_clocks=0.0 if rule_d % rule_n == 0 else (rule_n // g - 1) / (rule_n // g),
        exact=(err == 0),
    )

    # Cross-check against golden model Rules hardware decoder
    hw_rules = emu_model.Rules()
    hw_rules.slots[slot] = list(words)
    hw_regs = {
        name: hw_rules.read(slot, isa.SIGS[name])
        for name in (
            "rule_d", "rule_n", "rule_line", "rule_frame",
            "r_cfg", "r_poly", "r_init", "r_left", "r_len", "r_shift", "r_n",
            "t_cfg", "t_shift", "t_crc",
        )
    }
    padded_roles = tuple(list(pin_roles) + ["-"] * (4 - len(pin_roles)))
    rules_map = {
        "1_bit_rate_nd": f"{rule_n}/{rule_d}",
        "2_pin_role_map": list(padded_roles),
        "3_redundancy_mode": mode,
        "4_line_code": code,
        "5_word_len": bits,
        "6_sync_header": f"0x{sync:02x}",
        "7_crc_poly_id": crc_str or "none",
        "8_bit_order_polarity": {
            "msb": msb,
            "clkinv": clkinv,
            "datainv": datainv,
        },
    }
    # race.s natively decodes ui0..ui3 for UART (5..8b, no parity, >=8 clks/bit),
    # clocked (1..8b, active-low CS, no CRC, >=5 clks/half-bit), and Manchester (8b, idle-low, >=4 clks/half-bit)
    def _ui03_index(pin_str):
        m = PIN_RE.fullmatch(pin_str)
        return int(m[2]) if (m and m[1] == "ui" and int(m[2]) <= 3) else None

    if spec.protocol == "clocked":
        rx_i = _ui03_index(spec.pins["rx"])
        sck_i = _ui03_index(spec.pins["rx_sck"])
        cs_i = _ui03_index(spec.pins["rx_cs"])
        rx_roles_match = (
            rx_i is not None
            and sck_i is not None
            and cs_i is not None
            and "data" in padded_roles
            and padded_roles.index("data") == rx_i
            and padded_roles[sck_i] == "clock"
            and padded_roles[cs_i] == "frame"
        )
    else:
        rx_i = _ui03_index(spec.pins["rx"])
        rx_roles_match = (
            rx_i is not None
            and "data" in padded_roles
            and padded_roles.index("data") == rx_i
        )

    race_uart_t_rx = ((bits + 2) * rule_d - (rule_d // 2) + rule_n - 1) // rule_n
    race_uart_t_tx = math.floor((bits + 1 + f_cfg["stop_bits"]) * min(pll.actual_clocks, symbol_clocks))
    race_uart_window_ok = (race_uart_t_tx - race_uart_t_rx) >= 4

    race_compatible = rx_roles_match and (
        (
            spec.protocol == "uart"
            and mode != "clocked"
            and 5 <= bits <= 8
            and (not msb or bits == 8)
            and f_cfg["parity"] == "none"
            and d_cfg["datainv"] == (f_cfg["idle_level"] == 0)
            and pll.actual_clocks >= 8
            and race_uart_window_ok
        )
        or (
            spec.protocol == "clocked"
            and mode == "clocked"
            and 1 <= bits <= 8
            and spec.timing["cs_active_low"]
            and spec.crc is None
            and d_cfg["clkinv"] == bool(spec.timing["cpol"] ^ spec.timing["cpha"])
            and not d_cfg["datainv"]
            and pll.actual_clocks >= 5
        )
        or (
            spec.protocol == "manchester"
            and mode != "clocked"
            and bits == 8
            and f_cfg["idle_level"] == 0
            and not d_cfg["datainv"]
            and pll.actual_clocks >= 4
        )
    )
    return DictionaryEncoding(
        slot=slot,
        do_id=do_id,
        words=words,
        hex_words=[f"0x{w:04x}" for w in words],
        loader_bytes=loader_bytes,
        replace_bytes=replace_bytes,
        rules_map=rules_map,
        hw_regs=hw_regs,
        pll=pll,
        race_compatible=race_compatible,
    )


# ------------------------------------------------------------------ VLIW Assembly Synthesizers
def _pull_word_insns(bits, msb, invert=False):
    base = (1 if (not msb or bits == 8) else 2) if bits <= 8 else (3 if (not msb or bits == 16) else 4)
    return base + (1 if invert else 0)


def _push_word_insns(bits, msb, invert=False):
    if bits <= 8:
        if msb:
            return (1 if invert else 0) + (1 if bits < 8 else 0) + 1
        if bits == 8:
            return (1 if invert else 0) + 1
        return 1 + (1 if invert else 0) + 1
    return (1 if (not msb and bits < 16) else 0) + (1 if invert else 0) + (1 if (msb and bits < 16) else 0) + 2


def _emit_pull_word(lines, bits, msb, invert=False):
    """Emit instructions to pull one word (1..16 bits) into OSR ready for shifting."""
    if bits <= 8:
        if msb:
            if bits == 8:
                lines.append("        pull osr.h")
            else:
                lines.append("        pull osr")
                lines.append(f"        shl osr, osr, {16 - bits}")
        else:
            lines.append("        pull osr")
    else:
        lines.append("        pull osr.h")
        lines.append("        pull z")
        lines.append("        or osr, osr, z")
        if msb and bits < 16:
            lines.append(f"        shl osr, osr, {16 - bits}")
    if invert:
        lines.append("        xor osr, osr, 0xFFFF")


def _emit_push_word(lines, reg, bits, msb, invert=False, non_blocking=True):
    """Emit instructions to align and push one received word (1..16 bits) from `reg`."""
    op = "push.nb" if non_blocking else "push"
    mask = (1 << bits) - 1
    if bits <= 8:
        if msb:
            if invert:
                lines.append(f"        xor {reg}, {reg}, {mask}")
            if bits < 8:
                lines.append(f"        and {reg}, {reg}, {mask}")
            lines.append(f"        {op} {reg}")
        else:
            if bits == 8:
                if invert:
                    lines.append(f"        xor {reg}, {reg}, 0xFF00")
                lines.append(f"        {op} {reg}.h")
            else:
                lines.append(f"        shr {reg}, {reg}, {16 - bits}")
                if invert:
                    lines.append(f"        xor {reg}, {reg}, {mask}")
                lines.append(f"        {op} {reg}")
    else:
        if not msb and bits < 16:
            lines.append(f"        shr {reg}, {reg}, {16 - bits}")
        if invert:
            lines.append(f"        xor {reg}, {reg}, {mask}")
        if msb and bits < 16:
            lines.append(f"        and {reg}, {reg}, {mask}")
        lines.append(f"        {op} {reg}.h")
        lines.append(f"        {op} {reg}")


def _synth_pulse_width(spec, plan):
    """Synthesize exact VLIW assembly for a 1-wire pulse-width protocol (e.g. WS2812B)."""
    f = spec.framing
    bits = f["bits_per_word"]
    msb = f["msb"]
    idle = f["idle_level"]
    diff = f["differential"]
    tx_pin = spec.pins["tx"]
    rx_pin = spec.pins["rx"]
    active_op = "hi" if idle == 0 else "lo"
    idle_op = "lo" if idle == 0 else "hi"
    out_op = "outdiff" if diff else "out"
    idle_drive = f"{idle_op} TX | {active_op} {spec.pins['tx_n']}" if diff else f"{idle_op} TX"
    active_drive = f"{active_op} TX | {idle_op} {spec.pins['tx_n']}" if diff else f"{active_op} TX"
    start_edge = "rise" if idle == 0 else "fall"
    # When idle==1 (active-low pulse), `out` drives 0 for bit 0 and 1 for bit 1, so we invert
    # the logical bit whenever (idle == 1) XOR plan.invert_bits.
    tx_inv = (idle == 1) ^ plan.invert_bits
    rx_inv = (idle == 1) ^ plan.invert_bits

    lines = [
        f"; Auto-generated by toolchain/spec_compiler.py for '{spec.name}' (pulse_width)",
        f"; {spec.description}",
        f"; TX Bresenham DPLL: {plan.tx_pll.n}/{plan.tx_pll.d} ({float(plan.tx_pll.actual_clocks):.4f} clk/tick)"
        f" | phases k=({plan.k1},{plan.k2},{plan.k3}) | max timing err {plan.max_error_ns:.2f} ns",
        f"; RX Bresenham DPLL: {plan.rx_pll.n}/{plan.rx_pll.d} ({float(plan.rx_pll.actual_clocks):.4f} clk sample delay)",
        "",
        f"        .equ CLK      {spec.clock_hz}",
        f"        .equ TX       {tx_pin}",
        f"        .equ RX       {rx_pin}",
        f"        .equ BITS     {bits}",
        f"        .equ TX_N     {plan.tx_pll.n}",
        f"        .equ TX_D     {plan.tx_pll.d}",
        f"        .equ RX_N     {plan.rx_pll.n}",
        f"        .equ RX_D     {plan.rx_pll.d}",
        f"        .equ RST_TICKS {plan.reset_ticks}",
        "",
        "        ; ---- Thread 0: 1-wire pulse-width transmitter",
        "        .thread 0",
        f"        {idle_drive}",
        f"        mov cfg, DPLL{' | TXMSB' if msb else ''}",
        "        sput pll_n, TX_N",
        "idle:   sput pll_d, 0",
    ]
    _emit_pull_word(lines, bits, msb, invert=tx_inv)
    lines.append("        mov x, BITS")
    lines.append("        sput pll_d, TX_D")
    lines.append("        tstart")

    if plan.compact:
        # Ultra-compact 3-slot bit loop (k1 = k2 = k3 = 1, T_q >= 6 clocks)
        lines.append(f"bit:    wait tick | {active_drive}")
        lines.append(f"        wait tick | {out_op} TX")
        lines.append(f"        wait tick | {idle_drive} | djnz bit")
        lines.append("        btxe reset" if plan.reset_ticks > 0 else "        btxe idle")
        _emit_pull_word(lines, bits, msb, invert=tx_inv)
        lines.append("        mov x, BITS")
        lines.append("        jmp bit")
    else:
        # Exact multi-tick 3-phase synthesizer (zero overrun at byte boundaries for T_q >= 3 clocks)
        lines.append("        jmp bit")
        lines.append(f"p3:     mov y, {plan.k3 - 1}")
        lines.append("p3l:    wait tick")
        lines.append("        djnz y, p3l")
        lines.append(f"bit:    wait tick | {active_drive}")
        if plan.k1 > 1:
            lines.append(f"        mov y, {plan.k1 - 1}")
            lines.append("p1:     wait tick")
            lines.append("        djnz y, p1")
        lines.append(f"        wait tick | {out_op} TX")
        if plan.k2 > 1:
            lines.append(f"        mov y, {plan.k2 - 1}")
            lines.append("p2:     wait tick")
            lines.append("        djnz y, p2")
        lines.append(f"        wait tick | {idle_drive} | djnz p3")
        lines.append("        btxe reset" if plan.reset_ticks > 0 else "        btxe idle")
        if bits <= 8 and not tx_inv and (not msb or bits == 8):
            # Single-instruction pull fits cleanly before tick 1 of p3 (even at T_q = 3 clocks)
            _emit_pull_word(lines, bits, msb, invert=False)
            lines.append("        wait tick | jmp p3c")
            lines.append("p3c:    mov x, BITS")
        else:
            # Consume tick 1 first if word setup needs >1 instruction, then pull and prepare
            lines.append("        wait tick | jmp p3c")
            lines.append("p3c:")
            _emit_pull_word(lines, bits, msb, invert=tx_inv)
            lines.append("        mov x, BITS")
        if plan.k3 > 2:
            lines.append(f"        mov y, {plan.k3 - 2}")
            lines.append("        jmp p3l")
        else:
            lines.append("        jmp bit")

    if plan.reset_ticks > 0:
        if plan.reset_ticks <= 0xFFFF:
            lines.append("reset:  mov x, RST_TICKS")
            lines.append("rstl:   wait tick | djnz rstl")
            lines.append("        jmp idle")
        else:
            outer = (plan.reset_ticks + 0xFFFE) // 0xFFFF
            inner = (plan.reset_ticks + outer - 1) // outer
            lines.append(f"reset:  mov y, {outer}")
            lines.append(f"rsto:   mov x, {inner}")
            lines.append("rstl:   wait tick | djnz rstl")
            lines.append("        djnz y, rsto")
            lines.append("        jmp idle")

    # ---- Thread 1: midpoint-sampling 1-wire pulse-width receiver
    lines += [
        "",
        "        ; ---- Thread 1: 1-wire pulse-width receiver (midpoint sampler)",
        "        .thread 1",
        f"        mov cfg, inpin(RX) | DPLL{' | RXMSB' if msb else ''}",
        "        sput pll_n, RX_N",
        "        sput pll_d, RX_D",
        "rxword: mov x, BITS",
        f"rbit:   wait {start_edge} RX | tstart",
        "        wait tick | in | djnz rbit",
    ]
    _emit_push_word(lines, "isr", bits, msb, invert=rx_inv, non_blocking=True)
    lines.append("        jmp rxword")
    return "\n".join(lines) + "\n"


def _synth_uart(spec, pll):
    """Synthesize exact Bresenham-DPLL full-duplex UART assembly."""
    f = spec.framing
    bits = f["bits_per_word"]
    msb = f["msb"]
    idle = f["idle_level"]
    start_lvl = 1 - idle
    stop_bits = f["stop_bits"]
    parity = f["parity"]
    diff = f["differential"]
    inv = (idle == 0)
    tx_pin = spec.pins["tx"]
    rx_pin = spec.pins["rx"]
    out_op = "outdiff" if diff else "out"
    idle_drive = f"drive TX, IDLE | drive {spec.pins['tx_n']}, START" if diff else "drive TX, IDLE"
    start_drive = f"drive TX, START | drive {spec.pins['tx_n']}, IDLE" if diff else "drive TX, START"

    tx_cfg_flags = ["DPLL"]
    rx_cfg_flags = ["inpin(RX)", "DPLL"]
    if msb:
        tx_cfg_flags.append("TXMSB")
        rx_cfg_flags.append("RXMSB")
    # For inverted UART (idle=0), inverting `bits` data bits flips parity XOR iff `bits` is odd.
    # Thus CRCINV is needed iff `inv` and `bits` is even; for odd `bits`, the CRC bit is already inverted.
    invert_parity_tx = inv and (bits % 2 == 0)
    if parity != "none":
        tx_cfg_flags.append("CRC_TX")
        rx_cfg_flags.append("CRC_RX")
        if invert_parity_tx:
            tx_cfg_flags.append("CRCINV")
    crc_init_ctl = "crc1" if parity == "odd" else "crc0"
    start_wait = "fall" if idle == 1 else "rise"

    lines = [
        f"; Auto-generated by toolchain/spec_compiler.py for '{spec.name}' (uart)",
        f"; {spec.description}",
        f"; Bresenham DPLL: {pll.n}/{pll.d} ({float(pll.actual_clocks):.4f} clk/bit, err {pll.error_ppm:.3f} ppm)",
        "",
        f"        .equ CLK   {spec.clock_hz}",
        f"        .equ TX    {tx_pin}",
        f"        .equ RX    {rx_pin}",
        f"        .equ BITS  {bits}",
        f"        .equ IDLE  {idle}",
        f"        .equ START {start_lvl}",
        f"        .equ PLLN  {pll.n}",
        f"        .equ PLLD  {pll.d}",
        "",
        "        ; ---- Thread 0: UART transmitter",
        "        .thread 0",
        f"        {idle_drive}",
        f"        mov cfg, {' | '.join(tx_cfg_flags)}",
    ]
    if parity != "none":
        lines.append("        mov polyl, 1")
    lines += [
        "        sput pll_n, PLLN",
        "        jmp idle",
        f"stop:   wait tick | {idle_drive}",
    ]
    if stop_bits == 2:
        lines.append("        wait tick")
    lines.append("        btxe idle")
    _emit_pull_word(lines, bits, msb, invert=inv)
    lines.append("        mov x, BITS")
    if parity != "none":
        lines.append(f"        {crc_init_ctl}")
    lines.append("        jmp startb")
    lines.append("idle:   sput pll_d, 0")
    _emit_pull_word(lines, bits, msb, invert=inv)
    lines.append("        mov x, BITS")
    lines.append("        sput pll_d, PLLD")
    lines.append(f"        tstart{' | ' + crc_init_ctl if parity != 'none' else ''}")
    lines.append(f"startb: wait tick | {start_drive}")
    lines.append(f"bit:    wait tick | {out_op} TX | djnz bit")
    if parity != "none":
        lines.append("        or cfg, cfg, TXCRC")
        lines.append(f"        wait tick | {out_op} TX")
        lines.append("        and cfg, cfg, 0xFEFF")
    lines.append("        jmp stop")

    # ---- Thread 1: UART receiver
    lines += [
        "",
        "        ; ---- Thread 1: UART receiver",
        "        .thread 1",
        f"        mov cfg, {' | '.join(rx_cfg_flags)}",
    ]
    if parity != "none":
        lines.append("        mov polyl, 1")
    lines += [
        "        sput pll_n, PLLN",
        "        sput pll_d, PLLD",
        "        jmp start",
        "check:  bpin RX, START, start",
    ]
    if parity != "none":
        if invert_parity_tx:
            # Inverted parity bit flips parity check; with polyl=1, residue is 1 when CRCINV was applied
            lines.append("        bne crcl, 1, start")
        else:
            lines.append("        bcrcz ok")
            lines.append("        jmp start")
            lines.append("ok:")
        _emit_push_word(lines, "y", bits, msb, invert=inv, non_blocking=True)
    else:
        _emit_push_word(lines, "isr", bits, msb, invert=inv, non_blocking=True)

    lines += [
        f"start:  wait {start_wait} RX | thalf{' | ' + crc_init_ctl if parity != 'none' else ''}",
        "        wait tick",
        "        bpin RX, IDLE, start",
        "        mov x, BITS",
    ]
    lines.append("rbit:   wait tick | in | djnz rbit")
    if parity != "none":
        lines.append("        mov y, isr")
        lines.append("        wait tick | in")
    lines.append("        wait tick | jmp check")
    return "\n".join(lines) + "\n"


def _synth_clocked(spec, pll):
    """Synthesize Bresenham-DPLL clocked (SPI-style) controller (T0) and receiver (T1),
    with optional hardware CRC generation and verification.
    """
    f = spec.framing
    t = spec.timing
    crc = spec.crc
    bits = f["bits_per_word"]
    msb = f["msb"]
    cpol = t["cpol"]
    cpha = t["cpha"]
    shift_lvl = cpol ^ cpha
    sample_lvl = shift_lvl ^ 1
    cs_act = 0 if t["cs_active_low"] else 1
    cs_idle = 1 - cs_act
    fixed_n = f["words_per_frame"]

    tx_flags = ["inpin(MISO)", "DPLL"]
    rx_flags = ["inpin(RX_DATA)"]
    if msb:
        tx_flags += ["TXMSB", "RXMSB"]
        rx_flags.append("RXMSB")
    if crc:
        tx_flags.append("CRC_TX")
        rx_flags.append("CRC_RX")
        if crc.invert:
            tx_flags.append("CRCINV")

    lines = [
        f"; Auto-generated by toolchain/spec_compiler.py for '{spec.name}' (clocked, CPOL={cpol}, CPHA={cpha})",
        f"; {spec.description}",
        f"; Half-SCK Bresenham DPLL: {pll.n}/{pll.d} ({float(pll.actual_clocks):.4f} clk/half-bit, err {pll.error_ppm:.3f} ppm)",
        "",
        f"        .equ CLK     {spec.clock_hz}",
        f"        .equ MOSI    {spec.pins['tx']}",
        f"        .equ SCK     {spec.pins['sck']}",
        f"        .equ CS      {spec.pins['cs']}",
        f"        .equ MISO    {spec.pins['miso']}",
        f"        .equ RX_DATA {spec.pins['rx']}",
        f"        .equ RX_SCK  {spec.pins['rx_sck']}",
        f"        .equ RX_CS   {spec.pins['rx_cs']}",
        f"        .equ BITS    {bits}",
        f"        .equ CPOL    {cpol}",
        f"        .equ SHIFT   {shift_lvl}",
        f"        .equ SAMPLE  {sample_lvl}",
        f"        .equ CS_ACT  {cs_act}",
        f"        .equ CS_IDLE {cs_idle}",
        f"        .equ PLLN    {pll.n}",
        f"        .equ PLLD    {pll.d}",
    ]
    if crc:
        lines += [
            "        .equ GOOD    0",
            "        .equ BAD     1",
        ]
    lines += [
        "",
        "        ; ---- Thread 0: clocked controller",
        "        .thread 0",
        "        drive CS, CS_IDLE | drive SCK, CPOL",
        f"        mov cfg, {' | '.join(tx_flags)}",
    ]
    if crc:
        lines.append(f"        mov polyl, 0x{crc.poly:x}")
    lines.append("        sput pll_n, PLLN")

    if fixed_n is not None:
        lines.append("frame:  sput pll_d, 0")
        _emit_pull_word(lines, bits, msb, invert=False)
        lines.append(f"        mov y, {fixed_n}")
        if crc:
            lines.append(f"        mov cfg, {' | '.join(tx_flags)}")
        lines.append("        drive CS, CS_ACT")
        lines.append("        sput pll_d, PLLD")
        lines.append(f"        tstart{' | ' + ('crc1' if crc.init_ones else 'crc0') if crc else ''}")
        lines.append("        jmp first")
        lines.append("word:")
        _emit_pull_word(lines, bits, msb, invert=False)
        lines.append("first:  tclr")
    else:
        lines += [
            "frame:  sput pll_d, 0",
            "        pull y",
            "        beq y, 0, frame",
        ]
        if crc:
            lines.append(f"        mov cfg, {' | '.join(tx_flags)}")
        lines += [
            "        drive CS, CS_ACT",
            "        sput pll_d, PLLD",
            f"        tstart{' | ' + ('crc1' if crc.init_ones else 'crc0') if crc else ''}",
            "word:",
        ]
        _emit_pull_word(lines, bits, msb, invert=False)
        lines.append("        tclr")

    lines += [
        "        wait tick | out MOSI | drive SCK, SHIFT",
        "        mov x, BITS",
        "        jmp smp",
        "bit:    wait tick | out MOSI | drive SCK, SHIFT",
        "smp:    wait tick | in | drive SCK, SAMPLE | djnz bit",
        "        djnz y, word",
    ]
    if crc:
        lines += [
            "        or cfg, cfg, TXCRC",
            f"        mov x, {crc.width}",
            "        tclr",
            "cbit:   wait tick | out MOSI | drive SCK, SHIFT",
            "        wait tick | in | drive SCK, SAMPLE | djnz cbit",
        ]
    lines += [
        "        tclr",
        "        wait tick | drive SCK, CPOL",
        "        wait tick | drive CS, CS_IDLE",
        "        wait tick",
        "        wait tick",
        "        jmp frame",
        "",
        "        ; ---- Thread 1: clocked receiver",
        "        .thread 1",
        f"        mov cfg, {' | '.join(rx_flags)}",
    ]
    if crc:
        lines.append(f"        mov polyl, 0x{crc.poly:x}")
        lines.append("        wait level RX_CS, CS_IDLE")
        lines.append(f"rxfr:   wait level RX_CS, CS_ACT | {'crc1' if crc.init_ones else 'crc0'}")
    else:
        lines.append("        wait level RX_CS, CS_IDLE")
        lines.append("rxfr:   wait level RX_CS, CS_ACT")
    lines.append("rxwd:   mov x, BITS")
    cs_done_lbl = "rxend" if crc else "rxfr"
    lines += [
        f"w_pre:  bpin RX_CS, CS_IDLE, {cs_done_lbl}",
        "        bpin RX_SCK, SAMPLE, w_pre",
        f"w_smp:  bpin RX_CS, CS_IDLE, {cs_done_lbl}",
        "        bpin RX_SCK, SHIFT, w_smp",
        "        in | djnz w_pre",
    ]
    _emit_push_word(lines, "isr", bits, msb, invert=False, non_blocking=True)
    lines.append("        jmp rxwd")
    if crc:
        lines += [
            f"rxend:  mov y, 0x{crc.residue:04x}",
            "        xor y, y, crcl",
            "        bne y, 0, rxbad",
            "        setf GOOD | clrf BAD",
            "        jmp rxfr",
            "rxbad:  setf BAD | clrf GOOD",
            "        jmp rxfr",
        ]
    return "\n".join(lines) + "\n"


def _synth_manchester(spec, tx_pll, rx_pll):
    """Synthesize Bresenham-DPLL Manchester framed transceiver with optional CRC."""
    f = spec.framing
    bits = f["bits_per_word"]
    msb = f["msb"]
    diff = f["differential"]
    sync = f["sync_header"]
    preamble = f["preamble_bits"]
    eof_syms = f["eof_idle_symbols"]
    fixed_n = f["words_per_frame"]
    crc = spec.crc
    out_op = "outdiff" if diff else "out"

    tx_flags = ["DPLL", "MANCH"]
    rx_flags = ["inpin(RX)", "DPLL", "MANCH", "RESYNC"]
    if msb:
        tx_flags.append("TXMSB")
        rx_flags.append("RXMSB")
    if crc:
        tx_flags.append("CRC_TX")
        rx_flags.append("CRC_RX")
        if crc.invert:
            tx_flags.append("CRCINV")

    idle = f["idle_level"]
    idle_op = "hi" if idle == 1 else "lo"
    idle_drive = f"{idle_op} TX" + (f" | {idle_op} {spec.pins['tx_n']}" if diff else "")
    rx_sync_shift = 0 if msb else 8
    tx_sync_val = (sync << 8) if msb else sync
    tx_preamble_val = (0x5555 if msb else 0xAAAA) if idle == 1 else (0xAAAA if msb else 0x5555)
    rx_fresh_isr = "0xFFFF" if idle == 1 else "0"

    lines = [
        f"; Auto-generated by toolchain/spec_compiler.py for '{spec.name}' (manchester)",
        f"; {spec.description}",
        f"; TX half-bit DPLL: {tx_pll.n}/{tx_pll.d} | RX 3/4-bit window DPLL: {rx_pll.n}/{rx_pll.d}",
        "",
        f"        .equ CLK      {spec.clock_hz}",
        f"        .equ TX       {spec.pins['tx']}",
        f"        .equ RX       {spec.pins['rx']}",
        f"        .equ BITS     {bits}",
        f"        .equ SYNC     0x{sync:02x}",
        f"        .equ TX_N     {tx_pll.n}",
        f"        .equ TX_D     {tx_pll.d}",
        f"        .equ RX_N     {rx_pll.n}",
        f"        .equ RX_D     {rx_pll.d}",
        "        .equ GOOD     0",
        "        .equ BAD      1",
        "",
        "        ; ---- Thread 0: Manchester framed transmitter",
        "        .thread 0",
        f"        {idle_drive}",
        f"        mov cfg, {' | '.join(tx_flags)}",
    ]
    if crc:
        lines.append(f"        mov polyl, 0x{crc.poly:x}")
    lines += [
        "        sput pll_n, TX_N",
        "idle:   sput pll_d, 0",
    ]
    if fixed_n is not None:
        lines.append("waitf:  btxe waitf")
        lines.append(f"        mov y, {fixed_n}")
    else:
        lines.append("        pull y")
        lines.append("        beq y, 0, idle")
    peel_tx = bits > 1
    lines += [
        f"        mov cfg, {' | '.join(tx_flags)}",
        "        sput pll_d, TX_D",
        "        tstart",
    ]
    rem_pre = preamble
    pre_idx = 0
    while rem_pre > 0:
        chunk = min(rem_pre, 16)
        lbl = "pre" if pre_idx == 0 else f"pre{pre_idx}"
        lines.append(f"        mov osr, 0x{tx_preamble_val:04x}")
        lines.append(f"        mov x, {chunk}")
        lines.append(f"{lbl}:    wait tick | {out_op} TX | djnz {lbl}")
        rem_pre -= chunk
        pre_idx += 1
    lines += [
        f"        mov osr, 0x{tx_sync_val:04x}",
        "        mov x, 8",
        f"shdr:   wait tick | {out_op} TX | djnz shdr",
    ]
    if crc:
        lines.append("        crc1" if crc.init_ones else "        crc0")
    lines.append("word:")
    _emit_pull_word(lines, bits, msb, invert=False)
    if peel_tx:
        lines.append(f"        wait tick | {out_op} TX")
        lines.append(f"        mov x, {bits - 1}")
        lines.append(f"bit:    wait tick | {out_op} TX | djnz bit")
    else:
        lines.append("        mov x, BITS")
        lines.append(f"bit:    wait tick | {out_op} TX | djnz bit")
    lines.append("        djnz y, word")
    if crc:
        lines.append("        or cfg, cfg, TXCRC")
        if peel_tx and crc.width > 1:
            lines.append(f"        wait tick | {out_op} TX")
            lines.append(f"        mov x, {crc.width - 1}")
            lines.append(f"cbit:   wait tick | {out_op} TX | djnz cbit")
        else:
            lines.append(f"        mov x, {crc.width}")
            lines.append(f"cbit:   wait tick | {out_op} TX | djnz cbit")
    lines += [
        f"        wait tick | {idle_drive}",
        f"        mov x, {eof_syms}",
        "eof:    wait tick | djnz eof",
        "        jmp idle",
        "",
        "        ; ---- Thread 1: Manchester framed receiver (3/4-bit RESYNC window)",
        "        .thread 1",
        f"        mov cfg, {' | '.join(rx_flags)}",
    ]
    if crc:
        lines.append(f"        mov polyl, 0x{crc.poly:x}")
    lines += [
        "        sput pll_n, RX_N",
        "        sput pll_d, RX_D",
        "        tstart",
        f"fresh:  mov isr, {rx_fresh_isr}",
        "hunt:   wait edge_or_tick RX | in",
    ]
    if rx_sync_shift:
        lines.append(f"        shr y, isr, {rx_sync_shift}")
    else:
        lines.append("        and y, isr, 0xFF")
    lines.append("        bne y, SYNC, hunt")
    if crc:
        lines.append("        crc1" if crc.init_ones else "        crc0")
    lines += [
        "mword:  mov x, BITS",
        "mbit:   wait edge_or_tick RX | jtick end",
        "        in | djnz mbit",
    ]
    _emit_push_word(lines, "isr", bits, msb, invert=False, non_blocking=True)
    lines.append("        jmp mword")
    if crc:
        lines += [
            f"end:    mov y, 0x{crc.residue:04x}",
            "        xor y, y, crcl",
            "        bne y, 0, bad",
            "        setf GOOD | clrf BAD",
            "        jmp fresh",
            "bad:    setf BAD | clrf GOOD",
            "        jmp fresh",
        ]
    else:
        lines += [
            "end:    setf GOOD",
            "        jmp fresh",
        ]
    return "\n".join(lines) + "\n"


def _synth_nrzi(spec, pll):
    """Synthesize Bresenham-DPLL NRZI or USB-stuffed framed transceiver."""
    f = spec.framing
    bits = f["bits_per_word"]
    msb = f["msb"]
    diff = f["differential"]
    sync = f["sync_header"]
    fixed_n = f["words_per_frame"]
    crc = spec.crc
    lc_flag = "USB" if spec.protocol == "usb" else "NRZI"
    out_op = "outdiff" if diff else "out"

    tx_flags = ["DPLL", lc_flag]
    rx_flags = ["inpin(RX)", "DPLL", lc_flag, "RESYNC"]
    if msb:
        tx_flags.append("TXMSB")
        rx_flags.append("RXMSB")
    if crc:
        tx_flags.append("CRC_TX")
        rx_flags.append("CRC_RX")
        if crc.invert:
            tx_flags.append("CRCINV")

    idle = f["idle_level"]
    idle_n = 1 - idle
    start_edge = "fall" if idle == 1 else "rise"
    idle_drive = f"drive TX, IDLE | drive {spec.pins['tx_n']}, {idle_n}" if diff else "drive TX, IDLE"

    lead_ones = 0
    if msb:
        while lead_ones < 8 and ((sync >> (7 - lead_ones)) & 1):
            lead_ones += 1
        tx_sync_bits = 8 - lead_ones
        tx_sync_val = ((sync << lead_ones) & 0xFF) << 8
    else:
        while lead_ones < 8 and ((sync >> lead_ones) & 1):
            lead_ones += 1
        tx_sync_bits = 8 - lead_ones
        tx_sync_val = sync >> lead_ones
    rx_sync_shift = 0 if msb else 8
    crc_words = (crc.width // bits) if (crc and crc.width % bits == 0) else 0

    lines = [
        f"; Auto-generated by toolchain/spec_compiler.py for '{spec.name}' ({spec.protocol})",
        f"; {spec.description}",
        f"; Bresenham DPLL: {pll.n}/{pll.d} ({float(pll.actual_clocks):.4f} clk/bit, err {pll.error_ppm:.3f} ppm)",
        "",
        f"        .equ CLK      {spec.clock_hz}",
        f"        .equ TX       {spec.pins['tx']}",
        f"        .equ RX       {spec.pins['rx']}",
        f"        .equ BITS     {bits}",
        f"        .equ IDLE     {idle}",
        f"        .equ SYNC     0x{sync:02x}",
        f"        .equ PLLN     {pll.n}",
        f"        .equ PLLD     {pll.d}",
        "        .equ GOOD     0",
        "        .equ BAD      1",
        "",
        f"        ; ---- Thread 0: {lc_flag} framed transmitter",
        "        .thread 0",
        f"        {idle_drive}",
        f"        mov cfg, {' | '.join(tx_flags)}",
    ]
    if crc:
        lines.append(f"        mov polyl, 0x{crc.poly:x}")
    lines += [
        "        sput pll_n, PLLN",
        "idle:   sput pll_d, 0",
    ]
    if fixed_n is not None:
        lines.append("waitf:  btxe waitf")
        lines.append(f"        mov y, {fixed_n}")
    else:
        lines.append("        pull y")
        lines.append("        beq y, 0, idle")
    lines += [
        f"        mov cfg, {' | '.join(tx_flags)}",
        f"        {idle_drive}",
        "        sput pll_d, PLLD",
        "        tstart",
        f"        mov osr, 0x{tx_sync_val:04x}",
        f"        mov x, {tx_sync_bits}",
        f"shdr:   wait tick | {out_op} TX | djnz shdr",
    ]
    if crc:
        lines.append("        crc1" if crc.init_ones else "        crc0")
    if fixed_n is None:
        # Send 8-bit frame word count so RX knows exact frame length dynamically
        if msb:
            lines.append("        shl osr, y, 8")
        else:
            lines.append("        mov osr, y")
        lines.append("        mov x, 8")
        lines.append(f"lbit:   wait tick | {out_op} TX | djnz lbit")
    lines.append("word:")
    _emit_pull_word(lines, bits, msb, invert=False)
    lines.append("        mov x, BITS")
    lines.append(f"bit:    wait tick | {out_op} TX | djnz bit")
    lines.append("        djnz y, word")
    if crc:
        lines.append("        or cfg, cfg, TXCRC")
        lines.append(f"        mov x, {crc.width}")
        lines.append(f"cbit:   wait tick | {out_op} TX | djnz cbit")
    lines += [
        f"        wait tick | {idle_drive}",
        "        mov x, 5",
        "gap:    wait tick | djnz gap",
        "        jmp idle",
        "",
        f"        ; ---- Thread 1: {lc_flag} framed receiver",
        "        .thread 1",
        f"        mov cfg, {' | '.join(rx_flags)}",
    ]
    if crc:
        lines.append(f"        mov polyl, 0x{crc.poly:x}")
    lines += [
        "        sput pll_n, PLLN",
        "        sput pll_d, PLLD",
        "        tstart",
    ]
    if spec.protocol == "usb":
        # Clear USB bit-stuffing state cleanly between frames: wait past any trailing
        # stuffed bit into the IDLE gap, capture rx_last in NRZI mode so IDLE never
        # increments the 5-ones counter, then re-enable USB and clear th.phase via tstart.
        rx_nrzi_flags = [fl if fl != "USB" else "NRZI" for fl in rx_flags]
        lines += [
            "        jmp rxidle",
            "rxgap:  wait tick",
            "        wait tick",
            f"rxidle: mov cfg, {' | '.join(rx_nrzi_flags)}",
            "        wait level RX, IDLE | in",
            f"        mov cfg, {' | '.join(rx_flags)}",
            "        tstart",
            "        mov isr, 0xFFFF",
            f"        wait {start_edge} RX",
            "hunt:   wait tick | in",
        ]
        rx_restart_lbl = "rxgap"
    else:
        lines += [
            "rxidle: wait level RX, IDLE | in",
            "        mov isr, 0xFFFF",
            f"        wait {start_edge} RX",
            "hunt:   wait tick | in",
        ]
        rx_restart_lbl = "rxidle"
    if rx_sync_shift:
        lines.append(f"        shr y, isr, {rx_sync_shift}")
    else:
        lines.append("        and y, isr, 0xFF")
    lines.append("        bne y, SYNC, hunt")
    if crc:
        lines.append("        clrerr | " + ("crc1" if crc.init_ones else "crc0"))
    else:
        lines.append("        clrerr")
    if fixed_n is None:
        lines.append("        mov x, 8")
        lines.append("rlen:   wait tick | in | djnz rlen")
        if msb:
            lines.append("        and z, isr, 0xFF")
        else:
            lines.append("        shr z, isr, 8")
        if crc_words > 0:
            lines.append(f"        add z, z, {crc_words}")
    else:
        total_rx_words = fixed_n + crc_words
        lines.append(f"        mov z, {total_rx_words}")
    lines += [
        "rxwd:   mov x, BITS",
        "rxbit:  wait tick | in | djnz rxbit",
    ]
    if spec.protocol == "usb":
        lines.append("        berr stuff, rxbad")
    _emit_push_word(lines, "isr", bits, msb, invert=False, non_blocking=True)
    lines.append("        djnz z, rxwd")
    if crc and crc.width % bits != 0:
        # Handle non-byte-multiple CRCs (e.g. CRC-5, CRC-15)
        lines.append(f"        mov x, {crc.width}")
        lines.append("rxcrc:  wait tick | in | djnz rxcrc")
        if spec.protocol == "usb":
            lines.append("        berr stuff, rxbad")
    if crc:
        lines += [
            f"        mov y, 0x{crc.residue:04x}",
            "        xor y, y, crcl",
            "        bne y, 0, rxbad",
            "        setf GOOD | clrf BAD",
            f"        jmp {rx_restart_lbl}",
            "rxbad:  setf BAD | clrf GOOD",
            f"        jmp {rx_restart_lbl}",
        ]
    else:
        lines += [
            "        setf GOOD",
            f"        jmp {rx_restart_lbl}",
        ]
        if spec.protocol == "usb":
            lines += [
                "rxbad:  setf BAD | clrf GOOD",
                f"        jmp {rx_restart_lbl}",
            ]
    return "\n".join(lines) + "\n"


def synthesize_assembly(spec):
    """Solve Bresenham N/D parameters and synthesize VLIW assembly for `spec`."""
    plan = None
    f = spec.framing
    bits = f["bits_per_word"]
    msb = f["msb"]
    if spec.protocol == "pulse_width":
        plan = solve_pulse_width_timing(spec)
        tx_pll, rx_pll = plan.tx_pll, plan.rx_pll
        source = _synth_pulse_width(spec, plan)
    elif spec.protocol == "uart":
        bit_clks = spec.timing["bit_clocks"]
        inv = f["idle_level"] == 0
        has_par = f["parity"] != "none"
        tx_stop_need = _pull_word_insns(bits, msb, inv) + (5 if has_par else 4)
        rx_post_insns = 1 + (1 if has_par else 0) + _push_word_insns(bits, msb, inv)
        rx_window = Fraction(f["stop_bits"]) - Fraction(1, 2)
        rx_need = math.ceil(Fraction(rx_post_insns + 1, 1) / rx_window)
        min_uart_clks = max(8, tx_stop_need, rx_need)
        if bit_clks < min_uart_clks:
            raise SpecError(f"uart bit period ({float(bit_clks):.2f} clocks) must be >= {min_uart_clks} clocks")
        tx_pll = solve_bresenham(bit_clks)
        rx_pll = tx_pll
        # Exact worst-case RX post-stop-sample window accounting for thalf rounding & TX DPLL phase
        m_rx = bits + (1 if has_par else 0) + 2
        m_tx = bits + (1 if has_par else 0) + 1 + f["stop_bits"]
        t_rx_stop = (m_rx * tx_pll.d - (tx_pll.d // 2) + tx_pll.n - 1) // tx_pll.n
        t_tx_min = (m_tx * tx_pll.d) // tx_pll.n
        if (
            math.floor(tx_pll.actual_clocks) < tx_stop_need
            or (t_tx_min - t_rx_stop) < rx_post_insns + 1
        ):
            raise SpecError(
                f"uart realized bit period ({float(tx_pll.actual_clocks):.2f} clocks) "
                f"violates {min_uart_clks}-clock TX/RX framing budget"
            )
        source = _synth_uart(spec, tx_pll)
    elif spec.protocol == "clocked":
        half_clks = spec.timing["bit_clocks"] / 2
        if half_clks < 3:
            raise SpecError(f"clocked half-period ({float(half_clks):.2f} clocks) must be >= 3 clocks")
        tx_pll = solve_bresenham(half_clks)
        pull_n = _pull_word_insns(bits, msb, False)
        push_n = _push_word_insns(bits, msb, False)
        act_half = tx_pll.actual_clocks
        k_shift_word = math.floor((pull_n + 2) / act_half) + 1
        min_inter_sample = math.floor((k_shift_word + 1) * act_half)
        if spec.crc is not None:
            k_shift_crc = math.floor(4 / act_half) + 1
            min_inter_sample = min(min_inter_sample, math.floor((k_shift_crc + 1) * act_half))
            if spec.crc.width > bits:
                min_inter_sample = min(min_inter_sample, math.floor(2 * act_half))
        if math.floor(act_half) < 3 or min_inter_sample < push_n + 7:
            raise SpecError(
                f"clocked half-period ({float(act_half):.2f} clocks) violates "
                f"RX inter-word cycle budget ({push_n + 7} clocks needed, {min_inter_sample} available)"
            )
        rx_pll = tx_pll
        source = _synth_clocked(spec, tx_pll)
    elif spec.protocol == "manchester":
        half_clks = spec.timing["bit_clocks"] / 2
        pull_n = _pull_word_insns(bits, msb, False)
        push_n = _push_word_insns(bits, msb, False)
        peel_tx = bits > 1
        tx_half_need = max(3, pull_n + (2 if peel_tx else 3))
        rx_half_need = max(3, math.ceil((push_n + 4) / 2))
        min_half = max(tx_half_need, rx_half_need)
        if half_clks < min_half:
            raise SpecError(f"manchester half-bit ({float(half_clks):.2f} clocks) must be >= {min_half} clocks")
        tx_pll = solve_bresenham(half_clks, max_d=rule_mod.MOST_MANCHESTER)
        if math.floor(tx_pll.actual_clocks) < tx_half_need or math.floor(2 * tx_pll.actual_clocks) < push_n + 4:
            raise SpecError(
                f"manchester realized half-bit ({float(tx_pll.actual_clocks):.2f} clocks) "
                f"violates {min_half}-clock cycle budget"
            )
        # Receiver 3/4-bit window = 3/2 * half-bit
        rx_pll = solve_bresenham(tx_pll.actual_clocks * Fraction(3, 2))
        source = _synth_manchester(spec, tx_pll, rx_pll)
    elif spec.protocol in ("nrzi", "usb"):
        bit_clks = spec.timing["bit_clocks"]
        tx_need = _pull_word_insns(bits, msb, False) + 3
        rx_need = _push_word_insns(bits, msb, False) + (1 if spec.protocol == "usb" else 0) + 3
        min_clks = max(6, tx_need, rx_need)
        if bit_clks < min_clks:
            raise SpecError(f"{spec.protocol} bit period ({float(bit_clks):.2f} clocks) must be >= {min_clks} clocks")
        tx_pll = solve_bresenham(bit_clks)
        if math.floor(tx_pll.actual_clocks) < min_clks:
            raise SpecError(
                f"{spec.protocol} realized bit period ({float(tx_pll.actual_clocks):.2f} clocks) "
                f"must be >= {min_clks} clocks"
            )
        rx_pll = tx_pll
        source = _synth_nrzi(spec, tx_pll)
    else:  # pragma: no cover
        raise SpecError(f"unhandled protocol '{spec.protocol}'")

    if spec.protocol != "pulse_width":
        tol_ppm = spec.timing["tolerance_ppm"]
        if abs(tx_pll.error_ppm) > tol_ppm + 1e-9:
            raise SpecError(
                f"{spec.protocol} Bresenham timing error ({tx_pll.error_ppm:+.3f} ppm) "
                f"exceeds tolerance_ppm ({tol_ppm:.3f} ppm)"
            )
    return tx_pll, rx_pll, plan, source


# ------------------------------------------------------------------ Golden Model Validation
def _pin_bit(pin_str):
    bank, idx = PIN_RE.fullmatch(pin_str).groups()
    return bank, int(idx)


def _read_out_pin(emu, pin_str):
    bank, idx = _pin_bit(pin_str)
    if bank == "uo":
        return (emu.uo_out >> idx) & 1
    return (emu.uio_out >> idx) & 1


def _set_in_pin(ui_in, uio_in, pin_str, val):
    bank, idx = _pin_bit(pin_str)
    bit = 1 << idx
    if bank == "ui":
        return (ui_in | bit if val else ui_in & ~bit), uio_in
    return ui_in, (uio_in | bit if val else uio_in & ~bit)


def _words_to_fifo_bytes(words, bits):
    """Pack logical words (1..16 bits) into the host TX FIFO byte sequence."""
    out = []
    for w in words:
        if bits <= 8:
            out.append(w & 0xFF)
        else:
            out.append((w >> 8) & 0xFF)
            out.append(w & 0xFF)
    return out


def _fifo_bytes_to_words(raw_bytes, bits):
    if bits <= 8:
        return list(raw_bytes)
    words = []
    for i in range(0, len(raw_bytes) - 1, 2):
        words.append((raw_bytes[i] << 8) | raw_bytes[i + 1])
    return words


def _analyze_pulse_width_waveform(edges, total_cycles, spec, payload_words):
    """Measure every single T0H, T0L, T1H, T1L, T_bit, and T_reset directly from
    the simulated TX waveform transitions on model/emu_model.py.
    """
    clk = spec.clock_hz
    f = spec.framing
    t = spec.timing
    idle = f["idle_level"]
    active = 1 - idle
    bits = f["bits_per_word"]
    msb = f["msb"]
    tol_ns = float(t["tolerance_ns"])

    expected_bits = []
    for w in payload_words:
        if msb:
            for b in range(bits - 1, -1, -1):
                expected_bits.append((w >> b) & 1)
        else:
            for b in range(bits):
                expected_bits.append((w >> b) & 1)

    # Convert (cycle, level) edge log into (level, start_cycle, duration_cycles) runs
    runs = []
    for i, (cyc, lvl) in enumerate(edges):
        nxt = edges[i + 1][0] if i + 1 < len(edges) else total_cycles
        runs.append((lvl, cyc, nxt - cyc))

    # Skip initial reset flop state before the TX line first reaches its declared idle level
    first_idle = next((idx for idx, (lvl, _, _) in enumerate(runs) if lvl == idle), len(runs))

    # Extract each active pulse after idle is established and its immediately following idle gap
    pulses = []
    for idx in range(first_idle + 1, len(runs)):
        lvl, start, dur = runs[idx]
        if lvl == active:
            next_dur = runs[idx + 1][2] if idx + 1 < len(runs) else 0
            pulses.append((dur, next_dur))

    errors = []
    if len(pulses) != len(expected_bits):
        errors.append(f"expected {len(expected_bits)} pulses on TX, observed {len(pulses)}")
        return {"pulse_count": len(pulses), "expected_pulse_count": len(expected_bits)}, errors

    t0h_list, t0l_list, t1h_list, t1l_list, bit_list = [], [], [], [], []
    decoded_from_wave = []
    threshold_ns = float(t["t0h_ns"] + t["t1h_ns"]) / 2.0
    invert_width = t["t0h_ns"] > t["t1h_ns"]

    for i, ((hi_clk, lo_clk), exp_bit) in enumerate(zip(pulses, expected_bits)):
        hi_ns = hi_clk * 1e9 / clk
        lo_ns = lo_clk * 1e9 / clk
        is_last = (i == len(pulses) - 1)
        wbit = (0 if hi_ns > threshold_ns else 1) if invert_width else (1 if hi_ns > threshold_ns else 0)
        decoded_from_wave.append(wbit)
        if exp_bit == 0:
            t0h_list.append(hi_ns)
            if not is_last:
                t0l_list.append(lo_ns)
                bit_list.append(hi_ns + lo_ns)
        else:
            t1h_list.append(hi_ns)
            if not is_last:
                t1l_list.append(lo_ns)
                bit_list.append(hi_ns + lo_ns)

    if decoded_from_wave != expected_bits:
        errors.append("TX waveform pulse sequence does not match expected bit stream")

    def stats(vals):
        if not vals:
            return None
        return {"min_ns": round(min(vals), 3), "max_ns": round(max(vals), 3), "count": len(vals)}

    reset_hold_ns = pulses[-1][1] * 1e9 / clk if pulses else 0.0
    measurements = {
        "pulse_count": len(pulses),
        "t0h": stats(t0h_list),
        "t0l": stats(t0l_list),
        "t1h": stats(t1h_list),
        "t1l": stats(t1l_list),
        "bit_period": stats(bit_list),
        "reset_hold_us": round(reset_hold_ns / 1000.0, 3),
    }

    # Check every single measured pulse against spec tolerance
    for label, vals, target_ns in (
        ("T0H", t0h_list, float(t["t0h_ns"])),
        ("T0L", t0l_list, float(t["t0l_ns"])),
        ("T1H", t1h_list, float(t["t1h_ns"])),
        ("T1L", t1l_list, float(t["t1l_ns"])),
    ):
        for v in vals:
            if abs(v - target_ns) > tol_ns + 1e-6:
                errors.append(f"{label} measured {v:.2f} ns outside {target_ns:.1f} +/- {tol_ns:.1f} ns")
                break

    if spec.validation["check_reset"] and t["reset_ns"] > 0:
        req_us = float(t["reset_ns"]) / 1000.0
        if reset_hold_ns + 1e-6 < float(t["reset_ns"]):
            errors.append(f"reset pulse measured {reset_hold_ns / 1000.0:.3f} us < required {req_us:.3f} us")

    return measurements, errors


def _verify_dictionary_on_model(compiled):
    """Verify the 8-rule dictionary encoding round-trips cleanly through emu_model.Rules."""
    d = compiled.dictionary
    hw = emu_model.Rules()
    hw.slots[d.slot] = list(d.words)
    if not hw.valid(d.slot):
        return False
    for name, expected in d.hw_regs.items():
        if hw.read(d.slot, isa.SIGS[name]) != expected:
            return False
    # Also check 9-byte rules.s binary payload unpacks back to the exact 4 words
    raw = d.loader_bytes
    if len(raw) != 9 or raw[0] != d.slot:
        return False
    unpacked = [int.from_bytes(raw[1 + 2 * i : 3 + 2 * i], "little") for i in range(4)]
    return unpacked == d.words


def validate_compiled(compiled, payload=None, depth=asm.DEFAULT_DEPTH, max_cycles=None):
    """Validate a CompiledProtocol cycle-by-cycle on model/emu_model.Emu."""
    spec = compiled.spec
    f = spec.framing
    bits = f["bits_per_word"]
    payload_words = list(payload if payload is not None else spec.validation["payload"])
    fifo_bytes = _words_to_fifo_bytes(payload_words, bits)
    # Protocols with dynamic length prefix take length byte first
    needs_len_prefix = (
        spec.protocol in ("clocked", "manchester", "nrzi", "usb") and f["words_per_frame"] is None
    )
    tx_queue = ([len(payload_words)] + fifo_bytes) if needs_len_prefix else list(fifo_bytes)

    t0_len = len(compiled.program.words[0])
    t1_len = len(compiled.program.words[1])
    fits_imem = (t0_len <= depth and t1_len <= depth)
    errors = []
    if not fits_imem:
        errors.append(f"program exceeds {depth} instructions (T0={t0_len}, T1={t1_len})")

    emu = emu_model.Emu(imem_depth=depth)
    emu.load(0, compiled.program.words[0])
    emu.load(1, compiled.program.words[1])
    emu.start(1)
    emu.start(0)

    # Expected RX byte count (framed protocols with CRC also push whole CRC words per frame on RX)
    fixed_framed = spec.protocol in ("clocked", "manchester", "nrzi", "usb") and f["words_per_frame"] is not None
    n_frames = (len(payload_words) // f["words_per_frame"]) if fixed_framed else 1

    # Estimate generous cycle budget based on protocol timing
    if max_cycles is None:
        if spec.protocol == "pulse_width":
            bit_clks = float(spec.timing["bit_period_ns"] * spec.clock_hz / Fraction(1_000_000_000))
            rst_clks = float(spec.timing["reset_ns"] * spec.clock_hz / Fraction(1_000_000_000))
            max_cycles = int(len(payload_words) * bits * bit_clks * 1.5 + rst_clks * 1.5 + 2000)
        else:
            bit_clks = float(spec.timing["bit_clocks"])
            extra_bits = n_frames * (
                f["preamble_bits"] + 32 + (spec.crc.width if spec.crc else 0) + f["eof_idle_symbols"] + 32
            )
            max_cycles = int((len(payload_words) * (bits + 4) + extra_bits) * bit_clks * 2.0 + 4000)
        max_cycles = max(max_cycles, 2000)
    if spec.validation["max_cycles"] is not None:
        max_cycles = spec.validation["max_cycles"]

    crc_extra_bytes = 0
    if spec.crc and spec.protocol in ("clocked", "manchester", "nrzi", "usb"):
        if spec.protocol in ("clocked", "manchester") or spec.crc.width % bits == 0:
            crc_words = spec.crc.width // bits
            crc_extra_bytes = crc_words * (2 if bits > 8 else 1)
    expected_rx_bytes = len(fifo_bytes) + n_frames * crc_extra_bytes
    has_frame_flags = spec.protocol in ("manchester", "nrzi", "usb") or (spec.protocol == "clocked" and spec.crc is not None)

    tx_idx = 0
    rx_bytes = []
    tx_edges = []
    last_tx_lvl = None
    last_tx_n_lvl = None
    tx_n_edges = 0
    diff_violations = 0
    diff_active_seen = False
    check_diff = bool(f["differential"] and "tx_n" in spec.pins)
    done_at = None
    saw_bad = False
    reset_wait_clks = 0
    if spec.protocol == "pulse_width" and spec.validation["check_reset"] and spec.timing["reset_ns"] > 0:
        reset_wait_clks = int(math.ceil(float(spec.timing["reset_ns"] * spec.clock_hz / Fraction(1_000_000_000)))) + 400

    # Pre-load initial idle state on pins before loop starts
    ui_in, uio_in = 0, 0
    if spec.protocol == "clocked":
        cs_idle = 1 if spec.timing["cs_active_low"] else 0
        ui_in, uio_in = _set_in_pin(ui_in, uio_in, spec.pins["rx_cs"], cs_idle)
        ui_in, uio_in = _set_in_pin(ui_in, uio_in, spec.pins["rx_sck"], spec.timing["cpol"])
    elif f["idle_level"] == 1:
        ui_in, uio_in = _set_in_pin(ui_in, uio_in, spec.pins["rx"], 1)

    for cyc in range(max_cycles):
        # Keep Thread 0 TX FIFO fed so streams longer than 8 bytes flow gaplessly
        while tx_idx < len(tx_queue) and not emu.tx[0].full:
            emu.host_push(0, tx_queue[tx_idx])
            tx_idx += 1

        # Wire TX output pin(s) to RX input pin(s) for loopback validation
        if spec.validation["loopback"]:
            tx_lvl = _read_out_pin(emu, spec.pins["tx"])
            ui_in, uio_in = _set_in_pin(ui_in, uio_in, spec.pins["rx"], tx_lvl)
            if spec.protocol == "clocked":
                sck_lvl = _read_out_pin(emu, spec.pins["sck"])
                cs_lvl = _read_out_pin(emu, spec.pins["cs"])
                ui_in, uio_in = _set_in_pin(ui_in, uio_in, spec.pins["rx_sck"], sck_lvl)
                ui_in, uio_in = _set_in_pin(ui_in, uio_in, spec.pins["rx_cs"], cs_lvl)
        else:
            tx_lvl = _read_out_pin(emu, spec.pins["tx"])

        if tx_lvl != last_tx_lvl:
            tx_edges.append((cyc, tx_lvl))
            last_tx_lvl = tx_lvl

        if check_diff and cyc >= 1:
            tx_n_lvl = _read_out_pin(emu, spec.pins["tx_n"])
            if last_tx_n_lvl is not None and tx_n_lvl != last_tx_n_lvl:
                tx_n_edges += 1
            last_tx_n_lvl = tx_n_lvl
            if tx_n_lvl == (tx_lvl ^ 1):
                diff_active_seen = True
            elif not (spec.protocol == "manchester" and tx_lvl == f["idle_level"] and tx_n_lvl == f["idle_level"]):
                diff_violations += 1

        emu.step(ui_in=ui_in, uio_in=uio_in)
        if has_frame_flags and (emu.flags & 2):
            saw_bad = True

        while True:
            b = emu.host_pop(1)
            if b is None:
                break
            rx_bytes.append(b)

        # Check completion condition
        rx_ready = (not spec.validation["loopback"]) or (len(rx_bytes) >= expected_rx_bytes)
        if tx_idx == len(tx_queue) and emu.tx[0].empty and rx_ready:
            if has_frame_flags and spec.validation["loopback"]:
                if (emu.flags & 0x3) != 0:
                    if done_at is None:
                        done_at = cyc
                    tail = 20
                    if n_frames > 1:
                        crc_bits = spec.crc.width if spec.crc else 0
                        tail = max(tail, int(math.ceil(float(spec.timing["bit_clocks"]) * (bits + crc_bits + 16))))
                    if cyc - done_at >= tail:
                        break
            elif spec.protocol == "pulse_width":
                if done_at is None:
                    done_at = cyc
                pw_tail = reset_wait_clks + 50
                if not spec.validation["loopback"]:
                    bit_clks = float(spec.timing["bit_period_ns"] * spec.clock_hz / Fraction(1_000_000_000))
                    pw_tail += int(math.ceil(bits * bit_clks)) + 100
                if cyc - done_at >= pw_tail:
                    break
            else:
                if done_at is None:
                    done_at = cyc
                if not spec.validation["loopback"]:
                    crc_bits = spec.crc.width if spec.crc else 0
                    stuff_bits = ((bits + crc_bits) // 5 + 2) if spec.protocol == "usb" else 0
                    eof_bits = ((f["eof_idle_symbols"] + 1) // 2 + 2) if spec.protocol == "manchester" else 6
                    extra_wait = int(
                        math.ceil(float(spec.timing["bit_clocks"]) * (bits + crc_bits + stuff_bits + eof_bits + 4))
                    )
                else:
                    extra_wait = 100
                if cyc - done_at >= extra_wait:
                    break

    total_cycles = emu.cycle
    if n_frames > 1 and crc_extra_bytes > 0:
        frame_pay_bytes = f["words_per_frame"] * (2 if bits > 8 else 1)
        stride = frame_pay_bytes + crc_extra_bytes
        received_payload_bytes = []
        for idx in range(n_frames):
            received_payload_bytes.extend(rx_bytes[idx * stride : idx * stride + frame_pay_bytes])
    else:
        received_payload_bytes = rx_bytes[: len(fifo_bytes)]
    received_words = _fifo_bytes_to_words(received_payload_bytes, bits)
    if spec.validation["loopback"]:
        payload_match = (received_words == payload_words)
        if not payload_match:
            errors.append(
                f"payload mismatch: sent {payload_words!r}, received {received_words!r} (raw RX={rx_bytes!r})"
            )
    else:
        payload_match = True

    # Check hardware error flags
    flags = {
        "t0_overrun": emu.th[0].overrun,
        "t0_illegal": emu.th[0].illegal,
        "t1_rxovf": emu.th[1].rxovf,
        "t1_stufferr": emu.th[1].stufferr,
        "t1_illegal": emu.th[1].illegal,
        "shared_flags": emu.flags,
    }
    if emu.th[0].illegal or emu.th[1].illegal:
        errors.append("illegal instruction executed")
    if emu.th[1].rxovf:
        errors.append("thread 1 RX FIFO overflow (rxovf)")
    if emu.th[1].stufferr:
        errors.append("thread 1 USB bit-stuffing error (stufferr)")
    if emu.th[0].overrun:
        errors.append("thread 0 timer overrun during transmission")
    if has_frame_flags and spec.validation["loopback"]:
        if saw_bad or not (emu.flags & 1) or (emu.flags & 2):
            errors.append(
                f"framed RX did not report clean GOOD across all frames (shared_flags=0x{emu.flags:x}, saw_bad={saw_bad})"
            )

    # Protocol-specific waveform measurements
    timing_measurements = {"tx_edge_count": len(tx_edges)}
    if check_diff:
        diff_ok = (diff_violations == 0) and (diff_active_seen or len(tx_edges) <= 2) and (tx_n_edges > 0 or len(tx_edges) <= 2)
        timing_measurements["differential_verified"] = diff_ok
        if diff_violations > 0:
            errors.append(
                f"differential partner pin {spec.pins['tx_n']} violated complementary polarity on {diff_violations} cycle(s)"
            )
        elif not diff_ok:
            errors.append(
                f"differential partner pin {spec.pins['tx_n']} did not toggle complementarily with {spec.pins['tx']}"
            )
    if spec.protocol == "pulse_width":
        pw_meas, pw_errs = _analyze_pulse_width_waveform(tx_edges, total_cycles, spec, payload_words)
        timing_measurements.update(pw_meas)
        errors.extend(pw_errs)

    dict_ok = _verify_dictionary_on_model(compiled)
    if not dict_ok:
        errors.append("8-rule dictionary verification on emu_model.Rules failed")

    return ValidationReport(
        passed=(len(errors) == 0),
        cycles=total_cycles,
        t0_instructions=t0_len,
        t1_instructions=t1_len,
        imem_depth=depth,
        fits_imem=fits_imem,
        sent_bytes=fifo_bytes,
        received_bytes=received_payload_bytes,
        payload_match=payload_match,
        dictionary_verified=dict_ok,
        errors=errors,
        timing_measurements=timing_measurements,
        flags=flags,
    )


# ------------------------------------------------------------------ Top-level Compiler API
def compile_spec(raw_spec, depth=asm.DEFAULT_DEPTH, validate=True):
    """Compile a declarative protocol spec (dict) into solved Bresenham N/D,
    8-rule dictionary words, VLIW assembly, assembled machine words, and
    optional model/emu_model.py validation.
    """
    spec = normalize_spec(raw_spec)
    tx_pll, rx_pll, plan, source = synthesize_assembly(spec)
    dictionary = encode_dictionary(spec)
    try:
        program = asm.assemble(source, depth=depth)
    except asm.AsmError as e:
        raise SpecError(f"synthesized assembly failed to assemble: {e}") from None

    compiled = CompiledProtocol(
        spec=spec,
        tx_pll=tx_pll,
        rx_pll=rx_pll,
        pulse_width_plan=plan,
        dictionary=dictionary,
        assembly=source,
        program=program,
        hex_image=asm.hex_image(program, depth=depth),
        listing=asm.listing(program),
    )
    if validate:
        compiled.validation = validate_compiled(compiled, depth=depth)
    return compiled


def compile_file(path, depth=asm.DEFAULT_DEPTH, validate=True):
    """Load a YAML or JSON specification file and compile it."""
    return compile_spec(load_spec_file(path), depth=depth, validate=validate)


def _format_summary(compiled):
    lines = [
        f"Protocol: {compiled.spec.name} ({compiled.spec.protocol}) @ {compiled.spec.clock_hz:,} Hz",
        f"  TX Bresenham N/D: {compiled.tx_pll.n}/{compiled.tx_pll.d} "
        f"({float(compiled.tx_pll.actual_clocks):.4f} clk/tick, err {compiled.tx_pll.error_ppm:+.3f} ppm)",
        f"  RX Bresenham N/D: {compiled.rx_pll.n}/{compiled.rx_pll.d} "
        f"({float(compiled.rx_pll.actual_clocks):.4f} clk/tick, err {compiled.rx_pll.error_ppm:+.3f} ppm)",
    ]
    if compiled.pulse_width_plan:
        p = compiled.pulse_width_plan
        r = p.realized_ns
        lines.append(
            f"  Pulse-Width Plan: phases=({p.k1},{p.k2},{p.k3}) "
            f"T0H={r['t0h_ns']:.1f}ns T0L={r['t0l_ns']:.1f}ns "
            f"T1H={r['t1h_ns']:.1f}ns T1L={r['t1l_ns']:.1f}ns "
            f"RES={r['reset_us']:.1f}us (max err {p.max_error_ns:.2f} ns <= {p.tolerance_ns:.1f} ns)"
        )
    d = compiled.dictionary
    lines += [
        f"  8-Rule Dictionary (slot {d.slot}, DO_ID 0x{d.do_id:02x}): {' '.join(d.hex_words)}",
        f"    rules.s bytes : {d.loader_bytes.hex(' ')}",
        f"  VLIW Microcode  : T0={len(compiled.program.words[0])} insns, T1={len(compiled.program.words[1])} insns",
    ]
    if compiled.validation is not None:
        v = compiled.validation
        status = "PASS" if v.passed else "FAIL"
        lines.append(
            f"  Model Validation: {status} ({v.cycles:,} cycles, payload_match={v.payload_match}, "
            f"dict_ok={v.dictionary_verified})"
        )
        if v.errors:
            for err in v.errors:
                lines.append(f"    ERROR: {err}")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Declarative Protocol Spec-to-Microcode Compiler")
    ap.add_argument("spec", help="path to YAML or JSON protocol specification")
    ap.add_argument("--depth", type=int, default=asm.DEFAULT_DEPTH, help="instructions per thread (default %(default)s)")
    ap.add_argument("--asm-out", help="write synthesized VLIW assembly (.s)")
    ap.add_argument("--hex-out", help="write assembled $readmemh image (.hex)")
    ap.add_argument("--json-out", help="write structured compilation & validation report (.json)")
    ap.add_argument("--json", action="store_true", help="print JSON report to stdout")
    ap.add_argument("--no-validate", action="store_true", help="skip model/emu_model.py simulation")
    args = ap.parse_args(argv)

    try:
        compiled = compile_file(args.spec, depth=args.depth, validate=not args.no_validate)
    except (SpecError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1

    if args.asm_out:
        with open(args.asm_out, "w", encoding="utf-8", newline="\n") as f:
            f.write(compiled.assembly)
    if args.hex_out:
        with open(args.hex_out, "w", encoding="ascii", newline="\n") as f:
            f.write(compiled.hex_image)
    if args.json_out:
        with open(args.json_out, "w", encoding="utf-8", newline="\n") as f:
            json.dump(compiled.to_dict(), f, indent=2)
            f.write("\n")

    if args.json:
        print(json.dumps(compiled.to_dict(), indent=2))
    else:
        print(_format_summary(compiled))

    if compiled.validation is not None and not compiled.validation.passed:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
