"""Tests for toolchain/spec_compiler.py and examples/ws2812b_spec.json.

Covers exact Bresenham N/D solving, 8-rule Dictionary encoding and emu_model.Rules
consistency, YAML & JSON specification parsing, VLIW assembly synthesis via
toolchain/asm.py, cycle-accurate loopback and waveform-timing validation on
model/emu_model.py across pulse_width (WS2812B/SK6812/custom), UART, clocked/SPI,
Manchester+CRC, and NRZI/USB protocols, plus negative/error paths and CLI output.
"""
from fractions import Fraction
import json
import os
import subprocess
import sys

import pytest

import asm
import emu_model
import isa
import rules as rule_mod
import spec_compiler as sc

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS2812B_SPEC = os.path.join(ROOT, "examples", "ws2812b_spec.json")


# ------------------------------------------------------------------ Bresenham N/D solver
@pytest.mark.parametrize(
    "clk, rate, want_n, want_d",
    [
        (60_000_000, 115200, 6, 3125),         # exact rational: 60e6 / 115200 = 3125/6
        (60_000_000, 921600, 48, 3125),        # exact rational: 60e6 / 921600 = 3125/48
        (60_000_000, 800_000, 1, 75),          # WS2812B bit rate
        (60_000_000, 20_000_000, 1, 3),        # WS2812B 50 ns quantum
        (60_000_000, 250_000, 1, 240),         # DMX512
        (60_000_000, 31_250, 1, 1920),         # MIDI
        (60_000_000, 1_500_000, 1, 40),        # USB low-speed
    ],
)
def test_bresenham_exact_ratios(clk, rate, want_n, want_d):
    sol = sc.solve_bresenham(Fraction(clk, rate))
    assert (sol.n, sol.d) == (want_n, want_d)
    assert sol.exact is True
    assert sol.error_ppm == 0.0
    assert sol.actual_clocks == Fraction(clk, rate)


def test_bresenham_irrational_and_bounded_search():
    # Non-terminating rational / irrational-like target requiring continued-fraction approximation
    target = Fraction(1234567, 10000)  # 123.4567 clocks
    sol_16 = sc.solve_bresenham(target, max_n=0xFFFF, min_d=1, max_d=0xFFFF)
    assert 1 <= sol_16.n <= sol_16.d <= 0xFFFF
    assert abs(sol_16.error_ppm) < 5.0

    # Verify global optimality against brute-force search when max_n < max_d
    for tgt, max_n in ((Fraction(1234567, 1000000), 500), (Fraction(31415926, 1000000), 400)):
        sol = sc.solve_bresenham(tgt, max_n=max_n, min_d=1, max_d=0xFFFF)
        brute = min(
            (abs(Fraction(d, n) - tgt), n, d)
            for n in range(1, max_n + 1)
            for d in (max(1, min(0xFFFF, int(tgt * n))), max(1, min(0xFFFF, int(tgt * n) + 1)))
            if n <= d
        )
        assert abs(sol.error_clocks) == brute[0]
        assert (sol.n, sol.d) == (brute[1], brute[2])

    # Rule-dictionary bounds (1 <= n <= 255, 256 <= d <= 65535) must match toolchain/rules.py
    for clocks in (20, Fraction(60_000_000, 115200), Fraction(60_000_000, 921600), Fraction(52083, 100)):
        sol_dict = sc.solve_bresenham(clocks, max_n=255, min_d=256, max_d=0xFFFF)
        rn, rd = rule_mod.ratio(clocks)
        assert abs(Fraction(sol_dict.d, sol_dict.n) - Fraction(clocks)) <= abs(Fraction(rd, rn) - Fraction(clocks))


def test_bresenham_rejects_impossible_targets():
    with pytest.raises(sc.SpecError, match="below 1 clock"):
        sc.solve_bresenham(Fraction(1, 2))
    with pytest.raises(sc.SpecError, match="exceeds max_d"):
        sc.solve_bresenham(Fraction(70000, 1), max_d=65535)


# ------------------------------------------------------------------ WS2812B reference example
def test_ws2812b_example_spec_compiles_and_validates():
    assert os.path.isfile(WS2812B_SPEC)
    compiled = sc.compile_file(WS2812B_SPEC, validate=True)

    # Exact Bresenham N/D solutions at 60 MHz: 1/3 (50 ns) TX quantum, 1/36 (600 ns) RX midpoint
    assert (compiled.tx_pll.n, compiled.tx_pll.d) == (1, 3)
    assert (compiled.rx_pll.n, compiled.rx_pll.d) == (1, 36)
    assert compiled.tx_pll.exact and compiled.rx_pll.exact

    plan = compiled.pulse_width_plan
    assert plan is not None
    assert (plan.k1, plan.k2, plan.k3) == (8, 8, 9)
    assert plan.max_error_ns == 0.0
    assert plan.reset_ticks == 1000  # 1000 * 3 clocks = 3000 clocks = 50.0 us

    # Fits cleanly inside 64-instruction per-thread SRAM
    assert 0 < len(compiled.program.words[0]) <= 64
    assert 0 < len(compiled.program.words[1]) <= 64

    # 8-rule Dictionary encoding cross-checked against toolchain/rules.py and emu_model.Rules
    d = compiled.dictionary
    assert d.slot == 0
    assert d.do_id == 40
    expected_rule = rule_mod.Rule(Fraction(75), ("data",), 40, "single", "levels", 8, 0, "", True, False, False)
    assert d.words == expected_rule.words()
    assert d.loader_bytes == expected_rule.to_bytes(0)
    assert d.replace_bytes == expected_rule.replacing(0)
    assert d.pll.actual_clocks == Fraction(75, 1)

    # Cycle-accurate golden model validation
    v = compiled.validation
    assert v is not None and v.passed, v.errors
    assert v.payload_match is True
    assert v.dictionary_verified is True
    assert v.sent_bytes == list(bytes.fromhex("ff0055a53c81"))
    assert v.received_bytes == v.sent_bytes
    assert v.flags["t0_overrun"] is False
    assert v.flags["t0_illegal"] is False
    assert v.flags["t1_rxovf"] is False
    assert v.flags["t1_illegal"] is False

    # Every single transmitted WS2812B pulse hits 0.0 ns error on model/emu_model.py
    tm = v.timing_measurements
    assert tm["pulse_count"] == 48  # 6 bytes * 8 bits = 2 RGB pixels
    assert tm["t0h"]["min_ns"] == pytest.approx(400.0)
    assert tm["t0h"]["max_ns"] == pytest.approx(400.0)
    assert tm["t0l"]["min_ns"] == pytest.approx(850.0)
    assert tm["t0l"]["max_ns"] == pytest.approx(850.0)
    assert tm["t1h"]["min_ns"] == pytest.approx(800.0)
    assert tm["t1h"]["max_ns"] == pytest.approx(800.0)
    assert tm["t1l"]["min_ns"] == pytest.approx(450.0)
    assert tm["t1l"]["max_ns"] == pytest.approx(450.0)
    assert tm["bit_period"]["min_ns"] == pytest.approx(1250.0)
    assert tm["bit_period"]["max_ns"] == pytest.approx(1250.0)
    assert tm["reset_hold_us"] >= 50.0


def test_ws2812b_multi_pixel_strip_exceeding_fifo_depth():
    """Verify streaming 4 pixels (12 bytes > 8-byte host FIFO) stays gapless with exact timing."""
    raw = sc.load_spec_file(WS2812B_SPEC)
    raw["validation"]["payload_hex"] = "ff000000ff000000ff55aa33"  # 12 bytes = 96 bits
    compiled = sc.compile_spec(raw, validate=True)
    v = compiled.validation
    assert v.passed, v.errors
    assert v.timing_measurements["pulse_count"] == 96
    assert v.timing_measurements["bit_period"]["min_ns"] == pytest.approx(1250.0)
    assert v.timing_measurements["bit_period"]["max_ns"] == pytest.approx(1250.0)
    assert v.received_bytes == list(bytes.fromhex("ff000000ff000000ff55aa33"))


def test_ws2812b_compact_3slot_mode():
    """Compact 3-slot mode uses k=(1,1,1) at 25 clocks/slot (416.7 / 833.3 ns), well within +/-150 ns."""
    raw = sc.load_spec_file(WS2812B_SPEC)
    raw["timing"]["prefer_compact"] = True
    compiled = sc.compile_spec(raw, validate=True)
    assert compiled.pulse_width_plan.compact is True
    assert (compiled.pulse_width_plan.k1, compiled.pulse_width_plan.k2, compiled.pulse_width_plan.k3) == (1, 1, 1)
    assert (compiled.tx_pll.n, compiled.tx_pll.d) == (1, 25)
    assert len(compiled.program.words[0]) < 22
    assert compiled.validation.passed, compiled.validation.errors


def test_pulse_width_variants_sk6812_fractional_clock_and_inverted():
    """Verify non-WS2812B PWM specs: SK6812, 48 MHz fractional Bresenham, inverted t0h > t1h, and active-low."""
    # 1. SK6812 (300/900/600/600 ns @ 60 MHz -> exact 18/18/36 clocks, k=(1,1,2))
    sk6812 = {
        "name": "sk6812",
        "protocol": "pulse_width",
        "clock_hz": 60_000_000,
        "timing": {"t0h_ns": 300, "t0l_ns": 900, "t1h_ns": 600, "t1l_ns": 600, "tolerance_ns": 150, "reset_us": 80},
        "framing": {"bits_per_word": 8, "bit_order": "msb"},
        "validation": {"payload_hex": "deadbeef"},
    }
    c_sk = sc.compile_spec(sk6812, validate=True)
    assert c_sk.pulse_width_plan.max_error_ns == 0.0
    assert c_sk.validation.passed, c_sk.validation.errors

    # 2. WS2812B running at 48 MHz (requires true fractional Bresenham N/D!)
    ws_48m = {
        "name": "ws2812b_48mhz",
        "protocol": "pulse_width",
        "clock_hz": 48_000_000,
        "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 450, "tolerance_ns": 150, "reset_us": 50},
        "framing": {"bits_per_word": 8, "bit_order": "msb"},
        "validation": {"payload_hex": "a53c81"},
    }
    c_48 = sc.compile_spec(ws_48m, validate=True)
    assert c_48.validation.passed, c_48.validation.errors
    assert c_48.pulse_width_plan.max_error_ns <= 150.0

    # 3. Inverted pulse width (t0h > t1h, LSB-first) and active-low (idle_level=1)
    inv_pw = {
        "name": "custom_inv_pwm",
        "protocol": "pulse_width",
        "clock_hz": 60_000_000,
        "timing": {"t0h_ns": 800, "t0l_ns": 450, "t1h_ns": 400, "t1l_ns": 850, "tolerance_ns": 150, "reset_us": 20},
        "framing": {"bits_per_word": 8, "bit_order": "lsb", "idle_level": 1},
        "validation": {"payload_hex": "123456"},
    }
    c_inv = sc.compile_spec(inv_pw, validate=True)
    assert c_inv.pulse_width_plan.invert_bits is True
    assert c_inv.validation.passed, c_inv.validation.errors

    # 4. 12-bit MSB inverted pulse-width (exercises 5-insn pull budget) and TX-only (loopback=False)
    pw_12 = {
        "name": "pwm_12b_inv",
        "protocol": "pulse_width",
        "clock_hz": 60_000_000,
        "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 450, "tolerance_ns": 150, "reset_us": 50},
        "framing": {"bits_per_word": 12, "bit_order": "msb", "idle_level": 1},
        "validation": {"payload": [0xABC, 0x123, 0xFFF], "loopback": True},
    }
    c_12 = sc.compile_spec(pw_12, validate=True)
    assert c_12.validation.passed, c_12.validation.errors

    pw_tx_only = sc.load_spec_file(WS2812B_SPEC)
    pw_tx_only["validation"]["loopback"] = False
    c_txo = sc.compile_spec(pw_tx_only, validate=True)
    assert c_txo.validation.passed, c_txo.validation.errors
    assert c_txo.validation.timing_measurements["pulse_count"] == 48

    # 5. Slow/asymmetric pulse-width (20 us bit period, 17 us T1H) across loopback/TX-only & reset modes:
    # ensures validator finishes the full last pulse after midpoint RX sample (and full reset hold)
    for lb, rst_us in ((True, 0), (True, 15), (False, 0), (False, 15)):
        slow_pw = {
            "name": f"pwm_slow_lb{int(lb)}_rst{rst_us}",
            "protocol": "pulse_width",
            "clock_hz": 60_000_000,
            "timing": {"t0h_ns": 1000, "t1h_ns": 17000, "bit_period_ns": 20000, "tolerance_ns": 500, "reset_us": rst_us},
            "framing": {"bits_per_word": 8, "bit_order": "msb"},
            "validation": {"payload_hex": "a5ff", "loopback": lb, "check_reset": rst_us > 0},
        }
        c_slow = sc.compile_spec(slow_pw, validate=True)
        assert c_slow.validation.passed, (lb, rst_us, c_slow.validation.errors)
        tm = c_slow.validation.timing_measurements
        assert tm["pulse_count"] == 16
        assert tm["t1h"]["min_ns"] == pytest.approx(17000.0)
        assert tm["t1h"]["max_ns"] == pytest.approx(17000.0)
        if rst_us > 0:
            assert tm["reset_hold_us"] >= rst_us


# ------------------------------------------------------------------ YAML parsing & other protocol families
def test_yaml_spec_uart_exact_bresenham_and_parity():
    """Compile a concise YAML UART spec with exact 115200 baud Bresenham N/D (6/3125) and even parity."""
    yaml_text = """
name: uart_115200_8e2
description: Exact-rate 115200 8E2 UART using hardware Bresenham DPLL and CRC parity
protocol: uart
clock_hz: 60000000
timing:
  bit_rate_hz: 115200
framing:
  bits_per_word: 8
  bit_order: lsb
  stop_bits: 2
  parity: even
  idle_level: 1
pins:
  tx: uo1
  rx: ui1
dictionary:
  slot: 2
  do_id: 0x33
validation:
  payload_hex: "48656c6c6f"
"""
    raw = sc.parse_spec_text(yaml_text, fmt="yaml")
    compiled = sc.compile_spec(raw, validate=True)
    assert (compiled.tx_pll.n, compiled.tx_pll.d) == (6, 3125)
    assert compiled.tx_pll.exact is True
    assert compiled.dictionary.slot == 2
    assert compiled.dictionary.do_id == 0x33
    assert compiled.validation.passed, compiled.validation.errors
    assert bytes(compiled.validation.received_bytes) == b"Hello"


def test_uart_fast_odd_parity_and_inverted_and_7bit():
    specs = [
        # High-speed 2 Mbaud 8O1
        {
            "name": "uart_2m_8o1",
            "protocol": "uart",
            "timing": {"bit_rate_hz": 2_000_000},
            "framing": {"bits_per_word": 8, "bit_order": "lsb", "parity": "odd"},
            "validation": {"payload_hex": "00ff55aa1337"},
        },
        # 7-bit MSB-first 1 Mbaud
        {
            "name": "uart_7m1",
            "protocol": "uart",
            "timing": {"bit_rate_hz": 1_000_000},
            "framing": {"bits_per_word": 7, "bit_order": "msb", "parity": "none"},
            "validation": {"payload": [0x7F, 0x00, 0x55, 0x2A, 0x41]},
        },
        # Inverted idle-low UART (RS-232 TTL inverted)
        {
            "name": "uart_inv",
            "protocol": "uart",
            "timing": {"bit_rate_hz": 1_000_000},
            "framing": {"bits_per_word": 8, "bit_order": "lsb", "idle_level": 0},
            "validation": {"payload_hex": "cafebabe"},
        },
        # 7-bit inverted UART with even and odd parity (odd bit-width inversion edge case)
        {
            "name": "uart_7e1_inv",
            "protocol": "uart",
            "timing": {"bit_rate_hz": 1_000_000},
            "framing": {"bits_per_word": 7, "bit_order": "lsb", "idle_level": 0, "parity": "even"},
            "validation": {"payload": [0x00, 0x01, 0x7F, 0x55, 0x2A]},
        },
        {
            "name": "uart_7o1_inv",
            "protocol": "uart",
            "timing": {"bit_rate_hz": 1_000_000},
            "framing": {"bits_per_word": 7, "bit_order": "lsb", "idle_level": 0, "parity": "odd"},
            "validation": {"payload": [0x00, 0x01, 0x7F, 0x55, 0x2A]},
        },
        # 9-bit UART (RS-485 / multiprocessor addressing)
        {
            "name": "uart_9n1",
            "protocol": "uart",
            "timing": {"bit_rate_hz": 1_000_000},
            "framing": {"bits_per_word": 9, "bit_order": "lsb", "parity": "none"},
            "validation": {"payload": [0x1FF, 0x000, 0x155, 0x0AA]},
        },
    ]
    for s in specs:
        c = sc.compile_spec(s, validate=True)
        assert c.validation.passed, (s["name"], c.validation.errors)

    # Directly verify wire parity bit on 7E1 inverted UART for data=0x00 (logical parity=0 -> wire=1)
    c_7e1 = sc.compile_spec(specs[3], validate=False)
    emu = emu_model.Emu()
    emu.load(0, c_7e1.program.words[0])
    emu.start(0)
    emu.host_push(0, 0x00)
    wire = []
    for _ in range(900):
        wire.append(emu.uo_out & 1)
        emu.step()
    start_idx = next(i for i in range(1, len(wire)) if wire[i - 1] == 0 and wire[i] == 1)
    # 60 clocks/bit: sample start(0), 7 data bits(1..7), parity(8), stop(9)
    sampled = [wire[start_idx + i * 60 + 30] for i in range(10)]
    assert sampled == [1, 1, 1, 1, 1, 1, 1, 1, 1, 0]  # start=1, 7 inverted 0s=1, inverted even parity=1, stop=0


@pytest.mark.parametrize("cpol,cpha", [(0, 0), (0, 1), (1, 0), (1, 1)])
def test_clocked_spi_all_four_modes(cpol, cpha):
    spec = {
        "name": f"spi_m{cpol}{cpha}",
        "protocol": "spi",
        "timing": {"bit_rate_hz": 2_000_000, "cpol": cpol, "cpha": cpha},
        "framing": {"bits_per_word": 8, "bit_order": "msb"},
        "dictionary": {"slot": 1, "do_id": 0x21},
        "validation": {"payload_hex": "de ad be ef 01 7e"},
    }
    compiled = sc.compile_spec(spec, validate=True)
    assert compiled.dictionary.race_compatible is True
    assert compiled.dictionary.rules_map["3_redundancy_mode"] == "clocked"
    assert compiled.validation.passed, compiled.validation.errors


def test_clocked_12bit_lsb_fixed_frame():
    spec = {
        "name": "adc_12bit_lsb",
        "protocol": "clocked",
        "timing": {"bit_rate_hz": 1_500_000, "cpol": 0, "cpha": 0, "cs_active_low": False},
        "framing": {"bits_per_word": 12, "bit_order": "lsb", "words_per_frame": 3},
        "dictionary": {"slot": 3, "do_id": 0x44},
        "validation": {"payload": [0xABC, 0x001, 0xFFF]},
    }
    compiled = sc.compile_spec(spec, validate=True)
    assert compiled.validation.passed, compiled.validation.errors


@pytest.mark.parametrize("crc_name,fixed_n", [("crc8", None), ("crc16+ones+inv", 4)])
def test_clocked_spi_with_hardware_crc(crc_name, fixed_n):
    spec = {
        "name": f"spi_{crc_name}",
        "protocol": "spi",
        "timing": {"bit_rate_hz": 2_000_000, "cpol": 0, "cpha": 0},
        "framing": {"bits_per_word": 8, "bit_order": "msb", "crc": crc_name, "words_per_frame": fixed_n},
        "dictionary": {"slot": 1, "do_id": 0x25},
        "validation": {"payload_hex": "deadbeef"},
    }
    compiled = sc.compile_spec(spec, validate=True)
    assert compiled.dictionary.rules_map["7_crc_poly_id"] == crc_name
    assert compiled.validation.passed, compiled.validation.errors
    assert compiled.validation.flags["shared_flags"] & 1


@pytest.mark.parametrize("crc_name,diff,bit_order", [
    ("crc8", False, "lsb"),
    ("crc16+ones+inv", True, "lsb"),
    ("crc15", False, "msb"),
])
def test_manchester_framed_with_crc_and_differential(crc_name, diff, bit_order):
    spec = {
        "name": f"manch_{crc_name}_{bit_order}",
        "protocol": "manchester",
        "timing": {"bit_rate_hz": 2_000_000},
        "framing": {
            "bits_per_word": 8,
            "bit_order": bit_order,
            "sync_header": 0xD5,
            "preamble_bits": 12,
            "crc": crc_name,
            "differential": diff,
        },
        "dictionary": {"slot": 4, "do_id": 0x55},
        "validation": {"payload_hex": "1122334455"},
    }
    compiled = sc.compile_spec(spec, validate=True)
    assert compiled.dictionary.race_compatible is True
    assert compiled.dictionary.rules_map["4_line_code"] == "manchester"
    assert compiled.dictionary.rules_map["7_crc_poly_id"] == crc_name
    assert compiled.validation.passed, compiled.validation.errors
    assert compiled.validation.flags["shared_flags"] & 1


@pytest.mark.parametrize("proto,crc_name", [("nrzi", "crc8"), ("usb", "crc16+ones+inv"), ("usb", "crc5+ones+inv")])
def test_nrzi_and_usb_bit_stuffed_transceiver(proto, crc_name):
    # Include 0xFF bytes in USB payload to genuinely exercise 6-ones bit stuffing and unstuffing!
    spec = {
        "name": f"{proto}_framed",
        "protocol": proto,
        "timing": {"bit_rate_hz": 1_500_000},
        "framing": {
            "bits_per_word": 8,
            "bit_order": "lsb",
            "sync_header": 0x80,
            "crc": crc_name,
            "differential": (proto == "usb"),
        },
        "dictionary": {"slot": 5, "do_id": 0x66},
        "validation": {"payload_hex": "fffe00ff55a5"},
    }
    compiled = sc.compile_spec(spec, validate=True)
    assert compiled.validation.passed, compiled.validation.errors
    assert compiled.validation.flags["t1_stufferr"] is False
    assert compiled.validation.flags["shared_flags"] & 1


# ------------------------------------------------------------------ 8-rule Dictionary & race.s integration
def test_dictionary_loader_bytes_load_into_chip_via_rules_s():
    """Load the compiler's 9-byte dictionary output into emu_model.Emu using the real examples/rules.s firmware."""
    compiled = sc.compile_file(WS2812B_SPEC, validate=False)
    rules_src = open(os.path.join(ROOT, "examples", "rules.s"), encoding="utf-8").read()
    prog = asm.assemble(rules_src)
    emu = emu_model.Emu()
    emu.load(0, prog.words[0])
    emu.start(0)

    raw_bytes = compiled.dictionary.loader_bytes
    idx = 0
    for _ in range(300):
        while idx < len(raw_bytes) and not emu.tx[0].full:
            emu.host_push(0, raw_bytes[idx])
            idx += 1
        emu.step()

    slot = compiled.dictionary.slot
    assert emu.rules.slots[slot] == compiled.dictionary.words
    for reg_name, val in compiled.dictionary.hw_regs.items():
        assert emu.rules.read(slot, isa.SIGS[reg_name]) == val


def test_compiled_uart_dictionary_wins_hardware_race_and_emits_do_frames():
    """End-to-end integration: compile a declarative UART spec, install its 8-rule Dictionary words
    into emu_model running examples/race.s, feed UART bits synthesized by our compiled TX program,
    and decode valid binary Data Objects from uo6 with toolchain/do_parser.py.
    """
    import do_parser

    spec = {
        "name": "race_uart_3m",
        "protocol": "uart",
        "clock_hz": 60_000_000,
        "timing": {"bit_rate_hz": 3_000_000},
        "framing": {"bits_per_word": 8, "bit_order": "lsb", "parity": "none"},
        "dictionary": {"slot": 0, "do_id": 0x42, "mode": "single", "pin_roles": ["data"]},
        "validation": {"payload": list(range(0x10, 0x20))},
    }
    compiled = sc.compile_spec(spec, validate=True)
    assert compiled.validation.passed, compiled.validation.errors
    assert compiled.dictionary.race_compatible is True

    # Run our compiled TX on emu_tx to record the exact 1-wire UART waveform
    emu_tx = emu_model.Emu()
    emu_tx.load(0, compiled.program.words[0])
    emu_tx.start(0)
    payload = list(range(0x10, 0x20))  # 16 bytes (>8 good words needed to win race)
    tx_idx = 0
    wire = []
    for _ in range(4200):
        while tx_idx < len(payload) and not emu_tx.tx[0].full:
            emu_tx.host_push(0, payload[tx_idx])
            tx_idx += 1
        wire.append(emu_tx.uo_out & 1)
        emu_tx.step()
    wire += [1] * 1200

    # Feed that real waveform into emu_rx running examples/race.s with our compiled dictionary slot
    race_src = open(os.path.join(ROOT, "examples", "race.s"), encoding="utf-8").read()
    race_prog = asm.assemble(race_src, defines={"AUTO": 0})
    emu_rx = emu_model.Emu()
    emu_rx.rules.slots[0] = list(compiled.dictionary.words)
    emu_rx.load(0, race_prog.words[0])
    emu_rx.load(1, race_prog.words[1])
    emu_rx.start(0)
    emu_rx.start(1)

    uo6_samples = []
    for bit in wire:
        emu_rx.step(ui_in=bit)
        uo6_samples.append((emu_rx.uo_out >> 6) & 1)
    # Extra clocks to flush trailing DO UART bytes on uo6
    for _ in range(4000):
        emu_rx.step(ui_in=1)
        uo6_samples.append((emu_rx.uo_out >> 6) & 1)

    # Demodulate 3 Mbaud (20 clocks/bit) 8N1 DO stream on uo6
    start = uo6_samples.index(1)
    line = uo6_samples[start:]
    decoded_bytes, t = [], 1
    while (t := next((i for i in range(t, len(line)) if line[i - 1] and not line[i]), len(line))) + 200 <= len(line):
        bits = [line[t + i * 20 + 10] for i in range(10)]
        if not bits[0] and bits[9]:
            decoded_bytes.append(sum(b << i for i, b in enumerate(bits[1:9])))
        t += 191

    frames = do_parser.Parser().feed(bytes(decoded_bytes))
    assert frames and any(f.won for f in frames)
    assert all(f.slot == 0 and f.do_id == 0x42 for f in frames)
    reassembled = b"".join(f.payload for f in frames)
    assert bytes(payload[-6:]) in reassembled


@pytest.mark.parametrize(
    "cpol, cpha, rx_pins, want_roles",
    [
        (0, 0, {}, ["data", "clock", "frame", "-"]),
        (0, 1, {}, ["data", "clock", "frame", "-"]),
        (1, 0, {}, ["data", "clock", "frame", "-"]),
        (1, 1, {"rx": "ui1", "rx_sck": "ui0", "rx_cs": "ui2"}, ["clock", "data", "frame", "-"]),
    ],
)
def test_compiled_spi_all_modes_and_custom_pins_win_hardware_race(cpol, cpha, rx_pins, want_roles):
    """Verify compiled SPI 8-rule Dictionary sets clkinv = cpol^cpha and derives pin_roles from
    ui0..ui3 so examples/race.s cleanly decodes external SPI waveforms with clock-to-out skew."""
    import do_parser

    payload = list(range(0x10, 0x20))
    spec = {
        "name": f"race_spi_m{cpol}{cpha}",
        "protocol": "spi",
        "clock_hz": 60_000_000,
        "timing": {"bit_rate_hz": 1_500_000, "cpol": cpol, "cpha": cpha},
        "framing": {"bits_per_word": 8, "bit_order": "msb", "words_per_frame": 4},
        "pins": rx_pins,
        "dictionary": {"slot": 0, "do_id": 0x21},
        "validation": {"payload": payload},
    }
    compiled = sc.compile_spec(spec, validate=False)
    assert compiled.dictionary.race_compatible is True
    assert compiled.dictionary.rules_map["2_pin_role_map"] == want_roles
    assert compiled.dictionary.rules_map["8_bit_order_polarity"]["clkinv"] is bool(cpol ^ cpha)

    # Synthesize an external SPI waveform where MOSI settles 3 clocks after the shift edge
    data_bit = want_roles.index("data")
    clk_bit = want_roles.index("clock")
    cs_bit = want_roles.index("frame")
    shift_lvl = cpol ^ cpha
    sample_lvl = shift_lvl ^ 1
    half, t_co = 20, 3

    def pack(cs, sck, mosi):
        return (cs << cs_bit) | (sck << clk_bit) | (mosi << data_bit)

    sck, mosi, cs = cpol, 0, 1
    wire = [pack(cs, sck, mosi)] * 40
    for fidx in range(0, len(payload), 4):
        cs = 0
        wire += [pack(cs, sck, mosi)] * half
        for b in payload[fidx : fidx + 4]:
            for bit_i in range(7, -1, -1):
                sck = shift_lvl
                wire += [pack(cs, sck, mosi)] * t_co
                mosi = (b >> bit_i) & 1
                wire += [pack(cs, sck, mosi)] * (half - t_co)
                sck = sample_lvl
                wire += [pack(cs, sck, mosi)] * half
        sck = cpol
        wire += [pack(cs, sck, mosi)] * half
        cs = 1
        wire += [pack(cs, sck, mosi)] * (half * 2)
    idle_bus = pack(1, cpol, 0)
    wire += [idle_bus] * 1000

    race_src = open(os.path.join(ROOT, "examples", "race.s"), encoding="utf-8").read()
    race_prog = asm.assemble(race_src, defines={"AUTO": 0})
    emu_rx = emu_model.Emu()
    emu_rx.rules.slots[0] = list(compiled.dictionary.words)
    emu_rx.load(0, race_prog.words[0])
    emu_rx.load(1, race_prog.words[1])
    emu_rx.start(0)
    emu_rx.start(1)

    uo6_samples = []
    for bus in wire:
        emu_rx.step(ui_in=bus)
        uo6_samples.append((emu_rx.uo_out >> 6) & 1)
    for _ in range(4000):
        emu_rx.step(ui_in=idle_bus)
        uo6_samples.append((emu_rx.uo_out >> 6) & 1)

    start = uo6_samples.index(1)
    line = uo6_samples[start:]
    decoded_bytes, t = [], 1
    while (t := next((i for i in range(t, len(line)) if line[i - 1] and not line[i]), len(line))) + 200 <= len(line):
        bits = [line[t + i * 20 + 10] for i in range(10)]
        if not bits[0] and bits[9]:
            decoded_bytes.append(sum(b << i for i, b in enumerate(bits[1:9])))
        t += 191

    frames = do_parser.Parser().feed(bytes(decoded_bytes))
    assert frames and any(f.won for f in frames)
    assert all(f.slot == 0 and f.do_id == 0x21 for f in frames)
    assert bytes(payload) in b"".join(f.payload for f in frames)


def test_dictionary_pin_roles_and_race_compatibility_accuracy():
    """Verify automatic ui0..ui3 pin_roles mapping and exact race_compatible boundaries."""
    c_u1 = sc.compile_spec(
        {
            "name": "uart_on_ui1",
            "protocol": "uart",
            "timing": {"bit_rate_hz": 1_000_000},
            "pins": {"tx": "uo1", "rx": "ui1"},
        },
        validate=False,
    )
    assert c_u1.dictionary.rules_map["2_pin_role_map"] == ["-", "data", "-", "-"]
    assert c_u1.dictionary.race_compatible is True

    # Non-race.s configurations must report race_compatible = False
    for bad_race_spec in (
        {
            "name": "spi_cs_high",
            "protocol": "spi",
            "timing": {"bit_rate_hz": 1_500_000, "cs_active_low": False},
        },
        {
            "name": "spi_with_crc",
            "protocol": "spi",
            "timing": {"bit_rate_hz": 2_000_000},
            "framing": {"crc": "crc8"},
        },
        {
            "name": "manch_idle_high",
            "protocol": "manchester",
            "timing": {"bit_rate_hz": 2_000_000},
            "framing": {"idle_level": 1},
        },
    ):
        c = sc.compile_spec(bad_race_spec, validate=False)
        assert c.dictionary.race_compatible is False, bad_race_spec["name"]


@pytest.mark.parametrize("proto,crc_name", [("nrzi", "crc8"), ("usb", "crc5+ones+inv"), ("usb", "crc16+ones+inv")])
def test_nrzi_and_usb_10mhz_fixed_frame_crc(proto, crc_name):
    """Verify 10 MHz (6 clocks/bit) NRZI/USB fixed-frame + CRC uses fused clrerr|crc and passes cleanly."""
    spec = {
        "name": f"{proto}_10m_{crc_name}",
        "protocol": proto,
        "timing": {"symbol_clocks": 6},
        "framing": {"bits_per_word": 8, "words_per_frame": 2, "crc": crc_name},
        "validation": {"payload_hex": "ffff55aa"},
    }
    compiled = sc.compile_spec(spec, validate=True)
    assert "clrerr | crc" in compiled.assembly
    assert compiled.validation.passed, compiled.validation.errors
    assert compiled.validation.flags["t0_overrun"] is False
    assert compiled.validation.flags["t1_stufferr"] is False
    assert compiled.validation.flags["shared_flags"] & 1


def test_validator_catches_out_of_spec_ws2812b_pulse_timing():
    """Negative control: tampering with compiled TX pll_d so pulses exceed +/-150 ns MUST fail validation."""
    compiled = sc.compile_file(WS2812B_SPEC, validate=False)
    # Replace `sput pll_d, 3` with `sput pll_d, 5` (+67% slower -> T0H = 667 ns, way outside 400 +/- 150 ns)
    bad_asm = compiled.assembly.replace(".equ TX_D     3", ".equ TX_D     5")
    bad_prog = asm.assemble(bad_asm)
    tampered = sc.CompiledProtocol(
        spec=compiled.spec,
        tx_pll=compiled.tx_pll,
        rx_pll=compiled.rx_pll,
        pulse_width_plan=compiled.pulse_width_plan,
        dictionary=compiled.dictionary,
        assembly=bad_asm,
        program=bad_prog,
        hex_image=asm.hex_image(bad_prog),
        listing=asm.listing(bad_prog),
    )
    report = sc.validate_compiled(tampered)
    assert report.passed is False
    assert any("outside" in err or "mismatch" in err for err in report.errors)


def test_manchester_10base_t_10mhz_differential_and_long_preamble():
    """Verify exact 10 MHz (3-clock half-bit) 10BASE-T-rate Manchester with 32-bit preamble and CRC-16."""
    spec = {
        "name": "manch_10m_diff",
        "protocol": "manchester",
        "clock_hz": 60_000_000,
        "timing": {"bit_rate_hz": 10_000_000},
        "framing": {
            "bits_per_word": 8,
            "bit_order": "lsb",
            "differential": True,
            "preamble_bits": 32,
            "sync_header": 0xD5,
            "crc": "crc16+ones+inv",
        },
        "validation": {"payload_hex": "deadbeef01"},
    }
    compiled = sc.compile_spec(spec, validate=True)
    assert (compiled.tx_pll.n, compiled.tx_pll.d) == (1, 3)
    assert (compiled.rx_pll.n, compiled.rx_pll.d) == (2, 9)
    assert compiled.validation.passed, compiled.validation.errors
    assert compiled.validation.flags["t0_overrun"] is False
    assert compiled.validation.flags["shared_flags"] & 1


def test_nrzi_non_8bit_crc_and_idle_low_wire_polarity():
    """Verify NRZI/USB with non-8-bit words dividing CRC width (16b/CRC-16, 4b/CRC-8) and idle_level=0."""
    for bits, crc_name, payload in (
        (16, "crc16", [0x1234, 0xABCD]),
        (4, "crc8", [0xA, 0x5, 0xF, 0x1]),
    ):
        spec = {
            "name": f"nrzi_{bits}b_{crc_name}",
            "protocol": "nrzi",
            "timing": {"bit_rate_hz": 1_500_000},
            "framing": {"bits_per_word": bits, "crc": crc_name},
            "validation": {"payload": payload},
        }
        c = sc.compile_spec(spec, validate=True)
        assert c.validation.passed, c.validation.errors

    # Verify idle_level=0 genuinely idles LOW on TX and begins with a rising edge
    idle0_spec = {
        "name": "nrzi_idle_low",
        "protocol": "nrzi",
        "timing": {"bit_rate_hz": 1_500_000},
        "framing": {"idle_level": 0, "crc": "crc8"},
        "validation": {"payload_hex": "a53c"},
    }
    c0 = sc.compile_spec(idle0_spec, validate=True)
    assert c0.validation.passed, c0.validation.errors
    emu = emu_model.Emu()
    emu.load(0, c0.program.words[0])
    emu.start(0)
    for _ in range(16):
        emu.step()
        assert (emu.uo_out & 1) == 0
    for b in (2, 0xA5, 0x3C):
        emu.host_push(0, b)
    wire = []
    for _ in range(300):
        wire.append(emu.uo_out & 1)
        emu.step()
    first_edge = next((wire[i - 1], wire[i]) for i in range(1, len(wire)) if wire[i] != wire[i - 1])
    assert first_edge == (0, 1)


def test_uart_exact_framing_cycle_budgets_and_multi_frame_fixed_protocols():
    """Verify tight UART stop-bit/RX-push boundaries and multi-frame fixed-length CRC validation."""
    # 9E1 at 12 clk/bit, 9E2 at 10 clk/bit, and 7E1 inverted at 12 clk/bit all meet their exact budgets
    for name, spec in (
        (
            "uart_9e1_12clk",
            {
                "protocol": "uart",
                "timing": {"symbol_clocks": 12},
                "framing": {"bits_per_word": 9, "parity": "even"},
                "validation": {"payload": [0x155, 0x0AA, 0x1FF, 0x000]},
            },
        ),
        (
            "uart_9e2_10clk",
            {
                "protocol": "uart",
                "timing": {"symbol_clocks": 10},
                "framing": {"bits_per_word": 9, "parity": "even", "stop_bits": 2},
                "validation": {"payload": [0x155, 0x0AA, 0x1FF]},
            },
        ),
        (
            "uart_7e1_inv_12clk",
            {
                "protocol": "uart",
                "timing": {"symbol_clocks": 12},
                "framing": {"bits_per_word": 7, "parity": "even", "idle_level": 0},
                "validation": {"payload": [0x55, 0x2A, 0x7F]},
            },
        ),
    ):
        c = sc.compile_spec(spec, validate=True)
        assert c.validation.passed, (name, c.validation.errors)

    # Multi-frame fixed-length validation (2 frames x 2 bytes each) with per-frame CRC
    for proto, crc_name in (
        ("spi", "crc8"),
        ("manchester", "crc8"),
        ("nrzi", "crc8"),
        ("usb", "crc5+ones+inv"),
    ):
        spec = {
            "name": f"{proto}_2x2_{crc_name}",
            "protocol": proto,
            "timing": {"bit_rate_hz": 2_000_000},
            "framing": {"bits_per_word": 8, "words_per_frame": 2, "crc": crc_name},
            "validation": {"payload_hex": "ff55a53c"},
        }
        c = sc.compile_spec(spec, validate=True)
        assert c.validation.passed, (proto, c.validation.errors)


def test_usb_multi_frame_bit_stuffing_reset_and_high_speed_spi_budgets():
    """Verify USB resets 5/6-ones stuffing state cleanly between frames across sync headers,
    bit orders, and polarities, and verify 10 MHz SPI RX inter-word cycle budgets."""
    usb_cases = [
        # Trailing 5 ones (0xF8 LSB, 0x1F MSB) and 6 ones (0xFC, 0xFF) across frames
        {"bits_per_word": 8, "words_per_frame": 2, "crc": "", "payload_hex": "00f800f8"},
        {"bits_per_word": 8, "words_per_frame": 2, "sync_header": 0x55, "crc": "", "payload_hex": "00f800f8"},
        {"bits_per_word": 8, "words_per_frame": 2, "sync_header": 0x7E, "crc": "", "payload_hex": "00fc00fc"},
        {"bits_per_word": 8, "bit_order": "msb", "words_per_frame": 2, "sync_header": 0xAA, "crc": "", "payload_hex": "001f001f"},
        {"bits_per_word": 8, "idle_level": 0, "words_per_frame": 2, "crc": "", "payload_hex": "00f800f8"},
        {"bits_per_word": 8, "words_per_frame": 2, "crc": "crc16+ones+inv", "payload_hex": "00f8ffff00f8"},
    ]
    for i, cfg in enumerate(usb_cases):
        pay = cfg.pop("payload_hex")
        spec = {
            "name": f"usb_stuff_reset_{i}",
            "protocol": "usb",
            "timing": {"bit_rate_hz": 1_500_000},
            "framing": cfg,
            "validation": {"payload_hex": pay},
        }
        c = sc.compile_spec(spec, validate=True)
        assert c.validation.passed, (i, c.validation.errors)
        assert c.validation.flags["t1_stufferr"] is False

    # 10 MHz SPI passes for 7b LSB, 8b, 12b MSB, and 16b; 7.5 MHz passes for 12b LSB
    for name, rate, bits, order, payload in (
        ("spi_10m_7b_lsb", 10_000_000, 7, "lsb", [0x55, 0x2A, 0x7F]),
        ("spi_10m_8b_lsb", 10_000_000, 8, "lsb", [0xDE, 0xAD, 0xBE, 0xEF]),
        ("spi_10m_12b_msb", 10_000_000, 12, "msb", [0xABC, 0x123, 0xFFF]),
        ("spi_10m_16b_msb", 10_000_000, 16, "msb", [0x1234, 0xABCD, 0xFFFF]),
        ("spi_7p5m_12b_lsb", 7_500_000, 12, "lsb", [0xABC, 0x123, 0xFFF]),
    ):
        c = sc.compile_spec(
            {
                "name": name,
                "protocol": "spi",
                "timing": {"bit_rate_hz": rate},
                "framing": {"bits_per_word": bits, "bit_order": order},
                "validation": {"payload": payload},
            },
            validate=True,
        )
        assert c.validation.passed, (name, c.validation.errors)


def test_manchester_multiframe_msb_eof_and_spi_crc_cycle_budgets():
    """Verify Manchester idle-low EOF preserves MSB-first multi-frame sync across sync headers
    and tight peeled TX rates, and verify SPI+CRC high-speed RX inter-word cycle budgets."""
    manch_cases = [
        # 10 MHz MSB-first 2-frame Manchester with 0xD5, 0xFE, 0xFF sync headers & CRC-16
        ("manch_10m_msb_d5", 10_000_000, 8, "msb", 0xD5, True, "crc16+ones+inv", [0x5A, 0xC3, 0x5A, 0xC3]),
        ("manch_2m_msb_fe", 2_000_000, 8, "msb", 0xFE, False, "crc8", [0x5A, 0xC3, 0x5A, 0xC3]),
        ("manch_2m_msb_ff", 2_000_000, 8, "msb", 0xFF, False, "crc8", [0x11, 0x22, 0x33, 0x44]),
        # Tight non-8-bit peeled TX word boundaries: 7b MSB @ 7.5 MHz, 16b MSB @ 6 MHz, 12b MSB @ 5 MHz
        ("manch_7p5m_7b_msb", 7_500_000, 7, "msb", 0xD5, False, "crc8", [0x55, 0x2A, 0x7F, 0x01]),
        ("manch_6m_16b_msb", 6_000_000, 16, "msb", 0xD5, False, "crc16+ones+inv", [0x1234, 0xABCD, 0x5A5A, 0x00FF]),
        ("manch_5m_12b_msb", 5_000_000, 12, "msb", 0xD5, False, "crc8", [0xABC, 0x123, 0xFFF, 0x001]),
    ]
    for name, rate, bits, order, sync, diff, crc_name, payload in manch_cases:
        c = sc.compile_spec(
            {
                "name": name,
                "protocol": "manchester",
                "timing": {"bit_rate_hz": rate},
                "framing": {
                    "bits_per_word": bits,
                    "bit_order": order,
                    "sync_header": sync,
                    "differential": diff,
                    "words_per_frame": 2,
                    "crc": crc_name,
                },
                "validation": {"payload": payload},
            },
            validate=True,
        )
        assert c.validation.passed, (name, c.validation.errors)
        assert c.validation.flags["t0_overrun"] is False
        assert c.validation.flags["shared_flags"] & 1

    # SPI+CRC passes whenever data-to-CRC and intra-CRC word boundaries meet RX push_n + 7 budget
    spi_crc_cases = [
        ("spi_10m_8b_crc8", 10_000_000, 8, "msb", "crc8", [0xDE, 0xAD, 0xBE, 0xEF]),
        ("spi_10m_16b_crc16", 10_000_000, 16, "msb", "crc16+ones+inv", [0x1234, 0xABCD, 0x55AA, 0x00FF]),
        ("spi_6m_8b_crc16", 6_000_000, 8, "msb", "crc16+ones+inv", [0xDE, 0xAD, 0xBE, 0xEF]),
        ("spi_6m_12b_msb_crc16", 6_000_000, 12, "msb", "crc16+ones+inv", [0xABC, 0x123, 0xFFF, 0x000]),
    ]
    for name, rate, bits, order, crc_name, payload in spi_crc_cases:
        c = sc.compile_spec(
            {
                "name": name,
                "protocol": "spi",
                "timing": {"bit_rate_hz": rate},
                "framing": {"bits_per_word": bits, "bit_order": order, "words_per_frame": 2, "crc": crc_name},
                "validation": {"payload": payload},
            },
            validate=True,
        )
        assert c.validation.passed, (name, c.validation.errors)
        assert c.validation.flags["shared_flags"] & 1


def test_fractional_uart_manchester_idle_high_and_pwm_single_shot_rx():
    """Verify exact fractional UART thalf/phase budget, idle-high Manchester framing,
    and single-shot n=1 RX sampling for fractional pulse-width clocks."""
    # Fractional UART: 8.75 clk/bit 8E1 satisfies t_tx_min - t_rx_stop >= 4 and validates cleanly
    c_875 = sc.compile_spec(
        {
            "name": "uart_8e1_frac8p75",
            "protocol": "uart",
            "timing": {"symbol_clocks": "8.75"},
            "framing": {"bits_per_word": 8, "parity": "even"},
            "validation": {"payload": [0xFF, 0x00, 0x55, 0xAA]},
        },
        validate=True,
    )
    assert (c_875.tx_pll.n, c_875.tx_pll.d) == (4, 35)
    assert c_875.validation.passed, c_875.validation.errors

    # Idle-high Manchester (LSB & MSB, multi-frame + CRC): TX genuinely idles HIGH and uses 0x2A default SFD
    for order in ("lsb", "msb"):
        c_m1 = sc.compile_spec(
            {
                "name": f"manch_idle1_{order}",
                "protocol": "manchester",
                "timing": {"bit_rate_hz": 2_000_000},
                "framing": {"idle_level": 1, "bit_order": order, "words_per_frame": 2, "crc": "crc8"},
                "validation": {"payload_hex": "a53c815a"},
            },
            validate=True,
        )
        assert c_m1.spec.framing["sync_header"] == 0x2A
        assert c_m1.validation.passed, (order, c_m1.validation.errors)
        emu = emu_model.Emu()
        emu.load(0, c_m1.program.words[0])
        emu.start(0)
        for _ in range(10):
            emu.step()
        assert (emu.uo_out & 1) == 1

    # Pulse-width RX uses single-shot tstart every bit -> n=1 exact nearest clock (48 MHz WS2812B: 28.8 -> 29 clks)
    c_pw48 = sc.compile_spec(
        {
            "name": "ws2812b_48m_rx_singleshot",
            "protocol": "pulse_width",
            "clock_hz": 48_000_000,
            "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 450, "tolerance_ns": 150, "reset_us": 20},
            "validation": {"payload_hex": "a53c"},
        },
        validate=True,
    )
    assert (c_pw48.rx_pll.n, c_pw48.rx_pll.d) == (1, 29)
    assert c_pw48.pulse_width_plan.realized_ns["rx_sample_ns"] == pytest.approx(29 * 1e9 / 48_000_000)
    assert c_pw48.validation.passed, c_pw48.validation.errors


def test_differential_tx_synthesis_and_validator_polarity_check():
    """Verify differential TX synthesis (outdiff + complementary partner pin) and cycle-accurate
    validator verification across UART, pulse_width (multi-tick & compact), Manchester, NRZI, and USB."""
    diff_specs = [
        (
            "uart_diff_8e1",
            {
                "protocol": "uart",
                "timing": {"bit_rate_hz": 2_000_000},
                "framing": {"bits_per_word": 8, "parity": "even", "differential": True},
                "validation": {"payload_hex": "a53c815a"},
            },
        ),
        (
            "uart_diff_idle0",
            {
                "protocol": "uart",
                "timing": {"bit_rate_hz": 2_000_000},
                "framing": {"bits_per_word": 8, "idle_level": 0, "differential": True},
                "validation": {"payload_hex": "deadbeef"},
            },
        ),
        (
            "pw_diff_ws2812b",
            {
                "protocol": "pulse_width",
                "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 450, "tolerance_ns": 150, "reset_us": 20},
                "framing": {"bits_per_word": 8, "bit_order": "msb", "differential": True},
                "validation": {"payload_hex": "ff0055a5"},
            },
        ),
        (
            "pw_diff_compact_idle1",
            {
                "protocol": "pulse_width",
                "timing": {
                    "t0h_ns": 400,
                    "t0l_ns": 850,
                    "t1h_ns": 800,
                    "t1l_ns": 450,
                    "tolerance_ns": 150,
                    "reset_us": 20,
                    "prefer_compact": True,
                },
                "framing": {"bits_per_word": 8, "bit_order": "msb", "idle_level": 1, "differential": True},
                "validation": {"payload_hex": "55aa33"},
            },
        ),
        (
            "manch_diff",
            {
                "protocol": "manchester",
                "timing": {"bit_rate_hz": 2_000_000},
                "framing": {"differential": True, "crc": "crc8"},
                "validation": {"payload_hex": "112233"},
            },
        ),
        (
            "nrzi_diff",
            {
                "protocol": "nrzi",
                "timing": {"bit_rate_hz": 1_500_000},
                "framing": {"differential": True, "crc": "crc8"},
                "validation": {"payload_hex": "a53c"},
            },
        ),
        (
            "usb_diff",
            {
                "protocol": "usb",
                "timing": {"bit_rate_hz": 1_500_000},
                "framing": {"differential": True, "crc": "crc16+ones+inv"},
                "validation": {"payload_hex": "ff55a5"},
            },
        ),
    ]
    for name, spec in diff_specs:
        c = sc.compile_spec(spec, validate=True)
        assert "outdiff" in c.assembly, name
        assert c.dictionary.rules_map["3_redundancy_mode"] == "differential"
        assert c.validation.passed, (name, c.validation.errors)
        assert c.validation.timing_measurements["differential_verified"] is True

    # Negative control: replacing outdiff with single-ended out must be caught by validator
    c_u = sc.compile_spec(diff_specs[0][1], validate=False)
    bad_asm = c_u.assembly.replace("outdiff", "out")
    bad_prog = asm.assemble(bad_asm)
    tampered = sc.CompiledProtocol(
        spec=c_u.spec,
        tx_pll=c_u.tx_pll,
        rx_pll=c_u.rx_pll,
        pulse_width_plan=c_u.pulse_width_plan,
        dictionary=c_u.dictionary,
        assembly=bad_asm,
        program=bad_prog,
        hex_image=asm.hex_image(bad_prog),
        listing=asm.listing(bad_prog),
    )
    rep = sc.validate_compiled(tampered)
    assert rep.passed is False
    assert any("differential partner pin" in err for err in rep.errors)


def test_pulse_width_joint_tx_rx_threshold_guard_and_non_ui03_race_compat():
    """Verify pulse_width rejects compact candidates whose realized T0H would cross the spec's
    nominal (T0H+T1H)/2 decision threshold (falling back to a valid multi-tick candidate instead),
    and verify race_compatible is False for RX pins outside ui0..ui3."""
    c_guard = sc.compile_spec(
        {
            "name": "pw_compact_threshold_guard",
            "protocol": "pulse_width",
            "clock_hz": 60_000_000,
            "timing": {
                "t0h_ns": 250,
                "t1h_ns": 520,
                "bit_period_ns": 1200,
                "tolerance_ns": 280,
                "prefer_compact": True,
                "reset_us": 10,
            },
            "validation": {"payload_hex": "a53c815a"},
        },
        validate=True,
    )
    # Compact m=3 would emit T0H=400 ns > nominal midpoint 385 ns, so compiler skips it for multi-tick
    assert c_guard.pulse_width_plan.compact is False
    assert c_guard.pulse_width_plan.realized_ns["t0h_ns"] < 385.0 < c_guard.pulse_width_plan.realized_ns["t1h_ns"]
    assert c_guard.validation.passed, c_guard.validation.errors

    # RX pins outside ui0..ui3 (ui4 or uio*) cannot be observed by race.s
    for non_ui03_spec in (
        {"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "pins": {"tx": "uo0", "rx": "ui4"}},
        {"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "pins": {"tx": "uio0", "rx": "uio1"}},
        {
            "protocol": "spi",
            "timing": {"bit_rate_hz": 2_000_000},
            "pins": {"mosi": "uio0", "sck": "uio1", "cs": "uio2", "rx": "uio3", "rx_sck": "uio4", "rx_cs": "uio5"},
        },
    ):
        c = sc.compile_spec(non_ui03_spec, validate=True)
        assert c.dictionary.race_compatible is False
        assert c.validation.passed, c.validation.errors


def test_race_compatibility_pin_role_mismatch_and_speed_limits_plus_manchester_race():
    """Verify race_compatible enforces exact pin_roles alignment with spec.pins and race.s
    speed budgets (>=5 clks/half-bit SPI, >=4 clks/half-bit Manchester), and verify compiled
    Manchester+CRC dictionary rules win examples/race.s end-to-end."""
    import do_parser

    # Mismatched explicit pin_roles or speeds beyond race.s budget must report race_compatible = False
    for spec in (
        {
            "protocol": "uart",
            "timing": {"bit_rate_hz": 1_000_000},
            "pins": {"tx": "uo0", "rx": "ui0"},
            "dictionary": {"pin_roles": ["-", "data"]},
        },
        {
            "protocol": "spi",
            "timing": {"bit_rate_hz": 2_000_000},
            "pins": {"rx": "ui0", "rx_sck": "ui1", "rx_cs": "ui2"},
            "dictionary": {"mode": "clocked", "pin_roles": ["clock", "data", "frame"]},
        },
        {"protocol": "spi", "timing": {"symbol_clocks": 4}},  # 7.5 MHz SPI exceeds race.s 5-clk half-bit budget
        {"protocol": "manchester", "timing": {"symbol_clocks": 3}},  # 10 MHz Manchester exceeds race.s 4-clk half-bit budget
    ):
        c = sc.compile_spec(spec, validate=False)
        assert c.dictionary.race_compatible is False, spec

    # Boundary speeds that DO fit race.s (6 MHz SPI = 5 clks/half-bit, 7.5 MHz Manchester = 4 clks/half-bit)
    assert sc.compile_spec({"protocol": "spi", "timing": {"symbol_clocks": 5}}, validate=False).dictionary.race_compatible is True
    assert sc.compile_spec({"protocol": "manchester", "timing": {"symbol_clocks": 4}}, validate=False).dictionary.race_compatible is True

    # End-to-end Manchester + CRC-8 dictionary integration with examples/race.s
    pay = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66]
    c_m = sc.compile_spec(
        {
            "name": "race_manch_crc8",
            "protocol": "manchester",
            "timing": {"symbol_clocks": 4},
            "framing": {"bits_per_word": 8, "bit_order": "lsb", "words_per_frame": 2, "crc": "crc8"},
            "dictionary": {"slot": 0, "do_id": 0x55, "pin_roles": ["DATA"]},
            "validation": {"payload": pay},
        },
        validate=True,
    )
    assert c_m.dictionary.race_compatible is True
    assert c_m.dictionary.rules_map["2_pin_role_map"] == ["data", "-", "-", "-"]
    assert c_m.validation.passed, c_m.validation.errors

    emu_tx = emu_model.Emu()
    emu_tx.load(0, c_m.program.words[0])
    emu_tx.start(0)
    idx, wire = 0, []
    for _ in range(4000):
        while idx < len(pay) and not emu_tx.tx[0].full:
            emu_tx.host_push(0, pay[idx])
            idx += 1
        wire.append(emu_tx.uo_out & 1)
        emu_tx.step()
    wire += [0] * 600

    race_src = open(os.path.join(ROOT, "examples", "race.s"), encoding="utf-8").read()
    race_prog = asm.assemble(race_src, defines={"AUTO": 0})
    emu_rx = emu_model.Emu()
    emu_rx.rules.slots[0] = list(c_m.dictionary.words)
    emu_rx.load(0, race_prog.words[0])
    emu_rx.load(1, race_prog.words[1])
    emu_rx.start(0)
    emu_rx.start(1)
    uo6 = []
    for b in wire:
        emu_rx.step(ui_in=b)
        uo6.append((emu_rx.uo_out >> 6) & 1)
    for _ in range(3000):
        emu_rx.step(ui_in=0)
        uo6.append((emu_rx.uo_out >> 6) & 1)

    line = uo6[uo6.index(1) :]
    decoded, t = [], 1
    while (t := next((i for i in range(t, len(line)) if line[i - 1] and not line[i]), len(line))) + 200 <= len(line):
        bits = [line[t + i * 20 + 10] for i in range(10)]
        if not bits[0] and bits[9]:
            decoded.append(sum(b << i for i, b in enumerate(bits[1:9])))
        t += 191
    frames = do_parser.Parser().feed(bytes(decoded))
    assert frames and any(f.won for f in frames)
    assert all(f.slot == 0 and f.do_id == 0x55 for f in frames)
    assert bytes(pay) in b"".join(f.payload for f in frames)


def test_pulse_width_reset_and_consistent_timing_normalization():
    """Verify pulse_width reset_ns/reset_us edge values (None, 0, '0', consistent pair)
    and consistent multi-field timing specs for non-pulse-width protocols."""
    for extra in (
        {"reset_us": None},
        {"reset_ns": None, "reset_us": None},
        {"reset_us": "0"},
        {"reset_ns": 50_000, "reset_us": 50},
    ):
        spec = {
            "protocol": "pulse_width",
            "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 450, **extra},
            "validation": {"payload_hex": "a5"},
        }
        c = sc.compile_spec(spec, validate=False)
        want_rst = 50_000 if extra.get("reset_us") == 50 else 0
        assert c.spec.timing["reset_ns"] == want_rst

    # Consistent multi-field UART timing passes
    c_u = sc.compile_spec(
        {"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000, "bit_period_ns": 1000, "symbol_clocks": 60}},
        validate=False,
    )
    assert (c_u.tx_pll.n, c_u.tx_pll.d) == (1, 60)


def test_uart_fractional_race_window_and_tx_only_full_frame_validation():
    """Verify race_compatible enforces race.s's exact 4-clock post-stop-sample UART window
    at fractional rates (rejecting 8.25/8.75 8N1 while accepting 8.5 8N1 and 8.25 8N2),
    and verify loopback=False simulates complete CRC/stuffing/EOF tails without truncation."""
    import do_parser

    # 8.25 and 8.75 clks/bit with 1 stop bit leave only 3 clocks before next start edge (< 4 needed by race.s)
    for sym in ("8.25", "8.75"):
        c = sc.compile_spec(
            {
                "protocol": "uart",
                "timing": {"symbol_clocks": sym},
                "framing": {"bits_per_word": 8, "bit_order": "lsb", "stop_bits": 1},
            },
            validate=True,
        )
        assert c.validation.passed, (sym, c.validation.errors)
        assert c.dictionary.race_compatible is False, sym

    # 8.5 8N1 and 8.25 8N2 satisfy the 4-clock race.s window and win examples/race.s end-to-end
    race_src = open(os.path.join(ROOT, "examples", "race.s"), encoding="utf-8").read()
    race_prog = asm.assemble(race_src, defines={"AUTO": 0})
    pay = list(range(0x10, 0x20))
    for sym, stop_bits in (("8.5", 1), ("8.25", 2)):
        c = sc.compile_spec(
            {
                "protocol": "uart",
                "timing": {"symbol_clocks": sym},
                "framing": {"bits_per_word": 8, "bit_order": "lsb", "stop_bits": stop_bits},
                "dictionary": {"slot": 0, "do_id": 0x43},
                "validation": {"payload": pay},
            },
            validate=True,
        )
        assert c.validation.passed, (sym, stop_bits, c.validation.errors)
        assert c.dictionary.race_compatible is True, (sym, stop_bits)

        emu_tx = emu_model.Emu()
        emu_tx.load(0, c.program.words[0])
        emu_tx.start(0)
        tx_i, wire = 0, []
        for _ in range(2500):
            while tx_i < len(pay) and not emu_tx.tx[0].full:
                emu_tx.host_push(0, pay[tx_i])
                tx_i += 1
            wire.append(emu_tx.uo_out & 1)
            emu_tx.step()
        wire += [1] * 800

        emu_rx = emu_model.Emu()
        emu_rx.rules.slots[0] = list(c.dictionary.words)
        emu_rx.load(0, race_prog.words[0])
        emu_rx.load(1, race_prog.words[1])
        emu_rx.start(0)
        emu_rx.start(1)
        uo6 = []
        for b in wire:
            emu_rx.step(ui_in=b)
            uo6.append((emu_rx.uo_out >> 6) & 1)
        for _ in range(5000):
            emu_rx.step(ui_in=1)
            uo6.append((emu_rx.uo_out >> 6) & 1)
        line = uo6[uo6.index(1) :]
        dec, t = [], 1
        while (t := next((i for i in range(t, len(line)) if line[i - 1] and not line[i]), len(line))) + 200 <= len(line):
            bs = [line[t + i * 20 + 10] for i in range(10)]
            if not bs[0] and bs[9]:
                dec.append(sum(b << i for i, b in enumerate(bs[1:9])))
            t += 191
        frames = do_parser.Parser().feed(bytes(dec))
        assert frames and any(f.won for f in frames), (sym, stop_bits)
        assert bytes(pay[-6:]) in b"".join(f.payload for f in frames), (sym, stop_bits)

    # loopback=False must simulate the full frame including CRC-16, stuffing, and EOF (same TX edge count as loopback=True)
    for proto, extra in (
        ("spi", {"timing": {"bit_rate_hz": 2_000_000}, "framing": {"crc": "crc16+ones+inv", "words_per_frame": 2}, "validation": {"payload_hex": "a53c"}}),
        ("manchester", {"timing": {"bit_rate_hz": 2_000_000}, "framing": {"crc": "crc16+ones+inv", "differential": True, "preamble_bits": 32, "eof_idle_symbols": 16}, "validation": {"payload_hex": "a5"}}),
        ("nrzi", {"timing": {"bit_rate_hz": 2_000_000}, "framing": {"crc": "crc16+ones+inv", "differential": True}, "validation": {"payload_hex": "a5"}}),
        ("usb", {"timing": {"bit_rate_hz": 2_000_000}, "framing": {"crc": "crc16+ones+inv", "differential": True}, "validation": {"payload_hex": "ffff"}}),
    ):
        spec_lb = {"protocol": proto, **extra, "validation": {**extra["validation"], "loopback": True}}
        spec_tx = {"protocol": proto, **extra, "validation": {**extra["validation"], "loopback": False}}
        c_lb = sc.compile_spec(spec_lb, validate=True)
        c_tx = sc.compile_spec(spec_tx, validate=True)
        assert c_lb.validation.passed and c_tx.validation.passed, (proto, c_tx.validation.errors)
        assert c_tx.validation.timing_measurements["tx_edge_count"] == c_lb.validation.timing_measurements["tx_edge_count"], proto
        if extra["framing"].get("differential"):
            assert c_tx.validation.timing_measurements["differential_verified"] is True, proto


# ------------------------------------------------------------------ Pure-Python YAML fallback & error handling
def test_simple_yaml_fallback_parser():
    yaml_text = """
# comment
name: fallback_uart
description: "UART #1 fallback test"  # trailing comment
protocol: uart
clock_hz: 60000000
timing:
  bit_rate_hz: 1000000
framing:
  bits_per_word: 8
  bit_order: lsb
dictionary:
  slot: 0
  pin_roles: [data]
validation: {}
"""
    parsed = sc._parse_simple_yaml(yaml_text)
    assert parsed["description"] == "UART #1 fallback test"
    assert parsed["validation"] == {}
    compiled = sc.compile_spec(parsed, validate=True)
    assert compiled.validation.passed, compiled.validation.errors


@pytest.mark.parametrize(
    "bad_spec, msg",
    [
        ({"protocol": "bluetooth", "timing": {"bit_rate_hz": 1_000_000}}, "unsupported protocol"),
        ({"protocol": "uart", "timing": {}}, "requires 'bit_rate_hz'"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "pins": {"rx": "ui5"}}, "reserved for the host SPI"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "pins": {"tx": "uo7"}}, "reserved for the host SPI"),
        ({"protocol": "spi", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"differential": True}}, "does not support differential"),
        (
            {
                "protocol": "uart",
                "timing": {"bit_rate_hz": 1_000_000},
                "framing": {"differential": True},
                "pins": {"tx": "uio0", "rx": "uio1"},
            },
            "collides with rx pin",
        ),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "pins": {"tx": "ui0"}}, "input-only"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "pins": {"rx": "uo0"}}, "output-only"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "dictionary": {"slot": 9}}, "slot must be 0..7"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "framing": {"bits_per_word": 17}}, "1..16"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "framing": {"crc": "crc99"}}, "unsupported CRC"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "framing": {"crc": "crc8"}}, "does not support framed CRC"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "framing": {"line_code": "manchester"}}, "requires line_code='levels'"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 15_000_000}}, "must be >= 8 clocks"),
        (
            {"protocol": "uart", "timing": {"bit_rate_hz": 6_000_000}, "framing": {"bits_per_word": 9, "parity": "even"}},
            "must be >= 12 clocks",
        ),
        (
            {"protocol": "uart", "timing": {"bit_rate_hz": 6_000_000}, "framing": {"bits_per_word": 7, "parity": "even", "idle_level": 0}},
            "must be >= 12 clocks",
        ),
        (
            {"protocol": "uart", "timing": {"symbol_clocks": "8.25"}, "framing": {"bits_per_word": 8, "parity": "even"}},
            "violates 8-clock TX/RX framing budget",
        ),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 115201, "tolerance_ppm": 0.001}}, "exceeds tolerance_ppm"),
        ({"protocol": "uart", "clock_hz": "fast", "timing": {"bit_rate_hz": 115200}}, "must be an integer"),
        ({"protocol": "uart", "clock_hz": True, "timing": {"bit_rate_hz": 115200}}, "must be an integer"),
        ({"protocol": "uart", "timing": "bad"}, "must be a mapping"),
        ({"protocol": "manchester", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"preamble_bits": 0}}, "preamble_bits"),
        ({"protocol": "manchester", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"eof_idle_symbols": 1}}, "eof_idle_symbols"),
        ({"protocol": "manchester", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"sync_header": 0}}, "cannot be 0x00"),
        (
            {"protocol": "manchester", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"idle_level": 1, "sync_header": 0xFF}},
            "cannot be 0xff",
        ),
        (
            {"protocol": "manchester", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"idle_level": 1, "sync_header": 0xD5}},
            "collides with idle/preamble",
        ),
        ({"protocol": "manchester", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"sync_header": 0x55}}, "collides with idle/preamble"),
        ({"protocol": "manchester", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"sync_header": 0xAA}}, "collides with idle/preamble"),
        (
            {"protocol": "manchester", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"bit_order": "msb", "sync_header": 0x01}},
            "collides with idle/preamble",
        ),
        (
            {"protocol": "manchester", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"bit_order": "lsb", "sync_header": 0x80}},
            "collides with idle/preamble",
        ),
        (
            {
                "protocol": "pulse_width",
                "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 450, "reset_us": 1_000_000_000},
            },
            "32-bit nested counter limit",
        ),
        (
            {"protocol": "spi", "timing": {"bit_rate_hz": 2_000_000}, "framing": {"words_per_frame": 4}, "validation": {"payload_hex": "aabb"}},
            "multiple of words_per_frame",
        ),
        ({"protocol": "nrzi", "timing": {"bit_rate_hz": 1_000_000}, "framing": {"sync_header": 0xFF}}, "contains no transitions"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "validation": {"payload": []}}, "must not be empty"),
        ({"protocol": "uart", "timing": {"bit_rate_hz": 1_000_000}, "framing": {"bits_per_word": 7}, "validation": {"payload": [0x80]}}, "0..0x7f"),
        (
            {"protocol": "pulse_width", "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 900}},
            "bit 0 period",
        ),
        (
            {"protocol": "pulse_width", "timing": {"t0h_ns": 400, "t1h_ns": 400, "bit_period_ns": 1250}},
            "must differ",
        ),
        (
            {"protocol": "pulse_width", "timing": {"t0h_ns": 20, "t1h_ns": 40, "bit_period_ns": 100}},
            "too short",
        ),
        (
            {
                "protocol": "pulse_width",
                "timing": {"t0h_ns": 200, "t0l_ns": 100, "t1h_ns": 250, "t1l_ns": 50, "tolerance_ns": 50},
                "framing": {"bits_per_word": 12, "bit_order": "lsb", "idle_level": 1},
            },
            "RX inter-word gap",
        ),
        (
            {
                "protocol": "spi",
                "timing": {"bit_rate_hz": 10_000_000},
                "framing": {"bits_per_word": 12, "bit_order": "lsb"},
            },
            "RX inter-word cycle budget",
        ),
        (
            {
                "protocol": "spi",
                "timing": {"bit_rate_hz": 10_000_000},
                "framing": {"bits_per_word": 8, "bit_order": "msb", "crc": "crc16+ones+inv"},
            },
            "RX inter-word cycle budget",
        ),
        (
            {
                "protocol": "spi",
                "timing": {"bit_rate_hz": 10_000_000},
                "framing": {"bits_per_word": 12, "bit_order": "msb", "crc": "crc8"},
            },
            "RX inter-word cycle budget",
        ),
        (
            {
                "protocol": "spi",
                "timing": {"bit_rate_hz": 2_000_000},
                "validation": {"payload": [0x55] * 256},
            },
            "cannot exceed 255 words",
        ),
        (
            {
                "protocol": "pulse_width",
                "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 450, "reset_us": False},
            },
            "reset_us must be numeric",
        ),
        (
            {
                "protocol": "pulse_width",
                "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 450, "reset_us": -5},
            },
            "reset_us cannot be negative",
        ),
        (
            {
                "protocol": "pulse_width",
                "timing": {"t0h_ns": 400, "t0l_ns": 850, "t1h_ns": 800, "t1l_ns": 450, "reset_ns": 50000, "reset_us": 100},
            },
            "reset_ns .* conflicts with reset_us",
        ),
        (
            {
                "protocol": "uart",
                "timing": {"bit_rate_hz": 1_000_000, "bit_period_ns": 500},
            },
            "conflicts with",
        ),
        (
            {
                "protocol": "spi",
                "timing": {"symbol_clocks": 10, "bit_rate_hz": 2_000_000},
            },
            "conflicts with",
        ),
    ],
)
def test_invalid_specs_raise_spec_error(bad_spec, msg):
    with pytest.raises(sc.SpecError, match=msg):
        sc.compile_spec(bad_spec, validate=False)


# ------------------------------------------------------------------ CLI end-to-end
def test_cli_outputs_asm_hex_and_json(tmp_path):
    asm_out = tmp_path / "ws2812b.s"
    hex_out = tmp_path / "ws2812b.hex"
    json_out = tmp_path / "ws2812b_report.json"

    proc = subprocess.run(
        [
            sys.executable,
            sc.__file__,
            WS2812B_SPEC,
            "--asm-out",
            str(asm_out),
            "--hex-out",
            str(hex_out),
            "--json-out",
            str(json_out),
        ],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, proc.stderr
    assert "Model Validation: PASS" in proc.stdout
    assert asm_out.is_file() and hex_out.is_file() and json_out.is_file()

    # Assembled output file must round-trip cleanly through toolchain/asm.py CLI
    asm_check = subprocess.run(
        [sys.executable, asm.__file__, str(asm_out)],
        capture_output=True,
        text=True,
    )
    assert asm_check.returncode == 0, asm_check.stderr

    report = json.loads(json_out.read_text(encoding="utf-8"))
    assert report["name"] == "ws2812b"
    assert report["validation"]["passed"] is True
    assert report["validation"]["payload_match"] is True
    assert report["dictionary"]["words"] == [300, 10244, 32770, 8192]

    # Bad spec file exits with code 1
    bad_file = tmp_path / "bad.json"
    bad_file.write_text('{"protocol": "unknown"}', encoding="utf-8")
    bad_proc = subprocess.run([sys.executable, sc.__file__, str(bad_file)], capture_output=True, text=True)
    assert bad_proc.returncode == 1 and "unsupported protocol" in bad_proc.stderr
