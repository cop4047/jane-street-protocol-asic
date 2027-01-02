"""Comprehensive unit and integration tests for tools/protocol_visualizer.py."""
from __future__ import annotations

import io
import json
import os
import re
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ("tools", "toolchain", "model"):
    _p = os.path.join(ROOT, _d)
    if _p not in sys.path:
        sys.path.insert(0, _p)

import asm  # noqa: E402
import do_parser  # noqa: E402
from do_parser import (  # noqa: E402
    ERRORS,
    LANE,
    LOST,
    LOST_LEAD,
    MERGED,
    MODES as DO_MODES,
    WON,
    DataObject,
    crc8,
)
from emu_model import Emu, Learner, Race, Rules  # noqa: E402
import protocol_visualizer as pv  # noqa: E402
from rules import Rule  # noqa: E402


# ------------------------------------------------------------------ Helpers
def make_frame(payload: bytes = b"\x42", do_id: int = 0x10, slot: int = 0, flags: int = WON, ts: int = 100) -> bytes:
    return DataObject(do_id, slot, flags, ts, payload).to_bytes()


def decode_uart_bits(tx_bits: list[int], bit_clocks: int) -> bytes:
    """Decode an 8N1 UART bitstream (idle high) sampled at `bit_clocks` per bit."""
    out = bytearray()
    i = 0
    n = len(tx_bits)
    while i < n:
        if tx_bits[i] == 0:
            # Start bit detected; sample data bits at bit centers
            center = i + bit_clocks + bit_clocks // 2
            if center + 8 * bit_clocks >= n:
                break
            val = 0
            for b in range(8):
                val |= (tx_bits[center + b * bit_clocks] & 1) << b
            stop = tx_bits[center + 8 * bit_clocks]
            if stop == 1:
                out.append(val)
            i = i + 9 * bit_clocks + bit_clocks // 2
        else:
            i += 1
    return bytes(out)


def make_crc_bits(payload_bits: list[int], width: int, poly_normal: int, *, ones: bool = False, inv: bool = False) -> list[int]:
    """Append textbook MSB-first CRC bits to a bit stream for CrcHunter verification."""
    mask = (1 << width) - 1
    rem = mask if ones else 0
    for bit in payload_bits:
        fb = ((rem >> (width - 1)) ^ bit) & 1
        rem = ((rem << 1) ^ (poly_normal if fb else 0)) & mask
    crc_bits = [((rem >> i) & 1) ^ int(inv) for i in range(width - 1, -1, -1)]
    return list(payload_bits) + crc_bits


# ------------------------------------------------------------------ Binary / Hex / JSONL Decoding
def test_decode_do_stream_basic_and_chunked():
    raw = b"".join(
        [
            make_frame(b"ABC", do_id=0x11, slot=0, flags=WON, ts=100),
            make_frame(b"\x00\xFF\xAA\x55", do_id=0x22, slot=1, flags=(1 << 6) | LANE | MERGED, ts=250),
            make_frame(b"", do_id=0x33, slot=7, flags=(3 << 6) | LANE | LOST_LEAD | LOST | ERRORS, ts=400),
        ]
    )
    full = pv.decode_do_stream(raw)
    assert len(full.frames) == 3
    assert full.skipped == 0 and full.damaged == 0 and full.trailing_bytes == b""
    assert full.total_bytes == len(raw)

    # Chunked streaming at arbitrary boundaries must yield identical frames
    for chunk in (1, 2, 5, 11, 64):
        streamed = pv.decode_do_stream(raw, chunk_size=chunk)
        assert streamed.frames == full.frames
        assert streamed.skipped == 0 and streamed.damaged == 0 and streamed.trailing_bytes == b""


def test_decode_do_stream_resyncs_past_damage_and_noise():
    good1 = make_frame(b"ONE", do_id=0x10, slot=0, flags=WON, ts=10)
    bad = bytearray(make_frame(b"BROKEN", do_id=0x10, slot=0, flags=0, ts=20))
    bad[-1] ^= 0x5A  # corrupt CRC-8
    good2 = make_frame(b"TWO", do_id=0x10, slot=0, flags=LOST_LEAD, ts=30)
    raw = b"\x00\x12\x34" + good1 + bytes(bad) + good2 + b"\xAA"

    res = pv.decode_do_stream(raw)
    assert [f.payload for f in res.frames] == [b"ONE", b"TWO"]
    assert res.damaged == 1
    assert res.skipped >= 3
    assert res.trailing_bytes == b"\xAA"


def test_decode_do_stream_16bit_timestamp_wraparound():
    raw = b"".join(make_frame(b"x", ts=t) for t in (65000, 65500, 200, 40100, 10))
    res = pv.decode_do_stream(raw)
    assert [f.time for f in res.frames] == [65000, 65500, 65736, 105636, 131082]


def test_decode_do_hex_with_comments_and_whitespace():
    raw = make_frame(b"\xDE\xAD", do_id=0x42, slot=2, flags=(2 << 6) | WON, ts=0x1234)
    hex_text = f"# capture comment\n{raw[:6].hex(' ')}  ; inline comment\n{raw[6:].hex(' ')}\n"
    res = pv.decode_do_hex(hex_text)
    assert len(res.frames) == 1
    assert res.frames[0].do_id == 0x42
    assert res.frames[0].mode == "differential"
    assert res.frames[0].payload == b"\xDE\xAD"

    with pytest.raises(ValueError, match="odd number"):
        pv.decode_do_hex("AA 55 0")


def test_decode_do_jsonl_roundtrip_from_do_parser(tmp_path, capsys):
    raw = make_frame(b"\x01\x02\x03", do_id=0x55, slot=3, flags=(1 << 6) | LANE | WON | LOST, ts=500)
    bin_path = tmp_path / "cap.bin"
    bin_path.write_bytes(raw)
    assert do_parser.main([str(bin_path), "--json"]) == 0
    json_out = capsys.readouterr().out

    res = pv.decode_do_jsonl(json_out)
    assert len(res.frames) == 1
    f = res.frames[0]
    assert (f.do_id, f.slot, f.lane, f.mode, f.time, f.payload) == (0x55, 3, 1, "clocked", 500, b"\x01\x02\x03")
    assert f.won and f.lost and not f.errors


def test_decode_do_jsonl_validation_errors():
    with pytest.raises(ValueError, match="JSONL line 1"):
        pv.decode_do_jsonl("{bad json")
    with pytest.raises(ValueError, match="unknown mode"):
        pv.decode_do_jsonl('{"do": 1, "slot": 0, "lane": 0, "mode": "bogus", "us": 0, "payload": ""}')
    with pytest.raises(ValueError, match="payload length"):
        pv.decode_do_jsonl(json.dumps({"do": 1, "slot": 0, "lane": 0, "mode": "single", "us": 0, "payload": "00" * 17}))


def test_load_capture_autodetects_bin_hex_and_jsonl(tmp_path):
    raw = make_frame(b"HI!", do_id=0x10, slot=0, flags=WON, ts=77)
    p_bin = tmp_path / "a.bin"
    p_hex = tmp_path / "a.hex"
    p_json = tmp_path / "a.jsonl"
    p_bin.write_bytes(raw)
    p_hex.write_text(raw.hex(" "), encoding="utf-8")
    p_json.write_text(json.dumps(pv.decode_do_stream(raw).frames[0].as_dict()) + "\n", encoding="utf-8")

    for path in (p_bin, p_hex, p_json):
        res = pv.load_capture(str(path), fmt="auto")
        assert len(res.frames) == 1
        assert res.frames[0].payload == b"HI!"


# ------------------------------------------------------------------ Timeline Analytics & Filtering
def test_analyze_frames_segments_rollups_and_anomalies():
    raw, rmap = pv.synthesize_demo_capture()
    dec = pv.decode_do_stream(raw)
    an = pv.analyze_frames(dec, rules_map=rmap)

    assert len(an.records) == 10
    assert an.total_payload_bytes == 60
    assert an.start_us == 1000 and an.end_us == 4580 and an.duration_us == 3580
    assert an.damaged == 1 and an.skipped > 0
    assert set(an.lanes.keys()) == {0, 1}
    assert set(an.slots.keys()) == {0, 1, 2}
    assert an.slots[0].frames == 4 and an.slots[0].errors == 1 and an.slots[0].rule_label
    assert an.slots[1].frames == 4 and an.slots[1].lost == 1 and an.slots[1].lane == 1
    assert an.slots[2].frames == 2 and an.slots[2].bytes == 14

    # Three contiguous leadership segments: Slot 0 -> Slot 1 -> Slot 2
    assert len(an.segments) == 3
    assert (an.segments[0].lane, an.segments[0].slot, an.segments[0].won_explicit, an.segments[0].lost_explicit) == (0, 0, True, True)
    assert (an.segments[1].lane, an.segments[1].slot, an.segments[1].had_drops) == (1, 1, True)
    assert (an.segments[2].lane, an.segments[2].slot, an.segments[2].lost_explicit) == (0, 2, False)

    # Anomalies include damaged frame, skipped bytes, lost flag, and errors flag
    joined_anomalies = "\n".join(an.anomalies)
    assert "damaged" in joined_anomalies
    assert "skipped" in joined_anomalies
    assert "buffer drops" in joined_anomalies
    assert "bad-word errors" in joined_anomalies


def test_analyze_frames_filtering():
    raw, rmap = pv.synthesize_demo_capture()
    an = pv.analyze_frames(pv.decode_do_stream(raw), rules_map=rmap)

    assert len(an.filter(lane=1).records) == 4
    assert len(an.filter(slot=2).records) == 2
    assert len(an.filter(mode="clocked").records) == 4
    assert len(an.filter(flag="won").records) == 3
    assert len(an.filter(flag="errors").records) == 1
    assert len(an.filter(payload_contains="manch").records) == 2
    assert len(an.filter(payload_contains="deadbeef").records) == 1
    assert len(an.filter(min_us=2000, max_us=3500).records) == 4


def test_analyze_frames_handles_empty_and_manual_dataobjects():
    empty = pv.analyze_frames([])
    assert empty.records == [] and empty.duration_us == 0 and empty.bytes_per_sec == 0.0

    # Manually constructed DataObjects (time defaults to 0 while ts is populated)
    manual = [DataObject(0x10, 0, WON, 100, b"A"), DataObject(0x10, 0, 0, 250, b"B")]
    an = pv.analyze_frames(manual)
    assert an.start_us == 100 and an.end_us == 250 and an.duration_us == 150
    assert an.records[1].delta_us == 150


def test_end_to_end_race_uo6_stream_decode():
    """Drive model/emu_model.Race directly, capture serial bits from uo6, and analyze with protocol_visualizer."""
    rules_hw = Rules()
    rules_hw.slots[0] = Rule(20, ("data",), do_id=0x44, mode="single").words()
    learner = Learner()
    race = Race(rules_hw)
    bit_clocks = 4
    # Start race on both threads with baud = bit_clocks - 1
    race.step((1, 1), False, [Race.ON, None], [None, None], bit_clocks - 1, learner)

    tx_bits: list[int] = []
    # Feed 10 good bytes on lane 0 so lane 0 wins (>= 8 score) and emits DO frame(s) on uo6
    for byte_val in b"ASIC-TEST!":
        race.step((1, 1), True, [None, None], [byte_val, None], None, learner)
        tx_bits.append(race.tx)
        race.step((1, 1), False, [Race.GOOD, None], [None, None], None, learner)
        tx_bits.append(race.tx)
    # Clock out the DO frame(s) completely on uo6
    for _ in range(4000):
        race.step((1, 1), False, [None, None], [None, None], None, learner)
        tx_bits.append(race.tx)

    wire_bytes = decode_uart_bits(tx_bits, bit_clocks)
    dec = pv.decode_do_stream(wire_bytes)
    assert len(dec.frames) >= 1
    assert dec.damaged == 0
    assert dec.frames[0].do_id == 0x44
    assert dec.frames[0].slot == 0
    assert dec.frames[0].won
    all_payload = b"".join(f.payload for f in dec.frames)
    assert b"ASIC-TEST!" in all_payload

    an = pv.analyze_frames(dec)
    ascii_out = pv.render_ascii_timeline(an)
    assert "0x44" in ascii_out and "ASIC-TEST!" in ascii_out


# ------------------------------------------------------------------ Protocol Learner & CRC Hunter
@pytest.mark.parametrize(
    "kind,expected_mode,expected_code,expected_diff,expected_same",
    [
        ("uart", "single", "levels", (), ()),
        ("spi", "clocked", "levels", (), ()),
        ("manchester", "single", "manchester", (), ()),
        ("rs485", "differential", "levels", ("ui0-ui1",), ()),
        ("redundant", "redundant", "levels", (), ("ui0-ui1",)),
        ("usb", "differential", "usb", ("ui0-ui1",), ()),
    ],
)
def test_analyze_waveform_recognizes_protocol_families(kind, expected_mode, expected_code, expected_diff, expected_same):
    samples, rest = pv.synthesize_demo_waveform(kind, unit=16, seed=7)
    verdict = pv.analyze_waveform(samples, rest=rest)

    assert verdict.done is True
    assert verdict.credible is True
    assert verdict.mode == expected_mode
    assert verdict.code == expected_code
    assert verdict.diff_pairs == expected_diff
    assert verdict.same_pairs == expected_same
    assert verdict.symbol_clocks is not None and abs(verdict.symbol_clocks - 16.0) < 0.25
    assert verdict.symbol_rate_hz is not None and abs(verdict.symbol_rate_hz - 60_000_000 / 16.0) < 100_000
    assert len(verdict.transitions) >= 4
    assert verdict.suggested_rule is not None
    assert verdict.suggested_rule_words is not None and len(verdict.suggested_rule_words) == 4
    # Suggested rule spec must parse cleanly back through toolchain/rules.py
    assert verdict.suggested_rule_spec is not None
    slot, parsed_rule = pv.parse_rule_spec(verdict.suggested_rule_spec)
    assert slot == 7 and tuple(parsed_rule.words()) == verdict.suggested_rule_words


def test_analyze_waveform_spi_assigns_clock_data_frame_roles():
    samples, rest = pv.synthesize_demo_waveform("spi", unit=12, seed=3)
    verdict = pv.analyze_waveform(samples, rest=rest)
    assert verdict.credible
    assert verdict.roles == ("data", "clock", "frame", "quiet")


def test_analyze_waveform_silent_line_is_not_credible():
    samples, rest = pv.synthesize_demo_waveform("silent")
    verdict = pv.analyze_waveform(samples, rest=rest, stop_cycle=300)
    assert verdict.done is True
    assert verdict.credible is False
    assert verdict.symbol_clocks is None
    assert verdict.suggested_rule is None


def test_analyze_crc_frames_identifies_crc8_and_crc16_ccitt():
    payloads = [
        [int(c) for c in "101100011101011001011101"],
        [int(c) for c in "010011100010100110100011"],
        [int(c) for c in "111100001010101001010101"],
        [int(c) for c in "001101011100110010010110"],
    ]
    # CRC-8 SMBUS (poly 0x07, init 0, non-inverted)
    crc8_frames = [make_crc_bits(p, 8, 0x07, ones=False, inv=False) for p in payloads]
    res8 = pv.analyze_crc_frames(crc8_frames)
    assert res8.frames_judged == 4
    assert res8.unique is True
    assert res8.best is not None and res8.best.key == "crc8"

    # CRC-16 CCITT / X.25 (poly 0x1021, init ones, inverted)
    crc16_frames = [make_crc_bits(p, 16, 0x1021, ones=True, inv=True) for p in payloads]
    res16 = pv.analyze_crc_frames(crc16_frames)
    assert res16.frames_judged == 4
    assert res16.unique is True
    assert res16.best is not None and res16.best.key == "crc16+ones+inv"


def test_load_waveform_samples_json_and_csv(tmp_path):
    p_json = tmp_path / "wave.json"
    p_csv = tmp_path / "wave.csv"
    p_json.write_text("[0, 1, 3, 7, 15, 0]", encoding="utf-8")
    p_csv.write_text("# samples\n0, 1, 0x3, 7\n15 0\n", encoding="utf-8")
    assert pv.load_waveform_samples(str(p_json)) == [0, 1, 3, 7, 15, 0]
    assert pv.load_waveform_samples(str(p_csv)) == [0, 1, 3, 7, 15, 0]


# ------------------------------------------------------------------ ASCII Renderers
def test_ascii_timeline_and_frame_detail_render():
    raw, rmap = pv.synthesize_demo_capture()
    an = pv.analyze_frames(pv.decode_do_stream(raw), rules_map=rmap)

    tl = pv.render_ascii_timeline(an, width=96)
    assert "PROTOCOL DO-FRAME TIMELINE ANALYZER" in tl
    assert "Lane 0 |" in tl and "Lane 1 |" in tl
    assert "Leadership Segments:" in tl
    assert "Per-Slot Summary:" in tl
    assert "HELLO" in tl and "MANCH#1" in tl

    detail = pv.render_ascii_frame_detail(an.records[0])
    assert "AA 55" in detail
    assert "DO_ID" in detail and "0x10" in detail
    assert "CRC-8" in detail and "OK" in detail

    empty_tl = pv.render_ascii_timeline(pv.analyze_frames([]))
    assert "(no valid DO frames decoded)" in empty_tl


def test_ascii_waveform_and_verdict_render():
    samples, rest = pv.synthesize_demo_waveform("spi", unit=10)
    verdict = pv.analyze_waveform(samples, rest=rest)

    v_txt = pv.render_ascii_verdict(verdict)
    assert "CREDIBLE" in v_txt
    assert "clocked" in v_txt
    assert "Rule words" in v_txt

    w_txt = pv.render_ascii_waveform(samples, verdict=verdict, width=64, start_cycle=100, step=2)
    assert "ui0 [DAT]" in w_txt
    assert "ui1 [CLK]" in w_txt
    assert "ui2 [FRM]" in w_txt
    assert "ui3 [---]" in w_txt
    assert "/" in w_txt and "\\" in w_txt
    assert pv.render_ascii_waveform([]) == "(empty waveform window)"


# ------------------------------------------------------------------ Self-Contained HTML Renderer
def test_html_report_is_self_contained_and_contains_embedded_data():
    raw, rmap = pv.synthesize_demo_capture()
    an = pv.analyze_frames(pv.decode_do_stream(raw), rules_map=rmap)
    samples, rest = pv.synthesize_demo_waveform("spi", unit=16)
    verdict = pv.analyze_waveform(samples, rest=rest)
    crc_res = pv.analyze_crc_frames([make_crc_bits([1, 0, 1, 1, 0, 0, 1, 1], 8, 0x07)])

    doc = pv.render_html_report(an, waveform=samples, verdict=verdict, crc_result=crc_res, title="Lab Capture")

    assert doc.startswith("<!DOCTYPE html>")
    assert "<title>Lab Capture</title>" in doc
    assert '<svg id="timeline-svg"' in doc
    assert '<svg id="wave-svg"' in doc
    # Verify strictly self-contained: zero external scripts, stylesheets, or network URLs
    # (only the standard W3C inline SVG XML namespace URI is permitted)
    urls = set(re.findall(r"https?://[^\s'\"<>]+", doc))
    assert urls <= {"http://www.w3.org/2000/svg"}
    assert "<script src=" not in doc and "<link " not in doc and "@import" not in doc

    # Parse back the embedded JSON block to confirm complete, valid structured payload
    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', doc, re.S)
    assert m is not None
    embedded = json.loads(m.group(1))
    assert embedded["analysis"]["summary"]["frame_count"] == 10
    assert embedded["verdict"]["mode"] == "clocked"
    assert embedded["crc"]["frames_judged"] == 1
    assert len(embedded["waveform"]["samples"]) > 0


def test_html_report_escapes_script_injection_and_special_chars():
    evil_payload = b"</script><img src=x>"[:16]
    frame = DataObject(0x10, 0, WON, 42, evil_payload)
    an = pv.analyze_frames([frame])
    doc = pv.render_html_report(an, title="<script>alert(1)</script>")

    assert "<script>alert(1)</script>" not in doc
    assert "&lt;script&gt;alert(1)&lt;/script&gt;" in doc
    # Ensure embedded JSON escaped '</script>' safely
    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', doc, re.S)
    assert m is not None
    assert "</script>" not in m.group(1)
    embedded = json.loads(m.group(1))
    assert embedded["analysis"]["frames"][0]["payload_ascii"] == "</script><img sr"


# ------------------------------------------------------------------ CLI & Interactive REPL
def test_cli_analyze_demo_and_learn(tmp_path, capsys):
    raw, _ = pv.synthesize_demo_capture()
    cap_file = tmp_path / "capture.bin"
    cap_file.write_bytes(raw)
    html_out = tmp_path / "an.html"
    json_out = tmp_path / "an.json"

    rc = pv.main(
        [
            "analyze",
            str(cap_file),
            "--rule",
            "slot=0 rate=115200 pins=data do=0x10",
            "--frame",
            "0",
            "--html",
            str(html_out),
            "--json-out",
            str(json_out),
        ]
    )
    assert rc == 0
    stdout = capsys.readouterr().out
    assert "PROTOCOL DO-FRAME TIMELINE ANALYZER" in stdout
    assert "DO Frame #0" in stdout
    assert html_out.is_file() and "<!DOCTYPE html>" in html_out.read_text(encoding="utf-8")
    assert json.loads(json_out.read_text(encoding="utf-8"))["summary"]["frame_count"] == 10

    # learn subcommand
    learn_html = tmp_path / "learn.html"
    assert pv.main(["learn", "--demo", "manchester", "--unit", "16", "--html", str(learn_html)]) == 0
    learn_out = capsys.readouterr().out
    assert "manchester" in learn_out and "CREDIBLE" in learn_out
    assert learn_html.is_file()

    # demo subcommand
    demo_html = tmp_path / "demo.html"
    assert pv.main(["demo", "--signal", "rs485", "--unit", "16", "--html", str(demo_html)]) == 0
    demo_out = capsys.readouterr().out
    assert "differential" in demo_out and "ui0-ui1" in demo_out
    assert demo_html.is_file()

    # Error handling
    assert pv.main(["analyze", str(tmp_path / "missing.bin")]) == 1
    assert pv.main([]) == 2


def test_interactive_repl_scripted_session(tmp_path):
    html_path = tmp_path / "repl.html"
    json_path = tmp_path / "repl.json"
    script = "\n".join(
        [
            "help",
            "demo race",
            "summary",
            "frame 0",
            "filter lane=1",
            "timeline 80",
            "filter clear",
            "learn uart 16",
            "wave 0 4 48",
            f"html {html_path}",
            f"json {json_path}",
            "quit",
        ]
    )
    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    assert session.run(io.StringIO(script)) == 0
    transcript = out_buf.getvalue()

    assert "Commands:" in transcript
    assert "Loaded demo race (10 frames)" in transcript
    assert "DO Frame #0" in transcript
    assert "Filter matched 4 / 10 frame(s)." in transcript
    assert "Filter cleared (10 frames)." in transcript
    assert "PROTOCOL LEARNER VERDICT  [CREDIBLE]" in transcript
    assert "Waveform ui[3:0]" in transcript
    assert html_path.is_file() and "<!DOCTYPE html>" in html_path.read_text(encoding="utf-8")
    assert json_path.is_file() and json.loads(json_path.read_text(encoding="utf-8"))["verdict"]["mode"] == "single"


def test_decode_hex_with_0x_prefix_bom_and_commented_autodetect(tmp_path):
    raw = make_frame(b"HEX!", do_id=0x2A, slot=1, flags=(1 << 6) | LANE | WON, ts=123)
    prefixed = ", ".join(f"0x{b:02X}" for b in raw)
    hex_doc = f"\ufeff# lab capture with descriptive text\n{prefixed}  ; end of frame\n"
    p = tmp_path / "commented.hex"
    p.write_text(hex_doc, encoding="utf-8")

    res = pv.load_capture(str(p), fmt="auto")
    assert len(res.frames) == 1
    assert res.frames[0].do_id == 0x2A
    assert res.frames[0].payload == b"HEX!"


def test_load_waveform_samples_json_object_and_bom(tmp_path):
    p = tmp_path / "obj.json"
    p.write_text('\ufeff{"samples": [0, 5, 10, 15]}', encoding="utf-8")
    assert pv.load_waveform_samples(str(p)) == [0, 5, 10, 15]


def test_split_command_line_preserves_windows_paths_and_quotes():
    win_tokens = pv._split_command_line(r'html C:\Users\demo\out.html', posix=False)
    assert win_tokens == ["html", r"C:\Users\demo\out.html"]

    quoted_tokens = pv._split_command_line(r'load "C:\My Captures\run 1.bin" bin', posix=False)
    assert quoted_tokens == ["load", r"C:\My Captures\run 1.bin", "bin"]


def test_render_ascii_crc_and_repl_crc_and_learn_file(tmp_path):
    payloads = [
        [int(c) for c in "101100011101011001011101"],
        [int(c) for c in "010011100010100110100011"],
        [int(c) for c in "111100001010101001010101"],
        [int(c) for c in "001101011100110010010110"],
    ]
    crc8_frames = [make_crc_bits(p, 8, 0x07, ones=False, inv=False) for p in payloads]
    res = pv.analyze_crc_frames(crc8_frames)
    txt = pv.render_ascii_crc(res)
    assert "CRC HUNTER RESULT  [UNIQUE]" in txt
    assert "crc8" in txt

    # Also exercise REPL learn from file, load capture, rule, and crc commands
    samples, _ = pv.synthesize_demo_waveform("uart", unit=16)
    wave_path = tmp_path / "uart_wave.json"
    wave_path.write_text(json.dumps(samples), encoding="utf-8")

    cap_path = tmp_path / "one.bin"
    cap_path.write_bytes(make_frame(b"OK", do_id=0x10, slot=0, flags=WON, ts=50))

    bit_args = " ".join("".join(str(b) for b in f) for f in crc8_frames)
    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    script = "\n".join(
        [
            f"load {cap_path} bin",
            "rule slot=0 rate=115200 pins=data do=0x10",
            f"learn {wave_path}",
            f"crc {bit_args}",
            "quit",
        ]
    )
    assert session.run(io.StringIO(script)) == 0
    transcript = out_buf.getvalue()
    assert "Loaded 1 frame(s)" in transcript
    assert "Registered slot 0:" in transcript
    assert "PROTOCOL LEARNER VERDICT  [CREDIBLE]" in transcript
    assert "CRC HUNTER RESULT  [UNIQUE]" in transcript
    assert session.crc_result is not None and session.crc_result.unique
    assert session.crc_result.best is not None and session.crc_result.best.key == "crc8"


# ------------------------------------------------------------------ uo[6] UART DO-Frame Waveforms & CRC CLI
@pytest.mark.parametrize("bit_clocks", [1, 4, 10, 20])
def test_do_uart_waveform_encode_decode_roundtrip(bit_clocks):
    raw, _ = pv.synthesize_demo_capture()
    trace_1b = pv.encode_do_uart_waveform(raw, bit_clocks=bit_clocks, idle_before=bit_clocks * 2, idle_after=bit_clocks * 2)
    res_1b = pv.decode_do_uart_waveform(trace_1b, bit_clocks=bit_clocks)
    assert res_1b.framing_errors == 0
    assert res_1b.raw_bytes == raw
    assert len(res_1b.decoded.frames) == 10
    assert len(res_1b.byte_offsets) == len(raw)

    # Multi-bit uo[7:0] trace with uo[6] at bit_index=6 (plus unrelated noise on other uo bits)
    trace_8b = [v | 0xA5 for v in pv.encode_do_uart_waveform(raw, bit_clocks=bit_clocks, bit_index=6)]
    res_8b = pv.decode_do_uart_waveform(trace_8b, bit_clocks=bit_clocks, bit_index=6)
    assert res_8b.framing_errors == 0
    assert res_8b.raw_bytes == raw
    assert res_8b.decoded.frames == res_1b.decoded.frames
    assert res_8b.to_dict()["do_frames"] == 10


def test_do_uart_waveform_detects_framing_error_and_recovers():
    good1 = make_frame(b"OK1", do_id=0x10, slot=0, flags=WON, ts=10)
    good2 = make_frame(b"OK2", do_id=0x10, slot=0, flags=0, ts=20)
    # Insert one byte with a corrupted stop bit (0 instead of 1) between two valid frames
    bit_clocks = 4
    w1 = pv.encode_do_uart_waveform(good1, bit_clocks=bit_clocks, idle_before=4, idle_after=4)
    bad_byte = [0] * (10 * bit_clocks)  # start=0, data=0, stop=0 -> framing error
    w2 = pv.encode_do_uart_waveform(good2, bit_clocks=bit_clocks, idle_before=4, idle_after=4)

    res = pv.decode_do_uart_waveform(w1 + bad_byte + w2, bit_clocks=bit_clocks)
    assert res.framing_errors == 1
    assert [f.payload for f in res.decoded.frames] == [b"OK1", b"OK2"]


def test_end_to_end_race_uo6_via_decode_do_uart_waveform():
    """Verify pv.decode_do_uart_waveform directly demodulates model/emu_model.Race uo6 output."""
    rules_hw = Rules()
    rules_hw.slots[0] = Rule(20, ("data",), do_id=0x5A, mode="single").words()
    learner = Learner()
    race = Race(rules_hw)
    bit_clocks = 4
    race.step((1, 1), False, [Race.ON, None], [None, None], bit_clocks - 1, learner)

    uo_samples: list[int] = []
    for byte_val in b"WAVE-UO6!":
        race.step((1, 1), True, [None, None], [byte_val, None], None, learner)
        uo_samples.append(race.tx << 6)
        race.step((1, 1), False, [Race.GOOD, None], [None, None], None, learner)
        uo_samples.append(race.tx << 6)
    for _ in range(3600):
        race.step((1, 1), False, [None, None], [None, None], None, learner)
        uo_samples.append(race.tx << 6)

    uart_res = pv.decode_do_uart_waveform(uo_samples, bit_clocks=bit_clocks, bit_index=6)
    assert uart_res.framing_errors == 0
    assert uart_res.decoded.damaged == 0
    assert len(uart_res.decoded.frames) >= 1
    assert uart_res.decoded.frames[0].do_id == 0x5A
    assert b"WAVE-UO6!" in b"".join(f.payload for f in uart_res.decoded.frames)


def test_render_ascii_do_waveform_and_html_frame_wave_svg():
    raw, rmap = pv.synthesize_demo_capture()
    an = pv.analyze_frames(pv.decode_do_stream(raw), rules_map=rmap)
    wf_txt = pv.render_ascii_do_waveform(an.records[0])
    assert "uo[6] 8N1 UART Wire Waveform" in wf_txt
    assert "SYNC0:AA" in wf_txt and "SYNC1:55" in wf_txt
    assert "DO_ID:10" in wf_txt and "CRC8:" in wf_txt
    assert "S01234567P" in wf_txt

    doc = pv.render_html_report(an, title="Line\u2028Sep\u2029Check")
    assert "frame-wave-svg" in doc
    assert "\u2028" not in doc.split('<script id="report-data"', 1)[1]
    assert "\u2029" not in doc.split('<script id="report-data"', 1)[1]


def test_decode_do_hex_rejects_non_hex_prose():
    with pytest.raises(ValueError, match="invalid character"):
        pv.decode_do_hex("hello world not hex")


def test_filter_preserves_clk_hz_and_dual_lane_slot_anomaly():
    f0 = DataObject(0x10, 0, WON, 100, b"A", time=100)
    f1 = DataObject(0x10, 0, LANE, 200, b"B", time=200)
    rmap = pv.parse_rule_specs(["slot=0 clocks=20 pins=data do=0x10"])
    an = pv.analyze_frames([f0, f1], rules_map=rmap, clk_hz=40_000_000)
    assert an.clk_hz == 40_000_000
    assert "2.00 MHz" in an.slots[0].rule_label
    assert any("multiple lanes" in note for note in an.anomalies)

    sub = an.filter(lane=0)
    assert sub.clk_hz == 40_000_000
    assert "2.00 MHz" in sub.slots[0].rule_label


def test_cli_uart_format_crc_subcommand_and_learn_stop_cycle(tmp_path, capsys):
    raw = make_frame(b"UART!", do_id=0x33, slot=0, flags=WON, ts=88)
    trace = pv.encode_do_uart_waveform(raw, bit_clocks=4)
    uart_path = tmp_path / "uo6.json"
    uart_path.write_text(json.dumps(trace), encoding="utf-8")

    rc = pv.main(
        [
            "analyze",
            str(uart_path),
            "--format",
            "uart",
            "--bit-clocks",
            "4",
            "--frame",
            "0",
            "--frame-wave",
        ]
    )
    assert rc == 0
    out = capsys.readouterr().out
    assert "0x33" in out and "UART!" in out and "SYNC0:AA" in out

    # crc subcommand in --hex mode (CRC-8 SMBUS frames)
    payloads = [b"\xB1\xD6\x5D", b"\x4E\x29\xA3", b"\xF0\xAA\x55", b"\x35\xCC\x96"]
    hex_frames = [(p + bytes([crc8(p)])).hex() for p in payloads]
    crc_html = tmp_path / "crc.html"
    crc_json = tmp_path / "crc.json"
    rc_crc = pv.main(["crc", "--hex", "--html", str(crc_html), "--json-out", str(crc_json), *hex_frames])
    assert rc_crc == 0
    crc_out = capsys.readouterr().out
    assert "CRC HUNTER RESULT  [UNIQUE]" in crc_out
    assert "crc8" in crc_out
    assert crc_html.is_file() and "<!DOCTYPE html>" in crc_html.read_text(encoding="utf-8")
    assert json.loads(crc_json.read_text(encoding="utf-8"))["best"]["key"] == "crc8"

    # learn --stop-cycle on silent waveform
    assert pv.main(["learn", "--demo", "silent", "--stop-cycle", "200"]) == 0
    learn_out = capsys.readouterr().out
    assert "NOT CREDIBLE" in learn_out


def test_repl_uart_load_and_frame_wave(tmp_path):
    raw = make_frame(b"XY", do_id=0x41, slot=0, flags=WON, ts=12)
    trace = pv.encode_do_uart_waveform(raw, bit_clocks=4)
    uart_path = tmp_path / "trace.json"
    uart_path.write_text(json.dumps(trace), encoding="utf-8")

    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    script = "\n".join([f"load {uart_path} uart 4", "frame-wave 0", "quit"])
    assert session.run(io.StringIO(script)) == 0
    transcript = out_buf.getvalue()
    assert "Loaded 1 frame(s)" in transcript
    assert "SYNC0:AA" in transcript and "DO_ID:41" in transcript


# ------------------------------------------------------------------ Regression & Extended Coverage
def test_ascii_swimlane_renders_merged_marker_and_preserves_priority():
    frames = [
        DataObject(0x10, 0, WON, 1000, b"A", time=1000),
        DataObject(0x10, 0, MERGED, 2000, b"B", time=2000),
        # Two frames in the exact same timestamp bucket: errors must beat lost_lead
        DataObject(0x10, 0, ERRORS, 3000, b"C", time=3000),
        DataObject(0x10, 0, LOST_LEAD, 3000, b"D", time=3000),
    ]
    an = pv.analyze_frames(frames)
    tl = pv.render_ascii_timeline(an, width=80)
    lane0_line = next(line for line in tl.splitlines() if line.strip().startswith("Lane 0 |"))
    bar = lane0_line.split("|", 2)[1]
    assert "+" in bar, f"expected merged '+' marker in swimlane bar: {bar!r}"
    assert "W" in bar and "!" in bar


def test_filter_rejects_invalid_arguments():
    raw, _ = pv.synthesize_demo_capture()
    an = pv.analyze_frames(pv.decode_do_stream(raw))
    with pytest.raises(ValueError, match="unknown flag"):
        an.filter(flag="bogus")
    with pytest.raises(ValueError, match="unknown mode"):
        an.filter(mode="bogus")
    with pytest.raises(ValueError, match="invalid lane"):
        an.filter(lane=2)


def test_decode_do_jsonl_rejects_non_object_bad_hex_and_negative_us():
    with pytest.raises(ValueError, match="expected JSON object"):
        pv.decode_do_jsonl("[1, 2, 3]\n")
    with pytest.raises(ValueError, match="JSONL line 1"):
        pv.decode_do_jsonl('{"do": 1, "slot": 0, "lane": 0, "mode": "single", "us": 0, "payload": "zz"}\n')
    with pytest.raises(ValueError, match="negative timestamp"):
        pv.decode_do_jsonl('{"do": 1, "slot": 0, "lane": 0, "mode": "single", "us": -5, "payload": ""}\n')


def test_non_monotonic_timestamp_updates_segment_bounds_and_anomaly():
    frames = [
        DataObject(0x10, 0, WON, 500, b"A", time=500),
        DataObject(0x10, 0, 0, 300, b"B", time=300),
    ]
    an = pv.analyze_frames(frames)
    assert len(an.segments) == 1
    assert an.segments[0].start_us == 300 and an.segments[0].end_us == 500
    assert any("non-monotonic" in note for note in an.anomalies)


def test_uart_framing_errors_propagate_into_analysis_and_html(tmp_path):
    good1 = make_frame(b"A1", do_id=0x10, slot=0, flags=WON, ts=10)
    good2 = make_frame(b"B2", do_id=0x10, slot=0, flags=0, ts=20)
    w1 = pv.encode_do_uart_waveform(good1, bit_clocks=4, idle_before=4, idle_after=4, bit_index=6)
    bad = [0] * 40  # low stop bit -> framing error on bit 6
    w2 = pv.encode_do_uart_waveform(good2, bit_clocks=4, idle_before=4, idle_after=4, bit_index=6)
    trace_path = tmp_path / "uo6_err.json"
    trace_path.write_text(json.dumps(w1 + bad + w2), encoding="utf-8")

    dec = pv.load_capture(str(trace_path), fmt="uart", bit_clocks=4, bit_index=6)
    assert dec.uart_framing_errors == 1
    assert dec.uart_bit_clocks == 4
    an = pv.analyze_frames(dec)
    assert an.uart_framing_errors == 1
    assert an.to_dict()["summary"]["uart_framing_errors"] == 1
    assert any("UART framing error" in note for note in an.anomalies)
    # Filtering preserves UART diagnostics
    assert an.filter(slot=0).uart_framing_errors == 1

    html_doc = pv.render_html_report(an)
    assert "UART framing error" in html_doc
    assert "seg-tbody" in html_doc


def test_crc_only_html_report_renders_crc_kpis():
    payloads = [b"\xB1\xD6\x5D", b"\x4E\x29\xA3", b"\xF0\xAA\x55", b"\x35\xCC\x96"]
    bit_frames = pv.parse_crc_frame_tokens([(p + bytes([crc8(p)])).hex() for p in payloads], hex_mode=True)
    crc_res = pv.analyze_crc_frames(bit_frames)
    doc = pv.render_html_report(crc_result=crc_res, title="CRC Only")
    assert "No data loaded" not in doc
    assert "Best CRC" in doc
    assert "crc8" in doc
    assert "CRC Unique" in doc


def test_decode_rule_words_roundtrip_and_cli_repl(tmp_path, capsys):
    specs = [
        "slot=0 rate=115200 pins=data mode=single code=levels do=0x10",
        "slot=1 rate=2000000 pins=data,clock,frame mode=clocked msb do=0x21",
        "slot=2 rate=1000000 pins=data mode=single code=manchester sync=0xD5 crc=crc16+ones+inv do=0x32",
    ]
    for spec in specs:
        slot, rule = pv.parse_rule_spec(spec)
        words = rule.words()
        entry = pv.decode_rule_words(words)
        assert entry.valid is True
        assert entry.do_id == rule.do_id
        assert entry.mode == rule.mode
        assert entry.code == rule.code
        assert entry.bits == rule.bits
        assert entry.sync == rule.sync
        assert entry.crc_key == rule.crc
        assert entry.msb == rule.msb
        txt = pv.render_ascii_rule_words(entry, slot=slot)
        assert f"RULE DICTIONARY SLOT {slot}" in txt
        assert f"0x{rule.do_id:02X}" in txt

    # Empty slot (rule_d == 0)
    empty_entry = pv.decode_rule_words([0, 0, 0, 0])
    assert empty_entry.valid is False
    assert "EMPTY" in pv.render_ascii_rule_words(empty_entry, slot=7)

    with pytest.raises(ValueError, match="expected 4"):
        pv.decode_rule_words([1, 2, 3])
    with pytest.raises(ValueError, match="16-bit range"):
        pv.decode_rule_words([0x10000, 0, 0, 0])

    # CLI rule-decode
    _, r_manch = pv.parse_rule_spec(specs[2])
    w_hex = [f"{w:04x}" for w in r_manch.words()]
    json_out = tmp_path / "rule.json"
    assert pv.main(["rule-decode", *w_hex, "--slot", "2", "--json-out", str(json_out)]) == 0
    cli_out = capsys.readouterr().out
    assert "crc16+ones+inv" in cli_out and "0xD5" in cli_out
    parsed_json = json.loads(json_out.read_text(encoding="utf-8"))
    assert parsed_json["crc"] == "crc16+ones+inv" and parsed_json["hw_regs"]["r_left"] == "0xF0B8"

    # CLI analyze --do-id and --search
    raw, _ = pv.synthesize_demo_capture()
    cap_path = tmp_path / "demo.bin"
    cap_path.write_bytes(raw)
    assert pv.main(["analyze", str(cap_path), "--do-id", "0x21", "--search", "deadbeef"]) == 0
    filt_out = capsys.readouterr().out
    assert "Frames: 1" in filt_out and "0x21" in filt_out

    # REPL rules, rule-decode, crc --hex, and load uart with bit_index
    uo_trace = pv.encode_do_uart_waveform(make_frame(b"Z9", do_id=0x66, slot=0, flags=WON, ts=5), bit_clocks=4, bit_index=6)
    uo_path = tmp_path / "uo6_8b.json"
    uo_path.write_text(json.dumps(uo_trace), encoding="utf-8")
    crc8_hex = [(p + bytes([crc8(p)])).hex() for p in (b"\xB1\xD6\x5D", b"\x4E\x29\xA3", b"\xF0\xAA\x55", b"\x35\xCC\x96")]

    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    script = "\n".join(
        [
            f"load {uo_path} uart 4 6",
            "rule slot=0 rate=115200 pins=data do=0x10",
            "rules",
            f"rule-decode {' '.join(w_hex)}",
            f"crc --hex {' '.join(crc8_hex)}",
            "quit",
        ]
    )
    assert session.run(io.StringIO(script)) == 0
    rep = out_buf.getvalue()
    assert "Loaded 1 frame(s)" in rep
    assert "slot 0:" in rep
    assert "crc16+ones+inv" in rep
    assert "CRC HUNTER RESULT  [UNIQUE]" in rep


def test_end_to_end_assembled_race_firmware_uo6_capture():
    """Assemble examples/race.s, run it on model/emu_model.Emu, and decode uo[6] end-to-end."""
    race_src = open(os.path.join(ROOT, "examples", "race.s"), encoding="utf-8").read()
    prog = asm.assemble(race_src, defines={"AUTO": 0})

    emu = Emu()
    emu.load(0, prog.words[0])
    emu.load(1, prog.words[1])
    # Populate slot 0 with a 3 Mbaud UART rule (20 clocks/bit) on ui0, DO_ID 0x42
    emu.rules.slots[0] = Rule(20, ("data",), do_id=0x42, mode="single").words()
    emu.race.baud = 19  # 20 clocks/bit on uo[6]
    emu.start(0)
    emu.start(1)

    # Synthesize 8N1 UART stream on ui0 (20 clocks/bit) carrying 14 distinct ASCII bytes
    payload = b"RACE-FIRMWARE!"
    ui_stream = pv.encode_do_uart_waveform(payload, bit_clocks=20, idle_before=40, idle_after=7000, bit_index=0)
    uo_samples: list[int] = []
    for ui_val in ui_stream:
        emu.step(ui_in=ui_val)
        uo_samples.append(emu.uo_out)

    uart_res = pv.decode_do_uart_waveform(uo_samples, bit_clocks=20, bit_index=6)
    assert uart_res.framing_errors == 0
    assert uart_res.decoded.damaged == 0
    assert len(uart_res.decoded.frames) >= 1
    assert uart_res.decoded.frames[0].do_id == 0x42
    assert uart_res.decoded.frames[0].slot == 0
    assert uart_res.decoded.frames[0].won is True
    combined = b"".join(f.payload for f in uart_res.decoded.frames)
    assert payload in combined

    an = pv.analyze_frames(uart_res.decoded, rules_map={0: Rule(20, ("data",), do_id=0x42, mode="single")})
    assert "0x42" in pv.render_ascii_timeline(an)
    html_doc = pv.render_html_report(an, title="Assembled race.s Capture")
    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', html_doc, re.S)
    assert m is not None
    embedded = json.loads(m.group(1))
    assert payload.decode("ascii") in "".join(f["payload_ascii"] for f in embedded["analysis"]["frames"])


# ------------------------------------------------------------------ VCD, Rule Panel, Validation & Bridge E2E
def _make_vcd(
    samples: list[int],
    *,
    sig_name: str = "ui_in",
    sig_width: int = 8,
    clk_name: str | None = "clk",
    scope: tuple[str, ...] = ("tb", "dut"),
) -> str:
    """Build a standard IEEE 1364 VCD waveform string for testing."""
    lines = ["$date today $end", "$version test $end", "$timescale 1ns $end"]
    for sc in scope:
        lines.append(f"$scope module {sc} $end")
    if clk_name:
        lines.append(f"$var wire 1 ! {clk_name} $end")
    if sig_width == 1:
        lines.append(f'$var wire 1 " {sig_name} $end')
    else:
        lines.append(f'$var wire {sig_width} " {sig_name} [{sig_width - 1}:0] $end')
    for _ in scope:
        lines.append("$upscope $end")
    lines.append("$enddefinitions $end")
    lines.append("$dumpvars")
    if clk_name:
        lines.append("0!")
    init_val = samples[0] if samples else 0
    if sig_width == 1:
        lines.append(f'{init_val & 1}"')
    else:
        lines.append(f'b{init_val:0{sig_width}b} "')
    lines.append("$end")

    t = 10
    for val in samples:
        if clk_name:
            lines.append(f"#{t}")
            lines.append("1!")
            if sig_width == 1:
                lines.append(f'{val & 1}"')
            else:
                lines.append(f'b{val:0{sig_width}b} "')
            t += 10
            lines.append(f"#{t}")
            lines.append("0!")
            t += 10
        else:
            lines.append(f"#{t}")
            if sig_width == 1:
                lines.append(f'{val & 1}"')
            else:
                lines.append(f'b{val:0{sig_width}b} "')
            t += 10
    return "\n".join(lines) + "\n"


def test_vcd_waveform_ui_learner_and_uo6_do_decode(tmp_path, capsys):
    # 1) 4-pin SPI waveform in VCD -> Learner verdict via auto-detected load_waveform_samples & CLI learn
    spi_samples, _ = pv.synthesize_demo_waveform("spi", unit=12, seed=5)
    vcd_ui = _make_vcd(spi_samples, sig_name="ui_in", sig_width=8, clk_name="clk")
    ui_path = tmp_path / "spi_ui.vcd"
    ui_path.write_text(vcd_ui, encoding="utf-8")

    loaded_ui = pv.load_waveform_samples(str(ui_path))
    assert loaded_ui == spi_samples
    verdict = pv.analyze_waveform(loaded_ui)
    assert verdict.credible and verdict.mode == "clocked"
    assert verdict.roles == ("data", "clock", "frame", "quiet")

    assert pv.main(["learn", str(ui_path), "--signal", "tb.dut.ui_in", "--clock", "clk"]) == 0
    assert "clocked" in capsys.readouterr().out

    # 2) 8-bit uo_out VCD -> auto-extracts bit 6 (uo[6]) and decodes DO TLV frames
    raw_do = make_frame(b"VCD-OK", do_id=0x77, slot=0, flags=WON, ts=321)
    uo_samples = pv.encode_do_uart_waveform(raw_do, bit_clocks=4, bit_index=6)
    vcd_uo8 = _make_vcd(uo_samples, sig_name="uo_out", sig_width=8, clk_name="clk")
    uo8_path = tmp_path / "uo_out.vcd"
    uo8_path.write_text(vcd_uo8, encoding="utf-8")

    dec8 = pv.load_capture(str(uo8_path), fmt="auto", bit_clocks=4)
    assert len(dec8.frames) == 1
    assert dec8.frames[0].do_id == 0x77 and dec8.frames[0].payload == b"VCD-OK"

    assert pv.main(["analyze", str(uo8_path), "--format", "vcd", "--bit-clocks", "4"]) == 0
    assert "VCD-OK" in capsys.readouterr().out

    # 3) 1-bit scalar uo6 VCD -> auto-extracts bit 0
    uo1_samples = pv.encode_do_uart_waveform(raw_do, bit_clocks=4, bit_index=None)
    vcd_uo1 = _make_vcd(uo1_samples, sig_name="uo6", sig_width=1, clk_name="clk")
    uo1_path = tmp_path / "uo6.vcd"
    uo1_path.write_text(vcd_uo1, encoding="utf-8")
    dec1 = pv.load_capture(str(uo1_path), fmt="vcd", bit_clocks=4)
    assert len(dec1.frames) == 1 and dec1.frames[0].payload == b"VCD-OK"


def test_vcd_clockless_xz_and_error_handling(tmp_path):
    # Clockless VCD with x/z values (x/z map to 0)
    vcd_text = (
        "$timescale 1ns $end\n"
        "$scope module top $end\n"
        "$var wire 4 ! pins [3:0] $end\n"
        "$upscope $end\n"
        "$enddefinitions $end\n"
        "$dumpvars\nbxxxx !\n$end\n"
        "#10\nb0101 !\n"
        "#20\nb1x1z !\n"
        "#30\nb1111 !\n"
    )
    assert pv.parse_vcd_waveform(vcd_text, clock="auto", mask=0xF) == [0b0101, 0b1010, 0b1111]
    assert pv.parse_vcd_waveform(vcd_text, clock=None, mask=0xF) == [0b0101, 0b1010, 0b1111]

    with pytest.raises(ValueError, match="missing \\$enddefinitions"):
        pv.parse_vcd_waveform("$timescale 1ns $end\n")
    with pytest.raises(ValueError, match="VCD signal 'nope' not found"):
        pv.parse_vcd_waveform(vcd_text, signal="nope")
    with pytest.raises(ValueError, match="VCD clock signal 'missing_clk' not found"):
        pv.parse_vcd_waveform(vcd_text, clock="missing_clk")

    # REPL load vcd and learn vcd
    raw_do = make_frame(b"RV", do_id=0x19, slot=0, flags=WON, ts=55)
    uo_samples = pv.encode_do_uart_waveform(raw_do, bit_clocks=4, bit_index=6)
    vcd_path = tmp_path / "repl.vcd"
    vcd_path.write_text(_make_vcd(uo_samples, sig_name="uo_out", sig_width=8), encoding="utf-8")

    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    assert session.run(io.StringIO(f"load {vcd_path} vcd 4\nquit\n")) == 0
    assert "Loaded 1 frame(s)" in out_buf.getvalue()


def test_hex_underscore_autodetect_and_rule_validation_and_filter_preserve(tmp_path):
    # Hex with underscores auto-detected consistently with decode_do_hex
    raw = make_frame(b"US", do_id=0x12, slot=0, flags=WON, ts=44)
    h = raw.hex()
    spaced = "_".join(h[i : i + 4] for i in range(0, len(h), 4))
    p_hex = tmp_path / "under.hex"
    p_hex.write_text(spaced + "\n", encoding="utf-8")
    dec = pv.load_capture(str(p_hex), fmt="auto")
    assert len(dec.frames) == 1 and dec.frames[0].payload == b"US"

    # parse_rule_specs validates hardware rule constraints (e.g. clocked needs clock+frame)
    with pytest.raises(ValueError, match="clock and a frame"):
        pv.parse_rule_specs(["slot=0 rate=1000000 pins=data mode=clocked"])
    with pytest.raises(ValueError, match="out of range"):
        pv.parse_rule_specs(["slot=8 rate=115200 pins=data"])

    # REPL rejects invalid slot/rule and preserves active filter when adding a valid rule
    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    script = "\n".join(
        [
            "demo race",
            "filter lane=1",
            "rule slot=9 rate=115200 pins=data",
            "rule slot=3 mode=clocked pins=data",
            "rule slot=1 rate=2000000 pins=data,clock,frame mode=clocked msb do=0x21",
            "quit",
        ]
    )
    assert session.run(io.StringIO(script)) == 0
    out_txt = out_buf.getvalue()
    assert "error: slot 9 out of range" in out_txt
    assert "error: a clocked rule needs a clock and a frame signal" in out_txt
    assert session.filtered is not None and len(session.filtered.records) == 4


def test_html_rule_dictionary_panel_and_single_frame_empty_edge_cases():
    raw, rmap = pv.synthesize_demo_capture()
    an = pv.analyze_frames(pv.decode_do_stream(raw), rules_map=rmap)
    doc = pv.render_html_report(an, title="Rule Dictionary Check")

    assert 'id="sec-rules"' in doc
    assert 'id="f-export"' in doc
    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', doc, re.S)
    assert m is not None
    embedded = json.loads(m.group(1))
    assert len(embedded["rules"]) == 3
    assert [r["slot"] for r in embedded["rules"]] == [0, 1, 2]
    assert embedded["rules"][2]["crc"] == "crc16+ones+inv"
    assert embedded["rules"][2]["hw_regs"]["r_left"] == "0xF0B8"

    # Zero-duration single-frame capture & empty capture render valid self-contained HTML
    single_doc = pv.render_html_report(pv.analyze_frames([DataObject(0x10, 0, WON, 500, b"ONE", time=500)]))
    empty_doc = pv.render_html_report(pv.analyze_frames([]))
    for d in (single_doc, empty_doc):
        assert d.startswith("<!DOCTYPE html>")
        urls = set(re.findall(r"https?://[^\s'\"<>]+", d))
        assert urls <= {"http://www.w3.org/2000/svg"}


def test_end_to_end_assembled_bridge_and_race_uo6_and_uo3_capture():
    """Run examples/race.s -D BRIDGE=1 (T0) + examples/bridge.s (T1) on Emu and decode uo[6] + bridged uo[0]."""
    race_src = open(os.path.join(ROOT, "examples", "race.s"), encoding="utf-8").read()
    bridge_src = open(os.path.join(ROOT, "examples", "bridge.s"), encoding="utf-8").read()
    p_race = asm.assemble(race_src, defines={"BRIDGE": 1})
    p_bridge = asm.assemble(bridge_src, defines={"TO": 1})

    emu = Emu()
    emu.load(0, p_race.words[0])
    emu.load(1, p_bridge.words[1])
    # Slot 0 (even, RX on ui0): 3 Mbaud UART (20 clk/bit), DO_ID 0x51
    # Slot 1 (TX on uo0): 3 Mbaud UART (20 clk/bit)
    emu.rules.slots[0] = Rule(20, ("data",), do_id=0x51, mode="single").words()
    emu.rules.slots[1] = Rule(20, ("data",), do_id=0x52, mode="single").words()
    emu.race.baud = 19  # 20 clocks/bit on uo[6]
    emu.start(0)
    emu.start(1)

    payload = b"BRIDGE-TEST!"
    ui_stream = pv.encode_do_uart_waveform(payload, bit_clocks=20, idle_before=40, idle_after=8000, bit_index=0)
    uo_samples: list[int] = []
    for ui_val in ui_stream:
        emu.step(ui_in=ui_val)
        uo_samples.append(emu.uo_out)

    # 1) Diagnostic uo[6] DO-frame stream decoded through protocol_visualizer
    do_res = pv.decode_do_uart_waveform(uo_samples, bit_clocks=20, bit_index=6)
    assert do_res.framing_errors == 0
    assert do_res.decoded.damaged == 0
    assert len(do_res.decoded.frames) >= 1
    assert do_res.decoded.frames[0].do_id == 0x51
    assert payload in b"".join(f.payload for f in do_res.decoded.frames)

    # 2) Bridged UART output on uo[0] carries the same payload autonomously
    bridged_uart = pv.decode_do_uart_waveform(uo_samples, bit_clocks=20, bit_index=0)
    assert payload in bridged_uart.raw_bytes


def test_vcd_iverilog_dumpvars_after_t0_bit_slice_and_uniform_resampling(tmp_path, capsys):
    # 1) Standard Icarus Verilog layout (#0 followed by $dumpvars), string token, and bit-sliced var name
    vcd_iv = (
        "$timescale 1ns $end\n"
        "$scope module top $end\n"
        "$var wire 8 ! uo_out [7:0] $end\n"
        "$var wire 1 # uo_out[6] $end\n"
        "$var string 1 $ note $end\n"
        "$upscope $end\n"
        "$enddefinitions $end\n"
        "#0\n"
        "$dumpvars\n"
        "b00000000 !\n"
        "0#\n"
        "$end\n"
        "#10\n"
        "shello 0$\n"
        "1#\n"
        "b01000000 !\n"
        "#20\n"
        "0#\n"
        "b00000000 !\n"
    )
    assert pv.parse_vcd_waveform(vcd_iv, signal="uo_out[6]", clock=None, mask=0xFF) == [1, 0]
    assert pv.parse_vcd_waveform(vcd_iv, signal="uo_out", clock=None, mask=0xFF) == [0x40, 0x00]

    # 2) Clockless edge-only VCD resampled uniformly via sample_period
    raw_do = make_frame(b"EDGE", do_id=0x61, slot=0, flags=WON, ts=99)
    trace = pv.encode_do_uart_waveform(raw_do, bit_clocks=4, idle_before=4, idle_after=4)
    # Build compressed edge-only VCD with 10 ticks per cycle
    edge_lines = [
        "$timescale 1ns $end",
        "$scope module la $end",
        "$var wire 1 ! uo6 $end",
        "$upscope $end",
        "$enddefinitions $end",
        "#0",
        "$dumpvars",
        f"{trace[0]}!",
        "$end",
    ]
    prev = trace[0]
    for cyc, bit in enumerate(trace[1:], 1):
        if bit != prev:
            edge_lines.append(f"#{cyc * 10}")
            edge_lines.append(f"{bit}!")
            prev = bit
    edge_lines.append(f"#{len(trace) * 10}")
    edge_vcd = "\n".join(edge_lines) + "\n"

    resampled = pv.parse_vcd_waveform(edge_vcd, signal="uo6", clock=None, mask=0xFF, sample_period=10)
    assert resampled == trace

    vcd_path = tmp_path / "edge_uo6.vcd"
    vcd_path.write_text(edge_vcd, encoding="utf-8")
    rc = pv.main(
        [
            "analyze",
            str(vcd_path),
            "--format",
            "vcd",
            "--signal",
            "uo6",
            "--clock",
            "",
            "--sample-period",
            "10",
            "--bit-clocks",
            "4",
        ]
    )
    assert rc == 0
    assert "EDGE" in capsys.readouterr().out

    with pytest.raises(ValueError, match="sample_period"):
        pv.parse_vcd_waveform(edge_vcd, sample_period=0)


def test_embedded_frame_resync_mode_switch_segment_and_edge_case_guards(tmp_path):
    # Valid DO frame beginning immediately inside a damaged frame's fake header must still decode
    inner = make_frame(b"INNER", do_id=0x25, slot=2, flags=WON, ts=120)
    # Fake AA 55 with valid-looking length 10, immediately followed by the real AA 55 frame
    fake_prefix = b"\xAA\x55\x99\x00\x00\x00\x00\x0A"
    res = pv.decode_do_stream(fake_prefix + inner)
    assert res.damaged >= 1
    assert len(res.frames) == 1
    assert res.frames[0].do_id == 0x25 and res.frames[0].payload == b"INNER"

    # Mode change on same (lane, slot, do_id) without explicit WON still starts a new LeadSegment
    f_single = DataObject(0x70, 7, LANE, 100, b"A", time=100)
    f_clocked = DataObject(0x70, 7, (1 << 6) | LANE, 200, b"B", time=200)
    an = pv.analyze_frames([f_single, f_clocked])
    assert len(an.segments) == 2
    assert [s.mode for s in an.segments] == ["single", "clocked"]

    # Zero-duration ASCII timeline prints single timestamp without duplicate mid/end labels
    one = pv.analyze_frames([DataObject(0x10, 0, WON, 500, b"Z", time=500)])
    tl = pv.render_ascii_timeline(one, width=80)
    axis_line = [ln for ln in tl.splitlines() if "500us" in ln][-1]
    assert axis_line.count("500us") == 1

    # JSONL rejects boolean values for integer fields
    with pytest.raises(ValueError, match="not bool"):
        pv.decode_do_jsonl('{"do": true, "slot": 0, "lane": 0, "mode": "single", "us": 0, "payload": ""}\n')

    # CLI rejects --frame-wave without --frame
    raw = make_frame(b"OK", do_id=0x10, slot=0, flags=WON, ts=10)
    cap_path = tmp_path / "one.bin"
    cap_path.write_bytes(raw)
    assert pv.main(["analyze", str(cap_path), "--frame-wave"]) == 1

    # REPL handles empty filtered frame list, auto-seeks wave, and exports rules in JSON
    json_path = tmp_path / "repl_rules.json"
    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    script = "\n".join(
        [
            "demo race",
            "filter slot=7",
            "frame 0",
            "filter clear",
            "wave",
            f"json {json_path}",
            "quit",
        ]
    )
    assert session.run(io.StringIO(script)) == 0
    transcript = out_buf.getvalue()
    assert "error: no frames available" in transcript
    assert "/" in transcript and "\\" in transcript  # auto-seeked SPI wave shows active transitions
    exported = json.loads(json_path.read_text(encoding="utf-8"))
    assert len(exported["rules"]) == 3
    assert [r["slot"] for r in exported["rules"]] == [0, 1, 2]


def test_jsonl_requires_do_fields_and_auto_detects_json_uart_traces(tmp_path):
    # JSON objects lacking 'do'/'payload' must never fabricate a fake DO frame
    with pytest.raises(ValueError, match="expected DO frame object"):
        pv.decode_do_jsonl('{"samples": [1, 0, 1]}\n')
    with pytest.raises(ValueError, match="expected DO frame object"):
        pv.decode_do_jsonl('{"unrelated": 42}\n')

    # load_capture(fmt="auto") auto-detects JSON sample array and {"samples": [...]} as 8N1 UART DO traces
    raw_do = make_frame(b"AUTO-U", do_id=0x63, slot=0, flags=WON, ts=77)
    trace = pv.encode_do_uart_waveform(raw_do, bit_clocks=4, idle_before=4, idle_after=4)
    arr_path = tmp_path / "uart_arr.json"
    obj_path = tmp_path / "uart_obj.json"
    arr_path.write_text(json.dumps(trace), encoding="utf-8")
    obj_path.write_text(json.dumps({"samples": trace}), encoding="utf-8")

    for path in (arr_path, obj_path):
        dec = pv.load_capture(str(path), fmt="auto", bit_clocks=4)
        assert len(dec.frames) == 1
        assert dec.frames[0].do_id == 0x63 and dec.frames[0].payload == b"AUTO-U"


def test_vcd_multipin_bundling_autodetect_and_bit_index_guard(tmp_path, capsys):
    # Build a 4-channel scalar VCD (separate 1-bit mosi, sck, cs, idle wires) from an SPI demo
    spi_samples, _ = pv.synthesize_demo_waveform("spi", unit=12, seed=9)
    def make_scalar_vcd(names: tuple[str, str, str, str]) -> str:
        ids = ("!", '"', "#", "$")
        lines = [
            "$timescale 1ns $end",
            "$scope module la $end",
            "$var wire 1 c clk $end",
        ]
        for nid, name in zip(ids, names):
            lines.append(f"$var wire 1 {nid} {name} $end")
        lines.extend(["$upscope $end", "$enddefinitions $end", "#0", "$dumpvars", "0c"])
        for pin, nid in enumerate(ids):
            lines.append(f"{(spi_samples[0] >> pin) & 1}{nid}")
        lines.append("$end")
        t = 10
        for val in spi_samples:
            lines.append(f"#{t}")
            lines.append("1c")
            for pin, nid in enumerate(ids):
                lines.append(f"{(val >> pin) & 1}{nid}")
            t += 10
            lines.append(f"#{t}")
            lines.append("0c")
            t += 10
        return "\n".join(lines) + "\n"

    # 1) Explicit comma-separated multi-pin VCD signal bundling (with '-' for unused ui3)
    named_vcd = make_scalar_vcd(("mosi", "sck", "cs", "unused"))
    parsed_named = pv.parse_vcd_waveform(named_vcd, signal="mosi,sck,cs,-", clock="clk", mask=0xF)
    assert parsed_named == [s & 0x7 for s in spi_samples]
    verdict = pv.analyze_waveform(parsed_named)
    assert verdict.credible and verdict.mode == "clocked"
    assert verdict.roles == ("data", "clock", "frame", "quiet")

    # 2) Auto-detect individual ui0..ui3 scalar pins when no ui_in bus exists
    ui_vcd = make_scalar_vcd(("ui0", "ui1", "ui2", "ui3"))
    assert pv.parse_vcd_waveform(ui_vcd, signal=None, clock="auto", mask=0xF) == spi_samples

    # 3) Explicit --bit-index >= VCD signal width raises clear ValueError
    raw_do = make_frame(b"BIT", do_id=0x15, slot=0, flags=WON, ts=10)
    uo1_vcd = _make_vcd(pv.encode_do_uart_waveform(raw_do, bit_clocks=4), sig_name="uo6", sig_width=1, clk_name="clk")
    uo1_path = tmp_path / "uo6_1b.vcd"
    uo1_path.write_text(uo1_vcd, encoding="utf-8")
    with pytest.raises(ValueError, match="bit_index 6 out of range for 1-bit VCD signal"):
        pv.load_capture(str(uo1_path), fmt="vcd", bit_clocks=4, bit_index=6)

    # 4) Invalid multi-pin VCD spec raises ValueError
    with pytest.raises(ValueError, match="invalid multi-pin"):
        pv.parse_vcd_waveform(named_vcd, signal="-,-")


def test_decode_rule_bytes_cli_repl_and_filter_bounds(tmp_path, capsys):
    specs = [
        "slot=0 rate=115200 pins=data mode=single code=levels do=0x10",
        "slot=2 rate=1000000 pins=data mode=single code=manchester sync=0xD5 crc=crc16+ones+inv do=0x32",
    ]
    blob = b""
    parsed_rules = []
    for spec in specs:
        slot, rule = pv.parse_rule_spec(spec)
        parsed_rules.append((slot, rule))
        blob += rule.to_bytes(slot)

    decoded = pv.decode_rule_bytes(blob)
    assert len(decoded) == 2
    assert decoded[0][0] == 0 and decoded[0][1].do_id == 0x10
    assert decoded[1][0] == 2 and decoded[1][1].crc_key == "crc16+ones+inv"
    assert decoded[1][1].hw_regs["r_left"] == 0xF0B8

    with pytest.raises(ValueError, match="multiple of 9 bytes"):
        pv.decode_rule_bytes(b"\x00\x01\x02")
    with pytest.raises(ValueError, match="slot 9 out of range"):
        pv.decode_rule_bytes(bytes([9]) + b"\x00" * 8)

    # CLI rule-decode --bytes with JSON export
    json_out = tmp_path / "rules_bytes.json"
    rc = pv.main(["rule-decode", "--bytes", blob.hex(" "), "--json-out", str(json_out)])
    assert rc == 0
    cli_out = capsys.readouterr().out
    assert "RULE DICTIONARY SLOT 0" in cli_out and "RULE DICTIONARY SLOT 2" in cli_out
    exported = json.loads(json_out.read_text(encoding="utf-8"))
    assert [r["slot"] for r in exported] == [0, 2]

    # REPL rule-decode --bytes, plus REPL load/learn sample_period parity
    raw_do = make_frame(b"SP", do_id=0x44, slot=0, flags=WON, ts=11)
    trace = pv.encode_do_uart_waveform(raw_do, bit_clocks=4, idle_before=4, idle_after=4)
    edge_lines = [
        "$timescale 1ns $end",
        "$scope module la $end",
        "$var wire 1 ! uo6 $end",
        "$upscope $end",
        "$enddefinitions $end",
        "#0",
        "$dumpvars",
        f"{trace[0]}!",
        "$end",
    ]
    prev = trace[0]
    for cyc, bit in enumerate(trace[1:], 1):
        if bit != prev:
            edge_lines.extend([f"#{cyc * 5}", f"{bit}!"])
            prev = bit
    edge_lines.append(f"#{len(trace) * 5}")
    vcd_path = tmp_path / "edge_repl.vcd"
    vcd_path.write_text("\n".join(edge_lines) + "\n", encoding="utf-8")

    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    script = "\n".join(
        [
            f"rule-decode --bytes {blob.hex(' ')}",
            f"load {vcd_path} vcd 4 auto uo6 none 5",
            "quit",
        ]
    )
    assert session.run(io.StringIO(script)) == 0
    rep = out_buf.getvalue()
    assert "RULE DICTIONARY SLOT 0" in rep and "RULE DICTIONARY SLOT 2" in rep
    assert "Loaded 1 frame(s)" in rep

    # Filter bounds validation & HTML waveform cursor/button presence
    raw, rmap = pv.synthesize_demo_capture()
    an = pv.analyze_frames(pv.decode_do_stream(raw), rules_map=rmap)
    with pytest.raises(ValueError, match="invalid slot"):
        an.filter(slot=8)
    with pytest.raises(ValueError, match="invalid do_id"):
        an.filter(do_id=256)

    samples, rest = pv.synthesize_demo_waveform("spi", unit=16)
    verdict = pv.analyze_waveform(samples, rest=rest)
    doc = pv.render_html_report(an, waveform=samples, verdict=verdict)
    assert 'id="w-first-edge"' in doc and 'id="w-reset"' in doc and 'id="w-cursor"' in doc


def test_won_and_lost_lead_same_frame_and_cli_json_and_guards(tmp_path, capsys):
    # A single frame carrying both WON and LOST_LEAD closes its own 1-frame leadership segment immediately
    f_one = DataObject(0x10, 0, WON | LOST_LEAD, 100, b"ONE", time=100)
    f_two = DataObject(0x10, 0, 0, 200, b"TWO", time=200)
    an = pv.analyze_frames([f_one, f_two])
    assert len(an.segments) == 2
    assert an.segments[0].won_explicit is True and an.segments[0].lost_explicit is True and an.segments[0].frame_count == 1
    assert an.segments[1].won_explicit is False and an.segments[1].lost_explicit is False and an.segments[1].frame_count == 1

    # CLI guards: --clk <= 0 and rule-decode --slot out of 0..7
    assert pv.main(["--clk", "0", "demo"]) == 1
    assert "positive" in capsys.readouterr().err
    assert pv.main(["rule-decode", "0c35", "1006", "8002", "0000", "--slot", "8"]) == 1
    assert "out of range" in capsys.readouterr().err

    # CLI learn --json-out + --html populates suggested rule slot 7 in HTML Rule Dictionary panel
    learn_html = tmp_path / "learn_sug.html"
    learn_json = tmp_path / "learn_sug.json"
    assert pv.main(["learn", "--demo", "spi", "--unit", "16", "--html", str(learn_html), "--json-out", str(learn_json)]) == 0
    capsys.readouterr()
    verdict_json = json.loads(learn_json.read_text(encoding="utf-8"))
    assert verdict_json["credible"] is True and verdict_json["mode"] == "clocked"
    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', learn_html.read_text(encoding="utf-8"), re.S)
    assert m is not None
    embedded_learn = json.loads(m.group(1))
    assert len(embedded_learn["rules"]) == 1 and embedded_learn["rules"][0]["slot"] == 7

    # CLI demo --json-out exports analysis, verdict, and rules
    demo_json = tmp_path / "demo_out.json"
    assert pv.main(["demo", "--signal", "uart", "--unit", "16", "--json-out", str(demo_json)]) == 0
    capsys.readouterr()
    demo_data = json.loads(demo_json.read_text(encoding="utf-8"))
    assert demo_data["analysis"]["summary"]["frame_count"] == 10
    assert demo_data["verdict"]["mode"] == "single"
    assert [r["slot"] for r in demo_data["rules"]] == [0, 1, 2]


def test_repl_load_vcd_auto_signal_and_aliased_vcd_ids(tmp_path):
    # Aliased VCD variable IDs across scopes (tb.uo_out and tb.dut.uo_out share id '"')
    raw_do = make_frame(b"ALIAS", do_id=0x51, slot=0, flags=WON, ts=33)
    uo_trace = pv.encode_do_uart_waveform(raw_do, bit_clocks=4, idle_before=4, idle_after=4, bit_index=6)
    lines = [
        "$timescale 1ns $end",
        "$scope module tb $end",
        '$var wire 8 " uo_out [7:0] $end',
        "$scope module dut $end",
        '$var wire 8 " uo_out [7:0] $end',
        "$upscope $end",
        "$upscope $end",
        "$enddefinitions $end",
        "#0",
        "$dumpvars",
        f'b{uo_trace[0]:08b} "',
        "$end",
    ]
    prev = uo_trace[0]
    for cyc, val in enumerate(uo_trace[1:], 1):
        if val != prev:
            lines.extend([f"#{cyc * 5}", f'b{val:08b} "'])
            prev = val
    lines.append(f"#{len(uo_trace) * 5}")
    vcd_path = tmp_path / "aliased.vcd"
    vcd_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    # REPL load using 'auto' placeholder for signal so clock=none and sample_period=5 can be passed
    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    assert session.run(io.StringIO(f"load {vcd_path} vcd 4 auto auto none 5\nquit\n")) == 0
    assert "Loaded 1 frame(s)" in out_buf.getvalue()
    assert session.analysis is not None and session.analysis.records[0].obj.payload == b"ALIAS"


def test_vcd_spaced_bit_selects_and_dumpvars_without_t0_resampling():
    # Single-bit select with whitespace declared BEFORE the 8-bit bus must not shadow the bus
    vcd_spaced = (
        "$timescale 1ns $end\n"
        "$scope module dut $end\n"
        "$var wire 1 # uo_out [6] $end\n"
        "$var wire 8 ! uo_out [7:0] $end\n"
        "$var wire 1 a ui_in [0] $end\n"
        "$var wire 1 b ui_in [1] $end\n"
        "$var wire 1 c ui_in [2] $end\n"
        "$var wire 1 d ui_in [3] $end\n"
        "$upscope $end\n"
        "$enddefinitions $end\n"
        "#0\n"
        "$dumpvars\n"
        "0#\nb00000000 !\n0a\n0b\n0c\n0d\n"
        "$end\n"
        "#10\n"
        "1#\nb01000001 !\n1a\n0b\n1c\n0d\n"
        "#20\n"
        "0#\nb00000010 !\n0a\n1b\n0c\n1d\n"
    )
    assert pv.parse_vcd_waveform(vcd_spaced, signal="uo_out[6]", clock=None, mask=0xFF) == [1, 0]
    assert pv.parse_vcd_waveform(vcd_spaced, signal="uo_out", clock=None, mask=0xFF) == [0x41, 0x02]
    assert pv.parse_vcd_waveform(vcd_spaced, signal="ui_in[0],ui_in[1],ui_in[2],ui_in[3]", clock=None, mask=0xF) == [0b0101, 0b1010]

    # Clockless VCD where $dumpvars precedes the first timestamp (no #0) must preserve [0..first_t)
    vcd_no_t0 = (
        "$timescale 1ns $end\n"
        "$scope module la $end\n"
        "$var wire 1 ! uo6 $end\n"
        "$upscope $end\n"
        "$enddefinitions $end\n"
        "$dumpvars\n"
        "1!\n"
        "$end\n"
        "#40\n"
        "0!\n"
        "#60\n"
        "1!\n"
        "#80\n"
    )
    assert pv.parse_vcd_waveform(vcd_no_t0, signal="uo6", clock=None, mask=0xFF, sample_period=10) == [1, 1, 1, 1, 0, 0, 1, 1]


def test_hex_bare_0x_and_waveform_validation_guards():
    with pytest.raises(ValueError, match="invalid character"):
        pv.decode_do_hex("0x")
    with pytest.raises(ValueError, match="pin_mask"):
        pv.analyze_waveform([0, 1], pin_mask=16)
    with pytest.raises(ValueError, match="pin_mask"):
        pv.analyze_waveform([0, 1], pin_mask=-1)
    with pytest.raises(ValueError, match="stop_cycle"):
        pv.analyze_waveform([0, 1], stop_cycle=-1)
    with pytest.raises(ValueError, match="unit"):
        pv.synthesize_demo_waveform("uart", unit=0)


def test_html_exact_edges_no_aliasing_and_ab_measurement_cursors():
    # 10,000-cycle waveform with a single 1-clock pulse at cycle 5001 (missed by step=7 subsampling)
    samples = [0] * 10_000
    samples[5001] = 0b0101
    doc = pv.render_html_report(waveform=samples, title="Exact Edge Check", max_wave_samples=1600)
    assert 'id="w-measure"' in doc
    assert "Click wave to measure" in doc
    urls = set(re.findall(r"https?://[^\s'\"<>]+", doc))
    assert urls <= {"http://www.w3.org/2000/svg"}

    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', doc, re.S)
    assert m is not None
    wf = json.loads(m.group(1))["waveform"]
    assert wf["original_len"] == 10_000
    assert wf["step"] > 1
    assert wf["edges"] == [[0, 0], [5001, 0b0101], [5002, 0]]

    # Dense signal exceeding 8,000 transitions falls back cleanly to samples (edges=None)
    dense = [i & 1 for i in range(9000)]
    assert pv._extract_waveform_edges(dense) is None


def test_cli_analyze_time_window_and_unified_dual_channel_vcd_e2e(tmp_path, capsys):
    # 1) --min-us / --max-us CLI filters match TimelineAnalysis.filter()
    raw_demo, _ = pv.synthesize_demo_capture()
    cap_path = tmp_path / "demo_win.bin"
    cap_path.write_bytes(raw_demo)
    assert pv.main(["analyze", str(cap_path), "--min-us", "2000", "--max-us", "3500"]) == 0
    assert "Frames: 4" in capsys.readouterr().out

    # 2) Assemble examples/race.s, run on Emu, dump BOTH ui_in and uo_out into one VCD, and analyze in one shot
    race_src = open(os.path.join(ROOT, "examples", "race.s"), encoding="utf-8").read()
    prog = asm.assemble(race_src, defines={"AUTO": 0})
    emu = Emu()
    emu.load(0, prog.words[0])
    emu.load(1, prog.words[1])
    emu.rules.slots[0] = Rule(20, ("data",), do_id=0x42, mode="single").words()
    emu.race.baud = 19
    emu.start(0)
    emu.start(1)

    payload = b"DUAL-VCD-LEARNER-AND-DO-STREAM-0123456789!?"
    ui_stream = pv.encode_do_uart_waveform(payload, bit_clocks=20, idle_before=40, idle_after=4000, bit_index=0)
    uo_stream: list[int] = []
    for ui_val in ui_stream:
        emu.step(ui_in=ui_val)
        uo_stream.append(emu.uo_out)

    # Build a dual-channel IEEE 1364 VCD containing clk, ui_in[7:0], and uo_out[7:0]
    vcd_lines = [
        "$timescale 1ns $end",
        "$scope module sim $end",
        "$var wire 1 ! clk $end",
        '$var wire 8 " ui_in [7:0] $end',
        "$var wire 8 # uo_out [7:0] $end",
        "$upscope $end",
        "$enddefinitions $end",
        "#0",
        "$dumpvars",
        "0!",
        f'b{ui_stream[0]:08b} "',
        f"b{uo_stream[0]:08b} #",
        "$end",
    ]
    t = 10
    prev_ui, prev_uo = ui_stream[0], uo_stream[0]
    for ui_v, uo_v in zip(ui_stream, uo_stream):
        vcd_lines.append(f"#{t}")
        vcd_lines.append("1!")
        if ui_v != prev_ui:
            vcd_lines.append(f'b{ui_v:08b} "')
            prev_ui = ui_v
        if uo_v != prev_uo:
            vcd_lines.append(f"b{uo_v:08b} #")
            prev_uo = uo_v
        t += 10
        vcd_lines.append(f"#{t}")
        vcd_lines.append("0!")
        t += 10
    dual_vcd = tmp_path / "dual_sim.vcd"
    dual_vcd.write_text("\n".join(vcd_lines) + "\n", encoding="utf-8")

    html_out = tmp_path / "combined.html"
    json_out = tmp_path / "combined.json"
    rc = pv.main(
        [
            "analyze",
            str(dual_vcd),
            "--format",
            "vcd",
            "--signal",
            "uo_out",
            "--ui-signal",
            "ui_in",
            "--bit-clocks",
            "20",
            "--html",
            str(html_out),
            "--json-out",
            str(json_out),
        ]
    )
    assert rc == 0
    stdout = capsys.readouterr().out
    assert "PROTOCOL DO-FRAME TIMELINE ANALYZER" in stdout
    assert "0x42" in stdout
    assert "PROTOCOL LEARNER VERDICT  [CREDIBLE]" in stdout

    exported = json.loads(json_out.read_text(encoding="utf-8"))
    assert exported["summary"]["frame_count"] >= 1
    assert exported["verdict"]["credible"] is True and exported["verdict"]["mode"] == "single"

    html_txt = html_out.read_text(encoding="utf-8")
    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', html_txt, re.S)
    assert m is not None
    embedded = json.loads(m.group(1))
    assert embedded["analysis"]["summary"]["frame_count"] >= 1
    assert embedded["verdict"]["credible"] is True
    assert isinstance(embedded["waveform"]["edges"], list) and len(embedded["waveform"]["edges"]) > 10

    # Reject --ui-signal on stdin without --ui-wave
    assert pv.main(["analyze", "-", "--ui-signal", "ui_in"]) == 1
    capsys.readouterr()


@pytest.mark.parametrize("bit_clocks", [4, 12, 20, 35])
def test_auto_uart_bit_clocks_estimation_and_cli_repl(bit_clocks, tmp_path, capsys):
    raw, _ = pv.synthesize_demo_capture()
    trace_1b = pv.encode_do_uart_waveform(raw, bit_clocks=bit_clocks, idle_before=bit_clocks * 3, idle_after=bit_clocks * 2)
    assert pv.estimate_uart_bit_clocks(trace_1b) == bit_clocks
    res_1b = pv.decode_do_uart_waveform(trace_1b, bit_clocks="auto")
    assert res_1b.bit_clocks == bit_clocks
    assert res_1b.framing_errors == 0
    assert len(res_1b.decoded.frames) == 10

    # 8-bit uo_out trace with noise on other bits -> auto-detect bit_clocks on bit_index=6
    trace_8b = [v | 0xA5 for v in pv.encode_do_uart_waveform(raw, bit_clocks=bit_clocks, bit_index=6)]
    res_8b = pv.decode_do_uart_waveform(trace_8b, bit_clocks="auto", bit_index=6)
    assert res_8b.bit_clocks == bit_clocks
    assert len(res_8b.decoded.frames) == 10

    if bit_clocks == 12:
        p = tmp_path / "auto_uart.json"
        p.write_text(json.dumps(trace_8b), encoding="utf-8")
        assert pv.main(["analyze", str(p), "--format", "uart", "--bit-clocks", "auto", "--bit-index", "6"]) == 0
        out = capsys.readouterr().out
        assert "Frames: 10" in out and "HELLO" in out

        # REPL load with bit_clocks=auto
        out_buf = io.StringIO()
        session = pv.InteractiveSession(out=out_buf)
        assert session.run(io.StringIO(f"load {p} uart auto 6\nquit\n")) == 0
        assert "Loaded 10 frame(s)" in out_buf.getvalue()
        assert session.analysis is not None and session.analysis.uart_bit_clocks == 12


def test_auto_uart_bit_clocks_error_guards(tmp_path, capsys):
    with pytest.raises(ValueError, match="empty waveform"):
        pv.estimate_uart_bit_clocks([])
    with pytest.raises(ValueError, match="no signal transitions"):
        pv.estimate_uart_bit_clocks([1] * 64)
    with pytest.raises(ValueError, match="bit_clocks"):
        pv.decode_do_uart_waveform([1, 0, 1], bit_clocks="0")
    with pytest.raises(ValueError, match="invalid literal"):
        pv.decode_do_uart_waveform([1, 0, 1], bit_clocks="bogus")

    # CLI rejects invalid --bit-clocks even on binary capture
    raw = make_frame(b"OK", do_id=0x10, slot=0, flags=WON, ts=10)
    cap_path = tmp_path / "cap.bin"
    cap_path.write_bytes(raw)
    assert pv.main(["analyze", str(cap_path), "--bit-clocks", "0"]) == 1
    assert "bit_clocks" in capsys.readouterr().err


def test_vcd_vector_bit_select_and_slice_on_bus_only_vcd(tmp_path, capsys):
    # Bus-only VCD (like real Icarus Verilog / Verilator / cocotb dumps): only uo_out [7:0] and ui_in [7:0] exist
    raw_do = make_frame(b"SLICE!", do_id=0x49, slot=0, flags=WON, ts=88)
    uo_samples = [v | 0x25 for v in pv.encode_do_uart_waveform(raw_do, bit_clocks=8, bit_index=6)]
    vcd_uo = _make_vcd(uo_samples, sig_name="uo_out", sig_width=8, clk_name="clk")
    uo_path = tmp_path / "bus_uo.vcd"
    uo_path.write_text(vcd_uo, encoding="utf-8")

    # Select single bit uo_out[6] directly from 8-bit bus + auto-detect bit_clocks
    dec = pv.load_capture(str(uo_path), fmt="vcd", signal="uo_out[6]", bit_clocks="auto")
    assert dec.uart_bit_clocks == 8
    assert len(dec.frames) == 1
    assert dec.frames[0].do_id == 0x49 and dec.frames[0].payload == b"SLICE!"

    # Select 4-bit slice ui_in[3:0] and reordered comma-separated bus bit-selects ui_in[2],ui_in[0],ui_in[1],-
    spi_samples, _ = pv.synthesize_demo_waveform("spi", unit=12, seed=4)
    # Put SPI pins in bits [2:0] with unrelated upper nibble 0xA0
    bus_samples = [0xA0 | s for s in spi_samples]
    vcd_ui = _make_vcd(bus_samples, sig_name="ui_in", sig_width=8, clk_name="clk")
    assert pv.parse_vcd_waveform(vcd_ui, signal="ui_in[3:0]", clock="clk", mask=0xF) == spi_samples

    # Reorder bits: ui0<-ui_in[2] (CS#), ui1<-ui_in[0] (MOSI), ui2<-ui_in[1] (SCK), ui3<-0
    remapped = pv.parse_vcd_waveform(vcd_ui, signal="ui_in[2],ui_in[0],ui_in[1],-", clock="clk", mask=0xF)
    expected_remapped = [(((s >> 2) & 1) | (((s >> 0) & 1) << 1) | (((s >> 1) & 1) << 2)) for s in spi_samples]
    assert remapped == expected_remapped

    # Non-zero LSB bus [15:8]: selecting bus[14] extracts bit offset 6
    vcd_hi = (
        "$timescale 1ns $end\n"
        "$scope module top $end\n"
        "$var wire 8 ! hi_bus [15:8] $end\n"
        "$upscope $end\n"
        "$enddefinitions $end\n"
        "#0\n$dumpvars\nb00000000 !\n$end\n"
        "#10\nb01000000 !\n"
        "#20\nb10000000 !\n"
    )
    assert pv.parse_vcd_waveform(vcd_hi, signal="hi_bus[14]", clock=None, mask=0xFF) == [1, 0]
    assert pv.parse_vcd_waveform(vcd_hi, signal="hi_bus[15:14]", clock=None, mask=0xFF) == [0b01, 0b10]

    # Out-of-range bit select, inverted slice, and multi-bit slice inside multi-pin list raise ValueError
    with pytest.raises(ValueError, match="out of range"):
        pv.parse_vcd_waveform(vcd_uo, signal="uo_out[8]")
    with pytest.raises(ValueError, match="out of range"):
        pv.parse_vcd_waveform(vcd_uo, signal="uo_out[1:4]")
    with pytest.raises(ValueError, match="1-bit pin selectors"):
        pv.parse_vcd_waveform(vcd_ui, signal="ui_in[3:0],-")


def test_filter_inverted_time_window_and_html_exact_pan_controls():
    raw, _ = pv.synthesize_demo_capture()
    an = pv.analyze_frames(pv.decode_do_stream(raw))
    with pytest.raises(ValueError, match="min_us"):
        an.filter(min_us=3000, max_us=1000)

    # HTML report uses exact-cycle pan bounds (syncPanBounds) instead of coarse 0..100% quantization
    samples, rest = pv.synthesize_demo_waveform("spi", unit=16)
    verdict = pv.analyze_waveform(samples, rest=rest)
    doc = pv.render_html_report(an, waveform=samples, verdict=verdict)
    assert "function syncPanBounds" in doc
    assert "(Number(wPan.value) / 100)" not in doc
    assert "scrollIntoView" in doc


def test_render_ascii_frame_detail_empty_and_single_byte_ranges():
    f_empty = DataObject(0x10, 0, WON, 100, b"", time=100)
    f_one = DataObject(0x10, 0, 0, 200, b"\xAB", time=200)
    f_three = DataObject(0x10, 0, 0, 300, b"XYZ", time=300)
    an = pv.analyze_frames([f_empty, f_one, f_three])

    d0 = pv.render_ascii_frame_detail(an.records[0])
    assert "[8..7]" not in d0
    assert "[--]" in d0 and "(empty)" in d0 and "OK" in d0

    d1 = pv.render_ascii_frame_detail(an.records[1])
    assert "[8..8]" not in d1
    assert "  [8]    VALUE  : ab" in d1 and "OK" in d1

    d2 = pv.render_ascii_frame_detail(an.records[2])
    assert "  [8..10] VALUE  : 58 59 5a" in d2


def test_stream_reassembly_latency_stats_ascii_html_and_repl(tmp_path, capsys):
    raw, rmap = pv.synthesize_demo_capture()
    an = pv.analyze_frames(pv.decode_do_stream(raw), rules_map=rmap)

    assert len(an.streams) == 3
    s0, s1, s2 = an.streams
    assert (s0.slot, s0.do_id, s0.frame_count) == (0, 0x10, 4)
    assert s0.payload == b"HELLO UART-01!OK:42BYE"
    assert s0.min_delta_us == 420 and s0.max_delta_us == 470 and s0.errors == 1
    assert (s1.slot, s1.do_id, s1.frame_count, s1.drops) == (1, 0x21, 4, 1)
    assert s1.payload.startswith(b"\xDE\xAD\xBE\xEF") and s1.payload.endswith(b"\x99\xAA")
    assert (s2.slot, s2.do_id, s2.payload) == (2, 0x32, b"MANCH#1MANCH#2")
    assert s2.min_delta_us == 530 and s2.avg_delta_us == 530.0 and s2.max_delta_us == 530

    # Serialized JSON includes reassembled streams
    d = an.to_dict()
    assert len(d["streams"]) == 3
    assert d["streams"][0]["payload_ascii"] == "HELLO UART-01!OK:42BYE"

    # ASCII streams renderer + CLI --streams + REPL streams
    st_txt = pv.render_ascii_streams(an)
    assert "REASSEMBLED DO PAYLOAD STREAMS" in st_txt
    assert "HELLO UART-01!OK:42BYE" in st_txt
    assert "MANCH#1MANCH#2" in st_txt

    cap_path = tmp_path / "demo_streams.bin"
    cap_path.write_bytes(raw)
    assert pv.main(["analyze", str(cap_path), "--streams"]) == 0
    cli_out = capsys.readouterr().out
    assert "REASSEMBLED DO PAYLOAD STREAMS" in cli_out and "HELLO UART-01!OK:42BYE" in cli_out

    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    assert session.run(io.StringIO("demo race\nstreams\nquit\n")) == 0
    assert "HELLO UART-01!OK:42BYE" in out_buf.getvalue()

    # HTML includes streams table, CSV export, Prev/Next edge controls, suggested learned slot 7, and zero external URLs
    samples, rest = pv.synthesize_demo_waveform("spi", unit=16)
    verdict = pv.analyze_waveform(samples, rest=rest)
    doc = pv.render_html_report(an, waveform=samples, verdict=verdict)
    assert 'id="f-export-csv"' in doc
    assert 'id="stream-tbody"' in doc
    assert 'id="w-prev-edge"' in doc and 'id="w-next-edge"' in doc
    urls = set(re.findall(r"https?://[^\s'\"<>]+", doc))
    assert urls <= {"http://www.w3.org/2000/svg"}

    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', doc, re.S)
    assert m is not None
    embedded = json.loads(m.group(1))
    assert len(embedded["analysis"]["streams"]) == 3
    assert [r["slot"] for r in embedded["rules"]] == [0, 1, 2, 7]
    assert embedded["rules"][-1].get("suggested") is True


def test_vcd_inspect_bit_selected_clock_spaced_range_and_vcd_export_roundtrip(tmp_path, capsys):
    # 1) Spaced VCD range [7 : 0] + bit-selected clock ctrl[1]
    vcd_spaced_clk = (
        "$timescale 10 ns $end\n"
        "$scope module top $end\n"
        "$var wire 4 ! ctrl [3 : 0] $end\n"
        '$var wire 8 " data [7 : 0] $end\n'
        "$upscope $end\n"
        "$enddefinitions $end\n"
        "#0\n$dumpvars\nb0000 !\nb00000000 \"\n$end\n"
        "#10\nb0010 !\nb00010001 \"\n"
        "#20\nb0000 !\n"
        "#30\nb0010 !\nb00100010 \"\n"
        "#40\nb0000 !\n"
    )
    info = pv.inspect_vcd_header(vcd_spaced_clk)
    assert info.timescale == "10 ns"
    assert info.start_time == 0 and info.end_time == 40 and info.timestamp_count == 5
    assert [(s.full_name, s.width, s.msb, s.lsb) for s in info.signals] == [
        ("top.ctrl", 4, 3, 0),
        ("top.data", 8, 7, 0),
    ]
    assert pv.parse_vcd_waveform(vcd_spaced_clk, signal="data", clock="ctrl[1]", mask=0xFF) == [0x11, 0x22]
    with pytest.raises(ValueError, match="must be 1 bit wide"):
        pv.parse_vcd_waveform(vcd_spaced_clk, signal="data", clock="ctrl", mask=0xFF)

    # CLI vcd-info + JSON export
    vcd_path = tmp_path / "spaced.vcd"
    vcd_path.write_text(vcd_spaced_clk, encoding="utf-8")
    info_json = tmp_path / "vcd_info.json"
    assert pv.main(["vcd-info", str(vcd_path), "--json-out", str(info_json)]) == 0
    cli_out = capsys.readouterr().out
    assert "VCD SIGNAL INVENTORY" in cli_out and "top.ctrl" in cli_out and "top.data" in cli_out
    assert json.loads(info_json.read_text(encoding="utf-8"))["end_time"] == 40

    # 2) write_vcd_waveform lossless round-trip for ui_in, uo_out, and uo6
    ui_seq = [0x01, 0x03, 0x07, 0x05, 0x00, 0x0F]
    uo_seq = [0x40, 0x00, 0x41, 0x40, 0x02, 0x40]
    exported_vcd = pv.write_vcd_waveform(ui_seq, uo_samples=uo_seq)
    assert pv.parse_vcd_waveform(exported_vcd, signal="ui_in", clock="clk", mask=0xFF) == ui_seq
    assert pv.parse_vcd_waveform(exported_vcd, signal="uo_out", clock="clk", mask=0xFF) == uo_seq
    assert pv.parse_vcd_waveform(exported_vcd, signal="uo6", clock="clk", mask=0xFF) == [(v >> 6) & 1 for v in uo_seq]

    # REPL vcd-info and vcd-export
    repl_vcd = tmp_path / "repl_out.vcd"
    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    script = f"vcd-info {vcd_path}\nlearn uart 12\nvcd-export {repl_vcd}\nquit\n"
    assert session.run(io.StringIO(script)) == 0
    rep = out_buf.getvalue()
    assert "VCD SIGNAL INVENTORY" in rep
    assert "Wrote IEEE 1364 VCD waveform" in rep
    assert repl_vcd.is_file()
    assert pv.load_waveform_samples(str(repl_vcd), signal="ui_in", clock="clk") == session.waveform


def test_simulate_race_and_bridge_capture_cli_and_vcd_roundtrip(tmp_path, capsys):
    # 1) Direct Python API: race.s + bridge.s on Emu, checking both uo[6] DO frames and bridged uo[0]
    rmap = pv.parse_rule_specs(
        [
            "slot=0 clocks=20 pins=data mode=single code=levels do=0x55",
            "slot=1 clocks=20 pins=data mode=single code=levels do=0x56",
        ]
    )
    payload = b"SIM-BRIDGE-OK!"
    ui_stim = pv.encode_do_uart_waveform(payload, bit_clocks=20, idle_before=40, idle_after=40, bit_index=0)
    sim = pv.simulate_race_capture(rmap, ui_stim, baud_clocks=20, bridge_to=1, tail_cycles=6000)

    assert sim.uart_result.framing_errors == 0
    assert sim.analysis.damaged == 0
    assert len(sim.analysis.records) >= 1
    assert sim.analysis.records[0].obj.do_id == 0x55
    assert any(payload in st.payload for st in sim.analysis.streams)
    # Bridged UART on uo[0] carries the same payload
    bridged = pv.decode_do_uart_waveform(sim.uo_samples, bit_clocks=20, bit_index=0)
    assert payload in bridged.raw_bytes

    # Validation guards
    with pytest.raises(ValueError, match="baud_clocks"):
        pv.simulate_race_capture(rmap, ui_stim, baud_clocks=0)
    with pytest.raises(ValueError, match="not defined"):
        pv.simulate_race_capture({0: rmap[0]}, ui_stim, bridge_to=2)
    with pytest.raises(ValueError, match="at least one rule"):
        pv.simulate_race_capture({}, ui_stim, auto_learn=False)

    # 2) CLI simulate -> VCD + HTML + JSON -> re-analyze generated VCD with auto bit-clocks!
    vcd_out = tmp_path / "sim_race.vcd"
    html_out = tmp_path / "sim_race.html"
    json_out = tmp_path / "sim_race.json"
    rc = pv.main(
        [
            "simulate",
            "--signal",
            "uart",
            "--payload",
            "CLI-RACE-VCD-0123456789!?",
            "--unit",
            "40",
            "--baud-clocks",
            "20",
            "--vcd-out",
            str(vcd_out),
            "--html",
            str(html_out),
            "--json-out",
            str(json_out),
        ]
    )
    assert rc == 0
    sim_stdout = capsys.readouterr().out
    assert "PROTOCOL DO-FRAME TIMELINE ANALYZER" in sim_stdout
    assert "REASSEMBLED DO PAYLOAD STREAMS" in sim_stdout
    assert vcd_out.is_file() and html_out.is_file() and json_out.is_file()
    sim_json = json.loads(json_out.read_text(encoding="utf-8"))
    assert sim_json["analysis"]["summary"]["frame_count"] >= 1

    # Re-analyze the exported VCD from scratch with auto UART bit-clock detection
    re_dec = pv.load_capture(str(vcd_out), fmt="vcd", signal="uo_out[6]", clock="clk", bit_clocks="auto")
    assert re_dec.uart_bit_clocks == 20
    assert len(re_dec.frames) >= 1
    assert b"CLI-RACE-VCD-0123456789!?" in b"".join(f.payload for f in re_dec.frames)


def test_simulate_manchester_produces_do_frames_and_credible_verdict(tmp_path, capsys):
    json_out = tmp_path / "manch_sim.json"
    rc = pv.main(
        [
            "simulate",
            "--signal",
            "manchester",
            "--unit",
            "20",
            "--baud-clocks",
            "20",
            "--json-out",
            str(json_out),
        ]
    )
    assert rc == 0
    stdout = capsys.readouterr().out
    assert "PROTOCOL DO-FRAME TIMELINE ANALYZER" in stdout
    assert "0x32" in stdout

    data = json.loads(json_out.read_text(encoding="utf-8"))
    assert data["analysis"]["summary"]["frame_count"] >= 1
    assert data["analysis"]["summary"]["damaged_frames"] == 0
    assert data["analysis"]["summary"]["skipped_bytes"] == 0
    assert data["verdict"]["credible"] is True
    assert data["verdict"]["code"] == "manchester"
    assert data["verdict"]["symbol_clocks"] == pytest.approx(20.0, rel=0.05)


def test_simulate_cross_protocol_bridge_uart_to_spi_and_html_bridge_panel(tmp_path, capsys):
    html_out = tmp_path / "bridge_spi.html"
    json_out = tmp_path / "bridge_spi.json"
    rc = pv.main(
        [
            "simulate",
            "--rule",
            "slot=0 clocks=20 pins=data mode=single code=levels do=0x51",
            "--rule",
            "slot=1 clocks=16 pins=data,clock,frame mode=clocked msb do=0x52",
            "--signal",
            "uart",
            "--payload",
            "BRIDGE-UART-TO-SPI-TRANSLATION-TEST-0123456789!",
            "--unit",
            "20",
            "--baud-clocks",
            "20",
            "--bridge-to",
            "1",
            "--html",
            str(html_out),
            "--json-out",
            str(json_out),
        ]
    )
    assert rc == 0
    stdout = capsys.readouterr().out
    assert "Bridged Output uo[3:0] (slot 1):" in stdout
    assert "Waveform uo[3:0]" in stdout
    assert "uo1=clock" in stdout

    data = json.loads(json_out.read_text(encoding="utf-8"))
    assert data["bridge_to"] == 1
    assert data["analysis"]["summary"]["frame_count"] >= 1
    assert data["bridge_verdict"]["credible"] is True
    assert data["bridge_verdict"]["mode"] == "clocked"
    assert data["bridge_verdict"]["symbol_clocks"] == pytest.approx(16.0, rel=0.05)

    html_txt = html_out.read_text(encoding="utf-8")
    assert 'id="sec-bridge-waveform"' in html_txt
    assert 'id="f-do"' in html_txt
    assert "function mountWaveformPanel" in html_txt
    urls = set(re.findall(r"https?://[^\s'\"<>]+", html_txt))
    assert urls <= {"http://www.w3.org/2000/svg"}

    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', html_txt, re.S)
    assert m is not None
    embedded = json.loads(m.group(1))
    assert embedded["bridge_verdict"]["mode"] == "clocked"
    assert embedded["bridge_waveform"]["original_len"] == data["cycles_simulated"]


def test_simulate_hot_protocol_switch_dual_lane_race():
    rmap = pv.parse_rule_specs(
        [
            "slot=0 clocks=20 pins=data mode=single code=levels do=0x10",
            "slot=1 clocks=20 pins=data,clock,frame mode=clocked msb do=0x21",
        ]
    )
    uart_part = pv.encode_do_uart_waveform(b"PHASE1-UART-OK!", bit_clocks=20, idle_before=40, idle_after=80, bit_index=0)
    spi_part, _ = pv.synthesize_demo_waveform("spi", unit=20, seed=11)
    # Idle high on ui2 (CS#) during UART phase so slot 1 clocked stays quiet until SPI phase begins
    combined_ui = [s | 0b0100 for s in uart_part] + [0b0101] * 200 + spi_part

    sim = pv.simulate_race_capture(rmap, combined_ui, baud_clocks=20, tail_cycles=6000)
    assert sim.uart_result.framing_errors == 0
    assert sim.analysis.damaged == 0
    assert set(sim.analysis.slots.keys()) == {0, 1}
    assert set(sim.analysis.lanes.keys()) == {0, 1}
    assert len(sim.analysis.segments) >= 2
    assert sim.analysis.segments[0].slot == 0 and sim.analysis.segments[0].won_explicit
    assert any(seg.slot == 1 and seg.lane == 1 and seg.won_explicit for seg in sim.analysis.segments)
    assert any(f.obj.slot == 0 and f.obj.lost_lead for f in sim.analysis.records)


def test_vcd_comment_timestamps_ignored_and_aliased_single_signal_inference():
    vcd_with_comment = (
        "$timescale 1ns $end\n"
        "$scope module tb $end\n"
        "$var wire 1 ! clk $end\n"
        '$var wire 4 " bus [3:0] $end\n'
        "$scope module dut $end\n"
        '$var wire 4 " dut_bus [3:0] $end\n'
        "$upscope $end\n"
        "$upscope $end\n"
        "$enddefinitions $end\n"
        "#0\n$dumpvars\n0!\nb0000 \"\n$end\n"
        "$comment #999999 bogus timestamp inside comment $end\n"
        "#10\n1!\nb0101 \"\n"
        "#20\n0!\n"
        "#30\n1!\nb1010 \"\n"
    )
    info = pv.inspect_vcd_header(vcd_with_comment)
    assert info.start_time == 0 and info.end_time == 30 and info.timestamp_count == 4
    # Auto-inferring the single unique non-clock VCD variable despite two aliased names
    assert pv.parse_vcd_waveform(vcd_with_comment, signal=None, clock="clk", mask=0xF) == [0b0101, 0b1010]


def test_repl_simulate_vcd_export_with_uo_and_html_rule_consistency(tmp_path):
    vcd_path = tmp_path / "repl_sim.vcd"
    html_path = tmp_path / "repl_sim.html"
    json_path = tmp_path / "repl_sim.json"
    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    script = "\n".join(
        [
            "rule slot=0 clocks=20 pins=data mode=single code=levels do=0x51",
            "rule slot=1 clocks=20 pins=data mode=single code=levels do=0x52",
            "simulate uart unit=20 baud=20 bridge_to=1 payload=REPL-BRIDGE-OK!",
            "streams",
            f"vcd-export {vcd_path}",
            f"html {html_path}",
            f"json {json_path}",
            "learn uart 16",
            "quit",
        ]
    )
    assert session.run(io.StringIO(script)) == 0
    rep = out_buf.getvalue()
    assert "Simulated" in rep and "bridge_to=slot 1" in rep
    assert "REPL-BRIDGE-OK!" in rep
    assert "Wrote IEEE 1364 VCD waveform" in rep

    # Exported VCD contains uo_out & uo6 and round-trips through auto UART DO decoding
    info = pv.inspect_vcd_header(vcd_path.read_text(encoding="utf-8"))
    sig_names = {s.short_name for s in info.signals}
    assert {"clk", "ui_in", "uo_out", "uo6"} <= sig_names
    re_dec = pv.load_capture(str(vcd_path), fmt="vcd", signal="uo_out[6]", clock="clk", bit_clocks="auto")
    assert b"REPL-BRIDGE-OK!" in b"".join(f.payload for f in re_dec.frames)

    # JSON & HTML include bridge_verdict + bridge_waveform
    exported = json.loads(json_path.read_text(encoding="utf-8"))
    assert exported["bridge_verdict"] is not None
    html_txt = html_path.read_text(encoding="utf-8")
    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', html_txt, re.S)
    assert m is not None
    embedded = json.loads(m.group(1))
    assert embedded["bridge_waveform"] is not None and embedded["bridge_verdict"] is not None

    # Switching to 'learn uart 16' clears stale simulation uo_waveform and bridge_verdict
    assert session.uo_waveform is None and session.bridge_verdict is None
    # HTML rendered with explicit rules + credible verdict still includes learned slot 7
    doc_cons = pv.render_html_report(
        session.analysis,
        waveform=session.waveform,
        verdict=session.verdict,
        rules=session.rules_map,
    )
    m2 = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', doc_cons, re.S)
    assert m2 is not None
    assert any(r["slot"] == 7 and r.get("suggested") for r in json.loads(m2.group(1))["rules"])


def test_simulate_auto_learn_uart_and_spi_install_slot7_and_emit_do_frames(tmp_path, capsys):
    # 1) Direct Python API: empty rule dictionary + RACE_AUTO discovers UART into slot 7 and streams DO frames
    ui_uart, _ = pv._build_sim_stimulus("uart", unit=20, auto_learn=True)
    sim_uart = pv.simulate_race_capture({}, ui_uart, baud_clocks=20, auto_learn=True, auto_do_id=0x77)
    assert sim_uart.uart_result.framing_errors == 0
    assert sim_uart.analysis.damaged == 0
    assert sim_uart.learned_slot7 is not None and sim_uart.learned_slot7.valid
    assert sim_uart.learned_slot7.do_id == 0x77
    assert sim_uart.learned_slot7.mode == "single"
    assert sim_uart.learned_slot7.symbol_clocks == pytest.approx(20.0, rel=0.05)
    assert len(sim_uart.analysis.records) >= 1
    assert all(r.obj.slot == 7 and r.obj.lane == 1 and r.obj.do_id == 0x77 for r in sim_uart.analysis.records)
    assert any(r.obj.won for r in sim_uart.analysis.records)

    # Validation guards for RACE_AUTO + bridge_to and out-of-range auto_do_id
    rmap_one = pv.parse_rule_specs(["slot=1 clocks=20 pins=data mode=single do=0x11"])
    with pytest.raises(ValueError, match="cannot be combined with bridge_to"):
        pv.simulate_race_capture(rmap_one, ui_uart, auto_learn=True, bridge_to=1)
    with pytest.raises(ValueError, match="auto_do_id"):
        pv.simulate_race_capture({}, ui_uart, auto_learn=True, auto_do_id=256)

    # 2) CLI simulate --auto on SPI -> hardware-learned slot 7 words in ASCII, JSON, and offline HTML
    html_out = tmp_path / "auto_spi.html"
    json_out = tmp_path / "auto_spi.json"
    rc = pv.main(
        [
            "simulate",
            "--auto",
            "--auto-do-id",
            "0x7A",
            "--signal",
            "spi",
            "--unit",
            "20",
            "--baud-clocks",
            "20",
            "--html",
            str(html_out),
            "--json-out",
            str(json_out),
        ]
    )
    assert rc == 0
    stdout = capsys.readouterr().out
    assert "RULE DICTIONARY SLOT 7" in stdout and "0x7A" in stdout

    data = json.loads(json_out.read_text(encoding="utf-8"))
    assert data["auto_learn"] is True
    assert data["analysis"]["summary"]["frame_count"] >= 1
    assert data["learned_slot7"]["valid"] is True
    assert data["learned_slot7"]["mode"] == "clocked"
    assert data["learned_slot7"]["do_id"] == 0x7A

    html_txt = html_out.read_text(encoding="utf-8")
    urls = set(re.findall(r"https?://[^\s'\"<>]+", html_txt))
    assert urls <= {"http://www.w3.org/2000/svg"}
    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', html_txt, re.S)
    assert m is not None
    embedded = json.loads(m.group(1))
    slot7_entries = [r for r in embedded["rules"] if r["slot"] == 7]
    assert len(slot7_entries) == 1
    assert slot7_entries[0].get("hw_learned") is True
    assert slot7_entries[0]["do_id"] == 0x7A


def test_analyze_unified_three_channel_vcd_uo6_ui_and_bridged_uo(tmp_path, capsys):
    # Generate a single VCD carrying uo[6] DO frames, ui[3:0] UART input, and uo[3:0] bridged SPI output
    vcd_path = tmp_path / "bridged_run.vcd"
    rc_sim = pv.main(
        [
            "simulate",
            "--rule",
            "slot=0 clocks=20 pins=data mode=single code=levels do=0x51",
            "--rule",
            "slot=1 clocks=16 pins=data,clock,frame mode=clocked msb do=0x52",
            "--signal",
            "uart",
            "--payload",
            "THREE-CHANNEL-VCD-BRIDGE-TEST-0123456789!",
            "--unit",
            "20",
            "--baud-clocks",
            "20",
            "--bridge-to",
            "1",
            "--vcd-out",
            str(vcd_path),
        ]
    )
    assert rc_sim == 0
    capsys.readouterr()

    # Re-analyze all three channels from the single VCD file
    html_out = tmp_path / "unified_3ch.html"
    json_out = tmp_path / "unified_3ch.json"
    rc_an = pv.main(
        [
            "analyze",
            str(vcd_path),
            "--format",
            "vcd",
            "--signal",
            "uo_out[6]",
            "--ui-signal",
            "ui_in[3:0]",
            "--bridge-signal",
            "uo_out[3:0]",
            "--clock",
            "clk",
            "--bit-clocks",
            "auto",
            "--html",
            str(html_out),
            "--json-out",
            str(json_out),
        ]
    )
    assert rc_an == 0
    an_out = capsys.readouterr().out
    assert "PROTOCOL DO-FRAME TIMELINE ANALYZER" in an_out
    assert "Bridged Output uo[3:0]:" in an_out
    assert "Waveform uo[3:0]" in an_out

    an_json = json.loads(json_out.read_text(encoding="utf-8"))
    assert an_json["summary"]["frame_count"] >= 1
    assert an_json["summary"]["uart_bit_clocks"] == 20
    assert an_json["verdict"]["credible"] is True and an_json["verdict"]["mode"] == "single"
    assert an_json["bridge_verdict"]["credible"] is True and an_json["bridge_verdict"]["mode"] == "clocked"

    html_txt = html_out.read_text(encoding="utf-8")
    assert "Bridged uo[3:0]" in html_txt
    assert "curEdgeIdx" in html_txt
    assert 'id="sec-bridge-waveform"' in html_txt
    urls = set(re.findall(r"https?://[^\s'\"<>]+", html_txt))
    assert urls <= {"http://www.w3.org/2000/svg"}

    # Guard: --bridge-signal with stdin without --bridge-wave fails cleanly
    assert pv.main(["analyze", "-", "--format", "bin", "--bridge-signal", "uo_out[3:0]"]) == 1
    assert "--bridge-signal" in capsys.readouterr().err


def test_repl_simulate_auto_and_wave_uo_channel(tmp_path):
    html_auto = tmp_path / "repl_auto.html"
    json_auto = tmp_path / "repl_auto.json"
    out_buf = io.StringIO()
    session = pv.InteractiveSession(out=out_buf)
    script = "\n".join(
        [
            "wave uo",
            "simulate uart unit=20 baud=20 auto",
            f"html {html_auto}",
            f"json {json_auto}",
            "rule slot=0 clocks=20 pins=data mode=single code=levels do=0x51",
            "rule slot=1 clocks=16 pins=data,clock,frame mode=clocked msb do=0x52",
            "simulate uart unit=20 baud=20 bridge_to=1 payload=REPL-UO-WAVE-TEST-0123456789!",
            "wave uo",
            "wave ui 0 4 48",
            "quit",
        ]
    )
    assert session.run(io.StringIO(script)) == 0
    rep = out_buf.getvalue()
    assert "No bridged uo[3:0] waveform loaded" in rep
    assert "auto=slot 7 learned" in rep
    assert "Waveform uo[3:0]" in rep
    assert "uo1 [CLK]" in rep
    assert "Waveform ui[3:0]" in rep

    auto_data = json.loads(json_auto.read_text(encoding="utf-8"))
    assert auto_data["learned_slot7"] is not None and auto_data["learned_slot7"]["valid"] is True
    html_txt = html_auto.read_text(encoding="utf-8")
    m = re.search(r'<script id="report-data" type="application/json">(.*?)</script>', html_txt, re.S)
    assert m is not None
    assert any(r["slot"] == 7 and r.get("hw_learned") for r in json.loads(m.group(1))["rules"])








