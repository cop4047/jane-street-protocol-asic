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
from emu_model import Learner, Race, Rules  # noqa: E402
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
