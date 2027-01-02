"""The same source files and the same clock in info.yaml, src/config.json, the testbench and the synthesis scripts.

Tiny Tapeout reads info.yaml, LibreLane src/config.json, the simulator tb/Makefile.  A file that one of them does not know is a chip that was never tested, or never built.
"""
import ast
import importlib.util
import json
import math
import os
import re
import struct
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tb"))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
sys.path.insert(0, os.path.join(ROOT, "formal"))
import board  # noqa: E402
import layout_hash  # noqa: E402
import layout_report  # noqa: E402
import mutate_examples  # noqa: E402
import mutation_test  # noqa: E402
import rules  # noqa: E402
import same  # noqa: E402


def read(*path):
    with open(os.path.join(ROOT, *path), encoding="utf8") as f:
        return f.read()


def config():
    # LibreLane takes the last of several equal keys, as Python does; only the comments ("//") are there more than once
    def pairs(items):
        keys = [k for k, _ in items if k != "//"]
        assert len(keys) == len(set(keys)), "a setting is there twice"
        return dict(items)
    return json.loads(read("src", "config.json"), object_pairs_hook=pairs)


def in_info():
    block = re.search(r"^  source_files:\n((?:    .*\n)+)", read("info.yaml").replace("\r\n", "\n"), re.M)[1]
    return re.findall(r'- "?([^"\s]+)', block)


def in_makefile():
    text = read("tb", "Makefile").replace("\r\n", "\n")
    assert len(re.findall(r"^\s*(?:override )?RTL\s*[:+?]*=", text, re.M)) == 1, "the list is changed in a second place"
    block = re.search(r"^RTL := \$\(addprefix \$\(ROOT\)/src/,((?:.*\\\n)*.*)\)$", text, re.M)[1]
    return [f for f in block.split() if f != "\\"]


def in_script(name):
    lines = [line.split("#")[0] for line in read("scripts", name).splitlines()]
    return [f for line in lines if line.startswith("read_verilog") and "-lib" not in line for f in re.findall(r"(?:^|\s)src/(\S+)", line)]


LISTS = {
    "info.yaml": in_info,
    "src/config.json": lambda: [re.fullmatch(r"dir::(.+)", f)[1] for f in config()["VERILOG_FILES"]],
    "tb/Makefile": in_makefile,
    **{f"scripts/{s}": lambda s=s: in_script(s) for s in ("synth_yosys.ys", "synth_modules.ys", "synth_timing.ys")},
}


@pytest.mark.parametrize("name", LISTS)
def test_every_source_file_is_listed_once(name):
    there = sorted(f for f in os.listdir(os.path.join(ROOT, "src")) if f.endswith((".v", ".sv")))
    assert len(there) > 10
    assert sorted(LISTS[name]()) == there


def test_shell_scripts_can_be_run():
    """README.md calls scripts/fetch_cells.sh by its name alone.  That needs the executable bit, which git keeps and a working copy on Windows does not show."""
    def git(*args):
        return subprocess.run(["git", "-c", "safe.directory=*", "ls-files", *args, "--", "*.sh"], cwd=ROOT, capture_output=True, text=True)
    if git().returncode:
        pytest.skip("not a git checkout")
    scripts = git().stdout.splitlines()
    assert "scripts/fetch_cells.sh" in scripts
    assert [line.split()[0] for line in git("-s").stdout.splitlines()] == ["100755"] * len(scripts)
    assert [line.split()[0] for line in git("--eol").stdout.splitlines()] == ["i/lf"] * len(scripts)        # with CR LF Linux does not find the interpreter
    assert all(read(f).startswith("#!/") for f in scripts)


def test_the_top_level_has_one_name():
    top = re.search(r'top_module: *"(\w+)"', read("info.yaml"))[1]
    assert config()["DESIGN_NAME"] == top
    assert re.search(rf"^module {top}\b", read("src", f"{top}.v"), re.M)


def test_the_data_sheet_names_the_pins_of_the_programs():
    # D+ and D- were the wrong way round in the pinout: a board wired by it would have had no USB
    names = dict(re.findall(r'(uio\[\d\]): *"(.*)"', read("info.yaml")))
    for program, pins in {"usb_ls.s": {"DM": "USB D-", "DP": "USB D+"}, "i2c_controller.s": {"SDA": "I2C SDA", "SCL": "I2C SCL"}}.items():
        for name, label in pins.items():
            n = re.search(rf"^\s*\.equ\s+{name}\s+uio(\d)\b", read("examples", program), re.M)[1]
            assert [pin for pin, text in names.items() if label in text] == [f"uio[{n}]"], label


def test_the_layout_is_made_for_the_clock_of_the_chip():
    hz = int(re.search(r"clock_hz: *(\d+)", read("info.yaml"))[1])
    assert hz == 60_000_000                                             # the clock of the demo board, and that of every limit in docs/FIRMWARE.md
    period = 1e9 / hz
    assert period - 0.01 < config()["CLOCK_PERIOD"] <= period           # never slower than promised
    assert config()["CLOCK_PORT"] == "clk"                              # with another pin no path has a clock, and the timing analysis finds nothing wrong


def test_the_area_limit_belongs_to_this_layout():
    # scripts/area_report.py: the block, and the 34 % of its rows that fit at this density.  Whoever changes one of them has to work out the limit again.
    assert re.search(r'tiles: *"(\w+)"', read("info.yaml"))[1] == "8x4"
    assert config()["PL_TARGET_DENSITY_PCT"] == 40


def test_the_prices_in_the_documents_are_those_of_the_area_table():
    # docs/ISA.md had 0.07 mm² for the learner and its neighbours where the modules have 0.061
    rows = re.findall(r"^\| `(\w+)`[^|]*\| (\d)[^|]*\| ([\d,]+) \| (\d+) \| ([\d.]+) \|", read("README.md"), re.M)
    flops = {name: int(n) for name, _, _, n, _ in rows}
    area = {name: float(a) for name, *_, a in rows}
    assert len(rows) == 13 and sum(flops.values()) == 2622              # README.md has both synchronisers in one row
    race = area["rule_dict"] + area["proto_race"] + area["do_stream"]
    learner = area["proto_learner"] + area["crc_hunter"]
    for path, text, value in (
            ("README.md", "A second datapath, ", area["proto_thread"] / 2),
            ("README.md", "while both threads work | ", learner + area["proto_dpll"] / 3),
            ("README.md", "data objects together: ", race),
            ("README.md", "not found good | ", area["thread_bridge"]),
            ("docs/ISA.md", "About 580 flip-flops, ", learner + area["proto_dpll"]),
            ("docs/ISA.md", "182 flip-flops, ", area["thread_bridge"]),
            ("docs/ARCHITECTURE_WHITEPAPER.md", "A second datapath, ", area["proto_thread"] / 2),
            ("docs/ARCHITECTURE_WHITEPAPER.md", "without a host | ", race)):
        said, = re.findall(re.escape(text) + r"([\d.]+) mm²", read(*path.split("/")))
        assert abs(float(said) - value) < 0.001, (path, text, said, round(value, 4))
    # the state counted in docs/ISA.md, without the program stores, and what is not in that list: the host link and the reset synchroniser
    isa = read("docs", "ISA.md")
    bits = [int(n) for n in re.findall(r"^\| [^|]+ \| (\d+) \|$", isa[isa.index("| Item | Bits |"):isa.index("| **Total**")], re.M)]
    total = int(re.search(r"\| \*\*Total\*\* \| \*\*(\d+)\*\*", isa)[1])
    assert len(bits) == 11 and sum(bits) == total
    assert total - bits[0] + flops["proto_host_spi"] + 2 == sum(flops.values())


# From final/metrics.json of the layout that README.md describes: what scripts/layout_report.py reads and is not 0.  A new layout needs new numbers, here and there.
LAYOUT = {
    "timing__setup__ws__corner:nom_slow_1p08V_125C": 0.7443947891014732, "timing__setup__ws__corner:nom_typ_1p20V_25C": 6.716339674520348,
    "timing__setup__ws__corner:nom_fast_1p32V_m40C": 10.150240935056503, "timing__hold__ws__corner:nom_slow_1p08V_125C": 0.538145765403873,
    "timing__hold__ws__corner:nom_typ_1p20V_25C": 0.2302375022468139, "timing__hold__ws__corner:nom_fast_1p32V_m40C": 0.06626294145383044,
    "design__instance__area": 1190930, "design__instance__area__class:fill_cell": 683572, "design__core__area": 1208170, "route__wirelength": 1707961,
    "design__max_fanout_violation__count": 14,
}


def test_the_layout_table_is_that_of_the_layout():
    run = {**dict.fromkeys(layout_report.ZERO, 0), **LAYOUT}
    lines, wrong = layout_report.compare(run, read("README.md"))
    assert not wrong, "\n".join(lines)
    for key, value in run.items():                                      # and it is not blind: each number matters, and each failed check
        assert layout_report.compare({**run, key: value * 1.2 if value else 1}, read("README.md"))[1], key


def test_the_report_for_the_workflow(tmp_path, capsys):
    # the artifact that is submitted has the numbers as metrics.csv, with 1190930 as 1.19093E+6
    run = {**dict.fromkeys(layout_report.ZERO, 0), **LAYOUT}

    def report(*option, **other):
        path = tmp_path / "metrics.csv"
        path.write_text("Metric,Value\n" + "".join(f"{k},{f'{v:E}' if k == 'design__instance__area' else v}\n" for k, v in {**run, **other}.items()) + "a__name,sg13cmos5l\n")
        result = layout_report.main([*option, str(path)])
        return result, capsys.readouterr().out.splitlines()[-1]
    assert report("--annotate") == (0, "::notice title=Layout::all 8 rows of the table in README.md are those of this run")
    result, line = report("--annotate", route__wirelength=1800000)      # another layout: said, but no error
    assert result == 0 and line.startswith("::notice title=Layout::Wires: ") and line.endswith("<-- this run: 1.80 m")
    assert report(route__wirelength=1800000)[0] == "1 differences"
    for key in layout_report.ZERO:                                      # a failed check is one
        result, line = report("--annotate", **{key: 3})
        assert result == 1 and line.startswith(f"::error title=Layout::FAILED: {key} is 3"), key


def gds(time=1, cell_x=5, shape_x=7, inner_x=9, orient=0, label=b"clk", swap=False, units=1e-9, drop=0):
    """A small GDS file: a library cell with one shape, and a top level with two cells, a shape and a label."""
    def record(kind, dtype=0, data=b""):
        return struct.pack(">HBB", 4 + len(data), kind, dtype) + data

    def name(kind, text):
        return record(kind, 6, text + b"\0" * (len(text) % 2))

    def xy(x):
        return record(0x10, 3, struct.pack(">2i", x, 0))
    times = struct.pack(">12h", *[time] * 12)
    shape = lambda x: record(0x08) + record(0x0D, 2, b"\0\x08") + record(0x0E, 2, b"\0\0") + xy(x) + record(0x11)        # noqa: E731
    placed = lambda x: record(0x0A) + name(0x12, b"inv") + record(0x1A, 1, struct.pack(">H", orient)) + xy(x) + record(0x11)      # noqa: E731
    text = record(0x0C) + record(0x0D, 2, b"\0\x08") + record(0x16, 2, b"\0\x19") + xy(0) + name(0x19, label) + record(0x11)
    top = [placed(cell_x), placed(100), shape(shape_x), text]
    cells = [record(5, 2, times) + name(6, b"inv") + shape(inner_x) + record(7), record(5, 2, times) + name(6, layout_hash.TOP.encode()) + b"".join(top[::-1] if swap else top) + record(7)]
    data = record(0, 2, b"\2\x58") + record(1, 2, times) + name(2, b"lib%d" % time) + record(3, 5, struct.pack(">2d", 1e-3, units)) + b"".join(cells[::-1] if swap else cells) + record(4)
    return data[:len(data) - drop]


def spef(date="04:28:30 Friday", cap="0.037"):
    return f'*SPEF "ieee 1481-1999"\n*DATE "{date}"\n*D_NET *46 {cap}\n*RES\n1 *46:1 *46:2 8.4\n*END\n'.encode()


def test_the_fingerprint_of_a_layout(tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(layout_hash, "REFERENCE", str(tmp_path / "layout.sha256"))

    def differ(*option, wires=None, **change):
        (tmp_path / "a.gds").write_bytes(gds(**change))
        (tmp_path / "a.spef").write_bytes(wires or spef())
        result = layout_hash.main([*option, str(tmp_path / "a.gds"), str(tmp_path / "a.spef")])
        lines = capsys.readouterr().out.splitlines()
        parts = [line.split(":")[0] for line in lines if line.endswith("<-- not the one in scripts/layout.sha256") and not line.startswith("::")]
        assert result == (0 if option or not parts else f"{len(parts)} of 4 parts differ")
        return parts, lines[-1]
    assert differ("--write")[0] == []
    assert differ()[0] == []
    assert differ(time=2, swap=True, wires=spef(date="05:00:00 Saturday"))[0] == []                 # another time and another order are the same layout
    for change, parts in (({"cell_x": 6}, ["places"]), ({"orient": 0x8000}, ["places"]), ({"shape_x": 8}, ["wires"]), ({"label": b"clq"}, ["wires"]), ({"inner_x": 8}, ["cells"]),
                          ({"wires": spef(cap="0.038")}, ["rc"]), ({"units": 2e-9}, ["cells", "places", "wires"])):
        assert differ(**change)[0] == parts, change
    assert differ("--annotate")[1].startswith("::notice title=Places and wires::the same layout as in scripts/layout.sha256%0Acells: 1 with sha256 ")
    assert differ("--annotate", cell_x=6)[1].startswith("::notice title=Places and wires::another layout than in scripts/layout.sha256: places%0A")
    for broken in {"drop": 4}, {"drop": 3}, {"drop": 40}:                                           # half a file is an error, not another layout
        with pytest.raises(ValueError):
            differ("--annotate", **broken)
    with pytest.raises(ValueError):
        differ("--annotate", wires=b"*D_NET *46 0.037\n")


def test_the_layout_to_compare_with():
    known = layout_hash.reference()
    assert tuple(known) == layout_hash.PARTS and all(re.fullmatch("[0-9a-f]{64}", sha) for sha in known.values()) and len(set(known.values())) == 4


def test_the_power_in_the_readme_is_that_of_the_table():
    text = read("docs", "VERIFICATION.md").replace("\r\n", "\n")
    rows = re.findall(r"^\| ([^|]+) \| [^|]* \| ([\d.]+) \| ([\d. to]+) \| ([\d.]+) \| ([\d.]+) \| ([\d. to]+) \|$", text[text.index("### Power\n"):text.index("## Changed RTL\n")], re.M)
    total = {}
    for name, flops, logic, clock, stores, both in rows:
        for part, whole in zip(logic.split(" to "), both.split(" to "), strict=True):
            assert abs(float(flops) + float(part) + float(clock) + float(stores) - float(whole)) < 0.021, name      # five numbers, each rounded
            total[name, part] = float(whole)
    idle = total.pop(("Only the clock, no thread runs", "0.00"))
    assert len(rows) == 12 and idle / max(total.values()) > 0.8         # "more than four fifths"
    assert f"| {min(total.values()) + 1e-9:.1f} to {max(total.values()):.1f} mW, {idle:.1f} of them for the clock alone |" in read("README.md")


def test_the_voltage_drop_in_the_readme_is_that_of_the_table():
    text = read("docs", "VERIFICATION.md").replace("\r\n", "\n")
    text = text[text.index("### Voltage drop\n"):text.index("## Changed RTL\n")]
    rows = re.findall(r"^\| ([^|]+) \| (everywhere|at the bottom|at the top) \| ([\d.]+) \| ([\d.]+) \| ([\d.]+) \| ([\d.]+) \|$", text, re.M)
    assert len(rows) == 8
    for name, feed, power, ground, both, sram in rows:
        assert abs(float(power) + float(ground) - float(both)) < 0.001 and float(sram) < float(both), (name, feed)
        assert (float(both) < 0.5) == (feed == "everywhere"), (name, feed)          # what LibreLane assumes hides the stripes
    worst = f"{math.ceil(max(float(row[4]) for row in rows) * 10) / 10} mV of 1.2 V"
    assert f"**On average at most {worst}, " in text and f"| at most {worst} |" in read("README.md")
    peaks = [int(mv) for mv in re.findall(r"^\| [^|]+ \| at (?:the top|the bottom|both ends) \| (\d+) \|$", text, re.M)]
    assert len(peaks) == 7 and f"| {peaks[0]} mV for some 50 ps |" in read("README.md")         # the first is the one without kind assumptions
    assert max(peaks) == peaks[-1] and min(peaks) == peaks[5]                                    # no decap cells; everything in favour of the chip


def test_the_hold_slack_with_the_voltage_drop_in_the_readme_is_that_of_the_table():
    text, readme = read("docs", "VERIFICATION.md").replace("\r\n", "\n"), read("README.md")
    rows = re.findall(r"^\| (Typical|Fast), (\w+) \| (\d+) \| at (?:the top|the bottom|both ends) \| ([\d.]+) \| ([\d.]+) \| ([\d.]+) \|$", text, re.M)
    assert len(rows) >= 7 and {row[1] for row in rows} == {"Ethernet", "relay"}
    _, typical, fast = re.search(r"^\| Hold slack in the same corners.*\| ([\d.]+) ns, ([\d.]+) ns, ([\d.]+) ns \|$", readme, re.M).groups()
    for corner, name, _, before, after, sram in rows:
        assert f"{float(before):.2f}" == {"Typical": typical, "Fast": fast}[corner], name        # the slack of the layout that README.md is about
        assert 0 < float(after) < float(before) and float(after) < float(sram), (corner, name)
    worst = [row for row in rows if row[0] == "Fast"]
    assert f"{max(int(row[2]) for row in worst)} mV there" in readme and f"| {min(float(row[4]) for row in worst):.2f} ns of the {fast} |" in readme


def test_the_workflows_name_the_process_of_the_chip():
    # Without `pdk` the action for the layout stops, but the one for the datasheet goes on with the tiles of another process
    steps = []
    for name in os.listdir(os.path.join(ROOT, ".github", "workflows")):
        for step in re.split(r"^ +- (?=name:|uses:)", read(".github", "workflows", name).replace("\r\n", "\n"), flags=re.M):
            use = re.search(r"^ *uses: TinyTapeout/tt-gds-action(\S*)@", step, re.M)
            if use:
                steps.append((use[1], re.findall(r"^ *pdk: *(\S+)", step, re.M)))
    assert sorted(steps) == [("", ["ihp-sg13cmos5l"]), ("/docs", ["ihp-sg13cmos5l"]), ("/precheck", [])]      # the precheck takes it from the layout


def test_systemverilog_is_read_by_slang():
    assert config()["USE_SLANG"] is True


def test_every_fault_and_every_reason_is_listed_once():
    """In a dict the second of two entries with one title replaces the first without a word: a named fault was lost like that once."""
    for path, name in (("formal/run.py", "FAULTS"), ("formal/run.py", "PROOFS"), ("tb/mutation_test.py", "EQUIVALENT")):
        tree = ast.parse(read(path))
        table, = (node.value for node in tree.body if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == name)
        titles = [ast.dump(key) for key in table.keys if key]
        assert len(titles) > 10 and len(titles) == len(set(titles)), (path, name, [t for t in titles if titles.count(t) > 1])


def test_no_proof_is_only_searched_up_to_a_depth(monkeypatch, tmp_path):
    """Each proof of formal/run.py that has to pass is an induction, for any number of clocks, and then its covers; bounded model checking is for the controls.  Judged by the jobs that SymbiYosys gets, not by what the script calls them."""
    spec = importlib.util.spec_from_file_location("formal_run", os.path.join(ROOT, "formal", "run.py"))
    formal_run = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(formal_run)
    jobs, answer = [], []

    def sby(command, **kw):
        with open(command[2], encoding="utf-8") as f:
            jobs.append(f.read())
        return type("Done", (), {"stdout": answer[0]})
    monkeypatch.setattr(formal_run.subprocess, "run", sby)

    def modes():
        found = [re.findall(r"^mode (\w+)$", job, re.M) for job in jobs]
        engines = [re.search(r"^\[engines\]\n(.*)\n\[script\]$", job, re.M)[1] for job in jobs]
        assert all("\ncheck -assert\n" in job for job in jobs) and all(e.startswith("btor" if m == ["cover"] else "smtbmc") for m, e in zip(found, engines))
        return found
    for name, p in formal_run.PROOFS.items():
        jobs.clear()
        answer[:] = ["DONE (PASS, rc=0)"]
        assert formal_run.prove(name, formal_run.SRC, str(tmp_path / name))[1] == (not p.fails), name      # a control that passes is a failure
        assert modes() == ([["bmc"]] if p.fails else [["prove"], ["cover"]]), name
        for said in ("DONE (UNKNOWN, rc=4)", "DONE (FAIL, rc=2)\nAssert failed in somewhere.else: x.sv:1", "no last line"):
            answer[:] = [said]
            assert not formal_run.prove(name, formal_run.SRC, str(tmp_path / name))[1], (name, said)
    assert sum(not p.fails for p in formal_run.PROOFS.values()) > 40


def test_a_change_is_called_the_same_only_by_an_induction(monkeypatch, tmp_path, capsys):
    """formal/same.py: each comparison that has to pass is asked for an induction, and bounded model checking is for the controls, which have to fail at an output.  An induction that is lost is no pass, and neither is a control that passes."""
    asked, answer = [], {}

    def sby(p, mode, src, work):
        asked.append(mode)
        return answer[mode]
    monkeypatch.setattr(same.run, "sby", sby)
    changes = {file: [(what, text) for _, what, text in mutation_test.mutants(file)] for file in (*same.UNITS, *same.CHIPS)}
    monkeypatch.setattr(mutation_test, "mutants", lambda file: [(None, *c) for c in changes[file]])
    monkeypatch.setattr(sys, "argv", ["same.py", "-j", "1"])
    compared = len(mutation_test.EQUIVALENT) - len(same.ALONE)
    for proof, control in ((("PASS", ""), ("FAIL", "same_seen")), (("UNKNOWN", ""), ("PASS", "")), (("FAIL", "same_seen"), ("FAIL", "another line"))):
        asked.clear()
        answer.update(prove=proof, bmc=control)
        code, said = same.main(), capsys.readouterr().out
        lines = [line for line in said.splitlines() if line.startswith(("ok  ", "FAIL"))]
        good = proof[0] == "PASS"
        assert code == (not good) and len(lines) > compared and {line[:4] for line in lines} == {"ok  " if good else "FAIL"}
        controls = [line for line in lines if "control, has to differ" in line]
        assert len(lines) - len(controls) == compared and len(controls) == asked.count("bmc") and asked.count("prove") == compared * (2 if proof[0] == "UNKNOWN" else 1)      # a second try has a clock more, and is an induction as well


def test_the_programs_have_the_lengths_of_the_table():
    # docs/FIRMWARE.md: "11 + 12" for both threads, "25 (CPHA 0), 21 (CPHA 1)", "63, the same for both"
    rows = dict(re.findall(r"^\| `(\w+\.s)` \| [^|]+ \| ([^|]+) \|", read("docs", "FIRMWARE.md"), re.M))
    assert sorted(rows) == sorted(os.listdir(os.path.join(ROOT, "examples")))

    def lengths(name, **defines):
        return [n for n in (sum(w != board.ILLEGAL for w in words) for words in board.words_of(name, defines)) if n]
    shortest, longest = 64, 0
    for name, said in rows.items():
        there = lengths(name)
        if name == "spi_target.s":
            assert said == f"{there[0]} (CPHA 0), {lengths(name, CPHA=1)[0]} (CPHA 1)"
        elif "the same for both" in said:
            assert there == [int(said.split(",")[0])] * 2, name
        else:
            assert there == [int(n) for n in said.split(" + ")], name
        shortest, longest = min(shortest, *there), max(longest, *there)
    for path in ("README.md", "docs/info.md"):
        assert f"program of {shortest} to {longest} instructions" in read(*path.split("/")), path
    # docs/PROTOCOL_CATALOG.md has them for thread 0 / thread 1, and had 63 for bridge.s when it was 64
    catalog = dict(re.findall(r"^\| `examples/(\w+\.s)` \| [^|]+ \| [^|]+ \| ([^|]+) \|", read("docs", "PROTOCOL_CATALOG.md"), re.M))
    assert sorted(catalog) == sorted(rows)
    for name, said in catalog.items():
        variants = {"spi_target.s": ({"CPHA": 0}, {"CPHA": 1}), "race.s": ({}, {"BRIDGE": 1})}.get(name, ({},))
        there = [tuple(sum(w != board.ILLEGAL for w in words) for words in board.words_of(name, defines)) for defines in variants]
        assert [(int(a), int(b)) for a, b in re.findall(r"(\d+) / (\d+)", said)] == there, name


def test_every_change_without_a_difference_is_compared_or_named():
    """formal/same.py: each change in EQUIVALENT is compared there, or it says why not; and the documents have the numbers."""
    files = [f for f, _ in mutation_test.EQUIVALENT]
    assert same.UNITS.keys() | same.CHIPS.keys() == set(files) and not same.UNITS.keys() & same.CHIPS.keys()
    assert same.ALONE.keys() <= mutation_test.EQUIVALENT.keys() and all(same.ALONE.values())
    compared = len(files) - len(same.ALONE)
    assert f"{compared} of the {len(files)} changes in `EQUIVALENT`" in read("docs/VERIFICATION.md")
    assert f"| `make same` | {compared} changes" in read("docs/VERIFICATION.md") and f"{compared} of {len(files)} are proven to make no difference" in read("docs/SUBMISSION_GUIDE.md")


def test_the_counts_of_the_tests_are_those_of_the_test_programs():
    # Counts only: that so many pass is known by running them.  Whoever adds a scenario, a fault or an exception has to run them, and then these documents change, too.
    def number(path, pattern):
        found = {int(n.replace(",", "")) for n in re.findall(pattern, read(*path.split("/")))}
        assert len(found) == 1, (path, pattern, found)
        return found.pop()
    scenarios = len(board.test_names())
    assert number("README.md", r"in lockstep \| \d+ of (\d+) pass") == scenarios
    assert number("docs/VERIFICATION.md", r"on `proto_core`, (\d+) scenarios") == scenarios

    # The table has the first kinds of changes.  Those that came later are switched off for it, and each is counted below by the number that stands beside the table
    later = ("boundaries", "members", "operands", "wrong_names", "exchanged", "lanes_of", "connections_of", "late")
    makers, operators = {k: getattr(mutation_test, k) for k in later}, mutation_test.OPERATORS
    hexadecimal_or_field = [o for o in operators if "'h(" in o[0] or r"\+:" in o[0]]
    assert len(hexadecimal_or_field) == 2

    def made(*kinds, ops=(), files=mutation_test.TESTS):
        """{file: the changes of the first kinds and of these}"""
        with pytest.MonkeyPatch.context() as m:
            for k in later:
                m.setattr(mutation_test, k, makers[k] if k in kinds else lambda *a: [])
            m.setattr(mutation_test, "OPERATORS", [o for o in operators if o not in hexadecimal_or_field or o in ops])
            return {f: [what for _, what, _ in mutation_test.mutants(f)] for f in files}

    def count(*kinds, **kw):
        return sum(map(len, made(*kinds, **kw).values()))
    table, units = made(), ("thread_bridge.sv", "do_stream.sv", "rule_dict.sv")
    changes, in_units = sum(map(len, table.values())), sum(len(table[f]) for f in units)
    other = number("docs/VERIFICATION.md", r"does not compile is counted by itself \((\d+) more")
    assert number("docs/VERIFICATION.md", r"\| Sum \| ([\d,]+) \|") == number("README.md", r"tests notice \| [\d,]+ of ([\d,]+) \|") == changes - other
    no_difference = sum(any(part in what for what in table[f]) for f, part in mutation_test.EQUIVALENT)
    assert number("docs/VERIFICATION.md", r"The (\d+) without a difference") == number("README.md", r"written reason \| (\d+) of") == no_difference
    assert number("docs/VERIFICATION.md", r"came later: (\d+) changes in all files") == count("boundaries") - changes
    assert number("docs/VERIFICATION.md", r"They are (\d+) more changes in ten files") == count("members", ops=hexadecimal_or_field) - changes
    left_out = number("docs/VERIFICATION.md", r"`rule_dict.sv`, (\d+) changes, not in the table")
    assert left_out == count("operands", files=units) - in_units
    assert number("docs/VERIFICATION.md", r"for the other files, (\d+) changes") == count("operands") - changes - left_out
    assert number("docs/VERIFICATION.md", r"For the same three units these are (\d+) changes") == count("wrong_names", "exchanged", files=units) - in_units
    assert number("docs/VERIFICATION.md", r"for the other files as well, ([\d,]+) changes") == count("wrong_names", "exchanged") - changes - (count("wrong_names", "exchanged", files=units) - in_units)
    assert number("docs/VERIFICATION.md", r"stands in one line, (\d+) changes in eleven files") == count("late") - changes
    assert number("docs/VERIFICATION.md", r"The other (\d+), mostly constants") == len(mutate_examples.EQUIVALENT)

    spec = importlib.util.spec_from_file_location("formal_run", os.path.join(ROOT, "formal", "run.py"))      # tb/ has a run.py, too
    formal_run = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(formal_run)
    assert number("docs/ARCHITECTURE_WHITEPAPER.md", r"(?:There are|#) (\d+)(?:, of which| known mistakes)") == len(formal_run.FAULTS)


def test_the_recipes_of_the_catalog_make_the_rates_that_they_name():
    # `rate` counts symbols: a Manchester bit has two, and so has a period of a clock.  Both recipes had been written down at twice the rate of their rule.
    unit = {"baud": 1, "MHz clocked": 2e6, "Mbit/s Manchester": 2e6}
    recipes = re.findall(r'^# Slot \d: ([\d.]+) (baud|MHz clocked|Mbit/s Manchester).*\npython3 toolchain/rules.py "([^"]+)"', read("docs", "PROTOCOL_CATALOG.md").replace("\r\n", "\n"), re.M)
    assert [kind for _, kind, _ in recipes] == list(unit)
    for said, kind, spec in recipes:
        _, rule = rules.parse(spec)
        assert float(rules.CLK / rule.clocks) == float(said) * unit[kind], spec


def test_what_the_documents_say_about_the_crc_hunter():
    # docs/VERIFICATION.md had "16 polynomials", and README.md a CRC that the chip finds on its way into the race.  The circuit has four, and nothing here asks it.
    polynomials = len(re.search(r"POLYS *= *\{([^}]+)\}", read("src", "crc_hunter.sv"))[1].split(","))
    words = {4: "four"}[polynomials]
    assert f"{4 * polynomials} hypotheses at once: {words} polynomials" in read("docs", "VERIFICATION.md")
    assert f"{words} polynomials, {4 * polynomials} hypotheses" in read("docs", "HOST.md")
    for path in ("README.md", "docs/info.md", "docs/HOST.md", "docs/ISA.md", "docs/FIRMWARE.md", "docs/VERIFICATION.md", "docs/ARCHITECTURE_WHITEPAPER.md"):
        assert not re.search(r"\b16 (?:CRCs|polynomials)\b", read(*path.split("/"))), path
    users = [f for f in os.listdir(os.path.join(ROOT, "examples")) if re.search(r"^[^;\n]*\bs(?:put +hunt|get +\w+ *, *(?:hunt|crcs))\b", read("examples", f), re.M)]
    assert users == [], "a program uses it now: README.md, docs/ISA.md and docs/VERIFICATION.md say that none does"
    assert "none of the programs here does" in read("README.md") and "No program in `examples/` uses it" in read("docs", "ISA.md") and "no program in `examples/` does" in read("docs", "VERIFICATION.md")
