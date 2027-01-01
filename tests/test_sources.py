"""The same source files and the same clock in info.yaml, src/config.json, the testbench and the synthesis scripts.

Tiny Tapeout reads info.yaml, LibreLane src/config.json, the simulator tb/Makefile.  A file that one of them does not know is a chip that was never tested, or never built.
"""
import json
import os
import re
import subprocess

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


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


def test_systemverilog_is_read_by_slang():
    assert config()["USE_SLANG"] is True
