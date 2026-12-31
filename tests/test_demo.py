"""scripts/demo_cli.py: it runs, what it says is what it has seen, and it notices when something is wrong."""
import json
import os
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import demo_cli  # noqa: E402
from do_parser import Parser  # noqa: E402


def lines(capsys):
    return [json.loads(line) for line in capsys.readouterr().out.splitlines()]


@pytest.mark.parametrize("seed", range(3))
def test_the_learner(seed, capsys):
    assert demo_cli.main(["learn", "--json", "--seed", str(seed)]) == 0
    got = lines(capsys)
    assert [x["kind"] for x in got] == ["learn"] * 4 + ["result"] and all(x["ok"] for x in got)
    assert all(abs(x["clocks"] / x["true_clocks"] - 1) < .01 for x in got[:4])


def test_the_dictionary(capsys):
    assert demo_cli.main(["rules", "--json"]) == 0
    got = lines(capsys)
    assert [x["slot"] for x in got[:-1]] == list(range(8)) and got[7]["words"] == [0, 0x7700, 0, 0]


def test_the_stream(tmp_path, capsys):
    """And the captured bytes give the same objects to the parser that a host would use."""
    path = tmp_path / "uo6.bin"
    assert demo_cli.main(["stream", "--json", "--capture", str(path)]) == 0
    got = lines(capsys)
    frames = Parser().feed(path.read_bytes())
    assert len(frames) > 50 and {f.slot for f in frames} >= {0, 1, 2, 7}
    shown = [x for x in got if x["kind"] == "object"]
    everything = [f.as_dict() for f in frames]
    assert shown and all({k: v for k, v in x.items() if k != "kind"} in everything for x in shown)
    assert [x["slot"] for x in got if x["kind"] == "device"] == [1, 0, 2, 7]
    told = {x["slot"]: x["bytes"] for x in got if x["kind"] == "false lead"}
    assert told == {s: sum(len(f.payload) for f in frames if f.slot == s) for s in {f.slot for f in frames} - {0, 1, 2, 7}}, "a wrong lead is not told"


def test_a_wrong_verdict_is_an_error(monkeypatch, capsys):
    """The devices are 5 % slower than they say."""
    talk = demo_cli.Talk
    monkeypatch.setattr(demo_cli, "Talk", lambda *a, **kw: talk(*a, **{**kw, "error": -.05}))
    assert demo_cli.main(["learn"]) == 1
    assert "WRONG" in capsys.readouterr().out


def test_a_wrong_rule_is_an_error(monkeypatch, capsys):
    fill = demo_cli.fill
    monkeypatch.setattr(demo_cli, "fill", lambda chip, rules: fill(chip, {**rules, 3: rules[1]}))
    assert demo_cli.main(["rules"]) == 1
    assert capsys.readouterr().out.count("WRONG") == 2          # the slot, and the last line


def test_as_a_program():
    r = subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "demo_cli.py"), "rules"], capture_output=True, text=True, cwd=os.path.dirname(ROOT))
    assert r.returncode == 0 and "golden model, not RTL" in r.stdout, r.stderr
    assert subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "demo_cli.py"), "rules", "--capture", "x"], capture_output=True).returncode == 2
