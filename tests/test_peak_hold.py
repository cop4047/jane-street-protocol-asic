"""scripts/peak_hold.py: how much slower a cell gets when its supply sinks.  The slack itself comes from OpenSTA with a finished layout, and is not calculated here."""
import os
import re
import subprocess
import sys

import pytest

SCRIPTS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts")
sys.path.insert(0, SCRIPTS)
import peak_hold  # noqa: E402

SDF = """(CELL
  (INSTANCE leaf\\[1\\])
   (IOPATH A X ({0}::0.9) ({1}::0.9))
 (CELL
  (INSTANCE other)
   (IOPATH B X (0.5::0.5) (0.5::0.5))
"""


def curve(v, vt, bend):
    return v / (v - vt) ** bend


@pytest.mark.parametrize("vt, bend", [(.2, 2), (.45, 1.3), (.45, 1), (.7, 1.3)])
def test_the_curve_is_found_again_from_two_points(vt, bend):
    ratio = curve(1.32, vt, bend) / curve(1.65, vt, bend)
    assert peak_hold.threshold(ratio, 1.32, 1.65, bend) == pytest.approx(vt, abs=1e-6)
    for drop in 0, .03, .1:
        assert peak_hold.slower(ratio, 1.32, 1.65, bend, drop) == pytest.approx(curve(1.32 - drop, vt, bend) / curve(1.32, vt, bend), rel=1e-6)


def test_a_smaller_bend_is_the_more_careful_one():
    at = [peak_hold.slower(1.45, 1.32, 1.65, bend, .1) for bend in (1, 1.3, 2, 0)]
    assert at == sorted(at, reverse=True) and at[-1] == pytest.approx(1 + .45 * .1 / .33)


def test_the_commands_for_one_cell(tmp_path):
    for name, text in ("low", SDF.format("0.060", "0.058")), ("high", SDF.format("0.040", "0.040")), ("clocks", "leaf[1] 0.00 100.00 500 700\n"):
        (tmp_path / name).write_text(text)
    out = subprocess.run([sys.executable, os.path.join(SCRIPTS, "peak_hold.py"), "clocks", "low", "high", "1.32", "1.65", "--bend", "0"], cwd=tmp_path, capture_output=True, text=True, check=True).stdout
    derates = dict(re.findall(r"^set_timing_derate -(early|late) -cell_delay ([\d.]+) \[get_cells \{leaf\[1\]\}\]$", out, re.M))
    assert float(derates["early"]) == pytest.approx(.95)                                       # no drop: what the constraints of the layout say
    assert float(derates["late"]) == pytest.approx(1.05 * (1 + .5 * .1 / .33), abs=1e-5)       # the slower edge of the two, 0.060 / 0.040
    assert "# 1 cells" in out


def test_a_cell_without_a_delay_is_an_error(tmp_path):
    for name, text in ("sdf", SDF.format("0.060", "0.058")), ("clocks", "other 0 10 500 700\n"):
        (tmp_path / name).write_text(text)
    assert subprocess.run([sys.executable, os.path.join(SCRIPTS, "peak_hold.py"), "clocks", "sdf", "sdf", "1.32", "1.65"], cwd=tmp_path, capture_output=True).returncode != 0
