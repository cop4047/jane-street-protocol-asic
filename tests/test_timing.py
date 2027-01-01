"""tb/timing.py without a layout: what it reads from an SDF file, where the numbers go in the cell models, and which missed setup and hold times it lets pass."""
import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tb"))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import activity  # noqa: E402
import timing  # noqa: E402

SDF = r"""(DELAYFILE
 (SDFVERSION "3.0")
 (DIVIDER .)
 (TIMESCALE 1ns)
 (CELL
  (CELLTYPE "chip")
  (INSTANCE)
  (DELAY
   (ABSOLUTE
    (INTERCONNECT _1_.X u\.ff\[0\].D (0.010:0.020:0.030) (0.011:0.021:0.031))
    (INTERCONNECT a _1_.A (0.001:0.002:0.003))
   )
  )
 )
 (CELL
  (CELLTYPE "xor")
  (INSTANCE _1_)
  (DELAY
   (ABSOLUTE
    (COND (B == 1'b0)
     (IOPATH A X (0.1:0.2:0.3) (0.2:0.3:0.4)))
    (IOPATH B X (0.5:0.6:0.7) (0.6:0.7:0.8))
   )
  )
 )
 (CELL
  (CELLTYPE "ff")
  (INSTANCE u\.ff\[0\])
  (DELAY
   (ABSOLUTE
    (IOPATH CLK Q (0.4:0.4:0.4) (0.3:0.3:0.3))
    (IOPATH RESET_B Q () (0.0:0.1:0.2))
   )
  )
  (TIMINGCHECK
    (REMOVAL (posedge RESET_B) (posedge CLK) (-0.1:-0.2:-0.3))
    (RECOVERY (posedge RESET_B) (posedge CLK) (0.1:0.2:0.3))
    (SETUP (posedge D) (posedge CLK) (0.10:0.11:0.12))
    (HOLD (COND EN (posedge D)) (COND EN (posedge CLK)) (-0.10:-0.11:-0.12))
    (WIDTH (negedge CLK) (0.25:0.26:0.27))
  )
 )
)
"""
FF = """module ff (Q, CLK, D, RESET_B);
  output Q; input CLK, D, RESET_B;
  specify
    (negedge RESET_B => (Q+:1'b0)) = 0;
    (posedge CLK => (Q+:D)) = 0;
    $setuphold (posedge CLK, posedge D, 0, 0, notifier,,, delayed_CLK, delayed_D);
    $recrem (posedge RESET_B, posedge CLK, 0, 0, notifier,,, delayed_RESET_B, delayed_CLK);
    $width (negedge CLK, 0, 0, notifier);
  endspecify
endmodule"""
XOR = """module xo (X, A, B);
  specify
    if ((B == 1'b0)) (A => X) = 0;
    (B => X) = 0;
  endspecify
endmodule"""


def sdf(tmp_path, text=SDF):
    path = tmp_path / "x.sdf"
    path.write_text(text)
    return timing.read_sdf(path)


def test_every_number_has_its_place_in_the_model(tmp_path):
    wires, cells = sdf(tmp_path)
    assert wires == {"u.ff[0].D": (0.020, 0.021), "_1_.A": (0.002, 0.002)}
    assert cells[""] == {}
    for name, model in ("u.ff[0]", FF), ("_1_", XOR):
        text, names = timing.with_parameters(model)
        assert cells[name].keys() == names.keys()
        block = text[text.index("specify"):]
        for p in names.values():
            assert text.count(f"{p} = 0") == 1 and block.count(p) == 1, p
    # the right place, too: the rising edge first, setup before hold, recovery before removal
    text, names = timing.with_parameters(FF)
    put = {p: cells["u.ff[0]"][k] for k, p in names.items()}
    for p in sorted(put, key=len, reverse=True):
        text = text.replace(p, str(put[p]))
    assert "(negedge RESET_B => (Q+:1'b0)) = 0.1;" in text
    assert "(posedge CLK => (Q+:D)) = (0.4, 0.3);" in text
    assert "$setuphold (posedge CLK, posedge D, 0.11, -0.11, notifier" in text
    assert "$recrem (posedge RESET_B, posedge CLK, 0.2, -0.2, notifier" in text
    assert "$width (negedge CLK, 0.26, 0, notifier)" in text


@pytest.mark.parametrize("old, new", [
    ("(WIDTH (negedge CLK)", "(PERIOD (posedge CLK)"),                                             # something that timing.py does not know
    ("(TIMESCALE 1ns)", "(TIMESCALE 1ps)"),
    ("(TIMESCALE 1ns)", "(TIMESCALE 0.1ns)"),
    ("(0.001:0.002:0.003)", "(-0.001:-0.002:-0.003)"),
    ("(IOPATH B X", "(IOPATH CLK Q (0.1:0.1:0.1) (0.1:0.1:0.1))\n(IOPATH CLK Q")])                 # two numbers for the same path
def test_an_sdf_file_that_is_not_understood_is_an_error(tmp_path, old, new):
    assert old in SDF
    with pytest.raises(AssertionError):
        sdf(tmp_path, SDF.replace(old, new))


def test_the_sram_is_checked_bit_by_bit():
    with open(os.path.join(ROOT, "tb", "ihp", f"{timing.SRAM}.v"), encoding="utf-8") as f:
        text = timing.sram_by_bits(f.read())
    _, names = timing.with_parameters(text[text.index("module "):text.index("endmodule") + 9])
    # a setup and a hold time for both edges of 6 + 16 + 3 inputs, and the pulse width of the clock
    assert len(names) == 2 * 2 * 25 + 1
    assert ("HOLD", "negedge", "A_ADDR[5]") in names and ("SETUP", "posedge", "A_DIN[15]") in names and ("SETUP", "posedge", "A_WEN") in names


def line(name, at, check="$setuphold hold"):
    return f"Timing violation: {check} at {at} (module units), interval=0.02 limit=0.05, /x/chip.v:1553, scope=tt_um_cop4047_proto_emu.{name}\n"


def test_which_violations_are_allowed():
    free = {"_1_": "$setuphold", "_3_": "$recrem"}
    reset = "  100.00ns INFO     cocotb.chip     rst_n falls at 100.000 ns\n"
    assert timing.violations("all well\n", free) == ([], 0, 0, 0)
    assert timing.violations(line("_1_", 50), free) == ([], 1, 0, 0)
    assert timing.violations(reset + line("_2_", 117) + line("\\u_core.g_thr[0].u_imem.u_lo", 117.5), free) == ([], 0, 2, 1)
    assert timing.violations(line("_2_", 117) + reset, free) == ([], 0, 1, 0)                      # the times count, not the order of the lines
    # after 1 ms the simulator prints 1.00001e+06, rounded to 10 ns
    late = reset.replace("at 100.000", "at 1000008.000")
    assert timing.violations(late + line("_2_", "1.00001e+06") + line("_1_", "1.00001e+06"), free) == ([], 1, 1, 0)
    for when, n in ("1.00001e+06", 0), ("1.00004e+06", 1), ("1e+06", 1), ("999990", 1):
        assert len(timing.violations(late + line("_2_", when), free)[0]) == n, when
    for at in 99.9, 120.1:
        bad, *rest = timing.violations(reset + line("_2_", at), free)
        assert len(bad) == 1 and "_2_" in bad[0] and rest == [0, 0, 0]
    for name, check in ("_1_", "$recrem recovery"), ("_3_", "$setuphold setup"), ("_3_", "$width"), ("_2_", "$recrem removal"), ("_2_", "$width"):
        bad, *rest = timing.violations(reset + line(name, 200, check) + line("_2_", 110, "$recrem recovery"), free)
        assert len(bad) == 2 and rest == [0, 0, 0], (name, check)                                  # a reset excuses setup and hold times only
    assert timing.violations(line("_3_", 200, "$recrem recovery"), free) == ([], 1, 0, 0)
    with pytest.raises(AssertionError):                                                            # a line that cannot be read must not count as none
        timing.violations(line("_2_", 50).replace(", /x/chip.v:1553, scope", ", /x/ch  3.00ns INFO"), free)


def test_the_edges_of_a_record_are_counted():
    """scripts/activity.py, for the power of the layout: a record of 10 ns that begins at 100 ns."""
    vcd = r"""$timescale
	1ps
$end
$scope module chip $end
$var wire 1 ! clk $end
$var wire 1 { \u.q[3] $end
$var wire 1 { also_q $end
$var wire 4 # port [3:0] $end
$var wire 1 % late7 $end
$var wire 1 & never $end
$var wire 1 ' unsure $end
$upscope $end
$enddefinitions $end
#100000
$dumpvars
0!
1{
b1 #
0%
x&
0'
$end
#102000
1!
1%
x'
#103000
0{
b1010 #
0'
#105000
0!
x'
1'
#109000
1!
bx #
#110000
$dumpoff
x!
x{
"""
    length, nets = activity.read(vcd.splitlines(keepends=True))
    assert length == 10
    assert nets == {"clk": [3, 0.4], "u.q[3]": [1, 0.3], "also_q": [1, 0.3],          # the same wire by two names
                    "port[0]": [1, 0.3], "port[1]": [1, 0.7], "port[2]": [0, 0], "port[3]": [1, 0.7],      # "b1" is 0001; what becomes X has kept its level
                    "never": [0, 0], "unsure": [1, 0.5]}                                 # 0, X, 0, X, 1: one edge
