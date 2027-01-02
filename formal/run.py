#!/usr/bin/env python3
"""Formal proofs with SymbiYosys.  The properties are bound to the files of src/, which stay as they are.

    python3 formal/run.py [name ...] [--src DIR] [--keep DIR]       all proofs, or some; --src takes the RTL from another place
    python3 formal/run.py --faults [name ...] [-k text]              known mistakes, each of which has to break its proof
    python3 formal/run.py --mutate [name ...] [-k text] [-j jobs]   changes the RTL and expects that a proof fails

For every proof: `prove` is k-induction, so it holds for any number of clocks, and `cover` shows that its key situations can be reached.
The tools are those of the OSS CAD Suite, on the PATH or in $OSS_CAD_SUITE.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from collections import Counter
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SRC = os.path.join(ROOT, "src")
SUITE = os.environ.get("OSS_CAD_SUITE", os.path.expanduser("~/osscad/oss-cad-suite"))
TIMEOUT_S = int(os.environ.get("FORMAL_TIMEOUT", "1800"))
ENGINE = ""                                    # --engine: this one for all proofs, instead of their own


class Proof:
    def __init__(self, top, rtl, props, k=2, cover=20, params=None, fails=None, define="", witness="", search=True, engine="smtbmc yices"):
        self.top, self.rtl, self.props, self.k, self.cover = top, rtl, props, k, cover
        self.params, self.define = params or {}, define and f"-D {define}"
        self.witness = witness and f"-D {witness}"          # only for the covers: a given stimulus, where the way is too long to be searched
        self.engine = engine
        self.search = search                   # for --mutate: is a way from the reset to a violation short enough to be found?
        self.fails = fails                     # a control: this assertion has to fail


CORE = ["proto_sync2.sv", "proto_fifo.sv", "proto_thread.sv", "proto_core.sv"]
OUTSIDE = {"proto_imem.sv", "proto_host_spi.sv", "proto_rst_sync.sv"}      # not in the core, or replaced; units that J7 and J8 add to it are taken along
CHIP = "tt_um_cop4047_proto_emu"
BRIDGE = ["bridge_contract.sv", "bridge_reference.sv", "fifo_props.sv"]
ENOUGH = {8: 26, 9: 29, 10: 34, 11: 41, 12: 57, 13: 103}      # bytes of an object, with its CRC: bits of uo6 from one byte to the next.  docs/FIRMWARE.md has this table; 14 bytes have no such number
PROOFS = {
    **{f"fifo_{2 ** a}": Proof("proto_fifo", ["proto_fifo.sv"], ["fifo_props.sv"], cover=2 ** (a + 1) + 6, params={"AW": a}, define="FIFO_ALONE") for a in (1, 2, 3, 4)},
    "timer": Proof("proto_thread", ["proto_thread.sv"], ["timer_props.sv"], cover=16),
    "handshake": Proof("proto_thread", ["proto_thread.sv"], ["handshake_props.sv"], cover=10),
    "alu": Proof("proto_thread", ["proto_thread.sv"], ["alu_props.sv"], cover=10),
    "event": Proof("proto_thread", ["proto_thread.sv"], ["event_props.sv"], cover=12),
    "hunter": Proof("crc_hunter", ["crc_hunter.sv"], ["hunter_props.sv"], cover=40),
    "stream": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv"], cover=122, define="STREAM_ALONE", witness="WITNESS", search=False),
    "stream_any": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv"], cover=32, define="STREAM_ALONE"),      # the same proof; covers with any stimulus
    "receiver": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "receiver_props.sv"], cover=122, define="STREAM_ALONE", witness="WITNESS", search=False),      # the same line, from its other end
    "order": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "order_props.sv"], cover=122, define="STREAM_ALONE", witness="WITNESS", search=False),      # the times of its frames
    "age": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "age_props.sv"], cover=92, define="STREAM_ALONE -D AGE_ALONE", witness="WITNESS", search=False, engine="smtbmc bitwuzla"),      # and how old they can be
    "told": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "told_props.sv"], cover=122, define="STREAM_ALONE -D TOLD_ALONE", witness="WITNESS", search=False),      # its holes, as the host sees them
    "held": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "held_props.sv"], cover=122, define="STREAM_ALONE -D HELD_ALONE", witness="WITNESS", search=False, engine="smtbmc bitwuzla"),      # how long a lane that has lost waits
    "leads": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "leads_props.sv"], cover=150, define="STREAM_ALONE -D LEADS_ALONE", witness="WITNESS", search=False, engine="smtbmc bitwuzla"),      # the frames of two leads never mix
    "resync": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "resync_props.sv"], cover=60, define="STREAM_ALONE", search=False),      # a serial port that is not told when a race ends
    "damage": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "damage_props.sv"], cover=122, define="STREAM_ALONE -D DAMAGE_ALONE", witness="WITNESS -D DAMAGE_SIGNAL", search=False, engine="smtbmc bitwuzla"),      # wrong bits on the way to the host
    # when nothing is lost: bytes so many bits of uo6 apart, in objects of up to so many bytes
    **{f"enough_{most}": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "enough_props.sv"], cover=60, define=f"STREAM_ALONE -D ENOUGH_MOST={most} -D ENOUGH_APART={apart}", witness="ENOUGH_SIGNAL", search=False, engine="smtbmc bitwuzla")
       for most, apart in ENOUGH.items()},
    # and how soon that is so again behind a burst
    **{f"settle_{most}": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "settle_props.sv"], cover=100, define=f"STREAM_ALONE -D SETTLE_MOST={most} -D SETTLE_APART={apart}", witness="SETTLE_SIGNAL", search=False, engine="smtbmc bitwuzla")
       for most, apart in ENOUGH.items()},
    "race": Proof("proto_race", ["proto_race.sv"], ["race_contract.sv", "race_props.sv"], cover=20, define="RACE_ALONE"),
    "bridge": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv"], cover=30, define="BRIDGE_ALONE"),
    "taker": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv", "taker_props.sv"], cover=30, define="BRIDGE_ALONE", engine="smtbmc bitwuzla"),      # the same words, from the far end
    "pace": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv", "pace_props.sv"], cover=40, define="BRIDGE_ALONE -D PACE_MOST=15", engine="smtbmc bitwuzla"),      # how fast thread 1 has to be
    "lag": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv", "lag_props.sv"], cover=40, define="BRIDGE_ALONE -D LAG_SUM=15", engine="smtbmc bitwuzla"),      # how far it may fall behind
    "early": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv", "early_props.sv"], cover=44, define="BRIDGE_ALONE -D EARLY_ROOM=16", engine="smtbmc bitwuzla"),      # what waits for the win
    "again": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv", "again_props.sv"], cover=40, define="BRIDGE_ALONE -D AGAIN_MOST=15", engine="smtbmc bitwuzla"),      # thread 1 has been too slow, and is not any more
    "bridge_counts": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_count_props.sv"], cover=30, define="BRIDGE_ALONE"),      # the same unit, from properties of another branch
    "twin": Proof("twin_props", ["thread_bridge.sv", "proto_race.sv", "do_stream.sv"], ["twin_props.sv"], cover=30, engine="smtbmc bitwuzla"),      # two chips that differ only in what thread 1 does
    "late": Proof("late_props", ["rule_dict.sv", "thread_bridge.sv", "proto_race.sv", "do_stream.sv"], ["late_props.sv"], cover=24, engine="smtbmc bitwuzla"),      # four fields of a rule that come a clock too late: the same chip
    # all three units in proto_core, and what each of them takes for granted is an assertion: race_contract.sv
    "joint": Proof("proto_core", CORE, ["any_program.sv", "core_env.sv", "race_contract.sv", "stream_props.sv", "race_props.sv", "thread_bridge_props.sv", "thread_bridge_count_props.sv", "agree_props.sv"], cover=24, define="IN_CORE -D IN_JOINT",
                   engine="smtbmc bitwuzla"),      # Yices proves it, too, and needs eight times as long
    "agree": Proof("proto_core", CORE, ["any_program.sv", "agree_props.sv"], cover=24, define="IN_AGREE", engine="smtbmc bitwuzla"),      # what would be too much for `joint`, which proves what this one assumes
    "dict": Proof("rule_dict", ["rule_dict.sv"], ["dict_props.sv"], cover=8, engine="smtbmc bitwuzla"),
    "whole": Proof("rule_dict", ["rule_dict.sv"], ["whole_props.sv"], cover=20, engine="smtbmc bitwuzla"),      # nobody sees half a rule
    "reread": Proof("rule_dict", ["rule_dict.sv"], ["whole_props.sv", "reread_props.sv"], cover=20, engine="smtbmc bitwuzla"),      # nor does a program that reads it word by word
    "apart": Proof("rule_dict", ["rule_dict.sv"], ["apart_props.sv"], cover=40, engine="smtbmc bitwuzla"),      # two rules and one frame
    "checked": Proof("rule_dict", ["rule_dict.sv"], ["checked_props.sv"], cover=20, engine="smtbmc bitwuzla"),      # both threads write rules
    "imem": Proof("proto_imem", ["proto_imem.sv"], ["../tb/ihp/RM_IHPSG13_1P_core_behavioral.v", "../tb/ihp/RM_IHPSG13_1P_64x16_c2.v", "imem_props.sv"], cover=8, define="FUNCTIONAL -D SYNTHESIS"),
    "host": Proof("proto_host_spi", ["proto_host_spi.sv"], ["host_props.sv"], cover=60),
    "core": Proof("proto_core", CORE, ["any_program.sv", "core_env.sv", "fifo_props.sv", "handshake_props.sv", "timer_props.sv"], cover=24, define="IN_CORE", search=False),
    "chip": Proof(CHIP, [CHIP + ".v", "proto_rst_sync.sv", "proto_host_spi.sv", *CORE], ["any_program.sv", "core_env.sv", "fifo_props.sv", "host_props.sv", "top_props.sv"], cover=56, define="IN_TOP", search=False),
    "dpll": Proof("proto_dpll", ["proto_dpll.sv"], ["dpll_props.sv"], cover=24),
    "learner": Proof("proto_learner", ["proto_learner.sv", "proto_dpll.sv"], ["learner_props.sv", "dpll_props.sv"], cover=160, define="IN_LEARNER", witness="WITNESS", search=False),
    "verdict": Proof("proto_learner", ["proto_learner.sv", "proto_dpll.sv"], ["learner_props.sv", "dpll_props.sv", "verdict_props.sv"], cover=1000, define="IN_LEARNER -D VERDICT_ALONE", witness="VERDICT_SIGNAL", search=False, engine="smtbmc bitwuzla"),      # and which answer it is
    **{f"bridge_ref{r}": Proof("bridge_reference", ["proto_fifo.sv"], BRIDGE, cover=24, params={"REG": r}) for r in (0, 1, 2)},
    **{f"bridge_lazy{r}": Proof("bridge_reference", ["proto_fifo.sv"], BRIDGE, cover=24, params={"REG": r, "STALL": 3}) for r in (0, 1, 2)},
    # controls: these have to fail, and at this assertion
    "pace_16": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv", "pace_props.sv"], cover=30, define="BRIDGE_ALONE -D PACE_MOST=16 -D PACE_SIGNAL", fails="u_pace.p_room"),      # one byte more is too much
    "lag_16": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv", "lag_props.sv"], cover=26, define="BRIDGE_ALONE -D LAG_SUM=16", fails="u_lag.l_room", engine="smtbmc bitwuzla"),
    "early_17": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv", "early_props.sv"], cover=26, define="BRIDGE_ALONE -D EARLY_ROOM=17 -D EARLY_SIGNAL", fails="u_early.e_room", engine="smtbmc bitwuzla"),
    "again_16": Proof("thread_bridge", ["thread_bridge.sv"], ["thread_bridge_props.sv", "again_props.sv"], cover=30, define="BRIDGE_ALONE -D AGAIN_MOST=16 -D AGAIN_SIGNAL", fails="u_again.n_room"),
    "apart_all": Proof("rule_dict", ["rule_dict.sv"], ["apart_props.sv"], cover=40, define="APART_ALL", fails="u_apart.a_apart", engine="smtbmc bitwuzla"),      # rules that differ in all three, and a frame of two bytes
    "whole_once": Proof("rule_dict", ["rule_dict.sv"], ["whole_props.sv"], cover=12, define="WHOLE_ONCE", fails="u_whole.w_empty", engine="smtbmc bitwuzla"),      # the rule is written once, from word 0 on
    "whole_lost": Proof("rule_dict", ["rule_dict.sv"], ["whole_props.sv"], cover=12, define="WHOLE_LOST", fails="u_whole.w_empty", engine="smtbmc bitwuzla"),      # thread 0 writes into another slot in the same clock
    "checked_blind": Proof("rule_dict", ["rule_dict.sv"], ["checked_props.sv"], cover=12, define="CHECKED_BLIND", fails="u_checked.k_empty", engine="smtbmc bitwuzla"),      # it does not read its words back
    "damage_10": Proof("do_stream", ["do_stream.sv"], ["race_contract.sv", "stream_props.sv", "damage_props.sv"], cover=70, define="STREAM_ALONE -D DAMAGE_ALONE -D WITNESS -D DAMAGE_SIGNAL -D DAMAGE_ONLY -D DAMAGE_BITS=10", fails="u_damage.i_burst", engine="smtbmc bitwuzla"),      # a disturbance of ten bit times
    "twin_full": Proof("twin_props", ["thread_bridge.sv", "proto_race.sv", "do_stream.sv"], ["twin_props.sv"], cover=24, define="TWIN_FULL", fails="t_bridge", engine="smtbmc bitwuzla"),      # a word found no room in one of them
    "late_2": Proof("late_props", ["rule_dict.sv", "thread_bridge.sv", "proto_race.sv", "do_stream.sv"], ["late_props.sv"], cover=12, define="LATE_TWO", fails="l_between", engine="smtbmc bitwuzla"),      # and two clocks too late
    "reread_four": Proof("rule_dict", ["rule_dict.sv"], ["whole_props.sv", "reread_props.sv"], cover=14, define="REREAD_FOUR", fails="u_reread.r_four", engine="smtbmc bitwuzla"),      # four words, and a pause between two of them
    "reread_slow": Proof("rule_dict", ["rule_dict.sv"], ["whole_props.sv", "reread_props.sv"], cover=16, define="REREAD_SLOW", fails="u_reread.r_again", engine="smtbmc bitwuzla"),      # word 0 is the same in both rules
    **{f"bridge_bug{b}": Proof("bridge_reference", ["proto_fifo.sv"], BRIDGE, cover=24, params={"BUG": b, "REG": reg, "STALL": stall}, fails=f"u_contract.{a}")
       for b, reg, stall, a in ((1, 0, 0, "a_host"), (2, 0, 0, "a_push"), (3, 0, 0, "a_held"), (4, 0, 0, "a_progress"), (5, 0, 0, "a_claim"), (6, 0, 0, "a_dst_data"),
                                (7, 1, 0, "a_progress"), (8, 2, 3, "a_progress"), (9, 2, 0, "a_order"))},
}


def sby(p, mode, src, work, props=None):
    """(verdict, detail) of one SymbiYosys run: PASS, FAIL or something else, which is never evidence."""
    rtl = p.rtl + [f for f in sorted(os.listdir(src)) if p.top in ("proto_core", CHIP) and f.endswith(".sv") and f not in OUTSIDE | set(p.rtl)]
    files = [os.path.join(src, f) for f in rtl] + [os.path.join(HERE, f) for f in ["sva.svh", "any_value.sv", *(props or p.props)]]
    depth = p.k if mode == "prove" else p.cover
    params = " ".join(f"-G {k}={v}" for k, v in p.params.items())
    names = " ".join(os.path.basename(f) for f in files if not f.endswith(".svh"))
    define = p.define + " " + (p.witness if mode == "cover" else "")
    engine = ENGINE or p.engine
    # An index beyond the end of a vector reads undefined bits.  AIGER has none, so they are made here, as inputs of any value, which is what smtbmc takes them for.
    free = ["techmap t:$shiftx t:$shift t:$bmux", "setundef -anyseq"] if mode != "cover" and engine.startswith(("abc", "aiger")) else []
    text = "\n".join(["[options]", f"mode {mode}", f"depth {depth}", f"timeout {TIMEOUT_S}", "[engines]", "btor btormc" if mode == "cover" else engine,
                      "[script]", f"read_slang --allow-use-before-declare {define} --top {p.top} {params} {names}", "chtype -map any_value $anyseq", f"prep -flatten -top {p.top}", *free, "check -assert", "[files]", *files, ""])
    os.makedirs(work, exist_ok=True)
    for f in (f for f in files if f.endswith("_c2.v")):            # slang keeps what stands in `celldefine as a box of its own
        with open(f, encoding="utf-8") as s, open(os.path.join(work, os.path.basename(f)), "w", encoding="utf-8") as d:
            d.write(re.sub(r"`(end)?celldefine", "", s.read()))
        text = text.replace(f, os.path.join(work, os.path.basename(f)))
    cfg = os.path.join(work, f"{mode}.sby")
    with open(cfg, "w", encoding="utf-8") as f:
        f.write(text)
    env = dict(os.environ, PATH=os.path.join(SUITE, "bin") + os.pathsep + os.environ["PATH"])
    try:
        r = subprocess.run(["sby", "-f", cfg, "-d", os.path.join(work, mode)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
                           env=env, timeout=TIMEOUT_S + 60)
    except subprocess.TimeoutExpired:
        return "TIMEOUT", ""
    m = re.search(r"DONE \((\w+)", r.stdout)
    failed = re.findall(r"(?:Assert failed in|Unreached cover statement (?:in|at)|unreached cover \w+ (?:in|at)) .*", r.stdout)
    unreached = re.findall(r"[Uu]nreached cover.*", r.stdout)
    errors = re.findall(r".*(?:ERROR|error:).*", r.stdout)
    return m[1] if m else "ERROR", " / ".join(dict.fromkeys(failed + unreached + errors))[:700]


def prove(name, src, base):
    p = PROOFS[name]
    verdict, detail = sby(p, "bmc" if p.fails else "prove", src, os.path.join(base, name))
    if p.fails:
        ok = verdict == "FAIL" and p.fails in detail
        return name, ok, f"control, has to fail at {p.fails}: {verdict} {detail}"
    if verdict != "PASS":
        return name, False, f"prove: {verdict} {detail}"
    verdict, detail = sby(p, "cover", src, os.path.join(base, name))
    return name, verdict == "PASS", "proven, all covers reached" if verdict == "PASS" else f"proven, but cover: {verdict} {detail}"


# ------------------------------------------------------------------ do the proofs notice a change?  The changes are those of tb/mutation_test.py.
JUDGES = {"proto_fifo.sv": ["fifo_8"], "proto_dpll.sv": ["dpll"], "proto_learner.sv": ["learner", "verdict"], "proto_host_spi.sv": ["host"], "proto_thread.sv": ["event", "alu", "timer", "handshake"],
          "do_stream.sv": ["stream"], "proto_race.sv": ["race"], "rule_dict.sv": ["dict"], "crc_hunter.sv": ["hunter"], "proto_imem.sv": ["imem"], "thread_bridge.sv": ["bridge", "bridge_counts"],
          "proto_core.sv": ["core"], CHIP + ".v": ["chip"]}


# Mistakes that reviews put to these proofs; earlier versions let nearly all of them pass.  Each of them has to break the proof that is named.
START = "        end else if (active) begin\n"
FAULTS = {                                     # title: (proof, file, old, new, old, new, ...)
    "a thread starts with a tick": ("timer", "proto_thread.sv", START + "            if (pll_load)", "        end else if (!run) begin\n            tick <= 1'b1;\n" + START + "            if (pll_load)"),
    "a thread starts with errors": ("timer", "proto_thread.sv", START + "            pc ", "        end else if (!run) begin\n            overrun <= 1'b1;\n            rxovf <= 1'b1;\n" + START + "            pc "),
    "a halted thread forgets its errors": ("handshake", "proto_thread.sv", START + "            pc ", "        end else if (halted) begin\n            rxovf <= 1'b0;\n" + START + "            pc "),
    "a waiting thread goes on": ("timer", "proto_thread.sv", "pc      <= npc;", "pc      <= (!is_fifo && !done) ? pc + 1'b1 : npc;"),
    "push of cfg, crc, pins sends 0": ("handshake", "proto_thread.sv", "assign rx_data  = ff_high", "assign rx_data  = (rsel > 4'd4) ? 8'd0 : ff_high"),
    "pull pc does not jump": ("handshake", "proto_thread.sv", "(wr_r == R_PC) && !is_br;", "(wr_r == R_PC) && !is_br && !is_fifo;"),
    "n and d survive a reset": ("core", "proto_core.sv", "if (!go_next) begin", "if (!go_next && rst_n) begin"),
    "wrong byte from the FIFO to the thread": ("core", "proto_core.sv", ".tx_data(tx_d)", ".tx_data(~tx_d)"),
    "wrong byte from the thread to the FIFO": ("core", "proto_core.sv", ".wr_data(rx_d)", ".wr_data(~rx_d)"),
    "the run bits are swapped": ("core", "proto_core.sv", "h_run_we ? h_run : run", "h_run_we ? {h_run[0], h_run[1]} : run"),
    "every level is an edge": ("core", "proto_core.sv", "in_edge = in_lvl ^ s3", "in_edge = ~(in_lvl ^ s3)"),
    "programs are not written": ("core", "proto_core.sv", ".we(h_prog_we && sel && !run[t])", ".we(1'b0)"),
    "programs are read at 0": ("core", "proto_core.sv", "else if (sel && (h_prog_we || h_prog_re)) addr = h_addr;", "else if (sel && h_prog_we) addr = h_addr;"),
    "programs are written at 0": ("core", "proto_core.sv", "else if (sel && (h_prog_we || h_prog_re)) addr = h_addr;", "else if (sel && h_prog_re) addr = h_addr;"),
    "a running thread loses an instruction to the host": ("core", "proto_core.sv", ".we(h_prog_we && sel && !run[t])", ".we(h_prog_we && sel)"),
    "sget swaps n and d": ("core", "proto_core.sv", "S_PLL_N:  sig_q = pll_n;", "S_PLL_N:  sig_q = pll_d;", "S_PLL_D:  sig_q = pll_d;", "S_PLL_D:  sig_q = pll_n;"),
    "a large remainder does not tick": ("dpll", "proto_dpll.sv", "tick <= on && !diff[17];", "tick <= on && !diff[17] && !bug;", ": diff[17] ? sum", ": (diff[17] || bug) ? sum",
                                        "    wire        on   = |d;", "    wire        on   = |d;\n    wire        bug  = !load && !sum[16] && {1'b0, acc} > {1'b0, d} + 17'd1;"),
    "a full FIFO of the other thread": ("core", "proto_core.sv", ".rx_full, .rx_data(rx_d)", ".rx_full(rx_full || run[1-t]), .rx_data(rx_d)"),
    "sput sends the number of the register": ("handshake", "proto_thread.sv", "assign sig_d  = rb;", "assign sig_d  = instr[15:0];"),
    "a wait that is over does not go on": ("timer", "proto_thread.sv", "if (!fin || stop) npc = pc;", "if (!fin || stop || wkind != 3'd0) npc = pc;"),
    "the sum of the units wraps": ("learner", "proto_learner.sv", "&& !clocks[16] && !units[8])", "&& !clocks[16])"),
    "clock and data are exchanged in EVAL": ("learner", "proto_learner.sv", "low = m[{prim, pj}], during = m[{pj, prim}]", "low = m[{pj, prim}], during = m[{prim, pj}]"),
    "a run may have no clocks": ("learner", "proto_learner.sv", "rc <= pe ? 16'd1", "rc <= pe ? 16'd0"),
    "n and d are swapped at the end": ("learner", "proto_learner.sv", "{unit_n, unit_d} <= {fn, fd}", "{unit_n, unit_d} <= {fd[7:0], 8'd0, fn}"),
    "the learner does not stop in AVG": ("learner", "proto_learner.sv", "if (stop && state != EVAL) begin", "if (stop && state != EVAL && state != AVG) begin"),
    "a stop in front of the first edge is judged": ("learner", "proto_learner.sv", "if (state == MEAS && synced)\n", "if (state == MEAS)\n"),
    "a stop in the clock of the sixteenth edge is lost": ("learner", "proto_learner.sv", "((state == FIND) && (busy != 4'd0) && !stop)", "((state == FIND) && (busy != 4'd0))"),
    "a waiting djnz counts": ("handshake", "proto_thread.sv", "wr_en = fin && (is_alu", "wr_en = (fin || (ev_djnz && active && !done)) && (is_alu"),
    "a waiting event drives its pins": ("handshake", "proto_thread.sv", "        if (ev_go) begin\n            case (ev_bop)", "        if (active && is_ev) begin\n            case (ev_bop)"),
    "a waiting instruction sets its flags": ("handshake", "proto_thread.sv", "assign flag_set = ctl_go ?", "assign flag_set = (active && is_ctl) ?"),
    "a halt does not wait": ("timer", "proto_thread.sv", "halted  <= stop && done;", "halted  <= stop;"),
    "halt is ignored": ("timer", "proto_thread.sv", "halted  <= stop && done;", "halted  <= is_ill;"),
    "pull uo with an empty FIFO": ("handshake", "proto_thread.sv", "(is_fifo && !ff_push && ff_ready));", "(is_fifo && !ff_push && (ff_ready || rsel == R_UO)));"),
    "a loss is reported for the other thread": ("core", "proto_core.sv", ".rxovf(rxovf[t])", ".rxovf(rxovf[1-t])"),
    "a halt is reported for the other thread": ("core", "proto_core.sv", ".halted(halted[t])", ".halted(halted[1-t])"),
    "the ports are exchanged": ("core", "proto_core.sv", ".d({uio_in, ui_in})", ".d({ui_in, uio_in})"),
    "the host sees the pc of thread 0": ("core", "proto_core.sv", "t_pc[h_thr]", "t_pc[0]"),
    "a thread misses edges while the other runs": ("core", "proto_core.sv", ".in_edge(edg), .out_q", ".in_edge(run[1-t] ? 16'd0 : edg), .out_q"),
    "thread 1 wins a pin": ("core", "proto_core.sv", "(t_out_we[0] & t_out_d[0]) | (~t_out_we[0] & t_out_d[1])", "(t_out_we[1] & t_out_d[1]) | (~t_out_we[1] & t_out_d[0])"),
    "the host pops another byte than it has read": ("host", "proto_host_spi.sv", "armed <= (cmd == C_POP) && rx_avail[h_thr];", "armed <= (cmd == C_POP);"),
    "the host reads the bytes of the other thread": ("core", "proto_core.sv", ".rd_data(t_rx_d[t]),", ".rd_data(t_rx_d[1-t]),"),
    "every instruction is word 0": ("core", "proto_core.sv", ".addr, .wdata(h_prog_d)", ".addr('0), .wdata(h_prog_d)"),
    "sget reads 0": ("core", "proto_core.sv", ".sig_d(t_sig_d[t]), .sig_q, .pll_tick", ".sig_d(t_sig_d[t]), .sig_q(16'd0), .pll_tick"),
    "edges of ui are seen on uio": ("core", "proto_core.sv", ".in_edge(edg), .out_q, .oe_q,", ".in_edge({edg[7:0], edg[15:8]}), .out_q, .oe_q,"),
    "a halted thread never starts again": ("timer", "proto_thread.sv", "            halted  <= 1'b0;", "            halted  <= halted;"),
    "sput writes a register as well": ("handshake", "proto_thread.sv", "(is_sig && !instr[27])", "is_sig"),
    "jtick never jumps": ("timer", "proto_thread.sv", "(ev_jtk && wkind == W_EDGE_OR_TICK && !w_edge)", "1'b0"),
    "every run is one symbol": ("learner", "proto_learner.sv", "u <= (arm || state != MEAS || pe) ? 4'd0 : ticks;", "u <= 4'd0;"),
    "the measured symbol is thrown away": ("learner", "proto_learner.sv", "{unit_n, unit_d} <= {fn, fd};", "{unit_n, unit_d} <= {8'd1, 16'hFFFF};"),
    "the learner is always done": ("learner", "proto_learner.sv", "assign result = {done, state != IDLE,", "assign result = {1'b1, 1'b0,"),
    "every reset is an edge on all pins": ("core", "proto_core.sv", "if (!rst_n) s3 <= '0;", "if (!rst_n) s3 <= 16'hFFFF;"),
    "setf clears and clrf sets": ("core", "proto_core.sv", ".flag_set(t_set[t]), .flag_clr(t_clr[t]),", ".flag_set(t_clr[t]), .flag_clr(t_set[t]),"),
    "the threads exchange their pins": ("core", "proto_core.sv", ".out_we(t_out_we[t]), .out_d(t_out_d[t]), .oe_we(t_oe_we[t]), .oe_d(t_oe_d[t]),",
                                        ".out_we(t_out_we[1-t]), .out_d(t_out_d[1-t]), .oe_we(t_oe_we[1-t]), .oe_d(t_oe_d[1-t]),"),
    "every write of a register drives uo": ("handshake", "proto_thread.sv", "end else if (wr_en && wr_r == R_UO) begin", "end else if (wr_en && wr_r != R_UIO) begin"),
    "sput and sget never go on": ("handshake", "proto_thread.sv", "if (!fin || stop) npc = pc;", "if (!fin || stop || is_sig) npc = pc;"),
    "the host never pops from thread 1": ("host", "proto_host_spi.sv", "armed <= (cmd == C_POP) && rx_avail[h_thr];", "armed <= (cmd == C_POP) && rx_avail[h_thr] && !h_thr;"),
    "the bytes of the host are inverted": ("host", "proto_host_spi.sv", "assign h_push_d  = sh[7:0];", "assign h_push_d  = ~sh[7:0];"),
    "djnz counts y only": ("handshake", "proto_thread.sv", "is_br && (br_cond == BR_DJNZ);", "is_br && (br_cond == BR_DJNZ) && (instr[23:20] == R_Y);"),
    "djnz pc counts": ("handshake", "proto_thread.sv", "(wr_r == R_PC) && !is_br;", "(wr_r == R_PC);"),
    "a run is counted in two classes": ("learner", "proto_learner.sv", "if (odd)          hm <=", "if (odd || gap)   hm <="),
    "sget of the learner reads the hunter": ("core", "proto_core.sv", "S_LEARN:  sig_q = learn_q;", "S_LEARN:  sig_q = hunt_q;"),
    "sget of unit_n reads the roles": ("core", "proto_core.sv", "S_UNIT_N: sig_q = {8'd0, unit_n};", "S_UNIT_N: sig_q = {8'd0, roles};"),
    "an unknown signal register is not 0": ("core", "proto_core.sv", "default:  sig_q = t_sig_r[t][4] ? rule_q[t] : '0;", "default:  sig_q = t_sig_r[t][4] ? rule_q[t] : '1;"),
    "the learner is told by the wrong thread": ("core", "proto_core.sv", "learn_d  = t_sig_d[!learn_we[0]];", "learn_d  = t_sig_d[learn_we[0]];"),
    "arm and stop of the learner are exchanged": ("core", "proto_core.sv", ".arm(ln_arm || (|learn_we && learn_d[0])), .stop(!ln_arm && |learn_we && learn_d[1])", ".arm(ln_arm || (|learn_we && learn_d[1])), .stop(!ln_arm && |learn_we && learn_d[0])"),
    "thread 1 cannot start the learner": ("core", "proto_core.sv", "wire [1:0]  learn_we = {t_sig_we[1] && ", "wire [1:0]  learn_we = {1'b0 && "),
    "the learner looks at ui7..4": ("core", "proto_core.sv", ".lvl(in_lvl[3:0])", ".lvl(in_lvl[7:4])"),
    "the hunter takes the bits of the other thread": ("core", "proto_core.sv", "t_bit_we[hunt_t])", "t_bit_we[!hunt_t])"),
    "the hunter is never told to stop": ("core", "proto_core.sv", ".stop(|hunt_we && hunt_d[1])", ".stop(1'b0)"),
    "the hunter names the shortest crc": ("core", "proto_core.sv", "for (int i = 1; i < 16; i++)", "for (int i = 15; i > 0; i--)"),
    "the hunter is always sure": ("core", "proto_core.sv", "wire only = (crcs != '0) && ((crcs & (crcs - 16'd1)) == '0);", "wire only = (crcs != '0);"),
    "the hunter runs after a reset": ("core", "proto_core.sv", "if (!rst_n)        {hunt_on, hunt_t} <= '0;", "if (!rst_n)        {hunt_on, hunt_t} <= '1;"),
    "add subtracts": ("alu", "proto_thread.sv", "wire        sub  = !(is_alu && instr[27:25] == 3'd1);", "wire        sub  = 1'b1;"),
    "and is or": ("alu", "proto_thread.sv", "3'd3:       alu = ra & rb;", "3'd3:       alu = ra | rb;"),
    "shl shifts to the right": ("alu", "proto_thread.sv", "3'd6:       alu = mirror(shr);", "3'd6:       alu = shr;"),
    "a shift by 8 or more is one by 8 less": ("alu", "proto_thread.sv", "mirror(ra)) >> rb[3:0];", "mirror(ra)) >> rb[2:0];"),
    "bltu is taken if equal": ("handshake", "proto_thread.sv", "4'd3:    br_take = lt;", "4'd3:    br_take = lt || same;"),
    "bbs looks at the next bit": ("handshake", "proto_thread.sv", "4'd5:    br_take = ra[instr[11:8]];", "4'd5:    br_take = ra[instr[11:8] ^ 4'd1];"),
    "bph asks the output": ("handshake", "proto_thread.sv", "4'd7:    br_take = in_lvl[rsel];", "4'd7:    br_take = out_q[rsel];"),
    "bfs asks flag 0": ("handshake", "proto_thread.sv", "4'd12:   br_take = flags[rsel[1:0]];", "4'd12:   br_take = flags[0];"),
    "bcrcz looks at 16 bits": ("handshake", "proto_thread.sv", "4'd0:    br_take = (crc == '0);", "4'd0:    br_take = (crc[15:0] == '0);"),
    "with a line code every event runs for ever": ("timer", "proto_thread.sv", "assign hold   = is_ev && (phase ? lc_usb && ev_in && !is_out : is_out && (man_tx || sixth));", "assign hold   = is_ev && cfg[12];"),
    "sget and djnz do not reach uo": ("handshake", "proto_thread.sv", "end else if (wr_en && wr_r == R_UO) begin", "end else if (wr_en && (is_alu || is_fifo) && wr_r == R_UO) begin"),
    "clrerr leaves stuff": ("handshake", "proto_thread.sv", "stufferr <= (stufferr && !(ctl_go && instr[4]))", "stufferr <= stufferr"),
    "push and pull feed the hunter": ("handshake", "proto_thread.sv", "assign bit_we = shift_rx;", "assign bit_we = shift_rx || ff_go;"),
    "a zero is dropped on the way to the FIFO": ("core", "proto_core.sv", "        proto_thread #(.AW(AW)) u_thread (", "        logic thr_rx_push;\n        assign rx_push = thr_rx_push && (rx_d != 8'h00);\n        proto_thread #(.AW(AW)) u_thread (", ".rx_data(rx_d), .rx_push,", ".rx_data(rx_d), .rx_push(thr_rx_push),"),
    "the learner has no reset": ("core", "proto_core.sv", "proto_learner u_learner (.clk, .rst_n,", "proto_learner u_learner (.clk, .rst_n(1'b1),"),
    "the byte for the host is gone at the falling edge": ("host", "proto_host_spi.sv", "end else if (rise) begin\n            tx ", "end else if (sck_edge && !cs_n) begin\n            tx "),
    "only the first bit of an answer is sent": ("host", "proto_host_spi.sv", "tx    <= {tx[6:0], 1'b0};", "tx    <= '0;"),
    "miso does not tell of a waiting byte": ("host", "proto_host_spi.sv", "tx    <= {|rx_avail, 7'd0};", "tx    <= '0;"),
    "pop of nothing gives FF": ("host", "proto_host_spi.sv", "rx_avail[h_thr] ? h_pop_d : 8'd0;", "rx_avail[h_thr] ? h_pop_d : 8'hFF;"),
    "the level to the host is 0": ("host", "proto_host_spi.sv", "answer = 8'(h_rx_level);", "answer = 8'd0;"),
    "the learner counts whole units from an edge": ("learner", "proto_learner.sv", ".load(pe), .half(1'b1)", ".load(pe), .half(1'b0)"),
    "the threads exchange their programs": ("core", "proto_core.sv", ".wdata(h_prog_d), .rdata(t_instr[t])", ".wdata(h_prog_d), .rdata(t_instr[1-t])"),
    # behind a stall, behind a burst, and two rules for one frame
    "a full bridge takes nothing until it is empty": ("again", "thread_bridge.sv", "    wire         room  = !level[4];", "    logic        jam;\n    always_ff @(posedge clk or negedge rst_n)\n        if (!rst_n) jam <= 1'b0;\n        else jam <= level[4] || (jam && level != 5'd0);\n    wire         room  = !level[4] && !jam;"),
    "the bridge never forgets that an object was cut": ("again", "thread_bridge.sv", "cut <= (cut || miss) && !(good || bad || trip || drop);", "cut <= (cut || miss) && !(bad || trip || drop);"),
    "a ring that has refused a byte refuses the next object": ("settle_8", "do_stream.sv", "cut[l]    <= miss || (cut[l] && !(good[l] || bad[l]));", "cut[l]    <= miss || (cut[l] && !bad[l]);"),
    "nothing is pushed out of a full ring": ("settle_8", "do_stream.sv", "!keeps && (held >= 5'd14);", "!keeps && (held == 5'd14);"),
    "the CRC-16 begins with half of its ones": ("apart", "rule_dict.sv", "{16'hFFFF, 16'h7FFF, 16'h00FF, 16'h001F}", "{16'h00FF, 16'h7FFF, 16'h00FF, 16'h001F}"),
    "both lanes read the CRC of slot 0": ("apart", "rule_dict.sv", "        wire        has  = r[60];", "        wire        has  = mem[60];"),
    # J7: the data objects
    "a lost byte is not told": ("stream", "do_stream.sv", "lost[l]   <= shed || miss || (lost[l] && !begins);", "lost[l]   <= shed || (lost[l] && !begins);"),
    "a byte that is pushed out is not told": ("stream", "do_stream.sv", "lost[l]   <= shed || miss || (lost[l] && !begins);", "lost[l]   <= miss || (lost[l] && !begins);"),
    "a loss during the flags is forgotten": ("stream", "do_stream.sv", "lost[l]   <= shed || miss || (lost[l] && !begins);", "lost[l]   <= !begins && (shed || miss || lost[l]);"),
    "a loss behind the flags is not told": ("stream", "do_stream.sv", "lost[l]   <= shed || miss || (lost[l] && !begins);", "lost[l]   <= shed || (miss && !fixed) || (lost[l] && !begins);"),
    "good bytes that arrive during a frame wait for ever": ("stream", "do_stream.sv", "want[l]   <= win[l] || works[l] || (want[l] && !begins);", "want[l]   <= win[l] || (works[l] && !fixed) || (want[l] && !begins);"),
    "a full ring is written over": ("stream", "do_stream.sv", "(keeps && held[4])", "(keeps && held[4] && !held[0])", "wire        miss = add && (cut[l] || ", "wire        miss = add && (cut[l] && "),
    "the frame on the line loses a byte": ("stream", "do_stream.sv", "wire        shed = add && !miss && !keeps &&", "wire        shed = add && !miss && !fix &&"),
    "a bad word of the leader is sent": ("stream", "do_stream.sv", "wp <= (good[l] || bad[l] || trip[l]) ? cp_n", "wp <= (good[l] || trip[l]) ? cp_n"),
    "bytes that nobody has called good are sent": ("stream", "do_stream.sv", "left  <= ready[src];", "left  <= ready[src] + level[src];"),
    "the crc is sent as data": ("stream", "do_stream.sv", "wire [4:0]  keep = wp - {3'd0, strip[l]};", "wire [4:0]  keep = wp;"),
    "the rest of a cut object is kept": ("stream", "do_stream.sv", "cut[l]    <= miss || (cut[l] && !(good[l] || bad[l]));", "cut[l]    <= miss;"),
    "the crc of a frame begins at SLOT": ("stream", "do_stream.sv", "if (idx >= 4'd2) crc <=", "if (idx >= 4'd3) crc <="),
    "the crc of a frame has another polynomial": ("stream", "do_stream.sv", "8'h07 : 8'h00", "8'h31 : 8'h00"),
    "the stop bit is half as long": ("stream", "do_stream.sv", "div <= step ? baud : div - 8'd1;", "div <= step ? (bits == 4'd1 ? baud >> 1 : baud) : div - 8'd1;"),
    "the last frame is not marked": ("stream", "do_stream.sv", "src, drain[src], first[src]};", "src, 1'b0, first[src]};"),
    "the new leader is served first": ("stream", "do_stream.sv", "assign pick = drain[!leader] ? !leader : leader;", "assign pick = (drain[!leader] && !lead[leader]) ? !leader : leader;"),
    "the time is that of the last object": ("stream", "do_stream.sv", "(works[l] && (!want[l] || begins))", "works[l]"),
    "a microsecond has 61 clocks": ("stream", "do_stream.sv", "pre == 6'd59", "pre == 6'd60"),
    "the frame shows the time of the other lane": ("stream", "do_stream.sv", "stamp <= ts[src];", "stamp <= ts[!src];"),
    # the race
    "two lanes lead": ("race", "proto_race.sv", "assign trip[l]   = lead[l] && ((bad[l] && score[l] < AHEAD) || expire || win[O]);", "assign trip[l]   = lead[l] && ((bad[l] && score[l] < AHEAD) || expire);"),
    "a silent lane wins": ("race", "proto_race.sv", "wire win1 = !solo && !lead[1] && !bad[1] && !stale[1] &&", "wire win1 = !solo && !lead[1] && !bad[1] &&"),
    "a lane that waits for its last frame goes on": ("race", "proto_race.sv", "assign kill[l]   = !off && (out[l] || trip[l] || drain[l] || (install && l == 1));", "assign kill[l]   = !off && (out[l] || trip[l] || (install && l == 1));"),
    "a crc of 16 bits is one byte": ("race", "proto_race.sv", "crc_id[l] == 2'd3 ? {!cut[l], cut[l]} : 2'd0;", "crc_id[l] == 2'd3 ? 2'd1 : 2'd0;"),
    "an empty slot is tried": ("race", "proto_race.sv", "valid[{n2, 1'(l)}] ? n2 :", "valid[{n2, 1'(l)}] ? n1 :"),
    "three bad words are enough": ("race", "proto_race.sv", "(bad[l] && (&miss[l]))", "(bad[l] && miss[l][1])"),
    "the learner is asked after one lane": ("race", "proto_race.sv", "(&(done | (out & wrap) | none))", "(|(done | (out & wrap) | none))"),
    "what a slot was in the middle of counts as a try": ("race", "proto_race.sv", "else if (drained[l] || (out[l] && !begun[l])) begin", "else if (!begun[l]) begin"),
    "a verdict replaces a leader": ("race", "proto_race.sv", "ln_done && ln_ok && !locked && !(|win)", "ln_done && ln_ok", "(learning && !locked && !(|win) && !install", "(learning && !install"),      # without `!locked` alone nothing changes: race_props.sv, a_learns_alone
    "a verdict that is not credible is taken": ("race", "proto_race.sv", "ln_done && ln_ok && !locked", "ln_done && !locked"),
    "bytes that are thrown away are a sign of life": ("race", "proto_race.sv", "(push[l] && !full);", "push[l];"),
    # the dictionary
    # J7, second review: what has to happen, not only what must not
    "a byte is pushed out at 16": ("stream", "do_stream.sv", "(held >= 5'd14)", "(held >= 5'd16)"),
    "a busy new leader is served first": ("stream", "do_stream.sv", "assign pick = drain[!leader] ? !leader : leader;", "assign pick = (drain[!leader] && !(lead[leader] && want[leader])) ? !leader : leader;"),
    "no frame if all its bytes are lost": ("stream", "do_stream.sv", "(lead[pick] && want[pick]));", "(lead[pick] && want[pick] && (ready[pick] != '0)));"),
    "every frame is the last one": ("stream", "do_stream.sv", "assign drained = {done && flags[1] && src, done && flags[1] && !src};",
                                    "assign drained = (on && !off) ? {done && (flags[1] || lead[1]) && src, done && (flags[1] || lead[0]) && !src} : 2'b00;"),
    "after a reset a thread sees another slot": ("race", "proto_race.sv", "                slot[l] <= '0;", "                slot[l] <= '1;"),
    "no verdict is ever taken": ("race", "proto_race.sv", "ln_done && ln_ok && !locked && !(|win)", "ln_done && ln_ok && locked && !(|win)"),
    "the learner is asked only once": ("race", "proto_race.sv", "(&(done | (out & wrap) | none));", "(&(done | (out & wrap) | none)) && !flip;"),
    "the end of a lap is forgotten": ("race", "proto_race.sv", "? 2'b00 : done | (out & wrap);", "? 2'b00 : 2'b00;"),
    "no lap begins behind a leader": ("race", "proto_race.sv", "else if (drained[l] || (out[l] && !begun[l])) begin", "else if (1'b0) begin"),
    "any instruction ends a stuffed bit": ("event", "proto_thread.sv", "(phase && (man_go || usb_go))) phase <= 1'b0;", "(phase && (man_go || usb_go || (!is_ev && !man_rx)))) phase <= 1'b0;"),
    "jtick fails behind five ones": ("event", "proto_thread.sv", "(ev_jtk && wkind == W_EDGE_OR_TICK && !w_edge);", "(ev_jtk && wkind == W_EDGE_OR_TICK && !w_edge && !(lc_usb && !phase && is_out && ones == 3'd5));"),
    "uo6 stays high": ("core", "proto_core.sv", ".baud_d(do_d[!baud_we[0]]), .tx(do_tx));", ".baud_d(do_d[!baud_we[0]]), .tx()); assign do_tx = 1'b1;"),
    "the race cannot ask the learner": ("core", "proto_core.sv", ".ln_ok, .ln_arm, .install, .flip);", ".ln_ok, .ln_arm(), .install, .flip); assign ln_arm = 1'b0;"),
    "sget race reads 0": ("core", "proto_core.sv", ".d(sig_d), .q(race_q),", ".d(sig_d), .q(),", "    do_stream u_stream (", "    assign race_q = '0;\n    do_stream u_stream ("),
    "sget of a rule reads 0": ("core", "proto_core.sv", ".wd(sig_d), .q(rule_q),", ".wd(sig_d), .q(),", "    do_stream u_stream (", "    assign rule_q = '0;\n    do_stream u_stream ("),
    "the other thread starts again": ("core", "proto_core.sv", ".drain, .kill, .valid,", ".drain, .kill({kill[0], kill[1]}), .valid,"),
    "the speed changes under the stream": ("joint", "proto_core.sv", "t_sig_r[t] == S_BAUD && !race_on;", "t_sig_r[t] == S_BAUD;"),
    "a held thread reports": ("joint", "proto_core.sv", "wire           go      = run[t] && !drain[t];", "wire           go      = run[t];"),
    "a verdict changes the slot that is being sent": ("joint", "proto_race.sv", "!(|win) && !drain[1];", "!(|win);"),
    # J7, third review, of the repairs
    "lane 0 never gets its last frame out": ("stream", "do_stream.sv", "assign drained = {done && flags[1] && src, done && flags[1] && !src};", "assign drained = {done && flags[1] && src, 1'b0};"),
    "a frame is fixed too early": ("stream", "do_stream.sv", "assign fixed = busy && (idx >= 4'd4);", "assign fixed = busy && (idx >= 4'd4 || want[src]);"),
    "bytes are taken between two bytes": ("stream", "do_stream.sv", "assign pop  = load && (idx == 4'd8) && (left != '0);", "assign pop  = busy && (idx == 4'd8) && (left != '0) && (load || (ready[src] > left));"),
    "a loss during SLOT is forgotten": ("stream", "do_stream.sv", "assign fix   = load && (idx == 4'd3);", "assign fix   = (load && (idx == 4'd3)) || (!load && busy && (idx == 4'd4) && !want[src]);"),
    "a second verdict is not taken": ("race", "proto_race.sv", "&& !locked && !(|win) && !drain[1];", "&& !locked && !(|win) && !drain[1] && !flip;"),
    "a lap begins at an empty slot": ("race", "proto_race.sv", "first[l] <= nxt[l];", "first[l] <= valid[{2'(nxt[l] - 2'd1), 1'(l)}] ? nxt[l] : nxt[l] - 2'd1;"),
    "the last leader is forgotten": ("race", "proto_race.sv", "if (|win) leader <= win[1];", "if (|win) leader <= win[1]; else if (|trip) leader <= !leader;"),
    "the last clock of a race takes a slot": ("race", "proto_race.sv", "                end else if (!off) begin\n                    if (install && l == 1)", "                end else if (off && we[l] && d[l][5]) begin\n                    slot[l] <= d[l][10:8];\n                end else if (!off) begin\n                    if (install && l == 1)"),
    "slots 3 and 7 are one": ("dict", "rule_dict.sv", "wire [63:0] r    = mem[{slot[l], 6'd0} +: 64];", "wire [63:0] r    = mem[{slot[l] & {!(&slot[l][1:0]), 2'b11}, 6'd0} +: 64];"),
    "thread 1 writes first": ("dict", "rule_dict.sv", "wire  [15:0] w_d  = we[0] ? wd[0] : wd[1];", "wire  [15:0] w_d  = we[1] ? wd[1] : wd[0];"),
    "the verdict takes the DO_ID away": ("dict", "rule_dict.sv", "mem[464 +: 8]  <= unit_n;", "mem[464 +: 16] <= {8'd0, unit_n};"),
    "words of 16 bits have none": ("dict", "rule_dict.sv", "{11'd0, len == 4'd0, len}", "{12'd0, len}"),
    "a clocked verdict is inverted": ("dict", "rule_dict.sv", "{flip && !clocked, 1'b0, clocked, 13'd0}", "{flip, 1'b0, clocked, 13'd0}"),
    # and their wires
    "a thread that starts again reads where it was": ("core", "proto_core.sv", "addr = kill[t] ? '0 : npc;", "addr = npc;"),
    "a thread that starts again keeps its registers": ("core", "proto_core.sv", "wire           go_next = run_next[t] && !kill[t];", "wire           go_next = run_next[t];"),
    "a held thread runs": ("core", "proto_core.sv", "wire           go      = run[t] && !drain[t];", "wire           go      = run[t];"),
    "both threads see the pins of lane 0": ("core", "proto_core.sv", "wire [1:0] role = rule[t][32 + 2*p +: 2];", "wire [1:0] role = rule[0][32 + 2*p +: 2];"),
    "the second data pin is lost": ("core", "proto_core.sv", "edg[3:0] = {|(in_edge[3:0] & more_data),", "edg[3:0] = {1'b0,"),
    "uo6 belongs to the data objects all the time": ("core", "proto_core.sv", "race_on ? do_tx : out_q[6]", "do_tx"),
    "the dictionary is open during a race": ("core", "proto_core.sv", "t_sig_r[t][4:2] == 3'b100 && !race_on;", "t_sig_r[t][4:2] == 3'b100;"),
    "the speed changes in the middle of a frame": ("core", "proto_core.sv", "t_sig_r[t] == S_BAUD && !race_on;", "t_sig_r[t] == S_BAUD;"),
    "a clocked verdict without a frame signal is taken": ("core", "proto_core.sv", "(learn_q[1:0] != 2'd1 || &roles[1:0] || &roles[3:2] || &roles[5:4] || &roles[7:6]);", "1'b1;"),
    "the bytes of the lanes are exchanged": ("core", "proto_core.sv", "assign do_d[t]    = t_sig_d[t][7:0];", "assign do_d[t]    = t_sig_d[1-t][7:0];"),
    # J8: the bridge
    "half an object crosses": ("bridge", "thread_bridge.sv", "(fresh > {3'd0, crc_len})", "(fresh != '0)"),
    "the CRC crosses as data": ("bridge", "thread_bridge.sv", "whole ? wp - {3'd0, crc_len} : cp", "whole ? wp : cp"),
    "good words cross before the rules lead": ("bridge", "thread_bridge.sv", "if ((lead || win) && !drop) vp <= cp_n;", "if (!drop) vp <= cp_n;"),
    "the words before the win never cross": ("bridge", "thread_bridge.sv", "if ((lead || win) && !drop) vp <= cp_n;", "if ((lead || win) && whole && !drop) vp <= vp + (cp_n - cp);"),
    "words of rules that lose cross": ("bridge", "thread_bridge.sv", "wire         drop  = off || clear || (bad && !lead);", "wire         drop  = off || clear;"),
    "a bad object of the leader crosses": ("bridge", "thread_bridge.sv", "(good || bad || trip) ? cp_n : wp_n;", "(good || trip) ? cp_n : wp_n;"),
    "a lost word is not told": ("bridge", "thread_bridge.sv", "hole <= miss || only", "hole <= only"),
    "a bad object is not told": ("bridge", "thread_bridge.sv", "(on && (bad || trip || drop))", "(on && (trip || drop))"),
    "the hole is told once too often": ("bridge", "thread_bridge.sv", "(hole && !take);", "hole;"),
    "a full bridge is written over": ("bridge", "thread_bridge.sv", "wire         room  = !level[4];", "wire         room  = 1'b1;"),
    "a word is taken in the clock in which one leaves": ("bridge", "thread_bridge.sv", "wire         room  = !level[4];", "wire         room  = !level[4] || taken;"),
    "the rest of a broken object crosses": ("bridge", "thread_bridge.sv", "wire         take  = add && room && !cut;", "wire         take  = add && room;"),
    "after an overload the bridge stays closed": ("bridge", "thread_bridge.sv", "&& !(good || bad || trip || drop);", "&& !(good || bad || trip);"),
    "an object has no end": ("bridge", "thread_bridge.sv", "            if (whole) last[end_n[3:0]] <= 1'b1;\n", ""),
    "the program's end mark is lost": ("bridge", "thread_bridge.sv", "last[wp[3:0]]    <= !on && wd[8];", "last[wp[3:0]]    <= 1'b0;"),
    "the bridge keeps its words through a stop": ("bridge", "thread_bridge.sv", "end else if (clr) begin\n            {wp, cp, vp, rp, cut, hole} <= '0;", "end else if (clr) begin\n            {wp, cp, vp, cut, hole} <= {{3{rp}}, 2'b00};\n            if (vp != rp) vp <= vp;"),
    "a look at the bridge takes a word that is not there": ("bridge", "thread_bridge.sv", "wire         taken = re && valid;", "wire         taken = re && (level != '0);"),
    "an object that was nothing but a CRC is not told": ("bridge", "thread_bridge.sv", "hole <= miss || only ||", "hole <= miss ||"),
    "words that were thrown away are seen": ("bridge", "thread_bridge.sv", "if ((lead || win) && !drop) vp <= cp_n;", "if (lead || win) vp <= cp_n;"),
    "an object of one byte has no end": ("bridge", "thread_bridge.sv", "if (whole) last[end_n[3:0]] <= 1'b1;", "if (whole && fresh != 5'd1) last[end_n[3:0]] <= 1'b1;"),
    "a word is taken twice": ("bridge", "thread_bridge.sv", "rp   <= rp + 5'(taken);", "rp   <= rp + 5'(taken && !(take && on));"),
    # its wires
    "thread 0 takes the words": ("core", "proto_core.sv", ".re(t_sig_re[1] && t_sig_r[1] == S_BRIDGE)", ".re(t_sig_re[0] && t_sig_r[0] == S_BRIDGE)"),
    "every sget takes a word": ("core", "proto_core.sv", ".re(t_sig_re[1] && t_sig_r[1] == S_BRIDGE)", ".re(t_sig_re[1])"),
    "the bridge takes the reports of lane 1": ("core", "proto_core.sv", ".push(do_we[0]), .good(good[0]), .bad(bad[0])", ".push(do_we[0]), .good(good[1]), .bad(bad[1])"),
    "the bridge is filled in every race": ("core", "proto_core.sv", ".on(race_on && solo), .off(race_off), .push(do_we[0])", ".on(race_on), .off(race_off), .push(do_we[0])"),
    "the bridge survives a stop of thread 0": ("core", "proto_core.sv", ".clr(run != 2'b11)", ".clr(!run[1])"),
    "thread 1 sees the level": ("core", "proto_core.sv", "(t == 1) ? bridge_q : {11'd0, bridge_n}", "{11'd0, bridge_n}"),
    "the clock is read as 0": ("core", "proto_core.sv", "S_NOW:    sig_q = now;", "S_NOW:    sig_q = '0;"),
    "the sender sees the pins of the roles": ("core", "proto_core.sv", "if (race_on && !(solo && t == 1)) begin", "if (race_on) begin"),
    "the sender drives plain pins": ("core", "proto_core.sv", "(race_on && solo) ? by_role : out_q[3:0]", "out_q[3:0]"),
    "a differential pair has the same level twice": ("core", "proto_core.sv", " ^ (g_thr[1].more_data[p] && mode[1] == 2'd2)", ""),
    "the clock of the sender is not inverted": ("core", "proto_core.sv", "g_thr[1].is_clock[p] ? out_q[1] ^ rule[1][62]", "g_thr[1].is_clock[p] ? out_q[1]"),
    "sget is seen while the thread waits": ("handshake", "proto_thread.sv", "assign sig_re = done && is_sig && !instr[27];", "assign sig_re = is_sig && !instr[27];"),
    "one thread that stops does not empty the bridge": ("core", "proto_core.sv", ".clr(run != 2'b11)", ".clr(run == 2'b00)"),
    "sput bridge works during a race": ("core", "proto_core.sv", "t_sig_r[0] == S_BRIDGE && !race_on)", "t_sig_r[0] == S_BRIDGE)"),
    "sput bridge takes a word": ("core", "proto_core.sv", ".re(t_sig_re[1] && ", ".re((t_sig_re[1] || t_sig_we[1]) && "),
    "the bridge hears the bad reports of both lanes": ("core", "proto_core.sv", ".bad(bad[0]), .crc_len", ".bad(|bad), .crc_len"),
    "the sender uses the inversion of the receiver": ("core", "proto_core.sv", "out_q[0] ^ rule[1][63]", "out_q[0] ^ rule[0][63]"),
    # the race with a bridge
    "thread 1 starts again in a race with a bridge": ("race", "proto_race.sv", "assign out[l]    = on && !sends &&", "assign out[l]    = on &&"),
    "a sender wins": ("race", "proto_race.sv", "wire win1 = !solo && !lead[1]", "wire win1 = !lead[1]", "assign good[l]  = we[l] && (|d[l][1:0]) && !d[l][2] && !sends;", "assign good[l]  = we[l] && (|d[l][1:0]) && !d[l][2];"),
    "the learner is asked in a race with a bridge": ("race", "proto_race.sv", "auto <= start && !alone &&", "auto <= start &&"),
    "a sender keeps its slot": ("race", "proto_race.sv", "else if (sends && we[l] && d[l][5]) slot[l] <= d[l][10:8];", ""),
    "a sender begins with the next slot": ("race", "proto_race.sv", "if (start && !(alone && l == 1)) slot[l]", "if (start) slot[l]"),
    "the bridge bit counts without a begin": ("race", "proto_race.sv", "(we[0] && d[0][3] && d[0][7]) || (we[1] && d[1][3] && d[1][7])", "(we[0] && d[0][7]) || (we[1] && d[1][7])"),
    "the bridge is told of a shorter CRC if a byte is lost": ("race", "proto_race.sv", "crc_id[l] == 2'd3 ? 2'd2 : 2'd0;", "crc_id[l] == 2'd3 ? {!cut[l], cut[l]} : 2'd0;"),
    "the race makes two reports for the bridge": ("joint", "proto_race.sv", "assign good[l]  = we[l] && (|d[l][1:0]) && !d[l][2] && !sends;", "assign good[l]  = we[l] && (|d[l][1:0]) && !sends;"),
    "a crc of 16 bits is one byte for the bridge": ("race", "proto_race.sv", "crc_id[l] == 2'd3 ? 2'd2 : 2'd0;", "crc_id[l] == 2'd3 ? 2'd1 : 2'd0;"),
    # what a sender reads
    "a sender shifts the words of the other bit order": ("dict", "rule_dict.sv", "4'd12:   q[l] = msb ? {12'd0, 4'd0 - len} : '0;", "4'd12:   q[l] = msb ? '0 : {12'd0, 4'd0 - len};"),
    "a CRC is always sent inverted": ("dict", "rule_dict.sv", "code, 1'b0, has && r[56], 2'b00, has,", "code, 1'b0, has, 2'b00, has,"),
    "a CRC-15 has 16 bits": ("dict", "rule_dict.sv", "p == 2'd2 ? 16'd15 : 16'd16", "16'd16"),
    "a sender is not told of its clock": ("dict", "rule_dict.sv", "has, r[41:40] == 2'd1, msb, 4'd0}", "has, 1'b0, msb, 4'd0}"),
    "a sender shifts every word by 8": ("dict", "rule_dict.sv", "4'd12:   q[l] = msb ? {12'd0, 4'd0 - len} : '0;", "4'd12:   q[l] = msb ? 16'd8 : '0;"),
    # and of the data objects
    "a frame has an eleventh bit": ("stream", "do_stream.sv", "bits <= 4'd9;", "bits <= 4'd10;"),
    "uo6 stays low if the race ends inside a byte": ("stream", "do_stream.sv", "            busy <= 1'b0;\n            sh   <= '1;", "            busy <= 1'b0;"),
    # the bridge once more, for the second proof, and what main found on its own
    "a word that has no room is not told": ("bridge_counts", "thread_bridge.sv", "hole <= miss || only ||", "hole <= only ||"),
    "a bad object is not told, by the counts": ("bridge_counts", "thread_bridge.sv", "(on && (bad || trip || drop))", "(on && (trip || drop))"),
    "an object that was nothing but a CRC is not told, by the counts": ("bridge_counts", "thread_bridge.sv", "hole <= miss || only ||", "hole <= miss ||"),
    "the rest of an object without room crosses": ("bridge_counts", "thread_bridge.sv", "wire         take  = add && room && !cut;", "wire         take  = add && room;"),
    "the bridge stays closed behind a race": ("bridge_counts", "thread_bridge.sv", "!(good || bad || trip || drop);", "!(good || bad || trip);"),
    "words that were dropped are seen": ("bridge_counts", "thread_bridge.sv", "if ((lead || win) && !drop) vp <= cp_n;", "if (lead || win) vp <= cp_n;"),
    "good objects do not wait for the lead": ("bridge_counts", "thread_bridge.sv", "if ((lead || win) && !drop) vp <= cp_n;", "if (!drop) vp <= cp_n;"),
    "the CRC crosses": ("bridge_counts", "thread_bridge.sv", "cp_n  = whole ? wp - {3'd0, crc_len} : cp;", "cp_n  = whole ? wp : cp;"),
    "the last byte is not marked": ("bridge_counts", "thread_bridge.sv", "if (whole) last[end_n[3:0]] <= 1'b1;", "if (whole && fresh != 5'd1) last[end_n[3:0]] <= 1'b1;"),
    "a word is taken twice, by the counts": ("bridge_counts", "thread_bridge.sv", "rp   <= rp + 5'(taken);", "rp   <= rp + 5'(taken && !(take && on));"),
    "a full bridge takes a word if one leaves": ("bridge_counts", "thread_bridge.sv", "room  = !level[4];", "room  = !level[4] || taken;"),
    "a bad report spares what has not won": ("bridge_counts", "thread_bridge.sv", "off || clear || (bad && !lead);", "off || clear;"),
    "thread 0 reads a word instead of the level": ("core", "proto_core.sv", "(t == 1) ? bridge_q : {11'd0, bridge_n}", "bridge_q"),
    "a pair is driven with two equal levels": ("core", "proto_core.sv", "(g_thr[1].more_data[p] && mode[1] == 2'd2)", "1'b0"),
    "a wait at the bridge takes words": ("handshake", "proto_thread.sv", "assign sig_re = done && is_sig && !instr[27];", "assign sig_re = is_sig && !instr[27];", "assign sig_we = done && is_sig && instr[27];", "assign sig_we = is_sig && instr[27];"),
    "the sender reports": ("race", "proto_race.sv", "assign bad[l]   = we[l] && d[l][2] && !sends;", "assign bad[l]   = we[l] && d[l][2];"),
    "the sender cannot choose its slot": ("race", "proto_race.sv", "else if (sends && we[l] && d[l][5]) slot[l] <= d[l][10:8];", "else if (1'b0) slot[l] <= d[l][10:8];"),
    "the first lap begins with an empty slot": ("race", "proto_race.sv", "first[l] <= on ? 2'd3 : nxt[l];", "first[l] <= on ? 2'd3 : 2'd0;"),
    # who led last; how long a byte waits; the two ways of a byte
    "with two lanes that have lost, the older one is forgotten": ("race", "proto_race.sv", "if (|win) leader <= win[1];", "if (|win) leader <= win[1]; else if (&drain) leader <= 1'b0;"),
    "the last frame of a lane that has lost comes after those of the new leader": ("stream", "do_stream.sv", "assign pick = drain[!leader] ? !leader : leader;", "assign pick = (drain[!leader] && !want[leader]) ? !leader : leader;"),
    "a sender's CRC of 5 bits is one of another polynomial": ("dict", "rule_dict.sv", "16'h4CD1, 16'h00E0, 16'h0014};      // as in", "16'h4CD1, 16'h00E0, 16'h0012};      // as in"),
    "what a CRC-8 leaves is that of an uninverted one": ("dict", "rule_dict.sv", "16'h300B, 16'h00CF, 16'h0006}", "16'h300B, 16'h0000, 16'h0006}"),
    "the bridge gets one byte less than the data objects": ("joint", "proto_core.sv", ".push(do_we[0]), .good(good[0])", ".push(do_we[0] && !win[0]), .good(good[0])"),
    # what an event does
    "slot A does not pull down what slot B drives high": ("event", "proto_thread.sv", "out_d  = (out_d & ~dr_lo) | dr_hi", "out_d  = out_d | dr_hi"),
    "slot A cannot release a pin of slot B": ("event", "proto_thread.sv", "oe_d   = (oe_d & ~rel[15:8])", "oe_d   = oe_d"),
    "both pins of a pair have the same level": ("event", "proto_thread.sv", "dr_hi[ev_apin ^ 4'd1] = !tx_line;", "dr_hi[ev_apin ^ 4'd1] = tx_line;", "dr_lo[ev_apin ^ 4'd1] = tx_line;", "dr_lo[ev_apin ^ 4'd1] = !tx_line;"),
    "the CRC goes on while it is sent": ("event", "proto_thread.sv", "wire crc_fb   = !cfg_txcrc && (", "wire crc_fb   = ("),
    "a stuffed bit is no edge": ("event", "proto_thread.sv", "(!tx_bit || (lc_usb && phase))", "(!tx_bit)"),
    "the halves of a Manchester bit are exchanged": ("event", "proto_thread.sv", "tx_bit ^ (man_tx && !phase);", "tx_bit ^ (man_tx && phase);"),
    # the hunter, the store, the top level
    "a crc that was sent inverted is given up": ("hunter", "crc_hunter.sv", "16'h300B", "16'h300A"),
    "a write goes to the next word": ("imem", "proto_imem.sv", ".A_ADDR(addr), .A_DIN(wdata[31:16])", ".A_ADDR(addr ^ 6'(we)), .A_DIN(wdata[31:16])"),
    "a write shows at the output": ("imem", "proto_imem.sv", ".A_REN(!we), .A_ADDR(addr), .A_DIN(wdata[15:0])", ".A_REN(1'b1), .A_ADDR(addr), .A_DIN(wdata[15:0])"),
    "the halves of a word are exchanged": ("imem", "proto_imem.sv", ".A_DOUT(rdata[15:0])", ".A_DOUT(rdata[31:16])", ".A_DLY(1'b1), .A_DOUT(rdata[31:16]));\nendmodule", ".A_DLY(1'b1), .A_DOUT(rdata[15:0]));\nendmodule"),
    "a macro runs with the short delay": ("imem", "proto_imem.sv", ".A_DIN(wdata[31:16]), .A_DLY(1'b1)", ".A_DIN(wdata[31:16]), .A_DLY(1'b0)"),
    # the promises about sizes, and the dictionary during a race
    "an object of 16 bytes has no room in the bridge": ("bridge", "thread_bridge.sv", "wire         room  = !level[4];", "wire         room  = (level < 5'd15);"),
    "a ring that does not lead keeps 13 bytes": ("stream", "do_stream.sv", "!keeps && (held >= 5'd14);", "!keeps && (held >= 5'd13);"),
    "a program changes a rule during a race": ("agree", "proto_core.sv", "t_sig_r[t][4:2] == 3'b100 && !race_on;", "t_sig_r[t][4:2] == 3'b100;"),
    "uo6 and the bridge get different bytes": ("agree", "thread_bridge.sv", "if (take) mem[wp[3:0]] <= {hole, wd[7:0]};", "if (take) mem[wp[3:0]] <= {hole, wd[7:1], wd[0] ^ on};"),
    "words wait although their rules lead": ("agree", "thread_bridge.sv", "if ((lead || win) && !drop) vp <= cp_n;", "if (win && !drop) vp <= cp_n;"),
    "a verdict of the learner spoils slot 6": ("agree", "rule_dict.sv", "mem[480 +: 16] <= {4'd8, line};", "{mem[480 +: 16], mem[432 +: 16]} <= {2{4'd8, line}};"),
    "a learned slot has no ticks": ("agree", "rule_dict.sv", "mem[464 +: 8]  <= unit_n;", "mem[464 +: 8]  <= (unit_n == 8'd16) ? 8'd0 : unit_n;"),
    "a clocked verdict whose pin 3 is no frame signal is taken": ("agree", "proto_core.sv", "(learn_q[1:0] != 2'd1 || ", "(learn_q[1:0] != 2'd1 || (&roles[7:6] || roles[7:6] == 2'd2) || "),
    # what a receiver on the line gets
    "the stop bit is missing": ("receiver", "do_stream.sv", "bits <= 4'd9;", "bits <= 4'd8;"),
    "the flags come before the slot": ("receiver", "do_stream.sv", "4'd3:    data = {5'd0, slot[src]};", "4'd3:    data = {mode[src], flags};", "4'd4:    data = {mode[src], flags};", "4'd4:    data = {5'd0, slot[src]};"),
    "a frame says one byte more than it has": ("receiver", "do_stream.sv", "4'd7:    data = {3'd0, left};", "4'd7:    data = {3'd0, left + 5'd1};"),
    "the crc of a frame leaves out the last byte of its payload": ("receiver", "do_stream.sv", "if (idx >= 4'd2) crc <=", "if (idx >= 4'd2 && !(idx == 4'd8 && left == 5'd1)) crc <="),
    "the highest bit of a byte goes first": ("receiver", "do_stream.sv", "sh   <= {data, 1'b0};", "sh   <= {data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7], 1'b0};"),
    # the order of the times, what thread 1 collects, and what a CRC is worth
    "the last frame tells the time of an object": ("order", "do_stream.sv", "if (win[l] || trip[l] || (works[l]", "if (win[l] || (works[l]"),
    "a slot that has won tells the time of its first object": ("order", "do_stream.sv", "if (win[l] || trip[l] || (works[l]", "if ((win[l] && !want[l]) || trip[l] || (works[l]"),
    "a new leader goes in front of one that has lost": ("order", "do_stream.sv", "assign pick = drain[!leader] ? !leader : leader;", "assign pick = (lead[leader] && want[leader]) ? leader : drain[!leader] ? !leader : leader;"),
    "the byte in front of the CRC is not the end": ("taker", "thread_bridge.sv", "if (whole) last[end_n[3:0]] <= 1'b1;", "if (whole) last[wp[3:0] - 4'd1] <= 1'b1;"),
    "an old end mark stays in the bridge": ("taker", "thread_bridge.sv", "if (take)  last[wp[3:0]]    <= !on && wd[8];", "if (take && !on) last[wp[3:0]] <= wd[8];"),
    "thread 1 gets the CRC": ("taker", "thread_bridge.sv", "if ((lead || win) && !drop) vp <= cp_n;", "if ((lead || win) && !drop) vp <= (on && good && whole) ? wp : cp_n;"),
    "a CRC of 16 bits forgets its first wrong bit": ("dict", "rule_dict.sv", "{16'h8408, 16'h4CD1, 16'h00E0, 16'h0014};      // as in", "{16'h0408, 16'h4CD1, 16'h00E0, 16'h0014};      // as in"),
    # when nothing is lost, and what gets past a CRC
    "beside a frame there is room for 15": ("enough_8", "do_stream.sv", "(keeps && held[4])", "(keeps && held >= 5'd15)"),
    "a leader that waits for the line keeps 13 bytes": ("enough_12", "do_stream.sv", "!keeps && (held >= 5'd14);", "!keeps && (held >= (lead[l] ? 5'd13 : 5'd14));"),
    "no word leaves the bridge in the clock in which one comes": ("pace", "thread_bridge.sv", "wire         taken = re && valid;", "wire         taken = re && valid && !take;"),
    "a bridge that is being read has room for 14": ("pace", "thread_bridge.sv", "wire         room  = !level[4];", "wire         room  = (level < (valid ? 5'd14 : 5'd16));"),
    "two endings get past a CRC-15": ("dict", "rule_dict.sv", "16'h4CD1, 16'h00E0, 16'h0014};      // as in", "16'h0CD1, 16'h00E0, 16'h0014};      // as in"),
    "sck and mosi are exchanged": ("chip", CHIP + ".v", ".sck(in_lvl[5])", ".sck(in_lvl[6])", ".mosi(in_lvl[6])", ".mosi(in_lvl[5])"),
    "miso is on another pin": ("chip", CHIP + ".v", "{miso, uo[6:0]}", "{uo[6], miso, uo[5:0]}"),
    # what a host and a program can rely on
    "a frame of the other lane pays the debt": ("told", "do_stream.sv", "lost[l]   <= shed || miss || (lost[l] && !begins);", "lost[l]   <= shed || miss || (lost[l] && !fix);"),
    "a frame that breaks off leaves the line low": ("resync", "do_stream.sv", "busy <= 1'b0;\n            sh   <= '1;", "busy <= 1'b0;"),
    "the last free word is not free while one leaves": ("bridge", "thread_bridge.sv", "wire         room  = !level[4];", "wire         room  = !level[4] && !(taken && (&level[3:0]));"),
    "fifteen words fill the bridge": ("lag", "thread_bridge.sv", "wire         room  = !level[4];", "wire         room  = !level[4] && !(&level[3:0]);"),
    "a slot counts as full as soon as any word is there": ("whole", "rule_dict.sv", "valid[s] = |mem[64*s +: 16];", "valid[s] = |mem[64*s +: 64];"),
    "a word of 0 is not written": ("whole", "rule_dict.sv", "if (|we) mem", "if (|we && |w_d) mem"),
    "the last word of a rule is that of slot 0": ("whole", "rule_dict.sv", "assign rule[l] = r;", "assign rule[l] = {mem[48 +: 16], r[47:0]};"),
    "the time of an object is that of the first one since the win": ("age", "do_stream.sv", "(works[l] && (!want[l] || begins))) ts[l] <= now;", "(works[l] && !want[l])) ts[l] <= now;"),
    "a frame begins only with a new microsecond": ("age", "do_stream.sv", "assign go   = on && !busy && (", "assign go   = on && !busy && (pre == 6'd0) && ("),
    "a CRC-15 lets an odd number of wrong bits pass": ("dict", "rule_dict.sv", "{16'h8408, 16'h4CD1, 16'h00E0, 16'h0014};      // as in", "{16'h8408, 16'h4CC1, 16'h00E0, 16'h0014};      // as in"),
    # how long a lane that has lost waits, a rule that is read word by word, and a program's words in front of a race
    "a last frame waits for the next microsecond": ("held", "do_stream.sv", "assign go   = on && !busy && (", "assign go   = on && !busy && (!drain[pick] || pre == 6'd0) && ("),
    "a lane that has not led keeps 16 bytes": ("held", "do_stream.sv", "!keeps && (held >= 5'd14);", "!keeps && (held >= (lead[l] ? 5'd14 : 5'd16));"),
    "the lane that lost first is sent last": ("held", "do_stream.sv", "assign pick = drain[!leader] ? !leader : leader;", "assign pick = drain[leader] ? leader : !leader;"),
    "sget reads the word behind the one that it asks for": ("reread", "rule_dict.sv", "q[l] = r[{a[l][1:0], 4'd0} +: 16];", "q[l] = r[{a[l][1:0] + 2'(we[1 - l]), 4'd0} +: 16];"),
    "a write is late by a clock for the other thread": ("reread", "rule_dict.sv", "        else begin\n            if (|we) mem[{w_at, 4'd0} +: 16] <= w_d;", "        else begin\n            if (|we && w_at[1:0] != 2'd0) mem[{w_at, 4'd0} +: 16] <= w_d;\n            late <= {we[0] || we[1], w_at, w_d};\n            if (late[21] && late[17:16] == 2'd0) mem[{late[20:16], 4'd0} +: 16] <= late[15:0];",
                                                        "    logic [511:0] mem; ", "    logic [21:0] late = '0;\n    logic [511:0] mem; "),
    "a race forgets the end of a program's object": ("taker", "thread_bridge.sv", "            if (whole) last[end_n[3:0]] <= 1'b1;", "            if (whole) last[end_n[3:0]] <= 1'b1;\n            if (whole && vp != rp) last[vp[3:0] - 4'd1] <= 1'b0;"),
    # behind a mark that a program has forgotten, a frame without a payload, a verdict that comes while thread 1 reads slot 7
    "behind a word without an end no object has one": ("taker", "thread_bridge.sv", "if (whole) last[end_n[3:0]] <= 1'b1;", "if (whole) last[end_n[3:0]] <= (cp == rp) || last[cp[3:0] - 4'd1];"),
    "thread 1 is told of the end of an object a clock late": ("taker", "thread_bridge.sv", "5'd0, last[rp[3:0]], mem", "5'd0, last[rp[3:0]] && !(whole && end_n == rp + 5'd1), mem"),
    "a good report without a byte is worth a frame": ("told", "do_stream.sv", "want[l]   <= win[l] || works[l] ||", "want[l]   <= win[l] || good[l] ||"),
    "all that is good is pushed out and nobody says so": ("told", "do_stream.sv", "lost[l]   <= shed || miss ||", "lost[l]   <= (shed && ready[l] != 5'd1) || miss ||"),
    "two reports in one frame, and one object": ("told", "do_stream.sv", "(works[l] && want[l]));", "(good[l] && want[l]));"),
    "thread 1 goes on when its slot gets a verdict": ("agree", "proto_race.sv", "|| drain[l] || (install && l == 1));", "|| drain[l]);"),
    "a verdict arrives when thread 1 has started again": ("agree", "rule_dict.sv", "            if (install) begin", "            late <= install;\n            if (late) begin", "    logic [511:0] mem; ", "    logic late = 1'b0;\n    logic [511:0] mem; "),
    "thread 0 takes an odd slot": ("agree", "proto_race.sv", "else if (out[l] || drained[l])    slot[l] <= {nxt[l], 1'(l)};", "else if (out[l] || drained[l])    slot[l] <= {nxt[l], 1'(l) ^ (&nxt[l])};"),
    # the leads of two lanes, what waits for a win, and how soon it comes
    "a new leader does not wait for the last frame of the old one": ("leads", "do_stream.sv", "assign pick = drain[!leader] ? !leader : leader;", "assign pick = (drain[!leader] && !(lead[leader] && want[leader])) ? !leader : leader;"),
    "a bad report makes a lane forget that it has won": ("leads", "do_stream.sv", "first[l]  <= win[l] || (first[l] && !begins);", "first[l]  <= win[l] || (first[l] && !begins && !bad[l]);"),
    "a first frame without a payload does not count": ("leads", "do_stream.sv", "first[l]  <= win[l] || (first[l] && !begins);", "first[l]  <= win[l] || (first[l] && !(begins && ready[l] != 5'd0));"),
    "a lane is done with the frame in which it has lost the lead": ("leads", "do_stream.sv", "assign drained = {done && flags[1] && src, done && flags[1] && !src};", "assign drained = {done && drain[1] && src, done && drain[0] && !src};"),
    "before the lead the bridge has room for 15": ("early", "thread_bridge.sv", "wire         room  = !level[4];", "wire         room  = !level[4] && !(on && !lead && (&level[3:0]));"),
    "what has waited is seen with the next report": ("early", "thread_bridge.sv", "if ((lead || win) && !drop) vp <= cp_n;", "if (((lead && good) || (win && good)) && !drop) vp <= cp_n;"),
    "a CRC is worth three points": ("joint", "proto_race.sv", "score[l] + (sure ? 4'd4 : 4'd1);", "score[l] + (sure ? 4'd3 : 4'd1);"),
    "the sender has points, too": ("joint", "proto_race.sv", "assign good[l]  = we[l] && (|d[l][1:0]) && !d[l][2] && !sends;", "assign good[l]  = we[l] && (|d[l][1:0]) && !d[l][2];"),
    "a good word is no sign of life": ("joint", "proto_race.sv", "wire   alive    = works[l] || bad[l]", "wire   alive    = (works[l] && lead[l]) || bad[l]"),
    # what thread 1 must not change, two writers, and wrong bits on the way to the host
    "what the sender says counts in the race": ("twin", "proto_race.sv", "assign good[l]  = we[l] && (|d[l][1:0]) && !d[l][2] && !sends;", "assign good[l]  = we[l] && (|d[l][1:0]) && !d[l][2];"),
    "a byte of the sender is a sign of life of the receiver": ("twin", "proto_race.sv", "|| (push[l] && !full); ", "|| ((|push) && !full); "),
    "a lane with new rules keeps the bytes of the old ones": ("late", "do_stream.sv", "!on || off || clear[l] || (bad[l] && !lead[l])", "!on || off || (bad[l] && !lead[l])"),
    "a lane with new rules keeps the silence of the old ones": ("late", "proto_race.sv", "{score[l], miss[l], idle[l]} <= '0;", "{score[l], miss[l]} <= '0;"),
    "the bridge keeps the bytes of a rule that has failed": ("late", "thread_bridge.sv", "drop  = off || clear || (bad && !lead);", "drop  = off || (bad && !lead);"),
    "the sender gets the next slot, too": ("twin", "proto_race.sv", "assign out[l]    = on && !sends && ", "assign out[l]    = on && "),
    "bytes of the sender go into the ring of the receiver": ("twin", "do_stream.sv", "wire        add  = push[l] && !trip[l];", "wire        add  = (push[l] || push[1]) && !trip[l];"),
    "a bad report waits while thread 1 takes a word": ("twin", "thread_bridge.sv", "(bad && !lead);     // also", "(bad && !lead && !taken);     // also"),
    "a word that is taken leaves its mark to the next one": ("twin", "thread_bridge.sv", "hole <= miss || only ||", "hole <= miss || only || (taken && mem[rp[3:0]][8]) ||"),
    "thread 1 writes into the slot of thread 0": ("checked", "rule_dict.sv", ": {slot[1], a[1][1:0]};", ": {slot[0], a[1][1:0]};"),
    "in a conflict the word of thread 0 goes to the place of thread 1": ("checked", "rule_dict.sv", "w_at = we[0] ? {slot[0], a[0][1:0]} : {slot[1], a[1][1:0]};", "w_at = we[1] ? {slot[1], a[1][1:0]} : {slot[0], a[0][1:0]};"),
    "the CRC of a frame begins with SLOT": ("damage", "do_stream.sv", "if (idx >= 4'd2) crc", "if (idx >= 4'd3) crc"),
    "the CRC of a frame has no term x": ("damage", "do_stream.sv", "(crc8[7] ? 8'h07 : 8'h00)", "(crc8[7] ? 8'h05 : 8'h00)"),
    "the reset ends a clock early": ("chip", "proto_rst_sync.sv", "{s1, 1'b1}", "{1'b1, 1'b1}"),
    # which answer the learner gives: `learner` passes with every one of these
    "no pair of pins is differential": ("verdict", "proto_learner.sv", "wire       is_diff = alike && ", "wire       is_diff = 1'b0 && "),
    "two pins are a pair if half of the edges agree": ("verdict", "proto_learner.sv", "wire       is_same = alike && ({eb - qk, 2'b00} <= {2'b00, eb});", "wire       is_same = alike && ({1'b0, eb - qk, 1'b0} <= {2'b00, eb});"),
    "a frame signal may have half as many edges as the clock": ("verdict", "proto_learner.sv", "({ej, 2'b00} <= {2'b00, ep});", "({1'b0, ej, 1'b0} <= {2'b00, ep});"),
    "a clock has to be even at both levels": ("verdict", "proto_learner.sv", "({w0, 4'b0000} <= {4'b0000, ep}) || ({w1,", "({w0, 4'b0000} <= {4'b0000, ep}) && ({w1,"),
    "runs of any length are Manchester": ("verdict", "proto_learner.sv", "is_manch = ({hm, 4'b0000} <= {4'b0000, ep}) && ", "is_manch = "),
    "one SYNC makes USB of any signal": ("verdict", "proto_learner.sv", "is_usb   = sync && !syncbad;", "is_usb   = sync;"),
    "an answer without single symbols is credible": ("verdict", "proto_learner.sv", " && ({ones, 3'b000} >= {3'b000, ep});", ";"),
    "edges count while the other pin is high": ("verdict", "proto_learner.sv", "(i == j || !now[i])", "(i == j || now[i])"),
    "the last of several partners of a clock is taken": ("verdict", "proto_learner.sv", "if (!is_frame && clocked && mode != CLOCKED) begin", "if (!is_frame && clocked) begin"),
    "the learner looks at all pins": ("verdict", "proto_learner.sv", "mask  <= (arm_mask == 4'd0) ? 4'd15 : arm_mask;", "mask  <= 4'd15;"),
    "the highest of several busy pins is taken": ("verdict", "proto_learner.sv", "busy[0] ? 2'd0 : busy[1] ? 2'd1 : busy[2] ? 2'd2 : 2'd3;", "busy[3] ? 2'd3 : busy[2] ? 2'd2 : busy[1] ? 2'd1 : 2'd0;"),
    "a busier pin takes over although this one has 96 edges": ("verdict", "proto_learner.sv", "!(ep[7] || (ep[6] && ep[5]));", "!ep[7];"),
    # the first version of `verdict` took it from the learner whether a run is a whole one, and passed with four of the next six
    "the shortest run may be half a run": ("verdict", "proto_learner.sv", "TMIN: if (pe) begin\n                        synced <= 1'b1;\n                        if (synced) begin", "TMIN: begin\n                        synced <= 1'b1;\n                        if (pe && synced) begin"),
    "what stands in front of the first edge can be the shortest run": ("verdict", "proto_learner.sv", "if (synced) begin\n                            if (rc < tm) tm <= rc;", "if (rc < tm) tm <= rc;\n                        if (synced) begin"),
    "the measurement begins in the middle of a run": ("verdict", "proto_learner.sv", "state  <= MEAS;\n                            synced <= 1'b0;", "state  <= MEAS;"),
    "the measurement never begins": ("verdict", "proto_learner.sv", "if (pe) synced <= 1'b1;", ""),
    "a run that ends with the measurement is in the sums only": ("verdict", "proto_learner.sv", "syncbad <= 1'b1;\n                        sc      <= 3'd0;\n                        susp    <= 1'b0;\n                    end\n                end\n            end", "syncbad <= 1'b1;\n                        sc      <= 3'd0;\n                        susp    <= 1'b0;\n                    end\n                end\n            end else if (state == MEAS && synced && (stop || full) && pe && !gap && rc != 16'hFFFF && !clocks[16] && !units[8]) {fn, fd} <= {units[7:0], clocks[15:0]};"),
    "the sums begin with half a run": ("verdict", "proto_learner.sv", "syncbad <= 1'b1;\n                        sc      <= 3'd0;\n                        susp    <= 1'b0;\n                    end\n                end\n            end", "syncbad <= 1'b1;\n                        sc      <= 3'd0;\n                        susp    <= 1'b0;\n                    end\n                end\n            end else if (state == MEAS && !synced && pe && !gap && rc != 16'hFFFF && !clocks[16] && !units[8]) {fn, fd} <= {units[7:0], clocks[15:0]};"),
}


def faults(src, names, text_filter, jobs):
    todo = [t for t, f in FAULTS.items() if (not names or f[0] in names) and text_filter in t]

    def control(name):
        with tempfile.TemporaryDirectory(prefix="ffault_") as d:
            return name, *sby(PROOFS[name], "prove", src, os.path.join(d, name))

    def changed(title):
        _, file, *change = FAULTS[title]
        with open(os.path.join(src, file), encoding="utf-8") as f:
            text = f.read()
        for old, new in zip(change[::2], change[1::2]):
            assert text.count(old) == 1, f"{title}: {old!r} is {text.count(old)} times in {file}"
            text = text.replace(old, new)
        return text

    texts = {t: changed(t) for t in todo}      # before anything runs: a fault that does not fit the RTL any more would come to light only after minutes

    def one(title):
        name, file, *_ = FAULTS[title]
        with tempfile.TemporaryDirectory(prefix="ffault_") as d:
            shutil.copytree(src, os.path.join(d, "src"))
            with open(os.path.join(d, "src", file), "w", encoding="utf-8") as f:
                f.write(texts[title])
            verdict, detail = sby(PROOFS[name], "prove", os.path.join(d, "src"), os.path.join(d, name))
        return title, verdict, f"{name}: {verdict} {detail[:200]}"
    with ThreadPoolExecutor(jobs) as pool:
        # the control: a proof that fails without any fault "notices" all of them, and that is no evidence
        broken = [(name, verdict, detail) for name, verdict, detail in pool.map(control, sorted({FAULTS[t][0] for t in todo})) if verdict != "PASS"]
        for name, verdict, detail in broken:
            print(f"INVALID: {name} fails without any fault: {verdict} {detail[:200]}")
        if broken:
            return 2
        results = list(pool.map(one, todo))
    for title, verdict, text in results:
        print(f"{'noticed' if verdict in ('FAIL', 'UNKNOWN') else 'MISSED '} {title}: {text}")
    lost = sum(verdict == "UNKNOWN" for _, verdict, _ in results)          # the proof is gone, but perhaps only from a state that the chip never reaches; "abc pdr" and `bmc` look for the way
    bad = sum(verdict not in ("FAIL", "UNKNOWN") for _, verdict, _ in results)
    print(f"{len(results) - bad} noticed, {lost} of them because the induction fails, {bad} missed")
    return 1 if bad else 0


def mutate(src, names, text_filter, jobs):
    sys.path.insert(0, os.path.join(ROOT, "tb"))
    import mutation_test as mt
    mt.SRC = src
    work = []
    for file in JUDGES:
        if os.path.exists(os.path.join(src, file)) and (not names or set(names) & set(JUDGES[file])):
            for n, what, text in mt.mutants(file):
                if mt.wanted(text_filter, what):
                    work.append((file, n, what, text))

    def one(job):
        file, n, what, text = job
        with tempfile.TemporaryDirectory(prefix="fmut_") as d:
            shutil.copytree(src, os.path.join(d, "src"))
            with open(os.path.join(d, "src", file), "w", encoding="utf-8") as f:
                f.write(text)
            verdicts = []
            for name in JUDGES[file]:
                where = os.path.join(d, "src"), os.path.join(d, name)
                v, detail = sby(PROOFS[name], "prove", *where)
                if v == "UNKNOWN" and not PROOFS[name].search:
                    return job, "proof lost", f"{name}: {detail}"
                if v == "UNKNOWN":             # the induction fails, so the proof is gone; is there also a way from reset to a violation?
                    v = sby(PROOFS[name], "bmc", *where)[0]
                    if v == "PASS":
                        return job, "proof lost, no counterexample", f"{name}, {PROOFS[name].cover} clocks: {detail}"
                if v == "FAIL":
                    return job, "counterexample", name
                verdicts.append(v)
            return job, "missed" if set(verdicts) == {"PASS"} else "no verdict" if "TIMEOUT" in verdicts else "not compiled", str(verdicts)
    count = Counter()
    with ThreadPoolExecutor(jobs) as pool:
        # the control, as for the faults: a proof that fails without any change notices nothing
        judges = sorted({name for file, *_ in work for name in JUDGES[file]})
        with tempfile.TemporaryDirectory(prefix="fmut_") as d:
            broken = [(name, *r) for name, r in zip(judges, pool.map(lambda name: sby(PROOFS[name], "prove", src, os.path.join(d, name)), judges)) if r[0] != "PASS"]
        for name, verdict, detail in broken:
            print(f"INVALID: {name} fails without any change: {verdict} {detail[:200]}")
        if broken:
            return 2
        for (file, n, what, _), verdict, detail in pool.map(one, work):
            count[file, verdict] += 1
            if verdict not in ("counterexample", "proof lost"):
                print(f"{verdict.upper()} {file}:{n}: {what} {detail if verdict != 'missed' else ''}", flush=True)
    for (file, verdict), k in sorted(count.items()):
        print(f"{file}: {k} {verdict}")
    return 0


def main():
    global ENGINE
    ap = argparse.ArgumentParser()
    ap.add_argument("names", nargs="*", metavar="name", help=", ".join(PROOFS))
    ap.add_argument("--src", default=SRC)
    ap.add_argument("--keep", help="leave logs and traces in this directory")
    ap.add_argument("--mutate", action="store_true")
    ap.add_argument("--faults", action="store_true", help="the proofs have to notice every one of FAULTS")
    ap.add_argument("--engine", default="", help='for the proofs, as in a file of SymbiYosys: "smtbmc bitwuzla", "abc pdr"')
    ap.add_argument("-k", default="", help="only faults or changes with this text; for --mutate also a kind of tb/mutation_test.py: left-out, names, exchanged")
    ap.add_argument("-j", type=int, default=max(os.cpu_count() // 3, 1))
    a = ap.parse_args()
    ENGINE = a.engine
    src = os.path.abspath(a.src)
    unknown = set(a.names) - set(PROOFS)
    if unknown:
        ap.error(f"no such proof: {', '.join(sorted(unknown))}")
    if a.faults:
        return faults(src, a.names, a.k, a.j)
    if a.mutate:
        return mutate(src, a.names, a.k, a.j)
    with tempfile.TemporaryDirectory(prefix="formal_") as tmp:
        with ThreadPoolExecutor(a.j) as pool:
            results = list(pool.map(lambda n: prove(n, src, os.path.abspath(a.keep) if a.keep else tmp), a.names or PROOFS))
    for name, ok, text in results:
        print(f"{'ok  ' if ok else 'FAIL'} {name}: {text}")
    bad = sum(not ok for _, ok, _ in results)
    print(f"{len(results) - bad} passed, {bad} failed")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
