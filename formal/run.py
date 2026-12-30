#!/usr/bin/env python3
"""Formal proofs with SymbiYosys.  The properties are bound to the files of src/, which stay as they are.

    python3 formal/run.py [name ...] [--src DIR] [--keep DIR]       all proofs, or some; --src takes the RTL from another place
    python3 formal/run.py --faults [name ...]                        known mistakes, each of which has to break its proof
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
ENGINE = "smtbmc yices"                        # of the proofs; --engine takes another one


class Proof:
    def __init__(self, top, rtl, props, k=2, cover=20, params=None, fails=None, define="", witness="", search=True):
        self.top, self.rtl, self.props, self.k, self.cover = top, rtl, props, k, cover
        self.params, self.define = params or {}, define and f"-D {define}"
        self.witness = witness and f"-D {witness}"          # only for the covers: a given stimulus, where the way is too long to be searched
        self.search = search                   # for --mutate: is a way from the reset to a violation short enough to be found?
        self.fails = fails                     # a control: this assertion has to fail


CORE = ["proto_sync2.sv", "proto_fifo.sv", "proto_thread.sv", "proto_core.sv"]
OUTSIDE = {"proto_imem.sv", "proto_host_spi.sv", "proto_rst_sync.sv"}      # not in the core, or replaced; units that J7 and J8 add to it are taken along
BRIDGE = ["bridge_contract.sv", "bridge_reference.sv", "fifo_props.sv"]
PROOFS = {
    **{f"fifo_{2 ** a}": Proof("proto_fifo", ["proto_fifo.sv"], ["fifo_props.sv"], cover=2 ** (a + 1) + 6, params={"AW": a}, define="FIFO_ALONE") for a in (1, 2, 3, 4)},
    "timer": Proof("proto_thread", ["proto_thread.sv"], ["timer_props.sv"], cover=16),
    "handshake": Proof("proto_thread", ["proto_thread.sv"], ["handshake_props.sv"], cover=10),
    "alu": Proof("proto_thread", ["proto_thread.sv"], ["alu_props.sv"], cover=10),
    "host": Proof("proto_host_spi", ["proto_host_spi.sv"], ["host_props.sv"], cover=60),
    "core": Proof("proto_core", CORE, ["core_env.sv", "fifo_props.sv", "handshake_props.sv", "timer_props.sv"], cover=24, define="IN_CORE"),
    "dpll": Proof("proto_dpll", ["proto_dpll.sv"], ["dpll_props.sv"], cover=24),
    "learner": Proof("proto_learner", ["proto_learner.sv", "proto_dpll.sv"], ["learner_props.sv", "dpll_props.sv"], cover=160, define="IN_LEARNER", witness="WITNESS", search=False),
    **{f"bridge_ref{r}": Proof("bridge_reference", ["proto_fifo.sv"], BRIDGE, cover=24, params={"REG": r}) for r in (0, 1, 2)},
    **{f"bridge_lazy{r}": Proof("bridge_reference", ["proto_fifo.sv"], BRIDGE, cover=24, params={"REG": r, "STALL": 3}) for r in (0, 1, 2)},
    # controls: these have to fail, and at this assertion
    **{f"bridge_bug{b}": Proof("bridge_reference", ["proto_fifo.sv"], BRIDGE, cover=24, params={"BUG": b, "REG": reg, "STALL": stall}, fails=f"u_contract.{a}")
       for b, reg, stall, a in ((1, 0, 0, "a_host"), (2, 0, 0, "a_push"), (3, 0, 0, "a_held"), (4, 0, 0, "a_progress"), (5, 0, 0, "a_claim"), (6, 0, 0, "a_dst_data"),
                                (7, 1, 0, "a_progress"), (8, 2, 3, "a_progress"), (9, 2, 0, "a_order"))},
}


def sby(p, mode, src, work, props=None):
    """(verdict, detail) of one SymbiYosys run: PASS, FAIL or something else, which is never evidence."""
    rtl = p.rtl + [f for f in sorted(os.listdir(src)) if p.top == "proto_core" and f.endswith(".sv") and f not in OUTSIDE | set(p.rtl)]
    files = [os.path.join(src, f) for f in rtl] + [os.path.join(HERE, f) for f in ["sva.svh", "any_value.sv", *(props or p.props)]]
    depth = p.k if mode == "prove" else p.cover
    params = " ".join(f"-G {k}={v}" for k, v in p.params.items())
    names = " ".join(os.path.basename(f) for f in files if not f.endswith(".svh"))
    define = p.define + " " + (p.witness if mode == "cover" else "")
    text = "\n".join(["[options]", f"mode {mode}", f"depth {depth}", f"timeout {TIMEOUT_S}", "[engines]", "btor btormc" if mode == "cover" else ENGINE,
                      "[script]", f"read_slang {define} --top {p.top} {params} {names}", "chtype -map any_value $anyseq", f"prep -flatten -top {p.top}", "check -assert", "[files]", *files, ""])
    os.makedirs(work, exist_ok=True)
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
JUDGES = {"proto_fifo.sv": ["fifo_8"], "proto_dpll.sv": ["dpll"], "proto_learner.sv": ["learner"], "proto_host_spi.sv": ["host"], "proto_thread.sv": ["alu", "timer", "handshake"]}
# proto_thread.sv: only the lines that these three proofs are about, not what an event does to its pins, the line codes or the CRC.  proto_learner.sv: the lines that measure, count and take the steps, not
# the comparisons that make the verdict
SCOPE = {"proto_learner.sv": r"\b(unit_n|unit_d|fn|fd|rc|tm|total|fits|last|ticks|un|clocks|units|counting|restart|refind|synced|waited|w0|w1|hm|hg) *(<=|=[^=])|\bstate *<=|\bdone *<=|\bk *<=|m\[4\*i|q\[p\]",
         "proto_thread.sv": r"\b(expire|ticks|avail|t_first|t_acc|t_lost|tcnt|tacc|tick|consume|restart|resync|tclr|ff_ready|ff_go|tx_pop|rx_push|rx_data|rxovf|overrun|alu|shr|mirror|opb|sub|lt|same|br_take|hold|stufferr|bit_we|bit_d)\b"}


# Mistakes that reviews put to these proofs; earlier versions let nearly all of them pass.  Each of them has to break the proof that is named.
START = "        end else if (active) begin\n"
FAULTS = {                                     # title: (proof, file, old, new, old, new, ...)
    "a thread starts with a tick": ("timer", "proto_thread.sv", START + "            if (pll_load)", "        end else if (!run) begin\n            tick <= 1'b1;\n" + START + "            if (pll_load)"),
    "a thread starts with errors": ("timer", "proto_thread.sv", START + "            pc ", "        end else if (!run) begin\n            overrun <= 1'b1;\n            rxovf <= 1'b1;\n" + START + "            pc "),
    "a halted thread forgets its errors": ("handshake", "proto_thread.sv", START + "            pc ", "        end else if (halted) begin\n            rxovf <= 1'b0;\n" + START + "            pc "),
    "a waiting thread goes on": ("timer", "proto_thread.sv", "pc      <= npc;", "pc      <= (!is_fifo && !done) ? pc + 1'b1 : npc;"),
    "push of cfg, crc, pins sends 0": ("handshake", "proto_thread.sv", "assign rx_data  = ff_high", "assign rx_data  = (rsel > 4'd4) ? 8'd0 : ff_high"),
    "pull pc does not jump": ("handshake", "proto_thread.sv", "(wr_r == R_PC) && !is_br;", "(wr_r == R_PC) && !is_br && !is_fifo;"),
    "n and d survive a reset": ("core", "proto_core.sv", "if (!run_next[t]) begin", "if (!run_next[t] && rst_n) begin"),
    "wrong byte from the FIFO to the thread": ("core", "proto_core.sv", ".tx_data(tx_d)", ".tx_data(~tx_d)"),
    "wrong byte from the thread to the FIFO": ("core", "proto_core.sv", ".wr_data(rx_d)", ".wr_data(~rx_d)"),
    "the run bits are swapped": ("core", "proto_core.sv", "h_run_we ? h_run : run", "h_run_we ? {h_run[0], h_run[1]} : run"),
    "every level is an edge": ("core", "proto_core.sv", "in_edge = in_lvl ^ s3", "in_edge = ~(in_lvl ^ s3)"),
    "programs are not written": ("core", "proto_core.sv", ".we(h_prog_we && sel)", ".we(1'b0)"),
    "programs are read at 0": ("core", "proto_core.sv", "            else if (h_prog_re && sel) raddr = h_addr;\n", ""),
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
    "a thread misses edges while the other runs": ("core", "proto_core.sv", ".in_lvl, .in_edge, .out_q", ".in_lvl, .in_edge(run[1-t] ? 16'd0 : in_edge), .out_q"),
    "thread 1 wins a pin": ("core", "proto_core.sv", "(t_out_we[0] & t_out_d[0]) | (~t_out_we[0] & t_out_d[1])", "(t_out_we[1] & t_out_d[1]) | (~t_out_we[1] & t_out_d[0])"),
    "the host pops another byte than it has read": ("host", "proto_host_spi.sv", "armed <= (cmd == C_POP) && rx_avail[h_thr];", "armed <= (cmd == C_POP);"),
    "the host reads the bytes of the other thread": ("core", "proto_core.sv", ".rd_data(t_rx_d[t]),", ".rd_data(t_rx_d[1-t]),"),
    "every instruction is word 0": ("core", "proto_core.sv", ".raddr, .rdata(t_instr[t])", ".raddr('0), .rdata(t_instr[t])"),
    "sget reads 0": ("core", "proto_core.sv", ".sig_d(t_sig_d[t]), .sig_q, .pll_tick", ".sig_d(t_sig_d[t]), .sig_q(16'd0), .pll_tick"),
    "edges of ui are seen on uio": ("core", "proto_core.sv", ".in_lvl, .in_edge, .out_q, .oe_q,", ".in_lvl, .in_edge({in_edge[7:0], in_edge[15:8]}), .out_q, .oe_q,"),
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
    "an unknown signal register is not 0": ("core", "proto_core.sv", "default:  sig_q = '0;", "default:  sig_q = '1;"),
    "the learner is told by the wrong thread": ("core", "proto_core.sv", "learn_d  = t_sig_d[!learn_we[0]];", "learn_d  = t_sig_d[learn_we[0]];"),
    "arm and stop of the learner are exchanged": ("core", "proto_core.sv", ".arm(|learn_we && learn_d[0]), .stop(|learn_we && learn_d[1])", ".arm(|learn_we && learn_d[1]), .stop(|learn_we && learn_d[0])"),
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
}


def faults(src, names, jobs):
    def one(title):
        name, file, *change = FAULTS[title]
        with tempfile.TemporaryDirectory(prefix="ffault_") as d:
            shutil.copytree(src, os.path.join(d, "src"))
            path = os.path.join(d, "src", file)
            with open(path, encoding="utf-8") as f:
                text = f.read()
            for old, new in zip(change[::2], change[1::2]):
                assert text.count(old) == 1, f"{title}: {old!r} is {text.count(old)} times in {file}"
                text = text.replace(old, new)
            with open(path, "w", encoding="utf-8") as f:
                f.write(text)
            verdict, detail = sby(PROOFS[name], "prove", os.path.join(d, "src"), os.path.join(d, name))
        return title, verdict in ("FAIL", "UNKNOWN"), f"{name}: {verdict} {detail[:200]}"
    with ThreadPoolExecutor(jobs) as pool:
        results = list(pool.map(one, [t for t, f in FAULTS.items() if not names or f[0] in names]))
    for title, ok, text in results:
        print(f"{'noticed' if ok else 'MISSED '} {title}: {text}")
    bad = sum(not ok for _, ok, _ in results)
    print(f"{len(results) - bad} noticed, {bad} missed")
    return 1 if bad else 0


def mutate(src, names, text_filter, jobs):
    sys.path.insert(0, os.path.join(ROOT, "tb"))
    import mutation_test as mt
    mt.SRC = src
    work = []
    for file in JUDGES:
        if os.path.exists(os.path.join(src, file)) and (not names or set(names) & set(JUDGES[file])):
            for n, what, text in mt.mutants(file):
                line = re.sub(r"//.*", "", text.split("\n")[n - 1])
                if text_filter in what and re.search(SCOPE.get(file, ""), line):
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
    ap.add_argument("--engine", default=ENGINE, help='for the proofs, as in a file of SymbiYosys: "smtbmc bitwuzla", "abc pdr"')
    ap.add_argument("-k", default="")
    ap.add_argument("-j", type=int, default=max(os.cpu_count() // 3, 1))
    a = ap.parse_args()
    ENGINE = a.engine
    src = os.path.abspath(a.src)
    unknown = set(a.names) - set(PROOFS)
    if unknown:
        ap.error(f"no such proof: {', '.join(sorted(unknown))}")
    if a.faults:
        return faults(src, a.names, a.j)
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
