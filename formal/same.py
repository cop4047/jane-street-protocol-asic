#!/usr/bin/env python3
"""The changes of the RTL that are listed as making no difference, EQUIVALENT in tb/mutation_test.py: do they really make none?

    python3 formal/same.py [file ...] [-k text] [-j jobs] [--keep DIR]

No test notices these changes, and the list has a reason for each.  A reason can be wrong.  Here a unit and the changed one stand side by side and get the same inputs in every clock, and k-induction shows that the rest of the chip sees the same of
both, for any number of clocks.  The unit that is not changed keeps its checker from formal/run.py: with what that takes for granted, and with what it has shown about the states that can be reached.

UNITS says what is compared.  `seen` and `always` are the outputs, under the condition under which somebody looks at them.  `regs` are the registers: that they are equal is what makes the induction work, so it is proven as well.  In the clock behind a
reset they may differ, and so may `seen`: many of the changes are about the values that a reset gives.  No thread runs then and there is no race (a_reset in formal/core_env.sv and formal/race_props.sv), so nobody looks.
The controls are changes that do make a difference: each has to fail, on a way from the reset, at one of the two lines about outputs.
"""
import argparse
import os
import re
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

import run

sys.path.insert(0, os.path.join(run.ROOT, "tb"))
import mutation_test as mt  # noqa: E402


class Unit:
    def __init__(self, proof, seen, regs, control, always=(), given="1'b1", more="", rtl=(), unless=()):
        self.proof, self.seen, self.regs, self.control, self.always, self.given, self.more = proof, seen, [f"@.{r}" for r in regs.split()], control, list(always), given, more
        self.rtl, self.unless = list(rtl), dict(unless)


def words(at, bits=4, wide=8):
    """Of a memory only the places between `rp` and `wp` are compared: the others belong to nobody."""
    return f"""    wire [{(1 << bits) - 1}:0][{wide}-1:0] was_all, is_all;
    same_words #(.W({wide}), .N({1 << bits})) u_was_all (.mem(u_was.{at}mem), .all(was_all)), u_is_all (.mem(u_is.{at}mem), .all(is_all));
    for (genvar i = 0; i < {1 << bits}; i++) begin : g_at
        `IF_THEN(same_word, (settled || UNTOUCHED) && {{1'b0, {bits}'({bits}'(i) - u_was.{at}rp[{bits - 1}:0])}} < {bits + 1}'(u_was.{at}wp - u_was.{at}rp), was_all[i] == is_all[i])
    end
"""


RINGS = f"""for (genvar l = 0; l < 2; l++) begin : g_ring
    `IF_THEN(same_ring, settled || UNTOUCHED, {{u_was.g_ring[l].wp, u_was.g_ring[l].cp, u_was.g_ring[l].rp}} == {{u_is.g_ring[l].wp, u_is.g_ring[l].cp, u_is.g_ring[l].rp}})
{words("g_ring[l].")}end
"""
VIEW = """module same_words #(parameter int W = 8, N = 16) (input wire [W-1:0] mem [0:N-1], output logic [N-1:0][W-1:0] all);      // a memory as one word
    always_comb for (int i = 0; i < N; i++) all[i] = mem[i];
endmodule
"""
# before the first `arm` the registers may hold anything, but then no hypothesis is left that they could save or rule out
POLYS = """for (genvar p = 0; p < 4; p++) begin : g_poly
    `IF_THEN(same_crc, settled && u_was.alive != '0, {u_was.g_poly[p].zeros, u_was.g_poly[p].ones} == {u_is.g_poly[p].zeros, u_is.g_poly[p].ones})
end
"""
# proven in `agree`, a_locked and a_slot_7: no program changes a rule during a race, and the learner only that of slot 7, which lane 1 then begins anew; and in `core`, a_rule: these are the fields of that rule
RULES = """logic [1:0] was;
logic [1:0][3:0] rule_was;
logic [1:0][2:0] slot_was;
for (genvar l = 0; l < 2; l++) begin : g_rule
    always_ff @(posedge clk) {was[l], rule_was[l], slot_was[l]} <= {rst_n && u_was.on && !(u_was.install && l == 1), clocked[l], has_crc[l], crc_id[l], u_was.slot[l]};
    always_comb assume (!rst_n || !started || !was[l] || slot_was[l] != u_was.slot[l] || rule_was[l] == {clocked[l], has_crc[l], crc_id[l]});
end
"""
# of the unit as it is: it is idle behind a reset, and before it measures the runs it has counted none.  And an edge is a change of the level: core_env.sv, a_edge and a_pins
IDLE = """`IF_THEN(was_idle, !settled, u_was.state == 3'd0 && !u_was.done && {u_was.u, u_was.acc, u_was.tick, u_was.e1, u_was.k} == '0)
`IF_THEN(was_none, u_was.state inside {3'd1, 3'd2, 3'd3}, {u_was.sync, u_was.sc, u_was.susp, u_was.syncbad} == '0)
logic [3:0] lvl_was;
always_ff @(posedge clk or negedge rst_n) if (!rst_n) lvl_was <= '0; else lvl_was <= lvl;
always_comb assume (!rst_n || edg == (lvl ^ lvl_was));
`ALWAYS(was_level, (u_was.e1 & (u_was.f ^ lvl_was)) == '0)
"""
# proven in `learner`, a_credible and a_ok
VERDICT = "always_comb assume (!rst_n || !ln_ok || ln_done);\n"
# proven in `agree`, a_nothing_waits: while the rules lead, no good word waits.  And in `joint`, r_apart: who wins has no bad report in that clock; r_drain, r_held, r_apart and r_clear: a lane that has lost the lead says nothing and
# does not win until `clear`, which empties what it had.  Until then `cut` may differ
HELD = """logic held;
always_ff @(posedge clk) held <= rst_n && !clr && on && !off && (trip || held) && !clear;
always_comb assume (!rst_n || !(on && lead) || u_was.cp == u_was.vp);
always_comb assume (!rst_n || !held || !(push || good || bad || win));
always_comb assume (!rst_n || !win || !bad);
"""
# of the unit as it is: outside of a race the line rests, a frame belongs to a lane that leads or drains, and nobody wins while a frame of its own is on the line
FRAMES = """`IF_THEN(was_rest, started && !on, !u_was.busy && u_was.sh == '1)
`IF_THEN(was_owner, on && u_was.busy, lead[u_was.src] || drain[u_was.src])
`IF_THEN(was_first, on && u_was.fixed, !u_was.first[u_was.src])
"""
# @ is the unit: u_was as it is in src/, and u_is the changed one
UNITS = {
    "proto_learner.sv": Unit("learner", [], "state done mask f e1 m q prim synced rc tm cnt u w0 w1 hm hg sync sc susp syncbad fn fd k mode partner code ok pdiff psame acc tick unit_n unit_d roles",
                             "done <= [1'b1 -> 1'b0]; (1 of 2)", always=["@.result", "@.roles", "@.pairs", "@.unit_n", "@.unit_d"], rtl=["proto_dpll.sv"], given="edg == '0", more=IDLE),
    "crc_hunter.sv": Unit("hunter", [], "alive frames seen", "zeros == MAGIC, zeros [== -> !=] '0", always=["@.alive", "@.frames"], more=POLYS),
    # behind a reset both of its users hold it at 0: the threads are stopped (a_reset and a_ports in core_env.sv; the host link has no byte yet that could start them: a_run in host_props.sv), and the learner is idle, learner_props.sv, a_base
    "proto_dpll.sv": Unit("dpll", ["@.acc", "@.tick"], "acc tick", "acc <= !on ? ['0 -> '1]", given="clr"),
    "proto_fifo.sv": Unit("fifo_8", [], "wp rp", "rd_en [&& -> ||] !empty", always=["@.empty", "@.full", "@.count", "@.empty ? 8'd0 : @.rd_data"], more=words("", 3)),
    "proto_race.sv": Unit("race", [f"@.{x}" for x in "q solo leader lead drain bad good works strip crc_len win trip clear flip".split()],
                          "on solo auto locked leader learning flip done slot score miss idle drain begun first", "assign win = {[win1 -> win0]", always=[f"@.{x}" for x in "on off slot kill ln_arm install".split()], given="run == 2'b00", more=RULES + VERDICT),
    "thread_bridge.sv": Unit("bridge", ["@.level", "re ? @.q : 16'd0"], "wp cp vp rp cut hole last", "assign level = wp[- -> +]", given="clr", more=words("", wide=9) + HELD, unless={"cut": "held"}),
    "do_stream.sv": Unit("stream", ["@.tx", "@.level", "@.cut", "@.drained"], "pre now busy idx left flags stamp crc baud div bits src sh ts want first lost merged errs cut", "assign level[l] = wp[- -> +]cp", always=["@.now"], given="!on", more=RINGS + FRAMES),
    "proto_thread.sv": Unit("", [], "x y z osr isr per frac cfg crc poly pc halted illegal rxovf overrun phase ones rx_last stufferr tcnt tacc tick", "wire sub = [! -> ]", given="!run && !run_next",
                            # a full FIFO takes no word and an empty one gives none (formal/fifo_props.sv); a level or an enable is looked at where it is written
                            always=["@.npc", "@.out_we", "@.out_d & @.out_we", "@.oe_we", "@.oe_d & @.oe_we", "@.tx_pop && !tx_empty", "@.rx_push && !rx_full", "(@.rx_push && !rx_full) ? @.rx_data : 8'd0", "@.flag_set", "@.flag_clr",
                                    "@.sig_we", "@.sig_re", "@.sig_r", "@.sig_we ? @.sig_d : 16'd0", "@.pll_load", "@.pll_half", "@.bit_we", "@.bit_d", "@.pc", "@.halted", "@.illegal", "@.rxovf", "@.overrun"]),
}
# Not compared, so for these the reason in EQUIVALENT is all there is, but for the four late fields of a rule, which the proof `late` has
ELSEWHERE = {
    "proto_host_spi.sv": "its outputs do differ, in clocks in which HOST.md says that nobody looks",
    "proto_core.sv": "the two would be two whole chips",
    "proto_imem.sv": "its output does differ, and two are checks of a parameter",
    "tt_um_cop4047_proto_emu.v": "two whole chips, too",
}


def both(file, src, touched):
    """The module with the two units side by side."""
    u, name = UNITS[file], os.path.splitext(file)[0]
    with open(os.path.join(src, file), encoding="utf-8") as f:
        text = re.sub(r"//.*", "", f.read())
    head = re.search(rf"\bmodule {name}\b\s*(#\(.*?\)\s*)?\((.*?)\);", text, re.S)
    ports = [p.strip() for p in re.split(r",\s*\n", head[2])]
    inputs = [p for p in ports if p.startswith("input")]
    assert len(inputs) + sum(p.startswith("output") for p in ports) == len(ports), "a port that is neither"
    names = [re.search(r"(\w+)$", p)[1] for p in inputs]
    resets = "rst_n" in names

    def equal(what):
        return " && ".join(f"({w.replace('@', 'u_was')}) == ({w.replace('@', 'u_is')})" for w in what) or "1'b1"
    at = ", ".join(f".{n}({n})" for n in names)
    return "\n".join(['`default_nettype none', '`include "sva.svh"', VIEW, f"module same_top {head[1] or ''}(", "    " + ",\n    ".join(inputs), ");",
                      f"{name} u_was ({at});", f"{name}_changed u_is ({at});",
                      "logic started = 1'b0, settled = 1'b0;",
                      f"always_ff @(posedge clk) {{started, settled}} <= {{1'b1, {'rst_n' if resets else chr(49) + chr(39) + 'b1'}}};",
                      f"wire ok = {'rst_n' if resets else 'started'};",
                      "always_comb if (!started) assume (!rst_n);" if resets else "",
                      f"always_comb assume (settled || {'!rst_n || ' if resets else ''}({u.given}));",
                      f"`ALWAYS(same_always, {equal(u.always)})", f"`IF_THEN(same_seen, settled, {equal(u.seen)})",
                      *(f"`IF_THEN(same_reg_{r[2:]}, {'settled' if r[2:] in touched else 1} && !({u.unless.get(r[2:], 0)}), {equal([r])})" for r in u.regs), u.more.replace("UNTOUCHED", "1'b0" if touched & {"wp", "cp", "vp", "rp"} else "1'b1"), "endmodule", "`default_nettype wire", ""])


def compare(job):
    """(job, verdict, detail): PASS if nobody can tell the two apart."""
    number, file, what, changed, mode, src, keep = job
    u, name = UNITS[file], os.path.splitext(file)[0]
    base = run.PROOFS.get(u.proof, run.Proof("", [], []))
    with tempfile.TemporaryDirectory(prefix="same_") as d:
        for f in [file, *u.rtl]:
            with open(os.path.join(src, f), encoding="utf-8") as s, open(os.path.join(d, f), "w", encoding="utf-8") as t:
                t.write(s.read())
        with open(os.path.join(src, file), encoding="utf-8") as f:
            a, b = next((a, b) for a, b in zip(f.read().split("\n"), changed.split("\n")) if a != b)
        a, b = ({w for w in re.findall(r"\w+", re.sub(r"(\w)\[.*?\]", r"\1", x.split("<=")[0])) if "<=" in x} for x in (a, b))
        touched = a ^ b or a                                # the registers that one of the two lines writes and the other one does not, else all of this line
        changed, n = re.subn(rf"\bmodule {name}\b", f"module {name}_changed", changed)
        assert n == 1, file
        for f in u.rtl:                                     # its own copy of what is inside, without a checker: that would take a reset for granted which the change may have cut off
            inner = os.path.splitext(f)[0]
            with open(os.path.join(src, f), encoding="utf-8") as s:
                changed = re.sub(rf"\b{inner}\b(?=\s*(#|\(|\w+\s*\())", f"{inner}_changed", changed + "\n" + s.read())
        for f, text in (("changed.sv", changed), ("same_top.sv", both(file, src, touched))):
            with open(os.path.join(d, f), "w", encoding="utf-8") as t:
                t.write(text)
        p = run.Proof("same_top", [file, *u.rtl, "changed.sv", "same_top.sv"], base.props, cover=24, define=base.define[3:], engine="smtbmc bitwuzla")
        work = os.path.join(keep, re.sub(r"\W+", "_", f"{number}_{name}_{what}")[:120]) if keep else os.path.join(d, "work")
        verdict, detail = run.sby(p, mode, d, work)
        if verdict == "UNKNOWN":                            # a clock more, for what is two clocks back
            p.k = 3
            verdict, detail = run.sby(p, mode, d, work)
        return job, verdict, detail


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*", metavar="file", help=", ".join(UNITS))
    ap.add_argument("-k", default="", help="only changes with this text")
    ap.add_argument("-j", type=int, default=max((os.cpu_count() or 3) // 3, 1))
    ap.add_argument("--keep", help="leave logs and traces in this directory")
    a = ap.parse_args()
    if set(a.files) - set(UNITS):
        ap.error(f"not compared: {', '.join(sorted(set(a.files) - set(UNITS)))}")
    keep, jobs = a.keep and os.path.abspath(a.keep), []
    for file in a.files or UNITS:
        changes = [(what, text) for _, what, text in mt.mutants(file)]
        for mode, parts in (("prove", [part for f, part in mt.EQUIVALENT if f == file]), ("bmc", [UNITS[file].control])):
            for part in parts:
                hits = [c for c in changes if part in c[0]]
                if not hits or (mode == "bmc" and len(hits) != 1):
                    print(f"INVALID: {file}: {part} means {len(hits)} changes")
                    return 2
                jobs += [(len(jobs) + i, file, *hit, mode, mt.SRC, keep) for i, hit in enumerate(hits) if mode == "bmc" or a.k in hit[0]]
    good = bad = 0
    with ThreadPoolExecutor(a.j) as pool:
        for (_, file, what, _, mode, *_), verdict, detail in pool.map(compare, jobs):
            ok = verdict == "PASS" if mode == "prove" else verdict == "FAIL" and re.search(r"same_(always|seen)\b", detail)
            good, bad = good + bool(ok), bad + (not ok)
            print(f"{'ok  ' if ok else 'FAIL'} {file}: {what}: {'the same, proven' if ok and mode == 'prove' else 'control, has to differ: ' * (mode == 'bmc') + verdict + ' ' + detail[:300]}", flush=True)
    print(f"{good} passed, {bad} failed")
    if not a.files and not a.k:
        print(f"not compared: {sum(f in ELSEWHERE for f, _ in mt.EQUIVALENT)} changes in {', '.join(ELSEWHERE)}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
