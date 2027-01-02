#!/usr/bin/env python3
"""The changes of the RTL that are listed as making no difference, EQUIVALENT in tb/mutation_test.py: do they really make none?

    python3 formal/same.py [file ...] [-k text] [-j jobs] [--keep DIR]

No test notices these changes, and the list has a reason for each.  A reason can be wrong.  Here a unit and the changed one stand side by side and get the same inputs in every clock, and k-induction shows that the rest of the chip sees the same of
both, for any number of clocks.  The unit that is not changed keeps its checker from formal/run.py: with what that takes for granted, and with what it has shown about the states that can be reached.

UNITS says what is compared.  `seen` and `always` are the outputs, under the condition under which somebody looks at them.  `regs` are the registers: that they are equal is what makes the induction work, so it is proven as well.  In the clock behind a
reset they may differ, and so may `seen`: many of the changes are about the values that a reset gives.  No thread runs then and there is no race (a_reset in formal/core_env.sv and formal/race_props.sv), so nobody looks.
The controls are changes that do make a difference: each has to fail, on a way from the reset, at one of the two lines about outputs.

`own` is for a unit that asks and gets an answer, as the host link does.  If the two ask for different things they do not get the same: the changed unit has an input of its own, with any value, and it is equal only where `own` says that both have
asked the same question.  So a change that asks too late, or for the wrong word, is not called the same because the answer was there anyway.

CHIPS is for changes of the wires between the units: there two whole chips stand side by side, and what is compared are their pins.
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
    def __init__(self, proof, seen, regs, control, always=(), given="1'b1", more="", rtl=(), unless=(), own=(), depth=24):
        self.proof, self.seen, self.regs, self.control, self.always, self.given, self.more = proof, seen, [f"@.{r}" for r in regs.split()], control, list(always), given, more
        self.rtl, self.unless, self.own, self.depth = list(rtl), dict(unless), dict(own), depth
        self.controls = [control] if isinstance(control, str) else list(control)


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
# What the host link gets from proto_core.  Of the thread that it names, in this clock; and a word of the program store is that of the address of the clock before, if it was asked for then.  A store that was not asked reads something else.
# Nothing is pushed by a thread before the host has sent its first `run`: a_fresh in core_env.sv.  And docs/HOST.md: "Leave 5 clocks between CS# falling and the first rising edge of SCK"; here one is enough
# `got`: so many bits have come since CS# fell, and only these of `sh` belong to the transaction.  Of `tx` the bits count that are still to be sent, and while CS# is high the first one
LINK = """logic high, ran, begun;
logic [5:0] got;
logic [AW+1:0] ask_was, ask_is;
always_ff @(posedge clk) begin
    ask_was <= {u_was.h_prog_re && !u_was.h_prog_we, u_was.h_thr, u_was.h_addr};
    ask_is  <= {u_is.h_prog_re && !u_is.h_prog_we, u_is.h_thr, u_is.h_addr};
end
wire came = sck_edge && sck && !cs_n;
always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {high, ran, begun, got} <= '0;
    else begin
        high  <= cs_n;
        ran   <= ran || u_was.h_run_we;
        begun <= begun || came || cs_n;
        got   <= cs_n ? 6'd0 : got + 6'(came && got != 6'd32);
    end
always_comb assume (!rst_n || ran || rx_avail == '0);
always_comb assume (!rst_n || cs_edge == (cs_n ^ high));
always_comb assume (!(cs_edge && came));
seen_in_reset: assert property (@(posedge clk) (!started || {u_was.h_run_we, u_was.h_prog_we} == {u_is.h_run_we, u_is.h_prog_we}));      // neither the run bits' users nor the store have a reset
`IF_THEN(was_new, !begun, !u_was.armed && !u_was.load && !u_was.byte_done && !u_was.in_data && !ran && u_was.bitcnt == '0)
wire [6:0] bytes = 7'(u_was.in_data) + 7'(u_was.byte_done) + ((u_was.in_data && u_was.cmd == 4'd1 && u_was.have_addr) ? 7'd1 + 7'(u_was.cnt) : 7'd0);
wire [6:0] bits  = 8 * bytes + 7'(u_was.bitcnt);
`ALWAYS(was_few, got <= 6'd32)
`ALWAYS(was_got, cs_n || high || got == 6'd32 || 7'(got) >= bits)
`IF_THEN(was_high, high, u_was.bitcnt == '0 && !u_was.byte_done && !u_was.in_data && !u_was.have_addr && u_was.cnt == '0)
wire [31:0] mine = ~(32'hFFFF_FFFF << got);
`ALWAYS(same_sh, ((u_was.sh ^ u_is.sh) & mine) == '0)
`IF_THEN(same_question, u_was.load && u_was.cmd == 4'd2 && u_was.u_host_props.r_go, ask_was == ask_is && ask_was[AW+1:AW] == {1'b1, u_was.h_thr})
wire [7:0] due = high ? 8'h80 : (u_was.byte_done || u_was.load || !u_was.u_host_props.r_known) ? 8'h00 : 8'hFF << u_was.bitcnt;
`ALWAYS(same_tx, ((u_was.tx ^ u_is.tx) & due) == '0)
"""
# The words of a store are not known before they are written, but one chip has them or the other: they are the same ones.  No thread and no host takes the word that is at the output behind a write: a_behind in core_env.sv, a_turn in host_props.sv
STORE = """logic wrote = 1'b0;
always_ff @(posedge clk) wrote <= we;
wire [3:0][63:0][15:0] all;
same_words #(.W(16), .N(64)) u_0 (.mem(u_was.u_lo.i_SRAM_1P_behavioral.memory), .all(all[0])), u_1 (.mem(u_is.u_lo.i_SRAM_1P_behavioral.memory), .all(all[1])),
                             u_2 (.mem(u_was.u_hi.i_SRAM_1P_behavioral.memory), .all(all[2])), u_3 (.mem(u_is.u_hi.i_SRAM_1P_behavioral.memory), .all(all[3]));
always_comb if (!started) assume (all[0] == all[1] && all[2] == all[3]);
same_store: assert property (@(posedge clk) (all[0] == all[1] && all[2] == all[3]));
"""
# The model of the macro does not use A_DLY, so this would call a change of it the same: a_dly in imem_props.sv asks for it
THREAD = "u_was.h_thr == u_is.h_thr"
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
    # h_prog_re alone may differ: it chooses an address of a store whose thread stands still (a_read in core_env.sv), and who looks at the word is the host link, by `own`.  But a thread that starts needs word 0, so never together with `run`.
    # MISO counts in every clock but the two behind the last bit of a byte, when the next one is not there yet (at clk / 6, the fastest SCK that HOST.md has, nobody samples then), and the two bytes of `read program` that HOST.md calls undefined.
    # A pop of an empty FIFO is none (fifo_props.sv)
    "proto_host_spi.sv": Unit("host", [], "bitcnt byte_done in_data have_addr cnt cmd h_thr h_addr load armed",
                              ["armed <= (cmd == C_POP)[&& rx_avail[h_thr] -> ]", "h_prog_re = in_data && cmd == C_RPROG && [have_addr -> armed]", "tx <= [answer -> status]", "{[tx -> answer][6:0], 1'b0}", "end else if ([cs_n -> cs_edge]) begin", "assign h_push_d = sh[7:0"],
                              always=["@.h_run_we", "@.h_run_we ? @.h_run : 2'd0", "@.h_run_we && @.h_prog_re", "@.h_prog_we", "@.h_prog_we ? {@.h_thr, @.h_addr, @.h_prog_d} : '0", "@.h_push", "@.h_push ? {@.h_thr, @.h_push_d} : '0",
                                      "@.h_pop && rx_avail[@.h_thr]", "(@.h_pop && rx_avail[@.h_thr]) ? @.h_thr : 1'b0",
                                      "(u_was.byte_done || u_was.load || !u_was.u_host_props.r_known) ? 1'b0 : @.miso"],
                              given="{cs_n, cs_edge, sck, sck_edge, rx_avail, tx_full, halted, illegal, rxovf, overrun, h_flags, h_tx_level, h_rx_level} == '0", more=LINK,
                              unless={"cmd": "!u_was.in_data", "h_thr": "!u_was.in_data", "h_addr": "!u_was.have_addr", "load": "cs_n || cs_edge", "armed": "!begun"},
                              own={**{f"h_{x}": THREAD for x in "pop_d tx_level rx_level pc".split()}, "h_prog_q": f"{THREAD} && ask_was == ask_is && ask_was[AW+1] && ask_was[AW] == u_was.h_thr"}, depth=32),
    "proto_imem.sv": Unit("imem", [], "", "port u_lo.A_WEN [we -> '0]", always=["wrote ? 32'd0 : @.rdata"], more=STORE),
}
# ------------------------------------------------------------------ two whole chips
# The changes of proto_core.sv and of the top level are about the wires between the units, so here all of the chip is there twice, and what is compared are its pins, in every clock, with any signals on the inputs, and uo7 of proto_core, which is no pin because MISO is there.  Nothing is taken for granted of a
# neighbour: there is none.  Three things are said of the flip-flops and the stores.  Both chips have the same in them before the first reset.  Both run the same program, which is any one: any_program.sv gives a word in every clock, and it is the same
# one for both, because `same_ask` proves that both stores have had the same writes and the same addresses.  And a store that is asked for the same address again, without a write, gives the same word again: a_read in imem_props.sv, for words that have been written; the macro keeps the others as well
# As in every proof here a reset takes effect at a clock edge or is seen at the next one, so a register whose reset waits for the clock would be called the same.  None of these changes is of that kind; the test `identity_and_status_after_reset` asks for it
THR = "x y z osr isr per frac cfg crc poly pc halted illegal rxovf overrun phase ones rx_last stufferr tcnt tacc tick"
CHIP_REGS = [f"{at}{r}" for at, regs in {
    "u_rst.": "rst_n s1", "u_host.": "bitcnt byte_done in_data have_addr cmd h_thr cnt h_addr sh load tx armed",
    "u_core.": "s3 run out_q oe_q flags hunt_on hunt_t", "u_core.u_sync.": "s1 q",
    **{f"u_core.g_thr[{t}].": "pll_n pll_d u_pll.acc u_pll.tick u_tx.wp u_tx.rp u_rx.wp u_rx.rp" for t in (0, 1)},
    **{f"u_core.g_thr[{t}].u_thread.": THR for t in (0, 1)},
    "u_core.u_learner.": " ".join(r[2:] for r in UNITS["proto_learner.sv"].regs),
    "u_core.u_hunter.": "alive frames seen " + " ".join(f"g_poly[{p}].{r}" for p in range(4) for r in ("zeros", "ones")),
    "u_core.u_dict.": "mem", "u_core.u_race.": " ".join(r[2:] for r in UNITS["proto_race.sv"].regs), "u_core.u_bridge.": "wp cp vp rp cut hole last",
    "u_core.u_stream.": " ".join([*(r[2:] for r in UNITS["do_stream.sv"].regs), *(f"g_ring[{l}].{r}" for l in (0, 1) for r in ("wp", "cp", "rp"))]),
}.items() for r in regs.split()]
CHIP_MEMS = [*((f"u_core.g_thr[{t}].u_{x}.", 8, 8) for t in (0, 1) for x in ("tx", "rx")), *((f"u_core.u_stream.g_ring[{l}].", 8, 16) for l in (0, 1)), ("u_core.u_bridge.", 9, 16)]
# For one change MISO does not count in some bytes of `read program`: the two before the first word, which docs/HOST.md calls undefined, and the words of a thread that runs, which are "what the thread executes" in some clock; there the two chips do
# differ, by a clock.  When the host link takes a word of a thread that stands still, its address has been the same for a byte
READS = """logic [1:0] nth;
logic undefined, was_still;
logic [8:0] asks, asked_last;
assign asks = {u_was.h_prog_re, u_was.h_thr, u_was.run[u_was.h_thr], u_was.h_addr};
always_ff @(posedge clk or negedge ok)
    if (!ok) {nth, undefined, was_still, asked_last} <= '0;
    else begin
        asked_last <= asks;
        was_still  <= asks == asked_last;
        if (u_was.u_host.cs_n)          nth <= '0;
        else if (u_was.u_host.data_end) nth <= nth + 2'(nth != 2'd2);
        if (u_was.u_host.cs_n || u_was.u_host.cs_edge) undefined <= 1'b0;
        else if (u_was.u_host.load)                    undefined <= u_was.u_host.cmd == 4'd2 && (nth != 2'd2 || u_was.run[u_was.h_thr]);
    end
"""
READS_SAME = """`ALWAYS(was_nth, nth <= 2'd2 && ((nth == '0 && !u_was.u_host.have_addr) || u_was.u_host.in_data))
`IF_THEN(was_address, u_was.u_host.in_data && u_was.u_host.cmd == 4'd2, u_was.u_host.have_addr == (nth != '0))
`IF_THEN(was_byte, u_was.u_host.byte_done, asks == asked_last)
`IF_THEN(was_asked, u_was.u_host.byte_done && nth != '0 && u_was.u_host.cmd == 4'd2 && !u_was.run[u_was.h_thr], (u_was.h_thr ? ask_1 : ask_0) == {1'b0, u_was.h_addr})
`IF_THEN(was_loaded, u_was.u_host.load, was_still)
"""


class Change:
    """loose: registers that may differ, and when.  reads: MISO counts as docs/HOST.md says for `read program`"""
    def __init__(self, loose=None, reads=False):
        self.loose, self.reads = loose or {}, reads


# what a reset has left in the first clock behind it, of what looks at the edges of the pins then
RESET = [r for r in CHIP_REGS if r.startswith("u_host.") and not r.endswith(".sh")] + ["u_core.run", "u_core.u_sync.q", "u_core.u_race.on", "u_core.u_learner.state", "u_core.u_learner.e1", "u_core.u_learner.f", "u_core.u_learner.u"]
RESET += [f"u_core.g_thr[{t}].{r}" for t in (0, 1) for r in ("u_tx.wp", "u_tx.rp", "u_rx.wp", "u_rx.rp", "u_thread.halted", "u_thread.illegal", "u_thread.rxovf", "u_thread.overrun")]
BEHIND = "!ok || !settled"                              # in reset, and in the first clock behind it
CHANGES = {                                             # for all others every register is the same in every clock
    "port u_pll.rst_n [rst_n -> '1]": Change({f"u_core.g_thr[{t}].u_pll.{r}": BEHIND for t in (0, 1) for r in ("acc", "tick")}),
    "if (!rst_n) s3 <= [": Change({"u_core.s3": BEHIND}),
    "if (!rst_n) [s3 <=": Change({"u_core.s3": BEHIND}),
    "{hunt_on[, hunt_t -> ]} <= '0;": Change({"u_core.hunt_t": "!u_was.u_core.hunt_on"}),
    "h_prog_q a clock later: ": Change({"u_host.tx": "undefined"}, reads=True),
}
START = (0x50, 0x03)                                    # the host starts both threads
# The controls of each file: (change, what the host sends, clocks behind that).  The host is given, or the way from the reset would be too long to be searched; the program and the other pins are free
CHIPS = {
    "proto_core.sv": (("wire [15:0] out_we = t_out_we[0][| -> &]t_out_we[1]", START, 8), ("assign h_prog_q = t_instr[[h_thr -> h_run_we]]", (0x21, 0x00, 0x00, 0x00), 8)),
    "tt_um_cop4047_proto_emu.v": (("port u_core.rst_n [rst_s_n -> '0]", START, 8),),
}


def chips(what, sends=None):
    """The top of the proof: two chips and their pins.  sends: this is a control, and the host sends these bytes."""
    c = Change(reads=sends[0] >> 4 == 2) if sends else next((c for p, c in CHANGES.items() if p in what), Change())
    assert set(c.loose) <= set(CHIP_REGS)
    pins = "u_core.uo_out, {0}.uo_out[6:0], {0}.uio_out, {0}.uio_oe"
    equal = {r: f"u_was.{r} == u_is.{r}" for r in CHIP_REGS}
    text = ["`default_nettype none", '`include "sva.svh"', VIEW, "module same_top (input wire clk, rst_n, ena, input wire [7:0] ui_in, uio_in);",
            "wire [7:0] ui;", *(f"{run.CHIP}{x} {u} (.ui_in(ui), .uo_out(), .uio_in, .uio_out(), .uio_oe(), .ena, .clk, .rst_n);" for x, u in (("", "u_was"), ("_changed", "u_is"))),
            "logic started = 1'b0, settled = 1'b0;", "wire ok = u_was.rst_s_n;", "always_ff @(posedge clk) {started, settled} <= {1'b1, ok};", "always_comb if (!started) assume (!rst_n);", READS if c.reads else "wire undefined = 1'b0;"]
    if sends:                                           # SCK is clk / 2 here, which the RTL can take; so the way is as short as it gets
        bits = [b >> i & 1 for b in sends for i in range(7, -1, -1)]
        ui = [0x80] * 6 + [0x00] * 2 + [x for b in bits for x in (b << 6, b << 6 | 0x20)] + [0] * 64
        text += ["logic [8:0] at = '0;", "always_ff @(posedge clk) at <= at + 9'(at != '1);", "always_comb assume (rst_n == (at >= 9'd1));",
                 f"wire [{3 * len(ui) - 1}:0] sends = {3 * len(ui)}'b{''.join(f'{x >> 5:03b}' for x in reversed(ui))};", "assign ui = {sends[3 * at +: 3], ui_in[4:0]};"]
    else:
        text += ["assign ui = ui_in;"]
    text += [f"`ALWAYS(same_always, {{u_was.{pins.format('u_was')}}} == {{u_is.{pins.format('u_is')}}})", "`ALWAYS(same_seen, undefined || u_was.uo_out[7] == u_is.uo_out[7])"]
    for t in (0, 1):
        ask = "{{{0}.we, {0}.we ? {0}.wdata : 32'd0, {0}.addr}}"
        was, its = (f"{u}.u_core.g_thr[{t}].u_imem" for u in ("u_was", "u_is"))
        text += [f"same_ask_{t}: assert property (@(posedge clk) ({ask.format(was)} == {ask.format(its)}));" if not sends else f"wire differ_{t} = {ask.format(was)} != {ask.format(its)};\nlogic apart_{t} = 1'b0;\nalways_ff @(posedge clk) apart_{t} <= apart_{t} || differ_{t};",
                 f"always_comb assume ({f'apart_{t} || ' if sends else ''}{was}.rdata == {its}.rdata);",
                 f"logic [6:0] ask_{t};\nlogic [31:0] word_{t};\nalways_ff @(posedge clk) {{ask_{t}, word_{t}}} <= {{{was}.we, {was}.addr, {was}.rdata}};",
                 f"logic again_{t} = 1'b0;\nalways_ff @(posedge clk) again_{t} <= started && !{was}.we && !ask_{t}[6] && ask_{t}[5:0] == {was}.addr;",
                 f"always_comb assume (!again_{t} || {was}.rdata == word_{t});"]
    for i, (at, wide, n) in enumerate(CHIP_MEMS):
        text += [f"wire [{n - 1}:0][{wide - 1}:0] was_{i}, is_{i};", f"same_words #(.W({wide}), .N({n})) u_was_{i} (.mem(u_was.{at}mem), .all(was_{i})), u_is_{i} (.mem(u_is.{at}mem), .all(is_{i}));",
                 f"always_comb if (!started) assume (was_{i} == is_{i});"]
    text += [f"always_comb if (!started) assume ({' && '.join(e for r, e in equal.items() if c.loose.get(r) != BEHIND)});"]
    if not sends:
        text += [f"same_reg_{i}: assert property (@(posedge clk) ({c.loose[r] + ' || ' if r in c.loose else ''}{e}));" for i, (r, e) in enumerate(equal.items())]
        text += [f"same_mem_{i}: assert property (@(posedge clk) (was_{i} == is_{i}));" for i in range(len(CHIP_MEMS))]
        text += ["`IF_THEN(was_solo, u_was.u_core.solo, u_was.u_core.race_on)",
                 *(f"`IF_THEN(was_stopped_{t}, !u_was.u_core.g_thr[{t}].go, {{u_was.u_core.g_thr[{t}].pll_n, u_was.u_core.g_thr[{t}].pll_d, u_was.u_core.g_thr[{t}].pll_acc, u_was.u_core.g_thr[{t}].pll_tick}} == '0)" for t in (0, 1)),
                 f"`IF_THEN(was_reset, !settled, {{{', '.join('u_was.' + x for x in RESET)}}} == '0)",
                 READS_SAME if c.reads else ""]
    return "\n".join([*text, "endmodule", "`default_nettype wire", ""])


def compare_chips(job):
    """As compare(), with all of the chip twice."""
    number, file, what, changed, mode, src, keep = job
    sends, more = next((rest for part, *rest in CHIPS[file] if part in what), None) if mode == "bmc" else (None, 0)
    files = [f for f in sorted(os.listdir(src)) if f.startswith(("proto_", "crc_", "do_", "rule_", "thread_")) and f.endswith(".sv") or f == f"{run.CHIP}.v"]
    files.remove("proto_imem.sv")                       # any_program.sv, the same for both
    with tempfile.TemporaryDirectory(prefix="same_") as d:
        twice = []
        for f in files:
            with open(os.path.join(src, f), encoding="utf-8") as s:
                text = s.read()
            with open(os.path.join(d, f), "w", encoding="utf-8") as t:
                t.write(text)
            twice.append(changed if f == file else text)
        names = "|".join(os.path.splitext(f)[0] for f in files)
        twice, n = re.subn(rf"\b({names})\b(?=\s*(#|\(|u_\w+\s*\())", r"\1_changed", re.sub(r"//.*", "", "\n".join(twice)))
        assert n == len(files) + 15, n                  # each module once, and each instance: 3 in the top level, 11 in the core and one in the learner
        for f, text in (("changed.sv", twice), ("same_top.sv", chips(what, sends))):
            with open(os.path.join(d, f), "w", encoding="utf-8") as t:
                t.write(text)
        p = run.Proof("same_top", [*files, "changed.sv", "same_top.sv"], ["any_program.sv"], cover=10 + 16 * len(sends or ()) + more, engine="abc bmc3" if sends else "smtbmc bitwuzla")
        work = os.path.join(keep, re.sub(r"\W+", "_", f"{number}_{file}_{what}")[:120]) if keep else os.path.join(d, "work")
        verdict, detail = run.sby(p, mode, d, work)
        if verdict == "UNKNOWN":                        # a clock more, as above
            p.k = 3
            verdict, detail = run.sby(p, mode, d, work)
        return job, verdict, detail


# Not compared
LATE = "the proof `late` has it, formal/late_props.sv, for all four fields at once"
ALONE = {
    **{("proto_core.sv", f"{x}[t] a clock later: "): LATE for x in ("clocked", "has_crc", "crc_id", "do_id")},
    ("proto_host_spi.sv", "h_pop a clock later: "): "the two do differ: a thread that pushes into a full FIFO just then finds room in the one and not in the other",
    ("proto_imem.sv", "if (AW [!= -> ==] 6)"): "a check of a parameter, and there is no chip with the other value",
    ("proto_imem.sv", "if ([AW != 6 -> !(AW != 6)])"): "the same one",
}


def both(file, src, touched, control=False):
    """The module with the two units side by side.  A control has to fail at an output, so for one the lines about what is inside are left out."""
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
    at, at_is = (", ".join(f".{n}({p if n in u.own else ''}{n})" for n in names) for p in ("", "own_"))
    inputs += [re.sub(r"(\w+)$", r"own_\1", p) for p, n in zip(inputs, names) if n in u.own]
    assert set(u.own) <= set(names), file
    more = re.sub(r"(?m)^ *(`ALWAYS\(same_|`IF_THEN\(same_|same_store:).*$", "", u.more) if control else u.more
    return "\n".join(['`default_nettype none', '`include "sva.svh"', VIEW, f"module same_top {head[1] or ''}(", "    " + ",\n    ".join(inputs), ");",
                      f"{name} u_was ({at});", f"{name}_changed u_is ({at_is});",
                      "logic started = 1'b0, settled = 1'b0;",
                      f"always_ff @(posedge clk) {{started, settled}} <= {{1'b1, {'rst_n' if resets else chr(49) + chr(39) + 'b1'}}};",
                      f"wire ok = {'rst_n' if resets else 'started'};",
                      "always_comb if (!started) assume (!rst_n);" if resets else "",
                      f"always_comb assume (settled || {'!rst_n || ' if resets else ''}({u.given}));",
                      f"`ALWAYS(same_always, {equal(u.always)})", f"`IF_THEN(same_seen, settled, {equal(u.seen)})",
                      *(f"`IF_THEN(same_reg_{r[2:]}, {'settled' if r[2:] in touched else 1} && !({u.unless.get(r[2:], 0)}), {equal([r])})" for r in u.regs if not control), *(f"always_comb assume (!({when}) || own_{n} == {n});" for n, when in u.own.items()), more.replace("UNTOUCHED", "1'b0" if touched & {"wp", "cp", "vp", "rp"} else "1'b1"), "endmodule", "`default_nettype wire", ""])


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
        for f, text in (("changed.sv", changed), ("same_top.sv", both(file, src, touched, mode == "bmc"))):
            with open(os.path.join(d, f), "w", encoding="utf-8") as t:
                t.write(text)
        p = run.Proof("same_top", [file, *u.rtl, "changed.sv", "same_top.sv"], base.props, cover=u.depth, define=base.define[3:], engine="smtbmc bitwuzla")
        work = os.path.join(keep, re.sub(r"\W+", "_", f"{number}_{name}_{what}")[:120]) if keep else os.path.join(d, "work")
        verdict, detail = run.sby(p, mode, d, work)
        if verdict == "UNKNOWN":                            # a clock more, for what is two clocks back
            p.k = 3
            verdict, detail = run.sby(p, mode, d, work)
        return job, verdict, detail


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*", metavar="file", help=", ".join([*UNITS, *CHIPS]))
    ap.add_argument("-k", default="", help="only changes with this text")
    ap.add_argument("-j", type=int, default=max((os.cpu_count() or 3) // 3, 1))
    ap.add_argument("--keep", help="leave logs and traces in this directory")
    a = ap.parse_args()
    if unknown := set(a.files) - {*UNITS, *CHIPS}:
        ap.error(f"not compared: {', '.join(sorted(unknown))}")
    keep, jobs = a.keep and os.path.abspath(a.keep), []
    for file in a.files or [*UNITS, *CHIPS]:
        changes = [(what, text) for _, what, text in mt.mutants(file)]
        for mode, parts in (("prove", [part for f, part in mt.EQUIVALENT if f == file and (f, part) not in ALONE]), ("bmc", [c for c, *_ in CHIPS[file]] if file in CHIPS else UNITS[file].controls)):
            for part in parts:
                hits = [c for c in changes if part in c[0]]
                hits = [c for c in hits if c[0] == part] or hits          # a whole line can be a part of another one, as in mutation_test.py
                if len(hits) != 1:
                    print(f"INVALID: {file}: {part} means {len(hits)} changes")
                    return 2
                jobs += [(len(jobs) + i, file, *hit, mode, mt.SRC, keep) for i, hit in enumerate(hits) if mode == "bmc" or a.k in hit[0]]
    good = bad = 0
    with ThreadPoolExecutor(a.j) as pool:
        for (_, file, what, _, mode, *_), verdict, detail in pool.map(lambda job: (compare_chips if job[1] in CHIPS else compare)(job), jobs):
            ok = verdict == "PASS" if mode == "prove" else verdict == "FAIL" and re.search(r"same_(always|seen)\b", detail)
            good, bad = good + bool(ok), bad + (not ok)
            print(f"{'ok  ' if ok else 'FAIL'} {file}: {what}: {'the same, proven' if ok and mode == 'prove' else 'control, has to differ: ' * (mode == 'bmc') + verdict + ' ' + detail[:300]}", flush=True)
    print(f"{good} passed, {bad} failed")
    if not a.files and not a.k:
        print("\n".join(["not compared:", *(f"    {f}: {part}: {why}" for (f, part), why in ALONE.items())]))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
