// What proto_core owes to its threads, its host and its pins.  In these proofs any_program.sv stands for the program store.
`default_nettype none
`include "sva.svh"

// The four byte channels of proto_core, as the outside sees them, and the start of a program.
module core_props #(
    parameter int AW  = 6,
    parameter int FAW = 3
) (
    input wire          clk, rst_n, h_thr, h_run_we, h_prog_re, h_push, h_pop,
    input wire [1:0]    run, run_next, tx_full, rx_avail,
    input wire [FAW:0]  h_tx_level, h_rx_level,
    input wire [FAW:0]  t_txl [0:1], t_rxl [0:1],
    input wire [7:0]    h_push_d, h_pop_d,
    input wire [7:0]    t_rx_d [0:1],
    input wire [1:0][7:0]    tx_wr_d,
    input wire [1:0][AW-1:0] mem_addr, npc,
    input wire [1:0]    tx_pop, rx_push,
    input wire          race_on, solo, do_tx,                                   // section 7: the pins have the names of their roles, uo6 belongs to the data objects,
    input wire [1:0]    drain, kill,                                      // a thread is held, and it starts again
    input wire [1:0][63:0] rule,
    input wire [15:0]   out_q,
    input wire [1:0]    h_run,
    input wire          h_prog_we,
    input wire [AW-1:0] h_addr,
    input wire [31:0]   h_prog_d, h_prog_q,
    input wire [31:0]   t_instr [0:1],
    input wire [15:0]   in_lvl, in_edge,
    input wire [1:0][7:0]    tx_rd_d, thr_tx_d, thr_rx_d, rx_wr_d,        // both ends of the wires between a thread and its FIFOs
    input wire [1:0]         thr_tx_empty, thr_rx_full, thr_tx_pop, thr_rx_push, tx_rd, rx_wr,
    input wire [1:0]         mem_we,                                      // the ports of the program stores
    input wire [1:0][31:0]   mem_wdata, mem_rdata,
    input wire [7:0]    ui_in, uio_in, uo_out, uio_out, uio_oe,           // the pins, and what each thread wants of them
    input wire [15:0]   sync_s1,
    input wire [15:0]   t_out_we [0:1], t_out_d [0:1],
    input wire [7:0]    t_oe_we [0:1], t_oe_d [0:1],
    input wire [3:0]    t_set [0:1], t_clr [0:1],
    input wire [3:0]    flags, h_flags,
    input wire [1:0]    halted, illegal, rxovf, overrun,
    input wire [1:0][55:0]   thr_wants,                                   // out_we, out_d, oe_we, oe_d, flag_set, flag_clr
    input wire [1:0]    thr_run, thr_run_next, tx_wr, rx_rd,
    input wire [1:0][7:0]    rx_rd_d,
    input wire [1:0][31:0]   thr_instr,
    input wire [1:0]    thr_halted, thr_illegal, thr_rxovf, thr_overrun,  // the other end of the same wires
    input wire [AW-1:0] h_pc,
    input wire [1:0][AW-1:0] thr_pc,
    input wire [1:0][15:0]   thr_lvl, thr_edge, thr_out_q,
    input wire [1:0][7:0]    thr_oe_q,
    input wire [1:0][3:0]    thr_flags
);
    localparam logic [FAW:0] DEPTH = (FAW+1)'(1 << FAW);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    // What proto_host_spi guarantees; host_props.sv proves both, and top_props.sv that it is this host.
    `GIVEN(g_no_run, rst_n || !h_run_we)
    `GIVEN(g_no_prog, !(h_run_we && (h_prog_re || h_prog_we)))

    `ALWAYS(a_run_next, run_next == (h_run_we ? h_run : run))
    `IF_NEXT(a_run, 1'b1, run == $past(run_next))
    `IF_NEXT(a_edge, 1'b1, in_edge == (in_lvl ^ $past(in_lvl)))
    `ALWAYS(a_prog_q, h_prog_q == t_instr[h_thr])
    `ALWAYS(a_pop_d, h_pop_d == t_rx_d[h_thr])
    // the first clock after a reset, which `IF_NEXT` does not look at: nothing runs, nothing is driven, nothing has happened
    logic rst_was = 1'b0;
    always_ff @(posedge clk) rst_was <= rst_n;
    `IF_THEN(a_reset, !rst_was, run == '0 && in_lvl == '0 && in_edge == '0 && {uio_oe, uio_out, uo_out, flags} == '0 && t_txl[0] == '0 && t_txl[1] == '0 && t_rxl[0] == '0 && t_rxl[1] == '0
                                   && {halted, illegal, rxovf, overrun} == '0)
    // and until the host sends its first `run` no thread has run, so there is nothing to pop.  formal/same.py needs both
    logic ran;
    always_ff @(posedge clk or negedge rst_n) if (!rst_n) ran <= 1'b0; else ran <= ran || h_run_we;
    `IF_THEN(a_fresh, !ran, run == '0 && rx_avail == '0)

    // an error that a thread reports is seen by the host as an error of this thread
    `ALWAYS(a_errors, halted == thr_halted && illegal == thr_illegal && rxovf == thr_rxovf && overrun == thr_overrun)
    `ALWAYS(a_pc, h_pc == thr_pc[h_thr] && h_flags == flags)

    // the pins, two clocks later, and both threads see the same ones
    logic [15:0] s1, s2;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {s1, s2} <= '0;
        else        {s1, s2} <= {uio_in, ui_in, s1};
    `ALWAYS(a_sync, in_lvl == s2 && sync_s1 == s1)                         // the second half makes the first one inductive
    `ALWAYS(a_see, thr_flags == {2{flags}} && thr_out_q == {2{out_q}} && thr_oe_q == {2{uio_oe}})
    for (genvar t = 0; t < 2; t++) begin : g_see
        logic [3:0] lvl4, edg4;
        named_pins u_names (.lvl(in_lvl[3:0]), .edg(in_edge[3:0]), .rule(rule[t]), .n_lvl(lvl4), .n_edg(edg4));
        wire named = race_on && !(solo && t == 1);                        // section 8: "Thread 1 sees the plain pins, not those of the roles"
        `ALWAYS(a_names, thr_lvl[t] == {in_lvl[15:4], named ? lvl4 : in_lvl[3:0]} && thr_edge[t] == {in_edge[15:4], named ? edg4 : in_edge[3:0]})
    end
    // Not simply the register of the programs: uo6 during a race, and uo3 to uo0 during one with a bridge, where they go by the rule of thread 1
    logic [3:0] sent;
    role_pins u_sent (.data(out_q[0]), .clock(out_q[1]), .frame(out_q[2]), .rule(rule[1]), .pins(sent));
    `ALWAYS(a_uo, {uio_out, uo_out} == {out_q[15:7], race_on ? do_tx : out_q[6], out_q[5:4], (race_on && solo) ? sent : out_q[3:0]})

    // A pin changes only if a thread wants it to; if both do, thread 0 wins, separately for level and enable.  Of a flag, setting wins.
    wire [15:0] level = out_q;
    for (genvar i = 0; i < 16; i++) begin : g_pin
        `IF_NEXT(a_first, t_out_we[0][i], level[i] == $past(t_out_d[0][i]))
        `IF_NEXT(a_second, !t_out_we[0][i] && t_out_we[1][i], level[i] == $past(t_out_d[1][i]))
        `IF_NEXT(a_alone, !t_out_we[0][i] && !t_out_we[1][i], $stable(level[i]))
    end
    for (genvar i = 0; i < 8; i++) begin : g_oe
        `IF_NEXT(a_first, t_oe_we[0][i], uio_oe[i] == $past(t_oe_d[0][i]))
        `IF_NEXT(a_second, !t_oe_we[0][i] && t_oe_we[1][i], uio_oe[i] == $past(t_oe_d[1][i]))
        `IF_NEXT(a_alone, !t_oe_we[0][i] && !t_oe_we[1][i], $stable(uio_oe[i]))
    end
    for (genvar i = 0; i < 4; i++) begin : g_flag
        `IF_NEXT(a_set, t_set[0][i] || t_set[1][i], flags[i])
        `IF_NEXT(a_clr, !t_set[0][i] && !t_set[1][i] && (t_clr[0][i] || t_clr[1][i]), !flags[i])
        `IF_NEXT(a_alone, !t_set[0][i] && !t_set[1][i] && !t_clr[0][i] && !t_clr[1][i], $stable(flags[i]))
    end
    `REACH(c_both, t_out_we[0][3] && t_out_we[1][3] && t_out_d[0][3] != t_out_d[1][3])

    for (genvar t = 0; t < 2; t++) begin : g
        wire sel = (h_thr == 1'(t));
        // the host sees the true state, so a host that asks first loses nothing
        `IF_THEN(a_levels, sel, h_tx_level == t_txl[t] && h_rx_level == t_rxl[t])
        `ALWAYS(a_tx_full, tx_full[t] == (t_txl[t] == DEPTH))
        `ALWAYS(a_rx_avail, rx_avail[t] == (t_rxl[t] != '0))
        `IF_THEN(a_push_d, h_push && sel, tx_wr_d[t] == h_push_d)
        // Every change of a level has one of these four reasons.  Stopping, loading and starting a thread is none of them, so bytes that wait survive a change of the protocol.
        `IF_NEXT(a_tx_level, 1'b1, t_txl[t] == $past(t_txl[t]) + (FAW+1)'($past(h_push && sel && !tx_full[t])) - (FAW+1)'($past(tx_pop[t])))
        `IF_NEXT(a_rx_level, 1'b1, t_rxl[t] == $past(t_rxl[t]) + (FAW+1)'($past(rx_push[t])) - (FAW+1)'($past(h_pop && sel && rx_avail[t])))
        `IF_THEN(a_stopped, !run[t], !tx_pop[t] && !rx_push[t])
        // the store delivers word 0 for the first clock of a thread, and then what the thread asks for
        `IF_THEN(a_start, !run[t] && run_next[t], mem_addr[t] == '0 && !mem_we[t])
        `IF_THEN(a_next, run[t] && !kill[t], mem_addr[t] == npc[t] && !mem_we[t])
        `IF_THEN(a_again, run[t] && kill[t], mem_addr[t] == '0 && !mem_we[t])
        `IF_THEN(a_read, !run[t] && h_prog_re && !h_prog_we && sel, mem_addr[t] == h_addr && !mem_we[t])
        `ALWAYS(a_write, mem_we[t] == (h_prog_we && sel && !run[t]) && mem_wdata[t] == h_prog_d)
        `IF_THEN(a_where, mem_we[t], mem_addr[t] == h_addr)
        `IF_NEXT(a_behind, mem_we[t], !run[t])                            // so no thread takes what a store has at its output behind a write; the host link does not either: a_turn in host_props.sv
        // The store of this file returns any word, so nothing else would notice if a thread got the program of the other one.  What a store returns: imem_props.sv
        `ALWAYS(a_store, t_instr[t] == mem_rdata[t])
        // with this the proofs of the FIFOs and of the threads are about the same bytes
        `ALWAYS(a_bytes, thr_tx_d[t] == tx_rd_d[t] && rx_wr_d[t] == thr_rx_d[t] && t_rx_d[t] == rx_rd_d[t])
        `ALWAYS(a_ports, tx_wr[t] == (h_push && sel) && rx_rd[t] == (h_pop && sel))
        `ALWAYS(a_strobes, thr_tx_pop[t] == tx_rd[t] && thr_rx_push[t] == rx_wr[t] && tx_rd[t] == tx_pop[t] && rx_wr[t] == rx_push[t])
        `ALWAYS(a_wants, thr_wants[t] == {t_out_we[t], t_out_d[t], t_oe_we[t], t_oe_d[t], t_set[t], t_clr[t]})
        `ALWAYS(a_thread, thr_run[t] == (run[t] && !drain[t]) && thr_run_next[t] == (run_next[t] && !kill[t]) && thr_instr[t] == t_instr[t])
        `ALWAYS(a_status, thr_tx_empty[t] == (t_txl[t] == '0) && thr_rx_full[t] == (t_rxl[t] == DEPTH))
        `REACH(c_swap, !run[t] && $past(run[t]) && t_txl[t] == DEPTH && t_rxl[t] != '0)
    end
endmodule

// "During a race the pins have the names of their roles": ui0 is the first data pin, ui1 the clock, ui2 the frame signal, ui3 the other data pins; several pins of a role are
// joined by OR, and an edge of any of them counts.  The inversions of the rule are on ui0 and ui1.  Here each pin asks what it is, one after the other.
module named_pins (
    input wire [3:0]    lvl, edg,
    input wire [63:0]   rule,                                             // word 2, 7:0: 1 clock, 2 data, 3 frame; word 3: 14 clock inverted, 15 data inverted
    output logic [3:0]  n_lvl, n_edg
);
    logic had;                                                            // a data pin was there already
    always_comb begin
        {n_lvl, n_edg, had} = '0;
        for (int p = 0; p < 4; p++)
            case ({rule[33 + 2*p], rule[32 + 2*p]})
                2'd1:    begin n_lvl[1] |= lvl[p]; n_edg[1] |= edg[p]; end
                2'd3:    begin n_lvl[2] |= lvl[p]; n_edg[2] |= edg[p]; end
                2'd2:    begin
                             if (had) begin n_lvl[3] |= lvl[p]; n_edg[3] |= edg[p]; end
                             else     begin n_lvl[0] |= lvl[p]; n_edg[0] |= edg[p]; end
                             had = 1'b1;
                         end
                default: ;
            endcase
        n_lvl[0] ^= rule[63];
        n_lvl[1] ^= rule[62];
    end
endmodule

// The other direction, section 8: "the program drives data on uo0, a clock on uo1, a frame signal on uo2.  The inversions of the rule are applied.  A second data pin repeats the first
// one, or is its inverse if the rule is differential.  A pin without a role is 0."
module role_pins (
    input wire          data, clock, frame,
    input wire [63:0]   rule,
    output logic [3:0]  pins
);
    logic had;
    always_comb begin
        {pins, had} = '0;
        for (int p = 0; p < 4; p++)
            case ({rule[33 + 2*p], rule[32 + 2*p]})
                2'd1:    pins[p] = rule[62] ? !clock : clock;
                2'd3:    pins[p] = frame;
                2'd2:    begin
                             pins[p] = rule[63] ? !data : data;
                             if (had && rule[41:40] == 2'd2) pins[p] = !pins[p];
                             had = 1'b1;
                         end
                default: ;
            endcase
    end
endmodule

// How proto_core connects a thread with its proto_dpll.  timer_props.sv proves what the thread asks for and does with the ticks, dpll_props.sv what the
// time base makes of its inputs; this is the wire between the two, and the registers of n and d.
module pll_glue_props (
    input wire        clk, rst_n, run, run_next, halted,
    input wire [31:0] instr,
    input wire [15:0] sig_d,                                        // the operand, if it is a register: handshake_props.sv proves that it is
    input wire        ask_load, ask_half, got_tick,                 // the ports of the thread
    input wire        clr, en, load, half, tick,                    // the ports of proto_dpll
    input wire [15:0] n, d,
    input wire [4:0]  sig_r,                                        // sget
    input wire [15:0] sig_q
);
    logic started = 1'b0, run_was = 1'b0;
    always_ff @(posedge clk) begin
        started <= 1'b1;
        run_was <= run_next;
    end
    wire ok = rst_n;
    wire        sput = run && !halted && instr[31:27] == 5'b11001;
    wire [15:0] val  = instr[24] ? instr[15:0] : sig_d;
    `ALWAYS(a_ports, clr == !run_next && en == (run && !halted) && load == ask_load && half == ask_half && got_tick == tick)
    `IF_THEN(a_clear, started && !run_was, n == '0 && d == '0)          // also in the first clock after a reset
    wire [4:0]  number = {instr[25], instr[19:16]};
    `ALWAYS(a_sget, sig_r == number && (number != 5'd0 || sig_q == n) && (number != 5'd1 || sig_q == d))
    `IF_NEXT(a_n, run_next, n == (($past(sput) && $past(number) == 5'd0) ? $past(val) : $past(n)))
    `IF_NEXT(a_d, run_next, d == (($past(sput) && $past(number) == 5'd1) ? $past(val) : $past(d)))
    `REACH(c_tick, got_tick && en && n == 16'd2 && d == 16'd5)
endmodule

// The dictionary, the race and the data objects: from docs/ISA.md, section 7, what a program reads and writes, and the wires between the three units.  What each of them does
// with it: dict_props.sv, race_props.sv, stream_props.sv.
module race_glue_props (
    input wire             clk, rst_n, race_on,
    input wire [1:0]       run, go, halted,                         // go: and not held by the race
    input wire [1:0][31:0] instr,
    input wire [1:0][15:0] operand,
    input wire [3:0]       in_edge,
    input wire [15:0]      learn_q,                                 // of the learner
    input wire [7:0]       roles, unit_n,
    input wire [15:0]      unit_d,
    input wire [1:0][63:0] rule,
    // the ports: r_ proto_race, d_ rule_dict, s_ do_stream
    input wire [1:0]       r_run, r_we, r_clocked, r_has_crc, r_push,
    input wire             r_edg, r_ln_done, r_ln_ok,
    input wire [1:0][15:0] r_d,
    input wire [1:0][1:0]  r_crc_id,
    input wire [1:0]       d_we,
    input wire [1:0][3:0]  d_a,
    input wire [1:0][15:0] d_wd,
    input wire [35:0]      d_verdict,                               // unit_n, unit_d, line
    input wire [1:0]       s_push,
    input wire [1:0][7:0]  s_push_d, s_do_id,
    input wire [1:0][1:0]  s_mode,
    input wire             s_baud_we,
    input wire [7:0]       s_baud_d,
    // both ends of all other wires between the three
    input wire [39:0]      race_out, dict_stream_in,
    input wire [13:0]      stream_out, race_in,
    input wire [7:0]       valid_out, valid_in,
    input wire [5:0]       slot_out, slot_in,
    input wire [215:0]     unit_says, core_hears                    // the outputs that leave the three units, and the wires on which proto_core listens to them
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    logic [1:0][4:0] number;
    logic [1:0]      sput;
    for (genvar t = 0; t < 2; t++) begin : g
        assign sput[t]   = go[t] && !halted[t] && instr[t][31:27] == 5'b11001;
        assign number[t] = {instr[t][25], instr[t][19:16]};
        `ALWAYS(a_race, r_we[t] == (sput[t] && number[t] == 5'd9) && (!r_we[t] || r_d[t] == operand[t]))
        `ALWAYS(a_do, s_push[t] == (sput[t] && number[t] == 5'd10) && r_push[t] == s_push[t] && (!s_push[t] || s_push_d[t] == operand[t][7:0]))
        `ALWAYS(a_dict, d_we[t] == (sput[t] && number[t][4:2] == 3'b100 && !race_on) && (!d_we[t] || d_wd[t] == operand[t]))
        `IF_THEN(a_place, number[t][4], d_a[t] == number[t][3:0])
        // word 1: 15:8 DO_ID; word 2: 9:8 mode; word 3: 12 there is a CRC, 11:10 the polynomial of its hypothesis
        `ALWAYS(a_rule, s_do_id[t] == rule[t][31:24] && s_mode[t] == rule[t][41:40] && r_clocked[t] == (rule[t][41:40] == 2'd1) && r_has_crc[t] == rule[t][60] && r_crc_id[t] == rule[t][59:58])
    end
    wire [1:0] to_baud = {2{!race_on}} & sput & {number[1] == 5'd11, number[0] == 5'd11};
    `ALWAYS(a_baud, s_baud_we == (to_baud != '0) && (!s_baud_we || s_baud_d == (to_baud[0] ? operand[0][7:0] : operand[1][7:0])))
    // The verdict of the learner.  "Not taken: one that is not credible, one with a line code, and a clocked one without a frame signal"
    logic frame;
    always_comb begin
        frame = 1'b0;
        for (int p = 0; p < 4; p++) if (2'(roles >> 2*p) == 2'd3) frame = 1'b1;
    end
    `ALWAYS(a_verdict, r_ln_done == learn_q[15] && r_ln_ok == (learn_q[8] && learn_q[3:2] == 2'd0 && !(learn_q[1:0] == 2'd1 && !frame)) && d_verdict == {unit_n, unit_d, learn_q[3:0], roles})
    `ALWAYS(a_wires, r_run == run && r_edg == (in_edge != '0) && race_out == dict_stream_in && stream_out == race_in && valid_out == valid_in && slot_out == slot_in)
    `ALWAYS(a_heard, unit_says == core_hears)
`ifdef IN_JOINT
    always_comb assume (!rst_n || !learn_q[8] || unit_d != '0);               // the only thing that `joint` takes from outside: learner_props.sv, a_told
`endif
    `REACH(c_both, race_on && sput == 2'b11 && number[0] == 5'd10 && number[1] == 5'd9)
    `REACH(c_late, race_on && sput[0] && number[0] == 5'd16)
endmodule

bind proto_core race_glue_props u_race_glue (
    .clk, .rst_n, .race_on, .run, .go(run & ~drain), .halted, .instr({t_instr[1], t_instr[0]}), .operand({g_thr[1].u_thread.sig_d, g_thr[0].u_thread.sig_d}),
    .in_edge(in_edge[3:0]), .learn_q(u_learner.result), .roles(u_learner.roles), .unit_n(u_learner.unit_n), .unit_d(u_learner.unit_d), .rule(u_dict.rule),
    .r_run(u_race.run), .r_we(u_race.we), .r_clocked(u_race.clocked), .r_has_crc(u_race.has_crc), .r_push(u_race.push), .r_edg(u_race.edg), .r_ln_done(u_race.ln_done),
    .r_ln_ok(u_race.ln_ok), .r_d(u_race.d), .r_crc_id(u_race.crc_id),
    .d_we(u_dict.we), .d_a(u_dict.a), .d_wd(u_dict.wd), .d_verdict({u_dict.unit_n, u_dict.unit_d, u_dict.line}),
    .s_push(u_stream.push), .s_push_d(u_stream.push_d), .s_do_id(u_stream.do_id), .s_mode(u_stream.mode), .s_baud_we(u_stream.baud_we), .s_baud_d(u_stream.baud_d),
    .race_out({u_race.on, u_race.off, u_race.slot, u_race.leader, u_race.lead, u_race.drain, u_race.bad, u_race.good, u_race.works, u_race.strip, u_race.win, u_race.trip, u_race.clear,
               u_race.install, u_race.flip, 9'd0}),
    .dict_stream_in({u_stream.on, u_stream.off, u_stream.slot, u_stream.leader, u_stream.lead, u_stream.drain, u_stream.bad, u_stream.good, u_stream.works, u_stream.strip, u_stream.win,
                     u_stream.trip, u_stream.clear, u_dict.install, u_dict.flip, 9'd0}),
    .stream_out({u_stream.level, u_stream.cut, u_stream.drained}), .race_in({u_race.level, u_race.cut, u_race.drained}), .valid_out(u_dict.valid), .valid_in(u_race.valid),
    .slot_out(u_race.slot), .slot_in(u_dict.slot),
    .unit_says({u_stream.tx, u_race.ln_arm, u_race.on, u_race.drain, u_race.kill, u_race.q, u_dict.q, u_dict.rule, u_race.solo, u_stream.now}),
    .core_hears({do_tx, ln_arm, race_on, drain, kill, race_q, rule_q, rule, solo, now}));

// The bridge between the threads, section 8: which instructions reach it, and that it hears of lane 0 what the race and the data objects are told.  What it does: thread_bridge_props.sv.
module bridge_glue_props (
    input wire             clk, rst_n, race_on, solo,
    input wire [1:0]       run, go, halted,
    input wire [1:0][31:0] instr,
    input wire [1:0][15:0] operand,
    input wire             b_clr, b_we, b_on, b_push, b_re,
    input wire [8:0]       b_wd,
    input wire [8:0]       race_says, bridge_hears,                 // off, good, bad, crc_len, lead, win, trip, clear
    input wire [20:0]      bridge_says, core_hears                  // q, level
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    logic [1:0] sput, sget;                                         // of register 12; both take one clock
    always_comb
        for (int t = 0; t < 2; t++) begin
            sput[t] = go[t] && !halted[t] && instr[t][31:27] == 5'b11001 && {instr[t][25], instr[t][19:16]} == 5'd12;
            sget[t] = go[t] && !halted[t] && instr[t][31:27] == 5'b11000 && {instr[t][25], instr[t][19:16]} == 5'd12;
        end
    wire received = go[0] && !halted[0] && instr[0][31:27] == 5'b11001 && {instr[0][25], instr[0][19:16]} == 5'd10;       // `do` of thread 0
    `ALWAYS(a_stop, b_clr == !(run[0] && run[1]))                    // "Stopping either thread empties the bridge"
    `ALWAYS(a_write, b_we == (sput[0] && !race_on) && (!b_we || b_wd == operand[0][8:0]))                                 // thread 1 writes nothing; "ignored during a race"
    `ALWAYS(a_race, b_on == (race_on && solo) && b_push == received && (!b_push || b_wd[7:0] == operand[0][7:0]))
    `ALWAYS(a_take, b_re == sget[1])                                 // thread 0 reads the level and takes nothing
    `ALWAYS(a_wires, race_says == bridge_hears && bridge_says == core_hears)
    `REACH(c_both, b_we && b_re)
    `REACH(c_object, b_on && b_push && b_re)
endmodule

bind proto_core bridge_glue_props u_bridge_glue (
    .clk, .rst_n, .race_on, .solo, .run, .go(run & ~drain), .halted, .instr({t_instr[1], t_instr[0]}), .operand({g_thr[1].u_thread.sig_d, g_thr[0].u_thread.sig_d}),
    .b_clr(u_bridge.clr), .b_we(u_bridge.we), .b_on(u_bridge.on), .b_push(u_bridge.push), .b_re(u_bridge.re), .b_wd(u_bridge.wd),
    .race_says({u_race.off, u_race.good[0], u_race.bad[0], u_race.crc_len[0], u_race.lead[0], u_race.win[0], u_race.trip[0], u_race.clear[0]}),
    .bridge_hears({u_bridge.off, u_bridge.good, u_bridge.bad, u_bridge.crc_len, u_bridge.lead, u_bridge.win, u_bridge.trip, u_bridge.clear}),
    .bridge_says({u_bridge.q, u_bridge.level}), .core_hears({bridge_q, bridge_n}));

// The learner and the CRC hunter exist once and belong to both threads.  From docs/ISA.md, section 6: what a program reads and writes with sget and sput, and what the
// two units see.  What they make of it is another matter: learner_props.sv, and for the hunter only the lockstep tests.
module unit_glue_props (
    input wire             clk, rst_n,
    input wire [1:0]       run, halted,                             // run: and not held by the race
    input wire [1:0][31:0] instr,
    input wire [1:0][15:0] operand, got,                            // of sput; what sget delivers
    input wire [15:0]      in_lvl, in_edge,
    // the ports of proto_learner
    input wire [3:0]       l_lvl, l_edg, l_mask,
    input wire             l_arm, l_stop,
    input wire [15:0]      l_result, l_pairs, l_unit_d,
    input wire [7:0]       l_roles, l_unit_n,
    // the ports of crc_hunter, and of the threads that deliver its bits
    input wire             h_bit_we, h_bit_d, h_start, h_stop, h_arm,
    input wire [15:0]      h_alive,
    input wire [3:0]       h_frames,
    input wire [1:0]       bit_we, bit_d,
    input wire             hunt_on, hunt_t,                         // where the RTL keeps the two
    input wire             ln_arm,                                  // the race asks the learner, and then it wins against both threads
    input wire [1:0][15:0] race_q, rule_q,                          // race_glue_props
    input wire [15:0]      bridge_q, now,                           // bridge_glue_props; the clock of the data objects
    input wire [4:0]       bridge_n,
    input wire [12:0]      resets                                   // of every unit that has one
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    a_resets: assert property (@(posedge clk) resets == {13{rst_n}});        // the proofs of the units begin with a reset, so each of them has to get it

    logic [1:0] to_learn, to_hunt;
    always_comb
        for (int t = 0; t < 2; t++) begin
            to_learn[t] = run[t] && !halted[t] && instr[t][31:27] == 5'b11001 && {instr[t][25], instr[t][19:16]} == 5'd2;
            to_hunt[t]  = run[t] && !halted[t] && instr[t][31:27] == 5'b11001 && {instr[t][25], instr[t][19:16]} == 5'd7;
        end
    wire [15:0] learn = to_learn[0] ? operand[0] : to_learn[1] ? operand[1] : 16'd0;        // thread 0 wins
    wire [15:0] hunt  = to_hunt[0]  ? operand[0] : to_hunt[1]  ? operand[1] : 16'd0;
    `ALWAYS(a_learn, l_arm == (learn[0] || ln_arm) && l_stop == (learn[1] && !ln_arm) && (!l_arm || l_mask == (ln_arm ? 4'd0 : learn[7:4])))
    `ALWAYS(a_pins, l_lvl == in_lvl[3:0] && l_edg == in_edge[3:0])
    `ALWAYS(a_hunt, h_start == hunt[0] && h_stop == hunt[1] && h_arm == hunt[2])

    logic on, who;                                                  // each write of `hunt` sets both anew; off after a reset
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)        {on, who} <= '0;
        else if (|to_hunt) {on, who} <= hunt[4:3];
    `ALWAYS(a_whose, hunt_on == on && hunt_t == who)                // makes a_bits inductive
    `ALWAYS(a_bits, h_bit_we == (on && bit_we[who]) && (!h_bit_we || h_bit_d == bit_d[who]))

    // the best hypothesis is the last one that is left, and it is the only one if there is none below it either
    logic [3:0] best;
    logic [4:0] left;
    always_comb begin
        best = '0;
        left = '0;
        for (int i = 0; i < 16; i++) begin
            if (h_alive[i]) best = 4'(i);
            left = left + 5'(h_alive[i]);
        end
    end
    for (genvar t = 0; t < 2; t++) begin : g
        logic [15:0] want;
        always_comb
            case ({instr[t][25], instr[t][19:16]})
                5'd2:    want = l_result;
                5'd3:    want = {8'd0, l_roles};
                5'd4:    want = {8'd0, l_unit_n};
                5'd5:    want = l_unit_d;
                5'd6:    want = l_pairs;
                5'd7:    want = {4'd0, h_frames, 2'd0, left == 5'd1, left != '0, best};
                5'd8:    want = h_alive;
                5'd9:    want = race_q[t];
                5'd12:   want = t == 0 ? {11'd0, bridge_n} : bridge_q;            // thread 0 reads how many words are in it
                5'd13:   want = now;
                default: want = instr[t][25] ? rule_q[t] : 16'd0;
            endcase
        `IF_THEN(a_sget, instr[t][25] || instr[t][19:16] > 4'd1, got[t] == want)     // 0 and 1: pll_glue_props
    end
    `REACH(c_conflict, &to_learn && operand[0][1:0] == 2'd2 && operand[1][1:0] == 2'd1)
    `REACH(c_other, h_bit_we && who && bit_we[0] && bit_d[0] != bit_d[1])
    `REACH(c_mute, bit_we[1] && on && !who && !h_bit_we)
endmodule

bind proto_core unit_glue_props u_unit_glue (
    .clk, .rst_n, .run(run & ~drain), .halted, .ln_arm, .race_q, .rule_q, .bridge_q, .bridge_n, .now, .instr({t_instr[1], t_instr[0]}), .operand({g_thr[1].u_thread.sig_d, g_thr[0].u_thread.sig_d}),
    .got({g_thr[1].u_thread.sig_q, g_thr[0].u_thread.sig_q}), .in_lvl, .in_edge,
    .l_lvl(u_learner.lvl), .l_edg(u_learner.edg), .l_mask(u_learner.arm_mask), .l_arm(u_learner.arm), .l_stop(u_learner.stop),
    .l_result(u_learner.result), .l_pairs(u_learner.pairs), .l_unit_d(u_learner.unit_d), .l_roles(u_learner.roles), .l_unit_n(u_learner.unit_n),
    .h_bit_we(u_hunter.bit_we), .h_bit_d(u_hunter.bit_d), .h_start(u_hunter.start), .h_stop(u_hunter.stop), .h_arm(u_hunter.arm),
    .h_alive(u_hunter.alive), .h_frames(u_hunter.frames),
    .bit_we({g_thr[1].u_thread.bit_we, g_thr[0].u_thread.bit_we}), .bit_d({g_thr[1].u_thread.bit_d, g_thr[0].u_thread.bit_d}), .hunt_on, .hunt_t,
    .resets({u_bridge.rst_n, u_dict.rst_n, u_race.rst_n, u_stream.rst_n, u_sync.rst_n, u_learner.rst_n, u_hunter.rst_n, g_thr[1].u_pll.rst_n, g_thr[0].u_pll.rst_n, g_thr[1].u_tx.rst_n, g_thr[0].u_tx.rst_n, g_thr[1].u_rx.rst_n, g_thr[0].u_rx.rst_n}));

bind proto_core pll_glue_props u_pll_glue0 (
    .clk, .rst_n, .run(run[0] && !drain[0]), .run_next(run_next[0] && !kill[0]), .halted(halted[0]), .instr(t_instr[0]), .sig_d(g_thr[0].u_thread.sig_d),
    .ask_load(g_thr[0].u_thread.pll_load), .ask_half(g_thr[0].u_thread.pll_half), .got_tick(g_thr[0].u_thread.pll_tick),
    .clr(g_thr[0].u_pll.clr), .en(g_thr[0].u_pll.en), .load(g_thr[0].u_pll.load), .half(g_thr[0].u_pll.half), .tick(g_thr[0].u_pll.tick),
    .n(g_thr[0].u_pll.n), .d(g_thr[0].u_pll.d),
    .sig_r(t_sig_r[0]), .sig_q(g_thr[0].u_thread.sig_q));

bind proto_core pll_glue_props u_pll_glue1 (
    .clk, .rst_n, .run(run[1] && !drain[1]), .run_next(run_next[1] && !kill[1]), .halted(halted[1]), .instr(t_instr[1]), .sig_d(g_thr[1].u_thread.sig_d),
    .ask_load(g_thr[1].u_thread.pll_load), .ask_half(g_thr[1].u_thread.pll_half), .got_tick(g_thr[1].u_thread.pll_tick),
    .clr(g_thr[1].u_pll.clr), .en(g_thr[1].u_pll.en), .load(g_thr[1].u_pll.load), .half(g_thr[1].u_pll.half), .tick(g_thr[1].u_pll.tick),
    .n(g_thr[1].u_pll.n), .d(g_thr[1].u_pll.d),
    .sig_r(t_sig_r[1]), .sig_q(g_thr[1].u_thread.sig_q));

bind proto_core core_props #(.AW(AW), .FAW(FAW)) u_core_props (
    .tx_wr_d({g_thr[1].u_tx.wr_data, g_thr[0].u_tx.wr_data}), .mem_addr({g_thr[1].u_imem.addr, g_thr[0].u_imem.addr}), .npc({g_thr[1].u_thread.npc, g_thr[0].u_thread.npc}),
    .tx_pop({g_thr[1].tx_pop, g_thr[0].tx_pop}), .rx_push({g_thr[1].rx_push, g_thr[0].rx_push}),
    .tx_rd_d({g_thr[1].u_tx.rd_data, g_thr[0].u_tx.rd_data}), .thr_tx_d({g_thr[1].u_thread.tx_data, g_thr[0].u_thread.tx_data}),
    .thr_rx_d({g_thr[1].u_thread.rx_data, g_thr[0].u_thread.rx_data}), .rx_wr_d({g_thr[1].u_rx.wr_data, g_thr[0].u_rx.wr_data}),
    .thr_tx_pop({g_thr[1].u_thread.tx_pop, g_thr[0].u_thread.tx_pop}), .thr_rx_push({g_thr[1].u_thread.rx_push, g_thr[0].u_thread.rx_push}),
    .tx_rd({g_thr[1].u_tx.rd_en, g_thr[0].u_tx.rd_en}), .rx_wr({g_thr[1].u_rx.wr_en, g_thr[0].u_rx.wr_en}),
    .thr_tx_empty({g_thr[1].u_thread.tx_empty, g_thr[0].u_thread.tx_empty}), .thr_rx_full({g_thr[1].u_thread.rx_full, g_thr[0].u_thread.rx_full}),
    .mem_we({g_thr[1].u_imem.we, g_thr[0].u_imem.we}),
    .mem_wdata({g_thr[1].u_imem.wdata, g_thr[0].u_imem.wdata}), .mem_rdata({g_thr[1].u_imem.rdata, g_thr[0].u_imem.rdata}),
    .thr_halted({g_thr[1].u_thread.halted, g_thr[0].u_thread.halted}), .thr_illegal({g_thr[1].u_thread.illegal, g_thr[0].u_thread.illegal}),
    .thr_rxovf({g_thr[1].u_thread.rxovf, g_thr[0].u_thread.rxovf}), .thr_overrun({g_thr[1].u_thread.overrun, g_thr[0].u_thread.overrun}),
    .thr_pc({g_thr[1].u_thread.pc, g_thr[0].u_thread.pc}), .thr_lvl({g_thr[1].u_thread.in_lvl, g_thr[0].u_thread.in_lvl}),
    .thr_edge({g_thr[1].u_thread.in_edge, g_thr[0].u_thread.in_edge}), .thr_flags({g_thr[1].u_thread.flags, g_thr[0].u_thread.flags}),
    .thr_out_q({g_thr[1].u_thread.out_q, g_thr[0].u_thread.out_q}), .thr_oe_q({g_thr[1].u_thread.oe_q, g_thr[0].u_thread.oe_q}),
    .thr_run({g_thr[1].u_thread.run, g_thr[0].u_thread.run}), .thr_run_next({g_thr[1].u_thread.run_next, g_thr[0].u_thread.run_next}),
    .thr_instr({g_thr[1].u_thread.instr, g_thr[0].u_thread.instr}), .tx_wr({g_thr[1].u_tx.wr_en, g_thr[0].u_tx.wr_en}),
    .rx_rd({g_thr[1].u_rx.rd_en, g_thr[0].u_rx.rd_en}), .rx_rd_d({g_thr[1].u_rx.rd_data, g_thr[0].u_rx.rd_data}),
    .thr_wants({g_thr[1].u_thread.out_we, g_thr[1].u_thread.out_d, g_thr[1].u_thread.oe_we, g_thr[1].u_thread.oe_d, g_thr[1].u_thread.flag_set, g_thr[1].u_thread.flag_clr,
                g_thr[0].u_thread.out_we, g_thr[0].u_thread.out_d, g_thr[0].u_thread.oe_we, g_thr[0].u_thread.oe_d, g_thr[0].u_thread.flag_set, g_thr[0].u_thread.flag_clr}),
    .sync_s1(u_sync.s1), .*);

`default_nettype wire
