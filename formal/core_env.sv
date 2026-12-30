// proto_core with any program at all: this replaces proto_imem by a store that returns an arbitrary word in every clock.
// It can do everything that the real one can, so what is proven with it holds for every program and every moment of loading it.
`default_nettype none
`include "sva.svh"

module proto_imem #(
    parameter int AW = 6
) (
    input  wire           clk,
    input  wire           we,
    input  wire  [AW-1:0] waddr,
    input  wire  [31:0]   wdata,
    input  wire  [AW-1:0] raddr,
    output logic [31:0]   rdata
);
    any_value #(.WIDTH(32)) u_word (.Y(rdata));
    wire _unused = &{clk, we, waddr, wdata, raddr, 1'b0};
endmodule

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
    input wire [1:0][AW-1:0] raddr, npc,
    input wire [1:0]    tx_pop, rx_push,
    input wire [1:0]    h_run,
    input wire          h_prog_we,
    input wire [AW-1:0] h_addr,
    input wire [31:0]   h_prog_d, h_prog_q,
    input wire [31:0]   t_instr [0:1],
    input wire [15:0]   in_lvl, in_edge,
    input wire [1:0][7:0]    tx_rd_d, thr_tx_d, thr_rx_d, rx_wr_d,        // both ends of the wires between a thread and its FIFOs
    input wire [1:0]         thr_tx_empty, thr_rx_full,
    input wire [1:0]         mem_we,                                      // the ports of the program stores
    input wire [1:0][AW-1:0] mem_waddr,
    input wire [1:0][31:0]   mem_wdata,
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

    // What proto_host_spi guarantees; host_props.sv proves both.
    always_comb assume (rst_n || !h_run_we);
    always_comb assume (!(h_run_we && h_prog_re));

    `ALWAYS(a_run_next, run_next == (h_run_we ? h_run : run))
    `IF_NEXT(a_run, 1'b1, run == $past(run_next))
    `IF_NEXT(a_edge, 1'b1, in_edge == (in_lvl ^ $past(in_lvl)))
    `ALWAYS(a_prog_q, h_prog_q == t_instr[h_thr])
    `ALWAYS(a_pop_d, h_pop_d == t_rx_d[h_thr])
    // the first clock after a reset, which `IF_NEXT` does not look at: nothing runs, nothing is driven, nothing has happened
    logic rst_was = 1'b0;
    always_ff @(posedge clk) rst_was <= rst_n;
    `IF_THEN(a_reset, !rst_was, run == '0 && in_lvl == '0 && in_edge == '0 && {uio_oe, uio_out, uo_out, flags} == '0 && t_txl[0] == '0 && t_txl[1] == '0 && t_rxl[0] == '0 && t_rxl[1] == '0)

    // an error that a thread reports is seen by the host as an error of this thread
    `ALWAYS(a_errors, halted == thr_halted && illegal == thr_illegal && rxovf == thr_rxovf && overrun == thr_overrun)
    `ALWAYS(a_pc, h_pc == thr_pc[h_thr] && h_flags == flags)

    // the pins, two clocks later, and both threads see the same ones
    logic [15:0] s1, s2;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {s1, s2} <= '0;
        else        {s1, s2} <= {uio_in, ui_in, s1};
    `ALWAYS(a_sync, in_lvl == s2 && sync_s1 == s1)                         // the second half makes the first one inductive
    `ALWAYS(a_see, thr_lvl == {2{in_lvl}} && thr_edge == {2{in_edge}} && thr_flags == {2{flags}} && thr_out_q == {2{uio_out, uo_out}} && thr_oe_q == {2{uio_oe}})

    // A pin changes only if a thread wants it to; if both do, thread 0 wins, separately for level and enable.  Of a flag, setting wins.
    wire [15:0] level = {uio_out, uo_out};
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
        `IF_THEN(a_start, !run[t] && run_next[t], raddr[t] == '0)
        `IF_THEN(a_next, run[t], raddr[t] == npc[t])
        `IF_THEN(a_read, !run[t] && h_prog_re && sel, raddr[t] == h_addr)
        `ALWAYS(a_write, mem_we[t] == (h_prog_we && sel) && mem_waddr[t] == h_addr && mem_wdata[t] == h_prog_d)
        // with this the proofs of the FIFOs and of the threads are about the same bytes
        `ALWAYS(a_bytes, thr_tx_d[t] == tx_rd_d[t] && rx_wr_d[t] == thr_rx_d[t] && t_rx_d[t] == rx_rd_d[t])
        `ALWAYS(a_ports, tx_wr[t] == (h_push && sel) && rx_rd[t] == (h_pop && sel))
        `ALWAYS(a_wants, thr_wants[t] == {t_out_we[t], t_out_d[t], t_oe_we[t], t_oe_d[t], t_set[t], t_clr[t]})
        `ALWAYS(a_thread, thr_run[t] == run[t] && thr_run_next[t] == run_next[t] && thr_instr[t] == t_instr[t])
        `ALWAYS(a_status, thr_tx_empty[t] == (t_txl[t] == '0) && thr_rx_full[t] == (t_rxl[t] == DEPTH))
        `REACH(c_swap, !run[t] && $past(run[t]) && t_txl[t] == DEPTH && t_rxl[t] != '0)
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
    input wire [3:0]  sig_r,                                        // sget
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
    `ALWAYS(a_sget, sig_r == instr[19:16] && (sig_r != 4'd0 || sig_q == n) && (sig_r != 4'd1 || sig_q == d))
    `IF_NEXT(a_n, run_next, n == (($past(sput) && $past(instr[19:16]) == 4'd0) ? $past(val) : $past(n)))
    `IF_NEXT(a_d, run_next, d == (($past(sput) && $past(instr[19:16]) == 4'd1) ? $past(val) : $past(d)))
    `REACH(c_tick, got_tick && en && n == 16'd2 && d == 16'd5)
endmodule

bind proto_core pll_glue_props u_pll_glue0 (
    .clk, .rst_n, .run(run[0]), .run_next(run_next[0]), .halted(halted[0]), .instr(t_instr[0]), .sig_d(t_sig_d[0]),
    .ask_load(g_thr[0].u_thread.pll_load), .ask_half(g_thr[0].u_thread.pll_half), .got_tick(g_thr[0].u_thread.pll_tick),
    .clr(g_thr[0].u_pll.clr), .en(g_thr[0].u_pll.en), .load(g_thr[0].u_pll.load), .half(g_thr[0].u_pll.half), .tick(g_thr[0].u_pll.tick),
    .n(g_thr[0].u_pll.n), .d(g_thr[0].u_pll.d),
    .sig_r(t_sig_r[0]), .sig_q(g_thr[0].u_thread.sig_q));

bind proto_core pll_glue_props u_pll_glue1 (
    .clk, .rst_n, .run(run[1]), .run_next(run_next[1]), .halted(halted[1]), .instr(t_instr[1]), .sig_d(t_sig_d[1]),
    .ask_load(g_thr[1].u_thread.pll_load), .ask_half(g_thr[1].u_thread.pll_half), .got_tick(g_thr[1].u_thread.pll_tick),
    .clr(g_thr[1].u_pll.clr), .en(g_thr[1].u_pll.en), .load(g_thr[1].u_pll.load), .half(g_thr[1].u_pll.half), .tick(g_thr[1].u_pll.tick),
    .n(g_thr[1].u_pll.n), .d(g_thr[1].u_pll.d),
    .sig_r(t_sig_r[1]), .sig_q(g_thr[1].u_thread.sig_q));

bind proto_core core_props #(.AW(AW), .FAW(FAW)) u_core_props (
    .tx_wr_d({g_thr[1].u_tx.wr_data, g_thr[0].u_tx.wr_data}), .raddr({g_thr[1].u_imem.raddr, g_thr[0].u_imem.raddr}), .npc({g_thr[1].u_thread.npc, g_thr[0].u_thread.npc}),
    .tx_pop({g_thr[1].tx_pop, g_thr[0].tx_pop}), .rx_push({g_thr[1].rx_push, g_thr[0].rx_push}),
    .tx_rd_d({g_thr[1].u_tx.rd_data, g_thr[0].u_tx.rd_data}), .thr_tx_d({g_thr[1].u_thread.tx_data, g_thr[0].u_thread.tx_data}),
    .thr_rx_d({g_thr[1].u_thread.rx_data, g_thr[0].u_thread.rx_data}), .rx_wr_d({g_thr[1].u_rx.wr_data, g_thr[0].u_rx.wr_data}),
    .thr_tx_empty({g_thr[1].u_thread.tx_empty, g_thr[0].u_thread.tx_empty}), .thr_rx_full({g_thr[1].u_thread.rx_full, g_thr[0].u_thread.rx_full}),
    .mem_we({g_thr[1].u_imem.we, g_thr[0].u_imem.we}), .mem_waddr({g_thr[1].u_imem.waddr, g_thr[0].u_imem.waddr}),
    .mem_wdata({g_thr[1].u_imem.wdata, g_thr[0].u_imem.wdata}),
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
