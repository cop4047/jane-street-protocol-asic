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
    input wire [1:0][31:0]   mem_wdata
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
        `ALWAYS(a_bytes, thr_tx_d[t] == tx_rd_d[t] && rx_wr_d[t] == thr_rx_d[t])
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
    .sig_r(t_sig_r[0]), .sig_q(g_thr[0].sig_q));

bind proto_core pll_glue_props u_pll_glue1 (
    .clk, .rst_n, .run(run[1]), .run_next(run_next[1]), .halted(halted[1]), .instr(t_instr[1]), .sig_d(t_sig_d[1]),
    .ask_load(g_thr[1].u_thread.pll_load), .ask_half(g_thr[1].u_thread.pll_half), .got_tick(g_thr[1].u_thread.pll_tick),
    .clr(g_thr[1].u_pll.clr), .en(g_thr[1].u_pll.en), .load(g_thr[1].u_pll.load), .half(g_thr[1].u_pll.half), .tick(g_thr[1].u_pll.tick),
    .n(g_thr[1].u_pll.n), .d(g_thr[1].u_pll.d),
    .sig_r(t_sig_r[1]), .sig_q(g_thr[1].sig_q));

bind proto_core core_props #(.AW(AW), .FAW(FAW)) u_core_props (
    .tx_wr_d({g_thr[1].u_tx.wr_data, g_thr[0].u_tx.wr_data}), .raddr({g_thr[1].raddr, g_thr[0].raddr}), .npc({g_thr[1].npc, g_thr[0].npc}),
    .tx_pop({g_thr[1].tx_pop, g_thr[0].tx_pop}), .rx_push({g_thr[1].rx_push, g_thr[0].rx_push}),
    .tx_rd_d({g_thr[1].u_tx.rd_data, g_thr[0].u_tx.rd_data}), .thr_tx_d({g_thr[1].u_thread.tx_data, g_thr[0].u_thread.tx_data}),
    .thr_rx_d({g_thr[1].u_thread.rx_data, g_thr[0].u_thread.rx_data}), .rx_wr_d({g_thr[1].u_rx.wr_data, g_thr[0].u_rx.wr_data}),
    .thr_tx_empty({g_thr[1].u_thread.tx_empty, g_thr[0].u_thread.tx_empty}), .thr_rx_full({g_thr[1].u_thread.rx_full, g_thr[0].u_thread.rx_full}),
    .mem_we({g_thr[1].u_imem.we, g_thr[0].u_imem.we}), .mem_waddr({g_thr[1].u_imem.waddr, g_thr[0].u_imem.waddr}),
    .mem_wdata({g_thr[1].u_imem.wdata, g_thr[0].u_imem.wdata}), .*);

`default_nettype wire
