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
    input wire [1:0]    tx_pop, rx_push
);
    localparam logic [FAW:0] DEPTH = (FAW+1)'(1 << FAW);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    // What proto_host_spi guarantees; host_props.sv proves both.
    always_comb assume (rst_n || !h_run_we);
    always_comb assume (!(h_run_we && h_prog_re));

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
        `REACH(c_swap, !run[t] && $past(run[t]) && t_txl[t] == DEPTH && t_rxl[t] != '0)
    end
endmodule

bind proto_core core_props #(.AW(AW), .FAW(FAW)) u_core_props (
    .tx_wr_d({g_thr[1].u_tx.wr_data, g_thr[0].u_tx.wr_data}), .raddr({g_thr[1].raddr, g_thr[0].raddr}), .npc({g_thr[1].npc, g_thr[0].npc}),
    .tx_pop({g_thr[1].tx_pop, g_thr[0].tx_pop}), .rx_push({g_thr[1].rx_push, g_thr[0].rx_push}), .*);

`default_nettype wire
