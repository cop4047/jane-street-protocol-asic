// The chip: the wires of the top level, and the end of the chain.  proto_core and proto_host_spi are proven each for itself, and each takes something for granted of the other
// (`GIVEN in sva.svh).  Here both are there, with the real reset synchroniser, and all that was taken for granted is an assertion.  Only the program store is still the one of
// core_env.sv, which returns anything; imem_props.sv is about the real one.
// What stays assumed: the pin rst_n is low when the clock begins to run.
`default_nettype none
`include "sva.svh"

module top_props (
    input wire        clk, rst_n, ena,
    input wire [7:0]  ui_in, uio_in, uo_out, uio_out, uio_oe,
    input wire        inner,                                         // the first flip-flop of the reset synchroniser
    // the ports of proto_core and of proto_host_spi, in the same order
    input wire        core_rst_n, host_rst_n,
    input wire [15:0] core_pins,                                     // uio_in, ui_in
    input wire [22:0] core_out,                                      // uio_oe, uio_out, uo_out[6:0]
    input wire [15:0] core_lvl, core_edge,
    input wire [4:0]  host_pins,                                     // cs_n, cs_edge, sck, sck_edge, mosi
    input wire        host_miso,
    input wire [53:0] host_says, core_hears,
    input wire [69:0] core_says, host_hears
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    always_comb if (!started) assume (!rst_n);
    wire ok = 1'b1;

    // the reset acts at once and ends with the second clock edge after the pin went high, for both at the same time
    logic r1 = 1'b0, r2 = 1'b0;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {r2, r1} <= 2'b00;
        else        {r2, r1} <= {r1, 1'b1};
    `ALWAYS(a_reset, core_rst_n == r2 && host_rst_n == r2 && inner == r1)
    `IF_THEN(a_at_once, !rst_n, !core_rst_n && !host_rst_n)

    `ALWAYS(a_in, core_pins == {uio_in, ui_in})
    `ALWAYS(a_out, {uio_oe, uio_out, uo_out[6:0]} == core_out && uo_out[7] == host_miso)
    `ALWAYS(a_spi, host_pins == {core_lvl[7], core_edge[7], core_lvl[5], core_edge[5], core_lvl[6]})          // docs/HOST.md: CS# is ui7, SCK ui5, MOSI ui6
    `ALWAYS(a_commands, core_hears == host_says)
    `ALWAYS(a_answers, host_hears == core_says)

    // what is seen from outside while the chip is in reset: no pin of uio drives, and MISO is 0
    `IF_THEN(a_quiet, started && !rst_n, uio_oe == 8'd0 && uo_out == 8'd0)

    c_out: cover property (@(posedge clk) (started && r2 && uio_oe == 8'h81 && uo_out[6:0] == 7'h2A));
    c_again: cover property (@(posedge clk) (started && r2 && $past(!rst_n, 3)));
endmodule

bind tt_um_cop4047_proto_emu top_props u_top_props (
    .inner(u_rst.s1), .core_rst_n(u_core.rst_n), .host_rst_n(u_host.rst_n), .core_pins({u_core.uio_in, u_core.ui_in}), .core_out({u_core.uio_oe, u_core.uio_out, u_core.uo_out[6:0]}),
    .core_lvl(u_core.in_lvl), .core_edge(u_core.in_edge), .host_pins({u_host.cs_n, u_host.cs_edge, u_host.sck, u_host.sck_edge, u_host.mosi}), .host_miso(u_host.miso),
    .host_says({u_host.h_thr, u_host.h_run_we, u_host.h_run, u_host.h_prog_we, u_host.h_prog_re, u_host.h_addr, u_host.h_prog_d, u_host.h_push, u_host.h_push_d, u_host.h_pop}),
    .core_hears({u_core.h_thr, u_core.h_run_we, u_core.h_run, u_core.h_prog_we, u_core.h_prog_re, u_core.h_addr, u_core.h_prog_d, u_core.h_push, u_core.h_push_d, u_core.h_pop}),
    .core_says({u_core.h_prog_q, u_core.h_pop_d, u_core.h_tx_level, u_core.h_rx_level, u_core.h_pc, u_core.h_flags, u_core.rx_avail, u_core.tx_full, u_core.halted, u_core.illegal,
                u_core.rxovf, u_core.overrun}),
    .host_hears({u_host.h_prog_q, u_host.h_pop_d, u_host.h_tx_level, u_host.h_rx_level, u_host.h_pc, u_host.h_flags, u_host.rx_avail, u_host.tx_full, u_host.halted, u_host.illegal,
                 u_host.rxovf, u_host.overrun}), .*);

`default_nettype wire
