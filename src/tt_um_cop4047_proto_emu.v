// Tiny Tapeout top level (IHP sg13cmos5l, 8x4 tiles).  Host link on ui[5] SCK, ui[6] MOSI, ui[7] CS#, uo[7] MISO; the other
// 20 pins belong to the programs.
`default_nettype none

module tt_um_cop4047_proto_emu (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,       // 1 = output
    input  wire       ena,          // always 1 while the design has power
    input  wire       clk,
    input  wire       rst_n
);
    localparam AW  = 6;             // 64 instructions per thread
    localparam FAW = 3;             // 8 bytes per FIFO

    wire          rst_s_n;
    wire [15:0]   in_lvl, in_edge;
    wire [7:0]    uo;
    wire          h_thr, h_run_we, h_prog_we, h_prog_re, h_push, h_pop;
    wire [1:0]    h_run;
    wire [AW-1:0] h_addr, h_pc;
    wire [31:0]   h_prog_d, h_prog_q;
    wire [7:0]    h_push_d, h_pop_d;
    wire [FAW:0]  h_tx_level, h_rx_level;
    wire [3:0]    h_flags;
    wire [1:0]    run, rx_avail, tx_full, halted, illegal, rxovf, overrun;
    wire          miso;

    proto_rst_sync u_rst (.clk(clk), .arst_n(rst_n), .rst_n(rst_s_n));

    proto_core #(.AW(AW), .FAW(FAW)) u_core (
        .clk(clk), .rst_n(rst_s_n),
        .ui_in(ui_in), .uio_in(uio_in), .uo_out(uo), .uio_out(uio_out), .uio_oe(uio_oe),
        .in_lvl(in_lvl), .in_edge(in_edge),
        .h_thr(h_thr), .h_run_we(h_run_we), .h_run(h_run),
        .h_prog_we(h_prog_we), .h_prog_re(h_prog_re), .h_addr(h_addr), .h_prog_d(h_prog_d), .h_prog_q(h_prog_q),
        .h_push(h_push), .h_push_d(h_push_d), .h_pop(h_pop), .h_pop_d(h_pop_d),
        .h_tx_level(h_tx_level), .h_rx_level(h_rx_level), .h_pc(h_pc), .h_flags(h_flags),
        .run(run), .rx_avail(rx_avail), .tx_full(tx_full), .halted(halted), .illegal(illegal), .rxovf(rxovf), .overrun(overrun));

    proto_host_spi #(.AW(AW), .FAW(FAW)) u_host (
        .clk(clk), .rst_n(rst_s_n),
        .cs_n(in_lvl[7]), .cs_edge(in_edge[7]), .sck(in_lvl[5]), .sck_edge(in_edge[5]), .mosi(in_lvl[6]), .miso(miso),
        .h_thr(h_thr), .h_run_we(h_run_we), .h_run(h_run),
        .h_prog_we(h_prog_we), .h_prog_re(h_prog_re), .h_addr(h_addr), .h_prog_d(h_prog_d), .h_prog_q(h_prog_q),
        .h_push(h_push), .h_push_d(h_push_d), .h_pop(h_pop), .h_pop_d(h_pop_d),
        .h_tx_level(h_tx_level), .h_rx_level(h_rx_level), .h_pc(h_pc), .h_flags(h_flags),
        .rx_avail(rx_avail), .tx_full(tx_full), .halted(halted), .illegal(illegal), .rxovf(rxovf), .overrun(overrun));

    assign uo_out = {miso, uo[6:0]};

    // A program that writes uo7 changes the flip-flop, which it can read back, but not the pin.
    wire _unused = &{ena, uo[7], run, in_edge[15:8], in_edge[6], in_edge[4:0], in_lvl[15:8], in_lvl[4:0], 1'b0};
endmodule

`default_nettype wire
