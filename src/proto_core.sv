// The processor: two threads with their program stores and FIFOs, the pins and the shared flags.  Instruction set: docs/ISA.md.
// The host side is a parallel port; src/proto_host_spi.sv drives it from the pins.
`default_nettype none

module proto_core #(
    parameter int AW  = 6,                  // log2 of the instructions per thread, up to 8
    parameter int FAW = 3                   // log2 of the bytes per FIFO, up to 7
) (
    input  wire           clk,
    input  wire           rst_n,            // released in step with clk
    // pins
    input  wire  [7:0]    ui_in,
    input  wire  [7:0]    uio_in,
    output logic [7:0]    uo_out,
    output logic [7:0]    uio_out,
    output logic [7:0]    uio_oe,
    output logic [15:0]   in_lvl,           // synchronised inputs, and which of them have changed
    output logic [15:0]   in_edge,
    // host: h_thr selects the thread for everything but h_run
    input  wire           h_thr,
    input  wire           h_run_we,
    input  wire  [1:0]    h_run,
    input  wire           h_prog_we,
    input  wire           h_prog_re,        // h_prog_q is the word at h_addr two clocks later, if the thread is not running
    input  wire  [AW-1:0] h_addr,
    input  wire  [31:0]   h_prog_d,
    output logic [31:0]   h_prog_q,
    input  wire           h_push,
    input  wire  [7:0]    h_push_d,
    input  wire           h_pop,
    output logic [7:0]    h_pop_d,          // oldest byte, valid if its FIFO is not empty
    output logic [FAW:0]  h_tx_level,       // of the selected thread
    output logic [FAW:0]  h_rx_level,
    output logic [AW-1:0] h_pc,
    output logic [3:0]    h_flags,
    // status, one bit per thread
    output logic [1:0]    run,
    output logic [1:0]    rx_avail,
    output logic [1:0]    tx_full,
    output logic [1:0]    halted,
    output logic [1:0]    illegal,
    output logic [1:0]    rxovf,
    output logic [1:0]    overrun
);
    // ------------------------------------------------------------------ inputs
    logic [15:0] s3;
    proto_sync2 #(.W(16)) u_sync (.clk, .rst_n, .d({uio_in, ui_in}), .q(in_lvl));
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) s3 <= '0;
        else        s3 <= in_lvl;
    assign in_edge = in_lvl ^ s3;

    // ------------------------------------------------------------------ run bits
    wire [1:0] run_next = h_run_we ? h_run : run;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) run <= 2'b00;
        else        run <= run_next;

    // ------------------------------------------------------------------ threads
    logic [15:0]   out_q;
    logic [7:0]    oe_q;
    logic [3:0]    flags;
    logic [15:0]   t_out_we [0:1], t_out_d [0:1];
    logic [7:0]    t_oe_we  [0:1], t_oe_d  [0:1];
    logic [3:0]    t_set    [0:1], t_clr   [0:1];
    logic [31:0]   t_instr  [0:1];
    logic [AW-1:0] t_pc     [0:1];
    logic [7:0]    t_rx_d   [0:1];
    logic [FAW:0]  t_txl    [0:1], t_rxl   [0:1];

    for (genvar t = 0; t < 2; t++) begin : g_thr
        wire           sel = (h_thr == 1'(t));
        logic [AW-1:0] npc, raddr;
        logic [7:0]    tx_d, rx_d;
        logic          tx_empty, tx_pop, rx_push, rx_full, rx_empty;

        // While a thread stands still its store reads word 0, so that it can start in the very clock its run bit becomes 1.
        always_comb
            if (run[t])                raddr = npc;
            else if (h_prog_re && sel) raddr = h_addr;
            else                       raddr = '0;

        proto_imem #(.AW(AW)) u_imem (.clk, .we(h_prog_we && sel), .waddr(h_addr), .wdata(h_prog_d), .raddr, .rdata(t_instr[t]));

        proto_thread #(.AW(AW)) u_thread (
            .clk, .run(run[t]), .run_next(run_next[t]), .instr(t_instr[t]), .npc,
            .in_lvl, .in_edge, .out_q, .oe_q,
            .out_we(t_out_we[t]), .out_d(t_out_d[t]), .oe_we(t_oe_we[t]), .oe_d(t_oe_d[t]),
            .tx_empty, .tx_data(tx_d), .tx_pop, .rx_full, .rx_data(rx_d), .rx_push,
            .flags, .flag_set(t_set[t]), .flag_clr(t_clr[t]),
            .pc(t_pc[t]), .halted(halted[t]), .illegal(illegal[t]), .rxovf(rxovf[t]), .overrun(overrun[t]));

        proto_fifo #(.W(8), .AW(FAW)) u_tx (
            .clk, .rst_n, .wr_en(h_push && sel), .wr_data(h_push_d), .rd_en(tx_pop), .rd_data(tx_d),
            .empty(tx_empty), .full(tx_full[t]), .count(t_txl[t]));

        proto_fifo #(.W(8), .AW(FAW)) u_rx (
            .clk, .rst_n, .wr_en(rx_push), .wr_data(rx_d), .rd_en(h_pop && sel), .rd_data(t_rx_d[t]),
            .empty(rx_empty), .full(rx_full), .count(t_rxl[t]));

        assign rx_avail[t] = !rx_empty;
    end

    // ------------------------------------------------------------------ output pins and flags; thread 0 wins a conflict
    wire [15:0] out_we = t_out_we[0] | t_out_we[1];
    wire [15:0] out_d  = (t_out_we[0] & t_out_d[0]) | (~t_out_we[0] & t_out_d[1]);
    wire [7:0]  oe_we  = t_oe_we[0] | t_oe_we[1];
    wire [7:0]  oe_d   = (t_oe_we[0] & t_oe_d[0]) | (~t_oe_we[0] & t_oe_d[1]);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            out_q <= '0;
            oe_q  <= '0;
            flags <= '0;
        end else begin
            out_q <= (out_q & ~out_we) | (out_d & out_we);
            oe_q  <= (oe_q & ~oe_we) | (oe_d & oe_we);
            flags <= (flags & ~(t_clr[0] | t_clr[1])) | t_set[0] | t_set[1];
        end

    assign uo_out  = out_q[7:0];
    assign uio_out = out_q[15:8];
    assign uio_oe  = oe_q;

    // ------------------------------------------------------------------ host side
    assign h_prog_q   = t_instr[h_thr];
    assign h_pop_d    = t_rx_d[h_thr];
    assign h_tx_level = t_txl[h_thr];
    assign h_rx_level = t_rxl[h_thr];
    assign h_pc       = t_pc[h_thr];
    assign h_flags    = flags;
endmodule

`default_nettype wire
