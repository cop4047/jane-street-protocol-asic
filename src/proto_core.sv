// The processor: two threads with their program stores and FIFOs, the pins, the shared flags and the signal units.  Instruction set: docs/ISA.md.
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
    logic [3:0]    t_sig_r  [0:1];
    logic [1:0]    t_sig_we, t_bit_we, t_bit_d;
    logic [15:0]   t_sig_d  [0:1];

    // registers of the signal units
    localparam logic [3:0] S_PLL_N = 4'd0, S_PLL_D = 4'd1, S_LEARN = 4'd2, S_ROLES = 4'd3, S_UNIT_N = 4'd4, S_UNIT_D = 4'd5, S_PAIRS = 4'd6,
                           S_HUNT = 4'd7, S_CRCS = 4'd8;
    logic [15:0]   learn_q, pairs, unit_d, hunt_q, crcs;
    logic [7:0]    roles;
    logic [7:0]    unit_n;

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

        // The second time base belongs to its thread: a stopped thread clears it.  Each thread has a read multiplexer of its own, so neither waits.
        logic [15:0]   pll_n, pll_d, pll_acc, sig_q;
        logic          pll_tick, pll_load, pll_half;
        always_ff @(posedge clk)
            if (!run_next[t]) begin
                pll_n <= '0;
                pll_d <= '0;
            end else if (t_sig_we[t]) begin
                if (t_sig_r[t] == S_PLL_N) pll_n <= t_sig_d[t];
                if (t_sig_r[t] == S_PLL_D) pll_d <= t_sig_d[t];
            end
        proto_dpll u_pll (.clk, .rst_n, .clr(!run_next[t]), .en(run[t] && !halted[t]), .n(pll_n), .d(pll_d), .load(pll_load), .half(pll_half),
                          .acc(pll_acc), .tick(pll_tick));
        always_comb
            case (t_sig_r[t])
                S_PLL_N:  sig_q = pll_n;
                S_PLL_D:  sig_q = pll_d;
                S_LEARN:  sig_q = learn_q;
                S_ROLES:  sig_q = {8'd0, roles};
                S_UNIT_N: sig_q = {8'd0, unit_n};
                S_UNIT_D: sig_q = unit_d;
                S_PAIRS:  sig_q = pairs;
                S_HUNT:   sig_q = hunt_q;
                S_CRCS:   sig_q = crcs;
                default:  sig_q = '0;
            endcase

        proto_thread #(.AW(AW)) u_thread (
            .clk, .run(run[t]), .run_next(run_next[t]), .instr(t_instr[t]), .npc,
            .in_lvl, .in_edge, .out_q, .oe_q,
            .out_we(t_out_we[t]), .out_d(t_out_d[t]), .oe_we(t_oe_we[t]), .oe_d(t_oe_d[t]),
            .tx_empty, .tx_data(tx_d), .tx_pop, .rx_full, .rx_data(rx_d), .rx_push,
            .flags, .flag_set(t_set[t]), .flag_clr(t_clr[t]),
            .sig_r(t_sig_r[t]), .sig_we(t_sig_we[t]), .sig_d(t_sig_d[t]), .sig_q, .pll_tick, .pll_load, .pll_half,
            .bit_we(t_bit_we[t]), .bit_d(t_bit_d[t]),
            .pc(t_pc[t]), .halted(halted[t]), .illegal(illegal[t]), .rxovf(rxovf[t]), .overrun(overrun[t]));

        proto_fifo #(.W(8), .AW(FAW)) u_tx (
            .clk, .rst_n, .wr_en(h_push && sel), .wr_data(h_push_d), .rd_en(tx_pop), .rd_data(tx_d),
            .empty(tx_empty), .full(tx_full[t]), .count(t_txl[t]));

        proto_fifo #(.W(8), .AW(FAW)) u_rx (
            .clk, .rst_n, .wr_en(rx_push), .wr_data(rx_d), .rd_en(h_pop && sel), .rd_data(t_rx_d[t]),
            .empty(rx_empty), .full(rx_full), .count(t_rxl[t]));

        assign rx_avail[t] = !rx_empty;
`ifndef SYNTHESIS
        wire [48:0] dbg = {pll_n, pll_d, pll_acc, pll_tick};
        wire        unused_dbg = &{1'b0, dbg};
`else
        wire _unused = &{1'b0, pll_acc};
`endif
    end

    // ------------------------------------------------------------------ signal units shared by the threads; thread 0 wins a conflict
    wire [1:0]  learn_we = {t_sig_we[1] && t_sig_r[1] == S_LEARN, t_sig_we[0] && t_sig_r[0] == S_LEARN};
    wire [1:0]  hunt_we  = {t_sig_we[1] && t_sig_r[1] == S_HUNT, t_sig_we[0] && t_sig_r[0] == S_HUNT};
    wire [15:0] learn_d  = t_sig_d[!learn_we[0]];
    wire [15:0] hunt_d   = t_sig_d[!hunt_we[0]];

    proto_learner u_learner (.clk, .rst_n, .lvl(in_lvl[3:0]), .edg(in_edge[3:0]), .arm(|learn_we && learn_d[0]), .stop(|learn_we && learn_d[1]),
                             .arm_mask(learn_d[7:4]), .result(learn_q), .roles, .pairs, .unit_n, .unit_d);

    logic       hunt_t, hunt_on;            // whose bits the CRC hunter takes in, and whether it does
    logic [3:0] frames, best;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)        {hunt_on, hunt_t} <= '0;
        else if (|hunt_we) {hunt_on, hunt_t} <= hunt_d[4:3];
    crc_hunter u_hunter (.clk, .rst_n, .bit_we(hunt_on && t_bit_we[hunt_t]), .bit_d(t_bit_d[hunt_t]), .start(|hunt_we && hunt_d[0]),
                         .stop(|hunt_we && hunt_d[1]), .arm(|hunt_we && hunt_d[2]), .alive(crcs), .frames);
    always_comb begin                       // of the hypotheses that are left, the one with the longest CRC
        best = '0;
        for (int i = 1; i < 16; i++)
            if (crcs[i]) best = 4'(i);
    end
    wire only = (crcs != '0) && ((crcs & (crcs - 16'd1)) == '0);
    assign hunt_q = {4'd0, frames, 2'd0, only, |crcs, best};
    wire _unused_sig = &{1'b0, learn_d[15:8], learn_d[3:2], hunt_d[15:5]};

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
