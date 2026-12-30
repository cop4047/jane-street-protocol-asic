// Host link: SPI target, mode 0, MSB first.  It loads the programs, starts and stops the threads and moves the FIFO bytes.
// The commands are in docs/HOST.md.
//
// Everything runs on the core clock: SCK and CS# are ordinary synchronised inputs whose edges are looked for, so there is no second
// clock domain.  MISO moves on after the RISING edge of SCK, a few clocks later because of the synchroniser.  The host samples at
// that very edge, so it always gets the bit from before, and the synchroniser delay may take almost a whole SCK period, not half.
`default_nettype none

module proto_host_spi #(
    parameter int AW  = 6,
    parameter int FAW = 3
) (
    input  wire           clk,
    input  wire           rst_n,
    // synchronised pins
    input  wire           cs_n,
    input  wire           cs_edge,
    input  wire           sck,
    input  wire           sck_edge,
    input  wire           mosi,
    output logic          miso,             // while CS# is high: 1 if a byte is waiting for the host
    // proto_core
    output logic          h_thr,
    output logic          h_run_we,
    output logic [1:0]    h_run,
    output logic          h_prog_we,
    output logic          h_prog_re,
    output logic [AW-1:0] h_addr,
    output logic [31:0]   h_prog_d,
    input  wire  [31:0]   h_prog_q,
    output logic          h_push,
    output logic [7:0]    h_push_d,
    output logic          h_pop,
    input  wire  [7:0]    h_pop_d,
    input  wire  [FAW:0]  h_tx_level,
    input  wire  [FAW:0]  h_rx_level,
    input  wire  [AW-1:0] h_pc,
    input  wire  [3:0]    h_flags,
    input  wire  [1:0]    rx_avail,
    input  wire  [1:0]    tx_full,
    input  wire  [1:0]    halted,
    input  wire  [1:0]    illegal,
    input  wire  [1:0]    rxovf,
    input  wire  [1:0]    overrun
);
    localparam logic [3:0] C_STATUS = 4'd0, C_WPROG = 4'd1, C_RPROG = 4'd2, C_PUSH = 4'd3, C_POP = 4'd4, C_RUN = 4'd5, C_ID = 4'd6;
    localparam logic [31:0] ID = {8'h50, 8'h45, 8'h03, 4'(AW), 4'(FAW)};      // "PE", version, sizes

    logic [2:0]  bitcnt;
    logic [31:0] sh;                        // the last 32 bits received
    logic        byte_done;                 // sh[7:0] has just become a complete byte
    logic        in_data;                   // the command byte is over
    logic        have_addr;
    logic [3:0]  cmd;
    logic [1:0]  cnt;                       // byte of a word, or of a repeating answer
    logic [7:0]  tx;
    logic        armed;                     // tx holds the oldest byte of the FIFO; it leaves the FIFO when the host starts to clock it out

    wire rise     = sck_edge && sck && !cs_n;
    wire data_end = byte_done && in_data;   // a data byte has arrived

    wire [7:0] status = {rx_avail[1], tx_full[1], halted[1], illegal[1] | rxovf[1] | overrun[1],
                         rx_avail[0], tx_full[0], halted[0], illegal[0] | rxovf[0] | overrun[0]};

    // ------------------------------------------------------------------ receiver
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            bitcnt    <= '0;
            byte_done <= 1'b0;
            in_data   <= 1'b0;
            have_addr <= 1'b0;
            cmd       <= C_STATUS;
            h_thr     <= 1'b0;
            cnt       <= '0;
            h_addr    <= '0;
        end else begin
            byte_done <= rise && (bitcnt == 3'd7);
            if (cs_n) begin
                bitcnt    <= '0;
                in_data   <= 1'b0;
                have_addr <= 1'b0;
                cnt       <= '0;
            end else begin
                if (rise) bitcnt <= bitcnt + 3'd1;
                if (byte_done && !in_data) begin
                    in_data <= 1'b1;
                    cmd     <= sh[7:4];
                    h_thr   <= sh[0];
                end
                if (data_end) begin
                    if ((cmd == C_WPROG || cmd == C_RPROG) && !have_addr) begin
                        have_addr <= 1'b1;
                        h_addr    <= sh[AW-1:0];
                        if (cmd == C_RPROG) cnt <= 2'd3;        // a dummy byte follows, while the word is fetched
                    end else begin
                        cnt <= cnt + 2'd1;
                        // A word that is read must be there when its first byte is due, so its address comes one byte early.
                        if (cnt == (cmd == C_RPROG ? 2'd2 : 2'd3)) h_addr <= h_addr + 1'b1;
                    end
                end
            end
        end
    always_ff @(posedge clk)
        if (rise) sh <= {sh[30:0], mosi};

    assign h_prog_d  = sh;
    assign h_prog_we = data_end && cmd == C_WPROG && have_addr && cnt == 2'd3;
    assign h_prog_re = in_data && cmd == C_RPROG && have_addr;
    assign h_push    = data_end && cmd == C_PUSH;
    assign h_push_d  = sh[7:0];
    assign h_run_we  = data_end && cmd == C_RUN;
    assign h_run     = sh[1:0];

    // ------------------------------------------------------------------ transmitter
    // The first answer to a command is chosen in the clock after its byte is complete, when cmd and h_thr are valid.
    logic       load;
    logic [7:0] answer;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) load <= 1'b0;
        else        load <= byte_done && !cs_n;

    always_comb
        case (cmd)
            C_STATUS: case (cnt)
                2'd0:    answer = {halted[h_thr], illegal[h_thr], rxovf[h_thr], overrun[h_thr], h_flags};
                2'd1:    answer = 8'(h_rx_level);
                2'd2:    answer = 8'(h_tx_level);
                default: answer = 8'(h_pc);
            endcase
            C_RPROG:  answer = h_prog_q[{~cnt, 3'd0} +: 8];
            C_POP:    answer = rx_avail[h_thr] ? h_pop_d : 8'd0;
            C_ID:     answer = ID[{~cnt, 3'd0} +: 8];
            default:  answer = status;      // keeps the host informed while it writes
        endcase

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            tx    <= '0;
            armed <= 1'b0;
        end else if (cs_n) begin
            tx    <= {|rx_avail, 7'd0};
            armed <= 1'b0;
        end else if (cs_edge)
            tx    <= status;
        else if (load) begin
            tx    <= answer;
            armed <= (cmd == C_POP) && rx_avail[h_thr];
        end else if (rise) begin
            tx    <= {tx[6:0], 1'b0};
            armed <= 1'b0;
        end
    assign miso  = tx[7];
    assign h_pop = rise && armed;
endmodule

`default_nettype wire
