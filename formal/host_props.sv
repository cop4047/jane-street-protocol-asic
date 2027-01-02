// proto_host_spi, both directions, from docs/HOST.md; and what proto_core may take for granted of it: core_env.sv assumes that.  The pins and the state of the core are free.
`default_nettype none
`include "sva.svh"

module host_props #(
    parameter int AW  = 6,
    parameter int FAW = 3
) (
    input wire clk, rst_n, h_run_we, h_prog_re, h_prog_we, h_push, h_pop, armed, load, in_data,
    input wire [3:0] cmd,
    input wire       cs_n, cs_edge, h_thr, byte_done,
    input wire [2:0] bitcnt,
    input wire       sck, sck_edge, mosi,
    input wire [1:0] h_run,
    input wire [7:0] h_push_d,
    input wire [31:0] sh,
    input wire [7:0] tx, h_pop_d,
    input wire [1:0] rx_avail, tx_full, halted, illegal, rxovf, overrun,
    input wire [FAW:0]  h_tx_level, h_rx_level,
    input wire [AW-1:0] h_pc, h_addr,
    input wire [3:0]    h_flags,
    input wire [31:0]   h_prog_d, h_prog_q,
    input wire       miso, have_addr,
    input wire [1:0] cnt
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    always_comb if (!started) assume (!rst_n);
    wire ok = 1'b1;                                                  // also in the very first clock: core_env.sv assumes it there
    `IF_THEN(a_reset, !rst_n, !h_run_we && !h_prog_re && !h_prog_we && !h_push && !h_pop)        // else a thread could keep its registers through a reset
    `ALWAYS(a_one, $onehot0({h_run_we, h_prog_re, h_prog_we, h_push, h_pop}))                   // else a thread could start with another word than 0
    `IF_THEN(a_load, load, in_data)                                                          // these two make a_one inductive for pops
    `IF_THEN(a_armed, armed, in_data && cmd == 4'd4)
    // A receiver of its own, from docs/HOST.md: bits at the rising edges of SCK while CS# is low, most significant first; the first byte is the command.
    wire        bit_in = sck_edge && sck && !cs_n;
    logic [2:0] r_n;
    logic       r_end, r_data;                                       // a byte is complete; the command is over
    logic [7:0] r_cmd;
    logic [31:0] r_word;
    wire  [7:0] r_sh = r_word[7:0];
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {r_n, r_end, r_data, r_cmd} <= '0;
        else begin
            r_end <= bit_in && r_n == 3'd7;
            r_n   <= cs_n ? 3'd0 : r_n + 3'(bit_in);
            if (cs_n) r_data <= 1'b0;
            else if (r_end && !r_data) {r_data, r_cmd} <= {1'b1, r_sh};
        end
    always_ff @(posedge clk) if (bit_in) r_word <= {r_word[30:0], mosi};
    always_comb if (!started) assume (r_word == sh);              // neither has a reset; ours may begin as we like
    `ALWAYS(a_receiver, bitcnt == r_n && byte_done == r_end && in_data == r_data && sh == r_word && (!r_data || (cmd == r_cmd[7:4] && h_thr == r_cmd[0])))
    // each byte of `push` is pushed once, as it was sent and for the thread that was named, and so for `run`
    `ALWAYS(a_push, h_push == (r_end && r_data && r_cmd[7:4] == 4'd3) && (!h_push || (h_push_d == r_sh && h_thr == r_cmd[0])))
    `ALWAYS(a_run, h_run_we == (r_end && r_data && r_cmd[7:4] == 4'd5) && (!h_run_we || h_run == r_sh[1:0]))
    // Programs: the first data byte is the address; then words of four bytes, most significant first, and the address counts up.  When a word is read one byte more goes by before it comes.
    wire           prog = r_cmd[7:4] == 4'd1 || r_cmd[7:4] == 4'd2;
    logic          r_have, r_go;
    logic [1:0]    r_b;                                              // byte of the word; for the other commands: bytes since the command
    logic [AW-1:0] r_addr;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)    {r_have, r_go, r_b, r_addr} <= '0;
        else if (cs_n) {r_have, r_go, r_b} <= '0;
        else if (r_end && r_data) begin
            if (prog && !r_have)                               {r_have, r_addr} <= {1'b1, r_sh[AW-1:0]};
            else if (r_cmd[7:4] == 4'd2 && !r_go)              r_go <= 1'b1;
            else begin
                r_b <= r_b + 2'd1;
                if (prog && r_b == 2'd3) r_addr <= r_addr + 1'b1;
            end
        end
    `ALWAYS(a_write, !rst_n || h_prog_we == (r_end && r_data && r_cmd[7:4] == 4'd1 && r_have && r_b == 2'd3))
    `IF_THEN(a_word, h_prog_we, h_addr == r_addr && h_prog_d == r_word && h_thr == r_cmd[0])
    `IF_THEN(a_place, rst_n && r_data && prog, have_addr == r_have && (!r_go || (r_have && r_cmd[7:4] == 4'd2)) && (r_have || cnt == 2'd0) && (r_b == 2'd0 || (r_have && (r_go || r_cmd[7:4] == 4'd1))) && (!r_have || (cnt == ((r_cmd[7:4] == 4'd2 && !r_go) ? 2'd3 : r_b)
                                                                                   && h_addr == r_addr + AW'(r_cmd[7:4] == 4'd2 && r_go && r_b == 2'd3))))
    `IF_THEN(a_count, rst_n && !(r_data && prog), cnt == r_b && !have_addr && !r_have && !r_go && (r_data || r_b == 2'd0))
    // the store needs the address one clock before its word is taken
    `IF_NEXT(a_fetch, rst_n && h_prog_re, !(rst_n && load && r_cmd[7:4] == 4'd2 && r_go) || $past(h_addr) == r_addr)
    `IF_NEXT(a_turn, rst_n && h_prog_we, !(rst_n && load && r_cmd[7:4] == 4'd2))                // and never what the store has at its output behind a write
    `IF_THEN(a_fetching, rst_n && load && r_cmd[7:4] == 4'd2 && r_go, h_prog_re)

    // The transmitter: what each byte to the host has to be, and that all of its bits get there.
    wire [7:0] picture = {rx_avail[1], tx_full[1], halted[1], illegal[1] || rxovf[1] || overrun[1], rx_avail[0], tx_full[0], halted[0], illegal[0] || rxovf[0] || overrun[0]};
    logic [7:0] want;
    always_comb
        case (r_cmd[7:4])
            4'd0:    want = r_b == 2'd0 ? {halted[h_thr], illegal[h_thr], rxovf[h_thr], overrun[h_thr], h_flags} : r_b == 2'd1 ? 8'(h_rx_level) : r_b == 2'd2 ? 8'(h_tx_level) : 8'(h_pc);
            4'd2:    want = r_b == 2'd0 ? h_prog_q[31:24] : r_b == 2'd1 ? h_prog_q[23:16] : r_b == 2'd2 ? h_prog_q[15:8] : h_prog_q[7:0];
            4'd4:    want = rx_avail[h_thr] ? h_pop_d : 8'd0;
            4'd6:    want = r_b == 2'd0 ? 8'h50 : r_b == 2'd1 ? 8'h45 : r_b == 2'd2 ? 8'h04 : 8'h63;
            default: want = picture;
        endcase
    logic [7:0] r_tx;
    logic       r_known, r_claim;                                    // HOST.md leaves two bytes of `read program` open; a byte of the FIFO is on its way
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       {r_tx, r_known, r_claim} <= {8'd0, 1'b1, 1'b0};
        else if (cs_n)    {r_tx, r_known, r_claim} <= {rx_avail != 2'd0, 7'd0, 1'b1, 1'b0};
        else if (cs_edge) {r_tx, r_known} <= {picture, 1'b1};
        else if (load)    {r_tx, r_known, r_claim} <= {want, r_cmd[7:4] != 4'd2 || r_go, r_cmd[7:4] == 4'd4 && rx_avail[h_thr]};
        else if (bit_in)  {r_tx, r_claim} <= {r_tx[6:0], 2'b00};
    `IF_THEN(a_miso, rst_n && r_known, miso == r_tx[7])
    `ALWAYS(a_sent, !rst_n || ((!r_known || tx == r_tx) && armed == r_claim))         // makes it inductive
    // `pop` takes a byte if there is one, when the host clocks out its first bit
    `IF_NEXT(a_loads, rst_n, !rst_n || load == $past(r_end && !cs_n))
    `IF_NEXT(a_arm, rst_n && load && !cs_n, !rst_n || armed == $past(r_cmd[7:4] == 4'd4 && rx_avail[r_cmd[0]]))
    `ALWAYS(a_pop, h_pop == (r_claim && bit_in) && (!h_pop || h_thr == r_cmd[0]))

    // The host gets the byte that it takes out of the FIFO, although it copies it long before.  Assumed: from the clock in which it is copied it stays until it is popped.
    // fifo_props.sv proves that as long as nobody else pops, and nobody does: the bridge between the threads has a FIFO of its own.  One that uses these would have to respect just this time: bridge_contract.sv, host_claim.
    logic       cs_was = 1'b0;
    always_ff @(posedge clk) cs_was <= cs_n;
    `GIVEN(g_edge, !started || !rst_n || cs_edge == (cs_n != cs_was))                               // a_edge in core_env.sv
    logic       pop_was = 1'b0, thr_was = 1'b0, claim_was = 1'b0, rst_was = 1'b0;
    logic [7:0] head_was;
    always_ff @(posedge clk) {pop_was, thr_was, claim_was, rst_was, head_was} <= {h_pop, h_thr, armed || (load && cmd == 4'd4 && rx_avail[h_thr]), rst_n, h_pop_d};
    `GIVEN(g_stays, !(rst_n && rst_was && claim_was && !pop_was && h_thr == thr_was) || (rx_avail[h_thr] && h_pop_d == head_was))
    `IF_THEN(a_apart, rst_n, (!byte_done || (bitcnt == 3'd0 && !armed)) && (!load || (bitcnt <= 3'd1 && !armed && !byte_done && !cs_was)) && !(cs_was && armed && started))      // makes a_copy inductive
    `IF_THEN(a_copy, armed && rst_n, tx == h_pop_d && rx_avail[h_thr])
    `REACH(c_word, load && r_cmd[7:4] == 4'd2 && r_go && r_b == 2'd1)
    `REACH(c_wait, h_pop && $past(armed, 3))
    `REACH(c_run, h_run_we)
    `REACH(c_read, h_prog_re)
    `REACH(c_pop, h_pop)
    `REACH(c_push, h_push)
    `REACH(c_write, h_prog_we)
endmodule

bind proto_host_spi host_props #(.AW(AW), .FAW(FAW)) u_host_props (.*);

`default_nettype wire
