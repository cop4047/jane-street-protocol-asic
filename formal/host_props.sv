// What proto_core may take for granted of proto_host_spi: core_env.sv assumes it.  The pins and all answers are free.
`default_nettype none
`include "sva.svh"

module host_props (
    input wire clk, rst_n, h_run_we, h_prog_re, h_prog_we, h_push, h_pop, armed, load, in_data,
    input wire [3:0] cmd,
    input wire       cs_n, cs_edge, h_thr, byte_done,
    input wire [2:0] bitcnt,
    input wire       sck, sck_edge, mosi,
    input wire [1:0] h_run,
    input wire [7:0] h_push_d,
    input wire [31:0] sh,
    input wire [7:0] tx, h_pop_d,
    input wire [1:0] rx_avail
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
    logic [7:0] r_cmd, r_sh;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {r_n, r_end, r_data, r_cmd} <= '0;
        else begin
            r_end <= bit_in && r_n == 3'd7;
            r_n   <= cs_n ? 3'd0 : r_n + 3'(bit_in);
            if (cs_n) r_data <= 1'b0;
            else if (r_end && !r_data) {r_data, r_cmd} <= {1'b1, r_sh};
        end
    always_ff @(posedge clk) if (bit_in) r_sh <= {r_sh[6:0], mosi};
    always_comb if (!started) assume (r_sh == sh[7:0]);              // neither has a reset; ours may begin as we like
    `ALWAYS(a_receiver, bitcnt == r_n && byte_done == r_end && in_data == r_data && sh[7:0] == r_sh && (!r_data || (cmd == r_cmd[7:4] && h_thr == r_cmd[0])))
    // each byte of `push` is pushed once, as it was sent and for the thread that was named, and so for `run`
    `ALWAYS(a_push, h_push == (r_end && r_data && r_cmd[7:4] == 4'd3) && (!h_push || (h_push_d == r_sh && h_thr == r_cmd[0])))
    `ALWAYS(a_run, h_run_we == (r_end && r_data && r_cmd[7:4] == 4'd5) && (!h_run_we || h_run == r_sh[1:0]))
    // `pop` takes a byte if there is one, when the host clocks out its first bit
    `IF_NEXT(a_loads, rst_n, !rst_n || load == $past(r_end && !cs_n))
    `IF_NEXT(a_arm, rst_n && load && !cs_n, !rst_n || armed == $past(r_cmd[7:4] == 4'd4 && rx_avail[r_cmd[0]]))
    `ALWAYS(a_pop, h_pop == (armed && bit_in) && (!h_pop || h_thr == r_cmd[0]))

    // The host gets the byte that it takes out of the FIFO, although it copies it long before.  Assumed: from the clock in which it is copied it stays until it is popped.
    // fifo_props.sv proves that as long as nobody else pops, and a bridge of J8 has to respect just this time: bridge_contract.sv, host_claim.
    logic       cs_was = 1'b0;
    always_ff @(posedge clk) cs_was <= cs_n;
    always_comb if (started) assume (!rst_n || cs_edge == (cs_n != cs_was));                        // a_edge in core_env.sv
    logic       pop_was = 1'b0, thr_was = 1'b0, claim_was = 1'b0, rst_was = 1'b0;
    logic [7:0] head_was;
    always_ff @(posedge clk) {pop_was, thr_was, claim_was, rst_was, head_was} <= {h_pop, h_thr, armed || (load && cmd == 4'd4 && rx_avail[h_thr]), rst_n, h_pop_d};
    always_comb if (rst_n && rst_was && claim_was && !pop_was && h_thr == thr_was) assume (rx_avail[h_thr] && h_pop_d == head_was);
    `IF_THEN(a_apart, rst_n, (!byte_done || (bitcnt == 3'd0 && !armed)) && (!load || (bitcnt <= 3'd1 && !armed && !byte_done && !cs_was)) && !(cs_was && armed && started))      // makes a_copy inductive
    `IF_THEN(a_copy, armed && rst_n, tx == h_pop_d && rx_avail[h_thr])
    `REACH(c_wait, h_pop && $past(armed, 3))
    `REACH(c_run, h_run_we)
    `REACH(c_read, h_prog_re)
    `REACH(c_pop, h_pop)
    `REACH(c_push, h_push)
    `REACH(c_write, h_prog_we)
endmodule

bind proto_host_spi host_props u_host_props (.*);

`default_nettype wire
