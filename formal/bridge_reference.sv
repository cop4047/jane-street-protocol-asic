// NOT part of the chip.  The two smallest bridges that keep bridge_contract.sv, between two real proto_fifo, and seven wrong ones.
// It shows that the contract can be met, and that it is strong enough: from a register of one thread to a register of the other no byte is lost.
//   REG 0  moves a byte from FIFO to FIFO in one clock     1  has a register in between, as a bridge needs that changes the bytes
//   BUG 0  none     1  does not make way for the host     2  does not look at dst_full     3  pops one clock before it pushes, without a register
//       4  stops for ever after 15 clocks     5  takes a byte that the host link has already copied
//       6  spoils the bytes of the host     7  REG 1: takes a byte only while the other side is free
`default_nettype none
`include "sva.svh"

module bridge_reference #(
    parameter int AW  = 3,
    parameter int REG = 0,
    parameter int BUG = 0
) (
    input wire       clk, rst_n,
    input wire       a_push,                // thread A: push, which waits while a_full
    input wire [7:0] a_data,
    input wire       b_pop,                 // thread B: pull, which waits while b_empty
    input wire       host_copy, host_next,  // the host link reads what A sends as well: it copies the oldest byte, and pops it later
    input wire       host_push,             // the host pushes for thread B as well
    input wire [7:0] host_data
);
    logic        s_empty, a_full, b_empty, d_full, late, r_valid;
    logic [7:0]  s_data, b_data, r_data, out_d;
    logic [AW:0] s_count, d_count;
    logic [3:0]  age;

    // the host link, as proto_host_spi does it: from `copy` to `h_pop` the byte is spoken for
    logic       armed;
    logic [7:0] h_byte;
    wire        copy  = host_copy && !armed && !s_empty;
    wire        h_pop = host_next && armed;
    wire        claim = copy || armed;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {armed, h_byte} <= '0;
        else begin
            armed <= copy || (armed && !h_pop);
            if (copy) h_byte <= s_data;
        end

    wire has  = !s_empty && (!claim || BUG == 5);
    wire may  = (!d_full || BUG == 2) && (!host_push || BUG == 1) && !(BUG == 4 && age == 4'd15);
    wire push = (BUG == 3) ? late && !d_full && !host_push : REG != 0 ? r_valid && may : has && may;
    wire move = (BUG == 3) ? has && may : REG != 0 ? has && (!r_valid || push) && (BUG != 7 || may) : push;
    assign out_d = REG != 0 ? r_data : s_data;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {late, r_valid, r_data, age} <= '0;
        else begin
            late <= move;
            if (move) r_data <= s_data;
            if (REG != 0) r_valid <= move || (r_valid && !push);
            if (age != 4'd15) age <= age + 4'd1;
        end

    wire       d_wr   = push || host_push;
    wire [7:0] d_data = (host_push && BUG != 6) ? host_data : out_d;
    proto_fifo #(.W(8), .AW(AW)) u_src (.clk, .rst_n, .wr_en(a_push), .wr_data(a_data), .rd_en(move || h_pop), .rd_data(s_data),
                                        .empty(s_empty), .full(a_full), .count(s_count));
    proto_fifo #(.W(8), .AW(AW)) u_dst (.clk, .rst_n, .wr_en(d_wr), .wr_data(d_data), .rd_en(b_pop), .rd_data(b_data),
                                        .empty(b_empty), .full(d_full), .count(d_count));
    bridge_contract #(.LATENCY_BYTES(REG), .MAX_STALL(0)) u_contract (.clk, .rst_n, .src_empty(s_empty), .src_data(s_data), .src_pop(move), .dst_full(d_full),
                                                                        .dst_push(push), .dst_data(out_d), .host_claim(claim), .host_push, .host_data, .host_pop(h_pop),
                                                                        .src_rd(u_src.rd_en), .dst_wr(u_dst.wr_en), .dst_wr_data(u_dst.wr_data));

    // ------------------------------------------------------------------ end to end: any one byte that A pushes, through both FIFOs, or to the host
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    logic pick;
    any_value u_pick (.Y(pick));
    logic        in_s, in_r, in_d;          // where it is
    logic [7:0]  val;
    logic [AW:0] ahead;                     // in that FIFO
    wire         b_rd = b_pop && !b_empty;
    wire         left = in_s && move && ahead == '0;             // it leaves the first FIFO
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            {in_s, in_r, in_d} <= '0;
            val                <= '0;
            ahead              <= '0;
        end else if (!in_s && !in_r && !in_d) begin
            if (a_push && !a_full && pick) begin
                in_s  <= 1'b1;
                val   <= a_data;
                ahead <= s_count - (AW+1)'(move || h_pop);
            end
        end else if (left && REG != 0) begin
            in_s <= 1'b0;
            in_r <= 1'b1;
        end else if (left || (in_r && push)) begin
            {in_s, in_r} <= '0;
            in_d         <= 1'b1;
            ahead        <= d_count - (AW+1)'(b_rd);
        end else if ((in_s && (move || h_pop)) || (in_d && b_rd)) begin
            if (ahead == '0) {in_s, in_d} <= '0;           // B has it, or the host
            else             ahead <= ahead - 1'b1;
        end

    wire [AW-1:0] s_slot = u_src.rp[AW-1:0] + ahead[AW-1:0];
    wire [AW-1:0] d_slot = u_dst.rp[AW-1:0] + ahead[AW-1:0];
    `IF_THEN(a_arrives, in_d && ahead == '0, !b_empty && b_data == val)
    `IF_THEN(a_host, armed, !s_empty && h_byte == s_data)          // the byte that the host pops is the one it has copied
    `ALWAYS(a_where, $onehot0({in_s, in_r, in_d}))
    `IF_THEN(a_in_s, in_s, ahead < s_count && u_src.mem[s_slot] == val)
    `IF_THEN(a_in_r, in_r, r_valid && r_data == val)
    `IF_THEN(a_in_d, in_d, ahead < d_count && u_dst.mem[d_slot] == val)
    // where this bridge keeps the byte of the contract
    `ALWAYS(a_held, 32'(u_contract.held) == 32'(r_valid))
    `IF_THEN(a_stored, u_contract.live, r_valid && r_data == u_contract.val)

    `REACH(c_host, h_pop && in_s && ahead == '0)
    `REACH(c_across, in_d && ahead == '0 && b_rd)
    `REACH(c_behind, in_s && a_full && d_full)
endmodule

`default_nettype wire
