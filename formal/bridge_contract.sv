// What a bridge from thread to thread has to keep, whatever is inside: the acceptance criterion for `thread_bridge` of J8, which does not exist yet.
//
// It sits between two proto_fifo: it pops bytes from the FIFO of the sending thread and pushes them into the FIFO that the other thread pulls from.
// The host link pushes into that same FIFO and cannot wait (h_push has no ready), so a byte of the bridge in the same clock would be lost or would
// push out the one of the host.  LATENCY_BYTES is how many bytes the bridge may hold; a bridge without registers has 0.  MAX_STALL is for how many clocks it may
// stand still although it has something to move and may move it.
// a_order says the right thing for a bridge with registers, but it is not inductive alone: the prover has to be told where the bridge keeps the byte, as in bridge_reference.sv.
// This is for the path of the payload.  A bridge that adds headers or a CRC has to keep it for the bytes that it passes on, before it adds any.
`default_nettype none
`include "sva.svh"

module bridge_contract #(
    parameter int LATENCY_BYTES = 0,
    parameter int MAX_STALL     = 0
) (
    input wire       clk, rst_n,
    input wire       src_empty,             // proto_fifo of the sender
    input wire [7:0] src_data,
    input wire       src_pop,
    input wire       dst_full,              // proto_fifo of the receiver
    input wire       dst_push,
    input wire [7:0] dst_data,
    input wire       host_push              // the host link writes into the same FIFO in this clock
);
    localparam int CW = $clog2(LATENCY_BYTES + 2);

    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    always_comb if (!started) assume (!rst_n);
    wire ok = rst_n;
    `IF_THEN(a_pop, src_pop, !src_empty)
    `IF_THEN(a_push, dst_push, !dst_full)
    `IF_THEN(a_host, dst_push, !host_push)

    // what is inside: never less than nothing, never more than it has room for
    logic [CW-1:0] held;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) held <= '0;
        else        held <= held + CW'(src_pop) - CW'(dst_push);
    `ALWAYS(a_held, 32'(held) <= LATENCY_BYTES && 32'(held) + 32'(src_pop) >= 32'(dst_push))

    // any one byte comes out with its value, after exactly those that went in before it
    logic pick;
    any_value u_pick (.Y(pick));
    logic          live;
    logic [7:0]    val;
    logic [CW-1:0] ahead;
    wire           take = src_pop && pick && !live;
    wire           now  = take && held == '0;                    // it goes straight through
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            live  <= 1'b0;
            val   <= '0;
            ahead <= '0;
        end else if (take && !(now && dst_push)) begin
            live  <= 1'b1;
            val   <= src_data;
            ahead <= held - CW'(dst_push);
        end else if (live && dst_push) begin
            if (ahead == '0) live <= 1'b0;
            else             ahead <= ahead - 1'b1;
        end
    `IF_THEN(a_through, now && dst_push, dst_data == src_data)
    `IF_THEN(a_order, live && ahead == '0 && dst_push, dst_data == val)
    `IF_THEN(a_inside, live, ahead < held)

    // a bridge that keeps everything for itself loses nothing, but it is none
    logic [7:0] stall;
    wire        could = (!src_empty || held != '0) && !dst_full && !host_push;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)              stall <= '0;
        else if (dst_push)       stall <= '0;
        else if (could)          stall <= stall + 8'd1;
    `ALWAYS(a_progress, 32'(stall) <= MAX_STALL && (32'(stall) < MAX_STALL || !could || dst_push))

    if (LATENCY_BYTES > 0) begin : g_reg
        `REACH(c_stored, live && ahead == '0 && dst_push && val == 8'hA5)
    end
    `REACH(c_moves, $past(dst_push) && dst_push)
    `REACH(c_waits, !src_empty && dst_full && !dst_push)
    `REACH(c_host, !src_empty && !dst_full && host_push)
endmodule

`default_nettype wire
