// What a bridge has to keep that moves bytes from the FIFO of one thread to that of the other, whatever is inside.  NOT the one on the chip: src/thread_bridge.sv has a FIFO of its own,
// for the reasons that this contract shows, and its proof is thread_bridge_props.sv.
//
// It sits between two proto_fifo: it pops bytes from the FIFO of the sending thread and pushes them into the FIFO that the other thread pulls from.
// The host link pushes into that same FIFO and cannot wait (h_push has no ready), so a byte of the bridge in the same clock would be lost or would
// push out the one of the host.  At the other end the host link pops from the FIFO that the bridge reads, and it does so in two steps: it copies the oldest byte, and
// takes it out of the FIFO only when SCK moves on, many clocks later.  If the bridge popped in between, both would have that byte, and the next one would be thrown away.
// `host_claim` is this time, in proto_host_spi:  (load && cmd == C_POP && rx_avail[h_thr]) || armed,  for the FIFO that h_thr selects.  LATENCY_BYTES is how many bytes the bridge may hold; a bridge without registers has 0.  MAX_STALL is for how many clocks it may
// leave a byte where it is although it could take it, or give it away.
// a_order says the right thing for a bridge with registers, but it is not inductive alone: the prover has to be told where the bridge keeps the byte, as in bridge_reference.sv.
// Two things that it allows.  A full bridge need not take a byte in the clock in which it gives one away: that halves its rate, but else dst_full has to reach src_pop within one clock.
// And it cannot promise that a byte of the host finds room: the host asks for the level, the bridge fills the last place, and then the host pushes.  While a bridge feeds a FIFO the
// host must not push into it, or the bridge has to keep places free for it.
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
    input wire       host_claim,            // the host link has copied the oldest byte of the sender's FIFO, or does so now, and has not popped it yet
    input wire       host_push,             // the host link writes into the same FIFO in this clock
    input wire [7:0] host_data,
    input wire       host_pop,
    input wire       src_rd,                // the ports of the two FIFOs themselves: the bridge shares them with the host link
    input wire       dst_wr,
    input wire [7:0] dst_wr_data
);
    localparam int CW = $clog2(LATENCY_BYTES + 2);

    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    always_comb if (!started) assume (!rst_n);
    wire ok = rst_n;
    `IF_THEN(a_pop, src_pop, !src_empty)
    `IF_THEN(a_claim, src_pop, !host_claim && !host_pop)
    `IF_THEN(a_push, dst_push, !dst_full)
    `IF_THEN(a_host, dst_push, !host_push)

    // each FIFO moves a byte for one of the two, and for nobody else, and the byte is the right one
    `ALWAYS(a_src, src_rd == (src_pop || host_pop))
    `ALWAYS(a_dst, dst_wr == (dst_push || host_push))
    `IF_THEN(a_dst_data, dst_wr, dst_wr_data == (host_push ? host_data : dst_data))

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

    // A bridge that keeps everything for itself loses nothing, but it is none.  Its two sides are judged apart: it has to take a byte when it has room, and to give one away when it
    // can.  If both were one condition, a bridge that takes a byte only while the other side is free could wait for ever: the two may never be ready in the same clock.
    logic [31:0] idle_in, idle_out;         // as wide as MAX_STALL, else a large limit would never be reached
    wire         free = !dst_full && !host_push;
    wire         can_take = !src_empty && !host_claim && (LATENCY_BYTES > 0 ? 32'(held) < LATENCY_BYTES : free);
    wire         can_give = held != '0 && free;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {idle_in, idle_out} <= '0;
        else begin
            idle_in  <= src_pop ? '0 : idle_in + 32'(can_take);
            idle_out <= dst_push ? '0 : idle_out + 32'(can_give);
        end
    `ALWAYS(a_progress, idle_in <= MAX_STALL && (idle_in < MAX_STALL || !can_take || src_pop))
    `ALWAYS(a_delivery, idle_out <= MAX_STALL && (idle_out < MAX_STALL || !can_give || dst_push))

    if (LATENCY_BYTES > 0) begin : g_reg
        `REACH(c_stored, live && ahead == '0 && dst_push && val == 8'hA5)
    end
    if (LATENCY_BYTES == 0) begin : g_wire
        `REACH(c_through, now && dst_push && src_data == 8'hA5)
    end
    `REACH(c_moves, $past(dst_push) && dst_push)
    `REACH(c_waits, !src_empty && dst_full && !dst_push)
    `REACH(c_claim, !src_empty && !dst_full && !host_push && host_claim)
    `REACH(c_host, !src_empty && !dst_full && host_push)
endmodule

`default_nettype wire
