// do_stream: how long does a thread stand still when its lane has lost the lead?  docs/ISA.md, section 7: "Its thread waits until its last frame is out".
//
// That is what it costs that nothing good is thrown away when the protocol changes: until then the lane tries no other rule.  stream_props.sv says that the wait ends with the last frame (a_drains) and how long one frame is (a_ends).  This
// says how long all of it is, from the clock behind the loss to the last clock of the last stop bit:
//
//   310 bits of uo6 and 4 clocks    if the other lane was not waiting itself.  At worst a frame of its own had just been fixed: 60 + 10 * n bits of it are still to come, and then the last one, 90 + 10 * m.  Both are from one ring, so n + m is 16 at most.
//   540 bits and 4 clocks           if it was.  Then its frames come first, with the same 310, and behind them the last one of this lane, 90 + 140: a lane that has sent no frame yet keeps 14 bytes at most.
//
// One lane, any, is followed.  The count is in bits and in clocks in which the line rests, so that the baud rate is not multiplied with anything; `all` is the sum in clocks for 256 clocks per bit, the slowest line.
`default_nettype none
`include "sva.svh"

module held_props (
    input wire             clk, rst_n, src, busy, leader,
    input wire [1:0]       trip, lead, drain, drained,
    // stream_props.sv
    input wire             live, closed, byte_on,
    input wire [7:0]       speed, tick, marks_then,
    input wire [4:0]       count, len, left,
    input wire [1:0][4:0]  held, valid,
    input wire [8:0]       sent_bits
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    localparam int ALONE = 60 + 90 + 160, BOTH = ALONE + 90 + 140, REST = 4;

    logic pick, l;                           // the lane; it stays the same
    any_value u_pick (.Y(pick));
    always_ff @(posedge clk) if (!started) l <= pick;

    logic        both;                       // the other one was waiting when this one lost the lead
    logic [9:0]  bits_;                      // whole bits of the line since then
    logic [3:0]  rest_;
    logic [17:0] all;                        // clocks since then
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                     {both, bits_, rest_, all} <= '0;
        else if (live && trip[l])       {both, bits_, rest_, all} <= {drain[!l], 10'd0, 4'd0, 18'd0};
        else if (live && drain[l]) begin
            bits_ <= bits_ + 10'(byte_on && tick == speed);
            rest_ <= rest_ + 4'(!byte_on);
            all   <= all + 18'd1;
        end
    wire [9:0] most = both ? 10'(BOTH) : 10'(ALONE);

    `IF_THEN(h_bits, live && drain[l], bits_ + 10'(byte_on && tick == speed) <= most && rest_ + 4'(!byte_on) <= 4'(REST))
    `IF_THEN(h_clocks, live && drain[l], 19'(all) + 19'd1 <= {1'b0, most, 8'd0} + 19'(REST))
    `IF_THEN(h_over, live && drained[l], drain[l])

    // what makes it inductive: what has gone by and what is still to come are never more than the limit
    wire [9:0] line_ = 10'd90 + 10'(closed ? len : valid[src]) * 10'd10 - 10'(sent_bits);      // of the frame on the line, if it is one of a lane that waits
    wire       last_ = closed && marks_then[1];                      // and it is the last one
    function automatic logic [9:0] whole(input logic [4:0] n);
        whole = 10'd90 + 10'(n) * 10'd10;
    endfunction
    wire [4:0] mine  = valid[l] - 5'(closed && src == l ? left : 5'd0), theirs = valid[!l] - 5'(closed && src == !l ? left : 5'd0);     // what will be in the last frame
    wire       first = drain[!l] && (leader == l);                   // who has lost first is served first
    wire [9:0] own_   = (busy && src == l) ? line_ + ((closed && !last_) ? whole(mine) : 10'd0) : whole(mine);
    wire [9:0] other_ = !first ? 10'd0 : (busy && src == !l) ? line_ + ((closed && !last_) ? whole(theirs) : 10'd0) : whole(theirs);
    wire [3:0] own_rest   = (busy && src == l) ? 4'(!byte_on) + ((closed && !last_) ? 4'd2 : 4'd0) : 4'd2;
    wire [3:0] other_rest = !first ? 4'd0 : (busy && src == !l) ? 4'(!byte_on) + ((closed && !last_) ? 4'd2 : 4'd0) : 4'd2;
    `IF_THEN(i_bits, live && drain[l], 11'(bits_) + 11'(own_) + 11'(other_) <= 11'(most))
    `IF_THEN(i_rest, live && drain[l], 5'(rest_) + 5'(own_rest) + 5'(other_rest) <= 5'(REST))
    `IF_THEN(i_all, live && drain[l], 19'(all) <= {1'b0, bits_, 8'd0} + 19'(byte_on ? tick : 8'd0) + 19'(rest_))
    `IF_THEN(i_first, live && busy && drain[!leader], src == !leader)                        // as o_first in order_props.sv
    `IF_THEN(i_both, live && drain[l] && first, both)
    for (genvar k = 0; k < 2; k++) begin : g
        `IF_THEN(i_ring, live && !lead[k] && !drain[k], held[k] <= 5'd14)                       // no frame of its own, so none that keeps more
        `IF_THEN(i_behind, live && (lead[k] || drain[k]) && drain[!k] && leader == 1'(k), held[k] <= 5'd14)      // nor as long as the other one is served first
    end

    c_alone: cover property (@(posedge clk) started && ok && live && drained[l] && !both && bits_ >= 10'd95);
    c_both: cover property (@(posedge clk) started && ok && live && drain[l] && first && both && bits_ >= 10'd5);
endmodule

bind do_stream held_props u_held (.clk, .rst_n, .src, .busy, .leader, .trip, .lead, .drain, .drained,
    .live(u_stream_props.live), .closed(u_stream_props.closed), .byte_on(u_stream_props.byte_on), .speed(u_stream_props.speed), .tick(u_stream_props.tick), .marks_then(u_stream_props.marks_then),
    .count(u_stream_props.count), .len(u_stream_props.len), .left, .held(u_stream_props.held), .valid(u_stream_props.valid), .sent_bits(u_stream_props.sent_bits));

`default_nettype wire
