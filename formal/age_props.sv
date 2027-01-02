// do_stream: how old is the time in a frame?  docs/ISA.md, section 7: "TS counts microseconds at 60 MHz, modulo 2^16".
//
// order_props.sv says that the times never go back.  A host that only adds up the steps is wrong by 65,536 us behind every silence that is longer than that, and cannot know it.  A host with a clock of its own can, if it knows how old a
// time can be when it arrives.  This is the answer.  When the contents of a frame are fixed, its TS is at most 340 bits of uo6 old and 4 clocks in which the line rests.  The worst case is a takeover: the lane that loses has just
// fixed a frame, and its last one is still to come.  These are 60 + 10 * n and 90 + 10 * m bits, and because all of it is in one ring, n + m is at most 16.  Then come 30 bits of the frame itself.  tests/test_race.py goes there.  So with the
// slowest baud rate that there is, 256 clocks per bit, it is at most 1,451 us old (a_old), and that is the true age, not one modulo 65,536 (a_true).
//
// One lane, any, is followed.  Its time is taken, and from then on three things are counted: whole bits of the line, clocks of rest, and all clocks.  The first two have a bound because the order of the frames gives one, as for a_patience in
// stream_props.sv.  The third follows from them without a product with the baud rate: a bit has 256 clocks at most.
`default_nettype none
`include "sva.svh"

module age_props (
    input wire             clk, rst_n, on, src, busy, leader,
    input wire [1:0]       works, win, trip, lead, drain, want,
    // stream_props.sv, which says that the TS of a frame is one of these three times of its lane: a_frame, a_stamp
    input wire             live, fixes, closed, byte_on,
    input wire [1:0]       wipe, won,
    input wire [1:0][1:0]  objects,
    input wire [1:0][15:0] t_won, t_lost, t_object,
    input wire [15:0]      us,
    input wire [5:0]       part,
    input wire [7:0]       speed, tick, marks_then,
    input wire [4:0]       count, len, left,
    input wire [1:0][4:0]  valid,
    input wire [8:0]       sent_bits
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    localparam int BITS = 60 + 90 + 160 + 30, REST = 4, CLOCKS = 256 * BITS + REST + 1, MICROS = (CLOCKS + 59) / 60;

    logic pick, l;                           // the lane; it stays the same
    any_value u_pick (.Y(pick));
    always_ff @(posedge clk) if (!started) l <= pick;

    wire        taken = !wipe[l] && (win[l] || trip[l] || (works[l] && ((fixes && src == l) || objects[l] == 2'd0)));           // the clocks in which stream_props.sv takes a time
    logic [9:0]  bits_;
    logic [3:0]  rest_;
    logic [17:0] all;                        // clocks since then
    logic [5:0]  from;                       // where in its microsecond it was taken
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     {bits_, rest_, all, from} <= '0;
        else if (taken) {bits_, rest_, all, from} <= {10'd0, 4'd0, 18'd1, part};
        else begin
            bits_ <= bits_ + 10'(byte_on && tick == speed);
            rest_ <= rest_ + 4'(!byte_on);
            all   <= all + 18'd1;
        end
    wire        says = on && ((lead[l] && want[l]) || (drain[l] && !(busy && src == l && closed && marks_then[1])));     // this lane will send the time that it has now; its last frame is not on the line yet
    wire [15:0] ts_  = drain[l] ? t_lost[l] : won[l] ? t_won[l] : t_object[l];
    wire [15:0] age  = us - ts_;

    `IF_THEN(a_old, fixes && src == l, age <= 16'(MICROS))
    `IF_THEN(a_true, fixes && src == l, 24'(age) * 24'd60 + 24'(part) == 24'(all) + 24'(from))
    `IF_THEN(a_bits, fixes && src == l, bits_ <= 10'(BITS) && rest_ <= 4'(REST))

    // what makes it inductive: what has gone by and what is still to come are never more than the bound
    wire       own    = busy && src == l && !closed;                 // the frame on the line will have this time
    wire       other  = drain[!l] && !(busy && src == !l && (!closed || marks_then[1])) && (lead[l] || leader == l);       // the last frame of the other lane is still to come, and is not the one on the line
    wire [9:0] line_  = !busy ? 10'd0 : ((count > 5'd4 || closed) ? 10'd90 + 10'(len) * 10'd10 : drain[src] ? 10'd90 + 10'(valid[src]) * 10'd10 : 10'd250) - 10'(sent_bits);
    wire [4:0] stays  = valid[!l] - ((busy && src == !l && closed) ? left : 5'd0);       // what the last frame of the other lane will have
    wire [9:0] last_  = 10'd90 + 10'(stays) * 10'd10;
    wire [9:0] to_fix = own ? 10'd30 - 10'(sent_bits) : line_ + (other ? last_ : 10'd0) + 10'd30;
    wire [3:0] to_rest = own ? 4'(!byte_on) : (other ? 4'd4 : 4'd2) + 4'(busy && !byte_on);
    `IF_THEN(i_bits, says, 11'(bits_) + 11'(to_fix) <= 11'(BITS))
    `IF_THEN(i_rest, says, 5'(rest_) + 5'(to_rest) <= 5'(REST))
    `IF_THEN(i_all, says, 19'(all) <= {1'b0, bits_, 8'd0} + 19'(byte_on ? tick : 8'd0) + 19'(rest_) + 19'd1)
    `IF_THEN(i_age, says, 24'(age) * 24'd60 + 24'(part) == 24'(all) + 24'(from) && from < 6'd60)
    `IF_THEN(i_first, on && busy && drain[!leader], src == !leader)  // as o_first in order_props.sv
    `IF_THEN(i_own, fixes && src == l, says)

    c_old: cover property (@(posedge clk) started && ok && says && src == l && closed && bits_ >= 10'd50);         // a frame of its own was fixed just before
    c_other: cover property (@(posedge clk) started && ok && says && lead[l] && other && bits_ >= 10'd5);           // the line is busy, and the last frame of the other lane comes first, too
endmodule

bind do_stream age_props u_age (.clk, .rst_n, .on, .src, .busy, .leader, .works, .win, .trip, .lead, .drain, .want,
    .live(u_stream_props.live), .fixes(u_stream_props.fixes), .closed(u_stream_props.closed), .byte_on(u_stream_props.byte_on), .wipe(u_stream_props.wipe), .won(u_stream_props.won), .objects(u_stream_props.objects),
    .t_won(u_stream_props.t_won), .t_lost(u_stream_props.t_lost), .t_object(u_stream_props.t_object), .us(u_stream_props.us), .part(u_stream_props.part), .speed(u_stream_props.speed), .tick(u_stream_props.tick),
    .marks_then(u_stream_props.marks_then), .count(u_stream_props.count), .len(u_stream_props.len), .left, .valid(u_stream_props.valid), .sent_bits(u_stream_props.sent_bits));

`default_nettype wire
