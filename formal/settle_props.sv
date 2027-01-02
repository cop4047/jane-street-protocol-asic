// do_stream: a signal that was too fast for a while.  docs/FIRMWARE.md, "How fast `uo6` has to be".
//
// enough_props.sv has a signal that keeps its distance from the beginning of the race on.  One with a burst in it does not, and behind the burst the ring of its lane is as full as it can be.  The line is hardly faster than the signal then, so
// does it ever catch up?  It does.  Of a lane that leads: if from some byte on, any, each comes at least APART bits of uo6 behind the last one, and no object has more than MOST bytes with its CRC, before that byte or behind it, then of
// the frames whose contents are fixed from then on only the first three can have bit 3, and behind the third no byte is lost.  The pairs of MOST and APART are those of enough_props.sv.
//
// Why three.  When the contents of the first one are fixed the ring can have 16 bytes, so some that come while it is sent find no room.  At the second one the ring has 14 at most, which is where enough_props.sv begins, and that one tells of
// the bytes.  But if the object on its way has lost one, the rest of it is refused, too, also behind the second frame, and then the third one tells of that.  tests/test_race.py has a signal that needs all three.
`default_nettype none
`include "sva.svh"

module settle_props #(
    parameter int MOST  = `SETTLE_MOST,
    parameter int APART = `SETTLE_APART
) (
    input wire             clk, rst_n, on, off, busy, src, leader, baud_we,
    input wire [7:0]       baud_d,
    input wire [1:0]       push, good, lead, drain, trip, bad, shed, miss, cut,
    input wire [4:0]       left,
    // stream_props.sv
    input wire             live, fixes, closed, byte_on,
    input wire [1:0]       won, owes, wipe,
    input wire [1:0][1:0]  objects,
    input wire [1:0][4:0]  held, valid, came,
    input wire [7:0]       speed, tick, marks,
    input wire [4:0]       len,
    input wire [8:0]       sent_bits
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    localparam int W = 13;

    logic pick, l, any_now;                  // the lane; it stays the same.  The moment in which the burst is over
    any_value u_pick (.Y(pick));
    any_value u_now (.Y(any_now));
    always_ff @(posedge clk) if (!started) l <= pick;

    // ------------------------------------------------------------------ the signal
    wire        leads = live && lead[l] && !trip[l] && !wipe[l];
    logic       calm;                        // the burst is over
    logic [7:0] bits_, part;                 // since the last byte of this lane, as long as APART bits
    logic [1:0] nth;                         // frames of this lane that were fixed since then; it stops at 3
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)      {calm, nth} <= '0;
        else if (!leads) {calm, nth} <= '0;
        else if (!calm)  calm <= push[l] && any_now;
        else if (fixes && src == l && nth != 2'd3) nth <= nth + 2'd1;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                       {bits_, part} <= {8'(APART), 8'd0};
        else if (!live)                   {bits_, part} <= {8'(APART), 8'd0};
        else if (push[l])                 {bits_, part} <= speed == 8'd0 ? {8'd1, 8'd0} : {8'd0, 8'd1};
        else if (bits_ != 8'(APART))      {bits_, part} <= part == speed ? {bits_ + 8'd1, 8'd0} : {bits_, part + 8'd1};
    always_comb assume (!rst_n || !live || !push[l] || ((!calm || bits_ == 8'(APART)) && came[l] < 5'(MOST)));

    // ------------------------------------------------------------------ what it gets
    `IF_THEN(s_third, live && calm && fixes && src == l && marks[3], nth != 2'd3)
    `IF_THEN(s_no_loss, leads && calm && nth == 2'd3, !shed[l] && !miss[l])
    `IF_THEN(s_no_debt, on && calm && nth == 2'd3, !owes[l] && !cut[l])
    `IF_THEN(s_second, leads && calm && nth == 2'd2, !shed[l] && (!miss[l] || cut[l]))                   // behind the second one only the rest of an object that was broken before

    // ------------------------------------------------------------------ why
    wire        unit = !byte_on || tick == speed;
    logic [7:0] since;                       // the time of the line, as in enough_props.sv
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       since <= 8'(APART);
        else if (!live)   since <= 8'(APART);
        else if (push[l]) since <= 8'(unit);
        else if (since != 8'(APART)) since <= since + 8'(unit);
    `IF_THEN(s_real, on, bits_ <= 8'(APART) && since <= 8'(APART) && part <= speed && (since == 8'(APART) || {since, byte_on ? tick : 8'd0} >= {bits_, part}))
    wire [W-1:0] fill   = W'(held[l]) * W'(APART) + W'(since);
    wire [W-1:0] gone   = W'(len - left) * W'(APART);                                // of the frame on the line
    wire [W-1:0] most_  = W'(len) + W'(MOST) + W'(1);
    wire [W-1:0] full   = nth == 2'd1 ? W'(17) : W'(15);                             // the ring had 16 bytes at most when the first one was fixed, and 14 later
    wire [W-1:0] at_fix = (most_ < full ? most_ : full) * W'(APART);
    wire         counts = on && calm && nth != 2'd0;
    `IF_THEN(s_calm, !on || !calm, nth == 2'd0)
    `IF_THEN(s_leads, on && calm, lead[l])
    `IF_THEN(s_others, on, held[l] - valid[l] <= came[l] && came[l] <= 5'(MOST))
    `IF_THEN(s_first, on && busy && drain[!leader], src == !leader)                   // as o_first in order_props.sv
    `IF_THEN(s_alone, counts, !won[l] && !drain[!l] && (!busy || src == l))
    `IF_THEN(s_sending, counts && closed, fill + gone <= at_fix + W'(sent_bits) - W'(29))
    `IF_THEN(s_14, counts && !closed, held[l] <= 5'd14)
    `IF_THEN(s_header, counts && nth != 2'd1 && busy && !closed, fill + W'(byte_on ? 29 : 30) - W'(sent_bits) < W'(15 * APART))
    `IF_THEN(s_between, counts && nth != 2'd1 && !busy, fill + W'(31) < W'(15 * APART))
    `IF_THEN(s_waits, counts && nth == 2'd2 && cut[l], objects[l] == 2'd0 && (!busy || closed))                     // no third frame before the report of the broken object

`ifdef SETTLE_SIGNAL                         // only for the covers: one clock per bit, a race from the third clock on
    logic [6:0] age = 7'd0;
    always_ff @(posedge clk) age <= age + 7'(!(&age));
    always_comb assume (rst_n == started && baud_we == (age == 7'd1) && baud_d == 8'd0 && on == (age > 7'd2) && !off && trip == 2'b00 && bad == 2'b00 && !push[1] && l == 1'b0);
    // the burst: seven bytes and a good report, again and again
    always_comb assume (!(age > 7'd3 && age < 7'd24) || (push[0] == (age[2:0] != 3'd7) && good[0] == (age[2:0] == 3'd7)));
`endif
    c_full: cover property (@(posedge clk) started && ok && live && calm && nth == 2'd0 && fixes && src == l && held[l] == 5'd14 && owes[l]);
    if (APART < 30) begin : g_next           // the others would need a longer way, and so does a byte that finds no room although the distance is kept: tests/test_race.py goes there, for all pairs, and tb/test_units.py on the RTL
        c_next: cover property (@(posedge clk) started && ok && live && calm && nth == 2'd1 && closed && push[l] && held[l] >= 5'd14);
    end
endmodule

bind do_stream settle_props u_settle (.clk, .rst_n, .on, .off, .baud_we, .baud_d, .trip, .bad, .busy, .src, .leader, .push, .good, .lead, .drain, .cut, .left,
    .shed({g_ring[1].shed, g_ring[0].shed}), .miss({g_ring[1].miss, g_ring[0].miss}),
    .live(u_stream_props.live), .fixes(u_stream_props.fixes), .closed(u_stream_props.closed), .byte_on(u_stream_props.byte_on), .won(u_stream_props.won), .owes(u_stream_props.owes), .wipe(u_stream_props.wipe),
    .objects(u_stream_props.objects), .held(u_stream_props.held), .valid(u_stream_props.valid), .came({u_stream_props.g_lane[1].came, u_stream_props.g_lane[0].came}), .speed(u_stream_props.speed),
    .tick(u_stream_props.tick), .marks(u_stream_props.marks), .len(u_stream_props.len), .sent_bits(u_stream_props.sent_bits));

`default_nettype wire
