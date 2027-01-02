// do_stream: how much room is "some room on uo6"?  docs/FIRMWARE.md, "Limits".
//
// stream_props.sv says that a byte may be lost if the next frame tells it.  This says when none is.  Of one lane, any: its bytes come at least APART bit times of uo6 apart, and no object has more than MOST bytes, with its CRC.
// Then no byte is ever refused, and while the lane leads none is pushed out behind the moment in which the contents of its first frame are fixed.  So only the first frame of a lead can have bit 3, for what came before it.
//
// The time is that of the signal, in clocks, and has nothing to do with where the line is in a bit.  The proof counts another time, that of the line: whole bits that it has sent, and each clock in which it rests.  It is never behind
// (e_real), so a byte that keeps the distance in clocks keeps it in this time, too.  What makes the rest inductive is one number, `fill` = APART * (bytes in the ring) + (time since the last one).  A byte that comes changes it by
// nothing or less, a unit of time adds 1 at most, and a byte that leaves takes APART away.  So how full the ring can be follows from where the frame is.
// The pairs of MOST and APART are in run.py.  They are hardly larger than they have to be: tests/test_race.py has signals that are 1 to 3 bits closer, and each loses a byte.
`default_nettype none
`include "sva.svh"

module enough_props #(
    parameter int MOST  = `ENOUGH_MOST,
    parameter int APART = `ENOUGH_APART
) (
    input wire             clk, rst_n, on, off, busy, src, leader, baud_we,
    input wire [7:0]       baud_d,
    input wire [1:0]       push, lead, drain, trip, bad, shed, miss, cut,
    input wire [4:0]       left,
    // stream_props.sv
    input wire             live, fixes, closed, byte_on,
    input wire [1:0]       won, owes,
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

    logic pick, l;                           // the lane; it stays the same
    any_value u_pick (.Y(pick));
    always_ff @(posedge clk) if (!started) l <= pick;

    // ------------------------------------------------------------------ the signal
    logic [7:0] bits_, part;                 // since the last byte of this lane, as long as APART bits
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                       {bits_, part} <= {8'(APART), 8'd0};
        else if (!live)                   {bits_, part} <= {8'(APART), 8'd0};
        else if (push[l])                 {bits_, part} <= speed == 8'd0 ? {8'd1, 8'd0} : {8'd0, 8'd1};
        else if (bits_ != 8'(APART))      {bits_, part} <= part == speed ? {bits_ + 8'd1, 8'd0} : {bits_, part + 8'd1};
    always_comb assume (!rst_n || !live || !push[l] || (bits_ == 8'(APART) && came[l] < 5'(MOST)));

    // ------------------------------------------------------------------ what it gets
    wire leads = live && lead[l];
    `IF_THEN(e_no_miss, live, !miss[l] && !cut[l])
    `IF_THEN(e_no_shed, leads && !won[l], !shed[l])                                   // `won`: the first frame of this lead is still to come, or its contents are not fixed yet
    `IF_THEN(e_first_only, live && fixes && src == l && marks[3], marks[0])           // bit 3 never without bit 0
    `IF_THEN(e_no_debt, on && (lead[l] || drain[l]) && owes[l], won[l])

    // ------------------------------------------------------------------ why
    wire        unit = !byte_on || tick == speed;
    logic [7:0] since;                       // the time of the line
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       since <= 8'(APART);
        else if (!live)   since <= 8'(APART);
        else if (push[l]) since <= 8'(unit);
        else if (since != 8'(APART)) since <= since + 8'(unit);
    `IF_THEN(e_real, on, bits_ <= 8'(APART) && since <= 8'(APART) && part <= speed && (since == 8'(APART) || {since, byte_on ? tick : 8'd0} >= {bits_, part}))

    wire [W-1:0] fill   = W'(held[l]) * W'(APART) + W'(since);
    wire [W-1:0] gone   = W'(len - left) * W'(APART);                                // of the frame on the line
    wire [W-1:0] most_  = W'(len) + W'(MOST) + W'(1);
    wire [W-1:0] at_fix = (most_ < W'(15) ? most_ : W'(15)) * W'(APART);             // the ring had `len` good bytes and no more than MOST others, and no more than 14 in all
    `IF_THEN(e_others, on, held[l] - valid[l] <= came[l] && came[l] <= 5'(MOST))
    `IF_THEN(e_14, on && !(closed && src == l), held[l] <= 5'd14 || (busy && src == l))
    `IF_THEN(e_before, on && busy && src == l && !closed, held[l] <= 5'd14)
    `IF_THEN(e_first, on && busy && drain[!leader], src == !leader)                    // as o_first in order_props.sv
    `IF_THEN(e_alone, on && lead[l] && !won[l], !drain[!l] && (!busy || src == l))   // who has lost before has sent its last frame
    `IF_THEN(e_sending, on && closed && src == l, fill + gone <= at_fix + W'(sent_bits) - W'(29))
    `IF_THEN(e_header, on && lead[l] && !won[l] && busy && !closed, fill + W'(byte_on ? 29 : 30) - W'(sent_bits) < W'(15 * APART))
    `IF_THEN(e_between, on && lead[l] && !won[l] && !busy, fill + W'(31) < W'(15 * APART))

`ifdef ENOUGH_SIGNAL                          // only for the covers: one clock per bit, a race from the third clock on
    logic [6:0] age = 7'd0;
    always_ff @(posedge clk) age <= age + 7'(!(&age));
    always_comb assume (rst_n == started && baud_we == (age == 7'd1) && baud_d == 8'd0 && on == (age > 7'd2) && !off && trip == 2'b00 && bad == 2'b00 && !push[!l]);
`endif
    c_sending: cover property (@(posedge clk) started && ok && live && lead[l] && !won[l] && closed && src == l && len >= 5'd1);
    if (APART < 30) begin : g_next           // the others would need a longer way; tests/test_race.py goes it on the model, for all pairs
        c_next: cover property (@(posedge clk) started && ok && live && lead[l] && !won[l] && closed && src == l && left != 5'd0 && push[l]);
    end
endmodule

bind do_stream enough_props u_enough (.clk, .rst_n, .on, .off, .baud_we, .baud_d, .trip, .bad, .busy, .src, .leader, .push, .lead, .drain, .cut, .left,
    .shed({g_ring[1].shed, g_ring[0].shed}), .miss({g_ring[1].miss, g_ring[0].miss}),
    .live(u_stream_props.live), .fixes(u_stream_props.fixes), .closed(u_stream_props.closed), .byte_on(u_stream_props.byte_on), .won(u_stream_props.won), .owes(u_stream_props.owes), .objects(u_stream_props.objects),
    .held(u_stream_props.held), .valid(u_stream_props.valid), .came({u_stream_props.g_lane[1].came, u_stream_props.g_lane[0].came}), .speed(u_stream_props.speed), .tick(u_stream_props.tick),
    .marks(u_stream_props.marks), .len(u_stream_props.len), .sent_bits(u_stream_props.sent_bits));

`default_nettype wire
