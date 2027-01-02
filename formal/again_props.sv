// thread_bridge: what does it cost if thread 1 stands still for once?  docs/ISA.md, section 8.
//
// pace_props.sv and lag_props.sv begin in a moment in which thread 1 had nothing left to take, so they say nothing about a thread 1 that has been too slow: the bridge is full then, bytes of an object are lost, and the signal goes on without
// a pause.  Does it ever get out of that, if it is only just fast enough?  It does, and at once.  While the rules of thread 0 lead: from the first byte on in front of which thread 1 has taken a word again, or had nothing to take, and as
// long as it does so between any two bytes, no byte is refused for lack of space, whatever was in the bridge, for objects of up to 15 bytes with their CRC.  Only the object that had lost a byte before, and is still on its way, is lost.
// The next one crosses as a whole.  The bridge does not have to run empty for that, and it need not ever.
//
// One byte more is too much (the control `again_16`).
`default_nettype none
`include "sva.svh"

module again_props #(
    parameter int MOST = `AGAIN_MOST
) (
    input wire       clk, rst_n, clr, on, off, push, good, trip, lead,
    input wire [1:0] crc_len,
    // thread_bridge_props.sv
    input wire       room, refused, fails, gone, broken, crosses,
    input wire [4:0] held, seen, fine,
    input wire [5:0] came
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    wire live = on && !off && !clr;
    wire nothing = seen == 5'd0;
    always_comb assume (!rst_n || !live || !push || came < 6'(MOST));

    logic led;                               // it has led for a clock: then no good word waits any more, as agree_props.sv says of the chip
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) led <= 1'b0;
        else        led <= live && lead && !trip && !fails;
    logic served;                            // in this lead, since the last byte, it has taken a word, or had nothing to take.  Before the win there is nothing to take, and with it up to 16 words at once
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)            served <= 1'b0;
        else if (push || !led) served <= 1'b0;
        else           served <= served || gone || nothing;
    logic back;                              // it was so in front of the last byte, and of each one since thread 1 is back
    wire  keeps = led && (served || nothing);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                                     back <= 1'b0;
        else if (!live || !lead || trip || fails)       back <= 1'b0;
        else if (push)                                  back <= keeps;
    logic old;                               // the object on its way had lost a byte before
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                                     old <= 1'b0;
        else if (!live || !lead || trip || fails || good) old <= 1'b0;
        else if (push && !(back && keeps))              old <= broken || refused;

    wire paced = live && lead && keeps && !trip && !fails;
    `IF_THEN(n_room, paced && push, room || broken)                                         // never refused because the bridge is full
    `IF_THEN(n_first, paced && push && came == 6'd0, room)                                  // and an object that begins is not broken
    `IF_THEN(n_broken, on && back && broken, old)
    `IF_THEN(n_crosses, live && lead && back && good && !old && came > 6'(crc_len), crosses)
    // why
    `IF_THEN(n_led, on && led, fine == seen)
`ifndef AGAIN_SIGNAL
    `IF_THEN(n_served, on && led && served, held <= 5'd15 || (broken && nothing))
`endif
    `IF_THEN(n_came, on, came <= 6'(MOST))
    `IF_THEN(n_nothing, on && led && nothing && !broken, 6'(held) == came)

`ifndef AGAIN_SIGNAL
    c_back: cover property (@(posedge clk) started && ok && live && back && crosses && !old && held == 5'd15 && $past(broken && refused, 4));      // full, a byte is lost, and the object behind crosses without the bridge running empty
`else                                        // only for the control: an object of 16 bytes, its report, and the next byte
    logic [5:0] age = 6'd0;
    always_ff @(posedge clk) age <= age + 6'd1;
    always_comb assume (rst_n == started && !clr && !off && !trip && on == (age > 6'd1) && lead == (age > 6'd2) && push == ((age > 6'd3 && age < 6'd20) || age == 6'd21));
`endif
endmodule

bind thread_bridge again_props u_again (.clk, .rst_n, .clr, .on, .off, .push, .good, .trip, .lead, .crc_len,
    .room(u_bridge_props.room), .refused(u_bridge_props.refused), .fails(u_bridge_props.fails), .gone(u_bridge_props.gone), .broken(u_bridge_props.broken), .crosses(u_bridge_props.crosses),
    .held(u_bridge_props.held), .seen(u_bridge_props.seen), .fine(u_bridge_props.fine), .came(u_bridge_props.came));

`default_nettype wire
