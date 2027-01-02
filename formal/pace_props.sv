// thread_bridge: how fast does thread 1 have to be?  docs/ISA.md, section 8: "An object that has no room is lost as a whole".
//
// thread_bridge_props.sv says that an object is never refused if it has room when it begins.  A signal without pauses does not wait for that: the next object begins while the last one is still being taken.  This says what is enough then.
// While the rules of thread 0 lead, and from a moment on in which thread 1 had nothing left to take: if it takes one word between any two bytes that come, unless it has nothing to take, then no byte is refused, for objects of up to
// 15 bytes with their CRC, back to back, however long it goes on.  One byte more is too much (the control `pace_16`): the sixteen words of an object fill the bridge, and the first byte of the next one finds no room.
`default_nettype none
`include "sva.svh"

module pace_props #(
    parameter int MOST = `PACE_MOST
) (
    input wire       clk, rst_n, clr, on, off, push, trip, lead,
    // thread_bridge_props.sv
    input wire       refused, fails, gone, broken, crosses,
    input wire [4:0] held, seen, fine, fresh,
    input wire [5:0] came
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    wire live = on && !off && !clr;

    logic calm;                              // there was such a moment in this lead
    wire  nothing = seen == 5'd0;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                              calm <= 1'b0;
        else if (!live || !lead || trip || fails) calm <= 1'b0;
        else                                     calm <= calm || (nothing && fine == 5'd0 && !broken);
    logic served;                            // since the last byte it has taken a word, or had nothing to take
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)    served <= 1'b0;
        else if (push) served <= 1'b0;
        else           served <= served || gone || nothing;
    always_comb assume (!rst_n || !live || !push || (came < 6'(MOST) && (!calm || served || nothing)));          // in a clock between them: a full bridge refuses a byte also if a word leaves in the same one

    `IF_THEN(p_room, live && calm, !refused)
    `IF_THEN(p_whole, on && calm, !broken)
    `IF_THEN(p_none_waits, on && calm, fine == seen)                  // as agree_props.sv says of the chip
    // why: each byte that comes is made up for by one that has left
    `IF_THEN(p_held, on && calm, 6'(held) <= 6'(MOST) + 6'(!served))
    `IF_THEN(p_came, on, came <= 6'(MOST))

`ifdef PACE_SIGNAL                            // for the control: an object of 16 bytes, its report, and the next byte
    logic [5:0] age = 6'd0;
    always_ff @(posedge clk) age <= age + 6'd1;
    always_comb assume (rst_n == started && !clr && !off && !trip && on == (age > 6'd1) && lead == (age > 6'd2) && push == ((age > 6'd3 && age < 6'd20) || age == 6'd21));
`endif
    c_third: cover property (@(posedge clk) started && ok && live && calm && crosses && seen != 5'd0 && $past(crosses, 3));
    c_full: cover property (@(posedge clk) started && ok && live && calm && held == 5'd15 && push && seen != 5'd0);
endmodule

bind thread_bridge pace_props u_pace (.clk, .rst_n, .clr, .on, .off, .push, .trip, .lead,
    .refused(u_bridge_props.refused), .fails(u_bridge_props.fails), .gone(u_bridge_props.gone), .broken(u_bridge_props.broken), .crosses(u_bridge_props.crosses),
    .held(u_bridge_props.held), .seen(u_bridge_props.seen), .fine(u_bridge_props.fine), .fresh(u_bridge_props.fresh), .came(u_bridge_props.came));

`default_nettype wire
