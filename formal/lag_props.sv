// thread_bridge: how far may thread 1 fall behind?  docs/ISA.md, section 8.
//
// pace_props.sv is about a thread 1 that takes a word between any two bytes.  One that sends frames does not: while its preamble, its header or its CRC is on the line, it takes nothing, and more bytes come.  This says how much of that
// the bridge makes up for.  `behind` is what thread 1 owes: one more with each byte that thread 0 receives, one less with each word that it takes, and nothing if there is nothing to take.  While the rules of thread 0 lead, and from a
// moment on in which thread 1 had nothing left to take: if objects have up to `most` bytes, with their CRC, and no byte comes while thread 1 owes more than `lag`, then no byte is refused as long as most + lag <= 15.
// The solver chooses both numbers, so this is one proof for all pairs.  One more is too much (the control `lag_16`).  With lag = 0 it is what pace_props.sv says, for a thread 1 that may also take its word in the clock of the byte.
`default_nettype none
`include "sva.svh"

module lag_props #(
    parameter int SUM = `LAG_SUM
) (
    input wire       clk, rst_n, clr, on, off, push, trip, lead,
    // thread_bridge_props.sv
    input wire       refused, fails, gone, broken, crosses,
    input wire [4:0] held, seen, fine,
    input wire [5:0] came
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    wire live = on && !off && !clr;

    logic [4:0] any_most, any_lag, most, lag;            // they stay the same
    any_value #(.WIDTH(5)) u_most (.Y(any_most));
    any_value #(.WIDTH(5)) u_lag (.Y(any_lag));
    always_ff @(posedge clk) if (!started) {most, lag} <= {any_most, any_lag};
    always_comb assume (!started || (most != 5'd0 && 6'(most) + 6'(lag) <= 6'(SUM)));

    logic calm;                                          // as in pace_props.sv: there was a moment without anything to take in this lead
    wire  nothing = seen == 5'd0;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                               calm <= 1'b0;
        else if (!live || !lead || trip || fails) calm <= 1'b0;
        else                                      calm <= calm || (nothing && fine == 5'd0 && !broken);
    logic [5:0] behind;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                       behind <= '0;
        else if (!live || nothing)        behind <= 6'(live && push);
        else if (gone && behind == 6'd0)  behind <= '0;                     // it has made up for more than it owed, which does not count
        else                              behind <= behind + 6'(push) - 6'(gone);
    always_comb assume (!rst_n || !live || !push || (came < 6'(most) && (!calm || nothing || behind <= 6'(lag))));

    `IF_THEN(l_room, live && calm, !refused)
    `IF_THEN(l_whole, on && calm, !broken)
    `IF_THEN(l_level, on && calm, 6'(held) <= 6'(most) + 6'(lag) + 6'd1)                       // what a program that looks at the level can count on
    // why: what is in the bridge beyond one object is what thread 1 owes
    `IF_THEN(l_seen, on && calm, fine == seen)
    `IF_THEN(l_held, on && calm, 6'(held) <= 6'(most) + behind)
    `IF_THEN(l_behind, on && calm, behind <= 6'(lag) + 6'd1)
    `IF_THEN(l_came, on, came <= 6'(most))

    c_full: cover property (@(posedge clk) started && ok && live && calm && held == 5'd16 && most == 5'd8);                         // not one word is free, and nothing was lost
    c_header: cover property (@(posedge clk) started && ok && live && calm && most == 5'd4 && behind == 6'd10 && gone);             // it has stood still for longer than two objects
    c_back: cover property (@(posedge clk) started && ok && live && calm && crosses && behind == 6'd0 && $past(behind == 6'd3, 4));       // and catches up
endmodule

bind thread_bridge lag_props u_lag (.clk, .rst_n, .clr, .on, .off, .push, .trip, .lead,
    .refused(u_bridge_props.refused), .fails(u_bridge_props.fails), .gone(u_bridge_props.gone), .broken(u_bridge_props.broken), .crosses(u_bridge_props.crosses),
    .held(u_bridge_props.held), .seen(u_bridge_props.seen), .fine(u_bridge_props.fine), .came(u_bridge_props.came));

`default_nettype wire
