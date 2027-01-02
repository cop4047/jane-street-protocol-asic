// thread_bridge: what does the search cost?  docs/ISA.md, section 8: "What was found good waits until the slot leads."
//
// pace_props.sv and lag_props.sv begin with a moment in a lead in which thread 1 has nothing left to take.  This is about the time before it.  Until the rules of thread 0 lead, thread 1 gets nothing, and every good object stays in the
// bridge.  Its 16 words have to be enough until then.  Two good reports win, if their objects have a CRC or the rules are clocked, and eight if not (race_contract.sv, joint_props).  So the objects that win, without their CRC, and
// the CRC of the last one have to fit.  For objects of up to MOST bytes, CRC of them their CRC, which begin when the bridge is empty:
//
//   two wins:    2 (MOST - CRC) + CRC <= 16      up to 8 bytes without a CRC or with a CRC-8, 9 with a CRC-16
//   eight wins:  8 MOST <= 16                    up to 2 bytes
//
// Then no byte is refused before the lead.  Behind it none is either, from its first clock on, if the objects go on without a pause and thread 1 takes one word between any two bytes, as in pace_props.sv, and if what has waited leaves one
// word free: two times or eight times (MOST - CRC) <= 15.  So a UART with one byte in an object, or frames of up to 7 bytes, 8 with a CRC-8 and 9 with a CRC-16, go over the bridge from the first one on, and none is missing.
// The solver chooses MOST, CRC, the kind of the rules and whether the objects go on, so this is one proof.  One word more is too much (the control `early_17`).
`default_nettype none
`include "sva.svh"

module early_props #(parameter int ROOM = 16) (
    input wire       clk, rst_n, clr, on, off, push, good, bad, trip, lead, win,
    input wire [1:0] crc_len,
    // thread_bridge_props.sv
    input wire       refused, fails, gone, broken, crosses,
    input wire [4:0] held, seen, fine, fine_n,
    input wire [5:0] came
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    wire live = on && !off && !clr;

    logic [4:0] any_most, most;                          // they stay the same
    logic [1:0] any_crc, crc;
    logic       any_sure, sure;                          // two good reports win, and not only eight
    logic       any_on, goes_on;                         // objects come behind the win, too
    any_value #(.WIDTH(5)) u_most (.Y(any_most));
    any_value #(.WIDTH(2)) u_crc (.Y(any_crc));
    any_value u_sure (.Y(any_sure));
    any_value u_on (.Y(any_on));
    always_ff @(posedge clk) if (!started) {most, crc, sure, goes_on} <= {any_most, any_crc, any_sure, any_on};
    wire [3:0] need = sure ? 4'd2 : 4'd8;
    wire [4:0] body = most - 5'(crc);                    // bytes of the longest object that cross
    always_comb assume (!started || (crc != 2'd3 && 5'(crc) < most && most <= 5'd16 && (sure || crc == 2'd0) && 8'(need) * 8'(body) + 8'(crc) <= 8'(ROOM) && (!goes_on || (most <= 5'd15 && 8'(need) * 8'(body) <= 8'd15))));

    logic       clean;                                   // the bridge was empty when these rules began, or later in their try
    logic       ahead_;                                  // and now they lead
    logic [3:0] n;                                       // objects that have been found good since
    logic       served;                                  // as in pace_props.sv: since the last byte thread 1 has taken a word, or had nothing to take
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)             {clean, ahead_, n} <= '0;
        else if (!live || trip) {clean, ahead_, n} <= '0;
        else if (!clean) begin
            if (!lead && !win && held == 5'd0 && !broken && came == 6'd0 && !push) clean <= 1'b1;
        end else if (!ahead_) begin
            if (fails) n <= '0;
            else {ahead_, n} <= {win, n + 4'(crosses)};
        end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)    served <= 1'b0;
        else if (push) served <= 1'b0;
        else           served <= served || gone || seen == 5'd0;

    // what is taken for granted: of the race, that so many good reports win at once, or the next one was bad, that a lead begins with a win and ends with a loss, and that no slot wins in the clock in which it has failed (r_lead and r_apart in race_contract.sv); of the signal, how long its objects are; of thread 1, how often it takes a word
    always_comb assume (!rst_n || !live || !clean || ahead_ || n < need || win || bad);
    logic was = 1'b0, leads_on = 1'b0;
    always_ff @(posedge clk) {was, leads_on} <= {rst_n && live, win || (lead && !trip)};
    always_comb assume (!rst_n || !on || lead == (was && leads_on));
    always_comb assume (!rst_n || !live || !(win && (lead || fails)) && (!trip || lead));
    always_comb assume (!rst_n || !live || !clean || !win || came == 6'd0);                                                 // a win comes in the clock behind a good report
    always_comb assume (!rst_n || !live || !good || crc_len == crc);
    always_comb assume (!rst_n || !live || !push || came < 6'(most));
    always_comb assume (!rst_n || !live || !push || !clean || (!ahead_ && n < need) || (goes_on && (served || seen == 5'd0)));

`ifdef EARLY_SIGNAL                                      // only for the control, whose way would be too long to be searched: objects of nine bytes with a CRC-8, one after the other, all good
    always_comb assume (!started || (most == 5'd9 && crc == 2'd1 && sure));
    always_comb assume (!rst_n || (on && !off && !clr && !bad && !trip && push == (started && clean && !ahead_ && n < need && came != 6'd9) && good == (came == 6'd9)));
`endif

    `IF_THEN(e_room, live && clean, !refused)
    `IF_THEN(e_whole, on && clean, !broken)
    `IF_THEN(e_all, live && clean && good && came > 6'(crc), crosses)                                                     // so every object with a byte of its own crosses
    `IF_NEXT(e_at_once, live && clean && win, !on || (seen == fine && fine == $past(fine_n)))                             // and in the clock behind the win thread 1 sees all that has waited
    // why
    `IF_THEN(e_else, started && !clean, {ahead_, n} == '0)
    `IF_THEN(e_waits, on && clean && !ahead_, !lead && seen == 5'd0 && n <= need && 8'(fine) <= 8'(n) * 8'(body))
    `IF_THEN(e_lead, on && ahead_, clean && lead && fine == seen)
    `IF_THEN(e_held, on && ahead_ && goes_on, 6'(held) <= 6'd15 + 6'(!served))                                            // each byte that comes is made up for by one that has left
    `IF_THEN(e_came, on, came <= 6'(most))

    c_nine: cover property (@(posedge clk) started && ok && live && clean && win && !ahead_ && most == 5'd9 && crc == 2'd2 && fine == 5'd14);           // two of the longest ones
    c_full: cover property (@(posedge clk) started && ok && live && clean && crosses && held == 5'd16);                                                // not one word was free
    c_after: cover property (@(posedge clk) started && ok && live && ahead_ && crosses && seen != 5'd0 && most == 5'd9 && $past(!ahead_, 12));            // the third one, and the first two are not all gone
endmodule

`ifdef EARLY_ROOM
bind thread_bridge early_props #(.ROOM(`EARLY_ROOM)) u_early (.clk, .rst_n, .clr, .on, .off, .push, .good, .bad, .trip, .lead, .win, .crc_len,
    .refused(u_bridge_props.refused), .fails(u_bridge_props.fails), .gone(u_bridge_props.gone), .broken(u_bridge_props.broken), .crosses(u_bridge_props.crosses),
    .held(u_bridge_props.held), .seen(u_bridge_props.seen), .fine(u_bridge_props.fine), .fine_n(u_bridge_props.fine_n), .came(u_bridge_props.came));
`endif

`default_nettype wire
