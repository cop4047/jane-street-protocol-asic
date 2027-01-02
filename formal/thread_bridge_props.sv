// thread_bridge: from docs/ISA.md, section 8.
//
// 1. Any one word that found room is followed.  It comes to thread 1 once, in its turn, with its byte, with bit 8 if it is the last one of its object and with bit 14 if something is missing in
//    front of it; or it is taken back as a whole with its object.  Of a race, thread 1 gets only what a report has called good and what was received by rules that led then or later.
// 2. "An object crosses as a whole or not at all": behind a word of a race that is not the last one, the next one of its object is there already.  bridge.s takes that for granted.
// 3. No hole in silence.  Any one place where something was lost is followed, too: the next word that thread 1 gets from behind it has bit 14.
//
// The queue is counted here in words: `held`, of them `fine` ones that a report has called good, of them `seen` ones that thread 1 can take.  Nothing of the decisions is taken from the RTL.
// This is not the bridge of bridge_contract.sv, which moves bytes between the FIFOs of the host and was a sketch from before this RTL.
`default_nettype none
`include "sva.svh"

module thread_bridge_props (
    input wire        clk, rst_n, clr, we, on, off, push, good, bad, lead, win, trip, clear, re,
    input wire [8:0]  wd,
    input wire [1:0]  crc_len,
    input wire [15:0] q,
    input wire [4:0]  level,
    // the inside
    input wire [4:0]  wp, cp, vp, rp,
    input wire        cut, hole,
    input wire [15:0] last,
    input wire [8:0]  mem [0:15]
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    // What proto_race and the threads guarantee.  Alone it is assumed; in `joint`, with both units and any program, the same lines are assertions.
    logic was = 1'b0;
    always_ff @(posedge clk) was <= rst_n && on && !off && !clr;
`ifdef BRIDGE_ALONE
`define TAKEN(NAME, B)      always_comb assume (!rst_n || (B));
`else
`define TAKEN(NAME, B)      NAME: assert property (@(posedge clk) (!rst_n || (B)));
`endif
    `TAKEN(b_end, !was || on)                                        // a race ends with `off`, and only so
    `TAKEN(b_single, !(push && (good || bad)))                       // a thread writes one register in a clock
    `TAKEN(b_report, !(good && bad))

    // ------------------------------------------------------------------ the queue, from the text
    logic [4:0] held, fine, seen;
    logic       broken;                      // a word of the object that is on its way had no room, so the others are of no use
    logic       gap;                         // something is missing behind the last word that found room
    wire        live    = on && !off;
    wire        gone    = re && seen != 5'd0;
    wire        comes   = on ? push && !off : we;                                      // "Ignored during a race"
    wire        room    = comes && held != 5'd16 && !broken;                           // "A word that finds the bridge full is lost, also if one is taken in the same clock"
    wire        refused = comes && !room;
    wire [4:0]  fresh   = held - fine;                                                 // of the object that nobody has judged yet
    wire        crosses = live && good && !broken && fresh > {3'd0, crc_len};
    wire [4:0]  fine_n  = crosses ? held - {3'd0, crc_len} : fine;                     // "a good report takes its CRC of 8 or 16 bits off"
    wire        judged  = live && (good || bad || trip);
    wire        fails   = on && (off || clear || (bad && !lead));                      // the rules have not won, or the race is over: what thread 1 cannot see yet was for nothing
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       {held, fine, seen, broken, gap} <= '0;
        else if (clr)     {held, fine, seen, broken, gap} <= '0;                       // "Stopping either thread empties the bridge"
        else begin
            if (fails)    {held, fine, seen, broken} <= {{3{seen - 5'(gone)}}, 1'b0};
            else if (on) begin
                held   <= (judged ? fine_n : held + 5'(room)) - 5'(gone);
                fine   <= fine_n - 5'(gone);
                seen   <= ((lead || win) ? fine_n : seen) - 5'(gone);                  // "What was found good waits until the slot leads"
                broken <= !judged && (broken || refused);
            end else      {held, fine, seen} <= {3{held + 5'(room) - 5'(gone)}};
            if (refused || fails || (live && (bad || trip)) || (live && good && !crosses && fresh != 5'd0)) gap <= 1'b1;
            else if (room) gap <= 1'b0;
        end
    `ALWAYS(a_counts, 5'(wp - rp) == held && 5'(cp - rp) == fine && 5'(vp - rp) == seen && cut == broken && hole == gap)
    `ALWAYS(a_order, seen <= fine && fine <= held && held <= 5'd16)
    `ALWAYS(a_level, level == held)
    `IF_THEN(a_plain, !on, seen == held && !broken)                  // outside of a race a word can be taken in the clock behind that in which it was written
    `IF_THEN(a_broken, broken, gap)
    `IF_THEN(a_inside, fresh != 5'd0 && gap, broken)
    `ALWAYS(a_there, q[15] == (seen != 5'd0) && q[13:9] == 5'd0)
    `IF_THEN(a_empty, seen == 5'd0, q == 16'd0)                      // "0 if there is none"

    // ------------------------------------------------------------------ 1. and 2.  any one word on its way
    logic       pick, follow, raced, first, final_, mark, proven, led;
    any_value u_pick (.Y(pick));
    logic [7:0] val;
    logic [4:0] ahead;                       // so many words leave before it
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)   {follow, raced, first, final_, mark, proven, led, val, ahead} <= '0;
        else if (clr) follow <= 1'b0;
        else if (!follow) begin
            if (pick && room && !fails && !judged)
                {follow, raced, first, final_, mark, proven, led, val, ahead} <= {1'b1, on, fresh == 5'd0, !on && wd[8], gap, 2'b00, wd[7:0], held - 5'(gone)};
        end else if ((gone && ahead == 5'd0) || (fails && ahead >= seen) || (judged && ahead >= fine_n)) follow <= 1'b0;       // it leaves, is thrown away, or was bad or a CRC
        else begin
            if (crosses && ahead >= fine)                 {proven, final_} <= {1'b1, ahead == fine_n - 5'd1};                    // "and marks its last byte"
            if (on && (lead || win) && ahead < fine_n)    led <= 1'b1;
            ahead <= ahead - 5'(gone);
        end
    wire [4:0] at_ = rp + ahead;
    `IF_THEN(a_kept, follow, ahead < held && mem[at_[3:0]] == {mark, val} && last[at_[3:0]] == final_)
    `IF_THEN(a_out, follow && ahead == 5'd0 && seen != 5'd0, q == {1'b1, mark, 5'd0, final_, val})
    `IF_THEN(a_proven, follow && raced, proven == (ahead < fine) && (ahead >= seen || (proven && led)))
    `IF_THEN(a_unjudged, follow && raced && !proven, !final_)         // nobody knows where an object ends before its report
    `IF_THEN(a_at_once, follow && !raced, ahead < seen)               // "Thread 1 can take a word in the clock after thread 0 has written it"
    `IF_THEN(a_next, follow && raced && !final_ && ahead < fine, ahead + 5'd1 < fine)
    `IF_THEN(a_whole, follow && raced && !final_ && ahead < seen, ahead + 5'd1 < seen)
    `IF_THEN(a_front, follow && raced && !first, !mark)              // a hole is never in the middle of an object

    // ------------------------------------------------------------------ what a user is promised about the size: "it can have up to 16 bytes, with its CRC"
    logic [5:0] came;                        // bytes of this object so far, those without room as well; it stops at 63
    logic [4:0] space;                       // free words when its first byte came
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                              {came, space} <= '0;
        else if (clr || !live || fails || judged) came <= '0;
        else if (push) begin
            if (came == 6'd0)     space <= 5'd16 - held;
            if (came != 6'd63)    came  <= came + 6'd1;
        end
    `IF_THEN(a_object, on, came == 6'd0 ? (fresh == 5'd0 && !broken) : (broken || 6'(fresh) == came))
    `IF_THEN(a_space, on && came != 6'd0, space <= 5'd16 && (broken || 6'(held) + 6'(space) <= 6'd16 + came))
    `IF_THEN(a_fits, on && came != 6'd0 && came <= 6'(space), !broken)                                       // what had room when it began is never refused, whatever thread 1 does meanwhile
    `IF_THEN(a_fits_out, live && good && came > 6'(crc_len) && came <= 6'(space), crosses && 6'(fine_n - fine) == came - 6'(crc_len))      // and crosses with all its bytes but the CRC
    `IF_THEN(a_all_of_it, crosses, 6'(fresh) == came && came <= 6'd16)                                         // what crosses is all that was received; one of 17 bytes never does

    // ------------------------------------------------------------------ 3.  any one hole
    logic       pick_h, owes;
    any_value u_hole (.Y(pick_h));
    logic [4:0] place;                       // so many words are in front of the hole
    wire [4:0]  held_n = (fails ? seen : judged ? fine_n : held + 5'(room && !clr)) - 5'(gone);                                   // words behind this clock
    wire        loses  = refused || (fails && (held != seen || room)) || (judged && (bad || trip) && (fresh != 5'd0 || room)) || (judged && good && !crosses && fresh != 5'd0);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)   {owes, place} <= '0;
        else if (clr) owes <= 1'b0;
        else if (!owes) begin
            if (pick_h && loses) {owes, place} <= {1'b1, held_n};
        end else if (gone && place == 5'd0) owes <= 1'b0;             // it was told: a_told
        else place <= (place - 5'(gone) > held_n) ? held_n : place - 5'(gone);           // what was in front of it can be taken back, too
    wire [4:0] behind = rp + place;
    `IF_THEN(a_debt, owes, place <= held && (place == held ? gap : mem[behind[3:0]][8]))
    `IF_THEN(a_between, owes, place <= fine || (broken && place == held))        // in front of an object, or behind what is left of a broken one
    `IF_THEN(a_told, owes && gone && place == 5'd0, q[15:14] == 2'b11)

    // ------------------------------------------------------------------ "Look at the level first if a word must not be lost": outside of a race, after any look, as many words find room as were free then, whatever thread 1 does
    logic       pick_look;
    any_value u_look (.Y(pick_look));
    logic [4:0] free_;                       // of these so many are still to come
    wire  [4:0] free_now = pick_look ? 5'd16 - level : free_;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)         free_ <= '0;
        else if (on || clr) free_ <= '0;
        else                free_ <= free_now - 5'(we && free_now != 5'd0);
    `IF_THEN(a_look, !on && we && free_now != 5'd0, room)
    `IF_THEN(a_free, !on, 6'(free_) + 6'(held) <= 6'd16)

    `REACH(c_out, follow && raced && gone && ahead == 5'd0 && final_ && !first && val == 8'hA5)
    `REACH(c_crc, crosses && crc_len == 2'd2 && follow && ahead == fine_n)
    `REACH(c_wins, live && win && !lead && fine != seen && seen != 5'd0)
    `REACH(c_back, live && fails && fine > seen && seen != 5'd0)
    `REACH(c_full, live && good && crosses && held == 5'd16 && seen == 5'd0)
    `REACH(c_longest, crosses && came == 6'd16 && crc_len == 2'd2 && space == 5'd16)
    `REACH(c_too_long, live && good && came == 6'd17 && space == 5'd16 && !crosses && lead)     // one byte more than an empty bridge has room for
    `REACH(c_refused, live && refused && !broken)
    `REACH(c_same, !on && refused && gone)
    `REACH(c_look, !on && we && free_ == 5'd1 && !pick_look && held == 5'd15)
    `REACH(c_hole, owes && gone && place == 5'd0 && !on && fresh == 5'd0 && $past(on, 2))
    `REACH(c_over, on && off && broken)
endmodule

bind thread_bridge thread_bridge_props u_bridge_props (.*);

`default_nettype wire
