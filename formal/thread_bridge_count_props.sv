// thread_bridge: docs/ISA.md, section 8, written down once more: how many words there are, are good and can be seen, as counts instead of pointers, and what happens to any one word.
// Every input is free: what thread 0 writes, receives and reports, what the race decides, and when thread 1 takes a word.  The only things taken for granted are below as
// `B_TAKES; in the proof `joint`, with the real race and any program in both threads, the same lines are assertions.
`default_nettype none
`include "sva.svh"
`ifdef BRIDGE_ALONE
`define B_TAKES(NAME, B)    always_comb assume (!rst_n || (B));
`else
`define B_TAKES(NAME, B)    NAME: assert property (@(posedge clk) (!rst_n || (B)));
`endif

module thread_bridge_count_props (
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

    logic goes_on = 1'b0;
    always_ff @(posedge clk) goes_on <= rst_n && on && !off;
    logic on_was = 1'b0, off_was = 1'b0;
    always_ff @(posedge clk) {on_was, off_was} <= {rst_n && on, off};
    `B_TAKES(b_on, !goes_on || on)                                   // a race ends with `off`, and only so
    `B_TAKES(b_end, !(on_was && off_was) || !on)                     // and then it has ended
    `B_TAKES(b_single, !(push && (good || bad)) && !(good && bad))   // a thread writes one register in a clock, and a report is one or the other

    logic [5:0] all, sound, seen, n_all, n_sound, n_seen;            // words in the bridge; so many of them, from the oldest on, are called good; so many can thread 1 see
    logic       broken, gap, n_broken, n_gap;                        // a byte of this object had no room; something is missing behind the youngest word
    logic       back;                                                // what thread 1 cannot see yet is thrown away
    logic       enters;                                              // a word finds room.  It is lost if not, "also if one is taken in the same clock"
    logic       marks;                                               // the last byte of an object that crosses is marked: word number n_sound - 1, before one leaves
    logic [5:0] end_;                                                // this one
    wire        arrives = on ? push && !off : we;
    wire        leaves  = re && seen != 6'd0;
    always_comb begin
        {n_all, n_sound, n_seen, n_broken, n_gap} = {all, sound, seen, broken, gap};
        {marks, end_} = '0;
        back   = off || clear || (bad && !lead);
        enters = arrives && !broken && all != 6'd16;
        if (enters) begin
            n_all = all + 6'd1;
            n_gap = 1'b0;
        end else if (arrives) begin
            n_gap    = 1'b1;
            n_broken = on;                                           // "An object that has no room is lost as a whole"
        end
        if (!on) begin
            n_sound = n_all;                                         // "Thread 1 can take a word in the clock after thread 0 has written it"
            n_seen  = n_all;
        end else begin
            if (good && !broken && 6'(all - sound) > {4'd0, crc_len}) begin      // "a good report takes its CRC off and marks its last byte"
                n_all   = all - {4'd0, crc_len};
                n_sound = n_all;
                marks   = !off;
                end_    = n_all - 6'd1;
            end else if (good) begin                                 // there is no byte in it, or not all of them
                n_gap = n_gap || all != sound;
                n_all = sound;
            end
            if (bad || trip) begin                                   // "a bad one takes the object back", and so does the loss of the lead
                n_all = n_sound;
                n_gap = 1'b1;
            end
            if (good || bad || trip || back) n_broken = 1'b0;
            if (back) begin
                n_all   = seen;
                n_sound = seen;
                n_gap   = 1'b1;
            end else if (lead || win) n_seen = n_sound;              // "What was found good waits until the slot leads"
        end
        if (leaves) begin
            n_all   = n_all - 6'd1;
            n_sound = n_sound - 6'd1;
            n_seen  = n_seen - 6'd1;
        end
        if (clr) {n_all, n_sound, n_seen, n_broken, n_gap} = '0;     // "Stopping either thread empties the bridge"
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {all, sound, seen, broken, gap} <= '0;
        else        {all, sound, seen, broken, gap} <= {n_all, n_sound, n_seen, n_broken, n_gap};

    // Any one word is followed from its clock on: `ahead` others leave before it.  It is every word at once, because the solver chooses.
    logic       pick, live, missing, ends;                           // something is missing in front of it; it is the last one of its object
    logic [7:0] byte_;
    logic [5:0] ahead, n_ahead;
    any_value u_pick (.Y(pick));
    wire        begins = enters && pick && !live;
    always_comb n_ahead = (begins ? all : ahead) - 6'(leaves);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {live, missing, ends, byte_, ahead} <= '0;
        else begin
            live  <= (begins || (live && !(leaves && ahead == 6'd0))) && n_ahead < n_all;       // else it has left, or was thrown away
            ahead <= n_ahead;
            if (begins) {missing, ends, byte_} <= {gap, !on && wd[8], wd[7:0]};
            else if (marks && ahead == end_) ends <= 1'b1;
        end

    // what the two threads read
    `ALWAYS(a_level, {1'b0, level} == all)
    `ALWAYS(a_there, q[15] == (seen != 6'd0) && (q[15] || q == 16'd0))
    `IF_THEN(a_word, live && ahead == 6'd0 && seen != 6'd0, q == {1'b1, missing, 5'd0, ends, byte_})

    // where the RTL keeps all that, which makes it inductive
    `ALWAYS(a_counts, seen <= sound && sound <= all && all <= 6'd16 && {1'b0, 5'(cp - rp)} == sound && {1'b0, 5'(vp - rp)} == seen && {1'b0, 5'(wp - rp)} == all)
    `ALWAYS(a_marks, cut == broken && hole == gap && (!broken || gap))
    `IF_THEN(a_plain, !on, seen == all && !broken)                   // outside of a race everything can be seen
    wire [3:0] place = rp[3:0] + ahead[3:0];
    `IF_THEN(a_kept, live, ahead < all && mem[place] == {missing, byte_} && last[place] == ends)

    // "An object crosses as a whole or not at all": during a race what waits or can be seen stops at the end of an object, whatever thread 0 is in the middle of.
    // The words from before the race are those that thread 0 has marked itself, or not.
    logic [5:0] older;                                               // so many of them are left
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                         older <= '0;
        else if (clr)                       older <= '0;
        else if (!on)                       older <= n_all;
        else if (leaves && older != 6'd0)   older <= older - 6'd1;
    `ALWAYS(a_older, older <= seen)
    `IF_THEN(a_rest, on && gap && !broken, all == sound)             // behind a hole a new object begins
    wire [3:0] end_sound = cp[3:0] - 4'd1, end_seen = vp[3:0] - 4'd1;
    `IF_THEN(a_whole, on && sound > older, last[end_sound])
    `IF_THEN(a_seen, on && seen > older, last[end_seen])
    for (genvar j = 0; j < 16; j++) begin : g
        wire [3:0] nth = 4'(j) - rp[3:0], front = 4'(j) - 4'd1;
        `IF_THEN(a_part, on && {2'd0, nth} >= sound && {2'd0, nth} < all, !last[j])                             // a word without a report is never called the last one
        `IF_THEN(a_seam, on && {2'd0, nth} > older && {2'd0, nth} < all && mem[j][8], last[front])              // and there is never a hole inside of an object
    end

    `REACH(c_full, on && all == 16 && push && re && seen != 0)
    `REACH(c_sixteen, on && good && !broken && all == 16 && sound == 0 && crc_len == 2'd2 && (win || lead))
    `REACH(c_waits, on && win && !lead && sound == 5 && seen == 0 && mem[3][8])
    `REACH(c_loses, on && !off && bad && !lead && sound == 3 && seen == 2)
    `REACH(c_only, on && good && crc_len == 2'd2 && all - sound == 2 && lead)
    `REACH(c_broken, on && good && broken && lead)
    `REACH(c_refuse, !on && we && all == 16 && re)
    `REACH(c_mark, !on && re && seen != 0 && q[14] && q[8])
    `REACH(c_ends, on && off && all != seen && seen != 0)
endmodule

bind thread_bridge thread_bridge_count_props u_bridge_count_props (.*);

`default_nettype wire
