// rule_dict: a program reads the rule of a slot, word by word, while the other thread replaces it.  docs/ISA.md, section 7; docs/HOST.md, "Replace a rule".
//
// whole_props.sv is about the race, which sees all 64 bits at once.  A program does not: `sget` gives one word, and the slot can change between two of them.  The dictionary has no lock, and needs none, for a load of the kind of whole_props.sv,
// with 0 in word 0 first, wherever it is when the reading begins and wherever it stops:
//
//   rule_d, rule_n, rule_line, rule_frame in four clocks one after the other: if the first word is not 0, the four are one rule, the one that was there or the whole new one.  The writer goes the same way, at most one word in a
//   clock, and never overtakes.
//   A reader that takes its time reads rule_d once more.  If that is the same as before and the two rules differ in it, the four are one rule as well, and it is still there.
//
// A slow reader without the fifth word can have words of two rules (the control `reread_four`), and so can one with it if both rules have the same rate (the control `reread_slow`).
//
// Nothing is assumed of the writers.  The reader gives up if the slot gets a word that does not belong to this load, or a verdict of the learner: slot 7 during a race with RACE_AUTO is left out.
`default_nettype none
`include "sva.svh"

module reread_props (
    input wire             clk, rst_n,
    input wire [1:0][2:0]  slot,
    input wire [1:0][3:0]  a,
    input wire [1:0][15:0] q,
    input wire [511:0]     mem,
    // whole_props.sv: the slot, the new rule, how many of its eight words are written, and what is written in this clock
    input wire [2:0]       here,
    input wire [63:0]      want,
    input wire [3:0]       n,
    input wire             begins, mine, right, spoilt
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    logic        any_who, who, reads;        // the reader, either thread, and when it reads
    any_value u_who (.Y(any_who));
    any_value u_reads (.Y(reads));
    always_ff @(posedge clk) if (!started) who <= any_who;

    logic [2:0]  m;                          // so many words are read
    logic        clean, slow;                // the slot got nothing but this load since the first one; there was a clock without a read
    logic [63:0] got, old;                   // what the program has; what was in the slot when it began
    wire         sees = reads && slot[who] == here && a[who] == {2'b00, m[1:0]};
    wire  [63:0] now  = mem[{here, 6'd0} +: 64];
    wire         untouched = !spoilt && (!mine || (right && (n != 4'd0 || begins)));
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {m, clean, slow, got, old} <= '0;
        else if (m == 3'd0) begin
            slow <= 1'b0;
            if (sees) {m, clean, old, got} <= {3'd1, untouched, now, 48'd0, q[who]};
        end else begin
            clean <= clean && untouched;
            if (!sees)           slow <= 1'b1;
            else if (m == 3'd4)  m <= 3'd0;
            else begin
                m <= m + 3'd1;
                got[{m[1:0], 4'd0} +: 16] <= q[who];
            end
        end
    wire        reading = m != 3'd0 && clean && got[15:0] != 16'd0;
    wire [63:0] four = {q[who], got[47:0]};

`ifdef REREAD_FOUR
    wire quick = 1'b1;
`else
    wire quick = !slow;
`endif
`ifdef REREAD_SLOW
    wire apart = 1'b1;
`else
    wire apart = old[15:0] != want[15:0];
`endif
    `IF_THEN(r_four, reading && sees && m == 3'd3 && quick, four == old)                                       // `old` is what was there in the clock of the first read: the old rule, or the new one if it was there already
    `IF_THEN(r_again, reading && sees && m == 3'd4 && q[who] == got[15:0] && apart, got == old && got == now)

`ifndef REREAD_FOUR
`ifndef REREAD_SLOW
    // why
    logic        new_;                       // the load had its word 0 in place when the reading began
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                 new_ <= 1'b0;
        else if (m == 3'd0 && sees) new_ <= n >= 4'd5;
    `IF_THEN(i_m, started, m <= 3'd4)
    `IF_THEN(i_first, reading, got[15:0] == old[15:0])
    `IF_THEN(i_new, reading && new_, old == want && n >= 4'd5)
    `IF_THEN(i_pace, reading && !new_ && !slow, n <= {1'b0, m})      // no more words written than read
    for (genvar i = 0; i < 4; i++) begin : g_word
        `IF_THEN(i_there, reading && !new_ && n <= 4'(i), now[16*i +: 16] == old[16*i +: 16])                // the load has not come so far
        `IF_THEN(i_word, reading && m > 3'(i) && (new_ || n == 4'd0 || !slow), got[16*i +: 16] == old[16*i +: 16])
    end
    c_old: cover property (@(posedge clk) started && ok && reading && sees && m == 3'd3 && !slow && n == 4'd3 && four == 64'h1023_8801_1101_1388);        // the writer is right behind, and the rule is no longer there
    c_new: cover property (@(posedge clk) started && ok && reading && sees && m == 3'd3 && !slow && new_ && n == 4'd8);
    c_torn: cover property (@(posedge clk) started && ok && reading && sees && m == 3'd4 && slow && got[63:48] != old[63:48] && got[31:16] == old[31:16] && got[31:16] != want[31:16]);        // it has words of two rules, and word 0 says so
`endif
`endif
endmodule

bind rule_dict reread_props u_reread (.clk, .rst_n, .slot, .a, .q, .mem,
    .here(u_whole.here), .want(u_whole.want), .n(u_whole.n), .begins(u_whole.begins), .mine(u_whole.mine), .right(u_whole.right), .spoilt(u_whole.spoilt));

`default_nettype wire
