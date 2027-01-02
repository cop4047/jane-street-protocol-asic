// rule_dict: two threads that both write rules, each into a slot of its own.  docs/HOST.md, "Replace a rule".
//
// "If both threads write a word in the same clock, thread 0 wins": the word of thread 1 is lost, also if the two slots differ, and thread 1 is not told.  whole_props.sv gives up there (its control `whole_lost`).  A writer can find out by
// itself: it reads each word back, and writes it again until it is there.  In this order: 0 in rule_d, rule_n, rule_line, rule_frame, and then rule_d.  Then no lock is needed, and nothing is assumed of when the other thread writes:
//
//   from the moment on in which the first word has been read back, the slot is empty or has the whole new rule, for both threads, wherever the writing stops (k_whole);
//   when all five have been read back, the rule is there and stays (k_there);
//   and a word is lost only if thread 0 writes one in the very same clock, so each write of thread 0 costs at most one more try (k_arrives).
//
// The two threads must not write into ONE slot, and slot 7 must not get a verdict of the learner: then the follower gives up.  A writer that reads nothing back can have half a rule in its slot (the control `checked_blind`).
`default_nettype none
`include "sva.svh"

module checked_props (
    input wire             clk, rst_n, install,
    input wire [1:0][2:0]  slot,
    input wire [1:0]       we,
    input wire [1:0][3:0]  a,
    input wire [1:0][15:0] wd, q,
    input wire [1:0][63:0] rule,
    input wire [7:0]       valid,
    input wire [511:0]     mem
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    logic        begins, any_who, who;       // either thread, any slot, any rule
    logic [2:0]  any_slot, here;
    logic [63:0] any_rule, want;
    any_value u_begins (.Y(begins));
    any_value u_who (.Y(any_who));
    any_value #(.WIDTH(3)) u_slot (.Y(any_slot));
    any_value #(.WIDTH(64)) u_rule (.Y(any_rule));
    always_ff @(posedge clk) if (!started) {who, here, want} <= {any_who, any_slot, any_rule};

    logic [2:0]  n;                          // so many of the five words have been read back
    wire  [1:0]  word_ = n[1:0];             // 0, 1, 2, 3, and 0 again
    wire  [15:0] next_ = n == 3'd0 ? 16'd0 : want[{word_, 4'd0} +: 16];
    wire         at_it = slot[who] == here && a[who] == {2'b00, word_};
    wire         mine  = we[who] && slot[who] == here;
    wire         right = mine && n < 3'd5 && a[who][1:0] == word_ && wd[who] == next_;          // it writes the word, for the first time or once more
`ifdef CHECKED_BLIND
    wire         there = right;              // it takes for granted that the word has arrived
`else
    wire         there = !we[who] && at_it && q[who] == next_;                                  // `sget`, and it is the word
`endif
    wire         spoilt = (we[!who] && slot[!who] == here) || (install && here == 3'd7) || (mine && !right);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                                                  n <= '0;
        else if (spoilt)                                             n <= '0;
        else if (there && n < 3'd5 && (n != 3'd0 || begins))         n <= n + 3'd1;

    for (genvar l = 0; l < 2; l++) begin : g
        `IF_THEN(k_whole, n != 3'd0 && slot[l] == here && valid[here], rule[l] == want)         // what both threads, and with them the race, see of the slot
    end
    `IF_THEN(k_empty, n >= 3'd1 && n <= 3'd3, !valid[here])
    `IF_THEN(k_there, n == 3'd5, mem[{here, 6'd0} +: 64] == want)
    `IF_NEXT(k_arrives, right && !spoilt && !(who && we[0]), mem[{here, $past(word_), 4'd0} +: 16] == $past(next_))
    // why: the words that have been read back are there, and word 0 is 0 or the new one
`ifndef CHECKED_BLIND                        // there it would fail first, before anybody can see the slot
    for (genvar i = 1; i < 4; i++) begin : g_word
        `IF_THEN(k_word, n > 3'(i), mem[{here, 6'd0} + 9'(16 * i) +: 16] == want[16*i +: 16])
    end
    `IF_THEN(k_first, n == 3'd4, mem[{here, 6'd0} +: 16] == 16'd0 || mem[{here, 6'd0} +: 16] == want[15:0])
`endif
    `IF_THEN(k_n, started, n <= 3'd5)

`ifndef CHECKED_BLIND
    logic [1:0] again;                       // words that were lost
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) again <= '0;
        else        again <= (n == 3'd0 || spoilt) ? 2'd0 : again + 2'(right && who && we[0] && !(&again));
    c_again: cover property (@(posedge clk) started && ok && n == 3'd5 && who && again == 2'd2 && want == 64'h1023_8801_1101_1388 && slot[0] != here && valid[slot[0]]);      // two words had to be written twice, and the other slot is full
    c_both: cover property (@(posedge clk) started && ok && n == 3'd4 && right && who && we[0] && slot[0] != here && !valid[here]);
`endif
endmodule

bind rule_dict checked_props u_checked (.clk, .rst_n, .install, .slot, .we, .a, .wd, .q, .rule, .valid, .mem);

`default_nettype wire
