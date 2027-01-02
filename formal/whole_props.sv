// rule_dict: a rule is four words, and a program needs four instructions to write it.  Can anybody see half of it?  docs/ISA.md, section 7; docs/HOST.md, "Replace a rule".
//
// Yes, if it is written once, from word 0 on, as examples/rules.s does it: with word 0 the slot counts as full, and words 1 to 3 are still those of the rule before it (the control `whole_once`).  A load that stops in between leaves that
// behind, and the next race takes it.  No, if the rule is written twice, the first time with 0 in word 0: then at any moment the slot is empty or has the whole new rule, for every thread, wherever the writing stops.
//
// One writer and one slot are followed, any, and one rule, any.  Nothing is assumed of the others.  Instead a follower gives up if somebody else writes into the slot, if the verdict of the learner comes into it, or if the other thread
// wins a conflict: "If both threads write a word in the same clock, thread 0 wins", so a word of thread 1 is lost also if thread 0 writes into ANOTHER slot.  Thread 1 is not told (the control `whole_lost`).
`default_nettype none
`include "sva.svh"

module whole_props (
    input wire             clk, rst_n, install,
    input wire [1:0][2:0]  slot,
    input wire [1:0]       we,
    input wire [1:0][3:0]  a,
    input wire [1:0][15:0] wd,
    input wire [1:0][63:0] rule,
    input wire [7:0]       valid,
    input wire [511:0]     mem
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    logic        begins, any_who, who;
    logic [2:0]  any_slot, here;
    logic [63:0] any_rule, want;
    any_value u_begins (.Y(begins));
    any_value u_who (.Y(any_who));
    any_value #(.WIDTH(3)) u_slot (.Y(any_slot));
    any_value #(.WIDTH(64)) u_rule (.Y(any_rule));
    always_ff @(posedge clk) if (!started) {who, here, want} <= {any_who, any_slot, any_rule};

    logic [3:0]  n;                          // so many of the eight words are written
    wire         mine  = we[who] && slot[who] == here;
`ifdef WHOLE_ONCE
    wire  [15:0] next_ = want[{n[1:0], 4'd0} +: 16];
`else
    wire  [15:0] next_ = n == 4'd0 ? 16'd0 : want[{n[1:0], 4'd0} +: 16];
`endif
    wire         right = mine && n < 4'd8 && a[who][1:0] == n[1:0] && wd[who] == next_;
`ifdef WHOLE_LOST
    wire         other = we[!who] && slot[!who] == here;
`else
    wire         other = we[!who] && (slot[!who] == here || (who && we[1]));
`endif
    wire         spoilt = other || (install && here == 3'd7);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                         n <= '0;
        else if (spoilt || (mine && !right)) n <= '0;
        else if (right && (n != 4'd0 || begins)) n <= n + 4'd1;

    `IF_THEN(w_empty, n >= 4'd1 && n <= 4'd4, !valid[here])          // not even the old rule
    `IF_THEN(w_kept, n >= 4'd5, mem[{here, 6'd0} +: 64] == want)
    for (genvar l = 0; l < 2; l++) begin : g
        `IF_THEN(w_whole, n != 4'd0 && slot[l] == here && valid[here], rule[l] == want)          // what both threads, and with them the race, see of the slot
    end
    `IF_THEN(w_valid, n >= 4'd5, valid[here] == (want[15:0] != 16'd0))
    // why: the words that are there already
`ifndef WHOLE_LOST                           // there it would fail first, before anybody can see the slot
    for (genvar i = 1; i < 4; i++) begin : g_word
        `IF_THEN(w_word, n > 4'(i), mem[{here, 6'd0} + 9'(16 * i) +: 16] == want[16*i +: 16])
    end
`endif
    `IF_THEN(w_n, started, n <= 4'd8)

`ifndef WHOLE_ONCE
    c_replaced: cover property (@(posedge clk) started && ok && n == 4'd8 && who && slot[0] == here && rule[0] == 64'h1023_8801_1101_1388 && $past(n == 4'd0 && valid[here], 8));
    c_stopped: cover property (@(posedge clk) started && ok && n == 4'd3 && !valid[here] && $past(n == 4'd3, 2) && mem[{here, 6'd0} + 9'd48 +: 16] != want[63:48]);
`endif
endmodule

bind rule_dict whole_props u_whole (.clk, .rst_n, .install, .slot, .we, .a, .wd, .rule, .valid, .mem);

`default_nettype wire
