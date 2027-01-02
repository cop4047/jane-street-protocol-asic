// proto_core during a race: what the units hold at the same time, and the rules by which they work.
//
// `joint` is a large proof, so these properties have one of their own, `agree`.  What it takes for granted is below as `KNOWN; `joint` has the same file, and there these lines are assertions and the others are left out.
`default_nettype none
`include "sva.svh"
`ifdef IN_AGREE
`define KNOWN(NAME, B)      always_comb assume (!rst_n || (B));
`else
`define KNOWN(NAME, B)      NAME: assert property (@(posedge clk) (!rst_n || (B)));
`endif

module agree_props (
    input wire         clk, rst_n, race_on, solo, install, lead, b_cut, s_cut, s_shed,      // of lane 0; b_ the bridge, s_ the data objects
    input wire [4:0]   b_wp, b_cp, b_vp, b_rp, s_wp, s_cp, s_rp,
    input wire [8:0]   b_mem [0:15],
    input wire [7:0]   s_mem [0:15],
    input wire [511:0] rules,
    input wire         credible,             // of the learner
    input wire [7:0]   unit_n,
    input wire [15:0]  unit_d,
    input wire [1:0]       drain, drained,
    input wire [1:0]       kill,             // the thread starts again, with all registers cleared: core_env.sv
    input wire [1:0][2:0]  slot,
    input wire [1:0][3:0]  dict_a,
    input wire [1:0][15:0] rule_q
);
    wire [4:0] b_fresh = b_wp - b_cp, s_fresh = s_wp - s_cp, s_valid = s_cp - s_rp;          // bytes that no report has judged; those that one has called good
    wire [4:0] b_held = b_wp - b_rp, s_held = s_wp - s_rp;
    logic      front;                        // the front of this object was pushed out of the ring: as in joint_props
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                        front <= 1'b0;
        else if (!race_on || s_fresh == 0) front <= 1'b0;
        else                               front <= front || (s_shed && s_valid == 0);
    wire       same = race_on && solo && !b_cut && !s_cut && !front;
    `KNOWN(k_bridge, b_fresh <= b_held && b_held <= 5'd16)
    `KNOWN(k_ring, s_fresh <= s_held && s_held <= 5'd16)
    `KNOWN(k_drained, (drained & ~drain) == 2'b00)                   // race_contract.sv: s_drained
    `KNOWN(k_bytes, !same || b_fresh == s_fresh)
`ifdef IN_AGREE
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    // What thread 0 receives goes two ways, to uo6 and to thread 1.  `joint` says that an object has the same length on both.  Here: the same bytes, the youngest one in both, the one before it, and so on.
    for (genvar i = 0; i < 16; i++) begin : g_same
        wire [3:0] b_at = b_wp[3:0] - 4'd1 - 4'(i), s_at = s_wp[3:0] - 4'd1 - 4'(i);
        `IF_THEN(a_same_value, same && 5'(i) < b_fresh, b_mem[b_at][7:0] == s_mem[s_at])
    end
    // While the rules of thread 0 lead, thread 1 sees every word that was found good: none waits, so a bad report takes back nothing but its own object.
    `IF_THEN(a_nothing_waits, race_on && solo && lead, b_cp == b_vp)
    // "Writes are ignored during a race": no program changes a rule while others work by it.  The learner fills slot 7, "whose DO_ID stays".
    logic         locked = 1'b0, filled = 1'b0;
    logic [511:0] rules_were;
    always_ff @(posedge clk) {locked, filled, rules_were} <= {rst_n && race_on, install, rules};
    `IF_THEN(a_locked, locked, rules[447:0] == rules_were[447:0] && rules[479:472] == rules_were[479:472])
    `IF_THEN(a_slot_7, locked && !filled, rules[511:448] == rules_were[511:448])
    // And what it fills in is a rule that programs can work by.  A slot without ticks stops whoever waits for one, and that was a bug of examples/bridge.s once: no verdict ever makes such a slot.
    // (The way to a verdict is too long for a cover.  That these say something is shown by two of FAULTS in run.py.)
    always_comb assume (!rst_n || !credible || (unit_n != 8'd0 && {8'd0, unit_n} <= unit_d));          // learner_props.sv: a_credible, a_unit
    wire [63:0] learned = rules[511:448];
    wire [1:0]  kind    = learned[41:40];
    `IF_THEN(a_it_ticks, filled, learned[23:16] != 8'd0 && {8'd0, learned[23:16]} <= learned[15:0])
    `IF_THEN(a_it_is_plain, filled, learned[47:42] == {4'd8, 2'd0} && !learned[60] && !learned[62] && learned[61] == (kind == 2'd1) && !(kind == 2'd1 && learned[63]))      // words of 8 bits, no line code, no CRC; a clocked one has its highest bit first, and neither its clock nor its data are inverted
    `IF_THEN(a_it_is_framed, filled && kind == 2'd1, learned[33:32] == 2'd3 || learned[35:34] == 2'd3 || learned[37:36] == 2'd3 || learned[39:38] == 2'd3)      // and has a frame signal
    // A program reads the rule of its slot during a race, word by word and as slowly as it likes: reread_props.sv is about the time outside of one.  The words that it has are those of the slot, all of them, also of slot 7.  For the learner fills
    // that one in a single clock and thread 1 starts again in the same one, so nobody has words of two verdicts; and thread 0 never has an odd slot.  A sender can choose another slot while it reads, and then the words belong to two.
    logic        any_who, who, reads;
    any_value u_who (.Y(any_who));
    any_value u_reads (.Y(reads));
    always_ff @(posedge clk) if (!started) who <= any_who;
    logic [2:0]  m, from;                    // so many words are read, of this slot
    logic [63:0] got;
    wire         sees = race_on && reads && dict_a[who] == {2'b00, m[1:0]} && (m == 3'd0 || slot[who] == from);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                     {m, from, got} <= '0;
        else if (!race_on || kill[who]) m <= 3'd0;
        else if (sees && m == 3'd3)     m <= 3'd0;
        else if (sees) begin
            m <= m + 3'd1;
            if (m == 3'd0) from <= slot[who];
            got[{m[1:0], 4'd0} +: 16] <= rule_q[who];
        end
    `IF_THEN(a_one_rule, sees && m == 3'd3, {rule_q[who], got[47:0]} == rules[{from, 6'd0} +: 64])
    `IF_THEN(a_its_slot, race_on && m != 3'd0 && !(solo && who), slot[who] == from)                      // a receiver keeps its slot until it starts again
    `IF_THEN(a_even, race_on, !slot[0][0])
    for (genvar i = 0; i < 3; i++) begin : g_read
        `IF_THEN(a_read, race_on && m > 3'(i), got[16*i +: 16] == rules[{from, 2'(i), 4'd0} +: 16])
    end
    `IF_THEN(a_reader, started, m <= 3'd3 && (m == 3'd0 || who || !from[0]))
    `REACH(c_read, sees && m == 3'd3 && from == 3'd7 && got[15:0] == 16'hA5A5 && !$past(reads))
    `REACH(c_written, !locked && started && rules != rules_were && race_on)
    `REACH(c_same, same && b_fresh == 5'd2 && b_mem[0][7:0] == 8'hA5)
`endif
endmodule

bind proto_core agree_props u_agree (.clk, .rst_n, .race_on, .solo, .install, .lead(lead[0]), .b_cut(u_bridge.cut), .s_cut(u_stream.cut[0]), .s_shed(u_stream.g_ring[0].shed),
    .b_wp(u_bridge.wp), .b_cp(u_bridge.cp), .b_vp(u_bridge.vp), .b_rp(u_bridge.rp), .s_wp(u_stream.g_ring[0].wp), .s_cp(u_stream.g_ring[0].cp), .s_rp(u_stream.g_ring[0].rp),
    .b_mem(u_bridge.mem), .s_mem(u_stream.g_ring[0].mem), .rules(u_dict.mem), .credible(u_learner.result[8]), .unit_n(u_learner.unit_n), .unit_d(u_learner.unit_d),
    .drain, .drained, .kill, .slot, .dict_a, .rule_q);

`default_nettype wire
