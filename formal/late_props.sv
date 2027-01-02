// rule_dict, proto_race, do_stream, thread_bridge: what if four fields of a rule reach the race and the data objects a clock too late?  tb/mutation_test.py, EQUIVALENT; docs/VERIFICATION.md.
//
// proto_core takes `clocked`, `has_crc`, `crc_id` and `do_id` out of the rule of a lane, in the same clock.  The changes that put a register into one of these wires are noticed by no test, and the list says that they make no difference.
// This is the proof, for all of it at once and not unit by unit: the four units twice, each time with a dictionary of their own, and the same threads, pins, host and learner for both.  In the second one the solver chooses which of the fields
// of which lane are late, any of the 256 sets, also none and all.  Then everything that leaves the four units is the same in both, in every clock (l_race, l_threads, l_rules, l_uo6, l_bridge), and so are all of their registers.  So the rest of
// the chip, which sees nothing else of them, does the same in both, and with it what it gives back: that is why the same inputs for both are enough.
//
// `strip` and `crc_len` are not among them: in the first clock of a rule they can differ.  They are wires between the units, and nobody uses them then.  The reason is in i_new: whoever has a new rule has no bytes, no points and no lead.
//
// Two clocks are too many (the control `late_2`).  For these units; whether a thread could be so fast is not asked.
//
// Taken for granted, and proven in `joint`: a thread does one thing in a clock, and one that waits for its last frame does none (t_one and t_held in race_props.sv).
`default_nettype none
`include "sva.svh"

module late_view #(                         // all words of a store side by side
    parameter int W = 8
) (
    input  wire  [W-1:0]       mem [0:15],
    output logic [15:0][W-1:0] all
);
    always_comb for (int i = 0; i < 16; i++) all[i] = mem[i];
endmodule

module late_props (
    input wire             clk, rst_n,
    input wire [1:0]       run, race_we, push, dict_wr, baud_wr,
    input wire [1:0][15:0] d,
    input wire [1:0][3:0]  a,
    input wire             edg, bridge_wr, re, ln_done, ln_ok,
    input wire [7:0]       unit_n,
    input wire [15:0]      unit_d,
    input wire [11:0]      line
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    logic [1:0][3:0] any_late, late;         // of each lane: clocked, has_crc, crc_id, do_id
    any_value #(.WIDTH(8)) u_late (.Y(any_late));
    always_ff @(posedge clk) if (!started) late <= any_late;

    wire [1:0]       on, solo, off, tx, leader, ln_arm, install, flip;
    wire [1:0][15:0] now, bridge_q;
    wire [1:0][4:0]  words;
    for (genvar c = 0; c < 2; c++) begin : g
        logic [1:0]       lead, drain, kill, cut, drained, bad, good, works, win, trip, clear;
        logic [1:0][2:0]  slot;
        logic [1:0][15:0] race_q, rule_q;
        logic [1:0][63:0] rule;
        logic [7:0]       valid;
        logic [1:0][4:0]  level;
        logic [1:0][1:0]  strip, crc_len;
        rule_dict u_dict (.clk, .rst_n, .slot, .we(on[c] ? 2'b00 : dict_wr), .a, .wd(d), .q(rule_q), .rule, .valid, .install(install[c]), .flip(flip[c]), .unit_n, .unit_d, .line);
        // the wires of proto_core, and in the second copy a register in some of them, without a reset, as tb/mutation_test.py makes it
        logic [1:0]       clocked, has_crc;
        logic [1:0][1:0]  crc_id, mode;
        logic [1:0][7:0]  do_id;
        logic [1:0][11:0] is, was;
`ifdef LATE_TWO
        logic [1:0][11:0] between;
`endif
        for (genvar l = 0; l < 2; l++) begin : g_lane
            assign mode[l] = rule[l][41:40];
            assign is[l]   = {rule[l][41:40] == 2'd1, rule[l][60], rule[l][59:58], rule[l][31:24]};
`ifdef LATE_TWO
            always_ff @(posedge clk) {was[l], between[l]} <= {between[l], is[l]};
`else
            always_ff @(posedge clk) was[l] <= is[l];
`endif
            assign clocked[l] = (c == 1 && late[l][3]) ? was[l][11]  : is[l][11];
            assign has_crc[l] = (c == 1 && late[l][2]) ? was[l][10]  : is[l][10];
            assign crc_id[l]  = (c == 1 && late[l][1]) ? was[l][9:8] : is[l][9:8];
            assign do_id[l]   = (c == 1 && late[l][0]) ? was[l][7:0] : is[l][7:0];
        end
        proto_race u_race (.clk, .rst_n, .run, .edg, .we(race_we), .d, .q(race_q), .on(on[c]), .solo(solo[c]), .off(off[c]), .slot, .leader(leader[c]), .lead, .drain, .kill, .valid,
                           .clocked, .has_crc, .crc_id, .push, .level, .cut, .drained, .bad, .good, .works, .strip, .crc_len, .win, .trip, .clear,
                           .ln_done, .ln_ok, .ln_arm(ln_arm[c]), .install(install[c]), .flip(flip[c]));
        do_stream u_stream (.clk, .rst_n, .on(on[c]), .off(off[c]), .push, .push_d({d[1][7:0], d[0][7:0]}), .bad, .good, .works, .strip, .win, .trip, .clear, .lead, .drain, .leader(leader[c]), .slot,
                            .do_id, .mode, .level, .cut, .drained, .now(now[c]), .baud_we(|baud_wr && !on[c]), .baud_d(d[!baud_wr[0]][7:0]), .tx(tx[c]));
        thread_bridge u_bridge (.clk, .rst_n, .clr(run != 2'b11), .we(bridge_wr && !on[c]), .wd(d[0][8:0]), .on(on[c] && solo[c]), .off(off[c]), .push(push[0]), .good(good[0]), .bad(bad[0]),
                                .crc_len(crc_len[0]), .lead(lead[0]), .win(win[0]), .trip(trip[0]), .clear(clear[0]), .re, .q(bridge_q[c]), .level(words[c]));
        logic [1:0][15:0][7:0] ring;
        logic [15:0][8:0]      bridge;
        late_view #(.W(8)) u_ring0 (.mem(u_stream.g_ring[0].mem), .all(ring[0]));
        late_view #(.W(8)) u_ring1 (.mem(u_stream.g_ring[1].mem), .all(ring[1]));
        late_view #(.W(9)) u_words (.mem(u_bridge.mem), .all(bridge));
    end
    for (genvar l = 0; l < 2; l++) begin : g_thread
        always_comb assume (!rst_n || !(push[l] && race_we[l]));
        always_comb assume (!rst_n || !g[0].drain[l] || !(push[l] || race_we[l]));
    end

    // ------------------------------------------------------------------ what leaves the units
    `ALWAYS(l_race, {on[0], solo[0], off[0], leader[0], ln_arm[0], install[0], flip[0]} == {on[1], solo[1], off[1], leader[1], ln_arm[1], install[1], flip[1]})
    `ALWAYS(l_threads, {g[0].race_q, g[0].slot, g[0].drain, g[0].kill, g[0].lead} == {g[1].race_q, g[1].slot, g[1].drain, g[1].kill, g[1].lead})
    `ALWAYS(l_rules, {g[0].rule, g[0].rule_q, g[0].valid} == {g[1].rule, g[1].rule_q, g[1].valid})
    `ALWAYS(l_uo6, tx[0] == tx[1] && now[0] == now[1])
    `ALWAYS(l_bridge, bridge_q[0] == bridge_q[1] && words[0] == words[1])
    `ALWAYS(l_between, {g[0].good, g[0].bad, g[0].works, g[0].win, g[0].trip, g[0].clear, g[0].level, g[0].cut, g[0].drained} == {g[1].good, g[1].bad, g[1].works, g[1].win, g[1].trip, g[1].clear, g[1].level, g[1].cut, g[1].drained})

    // ------------------------------------------------------------------ why: all registers are the same, but for bytes that nobody has written yet
`define SAME(NAME, X) `ALWAYS(NAME, g[0].X == g[1].X)
    `SAME(i_mem, u_dict.mem)
    `ALWAYS(i_race, {g[0].u_race.auto, g[0].u_race.locked, g[0].u_race.learning, g[0].u_race.done, g[0].u_race.begun, g[0].u_race.first} == {g[1].u_race.auto, g[1].u_race.locked, g[1].u_race.learning, g[1].u_race.done, g[1].u_race.begun, g[1].u_race.first})
    `ALWAYS(i_points, {g[0].u_race.score, g[0].u_race.miss, g[0].u_race.idle} == {g[1].u_race.score, g[1].u_race.miss, g[1].u_race.idle})
    `SAME(i_pre, u_stream.pre)
    `ALWAYS(i_frame, {g[0].u_stream.busy, g[0].u_stream.src, g[0].u_stream.idx, g[0].u_stream.left, g[0].u_stream.flags, g[0].u_stream.stamp, g[0].u_stream.crc} == {g[1].u_stream.busy, g[1].u_stream.src, g[1].u_stream.idx, g[1].u_stream.left, g[1].u_stream.flags, g[1].u_stream.stamp, g[1].u_stream.crc})
    `ALWAYS(i_line, {g[0].u_stream.baud, g[0].u_stream.div, g[0].u_stream.bits, g[0].u_stream.sh} == {g[1].u_stream.baud, g[1].u_stream.div, g[1].u_stream.bits, g[1].u_stream.sh})
    `ALWAYS(i_marks, {g[0].u_stream.ts, g[0].u_stream.want, g[0].u_stream.first, g[0].u_stream.lost, g[0].u_stream.merged, g[0].u_stream.errs} == {g[1].u_stream.ts, g[1].u_stream.want, g[1].u_stream.first, g[1].u_stream.lost, g[1].u_stream.merged, g[1].u_stream.errs})
    `ALWAYS(i_bridge, {g[0].u_bridge.wp, g[0].u_bridge.cp, g[0].u_bridge.vp, g[0].u_bridge.rp, g[0].u_bridge.cut, g[0].u_bridge.hole, g[0].u_bridge.last} == {g[1].u_bridge.wp, g[1].u_bridge.cp, g[1].u_bridge.vp, g[1].u_bridge.rp, g[1].u_bridge.cut, g[1].u_bridge.hole, g[1].u_bridge.last})

    wire [1:0][3:0] score = g[0].u_race.score;
    wire [4:0] b_wp = g[0].u_bridge.wp, b_cp = g[0].u_bridge.cp, b_vp = g[0].u_bridge.vp, b_rp = g[0].u_bridge.rp;
    wire       busy = g[0].u_stream.busy, src = g[0].u_stream.src;
    `IF_THEN(i_rest, !on[0], !solo[0] && !g[0].u_race.locked && score == '0 && g[0].drain == '0)
    `IF_THEN(i_sender, solo[0], score[1] == 4'd0 && !g[0].lead[1] && !g[0].drain[1] && !g[0].u_race.auto && !g[0].u_race.learning)
    `IF_THEN(i_auto, g[0].u_race.learning, g[0].u_race.auto && on[0])
    `IF_THEN(i_even, on[0], !g[0].slot[0][0])
    `IF_THEN(i_owner, busy && on[0], g[0].lead[src] || g[0].drain[src])
    `IF_THEN(i_last, busy && on[0] && g[0].u_stream.idx >= 4'd4 && g[0].u_stream.flags[1], g[0].drain[src])
    `IF_THEN(i_over, busy && g[0].u_stream.idx == 4'd9, g[0].u_stream.left == 5'd0)
    for (genvar l = 0; l < 2; l++) begin : g_why
        wire [4:0] wp = g[0].u_stream.g_ring[l].wp, cp = g[0].u_stream.g_ring[l].cp, rp = g[0].u_stream.g_ring[l].rp;
`ifndef LATE_TWO                             // the control has to fail at an output, not at the reason
        // a rule that is not what it was a clock ago: nothing has come in by it yet, or the lane only sends
        wire fresh = g[0].is[l] != g[1].was[l];
        `IF_THEN(i_new, on[0] && fresh && !(solo[0] && l == 1), g[0].level[l] == 5'd0 && !g[0].cut[l] && score[l] == 4'd0 && g[0].u_race.idle[l] == 8'd0 && !g[0].lead[l] && !g[0].drain[l] && (l == 1 || b_wp == b_cp))
`endif
        `ALWAYS(i_rp, g[0].u_stream.g_ring[l].rp == g[1].u_stream.g_ring[l].rp && cp == g[1].u_stream.g_ring[l].cp && wp == g[1].u_stream.g_ring[l].wp)
        `ALWAYS(i_ring_order, 5'(cp - rp) <= 5'(wp - rp) && 5'(wp - rp) <= 5'd16)
        `IF_THEN(i_waits, g[0].drain[l], !g[0].lead[l] && score[l] == 4'd0)
        `IF_THEN(i_to_send, busy && on[0] && src == 1'(l) && g[0].u_stream.idx >= 4'd4, g[0].u_stream.left <= 5'(cp - rp))
        logic [15:0] filled;                 // places that have been written since the reset: before that nobody knows what is in them
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n)                              filled <= '0;
            else if (g[0].u_stream.g_ring[l].take)   filled[wp[3:0]] <= 1'b1;
        for (genvar i = 0; i < 16; i++) begin : g_at
            `IF_THEN(i_byte, filled[i], g[0].ring[l][i] == g[1].ring[l][i])
            `IF_THEN(i_filled, {1'b0, 4'(4'(i) - rp[3:0])} < 5'(wp - rp), filled[i])
        end
    end
    logic [15:0] known;                      // the same of the bridge
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                       known <= '0;
        else if (g[0].u_bridge.take)      known[b_wp[3:0]] <= 1'b1;
    `ALWAYS(i_bridge_order, 5'(b_vp - b_rp) <= 5'(b_cp - b_rp) && 5'(b_cp - b_rp) <= words[0] && words[0] <= 5'd16)
    for (genvar i = 0; i < 16; i++) begin : g_word
        `IF_THEN(i_word, known[i], g[0].bridge[i] == g[1].bridge[i])
        `IF_THEN(i_known, {1'b0, 4'(4'(i) - b_rp[3:0])} < words[0], known[i])
    end

`ifndef LATE_TWO
    // the two do differ, and in a race: another CRC comes off in the first clock, the rules count as clocked or not; and a frame is on the line while its rule has all of its fields late
    c_strip: cover property (@(posedge clk) started && ok && on[0] && g[0].good[0] && g[0].strip[0] != g[1].strip[0]);
    c_len: cover property (@(posedge clk) started && ok && on[0] && solo[0] && g[0].good[0] && g[0].crc_len[0] != g[1].crc_len[0]);
    c_clocked: cover property (@(posedge clk) started && ok && on[0] && g[0].clocked[1] != g[1].clocked[1] && g[0].do_id[1] != g[1].do_id[1] && edg);
    c_frame: cover property (@(posedge clk) started && ok && busy && src && late[1] == 4'hF && g[0].is[1] == 12'hD21);
`endif
endmodule

`default_nettype wire
