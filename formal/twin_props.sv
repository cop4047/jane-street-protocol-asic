// thread_bridge, proto_race, do_stream: a race with a bridge, twice.  Can the side that sends disturb the side that receives?  docs/ISA.md, section 8, "A race with a bridge".
//
// Two chips side by side.  Thread 0, the pins, the dictionary and the host do the same in both, in every clock, and it can be anything.  Thread 1 does what it likes, and something else in each: it takes words early, late or never, changes
// its slot, and says anything about bytes and words of its own.  Then
//
//   uo6 is the same in both, to the clock, and so is all that thread 0 can see of the race: its slot, its score, whether it leads, when it starts again (t_uo6, t_thread_0);
//   the same words go into both bridges, in the same order and with the same marks, as long as neither has refused one for lack of space (t_bridge, t_words).
//
// So a thread 1 that is slow or hangs costs the receiver nothing, and what it costs itself is only what finds no room.  Without the condition the second one is false (the control `twin_full`).
//
// Taken for granted: thread 0 says nothing while it waits for its last frame (proven in `joint`), each race begins with RACE_BRIDGE, and if thread 1 gives an order that begins or ends a race, or sets the speed of uo6, it does so in both.  Those are orders to the receiver.
// What thread 0 learns on other ways, the level of the bridge, flags, pins and the host, is up to the programs; race.s, which bridge.s runs in thread 0, looks at none of them.
`default_nettype none
`include "sva.svh"

module twin_view #(                         // all words of a store side by side
    parameter int W = 8
) (
    input  wire  [W-1:0]       mem [0:15],
    output logic [15:0][W-1:0] all
);
    always_comb for (int i = 0; i < 16; i++) all[i] = mem[i];
endmodule

module twin_props (
    input wire             clk, rst_n,
    // the same in both
    input wire [1:0]       run,
    input wire             edg, we_0, push_0, we_bridge, baud_we, ln_done, ln_ok,
    input wire [15:0]      d_0,
    input wire [7:0]       baud_d, valid, do_id_0,
    input wire             clocked_0, has_crc_0,
    input wire [1:0]       crc_id_0, mode_0,
    // thread 1, in each of them
    input wire [1:0]       we_1, push_1, re, clocked_1, has_crc_1,
    input wire [1:0][15:0] d_1,
    input wire [1:0][7:0]  do_id_1,
    input wire [1:0][1:0]  crc_id_1, mode_1
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    wire [1:0]       on, solo, off, tx, leader, ln_arm, install, flip;
    wire [1:0][15:0] now, q;
    wire [1:0][4:0]  words;
    for (genvar c = 0; c < 2; c++) begin : g
        logic [1:0]       lead, drain, kill, cut, drained, bad, good, works, win, trip, clear;
        logic [1:0][2:0]  slot;
        logic [1:0][15:0] race_q;
        logic [1:0][4:0]  level;
        logic [1:0][1:0]  strip, crc_len;
        wire  [1:0]       push = {push_1[c], push_0};
        wire  [1:0][15:0] d = {d_1[c], d_0};
        proto_race u_race (.clk, .rst_n, .run, .edg, .we({we_1[c], we_0}), .d, .q(race_q), .on(on[c]), .solo(solo[c]), .off(off[c]), .slot, .leader(leader[c]), .lead, .drain, .kill, .valid,
                           .clocked({clocked_1[c], clocked_0}), .has_crc({has_crc_1[c], has_crc_0}), .crc_id({crc_id_1[c], crc_id_0}), .push, .level, .cut, .drained, .bad, .good, .works, .strip, .crc_len,
                           .win, .trip, .clear, .ln_done, .ln_ok, .ln_arm(ln_arm[c]), .install(install[c]), .flip(flip[c]));
        do_stream u_stream (.clk, .rst_n, .on(on[c]), .off(off[c]), .push, .push_d({d_1[c][7:0], d_0[7:0]}), .bad, .good, .works, .strip, .win, .trip, .clear, .lead, .drain, .leader(leader[c]), .slot,
                            .do_id({do_id_1[c], do_id_0}), .mode({mode_1[c], mode_0}), .level, .cut, .drained, .now(now[c]), .baud_we(baud_we && !on[c]), .baud_d, .tx(tx[c]));
        thread_bridge u_bridge (.clk, .rst_n, .clr(run != 2'b11), .we(we_bridge && !on[c]), .wd(d_0[8:0]), .on(on[c] && solo[c]), .off(off[c]), .push(push_0), .good(good[0]), .bad(bad[0]),
                                .crc_len(crc_len[0]), .lead(lead[0]), .win(win[0]), .trip(trip[0]), .clear(clear[0]), .re(re[c]), .q(q[c]), .level(words[c]));
        logic [15:0][7:0] ring;
        logic [15:0][8:0] bridge;
        twin_view #(.W(8)) u_ring (.mem(u_stream.g_ring[0].mem), .all(ring));
        twin_view #(.W(9)) u_words (.mem(u_bridge.mem), .all(bridge));
        // it begins and ends races in both or in none, and only those with a bridge
        always_comb assume (!(we_1[c] && d_1[c][4]) || (we_1[!c] && d_1[!c][4]));
        always_comb assume (!(we_1[c] && d_1[c][3]) || (we_1[!c] && d_1[!c][3] && d_1[c][7]));
    end
    always_comb assume (!(we_0 && d_0[3]) || d_0[7]);
    always_comb assume (!rst_n || !g[0].drain[0] || !(we_0 || push_0));          // a thread that waits for its last frame is held: r_held in race_contract.sv, an assertion in `joint`
`ifdef TWIN_FULL                             // the control: words of a program, without a race
    always_comb assume (!we_0 && we_1 == 2'b00 && run == 2'b11 && we_bridge == rst_n);
`endif

    // ------------------------------------------------------------------ the receiver
    `ALWAYS(t_uo6, tx[0] == tx[1] && now[0] == now[1])
    `ALWAYS(t_race, {on[0], solo[0], off[0], leader[0], ln_arm[0], install[0]} == {on[1], solo[1], off[1], leader[1], ln_arm[1], install[1]})
    `ALWAYS(t_thread_0, {g[0].race_q[0], g[0].kill[0], g[0].slot[0]} == {g[1].race_q[0], g[1].kill[0], g[1].slot[0]})
    `IF_THEN(t_alone, on[0], g[0].kill[1] == 1'b0 && g[1].kill[1] == 1'b0)       // "Thread 1 is never restarted"

    // ------------------------------------------------------------------ the bridge, as long as no word was refused in either
    logic apart;
`ifdef TWIN_FULL
    wire  same = 1'b1;
`else
    wire  same = !apart;
`endif
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)             apart <= 1'b0;
        else if (run != 2'b11)  apart <= 1'b0;                       // "Stopping either thread empties the bridge"
        else                    apart <= apart || g[0].u_bridge.miss || g[1].u_bridge.miss;
    logic [15:0] known;                      // places that got a word since the bridge was empty: before that nobody knows what is in them
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                       known <= '0;
        else if (run != 2'b11)            known <= '0;
        else if (g[0].u_bridge.take)      known[g[0].u_bridge.wp[3:0]] <= 1'b1;
    `IF_THEN(t_bridge, same, {g[0].u_bridge.wp, g[0].u_bridge.cp, g[0].u_bridge.vp, g[0].u_bridge.cut, g[0].u_bridge.hole} == {g[1].u_bridge.wp, g[1].u_bridge.cp, g[1].u_bridge.vp, g[1].u_bridge.cut, g[1].u_bridge.hole})
    `IF_THEN(t_words, same && g[0].u_bridge.rp == g[1].u_bridge.rp, q[0] == q[1])                   // who has taken as many gets the same word next

    // ------------------------------------------------------------------ why
`define SAME(NAME, X) `ALWAYS(NAME, g[0].X == g[1].X)
    `SAME(i_order, u_race.auto)
    `SAME(i_locked, u_race.locked)
    `SAME(i_learning, u_race.learning)
    `SAME(i_done, u_race.done)
    `SAME(i_score, u_race.score)
    `SAME(i_miss, u_race.miss)
    `SAME(i_idle, u_race.idle[0])
    `SAME(i_drain, u_race.drain)
    `SAME(i_begun, u_race.begun)
    `SAME(i_first, u_race.first)
    wire u_auto = g[0].u_race.auto;
    `IF_THEN(i_solo, on[0], solo[0] && !u_auto && g[0].u_race.score[1] == 4'd0 && g[0].u_race.miss[1] == 2'd0)
    `IF_THEN(i_rest, !on[0], !solo[0] && !u_auto && !g[0].u_race.locked && g[0].u_race.score == '0 && g[0].u_race.miss == '0)
    `ALWAYS(i_lane_0, !leader[0] && !g[0].lead[1] && !g[0].drain[1] && !g[0].u_race.learning)
    `SAME(i_pre, u_stream.pre)
    `SAME(i_baud, u_stream.baud)
    `SAME(i_busy, u_stream.busy)
    `SAME(i_idx, u_stream.idx)
    `SAME(i_left, u_stream.left)
    `SAME(i_flags, u_stream.flags)
    `SAME(i_stamp, u_stream.stamp)
    `SAME(i_crc, u_stream.crc)
    `SAME(i_div, u_stream.div)
    `SAME(i_bits, u_stream.bits)
    `SAME(i_sh, u_stream.sh)
    `SAME(i_ring, u_stream.g_ring[0].wp)
    `SAME(i_valid, u_stream.g_ring[0].cp)
    `SAME(i_sent, u_stream.g_ring[0].rp)
    `SAME(i_ts, u_stream.ts[0])
    `ALWAYS(i_marks, {g[0].u_stream.want[0], g[0].u_stream.first[0], g[0].u_stream.lost[0], g[0].u_stream.merged[0], g[0].u_stream.errs[0], g[0].u_stream.cut[0]}
                  == {g[1].u_stream.want[0], g[1].u_stream.first[0], g[1].u_stream.lost[0], g[1].u_stream.merged[0], g[1].u_stream.errs[0], g[1].u_stream.cut[0]})
    `ALWAYS(i_src, !g[0].u_stream.src && !g[1].u_stream.src)         // no frame is ever one of thread 1
    logic [15:0] filled;                     // of the ring of lane 0, like `known`
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                              filled <= '0;
        else if (g[0].u_stream.g_ring[0].take)   filled[g[0].u_stream.g_ring[0].wp[3:0]] <= 1'b1;
    wire [4:0] r_wp = g[0].u_stream.g_ring[0].wp, r_cp = g[0].u_stream.g_ring[0].cp, r_rp = g[0].u_stream.g_ring[0].rp;
    `ALWAYS(i_ring_order, 5'(r_cp - r_rp) <= 5'(r_wp - r_rp) && 5'(r_wp - r_rp) <= 5'd16)
    `IF_THEN(i_owner, g[0].u_stream.busy, on[0] && (g[0].lead[0] || g[0].drain[0]))
    `IF_THEN(i_last, g[0].u_stream.busy && g[0].u_stream.idx >= 4'd4 && g[0].u_stream.flags[1], g[0].drain[0])
    `IF_THEN(i_over, g[0].u_stream.busy && g[0].u_stream.idx == 4'd9, g[0].u_stream.left == 5'd0)
    `IF_THEN(i_waits, g[0].drain[0], !g[0].lead[0] && g[0].u_race.score[0] == 4'd0)
    `IF_THEN(i_to_send, g[0].u_stream.busy && g[0].u_stream.idx >= 4'd4, g[0].u_stream.left <= 5'(r_cp - r_rp))
    for (genvar i = 0; i < 16; i++) begin : g_at
        `IF_THEN(i_byte, filled[i], g[0].ring[i] == g[1].ring[i])
        `IF_THEN(i_filled, {1'b0, 4'(4'(i) - r_rp[3:0])} < 5'(r_wp - r_rp), filled[i])
        `IF_THEN(i_word, same && known[i], g[0].bridge[i] == g[1].bridge[i] && g[0].u_bridge.last[i] == g[1].u_bridge.last[i])
        for (genvar c = 0; c < 2; c++) begin : g_c
            `IF_THEN(i_known, same && {1'b0, 4'(4'(i) - g[c].u_bridge.rp[3:0])} < words[c], known[i])
        end
    end
    for (genvar c = 0; c < 2; c++) begin : g_o
        `ALWAYS(i_bridge_order, 5'(g[c].u_bridge.vp - g[c].u_bridge.rp) <= 5'(g[c].u_bridge.cp - g[c].u_bridge.rp) && 5'(g[c].u_bridge.cp - g[c].u_bridge.rp) <= words[c] && words[c] <= 5'd16)
    end

`ifndef TWIN_FULL
    c_slow: cover property (@(posedge clk) started && ok && same && on[0] && g[0].lead[0] && words[0] == 5'd0 && words[1] == 5'd5 && g[1].u_bridge.vp == g[1].u_bridge.wp && !tx[0]);       // one takes all, the other one nothing, while a frame is on the line
    c_full: cover property (@(posedge clk) started && ok && apart && on[0] && words[0] != words[1] && words[1] == 5'd16);
    c_slots: cover property (@(posedge clk) started && ok && on[0] && g[0].lead[0] && g[0].slot[1] == 3'd2 && g[1].slot[1] == 3'd5 && g[0].u_stream.level[1] != g[1].u_stream.level[1]);
`endif
endmodule

`default_nettype wire
