// proto_race: the rules of docs/ISA.md, section 7, "Race", written down once more, with whole numbers and one after the other.  Every input is free: the reports, the edges, the fill of the
// buffers, the dictionary and the learner, as far as race_contract.sv allows.  That a race finds the right rules is not here and is not provable: it is statistics.
`default_nettype none
`include "sva.svh"

module race_props (
    input wire             clk, rst_n, edg, on, solo, off, leader, ln_done, ln_ok, ln_arm, install, flip,
    input wire [1:0]       run, we, lead, drain, kill, clocked, has_crc, push, cut, drained, bad, good, works, win, trip, clear,
    input wire [1:0][15:0] d, q,
    input wire [1:0][2:0]  slot,
    input wire [7:0]       valid,
    input wire [1:0][1:0]  crc_id, strip, crc_len,
    input wire [1:0][4:0]  level,
    // the inside
    input wire             locked, auto, learning,
    input wire [1:0][3:0]  score,
    input wire [1:0][1:0]  miss, first,
    input wire [1:0][7:0]  idle,
    input wire [1:0]       had,                                      // race_contract.sv: good bytes since the buffer was emptied
    input wire [1:0]       done, begun, none
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);
    wire live = on && !off;

    // ------------------------------------------------------------------ "It begins with RACE_ON and ends with RACE_OFF or when one of the threads is stopped"
    wire [1:0] says_on = {we[1] && d[1][3], we[0] && d[0][3]}, says_off = {we[1] && d[1][4], we[0] && d[0][4]}, says_auto = {we[1] && d[1][6], we[0] && d[0][6]}, says_solo = {we[1] && d[1][7], we[0] && d[0][7]};
    logic rst_was = 1'b0;
    always_ff @(posedge clk) rst_was <= rst_n;
    // "RACE_ON | RACE_BRIDGE begins a race in which only thread 0 receives", and both bits have to be in the same word; "RACE_AUTO does nothing" then.  It stays so until the race ends.
    `IF_THEN(a_solo_ends, !on, !solo)
    `IF_NEXT(a_solo, !on && !off, solo == $past((says_on & says_solo) != 2'b00))
    `IF_NEXT(a_solo_stays, live, !on || solo == $past(solo))
    `IF_THEN(a_sender, solo, points[1] == 0 && wrong[1] == 0 && !lead[1] && !drain[1] && !auto && !learning && !ln_arm && !install)        // thread 1 sends: it never leads, never fails, and nobody asks the learner
    `IF_THEN(a_never_again, solo, !kill[1] && !clear[1] && !bad[1] && !good[1] && !works[1] && !win[1] && !trip[1])   // "Thread 1 is never restarted.  Its reports do nothing"
    `IF_THEN(a_reset, !rst_was, !on && !solo && !auto && slot == '0 && lead == '0 && drain == '0)
    `ALWAYS(a_off, off == (says_off != 2'b00 || run != 2'b11))
    `IF_NEXT(a_on, 1'b1, on == ($past(!off) && $past(on || says_on != 2'b00)))
    `IF_NEXT(a_auto, !on && !off, auto == $past((says_on & says_auto) != 2'b00 && (says_on & says_solo) == 2'b00))
    `IF_NEXT(a_auto_stays, live, !on || auto == $past(auto))

    int points [0:1];                        // 0 to 15
    int quiet [0:1];                         // edges without a sign of life
    int wrong [0:1];                         // bad reports of a lane that does not lead
    logic [1:0] won, lost;                   // what has to happen in this clock
    logic [1:0] failed;
    logic       nobody;
    always_comb nobody = lead == 2'b00;
    for (genvar l = 0; l < 2; l++) begin : g
        localparam int O = 1 - l;
        wire       sends = solo && l == 1;
        // reports: "2 RACE_BAD they are not, which counts more than 0 and 1"
        `ALWAYS(a_bad, bad[l] == (we[l] && d[l][2] && !sends))
        `ALWAYS(a_good, good[l] == (we[l] && !d[l][2] && (d[l][0] || d[l][1]) && !sends))
        wire       proof = d[l][1] && has_crc[l];
        int        takes;                    // "one for CRC-8 and two for CRC-16, which are taken off (one less if the end of the object was lost)"
        always_comb begin
            takes = (proof && crc_id[l] == 2'd1) ? 1 : (proof && crc_id[l] == 2'd3) ? 2 : 0;
            if (takes != 0 && cut[l]) takes = takes - 1;
        end
        `IF_THEN(a_strip, good[l], 32'(strip[l]) == takes)
        `IF_THEN(a_crc_len, good[l], 32'(crc_len[l]) == ((proof && crc_id[l] == 2'd1) ? 1 : (proof && crc_id[l] == 2'd3) ? 2 : 0))        // for the bridge, which counts the lost ones itself
        `ALWAYS(a_works, works[l] == (good[l] && 32'(level[l]) > takes))
        wire       hard = clocked[l] || has_crc[l];                  // rules that are hard to meet by chance
        wire       packed_ = level[l] >= 5'd14 || cut[l];            // "Behind 14 bytes without a report, or behind one that found no space, more of them are no sign of life"
        wire       lives = works[l] || bad[l] || (good[l] && cut[l]) || (push[l] && !packed_);
        wire       short_ = (lead[l] || clocked[l]) && !packed_;     // 64 edges, else 256
        wire       silent = edg && !lives && (quiet[l] == 255 || (short_ && quiet[l] % 64 == 63));
        always_comb begin
            lost[l]   = lead[l] && ((bad[l] && points[l] < 8) || silent || won[O]);
            failed[l] = on && !sends && !lead[l] && !drain[l] && ((bad[l] && wrong[l] == 3) || silent);
        end
        wire       again = failed[l] || lost[l] || drain[l] || (l == 1 && install);
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n)              {points[l], quiet[l], wrong[l]} <= '0;
            else if (!live || again) {points[l], quiet[l], wrong[l]} <= '0;
            else begin
                if (works[l]) points[l] <= (points[l] + ((proof || clocked[l]) ? 4 : 1) > 15) ? 15 : points[l] + ((proof || clocked[l]) ? 4 : 1);
                else if (bad[l]) points[l] <= lead[l] ? points[l] - 8 : 0;
                if (lives || sends) quiet[l] <= 0;       // a sender has no patience that could end
                else if (edg) quiet[l] <= quiet[l] + 1;
                if (won[l]) wrong[l] <= 0;
                else if (bad[l] && !lead[l]) wrong[l] <= wrong[l] + 1;
            end
        `ALWAYS(a_points, 32'(score[l]) == points[l] && (sends || 32'(idle[l]) == quiet[l]) && 32'(miss[l]) == wrong[l] && points[l] <= 15 && points[l] >= 0 && quiet[l] <= 255 && quiet[l] >= 0 && wrong[l] <= 3 && wrong[l] >= 0)
        `IF_THEN(a_had, on && points[l] != 0 && !lead[l], had[l])
        // "A lane wins with 8 points or more and 4 more than the other one; with 15 if only its rules are clocked or have a CRC; and, while nobody leads, with 15 in any case (lane 0 first)"
        wire       clear_win = (points[l] >= 8 && points[l] >= points[O] + 4) || (points[l] == 15 && hard && !(clocked[O] || has_crc[O]));
        wire       may = !sends && !lead[l] && !bad[l] && quiet[l] < 63;       // "It cannot win after 63 silent ones"
        `ALWAYS(a_win, win[l] == won[l])
        `ALWAYS(a_trip, trip[l] == lost[l])
        // "When the rules of a lane have failed, or the learner has found some for it, its thread starts again"; and a lane that has lost the lead waits for its last frame
        `ALWAYS(a_kill, kill[l] == (!off && again))
        `ALWAYS(a_clear, clear[l] == (failed[l] || drained[l] || (l == 1 && install)))
        `ALWAYS(a_read, q[l] == {4'd0, score[l], 1'b0, slot[l], 1'b0, lead[l], lead != 2'b00, on})

        // ------------------------------------------------------------------ slots: the next one of this lane that is not empty, round and round
        logic [1:0] follows;
        always_comb begin
            follows = on ? slot[l][2:1] : 2'd3;
            for (int i = 3; i > 0; i--)
                if (valid[{2'((on ? slot[l][2:1] : 2'd3) + 2'(i)), 1'(l)}]) follows = (on ? slot[l][2:1] : 2'd3) + 2'(i);
        end
        `IF_NEXT(a_lap_begins, !on, first[l] == $past(follows))      // the first lap begins with the first slot that is not empty.  From an empty one no lap would ever end, and the learner would never be asked
        // "Thread 1 can write RACE_SLOT | n << 8 at any time, also in the clock of RACE_ON, to send by another slot, odd or even"
        wire        asks = we[l] && d[l][5];
        wire        begins_solo = l == 1 && (says_on & says_solo) != 2'b00;
        `IF_NEXT(a_first, !on && says_on != 2'b00 && !off && !begins_solo, slot[l] == {$past(follows), 1'(l)})
        `IF_NEXT(a_choice, !on && !(says_on != 2'b00 && !off), slot[l] == ($past(we[l] && d[l][5]) ? $past(d[l][10:8]) : $past(slot[l])))
        `IF_NEXT(a_sends_first, !on && says_on != 2'b00 && !off && begins_solo, slot[l] == ($past(asks) ? $past(d[l][10:8]) : $past(slot[l])))
        `IF_NEXT(a_sends_next, live && sends, slot[l] == ($past(asks) ? $past(d[l][10:8]) : $past(slot[l])))
        `IF_THEN(a_lane, on && !sends, slot[l][0] == 1'(l))
        `IF_NEXT(a_next, live && !sends, slot[l] == ((l == 1 && $past(install)) ? 3'd7 : $past(failed[l] || drained[l]) ? {$past(follows), 1'(l)} : $past(slot[l])))
        `IF_NEXT(a_end, on && off, slot[l] == $past(slot[l]))         // "RACE_SLOT, only outside of a race", and the clock of RACE_OFF is still one of the race
        `IF_THEN(a_silent_end, !on, points[l] == 0 && quiet[l] == 0 && wrong[l] == 0)
    end
    always_comb begin
        won[0] = g[0].may && (g[0].clear_win || (nobody && points[0] == 15 && !g[1].clear_win));
        won[1] = !solo && g[1].may && (g[1].clear_win || (nobody && points[1] == 15 && !won[0]));
    end
    `ALWAYS(a_locked, locked == (lead != 2'b00) && (on || !locked))
    `ALWAYS(a_not_both, win != 2'b11)
    logic last_won;                          // "the last one, if there is none now": do_stream needs it to know which of two lanes that both wait for their last frame was first
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)            last_won <= 1'b0;
        else if (!live)        last_won <= 1'b0;
        else if (win != 2'b00) last_won <= win[1];
    `ALWAYS(a_leader, leader == last_won)
    `IF_THEN(a_held, on && (drain[0] || drain[1]), (!drain[0] || points[0] == 0) && (!drain[1] || points[1] == 0))

    // ------------------------------------------------------------------ the learner
    // "When nobody leads and both lanes have tried all of their slots."  tried: the slots whose rules have failed since the race has begun, or somebody led, or the learner was asked or has answered.
    // What a lane was in the middle of then is no try (`whole`): the slot has seen only a part of the signal.  Slot 7 begins anew with a verdict.
    logic [7:0] tried;
    logic [1:0] whole;
    wire        news = ln_arm || install || lead != 2'b00 || win != 2'b00;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     {tried, whole} <= {8'd0, 2'b11};
        else if (!live) {tried, whole} <= {8'd0, 2'b11};
        else if (news)  {tried, whole} <= {8'd0, install, 1'b0};
        else for (int l = 0; l < 2; l++) begin
            if (failed[l] && whole[l]) tried[slot[l]] <= 1'b1;
            if (failed[l] || drained[l]) whole[l] <= 1'b1;
        end
    logic       had_lead;
    always_ff @(posedge clk) had_lead <= rst_n && live && (had_lead || lead != 2'b00);
    logic [7:0] now;                         // with those of this clock
    always_comb begin
        now = tried;
        for (int l = 0; l < 2; l++) if (failed[l] && whole[l]) now[slot[l]] = 1'b1;
    end
`ifdef RACE_ALONE
    // The dictionary is locked during a race, and only the verdict of the learner changes slot 7.
    logic [7:0] valid_was;
    logic       live_was = 1'b0, install_was = 1'b0;
    always_ff @(posedge clk) {valid_was, live_was, install_was} <= {valid, rst_n && on, rst_n && install};
    always_comb assume (!(live_was && on) || valid[6:0] == valid_was[6:0]);
    always_comb assume (!(live_was && on) || install_was || valid[7] == valid_was[7]);
    always_comb assume (!rst_n || !install_was || valid[7]);         // the learner never says 0 clocks: learner_props.sv, a_told
    // a thread writes one register in a clock, and one that is held writes none.  About `we`, not about what the race makes of it
    always_comb for (int l = 0; l < 2; l++) assume (!rst_n || (!(push[l] && we[l]) && (!drain[l] || !(push[l] || we[l]))));
`else
    // the same as assertions, in proto_core
    logic [7:0] valid_was;
    logic       live_was = 1'b0, install_was = 1'b0;
    always_ff @(posedge clk) {valid_was, live_was, install_was} <= {valid, rst_n && on, rst_n && install};
    `IF_THEN(t_locked, live_was && on, valid[6:0] == valid_was[6:0] && (install_was || valid[7] == valid_was[7]))
    `IF_THEN(t_verdict, install_was, valid[7])
    for (genvar l = 0; l < 2; l++) begin : g_thread
        `ALWAYS(t_one, !(push[l] && we[l]))
        `IF_THEN(t_held, drain[l], !(push[l] || we[l]))
    end
`endif
    `IF_THEN(a_asked, ln_arm, auto && live && nobody && win == 2'b00 && !learning && (valid & ~now) == 8'd0)
    // And then it is asked, in this very clock.  With one exception: a slot that one thread has emptied in the clock in which the other one began the race, and that was the first of its lane.
    // No later slot is ever the one with which the lap began, so the lane does not see the end of its first lap.  docs/ISA.md has the rules written before RACE_ON.
    wire [1:0] void_ = {valid[{first[1], 1'b1}] || none[1], valid[{first[0], 1'b0}] || none[0]} ^ 2'b11;
    logic [1:0] opening;                     // no leader, no question and no verdict yet: only then can the first slot be gone
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     opening <= 2'b11;
        else if (!live) opening <= 2'b11;
        else if (news)  opening <= 2'b00;
    `IF_THEN(a_void, on, (void_ & whole & ~opening & {!solo, 1'b1}) == 2'b00)
    `IF_THEN(a_asks, auto && live && nobody && win == 2'b00 && !learning && (valid & ~now) == 8'd0 && void_ == 2'b00, ln_arm)
    `ALWAYS(a_installs, install == (learning && live && ln_done && ln_ok && nobody && win == 2'b00 && !drain[1]))
    `IF_NEXT(a_learning, live, !on || learning == ($past(ln_arm) || ($past(learning) && $past(nobody) && $past(win == 2'b00) && !$past(install) && !$past(ln_done && !ln_ok))))
    `IF_THEN(a_learns_alone, learning, nobody)                       // it is not asked while somebody leads, and a winner ends the question: `!locked` in `install` and `learning` is there twice
    `IF_NEXT(a_flip, live, !on || flip == ($past(flip) ^ $past(install)))      // "the data of every second verdict are inverted"
    `IF_THEN(a_flip_first, !on, !flip && !learning && done == 2'b00)
    // a lap, which makes a_asked inductive: every slot from `first` up to the one before this has been tried
    for (genvar l = 0; l < 2; l++) begin : g_lap                       // of a lane that receives; without the learner nobody asks for the laps
        wire sends = solo && l == 1;
        for (genvar s = 0; s < 4; s++) begin : g_slot
            `IF_THEN(a_lap, on && !sends && begun[l] && valid[2*s + l] && !done[l] && !void_[l], tried[2*s + l] == (2'(2'(s) - first[l]) < 2'(slot[l][2:1] - first[l])))
            `IF_THEN(a_lap_void, on && !sends && begun[l] && valid[2*s + l] && 2'(2'(s) - first[l]) < 2'(slot[l][2:1] - first[l]), tried[2*s + l])
            `IF_THEN(a_done, on && done[l] && valid[2*s + l], tried[2*s + l])
            `IF_THEN(a_none, on && !whole[l], !tried[2*s + l])
        end
        `IF_THEN(a_whole, on, whole[l] == begun[l] && (!whole[l] || (!lead[l] && !drain[l])))
        `IF_THEN(a_filled, on && !sends, valid[slot[l]] || none[l] || (void_[l] && slot[l][2:1] == first[l]))
    end
    `IF_THEN(a_news, on && lead != 2'b00, tried == 8'd0 && whole == 2'b00 && done == 2'b00)

    `REACH(c_win, live && win[1])
    `REACH(c_takes, live && win[1] && lead[0] && !clocked[0])
    `REACH(c_bad, live && trip[0] && bad[0])
    `REACH(c_late, live && failed[0] && wrong[0] == 3)
    `REACH(c_asked, live && ln_arm && valid == 8'h03)
    `REACH(c_apart, live && ln_arm && !failed[0] && done == 2'b01)      // the lanes end their laps in different clocks
    `REACH(c_again, live && ln_arm && flip)                             // the learner is asked once more behind its first verdict
    `REACH(c_after, live && ln_arm && had_lead)                         // and behind a leader
    `REACH(c_bridge, live && solo && win[0] && slot[0] == 3'd2 && slot[1] == 3'd4)
    `REACH(c_moves, live && solo && $past(live) && slot[1] != $past(slot[1]) && drain[0])
    `REACH(c_verdict, live && install && flip == 1'b0)
endmodule

bind proto_race race_props u_race_props (.had({u_contract.g[1].had, u_contract.g[0].had}), .*);

`default_nettype wire
