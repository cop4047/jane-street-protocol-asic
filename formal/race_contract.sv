// What proto_race.sv and do_stream.sv take for granted of each other, and of the threads behind them.
//
//   STREAM_ALONE   the proof of do_stream: all of it is assumed
//   RACE_ALONE     the proof of proto_race: what the race says is an assertion, what the buffers and the threads say is assumed
//   neither        the proof `joint`, proto_core with both units: all of it is an assertion, so in the end nothing is taken for granted, and nothing goes round in a circle
//
// An assumption must never forbid what the unit under proof itself does wrong: then the wrong case would be left out instead of found.
`default_nettype none
`include "sva.svh"
`define PROVES(NAME, B)     NAME: assert property (@(posedge clk) (!rst_n || (B)));
`define TAKES(NAME, B)      always_comb assume (!rst_n || (B));
`ifdef STREAM_ALONE
`define OF_RACE   `TAKES
`define OF_STREAM `PROVES
`elsif RACE_ALONE
`define OF_RACE   `PROVES
`define OF_STREAM `TAKES
`else
`define OF_RACE   `PROVES
`define OF_STREAM `PROVES
`endif

module race_contract (
    input wire            clk, rst_n, on, off, leader,
    input wire [1:0]      push, bad, good, works, win, trip, clear, lead, drain, cut, drained,
    input wire [1:0][1:0] strip,
    input wire [1:0][4:0] level,
    input wire [1:0][2:0] slot
);
    logic was = 1'b0;                                                // the clock before was one of a race, and not its last one
    logic on_was = 1'b0, leader_was = 1'b0;
    logic [1:0]      win_was, trip_was, lead_was, drain_was, drained_was;
    logic [1:0][2:0] slot_was;
    always_ff @(posedge clk) begin
        was    <= rst_n && on && !off;
        on_was <= rst_n && on;
        {win_was, trip_was, lead_was, drain_was, drained_was, slot_was, leader_was} <= {win, trip, lead, drain, drained, slot, leader};
    end
    `OF_RACE(r_on, (!was || on) && (was || !on_was || !on))          // it ends with `off`, and only so
    `OF_RACE(r_idle, on || (lead == '0 && drain == '0))
    `OF_RACE(r_begin, was || (lead == '0 && drain == '0))            // nobody leads in the first clock
    `OF_RACE(r_one, !lead[!leader])                                  // so there is never more than one
    `OF_RACE(r_last, !was || leader == (win_was[1] || (leader_was && !win_was[0])))      // and it stays the last one that has won when nobody leads: of two lanes that have lost, the older one is sent first
    for (genvar l = 0; l < 2; l++) begin : g
        `OF_RACE(r_lead, !was || lead[l] == (win_was[l] || (lead_was[l] && !trip_was[l])))
        `OF_RACE(r_drain, !was || drain[l] == (trip_was[l] || (drain_was[l] && !drained_was[l])))
        `OF_RACE(r_apart, !(lead[l] && drain[l]) && (!trip[l] || lead[l]) && (!win[l] || (!lead[l] && !drain[l] && !bad[l] && !(clear[l] && on && !off))))
        `OF_RACE(r_works, !works[l] || (good[l] && level[l] > {3'd0, strip[l]}))
        `OF_RACE(r_report, !(good[l] && bad[l]))
        // without `drained` from a lane that does not drain: that would be a mistake of do_stream, s_drained, and must not be assumed away here
        `OF_RACE(r_clear, !on || off || (drained[l] && !drain[l]) || ((!clear[l] || (!lead[l] && (!drain[l] || drained[l]))) && (!drained[l] || clear[l])))
        `OF_RACE(r_slot, !(on && was && (lead_was[l] || (drain_was[l] && !drained_was[l]) || win_was[l])) || slot[l] == slot_was[l])
        `OF_RACE(r_lane, !on || l == 1 || !slot[l][0])               // lane 1 has the odd ones, unless there is a bridge: race_props.sv, a_lane
        // "It counts only if there are bytes": who wins has had good ones since its buffer was emptied
        logic had;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) had <= 1'b0;
            else had <= on && !off && !clear[l] && !(bad[l] && !lead[l]) && (had || works[l]);
        `OF_RACE(r_had, !on || !win[l] || had)
        // a thread writes one register in a clock, and one that is held writes none.  Of the threads: race_props.sv, t_one and t_held
        `OF_RACE(r_single, !(push[l] && (good[l] || bad[l])))
        `OF_RACE(r_held, !drain[l] || !(push[l] || good[l] || bad[l]))
        `OF_STREAM(s_drained, !drained[l] || drain[l])
        `OF_STREAM(s_level, level[l] <= 5'd16)
    end
endmodule

`ifndef STREAM_ALONE
bind proto_race race_contract u_contract (.*);
`endif
`ifndef RACE_ALONE
bind do_stream race_contract u_contract (.*);
`endif

`ifdef IN_JOINT                                                      // both units are there and see the same wires, so both copies of the contract have seen the same
module joint_props (
    input wire clk, rst_n, race_on, solo, off, good, b_cut, s_cut, s_shed, works, crosses,       // of lane 0; b_ the bridge, s_ the data objects
    input wire [1:0] push, win, lead, drain, strip, crc_len,
    input wire [4:0] b_fresh, s_fresh, s_valid,                      // bytes that no report has judged; those that one has called good
    input wire [3:0] race_saw, stream_saw,
    input wire       sure, bad_0, kill_0, stale_0,                   // of the race: a report worth four points
    input wire [3:0] score_0, score_1
);
    // With a bridge the bytes of thread 0 go two ways, to thread 1 and to uo6, each with a buffer and a CRC of its own to take off.  The two must not disagree about an object: if both had room for all of it,
    // it leaves on both with the same length, or on neither.  Only the ring of the data objects may push out the front of an object that is too long for it; that it says so with flag 3 is in stream_props.sv.
    logic front;                                                     // the front of this object was pushed out
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                        front <= 1'b0;
        else if (!race_on || s_fresh == 0) front <= 1'b0;
        else                               front <= front || (s_shed && s_valid == 0);
    wire same = race_on && solo && !b_cut && !s_cut && !front;
    a_same_bytes: assert property (@(posedge clk) (!rst_n || !race_on || !solo || b_cut || s_cut || b_fresh == s_fresh || (front && s_fresh >= 5'd14 && b_fresh > s_fresh)));      // a byte is pushed out only if there are 14
    a_same_object: assert property (@(posedge clk) (!rst_n || !same || off || !good || (works == crosses && (!works || s_fresh - {3'd0, strip} == b_fresh - {3'd0, crc_len}))));
    // What early_props.sv takes for granted.  Each object that crosses before the lead counts in the race (a_crosses_counts), four points if it has a CRC or the rules are clocked, one if not, and nothing else takes points away but what
    // empties the bridge, too.  So two of the first kind, or eight of any, win in the next clock, or that one brings a bad report (a_then_it_wins).
    logic [3:0] n_all, n_sure;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                                                                   {n_all, n_sure} <= '0;
        else if (!race_on || !solo || off || lead[0] || kill_0 || bad_0 || win[0])    {n_all, n_sure} <= '0;
        else if (crosses) begin
            n_all  <= n_all + 4'd1;
            n_sure <= n_sure + 4'(sure);
        end
    wire searching = race_on && solo && !lead[0] && !drain[0];
    a_uncut: assert property (@(posedge clk) (!rst_n || !race_on || lead[0] || drain[0] || !s_cut));                    // only a frame of its own, and so a lead, makes a byte of a lane find no room in its ring
    a_crosses_counts: assert property (@(posedge clk) (!rst_n || !searching || off || !crosses || works));
    a_points: assert property (@(posedge clk) (!rst_n || !searching || (score_1 == 4'd0 && n_sure <= n_all && n_all <= 4'd8 && n_sure <= 4'd2 && {2'd0, score_0} >= {2'd0, n_all} + 6'd3 * {2'd0, n_sure})));
    a_fresh_sign: assert property (@(posedge clk) (!rst_n || !searching || (n_all < 4'd8 && n_sure < 4'd2) || !stale_0));
    a_then_it_wins: assert property (@(posedge clk) (!rst_n || !searching || off || (n_all < 4'd8 && n_sure < 4'd2) || win[0] || bad_0));
    logic works_was;                                                 // and a win comes in the clock behind a good report or never, so not in the middle of an object
    always_ff @(posedge clk or negedge rst_n) if (!rst_n) works_was <= 1'b0; else works_was <= works;
    a_alive: assert property (@(posedge clk) (!rst_n || !searching || !works_was || !stale_0));
    a_eight: assert property (@(posedge clk) (!rst_n || !searching || score_0 < 4'd8 || works_was));
    a_wins_behind_a_report: assert property (@(posedge clk) (!rst_n || !race_on || !solo || !win[0] || works_was));
    a_same: assert property (@(posedge clk) (!rst_n || race_saw == stream_saw));
    c_byte: cover property (@(posedge clk) rst_n && race_on && push[1] && lead == 2'b00);
    c_lead: cover property (@(posedge clk) rst_n && race_on && push[1] && lead[1] && win[0]);
    c_wait: cover property (@(posedge clk) rst_n && race_on && drain[1] && lead[0] && push[0]);
endmodule
bind proto_core joint_props u_joint (.clk, .rst_n, .race_on, .push(do_we), .win, .lead, .drain,
    .solo, .off(u_race.off), .good(good[0]), .b_cut(u_bridge.cut), .s_cut(u_stream.cut[0]), .s_shed(u_stream.g_ring[0].shed), .works(works[0]), .crosses(u_bridge.whole), .strip(u_stream.strip[0]), .crc_len(u_bridge.crc_len),
    .b_fresh(u_bridge.fresh), .s_fresh(u_stream.level[0]), .s_valid(u_stream.ready[0]),
    .sure(u_race.g_lane[0].sure), .bad_0(bad[0]), .kill_0(kill[0]), .stale_0(u_race.stale[0]), .score_0(u_race.score[0]), .score_1(u_race.score[1]),
    .race_saw({u_race.u_contract.g[1].had, u_race.u_contract.g[0].had, u_race.u_contract.was, u_race.u_contract.on_was}),
    .stream_saw({u_stream.u_contract.g[1].had, u_stream.u_contract.g[0].had, u_stream.u_contract.was, u_stream.u_contract.on_was}));
`endif

`default_nettype wire
