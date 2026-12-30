// Which rules fit the signal?  Both threads receive it at the same time, each with the rules of another slot of the dictionary, and report every word or
// frame as good or bad.  The one that is clearly ahead leads: its bytes go out as data objects (do_stream.sv).  docs/ISA.md, section 7; Race in
// model/emu_model.py is the reference.
//
// * Lane 0 (thread 0) tries the even slots, lane 1 the odd ones.  A lane whose rules have failed gets its next slot, and its thread starts again at
//   address 0 with all registers cleared, so no program has to give up a wait by itself.
// * The race goes on behind a leader: the other lane tries its slots on the same signal and takes over when it is ahead.
// * The watchdog: a bad word costs the leader 8 of at most 15 points, and the lead if it does not have them; so do 64 edges on ui[3:0] without anything from it,
//   or 256 behind 14 bytes without a report, so that neither a long frame nor one without an end is taken for something else.
// * With a bridge only lane 0 receives.  Thread 1 sends what it has received (thread_bridge.sv), by the rules of any slot it likes, and is never started again.
// * If both lanes have tried all of their slots, the learner measures the signal and its verdict becomes slot 7.
`default_nettype none

module proto_race (
    input  wire              clk,
    input  wire              rst_n,
    input  wire  [1:0]       run,           // the race ends when one of the threads is stopped
    input  wire              edg,           // one of ui[3:0] has changed
    input  wire  [1:0]       we,            // a thread writes to `race`
    input  wire  [1:0][15:0] d,             // 0 good, 1 good and the CRC fits, 2 bad, 3 on, 4 off, 5 take slot 10:8, 6 with the learner, 7 with a bridge
    output logic [1:0][15:0] q,             // 0 on, 1 there is a leader, 2 it is this lane, 6:4 slot, 11:8 score
    output logic             on,
    output logic             solo,          // lane 0 receives, thread 1 sends
    output logic             off,           // this is the last clock of the race
    output logic [1:0][2:0]  slot,
    output logic             leader,        // the last one, if there is none now
    output logic [1:0]       lead,
    output logic [1:0]       drain,         // no longer leading, but not all of its bytes are sent: the thread waits
    output logic [1:0]       kill,          // the thread starts again
    // dictionary
    input  wire  [7:0]       valid,
    input  wire  [1:0]       clocked,       // the rules of the lane
    input  wire  [1:0]       has_crc,
    input  wire  [1:0][1:0]  crc_id,
    // buffers of the lanes, do_stream.sv
    input  wire  [1:0]       push,
    input  wire  [1:0][4:0]  level,         // bytes that nothing has been said about yet
    input  wire  [1:0]       cut,           // and some of them were lost
    input  wire  [1:0]       drained,       // the last frame of the lane is sent
    output logic [1:0]       bad,
    output logic [1:0]       good,          // also if there is nothing that could be good
    output logic [1:0]       works,         // good, and there are bytes
    output logic [1:0][1:0]  strip,         // so many of them are the CRC
    output logic [1:0][1:0]  crc_len,       // the same if none was lost
    output logic [1:0]       win,           // the lane becomes the leader
    output logic [1:0]       trip,          // the lane loses the lead
    output logic [1:0]       clear,         // the lane begins with other rules
    // learner
    input  wire              ln_done,
    input  wire              ln_ok,         // credible, and of a kind that race.s can receive
    output logic             ln_arm,
    output logic             install,
    output logic             flip
);
    localparam logic [3:0] AHEAD = 4'd8;    // the least score of a leader; it also has to be 4 above that of the other lane, or the best one with better proof
    logic            locked, auto, learning;
    logic [1:0][3:0] score;
    logic [1:0][1:0] miss;                  // bad reports with these rules
    logic [1:0][7:0] idle;                  // edges since the lane has last given a sign of life
    logic [1:0]      done;                  // the lane has tried all of its slots since the learner was asked, or since the last leader
    logic [1:0]      out, wrap;             // the rules have failed; they were the last ones of this lane
    logic [1:0]      none;                  // all slots of the lane are empty
    logic [1:0]      begun;                 // a lap through the slots has begun
    logic [1:0][1:0] nxt, first;            // with this one
    logic [1:0]      stale;                 // silent for so long that it would lose the lead at once
    logic [1:0]      proven, enough;        // rules that are hard to meet by chance

    assign off = (|we && ((we[0] && d[0][4]) || (we[1] && d[1][4]))) || (run != 2'b11);
    wire   start = !off && ((we[0] && d[0][3]) || (we[1] && d[1][3]));
    wire   alone = (we[0] && d[0][3] && d[0][7]) || (we[1] && d[1][3] && d[1][7]);

    for (genvar l = 0; l < 2; l++) begin : g_lane
        localparam int O = 1 - l;
        wire   sends    = solo && (l == 1);                         // not a receiver
        // ---------------------------------------------------------------- reports
        assign bad[l]   = we[l] && d[l][2] && !sends;
        assign good[l]  = we[l] && (|d[l][1:0]) && !d[l][2] && !sends;
        wire   proof    = d[l][1] && has_crc[l];
        assign proven[l] = clocked[l] || has_crc[l];                // whole words up to the end of a frame say more than a stop bit, too
        wire   sure     = proof || clocked[l];
        assign strip[l] = !proof ? 2'd0 : crc_id[l] == 2'd1 ? {1'b0, !cut[l]} : crc_id[l] == 2'd3 ? {!cut[l], cut[l]} : 2'd0;     // only a CRC of whole bytes; if the end is lost, the first half may be there
        assign crc_len[l] = !proof ? 2'd0 : crc_id[l] == 2'd1 ? 2'd1 : crc_id[l] == 2'd3 ? 2'd2 : 2'd0;
        assign works[l] = good[l] && (level[l] > {3'd0, strip[l]});
        wire   full     = (level[l] >= 5'd14) || cut[l];            // a frame that is longer than the buffer, or one that never ends
        wire   alive    = works[l] || bad[l] || (good[l] && cut[l]) || (push[l] && !full);     // the words of a lost object were good, too
        wire   expire   = edg && (&idle[l][5:0]) && ((&idle[l][7:6]) || ((lead[l] || clocked[l]) && !full)) && !alive;  // 64 edges, 256 if it waits for the end of a frame

        assign stale[l] = (|idle[l][7:6]) || (&idle[l][5:0]);

        // ---------------------------------------------------------------- decisions
        assign lead[l]   = locked && (leader == 1'(l));
        assign enough[l] = ((score[l] >= AHEAD) && ({1'b0, score[l]} >= {1'b0, score[O]} + 5'd4)) || ((&score[l]) && proven[l] && !proven[O]);
        assign out[l]    = on && !sends && !lead[l] && !drain[l] && ((bad[l] && (&miss[l])) || expire);
        assign trip[l]   = lead[l] && ((bad[l] && score[l] < AHEAD) || expire || win[O]);
        assign kill[l]   = !off && (out[l] || trip[l] || drain[l] || (install && l == 1));
        assign clear[l]  = out[l] || drained[l] || (install && l == 1);

        // ---------------------------------------------------------------- the next slot of this lane that is not empty
        wire [1:0] cur = on ? slot[l][2:1] : 2'd3;
        wire [1:0] n1 = cur + 2'd1, n2 = cur + 2'd2, n3 = cur + 2'd3;
        assign nxt[l]  = valid[{n1, 1'(l)}] ? n1 : valid[{n2, 1'(l)}] ? n2 : valid[{n3, 1'(l)}] ? n3 : cur;
        assign wrap[l] = begun[l] && (nxt[l] == first[l]);
        assign none[l] = !(valid[{2'd0, 1'(l)}] || valid[{2'd1, 1'(l)}] || valid[{2'd2, 1'(l)}] || valid[{2'd3, 1'(l)}]);

        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) begin
                slot[l] <= '0;
                {score[l], miss[l], idle[l], drain[l]} <= '0;
                {begun[l], first[l]} <= '0;
            end else begin
                // What a slot was in the middle of when the signal changed does not count as a try: the lap begins with the slot behind it.
                if (!on || (install && l == 1)) begin
                    begun[l] <= 1'b1;
                    first[l] <= on ? 2'd3 : nxt[l];
                end else if (!off) begin
                    if (ln_arm || install || locked || (|win))
                        begun[l] <= 1'b0;
                    else if (drained[l] || (out[l] && !begun[l])) begin
                        begun[l] <= 1'b1;
                        first[l] <= nxt[l];
                    end
                end
                if (!on) begin
                    if (start && !(alone && l == 1)) slot[l] <= {nxt[l], 1'(l)};
                    else if (we[l] && d[l][5]) slot[l] <= d[l][10:8];
                end else if (!off) begin
                    if (install && l == 1)            slot[l] <= 3'd7;
                    else if (sends && we[l] && d[l][5]) slot[l] <= d[l][10:8];
                    else if (out[l] || drained[l])    slot[l] <= {nxt[l], 1'(l)};
                end

                if (!on || off || kill[l]) begin
                    {score[l], miss[l], idle[l]} <= '0;
                    drain[l] <= !off && (trip[l] || (drain[l] && !drained[l]));
                end else begin
                    if (works[l])    score[l] <= (score[l] > (sure ? 4'd11 : 4'd14)) ? 4'd15 : score[l] + (sure ? 4'd4 : 4'd1);
                    else if (bad[l]) score[l] <= lead[l] ? score[l] - AHEAD : 4'd0;
                    if (win[l])      miss[l]  <= '0;
                    else if (bad[l] && !lead[l]) miss[l] <= miss[l] + 2'd1;
                    if (alive)       idle[l]  <= '0;
                    else if (edg)    idle[l]  <= idle[l] + 8'd1;
                end
            end
        assign q[l] = {4'd0, score[l], 1'b0, slot[l], 1'b0, lead[l], locked, on};
    end

    // Ahead by 4, or as good as it can be while nobody leads: if two sets of rules are equally right, there must be a decision, too.
    // (A lane whose rules fail in this clock is either bad or stale.)
    wire win0 = !lead[0] && !bad[0] && !stale[0] && (enough[0] || (!locked && (&score[0]) && !enough[1]));
    wire win1 = !solo && !lead[1] && !bad[1] && !stale[1] && (enough[1] || (!locked && (&score[1]) && !win0));
    assign win = {win1, win0};

    // ------------------------------------------------------------------ the learner is asked when no lane has anything left to try
    assign ln_arm  = auto && !off && !learning && !locked && !(|win) && (&(done | (out & wrap) | none));
    assign install = learning && !off && ln_done && ln_ok && !locked && !(|win) && !drain[1];

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {on, solo, auto, locked, leader, learning, flip, done} <= '0;
        else if (off || !on) begin
            on   <= start;
            solo <= start && alone;
            auto <= start && !alone && ((we[0] && d[0][3] && d[0][6]) || (we[1] && d[1][3] && d[1][6]));
            {locked, leader, learning, flip, done} <= '0;
        end else begin
            locked <= (|win) || (locked && !(|trip));
            if (|win) leader <= win[1];
            learning <= ln_arm || (learning && !locked && !(|win) && !install && !(ln_done && !ln_ok));
            flip     <= flip ^ install;
            done     <= ln_arm || install || locked || (|win) ? 2'b00 : done | (out & wrap);
        end

    wire _unused = &{1'b0, d[0][15:11], d[1][15:11]};
`ifndef SYNTHESIS
    // everything that the tests compare with the model, in the order of pack_units() in tb/lockstep.py
    wire [50:0] dbg = {solo, on, auto, locked, leader, learning, flip, done, slot, score, miss, idle, drain, begun, first};
    wire        unused_dbg = &{1'b0, dbg};
`endif
endmodule

`default_nettype wire
