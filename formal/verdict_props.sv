// proto_learner: the answer is the one that docs/ISA.md, section 6, gives for the edges that were there.  learner_props.sv says that there is an answer, and when; this says which.
//
//   1. what is counted      counters of our own take in the pins, and those of the learner are equal to them in every clock
//   2. the way              which pin is the busiest one, which runs make the first average, and when it measures again
//   3. the verdict          behind a measurement that was judged, every field is what the table makes of these counts, for any counts at all.  Without one, every field is 0
//
// The table is written here as it stands there: 15/16 "fall into one level", and not "the rarer one has at most 1/16", as the RTL has it.  Every input is free in every clock.
// It does not say that the table fits the protocols of this world.  That is statistics; for that there are tb/test_units.py and tb/adversary.py.
`default_nettype none
`include "sva.svh"

module verdict_props (
    input wire             clk, rst_n, arm, stop, done, synced, tick, credible, sync, susp, syncbad,
    input wire [3:0]       lvl, edg, arm_mask, mask, f, e1, u, k,
    input wire [2:0]       state, sc,
    input wire [15:0]      rc, tm, unit_d, fd, result, pairs,
    input wire [7:0]       unit_n, fn, w0, w1, hm, hg, roles,
    input wire [5:0]       cnt, pdiff, psame,
    input wire [1:0]       prim, mode, partner, code,
    input wire [15:0][7:0] m,
    input wire [5:0][7:0]  q
);
    localparam logic [2:0] IDLE = 3'd0, FIND = 3'd1, TMIN = 3'd2, AVG = 3'd3, MEAS = 3'd4, EVAL = 3'd5;
    localparam logic [1:0] SINGLE = 2'd0, CLOCKED = 2'd1, DIFFERENTIAL = 2'd2, REDUNDANT = 2'd3, CLOCK = 2'd1, DATA = 2'd2, FRAME = 2'd3, MANCH = 2'd2, USB = 2'd3;

    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    function automatic logic [1:0] first_of(input int p);            // the pairs 01 02 03 12 13 23
        first_of = (p < 3) ? 2'd0 : (p < 5) ? 2'd1 : 2'd2;
    endfunction
    function automatic logic [1:0] second_of(input int p);
        second_of = (p == 0) ? 2'd1 : (p == 1 || p == 3) ? 2'd2 : 2'd3;
    endfunction
    function automatic logic [11:0] more(input logic [11:0] a, input logic [11:0] b);
        more = (a > b) ? a : b;
    endfunction
    function automatic logic [11:0] less(input logic [11:0] a, input logic [11:0] b);
        less = (a > b) ? b : a;
    endfunction
    function automatic logic [1:0] lowest(input logic [3:0] some);
        lowest = 2'd3;
        for (int j = 3; j >= 0; j--) if (some[j]) lowest = 2'(j);
    endfunction

    // ------------------------------------------------------------------ 1. what is counted
    // "A pin has to keep a new level for two clocks, else it was a glitch": in the clock of a change it keeps the old one.  A change counts with the levels of the clock behind it, so "the two pins of a pair may change one clock apart".
    logic [3:0]           level, changed, looked;                    // `looked`: the pins that LEARN_ARM has named, or all
    wire  [3:0]           next = (edg & level) | (~edg & lvl);
    logic [3:0][7:0]      edges;
    logic [3:0][3:0][7:0] low;                                       // low[i][j]: edges of pin j, while pin i is low
    logic [5:0][7:0]      equal;                                     // edges of the second pin of a pair, behind which both are equal
    logic [7:0]           uneven0, uneven1, longer, pauses;          // runs of the busiest pin: not one symbol long, at each level; 3 to 9 symbols; 10 or more
    logic                 burst, first_long, sync_seen, other;       // behind a pause, and not yet decided; its first run was no single symbol; a SYNC; something else
    logic [2:0]           singles;                                   // runs of one symbol in this burst so far

    // Runs of the busiest pin, by its edges alone.  None of the numbers that the learner keeps for this is taken for granted.
    logic        running;                                            // it has had an edge since this part of the measurement began, so the next one ends a whole run
    logic [15:0] run_length, shortest;                                   // clocks since that edge, as far as 16 bits go; the shortest run
    logic [7:0]  all_units;                                          // of all runs that were measured, but the pauses
    logic [15:0] all_clocks;

    logic [3:0] has16, has128;
    always_comb for (int j = 0; j < 4; j++) begin
        has16[j]  = edges[j] >= 8'd16;
        has128[j] = edges[j] >= 8'd128;
    end
    wire        ends    = changed[prim];                             // a run of the busiest pin
    wire        shorter = ends && running && 18'(run_length) * 4 < 18'(shortest) * 3;                              // "shorter than 3/4 of the shortest one so far"
    wire        anew    = !stop && state == MEAS && shorter;
    wire        other_pin = !stop && state == MEAS && !shorter && has128 != '0 && edges[prim] < 8'd96;
    wire        found   = !stop && state == FIND && has16 != '0;
    wire        counts  = !stop && (state == FIND || (state == MEAS && running && !shorter && has128 == '0));
    wire [3:0]  ticked  = u + 4'(tick && u != 4'd10);                // learner_props.sv, a_units: of this run
    wire [3:0]  long    = (ticked == '0) ? 4'd1 : ticked;
    wire        was     = !next[prim];
    wire        taken   = state == MEAS && counts && ends && long != 4'd10 && run_length != 16'hFFFF && 17'(all_clocks) + 17'(run_length) < 17'd65536 && 9'(all_units) + 9'(long) < 9'd256;      // "up to 2^16 clocks or 255 symbols in all"
    // "16 more of about that length for their average (it looks at up to 64 for that)"
    wire        alike  = 18'(run_length) * 2 <= 18'(shortest) * 3 + 18'(shortest < 16'd4 ? 2 : 0);
    wire        room   = 17'(unit_d) + 17'(run_length) < 17'd65536;
    wire [7:0]  n_next = unit_n + 8'(alike && room);
    wire [15:0] d_next = unit_d + ((alike && room) ? run_length : 16'd0);
    wire        enough = n_next == 8'd16 || (alike && !room) || cnt == 6'd63;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {running, run_length, shortest, all_units, all_clocks} <= '0;
        else begin
            run_length <= arm ? 16'd0 : ends ? 16'd1 : run_length + 16'(run_length != 16'hFFFF);
            if (arm || found || other_pin)                             running <= 1'b0;
            else if (state == AVG && ends && !shorter && enough)       running <= 1'b0;             // the measurement begins with an edge of its own
            else if (state inside {TMIN, AVG, MEAS} && ends)           running <= 1'b1;
            if (found || other_pin)                                    shortest <= 16'hFFFF;
            else if (shorter && state inside {AVG, MEAS})              shortest <= run_length;
            else if (state == TMIN && ends && running && run_length < shortest) shortest <= run_length;
            if (arm || anew || other_pin)                              {all_units, all_clocks} <= '0;
            else if (taken)                                            {all_units, all_clocks} <= {all_units + 8'(long), all_clocks + run_length};
        end
    wire        measures = state inside {TMIN, AVG, MEAS};
    `IF_THEN(v_running, state == FIND || measures, synced == running)
    `IF_THEN(v_length, measures && running, rc == run_length)
    `IF_THEN(v_shortest, measures, tm == shortest)
    `ALWAYS(v_sums, {fn, fd} == {all_units, all_clocks})
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            {level, changed, looked, edges, low, equal} <= '0;
            {uneven0, uneven1, longer, pauses, burst, first_long, sync_seen, other, singles} <= '0;
        end else begin
            level   <= next;
            changed <= (arm || state == IDLE) ? 4'd0 : (next ^ level) & looked;
            if (arm) looked <= (arm_mask == '0) ? 4'hF : arm_mask;
            if (arm || anew || other_pin || found) begin
                {edges, low, equal} <= '0;
                if (!found || arm) {uneven0, uneven1, longer, pauses, burst, first_long, sync_seen, other, singles} <= '0;
            end else if (counts) begin
                for (int j = 0; j < 4; j++) if (changed[j]) begin
                    edges[j] <= edges[j] + 8'd1;
                    for (int i = 0; i < 4; i++) if (i != j && !next[i]) low[i][j] <= low[i][j] + 8'd1;
                end
                for (int p = 0; p < 6; p++)
                    if (changed[second_of(p)] && next[first_of(p)] == next[second_of(p)]) equal[p] <= equal[p] + 8'd1;
                if (state == MEAS && ends) begin
                    if (long != 4'd1 && !was) uneven0 <= uneven0 + 8'd1;
                    if (long != 4'd1 && was)  uneven1 <= uneven1 + 8'd1;
                    if (long inside {[4'd3:4'd9]}) longer <= longer + 8'd1;
                    if (long >= 4'd10) begin                         // "after a pause of ten symbols or more"
                        pauses     <= pauses + 8'd1;
                        burst      <= 1'b1;
                        first_long <= 1'b0;
                        singles    <= 3'd0;
                    end else if (burst) begin
                        if (first_long || (long == 4'd1) != (singles != 3'd6)) begin
                            if (singles == 3'd0 && !first_long) first_long <= 1'b1;                 // "a single pulse between two pauses is no burst"
                            else {burst, first_long, singles, other} <= {1'b0, 1'b0, 3'd0, 1'b1};
                        end else if (singles == 3'd6) {burst, singles, sync_seen} <= {1'b0, 3'd0, 1'b1};      // "six runs of one symbol and a longer one"
                        else singles <= singles + 3'd1;
                    end
                end
            end
        end
    `ALWAYS(v_level, f == level)
    `ALWAYS(v_changed, e1 == changed)
    `IF_THEN(v_mask, state != IDLE, mask == looked)
    for (genvar j = 0; j < 4; j++) begin : g_pin
        `ALWAYS(v_edges, m[5*j] == edges[j])
        for (genvar i = 0; i < 4; i++) if (i != j) begin : g_low
            `ALWAYS(v_low, m[4*i+j] == low[i][j])
        end
    end
    `ALWAYS(v_equal, q == equal)
    `ALWAYS(v_runs, {w0, w1, hm, hg} == {uneven0, uneven1, longer, pauses})
    `ALWAYS(v_burst, sync == sync_seen && syncbad == other && susp == first_long && sc == (burst ? 3'd7 - singles : 3'd0) && singles <= 3'd6 && (burst || singles == '0) && (!first_long || (burst && singles == '0)))
    `IF_THEN(v_empty, state inside {TMIN, AVG} || (state == MEAS && !running), {all_units, all_clocks, edges, low, equal, uneven0, uneven1, longer, pauses, burst, first_long, sync_seen, other} == '0)
    `IF_THEN(v_fresh, state == FIND, {all_units, all_clocks, uneven0, uneven1, longer, pauses, burst, first_long, sync_seen, other} == '0)

    // ------------------------------------------------------------------ 2. the way
    `IF_NEXT(v_arm, arm, state == FIND && !done && prim == 2'd0 && {unit_n, unit_d, edges} == '0)
    `IF_NEXT(v_find, !arm && state == FIND && !stop, state == ($past(found) ? TMIN : FIND))
    `IF_NEXT(v_begin, !arm && (found || other_pin), state == TMIN && prim == lowest($past(found ? has16 : has128)) && cnt == '0)
    `IF_NEXT(v_prim, !arm && !found && !other_pin, prim == $past(prim))
    wire goes_on = !arm && !stop;
    wire run16   = ends && running && cnt == 6'd15;                   // "16 runs for the shortest one"
    `IF_NEXT(v_sixteen, goes_on && state == TMIN, state == ($past(run16) ? AVG : TMIN) && cnt == ($past(run16) ? 6'd0 : $past(cnt) + 6'($past(ends && running))) && (!$past(run16) || {unit_n, unit_d} == '0))
    `IF_NEXT(v_again, goes_on && state inside {AVG, MEAS} && shorter, state == AVG && {unit_n, unit_d, cnt} == '0)
    `IF_NEXT(v_average, goes_on && state == AVG && ends && !shorter, state == ($past(enough) ? MEAS : AVG) && cnt == ($past(enough) ? 6'd0 : $past(cnt) + 6'd1)
                                                                     && {unit_n, unit_d} == (($past(enough) && $past(n_next) == '0) ? {8'd1, $past(shortest)} : $past({n_next, d_next})))
    `IF_NEXT(v_waits, goes_on && state == AVG && !ends, state == AVG && {unit_n, unit_d, cnt} == $past({unit_n, unit_d, cnt}))
    `IF_NEXT(v_measured, goes_on && state == MEAS && !shorter && !other_pin, state == ($past(has128 != '0) ? EVAL : MEAS) && {unit_n, unit_d} == $past({unit_n, unit_d}))
    `IF_NEXT(v_judging, !arm && state == EVAL, ($past(k) == 4'd10) ? (state == IDLE && done && k == '0) : (state == EVAL && k == $past(k) + 4'd1))
    `IF_NEXT(v_rests, !arm && state == IDLE, state == IDLE && {done, result, roles, pairs, unit_n, unit_d} == $past({done, result, roles, pairs, unit_n, unit_d}))

    // ------------------------------------------------------------------ 3. the verdict, from the counts
    logic        judged;                                             // the answer comes from EVAL, and not from a LEARN_STOP with nothing to judge
    logic [7:0]  avg_n;                                              // the first average
    logic [15:0] avg_d;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {judged, avg_n, avg_d} <= '0;
        else begin
            if (arm) judged <= 1'b0;
            else if (state == EVAL) judged <= 1'b1;
            if (state != IDLE) {avg_n, avg_d} <= {unit_n, unit_d};
        end
    `IF_THEN(v_first, state == EVAL, {avg_n, avg_d} == {unit_n, unit_d})
    `ALWAYS(v_judged, (!judged || state == EVAL || (state == IDLE && done)) && (state != EVAL || judged == (k != '0)))

    wire  [11:0] all = 12'(edges[prim]), wide = 12'(uneven0) + 12'(uneven1), ones = all - wide, twos = wide - 12'(longer) - 12'(pauses);
    wire         steady = less(12'(uneven0), 12'(uneven1)) * 16 <= all;                             // "at one of its levels it lasts one symbol, with exceptions of at most 1/16 of its edges"
    logic [5:0]  differ, same;
    logic [3:0]  frame, partner_of_clock;
    always_comb begin
        for (int p = 0; p < 6; p++) begin
            automatic logic [11:0] a = 12'(edges[first_of(p)]), b = 12'(edges[second_of(p)]), eq = 12'(equal[p]);
            automatic logic        both = a >= 32 && b >= 32 && a <= b * 2 && b <= a * 2;           // "at least 32 edges each, neither with more than twice those of the other"
            differ[p] = both && (b - eq) * 4 >= b * 3;                                              // "after 3/4 of the edges the levels are different; equal"
            same[p]   = both && eq * 4 >= b * 3;
        end
        for (int j = 0; j < 4; j++) begin
            automatic logic [11:0] e = 12'(edges[j]), d = 12'(low[j][prim]), l = 12'(low[prim][j]);
            frame[j] = 2'(j) != prim && e != '0 && more(d, all - d) * 16 >= all * 15 && e * 4 <= all;         // "at least 15/16 of the edges of the busiest pin fall into one level of this pin, and it has at most a quarter as many"
            partner_of_clock[j] = 2'(j) != prim && !frame[j] && steady && e >= 8 && more(l, e - l) * 8 >= e * 5;      // "no frame, at least 8 edges, and 5/8 of them fall into the same level of the clock"
        end
    end

    // So far: pairs 0 to 5 in the steps 0 to 5, pins 0 to 3 in the steps 6 to 9
    wire  [3:0] step = (state == EVAL) ? k : 4'd11;
    logic [5:0] pairs_done;
    logic [3:0] pins_done;
    always_comb begin
        for (int p = 0; p < 6; p++) pairs_done[p] = step > 4'(p);
        for (int j = 0; j < 4; j++) pins_done[j]  = step > 4'(j + 6);
    end
    logic [1:0] mode_is, partner_is;
    logic [7:0] roles_are;
    always_comb begin
        {mode_is, partner_is} = {SINGLE, 2'd0};
        for (int p = 5; p >= 0; p--)                                 // of several partners the lowest pin
            if (pairs_done[p] && (first_of(p) == prim || second_of(p) == prim) && (differ[p] || same[p])) begin
                mode_is    = differ[p] ? DIFFERENTIAL : REDUNDANT;
                partner_is = (first_of(p) == prim) ? second_of(p) : first_of(p);
            end
        if ((partner_of_clock & pins_done) != '0) {mode_is, partner_is} = {CLOCKED, lowest(partner_of_clock & pins_done)};           // "Clocked has priority"
        for (int j = 0; j < 4; j++)
            roles_are[2*j +: 2] = (2'(j) == prim) ? ((step == 4'd11) ? (mode_is == CLOCKED ? CLOCK : DATA) : 2'd0) : (pins_done[j] && edges[j] != '0) ? (frame[j] ? FRAME : DATA) : 2'd0;
    end
    wire [1:0] code_is = (mode_is == CLOCKED) ? 2'd0 : (twos * 8 >= all && 12'(longer) * 16 <= all) ? MANCH : (sync_seen && !other) ? USB : 2'd0;
    wire       credible_is = all >= 16 && ones * 8 >= all && all_units != '0 && (avg_n >= 8'd4 || avg_d >= 16'h8000);

    wire answers = state == EVAL || (state == IDLE && done && judged);
    `IF_THEN(v_pairs, answers, pdiff == (differ & pairs_done) && psame == (same & pairs_done))
    `IF_THEN(v_mode, answers, mode == mode_is && partner == partner_is)
    `IF_THEN(v_roles, answers, roles == roles_are)
    `IF_THEN(v_code, answers, code == ((state == IDLE) ? code_is : 2'd0))
    `IF_THEN(v_credible, answers, credible == (state == IDLE && credible_is))
    `IF_THEN(v_symbol, state == IDLE && done && judged, {unit_n, unit_d} == ((mode_is != CLOCKED && all_units != '0) ? {all_units, all_clocks} : {avg_n, avg_d}))
    `IF_THEN(v_nothing, !answers, {mode, partner, code, credible, roles, pdiff, psame} == '0)
    // and this is what a program reads
    `ALWAYS(v_read, result == {done, state != IDLE, 5'd0, credible, partner, prim, code, mode} && pairs == {2'd0, psame, 2'd0, pdiff})

    // ------------------------------------------------------------------ each verdict can be reached.  For the covers, and only for them, the pins have a given signal: five kinds, one behind the other, each with a symbol of two clocks, the fastest that the filter lets through
`ifdef VERDICT_SIGNAL
    localparam logic [2:0] K_CLOCK = 3'd0, K_DIFF = 3'd1, K_SAME = 3'd2, K_MANCH = 3'd3, K_USB = 3'd4;
    logic [2:0] kind = K_CLOCK;
    logic       begun = 1'b0, half = 1'b0, line = 1'b0, data = 1'b0;
    logic [3:0] symbol = '0, pins_were = '0;
    logic [4:0] runs = '0;
    wire  [3:0] length = (kind == K_MANCH && runs % 5 == 4) ? 4'd2 : (kind == K_USB && runs == 5'd6) ? 4'd3 : (kind == K_USB && runs == 5'd19) ? 4'd14 : 4'd1;
    wire  [4:0] period = (kind == K_MANCH || kind == K_USB) ? 5'd20 : 5'd31;
    wire  [3:0] pins = {kind == K_CLOCK && runs == 5'd7, (kind == K_DIFF) ? !line : (kind == K_SAME && line), kind == K_CLOCK && data, line};
    wire  [7:0] enough_edges = (kind == K_DIFF || kind == K_SAME) ? 8'd33 : (kind == K_USB) ? 8'd24 : 8'd20;
    always_ff @(posedge clk) begin
        begun     <= started;
        half      <= !half;
        pins_were <= pins;
        if (half) begin
            symbol <= (symbol + 4'd1 >= length) ? 4'd0 : symbol + 4'd1;
            if (symbol + 4'd1 >= length) begin
                line <= !line;
                runs <= (runs + 5'd1 == period) ? 5'd0 : runs + 5'd1;
                if (line) data <= !data;                             // behind the falling edge
            end
        end
        if (done) begin
            kind   <= kind + 3'd1;
            symbol <= '0;
            runs   <= '0;
        end
    end
    always_comb assume (!started || (rst_n && lvl == pins && edg == (pins ^ pins_were) && arm_mask == '0 && arm == (!begun || done) && stop == (state == MEAS && edges[prim] == enough_edges)));
    wire seen = ok && done && credible && prim == 2'd0;
    c_clocked:      cover property (@(posedge clk) (seen && kind == K_CLOCK && mode == CLOCKED && partner == 2'd1 && roles == {FRAME, 2'd0, DATA, CLOCK}));
    c_differential: cover property (@(posedge clk) (seen && kind == K_DIFF && mode == DIFFERENTIAL && partner == 2'd2 && pairs == 16'h0002));
    c_redundant:    cover property (@(posedge clk) (seen && kind == K_SAME && mode == REDUNDANT && partner == 2'd2 && pairs == 16'h0200));
    c_manchester:   cover property (@(posedge clk) (seen && kind == K_MANCH && mode == SINGLE && code == MANCH));
    c_usb:          cover property (@(posedge clk) (seen && kind == K_USB && mode == SINGLE && code == USB));
`endif
endmodule

bind proto_learner verdict_props u_verdict_props (.credible(ok), .*);

`default_nettype wire
