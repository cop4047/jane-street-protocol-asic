// proto_learner: what it measures can always be used.  Bound to the learner with its proto_dpll inside.  Every input is free in every clock; `lvl` and `edg`
// need not even belong together, so this covers every line, however noisy.
//
//   unit_n <= unit_d in every state     its own time base never leaves the contract of proto_dpll, nor does that of a thread that copies the two numbers
//   credible                            is said only of a finished answer, and never of a symbol 0/0
//   LEARN_STOP                          has its answer at most 12 clocks later: in the next one, and not credible, if no run of the last measurement has begun; else that measurement is judged
//   no counter wraps, and no subtraction in EVAL goes below zero
//
// It does not say that the answer is right.  That is statistics (docs/ISA.md, section 6); for that there are tb/test_units.py and tb/adversary.py.
`default_nettype none
`include "sva.svh"

module learner_props (
    input wire             clk, rst_n, arm, stop, done, synced, tick, credible, pe,
    input wire [2:0]       state,
    input wire [15:0]      rc, tm, unit_d, fd, result, pll_n, pll_d,
    input wire             pll_rst_n, pll_clr, pll_en, pll_load, pll_half, pll_tick,
    input wire [7:0]       unit_n, fn, w0, w1, hm, hg,
    input wire [3:0]       u, k,
    input wire [5:0]       cnt,
    input wire [1:0]       prim,
    input wire [3:0]       lvl, edg, arm_mask,
    input wire [15:0][7:0] m,
    input wire [5:0][7:0]  q,
    input wire [7:0]       ep, ej, eb, qk, low, during, wide, ones, twos       // the numbers that EVAL subtracts
);
    localparam logic [2:0] IDLE = 3'd0, FIND = 3'd1, TMIN = 3'd2, AVG = 3'd3, MEAS = 3'd4, EVAL = 3'd5;
    localparam logic [11:0] PAIR_B = {2'd3, 2'd3, 2'd2, 2'd3, 2'd2, 2'd1};      // second pin of the pairs 01 02 03 12 13 23

    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    // ------------------------------------------------------------------ the rate
    `ALWAYS(a_unit, {8'd0, unit_n} <= unit_d)
    `ALWAYS(a_contract, pll_n <= pll_d && (state != MEAS || pll_d != '0))
    `IF_THEN(a_credible, result[8], result[15] && !result[14] && unit_n != '0)
    // Its time base is that of dpll_props.sv: the symbol measured so far, restarted at each edge with half a symbol, so that the ticks round the length of a run; it stands at 0 outside of MEAS.
    `ALWAYS(a_base, pll_n == {8'd0, unit_n} && pll_d == unit_d && pll_load == pe && pll_half && pll_en && pll_clr == (arm || state != MEAS) && tick == pll_tick)
    a_base_reset: assert property (@(posedge clk) pll_rst_n == rst_n);
    // the way there: every run that counts has at least one clock, and never more units than clocks
    `IF_THEN(a_run, synced, rc != '0)
    `IF_THEN(a_shortest, state inside {TMIN, AVG, MEAS}, tm != '0)
    `IF_THEN(a_synced, state == AVG, synced && unit_n < 8'd16)
    `IF_THEN(a_cnt, state == TMIN, cnt <= 6'd15)
    `IF_THEN(a_measured, state inside {MEAS, EVAL}, unit_n != '0 && unit_n <= 8'd16)
    `IF_THEN(a_ticks, state == MEAS, 16'(u) + 16'(tick) <= rc && u <= 4'd10)
    `ALWAYS(a_sum, {8'd0, fn} <= fd)
    // The symbol is the sum of the clocks by the sum of the units, over all whole runs but the pauses.  A run that no longer fits into the sums is left out; they never wrap.
    wire        full  = m[0][7] || m[5][7] || m[10][7] || m[15][7];
    wire [15:0] least = tm - {2'b00, tm[15:2]};                      // a shorter run begins the measurement again
    wire [3:0]  ticked = u + 4'(tick && u != 4'd10);
    wire [3:0]  long  = (ticked == '0) ? 4'd1 : ticked;
    wire        whole = state == MEAS && synced && pe && !arm && !stop && !full && rc >= least;
    wire        room  = long != 4'd10 && rc != 16'hFFFF && 32'(fd) + 32'(rc) < 32'd65536 && 32'(fn) + 32'(long) < 32'd256;
    `IF_NEXT(a_add, whole, fn == $past(fn + (room ? {4'd0, long} : 8'd0)) && fd == $past(fd + (room ? rc : 16'd0)))
    `IF_NEXT(a_keep, state == MEAS && !pe && !arm, (fn == $past(fn) && fd == $past(fd)) || state == TMIN)
    `IF_NEXT(a_clocks, state != IDLE && !arm, rc == ($past(pe) ? 16'd1 : $past(rc) == 16'hFFFF ? 16'hFFFF : $past(rc) + 16'd1))
    `IF_NEXT(a_min, state == TMIN && synced && pe && !arm && !stop, tm == ($past(rc < tm) ? $past(rc) : $past(tm)))
    // `u` really counts the ticks of a run, the answer is the quotient of the two sums, and the bits "done" and "busy" say what is the case
    `IF_NEXT(a_units, 1'b1, u == ($past(arm || state != MEAS || pe) ? 4'd0 : $past(ticked)))
    `IF_NEXT(a_symbol, state == EVAL && k == 4'd10 && !arm, done && {unit_n, unit_d} == (($past(result[1:0]) != 2'd1 && $past(fn) != 8'd0) ? $past({fn, fd}) : $past({unit_n, unit_d})))
    logic rst_was = 1'b0;
    always_ff @(posedge clk) rst_was <= rst_n;
    `IF_THEN(a_reset, !rst_was, result == '0 && {unit_n, unit_d} == '0)                       // no answer before the first question
    `ALWAYS(a_status, result[15] == done && result[14] == (state != IDLE))
    `IF_THEN(a_told, result[8], unit_d != '0)                        // slot 7 is never empty behind a verdict: race_props.sv
    `IF_THEN(a_ok, credible, done && unit_n != '0)

    // ------------------------------------------------------------------ it comes to an end when it is told to
    logic [3:0] waited;                     // clocks since LEARN_STOP, 0: nobody has asked
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                             waited <= '0;
        else if (arm || state == IDLE)          waited <= '0;
        else if (stop || waited != '0)          waited <= waited + 4'(waited != 4'd15);
    `IF_THEN(a_answer, waited != '0 && !done, state == EVAL && waited <= k + 4'd1)
    `ALWAYS(a_bound, waited <= 4'd12)
    `IF_NEXT(a_which, stop && !arm && !(state inside {IDLE, EVAL}), $past(state == MEAS && synced) ? state == EVAL : state == IDLE && done && !result[8])
    `ALWAYS(a_state, state <= EVAL && (k == '0 || state == EVAL) && k <= 4'd10)
    `IF_THEN(a_done, done, state == IDLE)

    // ------------------------------------------------------------------ the counters
    wire [8:0] uneven = {1'b0, w0} + {1'b0, w1}, rare = {1'b0, hm} + {1'b0, hg};
    for (genvar j = 0; j < 4; j++) begin : g_pin
        `ALWAYS(a_edges, m[5*j] <= 8'd128)
        `IF_THEN(a_find, state == FIND, m[5*j] <= 8'd16)
        for (genvar i = 0; i < 4; i++) begin : g_low
            `ALWAYS(a_part, m[4*i+j] <= m[5*j])
            `IF_THEN(a_empty, state inside {TMIN, AVG}, m[4*i+j] == '0)
        end
    end
    for (genvar p = 0; p < 6; p++) begin : g_pair
        `ALWAYS(a_pair, q[p] <= m[5*PAIR_B[2*p +: 2]])
    end
    `ALWAYS(a_wide, uneven <= {1'b0, m[{prim, prim}]})
    `ALWAYS(a_rare, rare <= uneven)
    // the operands themselves, in the steps in which they are used: every difference is what it would be with more bits
    `IF_THEN(a_pairs, state == EVAL && k < 4'd6, qk <= eb)
    `IF_THEN(a_roles, state == EVAL && k >= 4'd6 && k < 4'd10, low <= ej && during <= ep)
    `IF_THEN(a_code, state == EVAL, {1'b0, wide} == uneven && {1'b0, ones} + uneven == {1'b0, ep} && {1'b0, twos} + rare == uneven)
    `IF_THEN(a_fresh, state inside {FIND, TMIN, AVG}, {w0, w1, hm, hg, fn, fd} == '0)

    // The interesting states are 50 and more edges away from the reset.  For the covers, and only for them, the line is therefore a given one: a change in every second clock, the fastest that the filter lets through.
    // A way that exists under this restriction exists without it.
`ifdef WITNESS
    logic       begun = 1'b0, half = 1'b0, line = 1'b0, line_was = 1'b0;
    always_ff @(posedge clk) begin
        begun    <= started;
        half     <= !half;
        line     <= line ^ half;
        line_was <= line;
    end
    always_comb assume (!started || (rst_n && lvl == {3'd0, line} && edg == {3'd0, line ^ line_was} && arm_mask == '0 && arm == !begun && stop == (state == MEAS && m[0] == 8'd20)));
`endif
    `REACH(c_measured, state == MEAS && synced && tick && unit_n == 8'd16)
    `REACH(c_stop, waited == 4'd12 && done)
    `REACH(c_credible, credible && result[8])
endmodule

bind proto_learner learner_props u_learner_props (.credible(ok), .pll_n(u_unit.n), .pll_d(u_unit.d), .pll_rst_n(u_unit.rst_n), .pll_clr(u_unit.clr), .pll_en(u_unit.en),
    .pll_load(u_unit.load), .pll_half(u_unit.half), .pll_tick(u_unit.tick), .*);

`default_nettype wire
