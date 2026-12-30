// proto_dpll: n/d ticks per clock.
//
// Balance:                       acc = base + (sum of n) - (sum of d, one for each tick)      exact, also if n and d change on the way
// Range, while d is stable:      0 <= acc < d
// Both together: after T clocks there were exactly floor((base + T n) / d) ticks.  That is all there is to know about a Bresenham accumulator.
//
// Nothing is assumed: n, d, load, half, clr, en and the reset are free in every clock.  The module's header asks for n <= d, and a program can break that, so the
// checker keeps book: `legal` is n <= d in every step since the last load.  With n >= d there is a tick in every clock, the balance still holds modulo 2^16, and one
// load with n <= d puts everything right again, whatever was in the accumulator.
`default_nettype none
`include "sva.svh"

module dpll_props (
    input wire        clk, rst_n, clr, en, load, half, tick,
    input wire [15:0] n, d, acc
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    logic [47:0] in, out;                   // sums since the last load; `in` has the base in it
    logic [15:0] d_was;
    logic        legal;                     // n <= d in every step since then
    logic        tame;                      // d has not changed under a remainder
    wire  [47:0] paid = out + (tick ? {32'd0, d_was} : 48'd0);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            {in, out} <= '0;
            d_was     <= '0;
            legal     <= 1'b1;
            tame      <= 1'b1;
        end else if (clr) begin
            {in, out} <= '0;
            d_was     <= '0;
            legal     <= 1'b1;
            tame      <= 1'b1;
        end else if (en) begin
            d_was <= d;
            if (d == '0) begin
                {in, out} <= '0;
                legal     <= 1'b1;
                tame      <= 1'b1;
            end else if (load) begin
                in    <= {32'd0, n} + (half ? {33'd0, d[15:1]} : 48'd0);
                out   <= '0;
                legal <= n <= d;
                tame  <= n <= d;
            end else begin
                in    <= in + {32'd0, n};
                out   <= paid;
                legal <= legal && n <= d;
                tame  <= tame && n <= d && (d == d_was || acc == '0);
            end
        end

    wire [47:0] rest = in - paid;
    `IF_THEN(a_balance, legal, {32'd0, acc} == rest)
    `ALWAYS(a_modulo, acc == rest[15:0])                            // also outside the contract
    // the step itself, written once more: with this a remainder that is too large ticks in every clock until it is used up, and so does n >= d
    wire [15:0] from = !load ? acc : half ? {1'b0, d[15:1]} : 16'd0;
    `IF_NEXT(a_tick, !clr && en && d != '0, tick == ({1'b0, $past(from)} + {1'b0, $past(n)} >= {1'b0, $past(d)}))
    `IF_THEN(a_tame, tame, legal)
    `IF_THEN(a_range, tame, acc < d_was || acc == '0)
    `IF_THEN(a_origin, tick, d_was != '0)
    `IF_NEXT(a_stopped, !clr && en && d == '0, !tick && acc == '0)
    `IF_NEXT(a_cleared, clr, !tick && acc == '0)
    `IF_NEXT(a_held, !clr && !en, $stable(tick) && $stable(acc))

    // Jitter: the time from tick to tick, times n, is less than n away from d, so it is one of the two whole numbers next to d/n.
    logic [15:0] n_was;                     // of the last step
    logic        ran;                       // there was one
    logic        had;                       // a tick, and n and d have not changed since
    logic [15:0] r;                         // the remainder at that tick
    logic [47:0] since;                     // n for every clock since then
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)          {n_was, ran, had, r, since} <= '0;
        else if (clr)        {n_was, ran, had, r, since} <= '0;
        else if (en) begin
            n_was <= n;
            ran   <= d != '0;
            if (load || d == '0 || d != d_was || n != n_was || !ran || !tame) had <= 1'b0;
            else if (tick) begin
                had   <= 1'b1;
                r     <= acc;
                since <= {32'd0, n};
            end else since <= since + {32'd0, n};
        end
    `IF_THEN(a_was, legal && ran, n_was <= d_was)
    `IF_THEN(a_remainder, tame && tick && ran, acc < n_was)
    `IF_THEN(a_since, had, {32'd0, r} + since == {32'd0, acc} + (tick ? {32'd0, d_was} : 48'd0) && tame && ran && r < n_was)
    `IF_THEN(a_jitter, had && tick, since < {32'd0, d_was} + {32'd0, n_was} && since + {32'd0, n_was} > {32'd0, d_was})

`ifndef IN_LEARNER                         // which has rates of its own
    `REACH(c_uart, had && tick && d_was == 16'd25 && n_was == 16'd6 && since == 48'd30)      // 25/6 clocks: some last 5
    `REACH(c_short, had && tick && d_was == 16'd25 && n_was == 16'd6 && since == 48'd24)      // and some 4
    `REACH(c_hot, !tame && tick && acc > d)
    `REACH(c_max, had && tick && d_was == 16'hFFFF && n_was == 16'hFFFE)
    `REACH(c_wild, !legal && tick && in - paid > 48'hFFFF)         // more than the accumulator can hold
    `REACH(c_back, tame && had && tick && $past(!legal, 4))
`endif
endmodule

bind proto_dpll dpll_props u_dpll_props (.*);

`default_nettype wire
