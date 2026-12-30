// proto_dpll of J6: n/d ticks per clock.  The module is not on this branch yet; run.py proves it wherever `--src` has the file.
//
// Balance:                  acc = base + (sum of n) - (sum of d, one for each tick)      exact, also if n and d change on the way
// Range, while d is stable: 0 <= acc < d
// Both together: after T clocks there were exactly floor((base + T n) / d) ticks.  That is all there is to know about a Bresenham accumulator.
//
// The only assumption is the one in the module's header, n <= d.  n, d, load, half, clr, en and the reset are free in every clock.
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
    always_comb assume (d == '0 || n <= d);

    logic [47:0] in, out;                   // sums since the last load; `in` has the base in it
    logic [15:0] d_was;
    logic        tame;                      // d has not changed under a remainder
    wire  [47:0] paid = out + (tick ? {32'd0, d_was} : 48'd0);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            {in, out} <= '0;
            d_was     <= '0;
            tame      <= 1'b1;
        end else if (clr) begin
            {in, out} <= '0;
            d_was     <= '0;
            tame      <= 1'b1;
        end else if (en) begin
            d_was <= d;
            if (d == '0) begin
                {in, out} <= '0;
                tame      <= 1'b1;
            end else if (load) begin
                in   <= {32'd0, n} + (half ? {33'd0, d[15:1]} : 48'd0);
                out  <= '0;
                tame <= 1'b1;
            end else begin
                in   <= in + {32'd0, n};
                out  <= paid;
                tame <= tame && (d == d_was || acc == '0);
            end
        end

    `ALWAYS(a_balance, {32'd0, acc} == in - paid)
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
    `IF_THEN(a_remainder, tame && tick && ran, acc < n_was)
    `IF_THEN(a_since, had, {32'd0, r} + since == {32'd0, acc} + (tick ? {32'd0, d_was} : 48'd0) && tame && ran && r < n_was)
    `IF_THEN(a_jitter, had && tick, since < {32'd0, d_was} + {32'd0, n_was} && since + {32'd0, n_was} > {32'd0, d_was})

    `REACH(c_uart, had && tick && d_was == 16'd25 && n_was == 16'd6 && since == 48'd30)      // 25/6 clocks: some last 5
    `REACH(c_short, had && tick && d_was == 16'd25 && n_was == 16'd6 && since == 48'd24)      // and some 4
    `REACH(c_hot, !tame && tick && acc > d)
    `REACH(c_max, had && tick && d_was == 16'hFFFF && n_was == 16'hFFFE)
endmodule

bind proto_dpll dpll_props u_dpll_props (.*);

`default_nettype wire
