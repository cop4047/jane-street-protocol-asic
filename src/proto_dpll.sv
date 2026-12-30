// Rational time base: n/d ticks per clock, by the method of Bresenham.  The accumulator goes up by n in every clock; when it reaches d, d is taken off
// and there is a tick.  So 60 MHz / 115200 baud is exactly 3125/6, and the ticks never drift, whatever the rate.
//
// `load` restarts it with a whole period to go, or with half of one if `half`: an edge of the line puts the phase right in a single clock.
// The tick is a flip-flop that is calculated one clock ahead, so the adder is not in front of the branch logic of a thread.
`default_nettype none

module proto_dpll (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         clr,                // held at 0
    input  wire         en,
    input  wire  [15:0] n,
    input  wire  [15:0] d,                  // 0: stopped
    input  wire         load,
    input  wire         half,
    output logic [15:0] acc,
    output logic        tick                // for d > 0 and n <= d: ceil(d / n) clocks after a load, ceil((d - d/2) / n) after half a load
);
    wire [15:0] base = !load ? acc : half ? {1'b0, d[15:1]} : 16'd0;
    wire [16:0] sum  = {1'b0, base} + {1'b0, n};
    wire [17:0] diff = {1'b0, sum} - {2'b00, d};
    wire        on   = |d;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            acc  <= '0;
            tick <= 1'b0;
        end else if (clr) begin
            acc  <= '0;
            tick <= 1'b0;
        end else if (en) begin
            acc  <= !on ? '0 : diff[17] ? sum[15:0] : diff[15:0];
            tick <= on && !diff[17];
        end
    wire _unused = &{diff[16], 1'b0};
endmodule

`default_nettype wire
