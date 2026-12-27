// Reset synchroniser, adapted from mdp_rst_sync of the fpga-pipeline library, for an active-low reset.
// Asserts at once, releases two clocks later in step with the clock.
`default_nettype none

module proto_rst_sync (
    input  wire  clk,
    input  wire  arst_n,
    output logic rst_n
);
    logic s1;
    always_ff @(posedge clk or negedge arst_n)
        if (!arst_n) {rst_n, s1} <= 2'b00;
        else         {rst_n, s1} <= {s1, 1'b1};
endmodule

`default_nettype wire
