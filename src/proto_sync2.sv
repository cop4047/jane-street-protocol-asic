// Two flip-flops for independent single-bit signals, adapted from mdp_sync2 of the fpga-pipeline library.  The ASIC version has a
// reset, because flip-flops do not start at 0 on silicon, and no Xilinx attributes.
// Never use it for a binary bus: its bits may arrive in different clocks.
`default_nettype none

module proto_sync2 #(
    parameter int W = 1
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire  [W-1:0] d,
    output logic [W-1:0] q
);
    logic [W-1:0] s1;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {q, s1} <= '0;
        else        {q, s1} <= {s1, d};
endmodule

`default_nettype wire
