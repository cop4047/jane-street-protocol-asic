// Black box of the SRAM macro for synthesis and lint.  Layout, timing and netlist come from the PDK (src/config.json, MACROS); the tests use IHP's
// behavioural model in tb/ihp.
`default_nettype none

(* blackbox *)
/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNDRIVEN */
/* verilator lint_off UNUSEDSIGNAL */
module RM_IHPSG13_1P_64x16_c2 (
    input  wire        A_CLK,
    input  wire        A_MEN,               // enable
    input  wire        A_WEN,               // write
    input  wire        A_REN,               // read
    input  wire [5:0]  A_ADDR,
    input  wire [15:0] A_DIN,
    input  wire        A_DLY,               // always 1
    output wire [15:0] A_DOUT
);
endmodule

`default_nettype wire
