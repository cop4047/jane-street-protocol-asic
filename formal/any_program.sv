// proto_core with any program at all: this replaces proto_imem by a store that returns an arbitrary word in every clock.
// It can do everything that the real one can, so what is proven with it holds for every program and every moment of loading it.
`default_nettype none
`include "sva.svh"

module proto_imem #(
    parameter int AW = 6
) (
    input  wire           clk,
    input  wire           we,
    input  wire  [AW-1:0] addr,
    input  wire  [31:0]   wdata,
    output wire  [31:0]   rdata
);
    any_value #(.WIDTH(32)) u_word (.Y(rdata));
    wire _unused = &{clk, we, addr, wdata, 1'b0};
endmodule

`default_nettype wire
