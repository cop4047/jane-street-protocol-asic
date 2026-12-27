// Program store of one thread: one write port, one read port with a registered output, no reset.
// The thread presents the address of the NEXT instruction, so `rdata` is always the instruction to execute now.
// A module of its own because it is most of the area: latches or an SRAM macro can replace it without touching the rest.
`default_nettype none

module proto_imem #(
    parameter int AW = 6
) (
    input  wire           clk,
    input  wire           we,
    input  wire  [AW-1:0] waddr,
    input  wire  [31:0]   wdata,
    input  wire  [AW-1:0] raddr,
    output logic [31:0]   rdata
);
    logic [31:0] mem [0:(1<<AW)-1];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

`default_nettype wire
