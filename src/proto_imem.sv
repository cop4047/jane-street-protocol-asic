// Program store of one thread, 64 x 32: two SRAM macros of IHP's PDK side by side, 16 bits each.  No reset.
// One port: a clock either writes or reads.  The thread presents the address of the NEXT instruction, so `rdata` is always the instruction to execute now.
// During a write `rdata` stays as it is.
`default_nettype none

module proto_imem #(
    parameter int AW = 6                    // the macro has 64 words, so nothing else is possible
) (
    input  wire           clk,
    input  wire           we,
    input  wire  [AW-1:0] addr,
    input  wire  [31:0]   wdata,
    output wire  [31:0]   rdata
);
    if (AW != 6) begin : gen_size
        $error("the SRAM macro has 64 words");
    end

    // A_DLY has to be 1 (datasheet of the macro).
    RM_IHPSG13_1P_64x16_c2 u_lo (.A_CLK(clk), .A_MEN(1'b1), .A_WEN(we), .A_REN(!we), .A_ADDR(addr), .A_DIN(wdata[15:0]),  .A_DLY(1'b1), .A_DOUT(rdata[15:0]));
    RM_IHPSG13_1P_64x16_c2 u_hi (.A_CLK(clk), .A_MEN(1'b1), .A_WEN(we), .A_REN(!we), .A_ADDR(addr), .A_DIN(wdata[31:16]), .A_DLY(1'b1), .A_DOUT(rdata[31:16]));
endmodule

`default_nettype wire
