// The arithmetic of proto_thread, from the table in docs/ISA.md: rd = ra op b, for all operands.  Each operation is an assertion of its own, so that a failure has a name.
// The RTL has one adder and one shifter for everything; here each operation is what the language says.  Where the result goes: handshake_props.sv, a_result.
`default_nettype none
`include "sva.svh"

module alu_props #(
    parameter int AW = 6
) (
    input wire          clk, run, halted,
    input wire [31:0]   instr,
    input wire [15:0]   x, y, z, osr, isr, per, cfg, in_lvl, out_q, alu,
    input wire [7:0]    frac, oe_q,
    input wire [31:0]   crc, poly,
    input wire [AW-1:0] pc
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok   = 1'b1;
    wire calc = run && !halted && instr[31:28] == 4'b1000;
    wire [2:0] op = instr[27:25];
    wire [15:0][15:0] all = {{oe_q, out_q[15:8]}, {8'd0, out_q[7:0]}, in_lvl, 16'(pc), poly[31:16], poly[15:0], crc[31:16], crc[15:0], cfg, {8'd0, frac}, per, isr, osr, z, y, x};
    wire [15:0] a = all[instr[19:16]], b = instr[24] ? instr[15:0] : all[instr[3:0]];
    `IF_THEN(a_mov, calc && op == 3'd0, alu == b)
    `IF_THEN(a_add, calc && op == 3'd1, alu == a + b)
    `IF_THEN(a_sub, calc && op == 3'd2, alu == a - b)
    `IF_THEN(a_and, calc && op == 3'd3, alu == (a & b))
    `IF_THEN(a_or, calc && op == 3'd4, alu == (a | b))
    `IF_THEN(a_xor, calc && op == 3'd5, alu == (a ^ b))
    `IF_THEN(a_shl, calc && op == 3'd6, alu == a << b[3:0])
    `IF_THEN(a_shr, calc && op == 3'd7, alu == a >> b[3:0])
    `REACH(c_borrow, calc && op == 3'd2 && a < b && a != '0)
    `REACH(c_shift, calc && op == 3'd6 && b[3:0] == 4'd15 && alu != '0)
endmodule

bind proto_thread alu_props #(.AW(AW)) u_alu_props (.cfg(16'(cfg)), .*);

`default_nettype wire
