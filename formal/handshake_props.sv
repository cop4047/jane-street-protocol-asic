// The byte handshakes of a thread, for any program.  The instruction is decoded here from docs/ISA.md.
//   blocking push and pull    wait, and then move exactly one byte
//   push.nb, pull.nb          move a byte or say that they did not: rxovf, or a register that keeps its value; and they never wait
// Together with fifo_props this is "no byte is lost in silence" from a register of a running thread to the host, and back.
// "Running" matters: the instruction in the last clock before a stop still has its effects outside.  A `pull` there takes its byte out of the FIFO, and the byte ends with
// the registers of the thread, as every byte that is in one of them.  A push there does arrive.  c_last shows it.
`default_nettype none
`include "sva.svh"

module handshake_props #(
    parameter int AW = 6
) (
    input wire          clk, run, run_next, halted, tx_empty, tx_pop, rx_full, rx_push, rxovf, done,
    input wire [31:0]   instr,
    input wire [7:0]    tx_data, rx_data,
    input wire [15:0]   x, y, z, osr, isr, per, cfg, in_lvl, out_q, sig_d, sig_q,
    input wire [7:0]    frac, oe_q,
    input wire [31:0]   crc, poly,
    input wire [AW-1:0] pc
);
    logic started = 1'b0, run_was = 1'b0;
    always_ff @(posedge clk) begin
        started <= 1'b1;
        run_was <= run_next;
    end
    wire ok = started;
`ifndef IN_CORE
    always_comb if (!started) assume (!run_next);
`endif

    wire on     = run && !halted;
    wire fifo   = on && instr[31:28] == 4'b1010;
    wire push   = fifo && instr[27];
    wire pull   = fifo && !instr[27];
    wire nb     = instr[26];
    wire high   = instr[25];
    wire [3:0] r = instr[23:20];
    wire clrerr = on && done && instr[31:28] == 4'b1011 && instr[4];
    // what each register reads as: the table in docs/ISA.md, section 2
    wire [11:0][15:0] regs = {poly[31:16], poly[15:0], crc[31:16], crc[15:0], cfg, {8'd0, frac}, per, isr, osr, z, y, x};
    wire [15:0][15:0] all  = {{oe_q, out_q[15:8]}, {8'd0, out_q[7:0]}, in_lvl, 16'(pc), regs};
    wire [15:0] v    = all[r];
    wire [15:0] got  = high ? {tx_data, 8'd0} : {8'd0, tx_data};

    // never against a FIFO that would refuse
    `ALWAYS(a_push_ok, rx_push == (push && !rx_full))
    `ALWAYS(a_pull_ok, tx_pop == (pull && !tx_empty))
    `IF_THEN(a_data, rx_push, rx_data == (high ? v[15:8] : v[7:0]))

    // a thread that cannot move its byte stays where it is, with the byte
    `IF_NEXT(a_stall, run_next && fifo && !nb && (push ? rx_full : tx_empty), pc == $past(pc) && regs == $past(regs))
    `IF_NEXT(a_once, run_next && (rx_push || (tx_pop && r != 4'd12)), pc == $past(pc) + 1'b1)

    `IF_NEXT(a_nb, run_next && fifo && nb && (push ? rx_full : tx_empty), pc == $past(pc) + 1'b1)

    // a byte from the FIFO is in its register one clock later, and an empty FIFO changes nothing
    // (to the pins, uo and uio, a pull goes through the pin logic, which is not in here; `pins` is read only)
    `IF_NEXT(a_pull_pc, run_next && tx_pop && r == 4'd12, pc == $past(got[AW-1:0]))
    `IF_NEXT(a_nothing, run_next && pull && tx_empty, regs == $past(regs))

    for (genvar i = 0; i < 12; i++) begin : g_reg
        localparam logic [15:0] WIDTH = (i == 6) ? 16'h00FF : (i == 7) ? 16'h3FFF : 16'hFFFF;     // of frac and cfg
        `IF_NEXT(a_pulled, run_next && tx_pop && r == 4'(i), regs[i] == ($past(got) & WIDTH))
        `IF_NEXT(a_other, run_next && fifo && (push || r != 4'(i)), regs[i] == $past(regs[i]))
    end

    // the signal units: sput sends what its operand says, sget puts what comes back into its register
    `IF_THEN(a_sput, on && instr[31:27] == 5'b11001, sig_d == (instr[24] ? instr[15:0] : all[instr[3:0]]))
    for (genvar i = 0; i < 12; i++) begin : g_sget
        localparam logic [15:0] WIDTH = (i == 6) ? 16'h00FF : (i == 7) ? 16'h3FFF : 16'hFFFF;
        `IF_NEXT(a_sget, run_next && on && instr[31:27] == 5'b11000 && r == 4'(i), regs[i] == ($past(sig_q) & WIDTH))
    end

    // the only way to lose a byte is push.nb, and it always tells
    `IF_NEXT(a_told, run_next && on, rxovf == ($past(push && nb && rx_full) || $past(rxovf && !clrerr)))

    `IF_THEN(a_clean, !run_was, !rxovf && pc == '0 && regs == '0)                             // also in the first clock after a reset
    `IF_NEXT(a_frozen, run_next && !on, $stable(rxovf) && $stable(pc) && $stable(regs))      // halted, or in the clock before the first instruction

    `REACH(c_stall, $past(push && !nb && rx_full) && rx_push)
    `REACH(c_pull, $past(pull && !nb && tx_empty) && tx_pop)
    `REACH(c_ovf, $past(push && nb && rx_full && !rxovf) && rxovf)
    `REACH(c_empty, $past(pull && nb && tx_empty) && run)
    `REACH(c_clrerr, clrerr && rxovf)
    `REACH(c_pull_pc, $past(tx_pop && r == 4'd12 && !high) && run && pc == AW'(33))
    `REACH(c_last, tx_pop && !run_next)
endmodule

bind proto_thread handshake_props #(.AW(AW)) u_handshake_props (.cfg(16'(cfg)), .*);

`default_nettype wire
