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
    input wire [15:0]   x, y, z, osr, isr,
    input wire [AW-1:0] pc
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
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
    wire general = r < 4'd5;
    logic [15:0] v;
    wire [4:0][15:0] regs = {isr, osr, z, y, x};
    always_comb
        case (r)
            4'd0:    v = x;
            4'd1:    v = y;
            4'd2:    v = z;
            4'd3:    v = osr;
            default: v = isr;
        endcase

    // never against a FIFO that would refuse
    `ALWAYS(a_push_ok, rx_push == (push && !rx_full))
    `ALWAYS(a_pull_ok, tx_pop == (pull && !tx_empty))
    `IF_THEN(a_data, rx_push && general, rx_data == (high ? v[15:8] : v[7:0]))

    // a thread that cannot move its byte stays where it is, with the byte
    `IF_NEXT(a_stall, run_next && fifo && !nb && (push ? rx_full : tx_empty), pc == $past(pc) && {x, y, z, osr, isr} == $past({x, y, z, osr, isr}))
    `IF_NEXT(a_once, run_next && (rx_push || (tx_pop && r != 4'd12)), pc == $past(pc) + 1'b1)

    `IF_NEXT(a_nb, run_next && fifo && nb && (push ? rx_full : tx_empty), pc == $past(pc) + 1'b1)

    // a byte from the FIFO is in its register one clock later, and an empty FIFO changes nothing
    `IF_NEXT(a_pulled, run_next && tx_pop && general, ($past(r) == 4'd0 ? x : $past(r) == 4'd1 ? y : $past(r) == 4'd2 ? z : $past(r) == 4'd3 ? osr : isr) == $past(high ? {tx_data, 8'd0} : {8'd0, tx_data}))
    `IF_NEXT(a_nothing, run_next && pull && tx_empty, {x, y, z, osr, isr} == $past({x, y, z, osr, isr}))

    for (genvar i = 0; i < 5; i++) begin : g_other
        `IF_NEXT(a_other, run_next && fifo && (push || r != 4'(i)), regs[i] == $past(regs[i]))
    end

    // the only way to lose a byte is push.nb, and it always tells
    `IF_NEXT(a_told, run_next && on, rxovf == ($past(push && nb && rx_full) || $past(rxovf && !clrerr)))

    `IF_NEXT(a_clean, !run_next, !rxovf)

    `REACH(c_stall, $past(push && !nb && rx_full) && rx_push)
    `REACH(c_pull, $past(pull && !nb && tx_empty) && tx_pop)
    `REACH(c_ovf, $past(push && nb && rx_full && !rxovf) && rxovf)
    `REACH(c_empty, $past(pull && nb && tx_empty) && run)
    `REACH(c_clrerr, clrerr && rxovf)
    `REACH(c_last, tx_pop && !run_next)
endmodule

bind proto_thread handshake_props #(.AW(AW)) u_handshake_props (.*);

`default_nettype wire
