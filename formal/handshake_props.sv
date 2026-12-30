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
    input wire          clk, run, run_next, halted, tx_empty, tx_pop, rx_full, rx_push, rxovf, overrun, done,
    input wire [31:0]   instr,
    input wire [7:0]    tx_data, rx_data,
    input wire [15:0]   x, y, z, osr, isr, per, cfg, in_lvl, out_q, sig_d, sig_q,
    input wire [7:0]    frac, oe_q,
    input wire [31:0]   crc, poly,
    input wire [AW-1:0] pc,
    input wire [15:0]   out_we, out_d,                                // everything a thread does to the world outside
    input wire [7:0]    oe_we, oe_d,
    input wire [3:0]    flag_set, flag_clr,
    input wire          sig_we, bit_we, rx_last, stufferr,
    input wire [2:0]    ones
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
    // (`pins` is read only)
    `IF_NEXT(a_pull_pc, run_next && tx_pop && r == 4'd12, pc == $past(got[AW-1:0]))
    `IF_NEXT(a_nothing, run_next && pull && tx_empty, regs == $past(regs))

    // to the pins, high byte of the register: which ones, low byte: their levels
    wire [7:0] which = got[15:8], level = got[7:0];
    `IF_THEN(a_pull_uo, tx_pop && r == 4'd14, out_we == {8'd0, which} && (out_d[7:0] & which) == (level & which) && oe_we == '0)
    `IF_THEN(a_pull_uio, tx_pop && r == 4'd15, out_we == {which, 8'd0} && (out_d[15:8] & which) == (level & which) && oe_we == which && (oe_d & which) == which)

    // "While it waits it has no effect", nor does a thread that is halted or stopped.  That a wait ends when it should (`done`) is proven in timer_props.sv.
    wire blocked = fifo ? !nb && (push ? rx_full : tx_empty) : !done;
    `IF_THEN(a_silent, !on || blocked, out_we == '0 && oe_we == '0 && flag_set == '0 && flag_clr == '0 && !sig_we && !bit_we && !tx_pop && !rx_push)
    `IF_NEXT(a_still, run_next && on && blocked, $stable(regs) && $stable(pc) && $stable(rx_last) && $stable(ones) && $stable(stufferr))
    `IF_THEN(a_no_pins, fifo && !tx_pop, out_we == '0 && oe_we == '0)                         // a push, or a pull.nb from an empty FIFO
    `IF_THEN(a_flags, on && done, {flag_clr, flag_set} == (instr[31:28] == 4'b1011 ? instr[15:8] : 8'd0) && sig_we == (instr[31:27] == 5'b11001))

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

    // and this is how a program asks: berr, btxe, brxf
    wire       asks = on && instr[31:28] == 4'b1001;
    wire       flag = r[1] ? stufferr : r[0] ? rxovf : overrun;
    `IF_NEXT(a_berr, run_next && asks && instr[27:24] == 4'd14, pc == ($past(flag) ? $past(instr[AW-1:0]) : $past(pc) + 1'b1))
    `IF_NEXT(a_btxe, run_next && asks && instr[27:24] == 4'd10, pc == ($past(tx_empty) ? $past(instr[AW-1:0]) : $past(pc) + 1'b1))
    `IF_NEXT(a_brxf, run_next && asks && instr[27:24] == 4'd11, pc == ($past(rx_full) ? $past(instr[AW-1:0]) : $past(pc) + 1'b1))
    // the loops around them: djnz counts once, in the clock in which its wait is over  (MANCH and USB can run an event twice)
    `IF_NEXT(a_djnz, run_next && on && done && !instr[31] && instr[9:8] == 2'd1 && !cfg[12], x == $past(x) - 16'd1 && pc == ($past(x) != 16'd1 ? $past(instr[AW-1:0]) : $past(pc) + 1'b1))
    `IF_NEXT(a_loop, run_next && asks && instr[27:24] == 4'd9, pc == ($past(v) != 16'd1 ? $past(instr[AW-1:0]) : $past(pc) + 1'b1))        // `pc` cannot be counted

    // Nothing else is written: each register changes only if the instruction is one that writes it.
    wire       alu = instr[31:28] == 4'b1000, sget = instr[31:27] == 5'b11000, count = instr[31:24] == 8'b1001_1001, event_ = !instr[31], ctl = instr[31:28] == 4'b1011;
    wire       sends = event_ && (instr[23:21] == 3'd4 || instr[23:21] == 3'd5 || instr[23:21] == 3'd7);
    wire       takes = event_ && instr[10];
    wire       feeds = (cfg[8] || cfg[7:6] == 2'd1 || cfg[7:6] == 2'd2) && (sends || takes);
    for (genvar i = 0; i < 12; i++) begin : g_write
        wire may = ((alu || sget || count || tx_pop) && r == 4'(i)) || (i == 0 && event_ && instr[9:8] == 2'd1) || (i == 3 && sends) || (i == 4 && takes)
                   || ((i == 8 || i == 9) && (feeds || (ctl && (instr[2] || instr[3]))));
        `IF_NEXT(a_only, run_next && on && !may, regs[i] == $past(regs[i]))
        localparam logic [15:0] WIDTH = (i == 6) ? 16'h00FF : (i == 7) ? 16'h3FFF : 16'hFFFF;
        `IF_NEXT(a_count, run_next && on && count && r == 4'(i), regs[i] == (($past(regs[i]) - 16'd1) & WIDTH))
    end
    // the same for the pins: an event, or an instruction that writes the register uo or uio, and then only pins of this port
    wire       writes = alu || sget || count || tx_pop;
    `IF_THEN(a_ports, on && !event_, (out_we[7:0] == '0 || (writes && r == 4'd14)) && ((out_we[15:8] | oe_we) == '0 || (writes && r == 4'd15)))
    // and for the address: these go on to the next one, unless they write pc
    `IF_NEXT(a_goes_on, run_next && on && (alu || instr[31:28] == 4'b1100) && !((alu || sget) && r == 4'd12), pc == $past(pc) + 1'b1)
    `IF_NEXT(a_sget_pc, run_next && on && sget && r == 4'd12, pc == $past(sig_q[AW-1:0]))

    `IF_THEN(a_clean, !run_was, !rxovf && pc == '0 && regs == '0)                             // also in the first clock after a reset
    `IF_NEXT(a_frozen, run_next && !on, $stable(rxovf) && $stable(pc) && $stable(regs))      // halted, or in the clock before the first instruction

    `REACH(c_stall, $past(push && !nb && rx_full) && rx_push)
    `REACH(c_pull, $past(pull && !nb && tx_empty) && tx_pop)
    `REACH(c_ovf, $past(push && nb && rx_full && !rxovf) && rxovf)
    `REACH(c_empty, $past(pull && nb && tx_empty) && run)
    `REACH(c_clrerr, clrerr && rxovf)
    `REACH(c_pull_pc, $past(tx_pop && r == 4'd12 && !high) && run && pc == AW'(33))
    `REACH(c_last, tx_pop && !run_next)
    `REACH(c_silent, on && !done && instr[31:28] == 4'b1011 && instr[11:8] != '0)
    `REACH(c_pull_uio, tx_pop && r == 4'd15 && which == 8'h81)
endmodule

bind proto_thread handshake_props #(.AW(AW)) u_handshake_props (.cfg(16'(cfg)), .*);

`default_nettype wire
