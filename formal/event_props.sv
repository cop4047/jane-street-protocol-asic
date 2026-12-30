// What an event does in the clock in which its wait is over: the pins, the line codes, the shift registers and the CRC.  From docs/ISA.md, sections 2 to 4, for any program.
// When the wait is over, and where the thread goes then, is in timer_props.sv; what an instruction must not touch, in handshake_props.sv.
//
// The RTL collects masks for all pins at once.  Here each pin asks for itself: does slot A name me, does slot B, and what do they want?  So the two have no step in common.
`default_nettype none
`include "sva.svh"

module event_props #(
    parameter int AW = 6
) (
    input wire          clk, run, run_next, halted, done, phase, rx_last, stufferr,
    input wire [31:0]   instr,
    input wire [15:0]   x, osr, isr, cfg, in_lvl, in_edge, out_q, out_we, out_d,
    input wire [7:0]    oe_we, oe_d,
    input wire [31:0]   crc, poly,
    input wire [2:0]    ones,
    input wire          bit_we, bit_d,
    input wire [AW-1:0] pc, npc
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = started;
    always_comb if (!started) assume (!run && !run_next);            // as in timer_props.sv, a_first: proven in proto_core

    wire       go    = run && !halted && done && !instr[31];
    wire [2:0] op_a  = instr[23:21];
    wire [3:0] pin_a = instr[20:17], pin_b = instr[14:11];
    wire [1:0] op_b  = instr[16:15];
    wire       sends = op_a == 3'd4 || op_a == 3'd5 || op_a == 3'd7, takes = instr[10];

    // ------------------------------------------------------------------ line codes: the table in section 2
    wire [1:0] code   = cfg[12:11];
    wire       nrzi   = code == 2'd1, manch = code == 2'd2 && !cfg[10], usb = code == 2'd3;
    wire       data   = cfg[8] ? (cfg[9] ? !crc[0] : crc[0]) : (cfg[4] ? osr[15] : osr[0]);     // the bit to be sent
    wire       level  = in_lvl[cfg[3:0]];
    wire       heard  = (nrzi || usb) ? (level == rx_last) : level;                             // the bit that was received
    logic      symbol;                                                                          // what is on the line for it
    always_comb
        if (usb && phase)      symbol = !out_q[pin_a];               // the stuffed 0
        else if (nrzi || usb)  symbol = data ? out_q[pin_a] : !out_q[pin_a];
        else if (manch)        symbol = phase ? data : !data;        // the complement, then the bit
        else                   symbol = data;
    // The clock in which the instruction does the rest: at once, or in the second of two passes.
    wire       counted = sends ? data : heard;                       // USB counts the ones of `out` if there are both
    wire       sixth   = usb && (sends || takes) && counted && ones == 3'd5;
    wire       first   = (manch && sends && !phase) || (usb && sends && !phase && sixth);       // of two passes of a sender
    wire       drop    = usb && phase && takes && !sends;            // the stuffed bit of a receiver
    wire       rest    = go && !first && !drop;

    // ------------------------------------------------------------------ pins.  "If A and B name the same pin, A wins (level and enable separately)"
    for (genvar i = 0; i < 16; i++) begin : g_pin
        localparam logic [3:0] ME = 4'(i);
        localparam bit         HAS_OE = i >= 8;
        wire a_me   = op_a != 3'd0 && pin_a == ME;
        wire a_twin = op_a == 3'd7 && pin_a == (ME ^ 4'd1);
        wire b_me   = op_b != 2'd0 && pin_b == ME;
        logic a_one, a_free;                                         // slot A wants a 1; it releases
        always_comb begin
            a_free = 1'b0;
            case (op_a)
                3'd1:    a_one = 1'b0;                               // lo
                3'd2:    a_one = 1'b1;                               // hi
                3'd3:    a_one = !out_q[i];                          // tgl
                3'd4:    a_one = symbol;                             // out
                3'd5:    begin a_one = 1'b1; if (symbol) a_free = 1'b1; else a_one = 1'b0; end      // outod
                3'd6:    begin a_one = 1'b1; a_free = 1'b1; end      // z
                default: a_one = a_twin ? !symbol : symbol;          // outdiff
            endcase
        end
        wire a_in   = a_me || a_twin;
        wire b_free = op_b == 2'd3, b_one = op_b != 2'd1;
        // uo has no enable: a released pin is high.  A released uio pin keeps its flip-flop.
        wire a_level = a_in && (!a_free || !HAS_OE), b_level = b_me && (!b_free || !HAS_OE);
        `IF_THEN(a_we, go, out_we[i] == (a_level || b_level))
        `IF_THEN(a_d, go && out_we[i], out_d[i] == (a_level ? a_one : b_one))
        if (HAS_OE) begin : g_oe
            `IF_THEN(a_oe_we, go, oe_we[i-8] == (a_in || b_me))
            `IF_THEN(a_oe, go && oe_we[i-8], oe_d[i-8] == (a_in ? !a_free : !b_free))
        end
    end

    // ------------------------------------------------------------------ shift registers
    `IF_NEXT(a_osr, run_next && go, osr == ($past(rest && sends && !cfg[8]) ? ($past(cfg[4]) ? $past(osr) << 1 : $past(osr) >> 1) : $past(osr)))
    `IF_NEXT(a_isr, run_next && go, isr == ($past(rest && takes) ? ($past(cfg[5]) ? {$past(isr[14:0]), $past(heard)} : {$past(heard), $past(isr[15:1])}) : $past(isr)))
    `IF_THEN(a_bits, 1'b1, bit_we == (rest && takes) && (!bit_we || bit_d == heard))
    `IF_NEXT(a_last, run_next && run && !halted, rx_last == ($past(go && takes) ? $past(level) : $past(rx_last)))         // "Every `in` stores the level, whatever the code is"

    // ------------------------------------------------------------------ CRC, section 4: crc <- (crc >> 1) xor (poly if crc[0] xor b, else 0)
    wire         feeds = rest && !cfg[8] && ((cfg[7:6] == 2'd1 && sends) || (cfg[7:6] == 2'd2 && takes));
    wire         fed   = cfg[7:6] == 2'd1 ? data : heard;
    wire         empties = rest && cfg[8] && sends;                  // TXCRC sends it and takes in nothing
    wire  [31:0] stepped = (crc[0] != fed) ? (crc >> 1) ^ poly : crc >> 1;
    `IF_NEXT(a_crc, run_next && go, crc == ($past(feeds) ? $past(stepped) : $past(empties) ? $past(crc >> 1) : $past(crc)))
    // crc0 and crc1.  Ones over the width of the polynomial: a row of ones from bit 0 on that ends where the polynomial does
    wire         ctl = run && !halted && done && instr[31:28] == 4'b1011;
    `IF_NEXT(a_crc0, run_next && ctl && instr[2] && !instr[3], crc == 32'd0)
    `IF_NEXT(a_crc1, run_next && ctl && instr[3], (crc & (crc + 32'd1)) == 32'd0 && ($past(poly) & ~crc) == 32'd0 && (((crc ^ (crc >> 1)) & $past(poly)) != 32'd0 || ($past(poly) == 32'd0 && crc == 32'd0)))
    `IF_NEXT(a_crc_ctl, run_next && ctl && instr[3:2] == 2'd0, crc == $past(crc))

    // ------------------------------------------------------------------ two passes
    `IF_THEN(a_place, go && (first || drop), npc == pc)
    `IF_THEN(a_moves, rest && instr[9:8] == 2'd0, npc == pc + 1'b1)
    `IF_THEN(a_jump, rest && instr[9:8] == 2'd2, npc == instr[AW-1:0])
    wire         edge_ = in_edge[instr[27:24]] && !(code == 2'd2 && cfg[10] && !phase);       // "taken if the wait saw no edge"
    `IF_THEN(a_jtick, rest && instr[9:8] == 2'd3, npc == ((instr[30:28] == 3'd7 && !edge_) ? instr[AW-1:0] : pc + 1'b1))
    `IF_NEXT(a_loop, run_next && go && instr[9:8] == 2'd1, x == $past(x) - 16'($past(rest)) && pc == ($past(!rest) ? $past(pc) : $past(x) != 16'd1 ? $past(instr[AW-1:0]) : $past(pc) + 1'b1))
    // the count of the ones, and what follows the sixth
    `IF_NEXT(a_ones, run_next && run && !halted, ones == (($past(go && usb && (sends || takes))) ? (($past(counted && !phase) && $past(ones) != 3'd5) ? $past(ones) + 3'd1 : 3'd0) : $past(ones)))
    `ALWAYS(a_five, ones <= 3'd5)
    `IF_NEXT(a_phase, run_next && go && usb && (sends || takes), phase == $past(!phase && sixth))
    `IF_NEXT(a_whole, run_next && go && manch && sends, phase == $past(!phase))
    `IF_NEXT(a_quiet, run_next && go && !(usb && (sends || takes)) && !(manch && sends) && !(code == 2'd2 && cfg[10]), phase == $past(phase))

    // and nothing between two events touches it: only a restart of the timer does.  The window of a Manchester receiver: timer_props.sv, a_window
    `IF_NEXT(a_phase_stays, run_next && run && !halted && !go && !(ctl && instr[1:0] != 2'd0) && !(code == 2'd2 && cfg[10]), phase == $past(phase))

    `REACH(c_stuff, go && usb && phase && sends && takes)
    `REACH(c_six, $past(first && usb && op_a == 3'd7) && phase && go)
    `REACH(c_drop, go && drop && instr[9:8] == 2'd1)
    `REACH(c_both, go && op_a == 3'd6 && op_b == 2'd2 && pin_a == pin_b && pin_a == 4'd9)           // A releases, B gives the level
    `REACH(c_man, $past(go && manch && first) && go && manch && !first && cfg[7:6] == 2'd1)
    `REACH(c_crc1, $past(ctl && instr[3] && poly == 32'h0000_4CD1) && crc == 32'h0000_7FFF)
    `REACH(c_txcrc, empties && cfg[9] && crc[0])
endmodule

bind proto_thread event_props #(.AW(AW)) u_event_props (.cfg(16'(cfg)), .*);

`default_nettype wire
