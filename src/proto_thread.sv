// One thread of the pin-protocol processor: executes one instruction of docs/ISA.md per clock.
// model/emu_model.py is the reference; tb/test_core.py compares every register with it in every clock.
//
// `instr` is the instruction at `pc`.  `npc` is the address that has to be read now for the next clock.
`default_nettype none

module proto_thread #(
    parameter int AW = 6                    // log2 of the instructions per thread, up to 8
) (
    input  wire           clk,
    input  wire           run,              // 0: held in reset
    input  wire           run_next,         // value of `run` after this clock edge
    input  wire  [31:0]   instr,
    output logic [AW-1:0] npc,
    // pins, 15:8 = uio, 7:0 = ui or uo
    input  wire  [15:0]   in_lvl,           // synchronised level
    input  wire  [15:0]   in_edge,          // it differs from the clock before
    input  wire  [15:0]   out_q,            // output flip-flops
    input  wire  [7:0]    oe_q,
    output logic [15:0]   out_we,
    output logic [15:0]   out_d,
    output logic [7:0]    oe_we,
    output logic [7:0]    oe_d,
    // FIFO from the host (tx) and to the host (rx)
    input  wire           tx_empty,
    input  wire  [7:0]    tx_data,
    output logic          tx_pop,
    input  wire           rx_full,
    output logic [7:0]    rx_data,
    output logic          rx_push,
    // flags shared by the threads
    input  wire  [3:0]    flags,
    output logic [3:0]    flag_set,
    output logic [3:0]    flag_clr,
    // signal units: registers of sget and sput, the second time base, and what `in` delivers
    output logic [4:0]    sig_r,
    output logic          sig_we,
    output logic          sig_re,           // `sget` is done: a word of the bridge is taken
    output logic [15:0]   sig_d,
    input  wire  [15:0]   sig_q,
    input  wire           pll_tick,
    output logic          pll_load,         // restart the time base, with half a period if pll_half
    output logic          pll_half,
    output logic          bit_we,
    output logic          bit_d,
    // status for the host
    output logic [AW-1:0] pc,
    output logic          halted,
    output logic          illegal,
    output logic          rxovf,
    output logic          overrun
);
    // ------------------------------------------------------------------ names of the encoding
    localparam logic [3:0] R_X = 4'd0, R_Y = 4'd1, R_Z = 4'd2, R_OSR = 4'd3, R_ISR = 4'd4, R_PER = 4'd5, R_FRAC = 4'd6, R_CFG = 4'd7,
                           R_CRCL = 4'd8, R_CRCH = 4'd9, R_POLYL = 4'd10, R_POLYH = 4'd11, R_PC = 4'd12,
                           R_UO = 4'd14, R_UIO = 4'd15;
    localparam logic [2:0] W_NONE = 3'd0, W_TICK = 3'd1, W_RISE = 3'd2, W_FALL = 3'd3, W_EDGE = 3'd4, W_HIGH = 3'd5, W_LOW = 3'd6,
                           W_EDGE_OR_TICK = 3'd7;
    localparam logic [2:0] A_NOP = 3'd0, /* A_LO = 1 */ A_HI = 3'd2, A_TGL = 3'd3, A_OUT = 3'd4, A_OUTOD = 3'd5, A_Z = 3'd6, A_OUTDIFF = 3'd7;
    localparam logic [1:0] /* B_NOP = 0 */ B_LO = 2'd1, B_HI = 2'd2, B_Z = 2'd3;
    localparam logic [3:0] BR_DJNZ = 4'd9, BR_RESERVED = 4'd15;

    // ------------------------------------------------------------------ state
    logic [15:0] x, y, z, osr, isr, per;
    logic [7:0]  frac;
    logic [13:0] cfg;                       // the reserved bits do not exist
    logic [31:0] crc, poly;
    logic [15:0] tcnt;                      // timer: clocks to go
    logic [7:0]  tacc;                      // accumulated fraction
    logic        tick;                      // an expiry that nobody has waited for yet
    logic        phase;                     // line code: the second symbol of a bit comes next; USB receiver: a stuffed bit; Manchester receiver: the window for edges is open
    logic [2:0]  ones;                      // USB: consecutive ones so far, up to 5
    logic        rx_last;                   // NRZI: level of the receive pin at the last `in`
    logic        stufferr;                  // USB: a seventh one was received

    wire       cfg_txmsb  = cfg[4];
    wire       cfg_rxmsb  = cfg[5];
    wire       cfg_crc_tx = (cfg[7:6] == 2'd1);
    wire       cfg_crc_rx = (cfg[7:6] == 2'd2);
    wire       cfg_txcrc  = cfg[8];
    wire       cfg_crcinv = cfg[9];
    wire       cfg_resync = cfg[10];
    wire       cfg_pll    = cfg[13];
    wire       lc_nrzi    = cfg[11];                    // line codes 1 (NRZI) and 3 (NRZI with bit stuffing: USB)
    wire       lc_usb     = (cfg[12:11] == 2'd3);
    wire       man_tx     = (cfg[12:11] == 2'd2) && !cfg_resync;
    wire       man_rx     = (cfg[12:11] == 2'd2) && cfg_resync;

    // ------------------------------------------------------------------ decoder
    wire active  = run && !halted;
    wire is_ev   = !instr[31];
    wire is_alu  = (instr[31:28] == 4'b1000);
    wire is_br   = (instr[31:28] == 4'b1001) && (instr[27:24] != BR_RESERVED);
    wire is_fifo = (instr[31:28] == 4'b1010);
    wire is_ctl  = (instr[31:28] == 4'b1011);
    wire is_sig  = (instr[31:28] == 4'b1100);
    wire is_ill  = !(is_ev || is_alu || is_br || is_fifo || is_ctl || is_sig);

    wire [2:0] ev_aop  = instr[23:21];
    wire [3:0] ev_apin = instr[20:17];
    wire [1:0] ev_bop  = instr[16:15];
    wire [3:0] ev_bpin = instr[14:11];
    wire       ev_in   = instr[10];
    wire       ev_djnz = is_ev && (instr[9:8] == 2'd1);
    wire       ev_jmp  = (instr[9:8] == 2'd2);
    wire       ev_jtk  = (instr[9:8] == 2'd3);
    wire [3:0] br_cond = instr[27:24];
    wire       br_djnz = is_br && (br_cond == BR_DJNZ);
    wire       ff_push = instr[27];
    wire       ff_nb   = instr[26];
    wire       ff_high = instr[25];
    wire [3:0] rsel    = instr[23:20];      // register of ALU results, branches and FIFO instructions

    // ------------------------------------------------------------------ wait condition
    // A Manchester receiver ignores edges until the timer has expired once since the last edge; that expiry is not a tick.
    wire       shut    = man_rx && !phase;
    wire       expire  = (per != '0) && (tcnt == '0);
    wire       due     = cfg_pll ? pll_tick : expire;
    wire       ticks   = due && !shut;
    wire       avail   = tick || ticks;
    wire [2:0] wkind   = is_ev ? instr[30:28] : is_ctl ? instr[23:21] : W_NONE;
    wire       w_lvl   = in_lvl[instr[27:24]];
    wire       w_edge  = in_edge[instr[27:24]] && !shut;
    wire       w_tick  = (wkind == W_TICK) || (wkind == W_EDGE_OR_TICK);
    logic      met;
    always_comb
        case (wkind)
            W_TICK:         met = avail;
            W_RISE:         met = w_edge && w_lvl;
            W_FALL:         met = w_edge && !w_lvl;
            W_EDGE:         met = w_edge;
            W_HIGH:         met = w_lvl;
            W_LOW:          met = !w_lvl;
            W_EDGE_OR_TICK: met = w_edge || avail;
            default:        met = 1'b1;
        endcase
    wire ff_ready = ff_push ? !rx_full : !tx_empty;
    wire done     = active && (is_fifo ? (ff_ready || ff_nb) : met);
    wire hold;                              // line code: only the pins and the line code act now, and the instruction runs once more
    wire fin      = done && !hold;
    wire ev_go    = done && is_ev;
    wire ctl_go   = done && is_ctl;
    wire ff_go    = active && is_fifo && ff_ready;

    // ------------------------------------------------------------------ register file: two read ports
    // One packed view of all registers, highest number first.  (Not a function: in a continuous assignment a function is only
    // evaluated again when its arguments change, not when a register does.)
    wire [15:0][15:0] rf = {{oe_q, out_q[15:8]}, {8'd0, out_q[7:0]}, in_lvl, 16'(pc), poly[31:16], poly[15:0], crc[31:16], crc[15:0],
                            {2'd0, cfg}, {8'd0, frac}, per, isr, osr, z, y, x};
    wire [15:0] ra = rf[is_ev ? R_X : is_alu ? instr[19:16] : rsel];
    wire [15:0] rb = instr[24] ? instr[15:0] : rf[instr[3:0]];

    // ------------------------------------------------------------------ one adder for add, sub, the comparisons and both djnz
    wire [15:0] opb  = is_alu ? rb : is_br && !br_djnz ? {4'd0, instr[19:8]} : 16'd1;
    wire        sub  = !(is_alu && instr[27:25] == 3'd1);
    wire [16:0] sum  = {1'b0, ra} + {1'b0, opb ^ {16{sub}}} + 17'(sub);
    wire        lt   = !sum[16];            // ra < opb after a subtraction
    wire        same = (ra == opb);         // so a djnz is taken unless the register is 1, without waiting for the adder

    // one shifter for both directions: a left shift is a right shift of the mirrored word
    function automatic logic [15:0] mirror(input logic [15:0] v);
        for (int i = 0; i < 16; i++) mirror[i] = v[15-i];
    endfunction
    wire [15:0] shr = (instr[25] ? ra : mirror(ra)) >> rb[3:0];

    logic [15:0] alu;
    always_comb
        case (instr[27:25])
            3'd0:       alu = rb;
            3'd1, 3'd2: alu = sum[15:0];
            3'd3:       alu = ra & rb;
            3'd4:       alu = ra | rb;
            3'd5:       alu = ra ^ rb;
            3'd6:       alu = mirror(shr);
            default:    alu = shr;
        endcase

    wire        wr_en = fin && (is_alu || (is_sig && !instr[27]) || br_djnz || ev_djnz || (is_fifo && !ff_push && ff_ready));
    wire [3:0]  wr_r  = is_ev ? R_X : rsel;
    wire [15:0] wr_d  = is_alu ? alu : is_sig ? sig_q : is_fifo ? (ff_high ? {tx_data, 8'd0} : {8'd0, tx_data}) : sum[15:0];

    // ------------------------------------------------------------------ serial data path
    wire is_out   = (ev_aop == A_OUT) || (ev_aop == A_OUTOD) || (ev_aop == A_OUTDIFF);
    wire shift_tx = ev_go && is_out && !hold;
    wire shift_rx = ev_go && ev_in && !hold;
    wire tx_bit   = cfg_txcrc ? crc[0] ^ cfg_crcinv : cfg_txmsb ? osr[15] : osr[0];
    wire rx_lvl   = in_lvl[cfg[3:0]];
    wire rx_dec   = lc_nrzi ? rx_lvl == rx_last : rx_lvl;

    // Line codes.  A bit that needs two symbols on the line takes two passes of its instruction: a Manchester bit is its complement and
    // then itself, the sixth one in a row is a 1 and then a stuffed 0.  `out` decides if an instruction has both `out` and `in`.
    // A receiver gets the sixth one at once, and the first pass of its next `in` drops the stuffed bit: what looks like a sixth one can
    // be the end of the packet, which the program has to see before another bit has passed.
    wire usb_go   = ev_go && lc_usb && (is_out || ev_in);
    wire usb_bit  = is_out ? tx_bit : rx_dec;
    wire sixth    = lc_usb && (is_out || ev_in) && usb_bit && (ones == 3'd5);
    wire man_go   = ev_go && man_tx && is_out;
    assign hold   = is_ev && (phase ? lc_usb && ev_in && !is_out : is_out && (man_tx || sixth));
    wire tx_line  = lc_nrzi ? out_q[ev_apin] ^ (!tx_bit || (lc_usb && phase)) : tx_bit ^ (man_tx && !phase);
    wire crc_step = (shift_tx && (cfg_txcrc || cfg_crc_tx)) || (shift_rx && cfg_crc_rx && !cfg_txcrc);
    wire crc_fb   = !cfg_txcrc && (crc[0] ^ (cfg_crc_tx ? tx_bit : rx_dec));

    logic [31:0] crc_ones;                  // ones over the width of the polynomial
    logic        any_above;
    always_comb begin
        any_above = 1'b0;
        for (int i = 31; i >= 0; i--) begin
            any_above   = any_above | poly[i];
            crc_ones[i] = any_above;
        end
    end

    // ------------------------------------------------------------------ pins
    // Slot B is entered first, so that slot A wins, separately for the level and for the enable.
    logic [15:0] dr_lo, dr_hi, rel;         // pins that slot A drives low, drives high, releases
    logic        a_val, a_rel;
    always_comb begin
        a_val = (ev_aop == A_HI) || (ev_aop == A_TGL && !out_q[ev_apin]) || (is_out && tx_line);
        a_rel = (ev_aop == A_Z) || (ev_aop == A_OUTOD && tx_line);
        out_we = '0;
        out_d  = '0;
        oe_we  = '0;
        oe_d   = '0;
        dr_lo  = '0;
        dr_hi  = '0;
        rel    = '0;
        if (ev_go) begin
            case (ev_bop)
                B_LO:    begin out_we[ev_bpin] = 1'b1; if (ev_bpin[3]) begin oe_we[ev_bpin[2:0]] = 1'b1; oe_d[ev_bpin[2:0]] = 1'b1; end end
                B_HI:    begin out_we[ev_bpin] = 1'b1; out_d[ev_bpin] = 1'b1;
                               if (ev_bpin[3]) begin oe_we[ev_bpin[2:0]] = 1'b1; oe_d[ev_bpin[2:0]] = 1'b1; end end
                B_Z:     if (ev_bpin[3]) oe_we[ev_bpin[2:0]] = 1'b1;
                         else begin out_we[ev_bpin] = 1'b1; out_d[ev_bpin] = 1'b1; end      // uo has no enable: released is high
                default: ;                  // B_NOP
            endcase
            if (ev_aop != A_NOP) begin
                rel[ev_apin]   = a_rel;
                dr_hi[ev_apin] = !a_rel && a_val;
                dr_lo[ev_apin] = !a_rel && !a_val;
                if (ev_aop == A_OUTDIFF) begin
                    dr_hi[ev_apin ^ 4'd1] = !tx_line;
                    dr_lo[ev_apin ^ 4'd1] = tx_line;
                end
            end
            out_we = out_we | dr_lo | dr_hi | {8'd0, rel[7:0]};
            out_d  = (out_d & ~dr_lo) | dr_hi | {8'd0, rel[7:0]};
            oe_we  = oe_we | dr_lo[15:8] | dr_hi[15:8] | rel[15:8];
            oe_d   = (oe_d & ~rel[15:8]) | dr_lo[15:8] | dr_hi[15:8];
        end else if (wr_en && wr_r == R_UO) begin
            out_we[7:0] = wr_d[15:8];
            out_d[7:0]  = wr_d[7:0];
        end else if (wr_en && wr_r == R_UIO) begin
            out_we[15:8] = wr_d[15:8];
            out_d[15:8]  = wr_d[7:0];
            oe_we        = wr_d[15:8];
            oe_d         = wr_d[15:8];
        end
    end

    // ------------------------------------------------------------------ FIFOs and flags
    assign tx_pop   = ff_go && !ff_push;
    assign rx_push  = ff_go && ff_push;
    assign rx_data  = ff_high ? ra[15:8] : ra[7:0];
    assign flag_set = ctl_go ? instr[11:8]  : 4'd0;
    assign flag_clr = ctl_go ? instr[15:12] : 4'd0;

    // ------------------------------------------------------------------ signal units
    assign sig_r  = {instr[25], instr[19:16]};
    assign sig_we = done && is_sig && instr[27];
    assign sig_re = done && is_sig && !instr[27];
    assign sig_d  = rb;
    assign bit_we = shift_rx;
    assign bit_d  = rx_dec;

    // ------------------------------------------------------------------ next address
    logic br_take;
    always_comb
        case (br_cond)
            4'd0:    br_take = (crc == '0);
            4'd1:    br_take = same;
            4'd2:    br_take = !same;
            4'd3:    br_take = lt;
            4'd4:    br_take = !lt;
            4'd5:    br_take = ra[instr[11:8]];
            4'd6:    br_take = !ra[instr[11:8]];
            4'd7:    br_take = in_lvl[rsel];
            4'd8:    br_take = !in_lvl[rsel];
            4'd9:    br_take = !same;
            4'd10:   br_take = tx_empty;
            4'd11:   br_take = rx_full;
            4'd12:   br_take = flags[rsel[1:0]];
            4'd13:   br_take = !flags[rsel[1:0]];
            default: br_take = rsel[1] ? stufferr : rsel[0] ? rxovf : overrun;
        endcase
    wire ev_take = (ev_djnz && !same) || ev_jmp || (ev_jtk && wkind == W_EDGE_OR_TICK && !w_edge);
    wire take    = is_ev ? ev_take : is_br && br_take;
    wire jump_r  = wr_en && (wr_r == R_PC) && !is_br;        // djnz does not write pc
    wire stop    = is_ill || (is_ctl && instr[5]);
    always_comb
        if (!fin || stop) npc = pc;
        else if (jump_r)   npc = wr_d[AW-1:0];
        else if (take)     npc = instr[AW-1:0];
        else               npc = pc + 1'b1;

    // ------------------------------------------------------------------ timer
    wire        consume = done && w_tick;
    wire        restart = ctl_go && (instr[1:0] != 2'b00);
    wire        resync  = cfg_resync && in_edge[cfg[3:0]] && !shut;
    wire        tclr    = ctl_go && instr[6];
    assign      pll_load = restart || resync;
    assign      pll_half = restart ? instr[1] : !man_rx;
    wire [15:0] t_first = pll_half ? {1'b0, per[15:1]} : per;
    wire [8:0]  t_acc   = {1'b0, tacc} + {1'b0, frac};
    wire        t_lost  = tick && ticks && !consume && !tclr && !restart && !resync;

    always_ff @(posedge clk)
        if (!run_next) begin
            tcnt <= '0;
            tacc <= '0;
            tick <= 1'b0;
        end else if (active) begin
            if (pll_load) begin
                tcnt <= (t_first == '0) ? '0 : t_first - 16'd1;
                tacc <= '0;
                tick <= 1'b0;
            end else begin
                tick <= !tclr && (consume ? tick && ticks : avail);
                if (expire) begin
                    tcnt <= per - 16'(!t_acc[8]);
                    tacc <= t_acc[7:0];
                end else if (per != '0)
                    tcnt <= tcnt - 16'd1;
            end
        end

    // ------------------------------------------------------------------ registers
    always_ff @(posedge clk)
        if (!run_next) begin
            {x, y, z, osr, isr, per} <= '0;
            frac    <= '0;
            cfg     <= '0;
            crc     <= '0;
            poly    <= '0;
            pc      <= '0;
            halted  <= 1'b0;
            illegal <= 1'b0;
            rxovf   <= 1'b0;
            overrun <= 1'b0;
            phase    <= 1'b0;
            ones     <= '0;
            rx_last  <= 1'b0;
            stufferr <= 1'b0;
        end else if (active) begin
            pc      <= npc;
            halted  <= stop && done;
            illegal <= is_ill;
            overrun <= (overrun && !(ctl_go && instr[4])) || t_lost;
            rxovf   <= (rxovf && !(ctl_go && instr[4])) || (is_fifo && ff_push && ff_nb && rx_full);
            if (restart || (man_rx && resync) || (phase && (man_go || usb_go))) phase <= 1'b0;
            else if (man_go || (usb_go && sixth) || (man_rx && due)) phase <= 1'b1;
            if (usb_go) ones <= (!usb_bit || sixth || phase) ? '0 : ones + 1'b1;
            if (ev_go && ev_in) rx_last <= rx_lvl;
            stufferr <= (stufferr && !(ctl_go && instr[4])) || (usb_go && !is_out && phase && rx_dec);
            if (shift_tx && !cfg_txcrc) osr <= cfg_txmsb ? {osr[14:0], 1'b0} : {1'b0, osr[15:1]};
            if (shift_rx)               isr <= cfg_rxmsb ? {isr[14:0], rx_dec} : {rx_dec, isr[15:1]};
            if (crc_step)               crc <= {1'b0, crc[31:1]} ^ (poly & {32{crc_fb}});
            if (ctl_go && instr[3])      crc <= crc_ones;
            else if (ctl_go && instr[2]) crc <= '0;
            if (wr_en)
                case (wr_r)
                    R_X:     x           <= wr_d;
                    R_Y:     y           <= wr_d;
                    R_Z:     z           <= wr_d;
                    R_OSR:   osr         <= wr_d;
                    R_ISR:   isr         <= wr_d;
                    R_PER:   per         <= wr_d;
                    R_FRAC:  frac        <= wr_d[7:0];
                    R_CFG:   cfg         <= wr_d[13:0];
                    R_CRCL:  crc[15:0]   <= wr_d;
                    R_CRCH:  crc[31:16]  <= wr_d;
                    R_POLYL: poly[15:0]  <= wr_d;
                    R_POLYH: poly[31:16] <= wr_d;
                    default: ;              // pc: above; pins: read only; uo, uio: not in here
                endcase
        end

`ifndef SYNTHESIS
    // everything that tb/test_core.py compares with the model, as one word because reading many signals is slow
    wire [15:0]  dbg_pc = 16'(pc);
    wire [235:0] dbg = {x, y, z, osr, isr, per, frac, 2'd0, cfg, crc, poly, dbg_pc, tcnt, tacc, tick, overrun, rxovf, illegal, halted,
                         phase, ones, rx_last, stufferr, 1'b0};
    wire         unused_dbg = &{1'b0, dbg};
`endif
endmodule

`default_nettype wire
