// The timer of proto_thread: a Bresenham accumulator with the denominator 256.  A period is per + frac/256 clocks; tcnt counts whole clocks,
// tacc keeps the fraction that is not paid out yet.  Any program: `instr` and all other inputs are free in every clock.
//
// The invariant is a balance in units of 1/256 clock:      256 (elapsed + tcnt) + tacc  =  ideal
// `ideal` is where the next expiry belongs in exact arithmetic, the sum of all periods since the last restart.  So at an expiry (tcnt = 0) the timer
// is late by nothing and early by tacc/256 < 1 clock, after any number of periods: there is no drift.  The balance holds modulo 2^40, which is no restriction:
// it is proven for every state, so the sums may wrap as often as they like.
`default_nettype none
`include "sva.svh"

module timer_props #(
    parameter int AW = 6
) (
    input wire         clk, run, run_next, halted, active, done, tick, overrun,
    input wire  [31:0] instr,
    input wire  [15:0] per, tcnt, in_edge, in_lvl,
    input wire  [7:0]  frac, tacc,
    input wire  [15:0] cfg,
    input wire         ticks, expire, phase, pll_tick, pll_load, pll_half,
    input wire [AW-1:0] pc, npc,
    input wire         illegal,
    input wire [2:0]   ones
);
    logic started = 1'b0, run_was = 1'b0;
    always_ff @(posedge clk) begin
        started <= 1'b1;
        run_was <= run_next;
    end
    wire ok = started;
    // Nothing runs in the first clock of all, when no register has a value yet: proven in proto_core, assumed for a thread alone.  That is all.  A thread that runs in the very clock
    // behind the one in which it was cleared is no mistake: the race of J7 starts a thread again in this way, c_again.  a_reset says that it finds nothing of what was before.
`ifdef IN_CORE
    a_first: assert property (@(posedge clk) (started || (!run && !run_next)));
`else
    always_comb if (!started) assume (!run && !run_next);
`endif

    // ------------------------------------------------------------------ from docs/ISA.md, not from the RTL
    wire       ctl     = active && done && instr[31:28] == 4'b1011;
    wire       start   = ctl && (instr[0] || instr[1]);             // tstart, thalf
    wire       m_rx    = cfg[12:11] == 2'd2 && cfg[10];             // Manchester receiver: blind for edges until an expiry
    wire       blind   = m_rx && !phase;
    wire       resync  = cfg[10] && in_edge[cfg[3:0]] && !blind;
    wire       due     = cfg[13] ? pll_tick : expire;               // with DPLL the ticks come from the second time base, dpll_props.sv
    wire       load    = active && (start || resync);
    wire       whole   = start ? !instr[1] : m_rx;                  // else half a period
    wire [15:0] first  = whole ? per : per >> 1;
    wire       clrtick = ctl && instr[6];
    wire       clrerr  = ctl && instr[4];
    wire [2:0] kind    = !instr[31] ? instr[30:28] : instr[31:28] == 4'b1011 ? instr[23:21] : 3'd0;
    wire       waits   = !instr[31] || instr[31:28] == 4'b1011;     // the others have no wait; FIFO instructions: handshake_props.sv
    // every wait of docs/ISA.md
    wire       w_edge = in_edge[instr[27:24]] && !blind, w_level = in_lvl[instr[27:24]], w_tick = tick || ticks;
    logic      met;
    always_comb
        case (kind)
            3'd1:    met = w_tick;
            3'd2:    met = w_edge && w_level;
            3'd3:    met = w_edge && !w_level;
            3'd4:    met = w_edge;
            3'd5:    met = w_level;
            3'd6:    met = !w_level;
            3'd7:    met = w_edge || w_tick;
            default: met = 1'b1;
        endcase
    wire       takes   = active && done && (kind == 3'd1 || kind == 3'd7) && (tick || ticks);

    // ------------------------------------------------------------------ no drift
    logic [31:0] elapsed;                   // clocks since the restart, without those in which the timer is stopped by per = 0
    logic [39:0] ideal;
    always_ff @(posedge clk)
        if (!run_next) begin
            elapsed <= '0;
            ideal   <= '0;
        end else if (load) begin
            elapsed <= '0;
            ideal   <= (first == '0) ? 40'd0 : {16'd0, first - 16'd1, 8'd0};
        end else if (active && per != '0) begin
            elapsed <= elapsed + 32'd1;
            if (expire) ideal <= ideal + {16'd0, per, frac};
        end
    `ALWAYS(a_balance, {elapsed + {16'd0, tcnt}, 8'd0} + {32'd0, tacc} == ideal)
    `IF_THEN(a_floor, run && expire, elapsed == ideal[39:8])
    `ALWAYS(a_expire, expire == (per != '0 && tcnt == '0))

    // ------------------------------------------------------------------ two expiries are per or per + 1 clocks apart, and per exactly without a fraction
    logic        had, extra;
    logic [16:0] gap;
    logic [15:0] per_was;
    logic [7:0]  frac_was;
    always_ff @(posedge clk)
        if (!run_next || load) had <= 1'b0;
        else if (active && expire) begin
            had      <= 1'b1;
            gap      <= 17'd1;
            per_was  <= per;
            frac_was <= frac;
            extra    <= ({1'b0, tacc} + {1'b0, frac}) >= 9'd256;
        end else if (active && per != '0) gap <= gap + 17'd1;
    `IF_THEN(a_gap, had, {1'b0, gap} + {2'b00, tcnt} == {2'b00, per_was} + 18'(extra) && gap != '0)
    `IF_THEN(a_whole, had && frac_was == '0, !extra)
    `IF_THEN(a_exact, run && had && expire && frac_was == '0, gap == {1'b0, per_was})
    `IF_THEN(a_dist, run && had && expire, gap == {1'b0, per_was} || gap == {1'b0, per_was} + 17'd1)

    // ------------------------------------------------------------------ no tick is lost in silence, none is invented
    wire [1:0] left = 2'(tick) + 2'(ticks) - 2'(takes);
    `ALWAYS(a_ticks, ticks == (due && !blind))
    `IF_THEN(a_pll, active, pll_load == load && (!load || pll_half == !whole))               // the second time base restarts with the timer, and with the same part of a period
    `ALWAYS(a_active, active == (run && !halted))
    `IF_THEN(a_wait, active && waits, done == met)
    `IF_THEN(a_stay, active && waits && !met, npc == pc)                                     // a thread that waits does not go on
    `IF_NEXT(a_pc, run_next && active, pc == $past(npc))
    // And one whose wait is over does go on.  With the codes MANCH and USB it may have to run twice: to send both halves of a bit, to send a 0 behind the sixth 1, or to drop one.
    wire       sends  = instr[23:21] == 3'd4 || instr[23:21] == 3'd5 || instr[23:21] == 3'd7, takes_bit = instr[10];
    wire       man_tx = cfg[12:11] == 2'd2 && !cfg[10], usb = cfg[12:11] == 2'd3;
    wire       again  = (man_tx && sends && !phase) || (usb && phase && takes_bit && !sends);
    wire       maybe  = usb && !phase && sends && ones == 3'd5;                              // if it sends the sixth 1
    wire       event_did = active && !instr[31] && met;
    wire       event_on  = event_did && !again && !maybe;
    `IF_THEN(a_again, event_did && again, npc == pc)
    `IF_NEXT(a_passes, run_next && event_did && man_tx && sends, phase == !$past(phase))     // twice, and not more
    `IF_NEXT(a_dropped, run_next && event_did && usb && phase && (sends || takes_bit), !phase)
    `IF_THEN(a_go, (event_on && instr[9:8] == 2'd0) || (ctl && !instr[5]), npc == pc + 1'b1)
    `IF_THEN(a_jump, event_on && instr[9:8] == 2'd2, npc == instr[AW-1:0])
    `IF_THEN(a_jtick, event_on && instr[9:8] == 2'd3, npc == ((kind == 3'd7 && !w_edge) ? instr[AW-1:0] : pc + 1'b1))
    `IF_THEN(a_branch, event_on, npc == pc + 1'b1 || npc == instr[AW-1:0])
    `IF_THEN(a_done, active && !waits && instr[31:28] != 4'b1010, done)                      // and the others do not wait
    // a thread halts for these two reasons, not before its wait is over, and stays halted
    wire       reserved = instr[31:28] >= 4'b1101 || instr[31:24] == 8'b1001_1111;
    `IF_NEXT(a_halt, run_next && active, halted == $past((ctl && instr[5]) || reserved) && illegal == $past(reserved))
    `IF_THEN(a_halt_pc, (ctl && instr[5]) || (active && reserved), npc == pc)
    `IF_NEXT(a_window, run_next && active && m_rx, phase == $past(!load && (phase || due)))     // open from the first expiry after an edge to the next edge
    `IF_NEXT(a_shut, run_next && active && start, !phase)
    `IF_NEXT(a_drop, run_next && active && (load || clrtick), !tick)
    `IF_NEXT(a_keep, run_next && active && !load && !clrtick, tick == ($past(left) != 2'd0))
    `IF_NEXT(a_overrun, run_next && active, overrun == ($past(overrun && !clrerr) || $past(left == 2'd2 && !load && !clrtick)))
    // halted, or in the clock before the first instruction
    `IF_NEXT(a_frozen, run_next && !active, $stable(tcnt) && $stable(tacc) && $stable(tick) && $stable(phase) && $stable(overrun) && $stable(pc) && $stable(halted) && $stable(illegal))
    `IF_THEN(a_reset, !run_was, tcnt == '0 && tacc == '0 && !tick && !overrun && per == '0 && !had && !phase && !halted && !illegal)

    `REACH(c_again, active && !run_was && $past(run && tcnt != '0))
    `REACH(c_twice, $past(event_did && again && instr[9:8] == 2'd2) && event_on && instr[9:8] == 2'd2 && man_tx)
    `REACH(c_carry, run && had && expire && gap == {1'b0, per_was} + 17'd1 && per_was == 16'd2)
    `REACH(c_lost, run && overrun)
    `REACH(c_resync, active && resync && !start && per > 16'd3)
    `REACH(c_man, active && resync && m_rx && !start && per > 16'd1)
    `REACH(c_start, had && ctl && instr[0] && kind == 3'd0 && tcnt != '0)
    `REACH(c_half, ctl && instr[1] && kind == 3'd3 && per == 16'd1)
    `REACH(c_tclr, clrtick && tick && !start)
    `REACH(c_clrerr, clrerr && overrun)
    `REACH(c_frozen, $past(run && !active && tcnt != '0) && run)
    `REACH(c_open, active && m_rx && phase && $past(run_next && active && m_rx && !phase && expire))
    `REACH(c_open_pll, active && m_rx && phase && $past(run_next && active && m_rx && !phase && cfg[13] && pll_tick))
    `REACH(c_pll, active && cfg[13] && ticks && !expire && takes)
    `REACH(c_pll_only, active && cfg[13] && expire && !ticks && !blind)
    `REACH(c_halt, $past(run && !halted && !done && instr[31:28] == 4'b1011 && instr[5]) && ctl && instr[5])
    `REACH(c_change, run && had && expire && per != per_was && per != '0)
endmodule

bind proto_thread timer_props #(.AW(AW)) u_timer_props (.cfg(16'(cfg)), .*);

`default_nettype wire
