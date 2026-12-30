// What is on ui[3:0]?  Counts edges, without knowing anything of the protocol, and says which pin is a clock, data or a frame signal, whether two pins are
// a differential or a redundant pair, how long the shortest symbol is, and which line code it looks like.  docs/ISA.md, section 6; Learner in
// model/emu_model.py is the reference.
//
//   FIND  until one pin has had 16 edges: the busiest one, `prim`.  If there is a clock, this is it, because data change at most once per clock period.
//         If another pin turns out to be busier in MEAS, it goes on from TMIN with that one.
//   TMIN  the shortest of 16 runs of that pin
//   AVG   the sum of up to 16 runs of about that length: the symbol is d/n clocks long, which is what proto_dpll takes
//   MEAS  128 edges: the matrix of all pins, and the runs of `prim` in units of the symbol.  All clocks by all units give the symbol again, better
//   EVAL  one pair of pins, then one pin, per clock, with one set of comparators
// A run that is clearly shorter than the shortest one so far sends it back to AVG.  This ends, because the shortest run gets a quarter shorter each time.
`default_nettype none

module proto_learner (
    input  wire         clk,
    input  wire         rst_n,
    input  wire  [3:0]  lvl,                // synchronised pins
    input  wire  [3:0]  edg,                // which of them have just changed
    input  wire         arm,                // begin, with the pins in arm_mask; none means all
    input  wire         stop,               // no more edges: say what is known so far
    input  wire  [3:0]  arm_mask,
    output logic [15:0] result,             // 1:0 mode, 3:2 line code as in cfg, 5:4 busiest pin, 7:6 its partner, 8 credible, 14 busy, 15 done
    output logic [7:0]  roles,              // two bits per pin: quiet, clock, data, frame
    output logic [15:0] pairs,              // 5:0 differential, 13:8 the same signal, for the pairs 01 02 03 12 13 23
    output logic [7:0]  unit_n,             // the symbol lasts unit_d / unit_n clocks
    output logic [15:0] unit_d
);
    localparam logic [2:0] IDLE = 3'd0, FIND = 3'd1, TMIN = 3'd2, AVG = 3'd3, MEAS = 3'd4, EVAL = 3'd5;
    localparam logic [1:0] SINGLE = 2'd0, CLOCKED = 2'd1, DIFFERENTIAL = 2'd2, REDUNDANT = 2'd3;
    localparam logic [1:0] CLOCK = 2'd1, DATA = 2'd2, FRAME = 2'd3;          // quiet: 0
    localparam logic [1:0] LC_MANCH = 2'd2, LC_USB = 2'd3;                   // plain levels: 0
    localparam logic [11:0] PAIR_A = {2'd2, 2'd1, 2'd1, 2'd0, 2'd0, 2'd0};       // the pairs 01 02 03 12 13 23, two bits per pin, pair 0 last
    localparam logic [11:0] PAIR_B = {2'd3, 2'd3, 2'd2, 2'd3, 2'd2, 2'd1};

    logic [2:0]       state;
    logic             done;
    logic [3:0]       mask;
    logic [3:0]       f;                    // levels without glitches: a pin has to keep a new one for two clocks
    logic [3:0]       e1;                   // f has just changed there
    logic [15:0][7:0] m;                    // m[4 i + j]: edges of pin j while pin i is low; m[5 j]: all edges of pin j
    logic [5:0][7:0]  q;                    // for a pair: edges of its second pin after which both have the same level
    logic [1:0]       prim;
    logic             synced;               // there was an edge in this state, so that the next one ends a whole run
    logic [15:0]      rc, tm;               // length of the run so far; the shortest one
    logic [5:0]       cnt;
    logic [3:0]       u;                    // units in this run so far, up to 10
    logic [7:0]       w0, w1;               // runs at level 0 and 1 that are not one unit long
    logic [7:0]       hm, hg;               // runs that no Manchester signal has (3 to 9 units), and pauses (10 or more)
    logic             sync;                 // a burst began with six single units and a longer run: the SYNC of USB
    logic [2:0]       sc;                   // how many of these seven runs are still to come
    logic [7:0]       fn;                   // units, and clocks, of the runs without the pauses
    logic [15:0]      fd;
    logic             susp, syncbad;        // a burst began with something else: maybe, for certain
    logic [3:0]       k;                    // step of EVAL, else 0
    logic [1:0]       mode, partner, code;
    logic             ok;
    logic [5:0]       pdiff, psame;

    wire [3:0] now   = (f & edg) | (lvl & ~edg);         // f in the next clock: a partner that is one clock late has its new level already
    wire       pe    = e1[prim];
    wire       was   = !now[prim];          // level of the run that has ended
    wire       short = pe && synced && (rc < tm - {2'b00, tm[15:2]});
    wire       unit  = ({1'b0, rc} <= {1'b0, tm} + {2'b00, tm[15:1]} + 17'(tm < 16'd4));
    wire [16:0] total = {1'b0, unit_d} + {1'b0, rc};
    wire       fits  = unit && !total[16];
    wire       last  = (fits && unit_n == 8'd15) || (unit && total[16]) || (cnt == 6'd63);
    wire [3:0] most  = {m[15][7], m[10][7], m[5][7], m[0][7]};               // 128 edges
    wire       full  = |most;
    wire [3:0] busy  = (state == FIND) ? {m[15][4], m[10][4], m[5][4], m[0][4]} : most;       // 16 edges are enough to begin with

    // units of the run: the time base starts with half a unit at an edge, so its ticks round the length
    logic        tick;
    logic [15:0] acc;
    proto_dpll u_unit (.clk, .rst_n, .clr(arm || state != MEAS), .en(1'b1), .n({8'd0, unit_n}), .d(unit_d), .load(pe), .half(1'b1), .acc, .tick);
    wire [3:0] ticks = u + 4'(tick && u != 4'd10);
    wire [3:0] un   = (ticks == 4'd0) ? 4'd1 : ticks;    // it is not `short`, so it is one unit, even if that is a bit longer on average
    wire       one  = (un == 4'd1);
    wire       gap  = (un == 4'd10);         // the longest run of a UART has 9 units, of USB 7 and the EOP
    wire [16:0] clocks = {1'b0, fd} + {1'b0, rc};
    wire [8:0] units = {1'b0, fn} + {5'd0, un};
    wire       odd  = !gap && !one && (un != 4'd2);

    // ------------------------------------------------------------------ EVAL: what is looked at in step k
    wire [1:0] pa = PAIR_A[{k[2:0], 1'b0} +: 2], pb = PAIR_B[{k[2:0], 1'b0} +: 2];
    wire [1:0] pj = k[1:0] ^ 2'b10;         // steps 6 to 9: pins 0 to 3
    wire [7:0] ep = m[{prim, prim}];
    wire [7:0] ea = m[{pa, pa}], eb = m[{pb, pb}], ej = m[{pj, pj}];
    wire [7:0] qk = q[k[2:0]];
    wire [7:0] low = m[{prim, pj}], during = m[{pj, prim}];
    function automatic logic [7:0] rarer(input logic [7:0] part, input logic [7:0] whole);
        rarer = (part < whole - part) ? part : whole - part;
    endfunction
    wire       alike   = (|ea[7:5]) && (|eb[7:5]) && ({ea, 1'b0} >= {1'b0, eb}) && ({eb, 1'b0} >= {1'b0, ea});
    wire       is_diff = alike && ({qk, 2'b00} <= {2'b00, eb});
    wire       is_same = alike && ({eb - qk, 2'b00} <= {2'b00, eb});
    wire       regular = ({w0, 4'b0000} <= {4'b0000, ep}) || ({w1, 4'b0000} <= {4'b0000, ep});       // one level always lasts one unit: a clock
    wire       is_frame = ({rarer(during, ep), 4'b0000} <= {4'b0000, ep}) && ({ej, 2'b00} <= {2'b00, ep});
    wire       clocked  = regular && (|ej[7:3]) && ({rarer(low, ej), 3'b000} <= 11'(ej) + {2'b00, ej, 1'b0});
    wire [7:0] wide = w0 + w1;
    wire [7:0] ones = ep - wide, twos = wide - hm - hg;
    wire       is_manch = ({hm, 4'b0000} <= {4'b0000, ep}) && ({twos, 3'b000} >= {3'b000, ep});
    wire       is_usb   = sync && !syncbad;

    wire restart  = (state == MEAS) && short && !stop;
    wire refind   = (state == MEAS) && full && !restart && !stop && !(ep[7] || (ep[6] && ep[5]));
    wire found    = refind || ((state == FIND) && (busy != 4'd0) && !stop);
    wire counting = !stop && ((state == FIND) || (state == MEAS && synced && !restart && !full));

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            m <= '0;
            q <= '0;
        end else if (arm || restart || found) begin
            m <= '0;
            q <= '0;
        end else if (counting) begin
            for (int j = 0; j < 4; j++)
                for (int i = 0; i < 4; i++)
                    if (e1[j] && (i == j || !now[i])) m[4*i+j] <= m[4*i+j] + 8'd1;
            for (int p = 0; p < 6; p++)
                if (e1[PAIR_B[2*p +: 2]] && now[PAIR_A[2*p +: 2]] == now[PAIR_B[2*p +: 2]]) q[p] <= q[p] + 8'd1;
        end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) f <= '0;
        else        f <= now;

    // the runs of the busiest pin; they are of no use any more when the symbol is measured again
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            {w0, w1, hm, hg} <= '0;
            {sync, sc, susp, syncbad, fn, fd} <= '0;
            u <= '0;
        end else begin
            u <= (arm || state != MEAS || pe) ? 4'd0 : ticks;
            if (arm || restart || refind) begin
                {w0, w1, hm, hg} <= '0;
                {sync, sc, susp, syncbad, fn, fd} <= '0;
            end else if (state == MEAS && counting && pe) begin
                if (!one && !was) w0 <= w0 + 8'd1;
                if (!one && was)  w1 <= w1 + 8'd1;
                if (odd)          hm <= hm + 8'd1;
                if (!gap && rc != 16'hFFFF && !clocks[16] && !units[8]) begin
                    fd <= clocks[15:0];
                    fn <= units[7:0];
                end
                if (gap) begin
                    hg   <= hg + 8'd1;
                    sc   <= 3'd7;
                    susp <= 1'b0;
                end else if (sc != 3'd0) begin
                    if (!susp && !one && sc == 3'd7)
                        susp <= 1'b1;       // a single pulse between two pauses is no burst
                    else if (!susp && one == (sc != 3'd1)) begin
                        sc   <= sc - 3'd1;
                        sync <= sync || (sc == 3'd1);
                    end else begin
                        syncbad <= 1'b1;
                        sc      <= 3'd0;
                        susp    <= 1'b0;
                    end
                end
            end
        end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            state <= IDLE;
            done  <= 1'b0;
            mask  <= '0;
            e1    <= '0;
            prim  <= '0;
            synced <= 1'b0;
            {rc, tm, cnt, unit_n, unit_d} <= '0;
            {k, mode, partner, code, ok, roles, pdiff, psame} <= '0;
        end else if (arm) begin
            state <= FIND;
            done  <= 1'b0;
            mask  <= (arm_mask == 4'd0) ? 4'd15 : arm_mask;
            e1    <= '0;
            prim  <= '0;
            synced <= 1'b0;
            {rc, tm, cnt, unit_n, unit_d} <= '0;
            {k, mode, partner, code, ok, roles, pdiff, psame} <= '0;
        end else if (state == IDLE)
            e1 <= '0;
        else begin
            e1 <= (now ^ f) & mask;
            rc <= pe ? 16'd1 : rc + 16'(rc != 16'hFFFF);
            if (stop && state != EVAL) begin
                if (state == MEAS && synced)
                    state <= EVAL;
                else begin
                    state <= IDLE;
                    done  <= 1'b1;
                end
            end else
                case (state)
                    FIND: ;                 // see below
                    TMIN: if (pe) begin
                        synced <= 1'b1;
                        if (synced) begin
                            if (rc < tm) tm <= rc;
                            cnt <= (cnt == 6'd15) ? 6'd0 : cnt + 6'd1;
                            if (cnt == 6'd15) begin
                                state <= AVG;
                                {unit_n, unit_d} <= '0;
                            end
                        end
                    end
                    AVG: if (short) begin
                        tm <= rc;
                        {unit_n, unit_d, cnt} <= '0;
                    end else if (pe) begin
                        cnt <= cnt + 6'd1;
                        if (fits) begin
                            unit_n <= unit_n + 8'd1;
                            unit_d <= total[15:0];
                        end else if (last && unit_n == 8'd0) begin
                            unit_n <= 8'd1;             // no run like the shortest one
                            unit_d <= tm;
                        end
                        if (last) begin
                            state  <= MEAS;
                            synced <= 1'b0;
                            cnt    <= '0;
                        end
                    end
                    MEAS: if (restart) begin
                        tm    <= rc;
                        state <= AVG;
                        {unit_n, unit_d, cnt} <= '0;
                    end else begin
                        if (pe) synced <= 1'b1;
                        if (synced && full) state <= EVAL;
                    end
                    default: begin          // EVAL
                        k <= k + 4'd1;
                        if (k < 4'd6) begin
                            pdiff[k[2:0]] <= is_diff;
                            psame[k[2:0]] <= is_same;
                            if ((pa == prim || pb == prim) && mode == SINGLE && (is_diff || is_same)) begin
                                mode    <= is_diff ? DIFFERENTIAL : REDUNDANT;
                                partner <= (pa == prim) ? pb : pa;
                            end
                        end else if (k < 4'd10) begin
                            if (pj != prim && ej != 8'd0) begin
                                roles[{pj, 1'b0} +: 2] <= is_frame ? FRAME : DATA;
                                if (!is_frame && clocked && mode != CLOCKED) begin
                                    mode    <= CLOCKED;
                                    partner <= pj;
                                end
                            end
                        end else begin
                            roles[{prim, 1'b0} +: 2] <= (mode == CLOCKED) ? CLOCK : DATA;
                            if (mode != CLOCKED) code <= is_manch ? LC_MANCH : is_usb ? LC_USB : 2'd0;
                            if (mode != CLOCKED && fn != 8'd0) {unit_n, unit_d} <= {fn, fd};
                            ok    <= (unit_n >= 8'd4 || unit_d[15]) && fn != 8'd0 && (|ep[7:4]) && ({ones, 3'b000} >= {3'b000, ep});
                            state <= IDLE;
                            done  <= 1'b1;
                            k     <= '0;
                        end
                    end
                endcase
            if (found) begin
                prim   <= busy[0] ? 2'd0 : busy[1] ? 2'd1 : busy[2] ? 2'd2 : 2'd3;
                synced <= 1'b0;
                cnt    <= '0;
                tm     <= 16'hFFFF;
                state  <= TMIN;
            end
        end

    assign result = {done, state != IDLE, 5'd0, ok, partner, prim, code, mode};
    assign pairs  = {2'd0, psame, 2'd0, pdiff};

`ifndef SYNTHESIS
    // everything that the tests compare with the model, in the order of Learner.FIELDS
    wire [174:0] dbg = {state, done, mask, f, e1, prim, synced, rc, tm, cnt, unit_n, unit_d, acc, tick, u, w0, w1, hm, hg, sync, sc, susp, syncbad, fn, fd, k,
                        mode, partner, code, ok};
    wire [199:0] dbg_counts = {m, q, roles, pdiff, psame, 4'd0};
    wire         unused_dbg = &{1'b0, dbg, dbg_counts};
`else
    wire _unused = &{1'b0, acc};
`endif
endmodule

`default_nettype wire
