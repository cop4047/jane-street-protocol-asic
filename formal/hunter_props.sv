// crc_hunter, in two ways.
//
// 1. Its registers and its verdict are those of docs/ISA.md, section 6, for any bits and commands.
// 2. What it is for: a CRC that is really there is never ruled out.  A sender of our own takes one of the 16 hypotheses, any, and sends frames: messages of any length and content,
//    each followed by its CRC, worked out by a register of the sender.  After any number of them, that hypothesis is still alive.
//    The constants that a CRC leaves which was sent inverted are in no property here as numbers of their own: if one were wrong, 2 would fail.
`default_nettype none
`include "sva.svh"

module hunter_props (
    input wire        clk, rst_n, bit_we, bit_d, start, stop, arm,
    input wire [15:0] alive,
    input wire [3:0]  frames,
    input wire        seen,
    input wire [15:0] fits,
    input wire [3:0][15:0] zeros, ones                               // the registers of the four polynomials, with zeros above
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    // the table of docs/ISA.md
    function automatic logic [15:0] poly_of(input logic [1:0] p);
        case (p) 2'd0: poly_of = 16'h0014; 2'd1: poly_of = 16'h00E0; 2'd2: poly_of = 16'h4CD1; default: poly_of = 16'h8408; endcase
    endfunction
    function automatic logic [15:0] left_of(input logic [1:0] p);
        case (p) 2'd0: left_of = 16'h0006; 2'd1: left_of = 16'h00CF; 2'd2: left_of = 16'h300B; default: left_of = 16'hF0B8; endcase
    endfunction
    function automatic logic [15:0] full_of(input logic [1:0] p);    // ones over its width
        case (p) 2'd0: full_of = 16'h001F; 2'd1: full_of = 16'h00FF; 2'd2: full_of = 16'h7FFF; default: full_of = 16'hFFFF; endcase
    endfunction
    function automatic logic [4:0] width_of(input logic [1:0] p);
        case (p) 2'd0: width_of = 5'd5; 2'd1: width_of = 5'd8; 2'd2: width_of = 5'd15; default: width_of = 5'd16; endcase
    endfunction
    function automatic logic [15:0] step(input logic [15:0] r, input logic b, input logic [1:0] p);      // section 4
        step = (r >> 1) ^ ((r[0] != b) ? poly_of(p) : 16'd0);
    endfunction

    // ------------------------------------------------------------------ 1. the rules
    logic any;                                                       // a bit since the last command
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)            any <= 1'b0;
        else if (arm || start) any <= 1'b0;                          // "A bit in the clock of HUNT_START or HUNT_ARM is dropped"
        else if (bit_we)       any <= 1'b1;                          // one in the clock of HUNT_END belongs to what comes next
        else if (stop)         any <= 1'b0;
    `ALWAYS(a_any, seen == any)
    wire judged = stop && any && !arm;
    for (genvar i = 0; i < 4; i++) begin : g_poly
        localparam logic [1:0] P = 2'(i);
        `IF_NEXT(a_zeros, 1'b1, zeros[i] == ($past(arm || start) ? 16'd0 : $past(bit_we) ? step($past(zeros[i]), $past(bit_d), P) : $past(zeros[i])))
        `IF_NEXT(a_ones, 1'b1, ones[i] == ($past(arm || start) ? full_of(P) : $past(bit_we) ? step($past(ones[i]), $past(bit_d), P) : $past(ones[i])))
        `ALWAYS(a_narrow, (zeros[i] & ~full_of(P)) == 16'd0 && (ones[i] & ~full_of(P)) == 16'd0)
        `IF_NEXT(a_fit, judged, alive[4*i +: 4] == ($past(alive[4*i +: 4]) & {$past(ones[i]) == left_of(P), $past(ones[i]) == 16'd0, $past(zeros[i]) == left_of(P), $past(zeros[i]) == 16'd0}))
    end
    `IF_NEXT(a_arm, arm, alive == 16'hFFFF && frames == 4'd0)
    `IF_NEXT(a_keep, !arm && !judged, alive == $past(alive) && frames == $past(frames))
    `IF_NEXT(a_frames, judged, frames == ($past(frames) == 4'd15 ? 4'd15 : $past(frames) + 4'd1))
    logic rst_was = 1'b0;
    always_ff @(posedge clk) rst_was <= rst_n;
    `IF_THEN(a_reset, !rst_was, alive == 16'd0 && frames == 4'd0 && !seen)                // "cleared by rst_n": there is no hypothesis before the first HUNT_ARM

    // ------------------------------------------------------------------ 2. the sender
    logic [3:0]  pick;                                               // the hypothesis, chosen anew with each HUNT_ARM
    logic        tail;                                               // the message ends here
    any_value #(.WIDTH(4)) u_pick (.Y(pick));
    any_value u_tail (.Y(tail));
    logic [3:0]  hyp;
    wire  [1:0]  p   = hyp[3:2];
    wire         inv = hyp[0];
    logic [15:0] rem, sent;                                          // the CRC of the message, which leaves bit by bit; what a receiver has then that began with 0
    logic [4:0]  gone;                                               // bits of it that are out
    logic        open, honest;                                       // between HUNT_START and HUNT_END; no judged frame since HUNT_ARM was anything but a message and its CRC
    logic        clean;                                              // nor is this one so far
    wire         in_tail = tail || gone != 5'd0;
    wire         right   = !in_tail || (gone < width_of(p) && bit_d == (rem[0] ^ inv));
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {hyp, rem, sent, gone, open, honest, clean} <= '0;
        else begin
            if (arm) {hyp, honest} <= {pick, 1'b1};
            else if (judged) honest <= honest && open && clean && gone == width_of(p);
            if (arm || start) begin
                rem   <= (arm ? pick[1] : hyp[1]) ? full_of(arm ? pick[3:2] : p) : 16'd0;
                sent  <= '0;
                gone  <= '0;
                clean <= 1'b1;
                open  <= start || arm;
            end else begin
                if (stop) open <= 1'b0;
                if (bit_we) begin
                    clean <= clean && right;
                    if (in_tail) begin
                        rem  <= rem >> 1;
                        sent <= step(sent, inv, p);
                        gone <= gone + 5'(gone != 5'd31);
                    end else rem <= step(rem, bit_d, p);
                end
            end
        end
    wire [15:0] mine = hyp[1] ? ones[p] : zeros[p];
    `IF_THEN(a_remainder, honest && open && clean, mine == (rem ^ sent) && gone <= width_of(p))
    `IF_THEN(a_out, honest && open && clean, (rem >> (width_of(p) - gone)) == 16'd0)                   // so nothing is left of it at the end
    // `sent` depends on nothing but how many bits are out
    logic [15:0] table_ [0:16];
    always_comb begin
        table_[0] = 16'd0;
        for (int i = 0; i < 16; i++) table_[i+1] = step(table_[i], inv, p);
    end
    `IF_THEN(a_sent, honest && open && clean, sent == table_[gone])
    `IF_THEN(a_true, honest, alive[hyp])                             // the true one is never ruled out

    `REACH(c_true, honest && frames == 4'd2 && hyp == 4'd1 && !open)              // two frames with an inverted CRC-5
    `REACH(c_only, honest && frames != 4'd0 && alive == (16'd1 << hyp))
    `REACH(c_dead, frames != 4'd0 && alive == 16'd0)
    `REACH(c_next, stop && bit_we && any && !start)
endmodule

bind crc_hunter hunter_props u_hunter_props (
    .zeros({16'(g_poly[3].zeros), 16'(g_poly[2].zeros), 16'(g_poly[1].zeros), 16'(g_poly[0].zeros)}),
    .ones({16'(g_poly[3].ones), 16'(g_poly[2].ones), 16'(g_poly[1].ones), 16'(g_poly[0].ones)}), .*);

`default_nettype wire
