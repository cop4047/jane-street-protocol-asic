// do_stream: what is the CRC-8 of a frame worth on the wire?  docs/ISA.md, section 7; docs/ARCHITECTURE_WHITEPAPER.md, section 5.2.
//
// receiver_props.sv has a line that is as the chip drives it.  Here any data bits of any bytes behind AA 55 arrive wrong, but for LEN, and a receiver calculates the CRC over what it has got.  For every frame of any content and length:
//
//   all that counts is what is wrong, and not what was sent (w_judged): the CRC fits if and only if the CRC of the wrong bits alone is 0;
//   an odd number of wrong bits never fits (w_odd);
//   two wrong bits fit if and only if they are 127 apart in the order of the CRC, and so never with 8 bytes of payload or fewer (w_two, w_two_short);
//   one disturbance of the wire, wrong bits that all lie within 9 bit times of uo6, never fits (w_burst).
//
// The last one is not what the textbook says of "a burst of 8 bits".  The CRC takes the highest bit of a byte first and a UART sends the lowest one first, so wrong bits that are neighbours on the wire, on both sides of a stop bit, are up to
// 16 apart for the CRC.  The start and stop bit between them count as bit times.  One bit time more is too much (the control `damage_10`): bits 2, 3, 5 and 6 of one byte and 0 and 1 of the next one.
//
// Left out: a wrong LEN, which moves the place of the CRC, so that one in 256 fits by chance, and a wrong start or stop bit, which a serial port notices or by which it loses its step.
`default_nettype none
`include "sva.svh"

module damage_props (
    input wire       clk, rst_n, on, busy, go, done,
    // stream_props.sv: what is on the line
    input wire       live, byte_on, over,
    input wire [7:0] cur, sum,
    input wire [4:0] count, len,
    // the race, for DAMAGE_SIGNAL
    input wire [1:0]      push, good, bad, win, trip, clear,
    input wire [1:0][1:0] strip, mode,
    input wire [1:0][2:0] slot,
    input wire [1:0][7:0] do_id, push_d
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    function automatic logic [7:0] shifted(input logic [7:0] c, input logic [7:0] b);        // as toolchain/do_parser.py has it
        shifted = c ^ b;
        for (int i = 0; i < 8; i++) shifted = {shifted[6:0], 1'b0} ^ (shifted[7] ? 8'h07 : 8'h00);
    endfunction
    function automatic logic [7:0] behind(input int n);                                      // what one wrong bit has become when n more bits have gone by
        behind = 8'h07;
        for (int i = 0; i < n; i++) behind = {behind[6:0], 1'b0} ^ (behind[7] ? 8'h07 : 8'h00);
    endfunction

`ifndef DAMAGE_BITS
`define DAMAGE_BITS 9
`endif
    // ------------------------------------------------------------------ the line, and a receiver behind it
    logic [7:0] any_wrong;
    any_value #(.WIDTH(8)) u_wrong (.Y(any_wrong));
`ifdef DAMAGE_SIGNAL                         // the covers and the control have one way to a frame: one byte, a good report, a win
    logic [6:0] age = 7'd0;
    always_ff @(posedge clk) age <= age + 7'(!(&age));
    always_comb assume (push == {1'b0, age == 7'd4} && good == {1'b0, age == 7'd5} && win == {1'b0, age == 7'd6} && {bad, trip, clear} == '0 && strip == '0 && slot == '0 && do_id == '0 && mode == '0 && push_d == '0);
`endif
`ifdef DAMAGE_ONLY                           // and the control goes straight to its disturbance, in DO_ID and SLOT
    always_comb assume (any_wrong == (count == 5'd3 ? 8'h6C : count == 5'd4 ? 8'h03 : 8'h00));
`endif
    wire        takes = live && over && count >= 5'd3;               // a byte is over, from DO_ID on
    wire  [7:0] wrong = count == 5'd8 ? 8'd0 : any_wrong;
    logic [7:0] check, trace;                                        // the CRC of what has arrived, and of the wrong bits alone
    wire  [7:0] check_n = shifted(check, cur ^ wrong), trace_n = shifted(trace, wrong);
    wire        fits = check_n == 8'd0;                              // behind the last byte, which is the CRC

    // ------------------------------------------------------------------ what was wrong
    logic       odd;
    logic [1:0] n, ones, n_n;                // wrong bits, 3: three or more
    logic [7:0] far, far_n;                  // n = 1: so many bits have come behind it; n = 2: so far apart are the two
    logic [2:0] low, high;
    always_comb begin
        {ones, low, high} = '0;
        for (int i = 7; i >= 0; i--) if (wrong[i]) low = 3'(i);
        for (int i = 0; i < 8; i++)
            if (wrong[i]) begin
                high = 3'(i);
                ones = ones + 2'(!(&ones));
            end
        n_n   = (3'(n) + 3'(ones) > 3'd3) ? 2'd3 : n + ones;
        far_n = far;
        if (n == 2'd0)                       far_n = ones == 2'd1 ? {5'd0, low} : {5'd0, high - low};
        else if (n == 2'd1 && ones == 2'd0)  far_n = far + 8'd8;
        else if (n == 2'd1 && ones == 2'd1)  far_n = far + 8'd8 - {5'd0, low};
    end

    logic [1:0] hit;                         // 0 nothing was wrong yet, 1 the last byte was the first wrong one, 2 that was longer ago
    logic       one_burst;                   // all that was wrong lies within DAMAGE_BITS bit times of the wire
    logic [7:0] first;
    logic [2:0] first_low;
    always_comb begin
        first_low = '0;
        for (int i = 7; i >= 0; i--) if (first[i]) first_low = 3'(i);
    end
    wire [1:0]  hit_n   = hit == 2'd0 ? 2'(wrong != 8'd0) : 2'd2;
    wire        burst_n = hit == 2'd0 || (one_burst && (wrong == 8'd0 || (hit == 2'd1 && 5'd10 + {2'd0, high} - {2'd0, first_low} < 5'(`DAMAGE_BITS))));       // bit 0 of the next byte is 10 bit times behind bit 0 of this one

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)            {check, trace, odd, n, far, hit, one_burst, first} <= '0;
        else if (!live || go)  {check, trace, odd, n, far, hit, one_burst, first} <= '0;
        else if (takes) begin
            {check, trace, n, far, hit, one_burst} <= {check_n, trace_n, n_n, far_n, hit_n, burst_n};
            odd <= odd ^ (^wrong);
            if (hit == 2'd0) first <= wrong;
        end

    wire ends = live && done;
    `IF_THEN(w_ends, ends, takes && count == 5'd9 + len)
    `IF_THEN(w_judged, ends, fits == (trace_n == 8'd0))
    `IF_THEN(w_sound, ends && hit_n == 2'd0, fits)                   // and nothing that is right is refused
    `IF_THEN(w_odd, ends && (odd ^ (^wrong)), !fits)
    `IF_THEN(w_two, ends && n_n == 2'd2, fits == (far_n == 8'd127))
    `IF_THEN(w_two_short, ends && n_n == 2'd2 && len <= 5'd8, !fits)
    `IF_THEN(w_burst, ends && hit_n != 2'd0 && burst_n, !fits)

    // ------------------------------------------------------------------ why: in front of each byte, for those that are over
    wire amid = on && busy && byte_on && count >= 5'd3;
    `IF_THEN(i_zero, on && busy && count <= 5'd3, {check, trace, odd, n, hit} == '0)
    `IF_THEN(i_begin, on && busy && count <= 5'd2, sum == 8'd0)
    `IF_THEN(i_linear, amid, sum == shifted(check ^ trace, cur))
    `IF_THEN(i_last, amid && count == 5'd9 + len, cur == (check ^ trace))
    `IF_THEN(i_odd, amid, ^trace == odd)
    `ALWAYS(i_hit, hit <= 2'd2)
    `IF_THEN(i_none, amid && hit == 2'd0, trace == 8'd0 && n == 2'd0)
    `IF_THEN(i_some, amid && hit != 2'd0, n != 2'd0)
    `IF_THEN(i_place, amid && n != 2'd0, n == 2'd3 || {2'd0, far} < (10'(count) - 10'd3) * 10'd8)
    for (genvar i = 0; i < 176; i++) begin : g_far
        `IF_THEN(i_one, amid && n == 2'd1 && far == 8'(i), trace == behind(i))
    end
    `IF_THEN(i_two, amid && n == 2'd2, (trace == 8'd0) == (far == 8'd127))
    `IF_THEN(i_first, amid && hit == 2'd1, one_burst && first != 8'd0 && trace == shifted(8'd0, first))
    `IF_THEN(i_burst, amid && hit == 2'd2 && one_burst, trace != 8'd0)

`ifdef DAMAGE_SIGNAL
`ifndef DAMAGE_ONLY
    c_burst: cover property (@(posedge clk) started && ok && ends && burst_n && hit_n == 2'd2 && n_n == 2'd3 && first[7] && len == 5'd1 && !(odd ^ (^wrong)));      // an even number of them, so that nothing else would notice
    c_fits: cover property (@(posedge clk) started && ok && ends && fits && n_n == 2'd3);                                                                           // and some damage does get through
`endif
`endif
endmodule

bind do_stream damage_props u_damage (.clk, .rst_n, .on, .busy, .go, .done, .push, .good, .bad, .win, .trip, .clear, .strip, .mode, .slot, .do_id, .push_d, .live(u_stream_props.live), .byte_on(u_stream_props.byte_on), .over(u_stream_props.over),
    .cur(u_stream_props.cur), .sum(u_stream_props.sum), .count(u_stream_props.count), .len(u_stream_props.len));

`default_nettype wire
