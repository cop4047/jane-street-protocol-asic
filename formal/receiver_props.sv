// do_stream from the other end of the wire: a receiver that knows nothing but `uo6`, the speed and docs/ISA.md, section 7.
//
// stream_props.sv says what the chip puts on the line, clock by clock.  This file says what that is good for: a serial port that samples each bit once, at ANY clock of the bit, and a parser behind it get
// every frame, whole, with the values that the chip had in its registers, and accept nothing else.  The solver chooses the clock for each bit anew, so the receiver may be as early, late or unsteady as a bit is long.
// The receiver is told when a race begins and ends; a frame that breaks off with it is the business of toolchain/do_parser.py and its tests.
`default_nettype none
`include "sva.svh"

module receiver_props (
    input wire             clk, rst_n, live, tx,
    input wire [7:0]       speed,
    // what it has to get: stream_props.sv
    input wire             on, busy, done, load, pop, byte_on, src,
    input wire [7:0]       cur, tick, data, marks_then, sum,
    input wire [3:0]       place,
    input wire [4:0]       count, len,
    input wire [15:0]      stamp_then,
    input wire [1:0][7:0]  do_id,
    input wire [1:0][2:0]  slot
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    // ------------------------------------------------------------------ a serial port, 8N1
    logic       here;                        // it samples now, if it has not yet in this bit
    any_value u_here (.Y(here));
    logic       in_byte, took, framed;
    logic [3:0] nth_bit;                     // 0 start bit, 1 to 8 the byte, 9 stop bit
    logic [7:0] age, got;
    wire        begins = !in_byte && !tx;    // the line has fallen: this is the first clock of a start bit
    wire [3:0]  bit_now = begins ? 4'd0 : nth_bit;
    wire [7:0]  age_now = begins ? 8'd0 : age;
    wire        ends    = (begins || in_byte) && age_now == speed;
    wire        samples = (begins || in_byte) && (begins || !took) && (here || ends);
    wire [7:0]  got_n   = (samples && bit_now >= 4'd1 && bit_now <= 4'd8) ? (got & ~(8'd1 << (bit_now - 4'd1))) | (8'(tx) << (bit_now - 4'd1)) : got;
    wire        sound   = (begins || framed) && !(samples && ((bit_now == 4'd0 && tx) || (bit_now == 4'd9 && !tx)));         // start bit 0, stop bit 1
    wire        arrives = ends && bit_now == 4'd9;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     {in_byte, took, framed, nth_bit, age, got} <= '0;
        else if (!live) {in_byte, took, framed, nth_bit, age} <= '0;
        else if (begins || in_byte) begin
            in_byte <= !arrives;
            framed  <= sound;
            got     <= got_n;
            took    <= (samples || (took && !begins)) && !ends;
            age     <= ends ? 8'd0 : age_now + 8'd1;
            nth_bit <= arrives ? 4'd0 : bit_now + 4'(ends);
        end

    // ------------------------------------------------------------------ a parser: AA 55 | DO_ID | SLOT | FLAGS | TS low, high | LEN | payload | CRC-8
    logic [4:0]  p;                          // bytes of this frame so far
    logic [7:0]  id, slot_, flags, size, check;
    logic [15:0] ts;
    logic [3:0]  nth;                        // any one byte of the payload
    logic [7:0]  one;
    wire  [3:0]  nth_any;
    any_value #(.WIDTH(4)) u_nth (.Y(nth_any));
    always_ff @(posedge clk) if (!started) nth <= nth_any;
    function automatic logic [7:0] shifted(input logic [7:0] c, input logic [7:0] b);        // the CRC as a receiver in software has it: toolchain/do_parser.py
        shifted = c ^ b;
        for (int i = 0; i < 8; i++) shifted = {shifted[6:0], 1'b0} ^ (shifted[7] ? 8'h07 : 8'h00);
    endfunction
    wire        at_end  = p >= 5'd8 && p == 5'd8 + size[4:0];
    wire        refuses = arrives && (!sound || (p == 5'd0 && got_n != 8'hAA) || (p == 5'd1 && got_n != 8'h55) || (p == 5'd3 && got_n > 8'd7) || (p == 5'd7 && got_n > 8'd16) || (at_end && got_n != check));
    wire        accepts = arrives && at_end && !refuses;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     {p, id, slot_, flags, size, check, ts, one} <= '0;
        else if (!live) p <= '0;
        else if (arrives) begin
            p <= (refuses || at_end) ? 5'd0 : p + 5'd1;
            check <= p < 5'd2 ? 8'd0 : shifted(check, got_n);
            case (p)
                5'd2: id        <= got_n;
                5'd3: slot_     <= got_n;
                5'd4: flags     <= got_n;
                5'd5: ts[7:0]   <= got_n;
                5'd6: ts[15:8]  <= got_n;
                5'd7: size      <= got_n;
                default: ;
            endcase
            if (p >= 5'd8 && !at_end && p == 5'd8 + {1'b0, nth}) one <= got_n;
        end

    // the same byte when it left its buffer
    logic [7:0] sent;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                                                    sent <= '0;
        else if (live && load && pop && count == 5'd8 + {1'b0, nth})   sent <= data;

    logic [7:0] was_sum;                     // the sum in front of the byte that is on the line
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)            was_sum <= '0;
        else if (live && load) was_sum <= sum;

    // ------------------------------------------------------------------ what it is good for
    `IF_THEN(a_no_refusal, live, !refuses)                           // not one byte or frame is refused
    `IF_THEN(a_understood, live, accepts == done)                    // a frame is accepted when the chip has sent one, and only then
    `IF_THEN(a_header, live && done, id == do_id[src] && slot_ == {5'd0, slot[src]} && flags == marks_then && ts == stamp_then && size == {3'd0, len})
    `IF_THEN(a_content, live && done && {1'b0, nth} < len, one == sent)          // any byte of the payload

    // where the receiver is, which makes it inductive
    wire [4:0] whole = !busy ? 5'd0 : byte_on ? count - 5'd1 : count;             // bytes that are over
    `IF_THEN(r_bit, on && in_byte, byte_on && nth_bit == place && age == tick && framed)
    `IF_THEN(r_start, on && !in_byte && byte_on, place == 4'd0 && tick == 8'd0)
    `IF_THEN(r_idle, !in_byte, !took && nth_bit == 4'd0 && age == 8'd0)
    for (genvar i = 0; i < 8; i++) begin : g_bit
        `IF_THEN(r_got, on && in_byte && (nth_bit > 4'(i + 1) || (nth_bit == 4'(i + 1) && took)), got[i] == cur[i])
    end
    `IF_THEN(r_place, on, p == whole && p <= 5'd24)
    `IF_THEN(r_check, on && p >= 5'd2, check == (byte_on ? was_sum : sum))
    `IF_THEN(r_zero, on && p == 5'd1, !busy || count <= 5'd2)
    `IF_THEN(r_id, on && p > 5'd2, id == do_id[src])
    `IF_THEN(r_slot, on && p > 5'd3, slot_ == {5'd0, slot[src]})
    `IF_THEN(r_flags, on && p > 5'd4, flags == marks_then)
    `IF_THEN(r_low, on && p > 5'd5, ts[7:0] == stamp_then[7:0])
    `IF_THEN(r_high, on && p > 5'd6, ts[15:8] == stamp_then[15:8])
    `IF_THEN(r_size, on && p > 5'd7, size == {3'd0, len})
    `IF_THEN(r_one, on && p > 5'd8 + {1'b0, nth} && {1'b0, nth} < len, one == sent)
    // the byte on the line is the one that belongs there
    `IF_THEN(r_sync, on && byte_on, (count != 5'd1 || cur == 8'hAA) && (count != 5'd2 || cur == 8'h55))
    `IF_THEN(r_head, on && byte_on, (count != 5'd3 || cur == do_id[src]) && (count != 5'd4 || cur == {5'd0, slot[src]}) && (count != 5'd5 || cur == marks_then)
                                    && (count != 5'd6 || cur == stamp_then[7:0]) && (count != 5'd7 || cur == stamp_then[15:8]) && (count != 5'd8 || cur == {3'd0, len}))
    `IF_THEN(r_sum, on && byte_on && count == 5'd9 + len, cur == was_sum && sum == shifted(was_sum, cur))
    `IF_THEN(r_step, on && byte_on && count >= 5'd3, sum == shifted(was_sum, cur))
    `IF_THEN(r_sum_0, on && busy && count <= 5'd2, sum == 8'd0)
    `IF_THEN(r_from_0, on && byte_on && count <= 5'd3, was_sum == 8'd0)
    `IF_THEN(r_sent, on && byte_on && count == 5'd9 + {1'b0, nth} && {1'b0, nth} < len, cur == sent)
    `REACH(c_accepts, live && accepts && size == 8'd2 && nth == 4'd1 && one == 8'hA5)
endmodule

bind do_stream receiver_props u_receiver (.clk, .rst_n, .live(u_stream_props.live), .tx, .speed(u_stream_props.speed), .on, .busy, .done, .load, .pop, .byte_on(u_stream_props.byte_on), .src,
    .cur(u_stream_props.cur), .tick(u_stream_props.tick), .data, .marks_then(u_stream_props.marks_then), .sum(u_stream_props.sum), .place(u_stream_props.place),
    .count(u_stream_props.count), .len(u_stream_props.len), .stamp_then(u_stream_props.stamp_then), .do_id, .slot);

`default_nettype wire
