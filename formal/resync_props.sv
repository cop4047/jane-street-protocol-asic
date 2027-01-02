// do_stream: a serial port that nobody tells when a race ends.  docs/ISA.md, section 7: "If the race ends, a frame that is being sent breaks off.  The parser finds the next one."
//
// receiver_props.sv has a receiver that begins anew with each race.  A real port does not.  If the race ends inside a byte, the port goes on and takes for data what follows on the line.  And that can be anything: outside of a race
// uo6 is an output of the programs, 0 after a reset, and race.s and bridge.s do not set it.  So when a race begins, the port can be anywhere inside of a byte that nobody has sent.  If the first frame came at once, its start bit
// could fall into that byte, and the port would be out of step with the chip.
//
// Ten bits of rest behind the beginning of the race are enough, and the port is in step again, wherever it was.  In step, it gets each byte as the chip has it, until the race ends.  So with such a rest in front of its first
// frame, no byte of a race is lost because of what was on the line before.  Nothing in the chip sees to this rest: how long it is depends on the signal, which has to win first, and on the speed.
// To find the AA 55 behind a piece of a frame is the business of toolchain/do_parser.py: test_a_host_is_not_told_that_a_race_ends in tests/test_race.py.
`default_nettype none
`include "sva.svh"

module resync_props (
    input wire             clk, rst_n, tx, on,
    // stream_props.sv
    input wire             live, byte_on,
    input wire [7:0]       speed, cur, tick,
    input wire [3:0]       place
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    // ------------------------------------------------------------------ the port, 8N1.  It knows the line and the speed, and samples each bit once, at any clock of the bit
    logic       here;
    any_value u_here (.Y(here));
    logic       in_byte, took, framed;
    logic [3:0] nth_bit;
    logic [7:0] age, got;
    logic       other;
    any_value u_other (.Y(other));
    wire        line   = on ? tx : other;    // outside of a race: anything
    wire        begins = !in_byte && !line;
    wire [3:0]  bit_now = begins ? 4'd0 : nth_bit;
    wire [7:0]  age_now = begins ? 8'd0 : age;
    wire        ends    = (begins || in_byte) && age_now >= speed;             // `>`: the speed was changed in the middle
    wire        samples = (begins || in_byte) && (begins || !took) && (here || ends);
    wire [7:0]  got_n   = (samples && bit_now >= 4'd1 && bit_now <= 4'd8) ? (got & ~(8'd1 << (bit_now - 4'd1))) | (8'(line) << (bit_now - 4'd1)) : got;
    wire        sound   = (begins || framed) && !(samples && ((bit_now == 4'd0 && line) || (bit_now == 4'd9 && !line)));
    wire        arrives = ends && bit_now == 4'd9;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {in_byte, took, framed, nth_bit, age, got} <= '0;
        else if (begins || in_byte) begin
            in_byte <= !arrives;
            framed  <= sound;
            got     <= got_n;
            took    <= (samples || (took && !begins)) && !ends;
            age     <= ends ? 8'd0 : age_now + 8'd1;
            nth_bit <= arrives ? 4'd0 : bit_now + 4'(ends);
        end

    // ------------------------------------------------------------------ how long the line has been at rest in this race, in whole bits and clocks, up to ten bits
    logic [3:0] rest;
    logic [7:0] part;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                  {rest, part} <= '0;
        else if (byte_on || !on)     {rest, part} <= '0;
        else if (rest != 4'd10)      {rest, part} <= part >= speed ? {rest + 4'd1, 8'd0} : {rest, part + 8'd1};

    logic rested;                            // it was ten bits long, somewhere in this race
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     rested <= 1'b0;
        else if (!live) rested <= 1'b0;
        else            rested <= rested || rest == 4'd10;

    logic in_step;                           // in this race there was a clock behind which neither of the two was inside a byte
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)        in_step <= 1'b0;
        else if (!live)    in_step <= 1'b0;
        else if (!byte_on) in_step <= in_step || !in_byte || arrives;

    `IF_THEN(y_ten_bits, on && rest == 4'd10, !in_byte)
    `IF_THEN(y_from_then, live && byte_on && rested, in_step)                                              // and then it is in step to the end of the race
    `IF_THEN(y_arrives, live && in_step && byte_on, arrives == (place == 4'd9 && tick == speed))         // the end of the stop bit, for both in the same clock
    `IF_THEN(y_the_byte, live && in_step && byte_on && arrives, sound && got_n == cur)
    // what makes it inductive
    `IF_THEN(y_ahead, on && !byte_on && in_byte, {nth_bit, age} >= {rest, part})                               // the port was inside its byte when the rest began, so it is through first
    `IF_THEN(y_bits, in_byte, nth_bit <= 4'd9)
    `IF_THEN(y_idle, !in_byte, !took && nth_bit == 4'd0 && age == 8'd0)
    `IF_THEN(y_rested, on && (rested || (rest == 4'd10 && byte_on)), in_step)
    `IF_THEN(y_quiet, on && in_step && !byte_on, !in_byte)
    `IF_THEN(y_start, on && in_step && byte_on && !in_byte, place == 4'd0 && tick == 8'd0)
    `IF_THEN(y_same, on && in_step && byte_on && in_byte, nth_bit == place && age == tick && framed)
    for (genvar i = 0; i < 8; i++) begin : g_bit
        `IF_THEN(y_got, on && in_step && byte_on && in_byte && (nth_bit > 4'(i + 1) || (nth_bit == 4'(i + 1) && took)), got[i] == cur[i])
    end
    `REACH(c_broken, !on && !in_step && in_byte && nth_bit == 4'd4)
    `REACH(c_rested, live && rested && byte_on && place == 4'd1)
    `REACH(c_again, in_step && !rested && byte_on && place == 4'd1)                            // less can be enough
    `REACH(c_out_of_step, live && !in_step && in_byte && byte_on && place == 4'd0)            // and without the rest it does happen
endmodule

bind do_stream resync_props u_resync (.clk, .rst_n, .tx, .on, .live(u_stream_props.live), .byte_on(u_stream_props.byte_on), .speed(u_stream_props.speed), .cur(u_stream_props.cur),
    .tick(u_stream_props.tick), .place(u_stream_props.place));

`default_nettype wire
