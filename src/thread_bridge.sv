// From thread 0 to thread 1 without a host: a FIFO of 16 words, each a byte and the mark "last one of its object".  docs/ISA.md, section 8; Bridge in
// model/emu_model.py is the reference.
//
// * Outside of a race thread 0 writes with `sput bridge`, and thread 1 can take the word in the next clock (examples/inline_stamp_relay.s).
// * During a race with RACE_BRIDGE the FIFO takes what thread 0 receives (`do`) and keeps it back until its report.  An object crosses as a whole or not at
//   all: a bad report takes it back, a good one takes its CRC off and marks its last byte.  Until the rules of thread 0 lead, even good ones wait.
// * Whatever does not cross leaves a mark on the word behind it, so that nobody takes two halves for a whole.
`default_nettype none

module thread_bridge (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         clr,            // one of the threads is stopped
    // sput bridge
    input  wire         we,             // never during a race
    input  wire  [8:0]  wd,             // also what thread 0 receives during one: it is the same operand
    // lane 0 of the race
    input  wire         on,             // the race is one with a bridge
    input  wire         off,            // and this is its last clock
    input  wire         push,
    input  wire         good,
    input  wire         bad,
    input  wire  [1:0]  crc_len,        // bytes at the end of a good object that are its CRC
    input  wire         lead,
    input  wire         win,
    input  wire         trip,
    input  wire         clear,
    // sget bridge
    input  wire         re,             // thread 1 takes a word, if there is one
    output logic [15:0] q,              // 15 there is one, 14 something is missing in front of it, 8 last of its object, 7:0 byte
    output logic [4:0]  level
);
    logic [8:0]  mem [0:15];            // 8: something is missing in front of it
    logic [15:0] last;
    logic [4:0]  wp, cp, vp, rp;        // next one to write, end of the good ones, end of those that thread 1 can see, next one to take
    logic        cut, hole;             // a byte of this object had no room; something is missing since the last word that had

    assign level = wp - rp;
    wire         valid = (vp != rp);
    wire         taken = re && valid;
    wire         room  = !level[4];
    wire         add   = on ? push && !off : we;
    wire         take  = add && room && !cut;
    wire         miss  = add && !take;
    wire  [4:0]  fresh = wp - cp;
    wire         whole = on && !off && good && !cut && (fresh > {3'd0, crc_len});
    wire  [4:0]  cp_n  = whole ? wp - {3'd0, crc_len} : cp;
    wire  [4:0]  end_n = cp_n - 5'd1;
    wire  [4:0]  wp_n  = wp + 5'(take);
    wire         only  = on && good && !whole && !cut && (fresh != '0);      // nothing but a CRC
    wire         drop  = off || clear || (bad && !lead);     // also what was good, but by rules that have not won

    assign q = valid ? {1'b1, mem[rp[3:0]][8], 5'd0, last[rp[3:0]], mem[rp[3:0]][7:0]} : '0;

    always_ff @(posedge clk)
        if (take) mem[wp[3:0]] <= {hole, wd[7:0]};

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            {wp, cp, vp, rp, cut, hole} <= '0;
            last <= '0;
        end else if (clr) begin
            {wp, cp, vp, rp, cut, hole} <= '0;
        end else begin
            rp   <= rp + 5'(taken);
            hole <= miss || only || (on && (bad || trip || drop)) || (hole && !take);
            if (take)  last[wp[3:0]]    <= !on && wd[8];
            if (whole) last[end_n[3:0]] <= 1'b1;
            if (on) begin
                cut <= (cut || miss) && !(good || bad || trip || drop);
                wp  <= drop ? vp : (good || bad || trip) ? cp_n : wp_n;
                cp  <= drop ? vp : cp_n;
                if ((lead || win) && !drop) vp <= cp_n;
            end else
                {wp, cp, vp} <= {3{wp_n}};
        end

    wire _unused = &{1'b0, end_n[4]};
`ifndef SYNTHESIS
    // everything that the tests compare with the model, in the order of pack_units() in tb/lockstep.py
    wire [37:0] dbg = {wp, cp, vp, rp, cut, hole, last};
    wire        unused_dbg = &{1'b0, dbg};
`endif
endmodule

`default_nettype wire
