// do_stream: the data objects on uo6, from docs/ISA.md, section 7.
//
// 1. On the wire: only whole frames, each bit baud + 1 clocks long, no gap inside a frame.  AA 55, the header, LEN bytes, and the CRC of just the bytes that were sent.
// 2. The payload: every byte is one that the thread has delivered and a report has called good, with its value, and in the order in which they came.
// 3. No byte is lost in silence.  A byte that a report has called good comes out while its lane leads, or the next frame has bit 3; and when a lane has lost the lead, all it had is sent
//    before it is cleared.  "Lost" is allowed, for the UART can be slower than the signal; not to say so is not.
//
// The two buffers are counted here in bytes: `held`, and `valid` of them.  Which byte is pushed out or refused is left to the RTL (shed, miss); each of these leaves a debt that has to be told.
`default_nettype none
`include "sva.svh"

module stream_props (
    input wire             clk, rst_n, on, off, leader, baud_we, tx,
    input wire [1:0]       push, bad, good, works, win, trip, clear, lead, drain, drained, cut,
    input wire [1:0][7:0]  push_d, do_id,
    input wire [1:0][1:0]  strip, mode,
    input wire [1:0][2:0]  slot,
    input wire [1:0][4:0]  level,
    input wire [7:0]       baud_d,
    // the inside
    input wire [15:0]      now,
    input wire [5:0]       pre,
    input wire             go, fix, fixed, pop, src, busy, load, done,
    input wire [3:0]       idx, bits,
    input wire [4:0]       left,
    input wire [5:0]       flags,
    input wire [15:0]      stamp,
    input wire [7:0]       crc, baud, div, data,
    input wire [8:0]       sh,
    input wire [1:0][4:0]  wp, cp, rp,
    input wire [1:0]       shed, miss, want, first, lost, merged, errs,
    input wire [1:0][15:0] ts,
    input wire [1:0]       had,              // race_contract.sv: good bytes since the buffer was emptied
    input wire [7:0]       mem0 [0:15], mem1 [0:15]
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);
    wire live = on && !off;

    // What proto_core guarantees.  The rule of a lane that leads does not change: the dictionary is locked during a race.
    logic            was = 1'b0;
    logic [1:0]      fast;
    logic [1:0][9:0] rule_was;
    always_ff @(posedge clk) begin
        was  <= rst_n && live;
        fast <= (lead | drain | win) & ~drained;
        for (int l = 0; l < 2; l++) rule_was[l] <= {do_id[l], mode[l]};
    end
`ifdef STREAM_ALONE
    always_comb assume (!rst_n || !baud_we || !on);
    always_comb for (int l = 0; l < 2; l++) assume (!(rst_n && was && on && fast[l]) || {do_id[l], mode[l]} == rule_was[l]);
`else
    `ALWAYS(g_baud, !baud_we || !on)
    for (genvar l = 0; l < 2; l++) begin : g_rule
        `ALWAYS(g_rule, !(was && on && fast[l]) || {do_id[l], mode[l]} == rule_was[l])
    end
`endif

    // ------------------------------------------------------------------ time: microseconds at 60 MHz
    logic [15:0] us;
    logic [5:0]  part;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)             {us, part} <= '0;
        else if (part == 6'd59) {us, part} <= {us + 16'd1, 6'd0};
        else                    part <= part + 6'd1;
    `ALWAYS(a_time, now == us && pre == part && part < 6'd60)
    logic [7:0] speed;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       speed <= 8'd19;
        else if (baud_we) speed <= baud_d;
    `ALWAYS(a_speed, baud == speed)

    // ------------------------------------------------------------------ the buffers
    logic [1:0][4:0]  held, valid;
    logic [1:0]       owes, won, wrong;      // since the last frame: a byte was lost; the slot has won; there was a bad report
    logic [1:0][1:0]  objects;               // so many good reports, 2: or more
    logic [1:0][15:0] t_won, t_lost, t_object;
    logic             fixes, closed;         // from the line, below: SLOT begins, and with it the contents of the frame are fixed; they are, until it ends
    wire  [1:0]       wipe = {2{!live}} | clear | (bad & ~lead);     // a lane that does not lead keeps nothing that came before a bad word
    wire  [1:0]       gone = shed | {pop && src, pop && !src};       // the oldest byte leaves
    wire  [1:0]       comes = push & ~trip & ~miss;
    for (genvar l = 0; l < 2; l++) begin : g_lane
        wire [4:0] kept = works[l] ? held[l] - {3'd0, strip[l]} : (gone[l] && valid[l] == '0) ? 5'd0 : valid[l] - 5'(gone[l]);
        wire       told = fixes && src == 1'(l);
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) begin
                {held[l], valid[l], owes[l], won[l], wrong[l], objects[l]} <= '0;
                {t_won[l], t_lost[l], t_object[l]} <= '0;
            end else if (wipe[l])
                {held[l], valid[l], owes[l], won[l], wrong[l], objects[l]} <= '0;
            else begin
                valid[l]   <= works[l] ? kept - 5'(gone[l]) : kept;
                held[l]    <= works[l] ? kept - 5'(gone[l]) : (good[l] || bad[l] || trip[l]) ? kept : held[l] + 5'(comes[l]) - 5'(gone[l]);     // what nobody has called good goes
                owes[l]    <= shed[l] || miss[l] || (owes[l] && !told);
                won[l]     <= win[l] || (won[l] && !told);
                wrong[l]   <= bad[l] || (wrong[l] && !told);
                objects[l] <= told ? 2'(works[l]) : (works[l] && objects[l] != 2'd2) ? objects[l] + 2'd1 : objects[l];
                if (win[l])  t_won[l]  <= us;
                if (trip[l]) t_lost[l] <= us;
                if (works[l] && (told || objects[l] == 2'd0)) t_object[l] <= us;
            end
        `ALWAYS(a_held, 5'(wp[l] - rp[l]) == held[l] && 5'(cp[l] - rp[l]) == valid[l] && valid[l] <= held[l] && held[l] <= 5'd16)
        `ALWAYS(a_level, level[l] == held[l] - valid[l])
        `IF_THEN(a_room, live && comes[l], held[l] < 5'd16 || gone[l])                                           // never over a byte that is still there
        `IF_THEN(a_refuse, live && !wipe[l] && (shed[l] || miss[l]), push[l] && !trip[l])
        wire       sent = (fixes || closed) && src == 1'(l);                                                      // its bytes are on the line
        `IF_THEN(a_miss, live && !wipe[l], miss[l] == (push[l] && !trip[l] && (cut[l] || (sent && held[l] == 5'd16))))
        `IF_THEN(a_shed, live && !wipe[l], shed[l] == (push[l] && !trip[l] && !miss[l] && !sent && held[l] >= 5'd14))     // "if there are 14 in the ring already, a new one pushes out the oldest", then and only then
        `IF_THEN(a_marks, on, objects[l] <= 2'd2 && (!won[l] || objects[l] != 2'd0) && want[l] == (objects[l] != 2'd0) && merged[l] == (objects[l] == 2'd2) && first[l] == won[l] && lost[l] == owes[l] && errs[l] == wrong[l])
        `IF_THEN(a_before, on && !lead[l] && !drain[l], had[l] == (objects[l] != 2'd0) && !won[l])       // a lane that does not lead yet
        `IF_THEN(a_stamp, on && (want[l] || drain[l]), ts[l] == (drain[l] ? t_lost[l] : won[l] ? t_won[l] : t_object[l]))
        `IF_THEN(a_silent, !on, held[l] == '0 && !owes[l] && !won[l] && !wrong[l] && objects[l] == 2'd0)
        // Nothing that is good waits for ever: it is in the frame on the line, or it asks for the next one, and that begins in the clock behind this one.
        `IF_THEN(a_asks, on && !want[l], valid[l] == ((closed && src == 1'(l)) ? left : 5'd0))
        `IF_NEXT(a_begins, live && !busy && (drain[l] || (lead[l] && (objects[l] != 2'd0 || valid[l] != '0))), !on || busy)      // also if all its bytes are lost: that is worth a frame
        `IF_NEXT(a_order, live && !busy && drain[l] && (!drain[1-l] || leader != 1'(l)), !on || src == 1'(l))      // who has lost the lead comes before who has won it, and the first of two before the second
        // 3. a lane that has lost the lead is cleared only when nothing is left, neither a byte nor a debt
        `IF_THEN(a_all, live && drained[l], drain[l] && valid[l] == '0 && held[l] == '0 && !owes[l] && !wrong[l])
        `IF_THEN(a_drained, on && drain[l], held[l] == valid[l])         // what nobody has called good went with the lead
        logic part_;                         // the rest of an object whose beginning was refused is refused, too: else its CRC would be taken for data
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) part_ <= 1'b0;
            else part_ <= !wipe[l] && !(good[l] || bad[l]) && (part_ || miss[l]);
        // "An object may have 14 bytes, with its CRC": as long as no frame of its lane is on the line with its contents fixed, all bytes of such an object are there
        logic [4:0] came;                    // bytes of this object so far; it stops at 31
        logic       beside;                  // one of them came beside such a frame, where 16 is the limit for both together
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n)                                            {came, beside} <= '0;
            else if (wipe[l] || good[l] || bad[l] || trip[l])      {came, beside} <= '0;
            else if (push[l]) begin
                beside <= beside || sent;
                if (came != 5'd31) came <= came + 5'd1;
            end
        `IF_THEN(a_part_of, on && !drain[l], (!part_ || beside) && level[l] <= came)
        `IF_THEN(a_whole_14, on && !drain[l] && !beside, level[l] == came || (came > 5'd14 && level[l] >= 5'd14))
        `IF_THEN(a_out_14, live && works[l] && !beside && came <= 5'd14, 5'(kept - valid[l]) == came - {3'd0, strip[l]})       // and the report calls all of them good but the CRC
        `IF_THEN(a_cut, on, cut[l] == part_ && (!part_ || !live || !push[l] || trip[l] || miss[l]))
    end

    // ------------------------------------------------------------------ 2. any one byte on its way
    logic       pick, pick_l, follow, who, fine;
    any_value u_pick (.Y(pick));
    any_value u_lane (.Y(pick_l));
    logic [7:0] val;
    logic [4:0] ahead;                       // so many bytes leave before it
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {follow, who, fine, val, ahead} <= '0;
        else if (!follow) begin
            if (pick && live && comes[pick_l] && !wipe[pick_l]) {follow, who, fine, val, ahead} <= {1'b1, pick_l, 1'b0, push_d[pick_l], held[pick_l] - 5'(gone[pick_l])};
        end else if (wipe[who] || (gone[who] && ahead == '0)) follow <= 1'b0;
        else begin
            if (works[who]) begin
                if (ahead >= held[who] - {3'd0, strip[who]}) follow <= 1'b0;         // it was part of the CRC
                fine <= 1'b1;
            end else if ((good[who] || bad[who] || trip[who]) && !fine) follow <= 1'b0;
            ahead <= ahead - 5'(gone[who]);
        end
    wire [4:0] at_ = rp[who] + ahead;
    `IF_THEN(a_kept, follow, ahead < held[who] && (who ? mem1[at_[3:0]] : mem0[at_[3:0]]) == val && fine == (ahead < valid[who]))
    `IF_THEN(a_byte, live && follow && pop && src == who && ahead == '0, data == val && fine)
    `IF_THEN(a_good, live && pop, valid[src] != '0)
    // "What it received before it won is sent, up to 14 bytes": a byte is pushed out only by the 14th one behind it, or a later one.
    logic [4:0] later;                       // so many bytes of its lane came behind it; it stops at 31
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       later <= '0;
        else if (!follow) later <= '0;
        else if (push[who] && !trip[who] && later != 5'd31) later <= later + 5'd1;
    `IF_THEN(a_later, follow, 5'(held[who] - 5'd1 - ahead) <= later)
    `IF_THEN(a_last_14, live && follow && shed[who] && ahead == '0, push[who] && later >= 5'd13)

    // How long a good byte waits, once its lane leads or has led, until it goes on the line or is pushed out with a debt that flag 3 tells: no more than MOST bits of the line.  At worst its own lane, or the other
    // one, has just fixed a frame of 25 bytes without it; the other lane then sends its last frame, 25 more; and then its own frame has 8 bytes of header and 15 of payload in front of it.  A frame is fixed when 3 of its bytes are gone.
    // a_begins and a_goes_on say that between two frames the line rests for two clocks, one until the frame begins and one until its first bit, so this is a time: MOST * (baud + 1) clocks and two for each frame.
    localparam int MOST = 250 - 30 + 250 + 230;
    logic [9:0] waited;
    wire        waits = follow && fine && live && (lead[who] || drain[who]);
    wire        bit_over = byte_on && tick == speed;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)      waited <= '0;
        else if (!waits) waited <= '0;
        else             waited <= waited + 10'(bit_over);
    // what is still to come, in whole bits of the line.  A frame that is not fixed yet, of its own lane, will have the byte in it
    wire [9:0] rest_of = busy ? ((count > 5'd4 || closed) ? 10'd90 + 10'(len) * 10'd10 : 10'd250) - 10'(sent_bits) : 10'd0;
    wire       in_it   = busy && src == who && (!closed || ahead < left);           // the frame on the line takes it along
    wire       other_first = drain[!who] && !(busy && src == !who && (!closed || marks_then[1])) && (lead[who] || leader == who);       // its last frame is still to come, and is not the one on the line
    wire [9:0] place_in = 10'd80 + 10'(closed && in_it ? 5'(len - left) + ahead : 5'd15) * 10'd10;
    wire [9:0] to_come = in_it ? place_in - 10'(sent_bits) : rest_of + (other_first ? 10'd250 : 10'd0) + 10'd230;
    `IF_THEN(a_patience, waits, 11'(waited) + 11'(to_come) <= 11'(MOST))
    `IF_THEN(a_soon, waits, waited <= 10'(MOST))

    // ------------------------------------------------------------------ 1. the frames
    logic       byte_on;                     // a byte is on the line
    logic [7:0] cur, tick;
    logic [3:0] place;                       // 0 start bit, 1 to 8 the byte, lowest bit first, 9 stop bit
    logic [4:0] count, len;                  // bytes of this frame so far; LEN
    logic [7:0] sum;
    wire        over = byte_on && place == 4'd9 && tick == speed;
    function automatic logic [7:0] divide(input logic [7:0] c, input logic [7:0] b);       // CRC-8 by the textbook: x^8 + x^2 + x + 1, one bit after the other, highest first
        divide = c;
        for (int i = 7; i >= 0; i--)
            divide = (divide[7] ^ b[i]) ? {divide[6:0], 1'b0} ^ 8'h07 : {divide[6:0], 1'b0};
    endfunction
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     {byte_on, cur, tick, place, count, len, sum} <= '0;
        else if (!live) {byte_on, count} <= '0;
        else if (go)    {byte_on, count, sum} <= '0;
        else if (load) begin
            {byte_on, cur, tick, place} <= {1'b1, data, 8'd0, 4'd0};
            count <= count + 5'd1;
            if (count >= 5'd2) sum <= divide(sum, data);
            if (count == 5'd3) len <= valid[src];
        end else if (byte_on) begin
            tick <= tick + 8'd1;
            if (tick == speed) {place, tick} <= {place + 4'd1, 8'd0};
            if (over) byte_on <= 1'b0;
        end
    wire last = count == 5'd8 + len;
    `ALWAYS(a_len, len <= 5'd16)                                                           // also that of the frame before, so 9 + LEN never wraps; and what a receiver may rely on
    // What the RTL calls fix, fixed, pop and drained, told from the bytes on the line.  All that the buffers do depends on these four, so the RTL must not be asked for them.
    assign fixes  = live && over && count == 5'd3;
    assign closed = byte_on && count >= 5'd4;
    `IF_THEN(a_fixes, live, fix == fixes)
    `IF_THEN(a_closed, on, fixed == closed)
    `IF_THEN(a_pops, live, pop == (over && count >= 5'd8 && count < 5'd8 + len))                    // a byte leaves its buffer when it goes on the line, and at no other time
    `IF_THEN(a_drains, live, drained == ({2{over && count == 5'd9 + len && marks_then[1]}} & {src, !src}))     // the end of the last frame, and then always
    `ALWAYS(a_tx, tx == (!byte_on || place == 4'd9 || (place != 4'd0 && cur[3'(place - 4'd1)])))
    `IF_THEN(a_joined, live && load, count == 5'd0 ? !byte_on : over)                      // no byte is cut off, and there is no gap
    `IF_THEN(a_on, live && over, load || done)
    `IF_THEN(a_end, live && done, over && count == 5'd9 + len)                             // 8 + LEN + 1 bytes
    `IF_THEN(a_alone, live && go, !busy && !byte_on)
    // How long a frame takes: (9 + LEN) bytes of ten bits of baud + 1 clocks each, neither less nor more.  So whatever waits for the line, the last frame of a lane, and with it the restart of
    // its thread, waits for a known time.  In bits, because a product with the speed is hard for a solver; a_shift and a_speed say how long a bit is.
    logic [8:0] sent_bits;                   // whole ones of this frame
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                               sent_bits <= '0;
        else if (!live || go)                     sent_bits <= '0;
        else if (byte_on && tick == speed)        sent_bits <= sent_bits + 9'd1;
    `IF_THEN(a_length, on && busy, byte_on ? sent_bits == 9'(count) * 9'd10 - 9'd10 + 9'(place) : sent_bits == 9'd0 && count == 5'd0)
    `IF_THEN(a_ends, live && done, sent_bits == 9'd89 + 9'(len) * 9'd10)                   // the last clock of the last bit
    `IF_THEN(a_goes_on, live && busy, byte_on || load)                                     // it never stands still: the first byte comes at once
    `IF_NEXT(a_rests, !live, tx)                                                           // "If the race ends, a frame that is being sent breaks off", and the line is at rest in the next clock
    logic [7:0] should;
    wire  [7:0] marks = {mode[src], wrong[src], objects[src] == 2'd2, owes[src], src, drain[src], won[src]};
    logic [7:0]  marks_then;                 // when SLOT begins
    logic [15:0] stamp_then;
    always_ff @(posedge clk) if (load && count == 5'd3) {marks_then, stamp_then} <= {marks, drain[src] ? t_lost[src] : won[src] ? t_won[src] : t_object[src]};
    always_comb
        case (count)
            5'd0:    should = 8'hAA;
            5'd1:    should = 8'h55;
            5'd2:    should = do_id[src];
            5'd3:    should = {5'd0, slot[src]};
            5'd4:    should = marks_then;
            5'd5:    should = stamp_then[7:0];
            5'd6:    should = stamp_then[15:8];
            5'd7:    should = {3'd0, len};
            default: should = last ? sum : data;                                           // the payload: a_byte
        endcase
    `IF_THEN(a_frame, live && load, data == should)
    `IF_THEN(a_payload, live && load, pop == (count >= 5'd8 && !last) && fix == (count == 5'd3))
    `IF_THEN(a_whose, on && busy, lead[src] || drain[src])                                 // only a lane that leads, or has led and is not yet done, is ever sent
    // the registers of the RTL, which makes all this inductive
    `IF_THEN(a_idx, on && busy, (idx < 4'd8 ? count == {1'b0, idx} : idx == 4'd8 ? count == 5'd8 + len - left && left <= len : count == 5'd9 + len && left == '0) && idx <= 4'd9
                                && (idx < 4'd4 || len <= 5'd16) && (idx < 4'd4 || idx > 4'd7 || left == len) && crc == sum)
    `IF_THEN(a_flags, on && busy && idx >= 4'd4, flags == marks_then[5:0] && mode[src] == marks_then[7:6] && stamp == stamp_then && left <= valid[src])
    `IF_THEN(a_final, on && busy && idx >= 4'd4 && flags[1], drain[src] && valid[src] == left && held[src] == left && !owes[src] && !wrong[src])
    `ALWAYS(a_busy, (busy || !byte_on) && (!on || !busy || byte_on == (idx != 4'd0)) && (on || !byte_on))
    `IF_THEN(a_reason, on && busy && idx < 4'd4, want[src] || drain[src])               // no frame without something to say
    `IF_THEN(a_first, on && busy && idx == 4'd0, bits == '0 && div == '0 && sh[0])
    `IF_THEN(a_shift, on && busy && byte_on, bits == 4'd9 - place && place <= 4'd9 && div == speed - tick && tick <= speed)
    for (genvar i = 0; i < 9; i++) begin : g_sh
        `IF_THEN(a_sh, on && byte_on && 5'(place) + 5'(i) <= 5'd9, sh[i] == ((5'(place) + 5'(i) == 5'd9) || (5'(place) + 5'(i) != 5'd0 && cur[3'(5'(place) + 5'(i) - 5'd1)])))
    end
    `IF_THEN(a_rest, !byte_on, sh[0])

    // A whole frame has 90 bits and more.  For the covers, and only for them: one clock per bit, a race from the third clock on, and everything that happens to the buffers happens early.
    // The proofs know nothing of it: there every speed and every end of a race is allowed.  `stream_any` has covers without it, which show that these are not empty either.
`ifdef WITNESS
    logic [6:0] age = 7'd0;
    always_ff @(posedge clk) age <= age + 7'(!(&age));
    always_comb assume (rst_n == started && baud_we == (age == 7'd1) && baud_d == 8'd0 && on == (age > 7'd2) && !off && (age < 7'd50 || (push | good | bad | win | trip) == 2'b00) && (age < 7'd24 || push[1] == 1'b0));
    `REACH(c_sent, live && follow && pop && src == who && ahead == 5'd1 && val == 8'hA5)
    `REACH(c_told, live && load && count == 5'd4 && data[3] && data[0])
    `REACH(c_strip, live && follow && works[who] && strip[who] == 2'd2 && ahead == held[who] - 5'd2 && held[who] == 5'd4)
    `REACH(c_taken, live && follow && fine && gone[who] && shed[who])
    `REACH(c_last, live && drained[1] && len == 5'd2)
    `REACH(c_waited, waits && pop && src == who && ahead == '0 && waited == 10'd80)                  // it was there before its frame began, and the whole header went first
    `REACH(c_miss, live && miss[0] && lead[0] && !cut[0])
    `REACH(c_both, live && drain[0] && lead[1] && go && !src && valid[1] != '0)
`else
    `REACH(c_slow, live && byte_on && speed == 8'd19 && place == 4'd1)
    `REACH(c_off, on && off && byte_on && place == 4'd4 && valid[0] != '0)
`endif
endmodule

bind do_stream stream_props u_stream_props (
    .wp({g_ring[1].wp, g_ring[0].wp}), .cp({g_ring[1].cp, g_ring[0].cp}), .rp({g_ring[1].rp, g_ring[0].rp}), .shed({g_ring[1].shed, g_ring[0].shed}),
    .miss({g_ring[1].miss, g_ring[0].miss}), .had({u_contract.g[1].had, u_contract.g[0].had}), .mem0(g_ring[0].mem), .mem1(g_ring[1].mem), .*);

`default_nettype wire
