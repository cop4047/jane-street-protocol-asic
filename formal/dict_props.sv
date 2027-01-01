// rule_dict: a word that was written is read, by both lanes, until it is written again; and what a receiver reads instead of the words, from the table in docs/ISA.md, section 7.
// One word, any, is followed.  It is every word at once, because the solver chooses.
`default_nettype none
`include "sva.svh"

module dict_props (
    input wire             clk, rst_n, install, flip,
    input wire [1:0][2:0]  slot,
    input wire [1:0]       we,
    input wire [1:0][3:0]  a,
    input wire [1:0][15:0] wd, q,
    input wire [1:0][63:0] rule,
    input wire [7:0]       valid, unit_n,
    input wire [15:0]      unit_d,
    input wire [11:0]      line,
    input wire [511:0]     mem
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    function automatic int places(input logic [15:0] p);                      // so many places behind a wrong bit another one makes up for it
        logic [15:0] c;
        c = p;
        places = 1;
        while (c != 16'd1 && places < 65536) begin
            c = (c >> 1) ^ (c[0] ? p : 16'd0);
            places++;
        end
    endfunction
    function automatic int turns(input logic [15:0] p, from, input logic b);  // so many equal bits, each of them b, take the register from `from` to `from` again
        logic [15:0] c;
        c = (from >> 1) ^ ((from[0] ^ b) ? p : 16'd0);
        turns = 1;
        while (c != from && turns < 65536) begin
            c = (c >> 1) ^ ((c[0] ^ b) ? p : 16'd0);
            turns++;
        end
    endfunction
    // Bits that are too many or too few at an end of a frame, g_ends below: they depend on the tables of docs/ISA.md alone, so they are counted once, while the proof is built.
    for (genvar p = 0; p < 4; p++) begin : g_turns
        localparam logic [15:0] P = p == 0 ? 16'h0014 : p == 1 ? 16'h00E0 : p == 2 ? 16'h4CD1 : 16'h8408, O = p == 0 ? 16'h001F : p == 1 ? 16'h00FF : p == 2 ? 16'h7FFF : 16'hFFFF;
        localparam logic [15:0] L = p == 0 ? 16'h0006 : p == 1 ? 16'h00CF : p == 2 ? 16'h300B : 16'hF0B8;
        localparam int ONES_0 = turns(P, O, 1'b0), ONES_1 = turns(P, O, 1'b1), LEFT_0 = turns(P, L, 1'b0), LEFT_1 = turns(P, L, 1'b1), NONE_1 = turns(P, 16'd0, 1'b1);
    end

    logic [4:0]  pick, who;                  // slot and word
    any_value #(.WIDTH(5)) u_pick (.Y(pick));
    always_ff @(posedge clk) if (!started) who <= pick;
    logic [15:0] word;
    wire  [1:0]  hits = {we[1] && {slot[1], a[1][1:0]} == who && !we[0], we[0] && {slot[0], a[0][1:0]} == who};       // "If both threads write a word in the same clock, thread 0 wins"
    wire         clocked = line[9:8] == 2'd1;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) word <= '0;              // "Reset clears the dictionary"
        else if (install && who[4:2] == 3'd7)
            case (who[1:0])                  // slot 7: "whose DO_ID stays", words of 8 bits, no CRC; clocked: highest bit first, and never inverted
                2'd0:    word <= unit_d;
                2'd1:    word <= {hits[0] ? wd[0][15:8] : hits[1] ? wd[1][15:8] : word[15:8], unit_n};
                2'd2:    word <= {4'd8, line};
                default: word <= {flip && !clocked, 1'b0, clocked, 13'd0};
            endcase
        else if (hits[0]) word <= wd[0];
        else if (hits[1]) word <= wd[1];
    `IF_THEN(a_mem, started, mem[{who, 4'd0} +: 16] == word)
    `IF_THEN(a_valid, started && who[1:0] == 2'd0, valid[who[4:2]] == (word != 16'd0))
    for (genvar l = 0; l < 2; l++) begin : g
        `IF_THEN(a_rule, started && slot[l] == who[4:2], rule[l][{who[1:0], 4'd0} +: 16] == word)
        `IF_THEN(a_read, started && {1'b0, slot[l], a[l]} == {1'b0, who[4:2], 2'b00, who[1:0]}, q[l] == word)
        // a_rule holds for every word, so what follows can start from the rule
        wire [15:0] head = rule[l][47:32], frame = rule[l][63:48];
        wire        crc = frame[12], msb = frame[13], hard = head[9:8] == 2'd1;
        wire [4:0]  bits = head[15:12] == 4'd0 ? 5'd16 : {1'b0, head[15:12]};
        logic [15:0] poly, ones, left;       // as in section 6, "CRC hunter"
        always_comb
            case (frame[11:10])
                2'd0:    {poly, ones, left} = {16'h0014, 16'h001F, 16'h0006};
                2'd1:    {poly, ones, left} = {16'h00E0, 16'h00FF, 16'h00CF};
                2'd2:    {poly, ones, left} = {16'h4CD1, 16'h7FFF, 16'h300B};
                default: {poly, ones, left} = {16'h8408, 16'hFFFF, 16'hF0B8};
            endcase
        logic [15:0] cfg;                    // section 2: 13 DPLL, 12:11 line code, 10 RESYNC, 7:6 CRC over received bits, 5 RXMSB, 3:0 the data pin, ui0
        always_comb begin
            cfg = '0;
            cfg[13]    = !hard;
            cfg[12:11] = head[11:10];
            cfg[10]    = head[11:10] != 2'd0;
            cfg[7:6]   = crc ? 2'd2 : 2'd0;
            cfg[5]     = msb;
        end
        `IF_THEN(a_cfg, a[l] == 4'd4, q[l] == cfg)
        `IF_THEN(a_poly, a[l] == 4'd5, q[l] == (crc ? poly : 16'd0))
        `IF_THEN(a_init, a[l] == 4'd6, q[l] == ((crc && frame[9]) ? ones : 16'd0))
        `IF_THEN(a_left, a[l] == 4'd7, q[l] == ((crc && frame[8]) ? left : 16'd0))
        `IF_THEN(a_len, a[l] == 4'd8, q[l] == 16'(bits))
        `IF_THEN(a_shift, a[l] == 4'd9, q[l] == (msb ? 16'd0 : 16'd16 - 16'(bits)))
        `IF_THEN(a_n, a[l] == 4'd10, q[l] == {8'd0, rule[l][23:16]})
        // the same rule for a sender, section 8
        logic [15:0] t_cfg;                  // 13 DPLL, always; 12:11 line code; 9 CRCINV; 7:6 CRC over sent bits; 4 TXMSB; and bit 5, which is RXMSB in cfg, says that the rule is clocked
        always_comb begin
            t_cfg = '0;
            t_cfg[13]    = 1'b1;
            t_cfg[12:11] = head[11:10];
            t_cfg[9]     = crc && frame[8];  // "in" of the hypothesis: the CRC is sent inverted
            t_cfg[7:6]   = crc ? 2'd1 : 2'd0;
            t_cfg[5]     = hard;
            t_cfg[4]     = msb;
        end
        logic [4:0] width;                   // of the CRC
        always_comb
            case (frame[11:10])
                2'd0:    width = 5'd5;
                2'd1:    width = 5'd8;
                2'd2:    width = 5'd15;
                default: width = 5'd16;
            endcase
        `IF_THEN(a_t_cfg, a[l] == 4'd11, q[l] == t_cfg)
        `IF_THEN(a_t_shift, a[l] == 4'd12, q[l] == (msb ? 16'd16 - 16'(bits) : 16'd0))
        `IF_THEN(a_t_crc, a[l] == 4'd13, q[l] == (crc ? 16'(width) : 16'd0))
        // What the numbers are for: a word that a sender shifts up by t_shift and sends in r_len steps, highest or lowest bit first, is the same word when a receiver has taken it in and shifted
        // it down by r_shift, for every rule and every word.  The programs do just that (osr, isr: docs/ISA.md, section 2).  With the values from above, which q has.
        logic [15:0] osr, isr, some;
        any_value #(.WIDTH(16)) u_some (.Y(some));
        wire  [15:0] sent = some & (16'hFFFF >> (5'd16 - bits));
        always_comb begin
            osr = msb ? sent << (5'd16 - bits) : sent;
            isr = '0;
            for (int i = 0; i < 16; i++)
                if (5'(i) < bits) begin
                    isr = msb ? {isr[14:0], osr[15]} : {osr[0], isr[15:1]};
                    osr = msb ? {osr[14:0], 1'b0} : {1'b0, osr[15:1]};
                end
        end
        `ALWAYS(a_there_and_back, (msb ? isr : isr >> (5'd16 - bits)) == sent)
        // And the CRC.  A sender with `CRC_TX` has any value in its register when the message is over, and sends the `width` bits of it, inverted if t_cfg says so.  A receiver whose register had the
        // same value then takes them in, and what it is left with has to be `left`, that is r_left, for any message: so the numbers of the two tables belong together, and not only each to its table.
        // The step is that of docs/ISA.md, section 2: one down, and `poly` if the lowest bit and the new one differ.
        logic [15:0] any_crc;
        any_value #(.WIDTH(16)) u_crc (.Y(any_crc));
        for (genvar p = 0; p < 4; p++) begin : g_crc       // one for each polynomial, else the solver has to multiply by one that it does not know
            localparam int          W = p == 0 ? 5 : p == 1 ? 8 : p == 2 ? 15 : 16;
            localparam logic [15:0] P = p == 0 ? 16'h0014 : p == 1 ? 16'h00E0 : p == 2 ? 16'h4CD1 : 16'h8408;
            logic [15:0] tail, rest_;
            logic        wire_bit;
            always_comb begin
                tail     = any_crc & 16'((17'd1 << W) - 17'd1);          // no register has more bits than its polynomial
                rest_    = tail;
                wire_bit = 1'b0;
                for (int i = 0; i < W; i++) begin
                    wire_bit = tail[0] ^ t_cfg[9];
                    tail     = tail >> 1;
                    rest_    = (rest_ >> 1) ^ ((rest_[0] ^ wire_bit) ? P : 16'd0);
                end
            end
            `IF_THEN(a_residue, crc && frame[11:10] == 2'(p), poly == P && width == 5'(W) && rest_ == (frame[8] ? left : 16'd0))
        end
        // What a CRC of a rule is worth on the line.  Two frames that differ leave two registers, and because the step is linear (a_linear), their difference goes its own way: it takes a step for each bit, with the bits in which
        // the frames differ.  A burst, wrong bits that are all within `width` bits in a row, makes a difference that is not 0 (a_burst), and right bits never make it 0 again, however many follow (a_stays).
        // So no receiver that works by such a rule takes a frame with one wrong bit or one burst for a good one, for a message of ANY length.  The step from one bit to all of them is made here by
        // hand, and that the threads take this step is in event_props.sv.  The polynomial is the one that the slot gives: a_poly.  Wrong bits that move the end of the frame are another matter.
        logic [15:0] differs, burst_any;
        any_value #(.WIDTH(16)) u_differs (.Y(differs));
        any_value #(.WIDTH(16)) u_burst (.Y(burst_any));
        wire  [15:0] burst = burst_any & ones, apart = differs & ones;
        logic [15:0] gap_;
        always_comb begin
            gap_ = '0;
            for (int i = 0; i < 16; i++)
                if (5'(i) < width) gap_ = (gap_ >> 1) ^ ((gap_[0] ^ burst[i]) ? poly : 16'd0);
        end
        logic [15:0] one_, two_;
        logic        one_bit, two_bit;
        any_value #(.WIDTH(34)) u_two (.Y({one_, two_, one_bit, two_bit}));
        `ALWAYS(a_linear, (((one_ ^ two_) >> 1) ^ ((one_[0] ^ two_[0] ^ one_bit ^ two_bit) ? poly : 16'd0)) == (((one_ >> 1) ^ ((one_[0] ^ one_bit) ? poly : 16'd0)) ^ ((two_ >> 1) ^ ((two_[0] ^ two_bit) ? poly : 16'd0))))
        `IF_THEN(a_burst, burst != 16'd0, gap_ != 16'd0)
        `IF_THEN(a_stays, apart != 16'd0, ((apart >> 1) ^ (apart[0] ? poly : 16'd0)) != 16'd0)
        // And what gets past a CRC.  Behind damage of any kind and length there is a difference, `apart`.  Of all 2^width ways in which the last `width` bits of a frame can be wrong, or right, exactly one makes 0 of it: each bit that
        // it needs is the lowest one of the register in its turn (a_gets_past), and every other one leaves something (a_no_other).  So bits that have nothing to do with the rule look like a good frame once in 32, 256, 32,768 or
        // 65,536 times and not more often, if all endings are equally likely; and a burst that is one bit longer than the CRC, whose first bit is wrong, gets past in one of its 2^width forms.
        for (genvar p = 0; p < 4; p++) begin : g_past
            localparam int          W = p == 0 ? 5 : p == 1 ? 8 : p == 2 ? 15 : 16;
            localparam logic [15:0] P = p == 0 ? 16'h0014 : p == 1 ? 16'h00E0 : p == 2 ? 16'h4CD1 : 16'h8408;
            logic [15:0] need, past_, any_;
            always_comb begin
                need  = '0;
                past_ = apart & 16'((17'd1 << W) - 17'd1);
                any_  = past_;
                for (int i = 0; i < W; i++) begin
                    need[i] = past_[0];
                    past_   = (past_ >> 1) ^ ((past_[0] ^ need[i]) ? P : 16'd0);
                    any_    = (any_ >> 1) ^ ((any_[0] ^ burst[i]) ? P : 16'd0);
                end
            end
            `IF_THEN(a_gets_past, frame[11:10] == 2'(p), poly == P && width == 5'(W) && past_ == 16'd0)
            `IF_THEN(a_no_other, frame[11:10] == 2'(p), (any_ == 16'd0) == (burst == need))
        end
        `ALWAYS(a_width, ones == 16'((17'd1 << width) - 17'd1) && poly[width - 5'd1] && (poly & ~ones) == 16'd0)        // the highest power of the polynomial is where the CRC ends
        // Two more kinds of damage, for the same difference.  An odd number of wrong bits, wherever they are: with a polynomial that x + 1 divides, a step adds its bit to the parity of the difference (a_odd), so behind an odd
        // number of them it is not 0.  The CRC-5 is the one that does not have that.  Two wrong bits: the first one leaves `poly`, and the second one makes it 0 only where the right bits between them have made a 1 of it
        // (a_cancel).  How long that takes is a property of the polynomial alone, and is counted in g_two while the proof is built.
        logic wrong;
        any_value u_wrong (.Y(wrong));
        wire [15:0] apart_n = (apart >> 1) ^ ((apart[0] ^ wrong) ? poly : 16'd0);
        `IF_THEN(a_odd, frame[11:10] != 2'd0, ^apart_n == ^apart ^ wrong)
        `IF_THEN(a_cancel, wrong, (apart_n == 16'd0) == (apart == 16'd1))
        for (genvar p = 0; p < 4; p++) begin : g_two
            localparam int          BITS = p == 0 ? 31 : p == 1 ? 127 : p == 2 ? 127 : 32767;      // two wrong bits that are fewer places apart are always found
            localparam logic [15:0] P    = p == 0 ? 16'h0014 : p == 1 ? 16'h00E0 : p == 2 ? 16'h4CD1 : 16'h8408;
            localparam int          SAME = places(P);
            `IF_THEN(a_two, frame[11:10] == 2'(p), poly == P && SAME == BITS)
        end
        // The damage that is left out above: the receiver begins too early or too late, or ends so, and the bits that it has too many or too few are all equal, as on a line that rests or hangs.  In front of the message they take the
        // register away from its first value, and because the step is linear, what follows cannot make up for it.  Behind a good frame they take it away from `left`.  So nobody notices so many of them, and only then, as bring the register
        // back to where it was.  From 0 a bit 0 leads to 0, at once: a rule whose CRC begins with zeros never notices zeros in front (a_front), and one whose CRC is sent as it is never notices zeros behind it (a_behind).  In all other cases
        // it takes at least 31, 127, 127 or 32,767 bits (CRC-5, 8, 15, 16), and for ones 31, 254, 254 or 65,534.
        wire  [15:0] begins = (crc && frame[9]) ? ones : 16'd0, ends = (crc && frame[8]) ? left : 16'd0;        // r_init and r_left: a_init, a_left
        `IF_THEN(a_front, crc, (((begins >> 1) ^ (begins[0] ? poly : 16'd0)) == begins) == !frame[9])
        `IF_THEN(a_behind, crc, (((ends >> 1) ^ (ends[0] ? poly : 16'd0)) == ends) == !frame[8])
        for (genvar p = 0; p < 4; p++) begin : g_ends
            localparam int          ZEROS = p == 0 ? 31 : p == 3 ? 32767 : 127, MARKS = p == 0 ? 31 : p == 3 ? 65534 : 254;
            localparam logic [15:0] P = p == 0 ? 16'h0014 : p == 1 ? 16'h00E0 : p == 2 ? 16'h4CD1 : 16'h8408;
            `IF_THEN(a_ends, crc && frame[11:10] == 2'(p), poly == P && ones == g_turns[p].O && left == g_turns[p].L && g_turns[p].ONES_0 == ZEROS && g_turns[p].LEFT_0 == ZEROS
                                                           && g_turns[p].ONES_1 == MARKS && g_turns[p].LEFT_1 == MARKS && g_turns[p].NONE_1 == MARKS)
        end
        `IF_THEN(a_none, a[l] > 4'd13, q[l] == 16'd0)
    end
    `REACH(c_both, word == 16'h1234 && we == 2'b11 && slot[0] != slot[1])
    `REACH(c_sender, a[0] == 4'd11 && q[0] == 16'h3250 && a[1] == 4'd13 && q[1] == 16'd15)
    `REACH(c_learned, $past(install && !flip) && install && flip && !clocked && who == 5'd31)
endmodule

bind rule_dict dict_props u_dict_props (.*);

`default_nettype wire
