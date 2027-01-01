// rule_dict: two rules of one protocol, both tried at once.  Can one frame be good by both of them?  docs/ISA.md, section 7.
//
// dict_props.sv says what the CRC of one rule is worth.  A race has two.  Who does not know whether the data are inverted, whether the CRC begins with ones, or whether it is sent inverted, writes several rules with the same polynomial that
// differ in nothing but that, and the race has to find the right one.  Both receivers read the same line.  Because the step of a CRC is linear, the difference of their two registers does not depend on the data, only on how many bits
// have come.  So a length of a frame either tells two such rules apart, always, or it never does.
//
// For frames of whole bytes up to 16, the most that an object can have, with a message in front of the CRC: rules that differ in one of the three or in two are always told apart.  Rules that differ in all three are, but for one length: 9 bytes
// with a CRC-5, 2 with a CRC-8, 4 with a CRC-16, with their CRC, and none with a CRC-15.  A frame of that length that is good by one of them is good by the other (a_never), so no number of them helps.
//
// The receivers take `r_poly`, `r_init` and `r_left` from the dictionary, each from the slot of its lane, and go on in any clock that the solver chooses, with any data.
`default_nettype none
`include "sva.svh"

module apart_props (
    input wire             clk, rst_n, install,
    input wire [1:0]       we,
    input wire [1:0][2:0]  slot,
    input wire [1:0][3:0]  a,
    input wire [1:0][15:0] q,
    input wire [1:0][63:0] rule
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    // a race: "Writes are ignored during a race", and a receiver keeps its slot.  Any two slots with any rules, which were written before
    logic            any_race, race, was;
    logic [1:0][2:0] slot_was;
    any_value u_race (.Y(any_race));
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) race <= 1'b0;
        else        race <= race || any_race;
    always_ff @(posedge clk) {was, slot_was} <= {rst_n && race, slot};
    always_comb assume (!race || (we == 2'b00 && !install));
    always_comb assume (!(was && rst_n) || slot == slot_was);

    // ------------------------------------------------------------------ two receivers
    logic             any_go, any_bit, line;
    any_value u_go (.Y(any_go));
    any_value u_bit (.Y(any_bit));
    any_value u_line (.Y(line));
    logic [1:0][2:0]  have;                  // r_poly, r_init, r_left are read
    logic [1:0][15:0] poly, init, left, crc;
    logic             runs;
    logic [7:0]       n;                     // bits of this frame so far
    wire  [1:0]       inverted = {rule[1][63], rule[0][63]};
    wire              begins = race && any_go && &have;
    wire              takes  = race && runs && !begins && any_bit && n != 8'd128;
    for (genvar l = 0; l < 2; l++) begin : g
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) {have[l], poly[l], init[l], left[l], crc[l]} <= '0;
            else if (race) begin
                if (a[l] == 4'd5) {have[l][0], poly[l]} <= {1'b1, q[l]};
                if (a[l] == 4'd6) {have[l][1], init[l]} <= {1'b1, q[l]};
                if (a[l] == 4'd7) {have[l][2], left[l]} <= {1'b1, q[l]};
                if (begins)     crc[l] <= init[l];
                else if (takes) crc[l] <= (crc[l] >> 1) ^ ((crc[l][0] ^ line ^ inverted[l]) ? poly[l] : 16'd0);       // docs/ISA.md, section 2
            end
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)      {runs, n} <= '0;
        else if (begins) {runs, n} <= {1'b1, 8'd0};
        else if (takes)  n <= n + 8'd1;

    // ------------------------------------------------------------------ what is different
    wire       alike = rule[0][60] && rule[1][60] && rule[0][59:58] == rule[1][59:58];                 // both have a CRC, of the same polynomial
    wire [1:0] kind  = rule[0][59:58];
    wire       d_line = rule[0][63] ^ rule[1][63], d_ones = rule[0][57] ^ rule[1][57], d_inv = rule[0][56] ^ rule[1][56];
    wire [4:0] width = kind == 2'd0 ? 5'd5 : kind == 2'd1 ? 5'd8 : kind == 2'd2 ? 5'd15 : 5'd16;
    wire       judges = race && runs && alike && (d_line || d_ones || d_inv) && n > 8'(width);          // "only if there are more than those of the CRC"
    wire       both   = crc[0] == left[0] && crc[1] == left[1];
    wire       blind  = d_line && d_ones && d_inv && ((kind == 2'd0 && n == 8'd72) || (kind == 2'd1 && n == 8'd16) || (kind == 2'd3 && n == 8'd32));
`ifdef APART_ALL
    `IF_THEN(a_apart, judges && n[2:0] == 3'd0, !both)
`else
    `IF_THEN(a_apart, judges && n[2:0] == 3'd0 && !blind, !both)
    `IF_THEN(a_never, judges && blind, (crc[0] == left[0]) == (crc[1] == left[1]))
    // the same for any number of bits up to 128: words need not have 8.  With a CRC-8, 15 or 16 two differences at most are always told apart there, too; a CRC-5 is not that good
    `IF_THEN(a_any_length, judges && kind != 2'd0 && !(d_line && d_ones && d_inv), !both)
    // why
    `IF_THEN(i_n, started, n <= 8'd128 && (!runs || (race && &have)))
    for (genvar l = 0; l < 2; l++) begin : g_read
        wire [15:0] ones = rule[l][59:58] == 2'd0 ? 16'h001F : rule[l][59:58] == 2'd1 ? 16'h00FF : rule[l][59:58] == 2'd2 ? 16'h7FFF : 16'hFFFF;
        wire [15:0] good = rule[l][59:58] == 2'd0 ? 16'h0006 : rule[l][59:58] == 2'd1 ? 16'h00CF : rule[l][59:58] == 2'd2 ? 16'h300B : 16'hF0B8;
        wire [15:0] taps = rule[l][59:58] == 2'd0 ? 16'h0014 : rule[l][59:58] == 2'd1 ? 16'h00E0 : rule[l][59:58] == 2'd2 ? 16'h4CD1 : 16'h8408;
        `IF_THEN(i_have, !race, have[l] == 3'd0 && !runs)
        `IF_THEN(i_poly, rule[l][60] && have[l][0], poly[l] == taps)
        `IF_THEN(i_init, rule[l][60] && have[l][1], init[l] == (rule[l][57] ? ones : 16'd0))
        `IF_THEN(i_left, rule[l][60] && have[l][2], left[l] == (rule[l][56] ? good : 16'd0))
    end
    // the difference behind n bits, counted while the proof is built
    function automatic logic [128:0][15:0] behind(input logic [15:0] p, from, input logic b);
        logic [15:0] c;
        c = from;
        for (int i = 0; i <= 128; i++) begin
            behind[i] = c;
            c = (c >> 1) ^ ((c[0] ^ b) ? p : 16'd0);
        end
    endfunction
    for (genvar p = 0; p < 4; p++) begin : g_kind
        localparam logic [15:0] P = p == 0 ? 16'h0014 : p == 1 ? 16'h00E0 : p == 2 ? 16'h4CD1 : 16'h8408, O = p == 0 ? 16'h001F : p == 1 ? 16'h00FF : p == 2 ? 16'h7FFF : 16'hFFFF;
        for (genvar d = 0; d < 4; d++) begin : g_differs
            localparam logic [128:0][15:0] BEHIND = behind(P, d % 2 == 1 ? O : 16'd0, d >= 2);
            `IF_THEN(i_differs, runs && alike && kind == 2'(p) && {d_line, d_ones} == 2'(d), (crc[0] ^ crc[1]) == BEHIND[n])
        end
    end
    c_both: cover property (@(posedge clk) started && ok && judges && both && kind == 2'd1 && n == 8'd16);                  // CRC-8, one byte of message: nobody can tell
    c_one: cover property (@(posedge clk) started && ok && judges && crc[0] == left[0] && crc[1] != left[1] && kind == 2'd1 && n == 8'd24 && d_line && d_ones && d_inv);      // two bytes: now one of them is right
`endif
endmodule

bind rule_dict apart_props u_apart (.*);

`default_nettype wire
