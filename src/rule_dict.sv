// The rule dictionary: eight slots, each the description of one protocol in four words of 16 bits.  docs/ISA.md, section 7.
//
//   word 0   15:0  D             the symbol lasts D/N clocks; 0: the slot is empty
//   word 1    7:0  N             15:8  DO_ID, the number of the data object that this protocol carries
//   word 2    7:0  pin roles, two bits per pin as in `roles`     9:8  redundancy mode     11:10  line code     15:12  bits per word, 0: 16
//   word 3    7:0  sync header   12:8  CRC, as in `hunt`: 12 there is one, 11:8 hypothesis     13  highest bit first     14  clock inverted     15  data inverted
//
// Each thread sees the slot of its lane: the words themselves, and what a receiver has to put into its registers for them.
`default_nettype none

module rule_dict (
    input  wire              clk,
    input  wire              rst_n,
    input  wire  [1:0][2:0]  slot,          // of each lane
    input  wire  [1:0]       we,            // of words 0 to 3, never during a race; thread 0 wins a conflict
    input  wire  [1:0][3:0]  a,             // what is read or written
    input  wire  [1:0][15:0] wd,
    output logic [1:0][15:0] q,
    output logic [1:0][63:0] rule,          // the whole slot of each lane
    output logic [7:0]       valid,         // slots that are not empty
    // the verdict of the learner goes to slot 7
    input  wire              install,
    input  wire              flip,          // this time with inverted data
    input  wire  [7:0]       unit_n,
    input  wire  [15:0]      unit_d,
    input  wire  [11:0]      line           // line code, mode, roles
);
    localparam logic [63:0] POLYS  = {16'h8408, 16'h4CD1, 16'h00E0, 16'h0014};      // as in crc_hunter: CRC-5, 8, 15 and 16
    localparam logic [63:0] MAGICS = {16'hF0B8, 16'h300B, 16'h00CF, 16'h0006};
    localparam logic [63:0] ONES   = {16'hFFFF, 16'h7FFF, 16'h00FF, 16'h001F};

    logic [511:0] mem;                      // slot 0 and word 0 in the lowest bits
    wire  [4:0]  w_at = we[0] ? {slot[0], a[0][1:0]} : {slot[1], a[1][1:0]};
    wire  [15:0] w_d  = we[0] ? wd[0] : wd[1];
    wire         clocked = (line[9:8] == 2'd1);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) mem <= '0;
        else begin
            if (|we) mem[{w_at, 4'd0} +: 16] <= w_d;
            if (install) begin
                mem[448 +: 16] <= unit_d;
                mem[464 +: 8]  <= unit_n;    // its DO_ID stays
                mem[480 +: 16] <= {4'd8, line};
                mem[496 +: 16] <= {flip && !clocked, 1'b0, clocked, 13'd0};      // at the wrong edge of a clock the words are as whole: no use trying it
            end
        end

    always_comb
        for (int s = 0; s < 8; s++) valid[s] = |mem[64*s +: 16];

    for (genvar l = 0; l < 2; l++) begin : g_lane
        wire [63:0] r    = mem[{slot[l], 6'd0} +: 64];
        wire [1:0]  code = r[43:42];
        wire [3:0]  len  = r[47:44];
        wire        has  = r[60];
        wire [1:0]  p    = r[59:58];
        wire        msb  = r[61];
        assign rule[l] = r;
        always_comb
            case (a[l])
                4'd0, 4'd1, 4'd2, 4'd3: q[l] = r[{a[l][1:0], 4'd0} +: 16];
                // cfg: rational time base, line code, RESYNC if there is one, CRC over received bits, bit order, data on ui0.  A clocked rule has no use for the time base
                4'd4:    q[l] = {2'b00, r[41:40] != 2'd1, code, |code, 2'b00, has, 1'b0, msb, 5'd0};
                4'd5:    q[l] = has ? POLYS[{p, 4'd0} +: 16] : '0;
                4'd6:    q[l] = has && r[57] ? ONES[{p, 4'd0} +: 16] : '0;        // the CRC register before a frame
                4'd7:    q[l] = has && r[56] ? MAGICS[{p, 4'd0} +: 16] : '0;      // and behind a good one
                4'd8:    q[l] = {11'd0, len == 4'd0, len};
                4'd9:    q[l] = msb ? 16'd0 : {12'd0, 4'd0 - len};                  // a word that has come lowest bit first is so far up in isr
                4'd10:   q[l] = {8'd0, r[23:16]};
                // the same for a sender: DPLL, line code, CRCINV if the CRC is sent inverted, CRC over sent bits, bit order, and bit 5 if there is a clock
                4'd11:   q[l] = {3'b001, code, 1'b0, has && r[56], 2'b00, has, r[41:40] == 2'd1, msb, 4'd0};
                4'd12:   q[l] = msb ? {12'd0, 4'd0 - len} : '0;      // a word whose highest bit goes first has to begin so far up in osr
                4'd13:   q[l] = !has ? '0 : p == 2'd0 ? 16'd5 : p == 2'd1 ? 16'd8 : p == 2'd2 ? 16'd15 : 16'd16;      // bits of the CRC
                default: q[l] = '0;
            endcase
    end
endmodule

`default_nettype wire
