// Which CRC do the frames end with?  Four polynomials, each with a register that starts with zeros and one that starts with ones, and each CRC sent as it is
// or inverted: 16 hypotheses that are tested side by side, one bit per clock.
//
// A register that has taken in a message and its CRC is 0 if the CRC was sent as it is, and a constant of the polynomial if it was sent inverted, so nobody has
// to know where the message ends and the CRC begins.  One frame proves little, a CRC-5 fits by chance once in 32: a hypothesis has to fit to every frame
// since `arm`.  `alive` has a bit for each: 4 p + 2 (starts with ones) + (inverted), p = CRC-5 (USB), CRC-8 (0x07), CRC-15 (CAN), CRC-16 (CCITT).
`default_nettype none

module crc_hunter (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         bit_we,             // a received bit, in the order of the wire
    input  wire         bit_d,
    input  wire         start,              // a frame begins behind this clock
    input  wire         stop,               // a frame has ended before this clock
    input  wire         arm,                // forget everything
    output logic [15:0] alive,
    output logic [3:0]  frames              // that have been judged, up to 15
);
    // for p = 3 to 0.  The polynomials are written as the `poly` of a thread: the highest power is not there, the lowest one is in the highest bit.
    localparam logic [63:0] POLYS  = {16'h8408, 16'h4CD1, 16'h00E0, 16'h0014};
    localparam logic [63:0] MAGICS = {16'hF0B8, 16'h300B, 16'h00CF, 16'h0006};      // what a CRC that was sent inverted leaves in the register

    logic [15:0] fits;
    logic        seen;                      // the frame has at least one bit
    for (genvar p = 0; p < 4; p++) begin : g_poly
        localparam int N = (p == 0) ? 5 : (p == 1) ? 8 : (p == 2) ? 15 : 16;
        localparam logic [N-1:0] POLY = POLYS[16*p +: N], MAGIC = MAGICS[16*p +: N];
        logic [N-1:0] zeros, ones;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) begin
                zeros <= '0;
                ones  <= '1;
            end else if (arm || start) begin
                zeros <= '0;
                ones  <= '1;
            end else if (bit_we) begin
                zeros <= {1'b0, zeros[N-1:1]} ^ (POLY & {N{zeros[0] ^ bit_d}});
                ones  <= {1'b0, ones[N-1:1]}  ^ (POLY & {N{ones[0] ^ bit_d}});
            end
        assign fits[4*p +: 4] = {ones == MAGIC, ones == '0, zeros == MAGIC, zeros == '0};
    end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            alive  <= '0;
            frames <= '0;
            seen   <= 1'b0;
        end else begin
            if (arm) begin
                alive  <= '1;
                frames <= '0;
            end else if (stop && seen) begin
                alive  <= alive & fits;
                frames <= frames + 4'(frames != 4'd15);
            end
            if (arm || start)  seen <= 1'b0;
            else if (bit_we)   seen <= 1'b1;
            else if (stop)     seen <= 1'b0;
        end
endmodule

`default_nettype wire
